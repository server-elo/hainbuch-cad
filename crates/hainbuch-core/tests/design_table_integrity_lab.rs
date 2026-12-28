//! Cycle 17 Core Priorities 1 & 2 — Design Table Integrity Lab.
//!
//! Comprehensive verification of:
//! 1. Bounded RFC 4180-like CSV parsing (unclosed quote, stray quote, trailing chars, multiline
//!    quoted cells, escaped `""`, verbatim quoted whitespace, `#` comments outside quotes, UTF-8
//!    BOM, `\r\n` CRLF, lossless roundtrip).
//! 2. Explicit delimiter & decimal-locale policies (`,` vs `;`, `DotOnly` vs
//!    `AllowCommaUnderSemicolon`, non-corruption of multi-arg `min(10,20)`).
//! 3. Exact row-width enforcement and zero silent collisions/overwrites (duplicate headers,
//!    case-aliased parameter headers, duplicate `$MATERIAL`/`$SUPPRESS`, ambiguous/missing
//!    `$SUPPRESS`, unknown `$SYSTEM`, invalid param headers, duplicate row names, unknown
//!    `$MATERIAL`, invalid `$SUPPRESS` cell).
//! 4. Bounded limits & Cycle 13 safe atomic file I/O (16 MiB cap, 4096 rows, 512 cols, 64 KiB
//!    cell, NUL/control bytes, symlinks, Unix FIFOs without blocking, directories, sparse oversize
//!    files, existing-file preservation on error).
//! 5. Full off-live staged B-Rep / TNP / C14 Sketch / finite-field verification, TNP-aware
//!    suppression cascade parity with `document/mod.rs:1827`, cooperative cancellation mid-batch,
//!    explicit replace confirmation gate & all 4 `DesignTableReplacePolicy` modes,
//!    `DesignTableRequestIdentity` drift detection, all-or-nothing atomicity, collision-free
//!    naming, and `stage_configuration_activation_off_live` pass / no-op / fail-closed rollback.

use hainbuch_core::design_table::{
    apply_staged_design_table_batch, export_configurations_csv_checked,
    export_configurations_csv_to_file, import_configurations_csv, next_unique_configuration_name,
    read_configurations_csv_file_bounded, stage_configuration_activation_off_live,
    stage_design_table_csv_cancellable, DesignTableDecimalLocale, DesignTableDelimiterPolicy,
    DesignTableDiagnosticCode, DesignTableReplacePolicy, DesignTableRequestIdentity,
    DesignTableValidationOptions, MAX_DESIGN_TABLE_CELL_BYTES, MAX_DESIGN_TABLE_COLS,
    MAX_DESIGN_TABLE_CSV_BYTES, MAX_DESIGN_TABLE_ROWS,
};
use hainbuch_core::job::CancellationToken;
use hainbuch_core::tnp::{TnpEdgeKey, TnpFaceKey, TnpRole};
use hainbuch_core::{
    BasePlane, DependencyGraph, FeatureKind, MaterialKind, PartConfiguration, PartDocument,
    PlaneRef,
};
use hainbuch_sketch::{Sketch2D, SketchConstraint};
use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

static LAB_SEQ: AtomicU64 = AtomicU64::new(0);

struct CleanupDir(PathBuf);

impl CleanupDir {
    fn new(tag: &str) -> Self {
        let n = LAB_SEQ.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "hainbuch_design_table_lab_{tag}_{}_{}",
            std::process::id(),
            n
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("create isolated temp dir");
        Self(dir)
    }

    fn path(&self) -> &Path {
        &self.0
    }
}

impl Drop for CleanupDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn fast_opts() -> DesignTableValidationOptions {
    DesignTableValidationOptions {
        validate_brep: false,
        ..DesignTableValidationOptions::default()
    }
}

fn doc_snapshot_json(doc: &PartDocument) -> String {
    serde_json::to_string(doc).expect("serialize doc snapshot")
}

#[test]
fn p1_rfc4180_quote_errors_rejected_fail_closed() {
    let doc = PartDocument::sample_hainbuch_flange();

    // 1. Unclosed quote at EOF
    let unclosed = "ConfigName,Flansch_D\n\"DN110,110\n";
    let b1 = stage_design_table_csv_cancellable(&doc, None, unclosed, &fast_opts(), None);
    assert!(!b1.all_valid);
    assert!(b1.staged_doc.is_none());
    assert!(
        b1.table_diagnostics
            .iter()
            .any(|d| d.code == DesignTableDiagnosticCode::UnclosedQuote
                && d.row == Some(2)
                && d.col == Some(1)),
        "expected UnclosedQuote at row 2 col 1, got {:?}",
        b1.table_diagnostics
    );

    // 2. Stray quote inside unquoted field
    let stray = "ConfigName,Flansch_D\nDN\"110,110\n";
    let b2 = stage_design_table_csv_cancellable(&doc, None, stray, &fast_opts(), None);
    assert!(!b2.all_valid);
    assert!(
        b2.table_diagnostics.iter().any(|d| {
            d.code == DesignTableDiagnosticCode::InvalidQuoteInUnquotedField
                && d.row == Some(2)
                && d.col == Some(1)
        }),
        "expected InvalidQuoteInUnquotedField, got {:?}",
        b2.table_diagnostics
    );

    // 3. Non-whitespace trailing chars after closing quote
    let trailing = "ConfigName,Flansch_D\n\"DN110\"extra,110\n";
    let b3 = stage_design_table_csv_cancellable(&doc, None, trailing, &fast_opts(), None);
    assert!(!b3.all_valid);
    assert!(
        b3.table_diagnostics.iter().any(|d| {
            d.code == DesignTableDiagnosticCode::TrailingCharsAfterQuote
                && d.row == Some(2)
                && d.col == Some(1)
        }),
        "expected TrailingCharsAfterQuote, got {:?}",
        b3.table_diagnostics
    );

    // 4. Direct import_configurations_csv also rejects all 3 without mutating doc
    let mut mut_doc = doc.clone();
    let before = doc_snapshot_json(&mut_doc);
    assert!(import_configurations_csv(&mut mut_doc, unclosed).is_err());
    assert!(import_configurations_csv(&mut mut_doc, stray).is_err());
    assert!(import_configurations_csv(&mut mut_doc, trailing).is_err());
    assert_eq!(doc_snapshot_json(&mut_doc), before);
}

#[test]
fn p1_multiline_escaped_quotes_whitespace_comments_bom_crlf_exact_roundtrip() {
    let doc = PartDocument::sample_hainbuch_flange();
    let csv = "\u{feff}# Top comment line\r\n\r\nConfigName,Flansch_D,Flansch_H,$MATERIAL\r\n# Mid-table comment\r\n\"DN110\nRev \"\"A\"\"\",110,18,42CrMo4\r\n\"  Spaced_Config  \",120,20,Aluminum6061\r\n\"#HashRow\n#StillData\",130,22,TitaniumTi6Al4V\r\n";

    let opts = DesignTableValidationOptions {
        replace_policy: DesignTableReplacePolicy::ReplaceExisting,
        validate_brep: false,
        ..DesignTableValidationOptions::default()
    };
    let batch = stage_design_table_csv_cancellable(&doc, None, csv, &opts, None);
    assert!(
        batch.all_valid,
        "valid multiline/BOM/CRLF CSV must pass: {:?}",
        batch.table_diagnostics
    );
    assert_eq!(batch.row_reports.len(), 3);
    assert_eq!(batch.row_reports[0].config_name, "DN110\nRev \"A\"");
    assert_eq!(batch.row_reports[1].config_name, "  Spaced_Config  ");
    assert_eq!(batch.row_reports[2].config_name, "#HashRow\n#StillData");

    let (applied_doc, _, changed) =
        apply_staged_design_table_batch(&doc, None, &batch, true).expect("apply valid batch");
    assert!(changed);
    assert_eq!(applied_doc.configurations.len(), 3);
    assert_eq!(applied_doc.configurations[0].name, "DN110\nRev \"A\"");
    assert_eq!(applied_doc.configurations[1].name, "  Spaced_Config  ");
    assert_eq!(applied_doc.configurations[2].name, "#HashRow\n#StillData");

    // Export checked -> must quote leading spaces, leading `#`, newlines, and escape `""` losslessly!
    let exported = export_configurations_csv_checked(&applied_doc).expect("checked export");
    let rt_batch = stage_design_table_csv_cancellable(
        &PartDocument::sample_hainbuch_flange(),
        None,
        &exported,
        &opts,
        None,
    );
    assert!(
        rt_batch.all_valid,
        "roundtrip re-import failed: {:?}",
        rt_batch.table_diagnostics
    );
    assert_eq!(rt_batch.staged_configs.len(), 3);
    assert_eq!(rt_batch.staged_configs[0].name, "DN110\nRev \"A\"");
    assert_eq!(rt_batch.staged_configs[1].name, "  Spaced_Config  ");
    assert_eq!(rt_batch.staged_configs[2].name, "#HashRow\n#StillData");
    assert_eq!(
        rt_batch.staged_configs[0]
            .parameter_overrides
            .get("Flansch_D")
            .map(String::as_str),
        Some("110")
    );
    assert_eq!(
        rt_batch.staged_configs[2].material_override,
        Some(MaterialKind::TitaniumTi6Al4V)
    );
}

#[test]
fn p1_delimiter_and_decimal_comma_locale_policy_never_corrupts_function_calls() {
    let doc = PartDocument::sample_hainbuch_flange();

    // 1. Under `,` delimiter, unquoted `18,5` creates an extra column -> RowWidthMismatch!
    let unquoted_de_comma = "ConfigName,Flansch_D,Flansch_H\nDN110,110,18,5\n";
    let b_width =
        stage_design_table_csv_cancellable(&doc, None, unquoted_de_comma, &fast_opts(), None);
    assert!(!b_width.all_valid);
    assert!(b_width
        .table_diagnostics
        .iter()
        .any(|d| d.code == DesignTableDiagnosticCode::RowWidthMismatch));

    // 2. Under `,` delimiter, quoted `"18,5"` rejected with LocaleDecimalComma even when AllowCommaUnderSemicolon is set!
    let quoted_de_comma = "ConfigName,Flansch_D,Flansch_H\nDN110,110,\"18,5\"\n";
    let opts_comma_allow = DesignTableValidationOptions {
        delimiter_policy: DesignTableDelimiterPolicy::Comma,
        decimal_locale: DesignTableDecimalLocale::AllowCommaUnderSemicolon,
        validate_brep: false,
        ..DesignTableValidationOptions::default()
    };
    let b_qcomma =
        stage_design_table_csv_cancellable(&doc, None, quoted_de_comma, &opts_comma_allow, None);
    assert!(!b_qcomma.all_valid);
    assert!(b_qcomma
        .table_diagnostics
        .iter()
        .any(|d| d.code == DesignTableDiagnosticCode::LocaleDecimalComma));

    // 3. Under `,` delimiter, quoted multi-arg function `"min(Flansch_D, 120)"` works cleanly!
    let quoted_func = "ConfigName,Flansch_D,Flansch_H\nDN110,110,\"min(Flansch_D, 120) * 0.2\"\n";
    let b_qfunc = stage_design_table_csv_cancellable(&doc, None, quoted_func, &fast_opts(), None);
    assert!(b_qfunc.all_valid, "{:?}", b_qfunc.table_diagnostics);

    // 4. Under `;` delimiter + DotOnly (default): `18,5` rejected with LocaleDecimalComma!
    let semi_de =
        "ConfigName;Flansch_D;Flansch_H;$SUPPRESS:Verrundung1 (R1,0 mm)\nDN110;110;18,5;U\n";
    let b_dot_only = stage_design_table_csv_cancellable(&doc, None, semi_de, &fast_opts(), None);
    assert!(!b_dot_only.all_valid);
    assert!(
        b_dot_only
            .table_diagnostics
            .iter()
            .any(|d| d.code == DesignTableDiagnosticCode::LocaleDecimalComma),
        "DotOnly must reject 18,5 under semicolon delimiter: {:?}",
        b_dot_only.table_diagnostics
    );

    // 5. Under `;` delimiter + AllowCommaUnderSemicolon:
    //    - German Excel unquoted `,` in `$SUPPRESS:Verrundung1 (R1,0 mm)` detected as `;` under Auto!
    //    - `18,5` -> `18.5`, `Flansch_D * 0,25` -> `Flansch_D * 0.25`
    //    - `min(18,24)` inside multi-arg function call is NEVER corrupted to `min(18.24)`!
    let semi_ok = "\
ConfigName;Flansch_D;Flansch_H;Nabe_H;$SUPPRESS:Verrundung1 (R1,0 mm)
DN110_DE;110,5;18,5;min(24,32);U
DN140_DE;140,0;Flansch_D * 0,15;max(20, 28);S
";
    let opts_semi_allow = DesignTableValidationOptions {
        delimiter_policy: DesignTableDelimiterPolicy::Auto,
        decimal_locale: DesignTableDecimalLocale::AllowCommaUnderSemicolon,
        validate_brep: true,
        ..DesignTableValidationOptions::default()
    };
    let b_semi = stage_design_table_csv_cancellable(&doc, None, semi_ok, &opts_semi_allow, None);
    assert!(
        b_semi.all_valid,
        "semicolon CSV with AllowCommaUnderSemicolon & min(24,32) must pass: {:?}",
        b_semi.table_diagnostics
    );
    assert_eq!(
        b_semi.staged_configs[0]
            .parameter_overrides
            .get("Flansch_D")
            .map(String::as_str),
        Some("110.5")
    );
    assert_eq!(
        b_semi.staged_configs[0]
            .parameter_overrides
            .get("Flansch_H")
            .map(String::as_str),
        Some("18.5")
    );
    assert_eq!(
        b_semi.staged_configs[0]
            .parameter_overrides
            .get("Nabe_H")
            .map(String::as_str),
        Some("min(24,32)"),
        "multi-arg function call min(24,32) MUST NOT be corrupted to min(24.32)!"
    );
    assert_eq!(
        b_semi.staged_configs[1]
            .parameter_overrides
            .get("Flansch_H")
            .map(String::as_str),
        Some("Flansch_D * 0.15")
    );

    // 6. Malformed multi-comma / mixed-dot-comma / ambiguous function args under AllowCommaUnderSemicolon fail closed!
    let bad_multi_comma = "ConfigName;Flansch_D\nBad1;1,234,5\n";
    let b_bad1 = stage_design_table_csv_cancellable(
        &doc,
        None,
        bad_multi_comma,
        &DesignTableValidationOptions {
            validate_brep: false,
            ..opts_semi_allow.clone()
        },
        None,
    );
    assert!(!b_bad1.all_valid);
    assert!(b_bad1
        .table_diagnostics
        .iter()
        .any(|d| d.code == DesignTableDiagnosticCode::LocaleDecimalComma));

    let bad_func_comma = "ConfigName;Flansch_D\nBadFunc;min(1,5, 2,5)\n";
    let b_bad2 = stage_design_table_csv_cancellable(
        &doc,
        None,
        bad_func_comma,
        &DesignTableValidationOptions {
            validate_brep: false,
            ..opts_semi_allow
        },
        None,
    );
    assert!(!b_bad2.all_valid);
    assert!(b_bad2
        .table_diagnostics
        .iter()
        .any(|d| d.code == DesignTableDiagnosticCode::InvalidExpression));
}

#[test]
fn p1_exact_row_width_duplicates_unknowns_and_ambiguity_all_fail_closed() {
    let mut doc = PartDocument::sample_hainbuch_flange();
    let baseline_json = doc_snapshot_json(&doc);

    // 1. Short row & extra-column row
    let ragged = "ConfigName,Flansch_D,Flansch_H\nShort,110\nWide,110,18,99\n";
    let b_rag = stage_design_table_csv_cancellable(&doc, None, ragged, &fast_opts(), None);
    assert!(!b_rag.all_valid);
    assert_eq!(
        b_rag
            .table_diagnostics
            .iter()
            .filter(|d| d.code == DesignTableDiagnosticCode::RowWidthMismatch)
            .count(),
        2
    );

    // 2. Duplicate param header (case-insensitive alias), duplicate $MATERIAL, duplicate $SUPPRESS (alias via #id)
    let fillet_id = doc
        .features
        .iter()
        .find(|f| f.name.contains("Verrundung1"))
        .expect("fillet")
        .id;
    let dup_headers = format!(
        "ConfigName,Flansch_H,flansch_h,$MATERIAL,$material,\"$SUPPRESS:Verrundung1 (R1,0 mm)\",$SUPPRESS:#{fillet_id}\nDN110,18,20,42CrMo4,Aluminum6061,U,S\n"
    );
    let b_duph = stage_design_table_csv_cancellable(&doc, None, &dup_headers, &fast_opts(), None);
    assert!(!b_duph.all_valid);
    assert!(b_duph
        .table_diagnostics
        .iter()
        .any(|d| d.code == DesignTableDiagnosticCode::DuplicateHeader && d.col == Some(3)));
    assert!(b_duph
        .table_diagnostics
        .iter()
        .any(|d| d.code == DesignTableDiagnosticCode::DuplicateMaterialColumn && d.col == Some(5)));
    assert!(b_duph
        .table_diagnostics
        .iter()
        .any(|d| d.code == DesignTableDiagnosticCode::DuplicateSuppressColumn && d.col == Some(7)));

    // 3. Duplicate config row names (exact AND case/whitespace collision) listing BOTH row numbers
    let dup_rows = "ConfigName,Flansch_D\nDN110,110\ndn110,120\n\" DN110 \",130\n";
    let b_dupr = stage_design_table_csv_cancellable(&doc, None, dup_rows, &fast_opts(), None);
    assert!(!b_dupr.all_valid);
    let dup_row_diags: Vec<_> = b_dupr
        .table_diagnostics
        .iter()
        .filter(|d| d.code == DesignTableDiagnosticCode::DuplicateConfigRow)
        .collect();
    assert_eq!(dup_row_diags.len(), 2);
    assert!(
        dup_row_diags[0].message_de.contains("Zeile 2")
            && dup_row_diags[0].message_de.contains("Zeile 3")
    );
    assert!(
        dup_row_diags[1].message_de.contains("Zeile 2")
            && dup_row_diags[1].message_de.contains("Zeile 4")
    );

    // 4. Unknown $MATERIAL, invalid $SUPPRESS cell, unknown $SYSTEM col, missing $SUPPRESS target, invalid param header
    let bad_cells = "\
ConfigName,Flansch_D,123BadParam,$UNKNOWN_SYS,$SUPPRESS:NoSuchFeature,$MATERIAL,\"$SUPPRESS:Verrundung1 (R1,0 mm)\"
DN110,110,5,x,U,Unobtainium,MAYBE
";
    let b_bad = stage_design_table_csv_cancellable(&doc, None, bad_cells, &fast_opts(), None);
    assert!(!b_bad.all_valid);
    for expected_code in [
        DesignTableDiagnosticCode::InvalidParameterHeader,
        DesignTableDiagnosticCode::UnknownSystemColumn,
        DesignTableDiagnosticCode::MissingSuppressTarget,
        DesignTableDiagnosticCode::UnknownMaterial,
        DesignTableDiagnosticCode::InvalidSuppressValue,
    ] {
        assert!(
            b_bad
                .table_diagnostics
                .iter()
                .any(|d| d.code == expected_code),
            "missing diagnostic {expected_code:?} in {:?}",
            b_bad.table_diagnostics
        );
    }

    // 5. Ambiguous $SUPPRESS:<name> matching >1 features
    let mut amb_doc = PartDocument::empty("AmbiguousSuppress");
    let mut sk = Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 20.0, 20.0, false);
    let sk_id = amb_doc.push_feature(
        "DupName",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk.clone(),
        },
    );
    let _ = amb_doc.push_feature(
        "DupName",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 10.0,
            symmetric: false,
            reverse: false,
        },
    );
    let amb_csv = "ConfigName,$SUPPRESS:DupName\nCfg1,S\n";
    let b_amb = stage_design_table_csv_cancellable(&amb_doc, None, amb_csv, &fast_opts(), None);
    assert!(!b_amb.all_valid);
    assert!(b_amb
        .table_diagnostics
        .iter()
        .any(|d| d.code == DesignTableDiagnosticCode::AmbiguousSuppressTarget));

    // Confirm import_configurations_csv also rejects unknown material/suppress without mutating doc
    let bad_meta = "ConfigName,Flansch_D,$MATERIAL,\"$SUPPRESS:Verrundung1 (R1,0 mm)\"\nDN110,110,Unobtainium,MAYBE\n";
    assert!(import_configurations_csv(&mut doc, bad_meta).is_err());
    assert_eq!(doc_snapshot_json(&doc), baseline_json);
}

#[test]
fn p1_bounded_caps_and_corrupt_control_bytes_rejected() {
    let doc = PartDocument::sample_hainbuch_flange();

    // 1. NUL byte
    let nul_csv = "ConfigName,Flansch_D\nDN110\0Bad,110\n";
    let b_nul = stage_design_table_csv_cancellable(&doc, None, nul_csv, &fast_opts(), None);
    assert!(!b_nul.all_valid);
    assert!(b_nul
        .table_diagnostics
        .iter()
        .any(|d| d.code == DesignTableDiagnosticCode::NulByte));

    // 2. Oversized CSV (> MAX_DESIGN_TABLE_CSV_BYTES)
    let mut huge = String::with_capacity(MAX_DESIGN_TABLE_CSV_BYTES + 64);
    huge.push_str("ConfigName,Flansch_D\n");
    while huge.len() <= MAX_DESIGN_TABLE_CSV_BYTES {
        huge.push_str("RowX,110\n");
    }
    let b_huge = stage_design_table_csv_cancellable(&doc, None, &huge, &fast_opts(), None);
    assert!(!b_huge.all_valid);
    assert!(b_huge
        .table_diagnostics
        .iter()
        .any(|d| d.code == DesignTableDiagnosticCode::CsvTooLarge));

    // 3. Too many rows (> MAX_DESIGN_TABLE_ROWS)
    let mut many_rows = String::from("ConfigName,Flansch_D\n");
    for i in 0..=MAX_DESIGN_TABLE_ROWS {
        many_rows.push_str(&format!("Cfg_{i},110\n"));
    }
    let b_rows = stage_design_table_csv_cancellable(&doc, None, &many_rows, &fast_opts(), None);
    assert!(!b_rows.all_valid);
    assert!(b_rows
        .table_diagnostics
        .iter()
        .any(|d| d.code == DesignTableDiagnosticCode::TooManyRows));

    // 4. Too many columns (> MAX_DESIGN_TABLE_COLS)
    let mut wide_hdr = String::from("ConfigName");
    let mut wide_row = String::from("Cfg1");
    for i in 0..MAX_DESIGN_TABLE_COLS {
        wide_hdr.push_str(&format!(",P_{i}"));
        wide_row.push_str(",1");
    }
    let wide_csv = format!("{wide_hdr}\n{wide_row}\n");
    let b_cols = stage_design_table_csv_cancellable(&doc, None, &wide_csv, &fast_opts(), None);
    assert!(!b_cols.all_valid);
    assert!(b_cols
        .table_diagnostics
        .iter()
        .any(|d| d.code == DesignTableDiagnosticCode::TooManyColumns));

    // 5. Oversized cell (> MAX_DESIGN_TABLE_CELL_BYTES)
    let long_name = "A".repeat(MAX_DESIGN_TABLE_CELL_BYTES + 16);
    let big_cell_csv = format!("ConfigName,Flansch_D\n{long_name},110\n");
    let b_cell = stage_design_table_csv_cancellable(&doc, None, &big_cell_csv, &fast_opts(), None);
    assert!(!b_cell.all_valid);
    assert!(b_cell
        .table_diagnostics
        .iter()
        .any(|d| d.code == DesignTableDiagnosticCode::CellTooLarge));

    // 6. Control character in config name
    let ctrl_csv = "ConfigName,Flansch_D\nDN110\x07Bell,110\n";
    let b_ctrl = stage_design_table_csv_cancellable(&doc, None, ctrl_csv, &fast_opts(), None);
    assert!(!b_ctrl.all_valid);
    assert!(b_ctrl
        .table_diagnostics
        .iter()
        .any(|d| d.code == DesignTableDiagnosticCode::InvalidConfigName));
}

#[test]
fn p1_cycle13_atomic_save_and_bounded_read_security() {
    let dir = CleanupDir::new("c13_io");
    let mut doc = PartDocument::sample_hainbuch_flange();
    doc.save_configuration("DN110_Std");

    // 1. Atomic export & bounded read roundtrip
    let csv_path = dir.path().join("flange_configs.csv");
    let written_bytes =
        export_configurations_csv_to_file(&doc, &csv_path).expect("atomic CSV export");
    assert!(written_bytes > 20);
    let read_back = read_configurations_csv_file_bounded(&csv_path).expect("bounded CSV read");
    assert_eq!(read_back.len(), written_bytes);
    assert!(read_back.contains("DN110_Std"));

    // Verify zero stray .tmp/.bak sibling files left behind
    let leftovers: Vec<String> = std::fs::read_dir(dir.path())
        .expect("read dir")
        .filter_map(|e| e.ok())
        .map(|e| e.file_name().to_string_lossy().to_string())
        .filter(|n| n.ends_with(".tmp") || n.ends_with(".bak"))
        .collect();
    assert!(leftovers.is_empty(), "stray temp/bak files: {leftovers:?}");

    // 2. Failed checked export preserves existing valid CSV file byte-for-byte!
    let mut broken_doc = doc.clone();
    broken_doc.configurations.push(PartConfiguration {
        name: "dn110_std".to_string(), // case-insensitive duplicate!
        suppressed_features: Vec::new(),
        parameter_overrides: HashMap::new(),
        material_override: None,
    });
    assert!(export_configurations_csv_checked(&broken_doc).is_err());
    assert!(export_configurations_csv_to_file(&broken_doc, &csv_path).is_err());
    let preserved = read_configurations_csv_file_bounded(&csv_path).expect("read preserved CSV");
    assert_eq!(
        preserved, read_back,
        "failed export must not touch existing file"
    );

    // 3. Directory target rejected fail-closed on export & read
    assert!(export_configurations_csv_to_file(&doc, dir.path()).is_err());
    assert!(read_configurations_csv_file_bounded(dir.path()).is_err());

    // 4. Oversized sparse file (> MAX_DESIGN_TABLE_CSV_BYTES) rejected fail-closed without OOM
    let sparse_path = dir.path().join("oversize_sparse.csv");
    {
        let f = std::fs::File::create(&sparse_path).expect("create sparse file");
        f.set_len((MAX_DESIGN_TABLE_CSV_BYTES as u64) + 1024)
            .expect("set sparse len");
    }
    assert!(read_configurations_csv_file_bounded(&sparse_path).is_err());

    // 5. Invalid UTF-8 & NUL-byte files rejected fail-closed
    let bad_utf8 = dir.path().join("bad_utf8.csv");
    std::fs::write(&bad_utf8, [0xFF, 0xFE, 0xFD]).expect("write invalid utf8");
    assert!(read_configurations_csv_file_bounded(&bad_utf8).is_err());

    let nul_file = dir.path().join("nul.csv");
    std::fs::write(&nul_file, b"ConfigName,Flansch_D\nDN110\0,110\n").expect("write nul csv");
    assert!(read_configurations_csv_file_bounded(&nul_file).is_err());

    // 6. Unix symlink & FIFO guards
    #[cfg(unix)]
    {
        let victim = dir.path().join("victim.txt");
        std::fs::write(&victim, "DO_NOT_OVERWRITE").expect("write victim");
        let link = dir.path().join("symlink_table.csv");
        std::os::unix::fs::symlink(&victim, &link).expect("create symlink");

        assert!(
            export_configurations_csv_to_file(&doc, &link).is_err(),
            "atomic CSV export must reject symlink target"
        );
        assert_eq!(
            std::fs::read_to_string(&victim).expect("read victim"),
            "DO_NOT_OVERWRITE",
            "symlink target must remain untouched"
        );
        assert!(
            read_configurations_csv_file_bounded(&link).is_err(),
            "bounded CSV read must reject symlink"
        );

        // Unix FIFO must fail closed immediately without blocking!
        let fifo = dir.path().join("pipe_table.csv");
        let status = std::process::Command::new("mkfifo")
            .arg(&fifo)
            .status()
            .expect("invoke mkfifo");
        assert!(status.success(), "mkfifo failed");

        let t0 = Instant::now();
        assert!(
            read_configurations_csv_file_bounded(&fifo).is_err(),
            "bounded CSV read must reject FIFO without blocking"
        );
        assert!(
            export_configurations_csv_to_file(&doc, &fifo).is_err(),
            "atomic CSV export must reject FIFO without blocking"
        );
        assert!(
            t0.elapsed() < Duration::from_secs(2),
            "FIFO rejection must be non-blocking, took {:?}",
            t0.elapsed()
        );
    }
}

#[test]
fn p2_impossible_positive_fillet_rejected_and_all_or_nothing_atomicity_enforced() {
    let mut doc = PartDocument::sample_hainbuch_flange();
    let live_out = doc.rebuild(0.25);
    let live_solid = live_out.solid.as_ref().expect("baseline solid");
    let before_json = doc_snapshot_json(&doc);

    // Mixed batch: Row 2 valid, Row 3 impossible positive Fillet radius (80.0 mm), Row 4 valid
    let mixed_csv = "\
ConfigName,Flansch_D,Flansch_H,Verrundung_R,$MATERIAL
DN110_OK,110,18,1.0,42CrMo4
DN110_ImpossibleFillet,110,18,80.0,42CrMo4
DN140_OK,140,24,1.0,Aluminum6061
";
    let batch = stage_design_table_csv_cancellable(
        &doc,
        Some(live_solid),
        mixed_csv,
        &DesignTableValidationOptions::default(),
        None,
    );

    assert!(
        !batch.all_valid,
        "impossible positive fillet must fail batch"
    );
    assert!(!batch.cancelled);
    assert!(
        batch.staged_doc.is_none(),
        "invalid batch must not build staged_doc"
    );
    assert_eq!(batch.row_reports.len(), 3);

    assert!(batch.row_reports[0].valid);
    assert!(batch.row_reports[0].volume_mm3.is_some_and(|v| v > 0.0));
    assert!(batch.row_reports[0].mass_grams.is_some_and(|m| m > 0.0));
    assert!(batch.row_reports[0]
        .brep_sha256
        .as_ref()
        .is_some_and(|s| s.len() == 64));

    assert!(
        !batch.row_reports[1].valid,
        "Row 3 (R=80mm) must be invalid"
    );
    assert!(!batch.row_reports[1].errors.is_empty());
    assert!(batch
        .table_diagnostics
        .iter()
        .any(|d| d.code == DesignTableDiagnosticCode::BrepRebuildError && d.row == Some(3)));

    assert!(batch.row_reports[2].valid);
    assert!(
        batch.row_reports[2].volume_mm3.unwrap_or(0.0)
            > batch.row_reports[0].volume_mm3.unwrap_or(0.0) * 1.3
    );

    // Applying an invalid batch MUST fail closed; original doc stays 100% untouched (all-or-nothing!)
    assert!(apply_staged_design_table_batch(&doc, Some(live_solid), &batch, true).is_err());
    assert!(import_configurations_csv(&mut doc, mixed_csv).is_err());
    assert_eq!(doc_snapshot_json(&doc), before_json);
    assert!(doc.configurations.is_empty());
}

#[test]
fn p2_tnp_aware_suppression_cascade_parity_and_tnp_reference_loss_rejected() {
    // 1. TNP-aware suppression cascade parity with document/mod.rs:1827
    let mut doc = PartDocument::empty("TnpCascadeParity");
    doc.set_parameter("R", "2.0", "mm", "Fillet radius");
    let mut sk1 = Sketch2D::new();
    sk1.add_rectangle(-20.0, -20.0, 40.0, 40.0, false);
    let sk1_id = doc.push_feature(
        "Sk1",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk1,
        },
    );
    let _b1_id = doc.push_feature(
        "Boss1",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk1_id,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );
    let mut sk2 = Sketch2D::new();
    sk2.add_rectangle(-10.0, -10.0, 20.0, 20.0, false);
    let sk2_id = doc.push_feature(
        "Sk2",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 20.0),
            plane_feature_id: None,
            sketch: sk2,
        },
    );
    let b2_id = doc.push_feature(
        "Boss2",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk2_id,
            depth_mm: 15.0,
            symmetric: false,
            reverse: false,
        },
    );

    let base_out = doc.rebuild(0.25);
    assert!(!base_out.has_errors());
    let b2_edge = base_out
        .tnp_registry
        .edge_id_to_key
        .values()
        .find(|ek| ek.face_a.feature_id == b2_id || ek.face_b.feature_id == b2_id)
        .cloned()
        .expect("Boss2 edge key");
    let fil_id = doc.push_feature(
        "FilletOnBoss2",
        FeatureKind::Fillet {
            edge_ids: vec![],
            edge_signatures: vec![],
            radius_mm: 2.0,
            radius_end_mm: None,
        },
    );
    doc.bind_tnp_edges(fil_id, vec![b2_edge]);
    doc.bind_parameter(fil_id, "radius_mm", "R");

    // Verify baseline divergence: suppression_cascade without TNP misses fil_id, WITH TNP catches it!
    let expected_cascade = DependencyGraph::suppression_cascade_with_tnp(
        &doc.features,
        b2_id,
        &doc.tnp_face_refs,
        &doc.tnp_edge_refs,
    );
    assert!(
        expected_cascade.contains(&fil_id),
        "TNP cascade must include FilletOnBoss2"
    );

    let csv_sup = "ConfigName,R,$SUPPRESS:Boss2\nWithoutBoss2,2.0,S\n";
    let batch_sup = stage_design_table_csv_cancellable(
        &doc,
        None,
        csv_sup,
        &DesignTableValidationOptions::default(),
        None,
    );
    assert!(
        batch_sup.all_valid,
        "suppressing Boss2 with TNP cascade to FilletOnBoss2 must rebuild cleanly: {:?}",
        batch_sup.table_diagnostics
    );
    assert!(
        batch_sup.row_reports[0]
            .effective_suppressed
            .contains(&b2_id)
            && batch_sup.row_reports[0]
                .effective_suppressed
                .contains(&fil_id),
        "effective_suppressed must match suppression_cascade_with_tnp: {:?}",
        batch_sup.row_reports[0].effective_suppressed
    );

    // 2. TNP reference loss: Fillet references a TNP edge on a feature whose target edge does not
    //    exist in the rebuilt variant (when feature is unsuppressed) -> caught as TnpReferenceLoss!
    let mut tnp_loss_doc = PartDocument::empty("TnpLossTest");
    tnp_loss_doc.set_parameter("H", "20", "mm", "Height");
    let mut sk_box = Sketch2D::new();
    sk_box.add_rectangle(-20.0, -20.0, 40.0, 40.0, false);
    let sk_box_id = tnp_loss_doc.push_feature(
        "SkBox",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_box,
        },
    );
    let box_id = tnp_loss_doc.push_feature(
        "BoxBoss",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_box_id,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );
    tnp_loss_doc.bind_parameter(box_id, "depth_mm", "H");

    // Add a Fillet bound to a missing/orphaned TNP edge key (representing lost topological edge!)
    let lost_fil_id = tnp_loss_doc.push_feature(
        "TnpFillet",
        FeatureKind::Fillet {
            edge_ids: vec![],
            edge_signatures: vec![],
            radius_mm: 1.5,
            radius_end_mm: None,
        },
    );
    let phantom_edge_key = TnpEdgeKey {
        face_a: TnpFaceKey {
            feature_id: box_id,
            role: TnpRole::Side,
            local_index: 99,
            split_index: 0,
        },
        face_b: TnpFaceKey {
            feature_id: box_id,
            role: TnpRole::CapTop,
            local_index: 0,
            split_index: 0,
        },
        intersection_index: 0,
    };
    tnp_loss_doc.bind_tnp_edges(lost_fil_id, vec![phantom_edge_key]);

    // Variant 1 suppresses TnpFillet (valid), Variant 2 activates TnpFillet (TNP MissingReference!)
    let tnp_csv = "ConfigName,H,$SUPPRESS:TnpFillet\nSafeSuppressed,25,S\nBrokenTnpLoss,25,U\n";
    let b_tnp = stage_design_table_csv_cancellable(
        &tnp_loss_doc,
        None,
        tnp_csv,
        &DesignTableValidationOptions::default(),
        None,
    );
    assert!(!b_tnp.all_valid);
    assert!(
        b_tnp.row_reports[0].valid,
        "suppressed TnpFillet row is valid"
    );
    assert!(!b_tnp.row_reports[1].valid, "TNP loss row must fail");
    assert!(
        b_tnp
            .table_diagnostics
            .iter()
            .any(|d| d.code == DesignTableDiagnosticCode::TnpReferenceLoss && d.row == Some(3)),
        "expected TnpReferenceLoss diagnostic on row 3, got {:?}",
        b_tnp.table_diagnostics
    );
}

#[test]
fn p2_c14_inconsistent_sketch_variant_rejected_fail_closed() {
    let mut doc = PartDocument::empty("C14SketchConflictPart");
    doc.set_parameter("W_Check", "30", "mm", "Driven width constraint");

    let mut sk = Sketch2D::new();
    sk.add_constrained_rect(-15.0, -10.0, 30.0, 20.0);
    let (p0, p1) = sk
        .constraints
        .iter()
        .find_map(|c| match *c {
            SketchConstraint::HorizontalDistance { a, b, .. } => Some((a, b)),
            _ => None,
        })
        .expect("constrained rect horizontal distance points");
    // Add a second horizontal distance constraint on the same bottom edge (p0 -> p1), bound to W_Check:
    // - When W_Check == 30.0: redundant but consistent (residual 0 -> valid solid!)
    // - When W_Check == 55.0: inconsistent with fixed 30.0 -> C14 SketchInconsistent error!
    let cid = sk.add_constraint(SketchConstraint::HorizontalDistance {
        id: 0,
        a: p0,
        b: p1,
        value: 30.0,
    });
    let sk_id = doc.push_feature(
        "ConstrainedSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    let _boss_id = doc.push_feature(
        "Block",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 15.0,
            symmetric: false,
            reverse: false,
        },
    );
    doc.bind_parameter(sk_id, format!("constraint:{cid}"), "W_Check");

    let csv = "ConfigName,W_Check\nConsistent_30,30\nConflicting_55,55\n";
    let batch = stage_design_table_csv_cancellable(
        &doc,
        None,
        csv,
        &DesignTableValidationOptions::default(),
        None,
    );
    assert!(!batch.all_valid);
    assert!(
        batch.row_reports[0].valid,
        "Consistent_30 must pass: {:?}",
        batch.row_reports[0].errors
    );
    assert!(
        !batch.row_reports[1].valid,
        "Conflicting_55 must fail C14 sketch validation"
    );
    assert!(
        batch
            .table_diagnostics
            .iter()
            .any(|d| d.code == DesignTableDiagnosticCode::InvalidSketch && d.row == Some(3)),
        "expected InvalidSketch diagnostic on row 3, got {:?}",
        batch.table_diagnostics
    );
    assert!(batch.staged_doc.is_none());
}

#[test]
fn p2_cooperative_cancellation_pre_and_mid_batch() {
    let doc = PartDocument::sample_hainbuch_flange();
    let mut csv = String::from("ConfigName,Flansch_D,Flansch_H\n");
    for i in 0..24 {
        let d = 95 + i * 2;
        csv.push_str(&format!("Var_{i:02},{d},18\n"));
    }

    // 1. Pre-cancelled token exits immediately with 0 rows evaluated
    let pre_tok = CancellationToken::new();
    pre_tok.cancel();
    let b_pre = stage_design_table_csv_cancellable(
        &doc,
        None,
        &csv,
        &DesignTableValidationOptions::default(),
        Some(&pre_tok),
    );
    assert!(b_pre.cancelled);
    assert!(!b_pre.all_valid);
    assert!(b_pre.row_reports.is_empty());
    assert!(b_pre.staged_doc.is_none());
    assert!(apply_staged_design_table_batch(&doc, None, &b_pre, true).is_err());

    // 2. Concurrent mid-batch cancellation stops early and leaves staged_doc None
    let mid_tok = Arc::new(CancellationToken::new());
    let killer_tok = Arc::clone(&mid_tok);
    let killer = std::thread::spawn(move || {
        std::thread::sleep(Duration::from_millis(40));
        killer_tok.cancel();
    });
    let b_mid = stage_design_table_csv_cancellable(
        &doc,
        None,
        &csv,
        &DesignTableValidationOptions::default(),
        Some(mid_tok.as_ref()),
    );
    killer.join().expect("join cancel thread");
    assert!(b_mid.cancelled, "mid-batch cancel must set cancelled=true");
    assert!(!b_mid.all_valid);
    assert!(b_mid.staged_doc.is_none());
    assert!(
        b_mid.row_reports.len() < 24,
        "mid-batch cancel should abort before evaluating all 24 rows (evaluated {})",
        b_mid.row_reports.len()
    );
    assert!(apply_staged_design_table_batch(&doc, None, &b_mid, true).is_err());
}

#[test]
fn p2_replace_policies_identity_drift_and_active_vs_inactive_rebuild_semantics() {
    let mut doc = PartDocument::sample_hainbuch_flange();
    doc.save_configuration("DN110_Std");
    assert_eq!(doc.active_configuration.as_deref(), Some("DN110_Std"));
    let live_out = doc.rebuild(0.25);
    let live_solid = live_out.solid.as_ref().expect("live solid");

    // CSV replacing active DN110_Std (with larger size) + adding DN140_New
    let csv_replace_active = "\
ConfigName,Flansch_D,Flansch_H,$MATERIAL
DN110_Std,125,20,Aluminum6061
DN140_New,140,24,TitaniumTi6Al4V
";

    // 1. Default policy: RequireExplicitConfirmation
    let opts_confirm = DesignTableValidationOptions::default();
    let batch = stage_design_table_csv_cancellable(
        &doc,
        Some(live_solid),
        csv_replace_active,
        &opts_confirm,
        None,
    );
    assert!(batch.all_valid, "{:?}", batch.table_diagnostics);
    assert_eq!(batch.existing_conflicts, vec!["DN110_Std".to_string()]);
    assert!(batch.replaces_active_config);
    assert!(batch.requires_replace_confirmation());
    assert!(
        batch.staged_active_build.is_some(),
        "replacing active config with new geometry must stage verified active RebuildOutput"
    );

    // Without explicit confirmation -> fail closed!
    assert!(apply_staged_design_table_batch(&doc, Some(live_solid), &batch, false).is_err());

    // Identity drift check: mutating live doc after staging -> apply MUST reject fail-closed!
    let mut drifted_doc = doc.clone();
    drifted_doc.set_parameter("Nabe_H", "35", "mm", "Edited live");
    let drift_reasons = batch
        .request_identity
        .live_diff_reasons_de(&drifted_doc, Some(live_solid));
    assert!(!drift_reasons.is_empty(), "drifted doc must report reasons");
    assert!(
        apply_staged_design_table_batch(&drifted_doc, Some(live_solid), &batch, true).is_err(),
        "stale staged batch must be rejected after live doc edit"
    );

    // With explicit confirmation against matching live doc -> succeeds with rebuilt active solid!
    let (new_doc, active_rebuild, changed) =
        apply_staged_design_table_batch(&doc, Some(live_solid), &batch, true)
            .expect("confirmed apply succeeds");
    assert!(changed);
    let active_build = active_rebuild.expect("active config changed -> Some(RebuildOutput)");
    assert_eq!(new_doc.material, MaterialKind::Aluminum6061);
    assert!(
        active_build.mass_props.volume_mm3 > live_out.mass_props.volume_mm3 * 1.15,
        "updated active config solid must reflect Flansch_D=125, Flansch_H=20"
    );

    // 2. RejectExisting policy -> fails during staging
    let opts_reject = DesignTableValidationOptions {
        replace_policy: DesignTableReplacePolicy::RejectExisting,
        validate_brep: false,
        ..DesignTableValidationOptions::default()
    };
    let b_rej = stage_design_table_csv_cancellable(
        &doc,
        Some(live_solid),
        csv_replace_active,
        &opts_reject,
        None,
    );
    assert!(!b_rej.all_valid);
    assert!(b_rej
        .table_diagnostics
        .iter()
        .any(|d| d.code == DesignTableDiagnosticCode::ExistingConfigRejected));

    // 3. ReplaceExisting policy -> applies without needing confirm_replace=true
    let opts_replace = DesignTableValidationOptions {
        replace_policy: DesignTableReplacePolicy::ReplaceExisting,
        validate_brep: false,
        ..DesignTableValidationOptions::default()
    };
    let b_rep = stage_design_table_csv_cancellable(
        &doc,
        Some(live_solid),
        csv_replace_active,
        &opts_replace,
        None,
    );
    assert!(b_rep.all_valid);
    assert!(!b_rep.requires_replace_confirmation());
    assert!(apply_staged_design_table_batch(&doc, Some(live_solid), &b_rep, false).is_ok());

    // 4. AppendNewOnly policy -> keeps existing DN110_Std untouched, appends only DN140_New, no active rebuild!
    let opts_append = DesignTableValidationOptions {
        replace_policy: DesignTableReplacePolicy::AppendNewOnly,
        validate_brep: false,
        ..DesignTableValidationOptions::default()
    };
    let b_app = stage_design_table_csv_cancellable(
        &doc,
        Some(live_solid),
        csv_replace_active,
        &opts_append,
        None,
    );
    assert!(b_app.all_valid);
    assert!(!b_app.replaces_active_config);
    let (app_doc, app_rebuild, app_changed) =
        apply_staged_design_table_batch(&doc, Some(live_solid), &b_app, false)
            .expect("append new only");
    assert!(app_changed);
    assert!(
        app_rebuild.is_none(),
        "inactive-only append must not trigger active rebuild"
    );
    assert_eq!(app_doc.material, MaterialKind::AlloySteel42CrMo4);
    assert_eq!(app_doc.configurations.len(), 2);

    // AppendNewOnly when ALL rows already exist -> doc_changed == false (0 Undo no-op!)
    let csv_existing_only = "ConfigName,Flansch_D\nDN110_Std,125\n";
    let b_noop = stage_design_table_csv_cancellable(
        &doc,
        Some(live_solid),
        csv_existing_only,
        &opts_append,
        None,
    );
    assert!(b_noop.all_valid);
    let (_, noop_rebuild, noop_changed) =
        apply_staged_design_table_batch(&doc, Some(live_solid), &b_noop, false)
            .expect("append existing-only is clean no-op");
    assert!(
        !noop_changed,
        "no-op import must report doc_changed == false"
    );
    assert!(noop_rebuild.is_none());

    // 5. Inactive-only new CSV import returns rebuilt_if_active_changed == None!
    let csv_inactive = "ConfigName,Flansch_D,Flansch_H\nDN160_Inactive,160,24\n";
    let b_inact = stage_design_table_csv_cancellable(
        &doc,
        Some(live_solid),
        csv_inactive,
        &opts_confirm,
        None,
    );
    assert!(b_inact.all_valid);
    assert!(!b_inact.replaces_active_config);
    let (inact_doc, inact_rebuild, inact_changed) =
        apply_staged_design_table_batch(&doc, Some(live_solid), &b_inact, false)
            .expect("inactive-only import");
    assert!(inact_changed);
    assert!(
        inact_rebuild.is_none(),
        "inactive-only import must leave active solid & downstream workspaces untouched"
    );
    assert_eq!(inact_doc.configurations.len(), 2);

    // 6. Request identity equality & diff_reasons_de sanity
    let id1 =
        DesignTableRequestIdentity::compute(&doc, Some(live_solid), csv_inactive, &opts_confirm);
    let id2 =
        DesignTableRequestIdentity::compute(&doc, Some(live_solid), csv_inactive, &opts_confirm);
    assert_eq!(id1, id2);
    assert!(id1.diff_reasons_de(&id2).is_empty());
}

#[test]
fn p2_next_unique_configuration_name_is_collision_free() {
    let mk = |name: &str| PartConfiguration {
        name: name.to_string(),
        suppressed_features: Vec::new(),
        parameter_overrides: HashMap::new(),
        material_override: None,
    };

    assert_eq!(next_unique_configuration_name(&[], "Konfig"), "Konfig 1");
    assert_eq!(next_unique_configuration_name(&[], "  "), "Konfig 1");

    // Classic deletion-gap bug: "Konfig 1" deleted, "Konfig 2" remains -> old len()+1 collided with "Konfig 2"!
    let after_delete = vec![mk("Konfig 2")];
    let next = next_unique_configuration_name(&after_delete, "Konfig");
    assert_ne!(next.to_ascii_lowercase(), "konfig 2");
    assert_eq!(next, "Konfig 3");

    // Case-insensitive collision avoidance
    let mixed_case = vec![mk("konfig 1"), mk("KONFIG 2"), mk("Konfig 5")];
    let next2 = next_unique_configuration_name(&mixed_case, "Konfig");
    assert_eq!(next2, "Konfig 6");
    assert!(!mixed_case
        .iter()
        .any(|c| c.name.eq_ignore_ascii_case(&next2)));
}

#[test]
fn p2_stage_configuration_activation_off_live_pass_noop_and_fail_closed() {
    let mut doc = PartDocument::sample_hainbuch_flange();
    let csv = "\
ConfigName,Flansch_D,Flansch_H,$MATERIAL
DN110_Std,110,18,42CrMo4
DN140_Heavy,140,24,Aluminum6061
";
    import_configurations_csv(&mut doc, csv).expect("import valid configs");

    // Manually inject a broken configuration (impossible positive fillet radius = 80 mm)
    let mut broken_overrides = HashMap::new();
    broken_overrides.insert("Verrundung_R".to_string(), "80.0".to_string());
    doc.configurations.push(PartConfiguration {
        name: "Broken_Fillet80".to_string(),
        suppressed_features: Vec::new(),
        parameter_overrides: broken_overrides,
        material_override: None,
    });

    // 1. Valid switch DN110_Std -> succeeds off-live
    let act1 = stage_configuration_activation_off_live(&doc, "DN110_Std", 0.25)
        .expect("DN110_Std off-live activation");
    assert_eq!(act1.config_name, "DN110_Std");
    assert!(act1.changed);
    assert!(act1.build.solid.is_some());
    let vol_110 = act1.build.mass_props.volume_mm3;
    doc = act1.staged_doc;

    // 2. Re-activating already-active unchanged DN110_Std -> Ok with changed == false!
    let act_noop = stage_configuration_activation_off_live(&doc, "DN110_Std", 0.25)
        .expect("re-activating already-active config succeeds as no-op");
    assert!(!act_noop.changed);
    assert!(!act_noop.geometry_changed);

    // 3. Valid switch to DN140_Heavy -> changed == true, geometry_changed == true, larger volume
    let act2 = stage_configuration_activation_off_live(&doc, "DN140_Heavy", 0.25)
        .expect("DN140_Heavy off-live activation");
    assert!(act2.changed);
    assert!(act2.geometry_changed);
    assert_eq!(act2.staged_doc.material, MaterialKind::Aluminum6061);
    assert!(act2.build.mass_props.volume_mm3 > vol_110 * 1.4);

    // 4. Activating Broken_Fillet80 fails closed BEFORE mutating live `doc`!
    let doc_before = doc_snapshot_json(&doc);
    let err = stage_configuration_activation_off_live(&doc, "Broken_Fillet80", 0.25)
        .err()
        .expect("broken fillet configuration must fail off-live staging");
    assert!(
        err.contains("Broken_Fillet80"),
        "error should name failing configuration: {err}"
    );
    assert_eq!(
        doc_snapshot_json(&doc),
        doc_before,
        "live doc must remain 100% untouched on failed off-live activation"
    );

    // 5. Missing configuration name fails closed cleanly
    assert!(stage_configuration_activation_off_live(&doc, "NoSuchCfg", 0.25).is_err());
}
