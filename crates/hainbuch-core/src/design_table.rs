//! CSV Configuration Design Tables (Hainbuch CAD Konfigurationstabellen).
//!
//! Exports and imports parametric part configurations with per-configuration global parameter
//! overrides, `$MATERIAL` overrides, and `$SUPPRESS:<FeatureName>` suppression columns.

use crate::{
    eval_expression, resolve_parameters, DependencyGraph, FeatureId, GlobalParameter, MaterialKind,
    PartConfiguration, PartDocument,
};
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};

/// Summary returned by [`import_configurations_csv`].
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct DesignTableImportReport {
    pub configs_imported: usize,
    pub parameters_mapped: usize,
    pub warnings: Vec<String>,
}

fn material_csv_token(mat: MaterialKind) -> &'static str {
    match mat {
        MaterialKind::AlloySteel42CrMo4 => "42CrMo4",
        MaterialKind::Aluminum6061 => "Aluminum6061",
        MaterialKind::Stainless304 => "Stainless304",
        MaterialKind::TitaniumTi6Al4V => "TitaniumTi6Al4V",
        MaterialKind::BrassCuZn39Pb3 => "BrassCuZn39Pb3",
        MaterialKind::PomDelrin => "PomDelrin",
        MaterialKind::CarbonFiberCFRP => "CarbonFiberCFRP",
        MaterialKind::Inconel718 => "Inconel718",
        MaterialKind::MagnesiumAZ91D => "MagnesiumAZ91D",
        MaterialKind::CarbonCeramicCCMR => "CarbonCeramicCCMR",
        MaterialKind::RubberMotorsport => "RubberMotorsport",
    }
}

fn csv_escape(field: &str) -> String {
    if field.contains([',', '"', '\n', '\r', ';']) {
        format!("\"{}\"", field.replace('"', "\"\""))
    } else {
        field.to_string()
    }
}

fn parse_csv_line(line: &str, delim: char) -> Vec<String> {
    let mut fields = Vec::new();
    let mut cur = String::new();
    let mut chars = line.chars().peekable();
    let mut in_quotes = false;

    while let Some(c) = chars.next() {
        if in_quotes {
            if c == '"' {
                if chars.peek() == Some(&'"') {
                    chars.next();
                    cur.push('"');
                } else {
                    in_quotes = false;
                }
            } else {
                cur.push(c);
            }
        } else if c == '"' && cur.is_empty() {
            in_quotes = true;
        } else if c == delim {
            fields.push(cur.trim().to_string());
            cur.clear();
        } else {
            cur.push(c);
        }
    }
    fields.push(cur.trim().to_string());
    fields
}

fn detect_delimiter(header_line: &str) -> char {
    let mut in_quotes = false;
    let mut commas = 0usize;
    let mut semis = 0usize;
    for c in header_line.chars() {
        if c == '"' {
            in_quotes = !in_quotes;
        } else if !in_quotes {
            if c == ',' {
                commas += 1;
            } else if c == ';' {
                semis += 1;
            }
        }
    }
    if commas == 0 && semis > 0 {
        ';'
    } else {
        ','
    }
}

fn is_valid_param_name(name: &str) -> bool {
    let mut chars = name.chars();
    let Some(first) = chars.next() else {
        return false;
    };
    (first.is_ascii_alphabetic() || first == '_')
        && chars.all(|c| c.is_ascii_alphanumeric() || c == '_')
}

fn parse_suppress_cell(raw: &str) -> Option<bool> {
    match raw.trim().to_ascii_uppercase().as_str() {
        "" | "U" | "UNSUPPRESSED" | "0" | "FALSE" | "NO" | "NEIN" | "ACTIVE" | "AKTIV" => {
            Some(false)
        }
        "S" | "SUPPRESSED" | "1" | "TRUE" | "YES" | "JA" | "X" | "UNTERDRUECKT" | "UNTERDRÜCKT" => {
            Some(true)
        }
        _ => None,
    }
}

/// Exports the document's configurations as a CSV Design Table.
///
/// Columns:
/// - `ConfigName`
/// - Every `GlobalParameter.name` in `doc.parameters`
/// - `$MATERIAL`
/// - `$SUPPRESS:<FeatureName>` for every feature suppressed in the document or in any configuration
pub fn export_configurations_csv(doc: &PartDocument) -> String {
    let mut suppressed_ids: HashSet<FeatureId> = HashSet::new();
    for feat in &doc.features {
        if feat.suppressed {
            suppressed_ids.insert(feat.id);
        }
    }
    for cfg in &doc.configurations {
        for &fid in &cfg.suppressed_features {
            suppressed_ids.insert(fid);
        }
    }

    // Keep suppressed feature columns in feature-tree order with deterministic names.
    let suppress_cols: Vec<(FeatureId, String)> = doc
        .features
        .iter()
        .filter(|f| suppressed_ids.contains(&f.id))
        .map(|f| (f.id, f.name.clone()))
        .collect();

    // Resolve authoritative baseline parameter list & baseline material so exporting CSV while
    // a configuration with overrides is active never leaks active overrides into other rows!
    let mut baseline_params: Vec<GlobalParameter> = if doc.config_baseline_captured {
        let mut list = doc.config_baseline_parameters.clone();
        for p in &doc.parameters {
            if !list.iter().any(|bp| bp.name == p.name) {
                list.push(p.clone());
            }
        }
        list
    } else {
        doc.parameters.clone()
    };
    for cfg in &doc.configurations {
        for (pname, pexpr) in &cfg.parameter_overrides {
            if !baseline_params.iter().any(|bp| bp.name == *pname) {
                baseline_params.push(GlobalParameter::new(pname, pexpr));
            }
        }
    }
    let baseline_material = doc.config_baseline_material.unwrap_or(doc.material);

    let mut header = Vec::with_capacity(2 + baseline_params.len() + suppress_cols.len());
    header.push("ConfigName".to_string());
    for p in &baseline_params {
        header.push(csv_escape(&p.name));
    }
    header.push("$MATERIAL".to_string());
    for (_, fname) in &suppress_cols {
        header.push(csv_escape(&format!("$SUPPRESS:{fname}")));
    }

    let mut lines = Vec::new();
    lines.push(header.join(","));

    if doc.configurations.is_empty() {
        let mut row = Vec::with_capacity(header.len());
        row.push(csv_escape(
            doc.active_configuration.as_deref().unwrap_or("Standard"),
        ));
        for p in &baseline_params {
            let expr = doc
                .parameters
                .iter()
                .find(|dp| dp.name == p.name)
                .map(|dp| dp.expr.as_str())
                .unwrap_or(p.expr.as_str());
            row.push(csv_escape(expr));
        }
        row.push(csv_escape(material_csv_token(doc.material)));
        for (fid, _) in &suppress_cols {
            let is_sup = doc.feature(*fid).map(|f| f.suppressed).unwrap_or(false);
            row.push(if is_sup { "S" } else { "U" }.to_string());
        }
        lines.push(row.join(","));
    } else {
        for cfg in &doc.configurations {
            let mut row = Vec::with_capacity(header.len());
            row.push(csv_escape(&cfg.name));
            for p in &baseline_params {
                let expr = cfg
                    .parameter_overrides
                    .get(&p.name)
                    .map(String::as_str)
                    .unwrap_or(p.expr.as_str());
                row.push(csv_escape(expr));
            }
            let mat = cfg.material_override.unwrap_or(baseline_material);
            row.push(csv_escape(material_csv_token(mat)));
            for (fid, _) in &suppress_cols {
                let is_sup = cfg.suppressed_features.contains(fid);
                row.push(if is_sup { "S" } else { "U" }.to_string());
            }
            lines.push(row.join(","));
        }
    }

    let mut out = lines.join("\n");
    out.push('\n');
    out
}

#[derive(Debug, Clone)]
enum ColumnKind {
    ConfigName,
    Parameter(String),
    Material,
    Suppress(FeatureId),
    Ignored,
}

/// Imports a CSV Design Table into `doc.configurations` (creating or updating entries by name).
///
/// Validates all numeric parameter expressions per row before mutating `doc`.
pub fn import_configurations_csv(
    doc: &mut PartDocument,
    csv: &str,
) -> Result<DesignTableImportReport, String> {
    let cleaned = csv.strip_prefix('\u{feff}').unwrap_or(csv);
    let raw_lines: Vec<&str> = cleaned
        .lines()
        .map(str::trim)
        .filter(|l| !l.is_empty() && !l.starts_with('#'))
        .collect();

    if raw_lines.is_empty() {
        return Err("Konfigurationstabelle (CSV) ist leer".to_string());
    }
    if raw_lines.len() < 2 {
        return Err(
            "Konfigurationstabelle benötigt mindestens Kopfzeile und eine Datenzeile".to_string(),
        );
    }

    let delim = detect_delimiter(raw_lines[0]);
    let headers = parse_csv_line(raw_lines[0], delim);
    if headers.is_empty() {
        return Err("Ungültige CSV-Kopfzeile".to_string());
    }

    let mut warnings = Vec::new();
    let mut columns = Vec::with_capacity(headers.len());
    let mut config_col_idx: Option<usize> = None;
    let mut mapped_param_names: HashSet<String> = HashSet::new();

    for (idx, raw_col) in headers.iter().enumerate() {
        let col = raw_col.trim();
        let upper = col.to_ascii_uppercase();
        if idx == 0
            && matches!(
                upper.as_str(),
                "CONFIGNAME" | "CONFIG" | "CONFIGURATION" | "KONFIGURATION" | "NAME"
            )
        {
            config_col_idx = Some(idx);
            columns.push(ColumnKind::ConfigName);
        } else if upper == "$MATERIAL" {
            columns.push(ColumnKind::Material);
        } else if upper.starts_with("$SUPPRESS:") {
            let target = col["$SUPPRESS:".len()..].trim();
            let resolved_id = doc
                .features
                .iter()
                .find(|f| f.name == target)
                .or_else(|| {
                    doc.features
                        .iter()
                        .find(|f| f.name.eq_ignore_ascii_case(target))
                })
                .or_else(|| {
                    target
                        .strip_prefix('#')
                        .and_then(|s| s.parse::<FeatureId>().ok())
                        .and_then(|id| doc.feature(id))
                })
                .map(|f| f.id);

            if let Some(fid) = resolved_id {
                columns.push(ColumnKind::Suppress(fid));
            } else {
                warnings.push(format!(
                    "Spalte '{col}' ignoriert: Feature '{target}' im Bauteil nicht gefunden"
                ));
                columns.push(ColumnKind::Ignored);
            }
        } else if col.starts_with('$') {
            warnings.push(format!("Unbekannte Systemspalte '{col}' ignoriert"));
            columns.push(ColumnKind::Ignored);
        } else {
            // Parameter column: match existing parameter name (preserving exact case if found).
            let canonical_name = doc
                .parameters
                .iter()
                .find(|p| p.name == col)
                .or_else(|| {
                    doc.parameters
                        .iter()
                        .find(|p| p.name.eq_ignore_ascii_case(col))
                })
                .map(|p| p.name.clone())
                .unwrap_or_else(|| col.to_string());

            if is_valid_param_name(&canonical_name) {
                mapped_param_names.insert(canonical_name.clone());
                columns.push(ColumnKind::Parameter(canonical_name));
            } else {
                warnings.push(format!(
                    "Ungültiger Parameter-Spaltenname '{col}' ignoriert"
                ));
                columns.push(ColumnKind::Ignored);
            }
        }
    }

    let Some(cfg_idx) = config_col_idx else {
        return Err(format!(
            "Erste Spalte muss 'ConfigName' sein (gefunden: '{}')",
            headers[0]
        ));
    };

    let mut staged_configs: Vec<PartConfiguration> = Vec::new();

    for (row_offset, line) in raw_lines[1..].iter().enumerate() {
        let row_num = row_offset + 2;
        let cells = parse_csv_line(line, delim);
        let config_name = cells
            .get(cfg_idx)
            .map(|s| s.trim())
            .unwrap_or("")
            .to_string();
        if config_name.is_empty() {
            warnings.push(format!(
                "Zeile {row_num} übersprungen: leerer Konfigurationsname"
            ));
            continue;
        }

        let mut parameter_overrides: HashMap<String, String> = HashMap::new();
        let mut material_override: Option<MaterialKind> = None;
        let mut suppressed_features: Vec<FeatureId> = Vec::new();

        for (col_idx, kind) in columns.iter().enumerate() {
            let cell = cells.get(col_idx).map(|s| s.trim()).unwrap_or("");
            match kind {
                ColumnKind::ConfigName | ColumnKind::Ignored => {}
                ColumnKind::Parameter(pname) => {
                    if !cell.is_empty() {
                        parameter_overrides.insert(pname.clone(), cell.to_string());
                    }
                }
                ColumnKind::Material => {
                    if !cell.is_empty() {
                        if let Some(mat) = MaterialKind::from_str_alias(cell) {
                            material_override = Some(mat);
                        } else {
                            warnings.push(format!(
                                "Zeile {row_num} ('{config_name}'): unbekanntes Material '{cell}' ignoriert"
                            ));
                        }
                    }
                }
                ColumnKind::Suppress(fid) => {
                    if let Some(is_sup) = parse_suppress_cell(cell) {
                        if is_sup && !suppressed_features.contains(fid) {
                            suppressed_features.push(*fid);
                        }
                    } else {
                        warnings.push(format!(
                            "Zeile {row_num} ('{config_name}'): ungültiger Unterdrückungswert '{cell}' (erwartet S/U oder 1/0)"
                        ));
                    }
                }
            }
        }

        // Validate every overridden parameter expression AND all downstream dependent parameters
        // and feature parameter bindings so a CSV row cannot break rebuilds downstream.
        let base_params: &[GlobalParameter] =
            if doc.config_baseline_captured || !doc.config_baseline_parameters.is_empty() {
                &doc.config_baseline_parameters
            } else {
                &doc.parameters
            };
        let (_, baseline_param_errs) = resolve_parameters(base_params);
        let baseline_broken_names: HashSet<String> =
            baseline_param_errs.into_iter().map(|(n, _)| n).collect();

        let mut test_params: Vec<GlobalParameter> = base_params.to_vec();
        for (pname, pexpr) in &parameter_overrides {
            if let Some(existing) = test_params.iter_mut().find(|p| p.name == *pname) {
                existing.expr = pexpr.clone();
            } else {
                test_params.push(GlobalParameter::new(pname, pexpr));
            }
        }
        let (resolved, param_errs) = resolve_parameters(&test_params);
        if let Some((bad_name, err)) = param_errs.into_iter().find(|(n, _)| {
            parameter_overrides.contains_key(n) || !baseline_broken_names.contains(n)
        }) {
            return Err(format!(
                "Zeile {row_num} ('{config_name}'): ungültiger Ausdruck oder Folge-Parameterfehler für '{bad_name}': {err}"
            ));
        }

        // Compute effective suppressed set (including parent->child cascade) for this configuration
        let mut eff_suppressed: HashSet<FeatureId> = suppressed_features.iter().copied().collect();
        for &sid in &suppressed_features {
            for cid in DependencyGraph::suppression_cascade(&doc.features, sid) {
                eff_suppressed.insert(cid);
            }
        }

        // Validate every parameter_binding on active features against the resolved configuration parameters
        for b in &doc.parameter_bindings {
            if eff_suppressed.contains(&b.feature_id) {
                continue;
            }
            match eval_expression(&b.expr, &resolved) {
                Ok(val) if val.is_finite() => {
                    let must_be_positive = matches!(
                        b.field.as_str(),
                        "depth_mm"
                            | "radius_mm"
                            | "distance_mm"
                            | "dist1_mm"
                            | "distance_1_mm"
                            | "dist2_mm"
                            | "distance_2_mm"
                            | "thickness_mm"
                            | "diameter_mm"
                            | "nominal_dia_mm"
                            | "pitch_mm"
                            | "length_mm"
                            | "bolt_circle_dia_mm"
                            | "hole_dia_mm"
                            | "height_mm"
                            | "outer_dia_mm"
                            | "width_mm"
                            | "bottom_dia_mm"
                            | "mid_dia_mm"
                            | "top_dia_mm"
                    );
                    if must_be_positive && val <= 0.0 {
                        return Err(format!(
                            "Zeile {row_num} ('{config_name}'): Parameterbindung '{}' ({}) ergibt ungültigen Wert {val:.4} <= 0",
                            b.field, b.expr
                        ));
                    }
                }
                Ok(val) => {
                    return Err(format!(
                        "Zeile {row_num} ('{config_name}'): Parameterbindung '{}' ({}) ergibt nicht-endlichen Wert ({val})",
                        b.field, b.expr
                    ));
                }
                Err(e) => {
                    return Err(format!(
                        "Zeile {row_num} ('{config_name}'): Parameterbindung '{}' ({}) fehlgeschlagen: {e}",
                        b.field, b.expr
                    ));
                }
            }
        }

        staged_configs.push(PartConfiguration {
            name: config_name,
            suppressed_features,
            parameter_overrides,
            material_override,
        });
    }

    if staged_configs.is_empty() {
        return Err("Keine gültigen Konfigurationszeilen gefunden".to_string());
    }

    let configs_imported = staged_configs.len();
    for cfg in staged_configs {
        if let Some(existing) = doc.configurations.iter_mut().find(|c| c.name == cfg.name) {
            *existing = cfg;
        } else {
            doc.configurations.push(cfg);
        }
    }

    Ok(DesignTableImportReport {
        configs_imported,
        parameters_mapped: mapped_param_names.len(),
        warnings,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn csv_design_table_roundtrip_and_config_switch_changes_solid_volume() {
        let mut doc = PartDocument::sample_hainbuch_flange();

        // 1) Export baseline CSV (no saved configurations yet -> single Standard row)
        let baseline_csv = export_configurations_csv(&doc);
        assert!(baseline_csv.starts_with("ConfigName,"));
        assert!(baseline_csv.contains("Flansch_D"));
        assert!(baseline_csv.contains("Flansch_H"));
        assert!(baseline_csv.contains("$MATERIAL"));

        // 2) Import multi-configuration CSV with different flange sizes, material, and fillet suppression
        let csv = "\
ConfigName,Flansch_D,Flansch_H,Nabe_H,$MATERIAL,\"$SUPPRESS:Verrundung1 (R1,0 mm)\"
DN110_Standard,110,18,28,42CrMo4,U
DN140_Heavy,140,24,34,Aluminum6061,S
";
        let report = import_configurations_csv(&mut doc, csv).expect("valid CSV import");
        assert_eq!(report.configs_imported, 2);
        assert_eq!(report.parameters_mapped, 3);
        assert!(
            report.warnings.is_empty(),
            "unexpected import warnings: {:?}",
            report.warnings
        );

        // 3) Export again -> must roundtrip both configs + suppression column
        let exported = export_configurations_csv(&doc);
        assert!(exported.contains("DN110_Standard"));
        assert!(exported.contains("DN140_Heavy"));
        assert!(exported.contains("Aluminum6061"));
        assert!(exported.contains("$SUPPRESS:Verrundung1 (R1,0 mm)"));

        // Re-import the exported CSV cleanly
        let mut doc_rt = PartDocument::sample_hainbuch_flange();
        let rt_report =
            import_configurations_csv(&mut doc_rt, &exported).expect("roundtrip import");
        assert_eq!(rt_report.configs_imported, 2);
        assert!(rt_report.warnings.is_empty());

        // 4) Switching between imported configurations must actually change 3D solid volume & material!
        assert!(doc_rt.activate_configuration("DN110_Standard"));
        assert_eq!(doc_rt.material, MaterialKind::AlloySteel42CrMo4);
        let out_small = doc_rt.rebuild(0.3);
        assert!(
            !out_small.has_errors(),
            "DN110 errors: {:?}",
            out_small.diagnostics
        );
        let vol_small = out_small.mass_props.volume_mm3;

        assert!(doc_rt.activate_configuration("DN140_Heavy"));
        assert_eq!(doc_rt.material, MaterialKind::Aluminum6061);
        let fillet_suppressed = doc_rt
            .features
            .iter()
            .find(|f| f.name.contains("Verrundung1"))
            .expect("fillet feature")
            .suppressed;
        assert!(fillet_suppressed, "DN140_Heavy should suppress Verrundung1");

        let out_large = doc_rt.rebuild(0.3);
        assert!(
            !out_large.has_errors(),
            "DN140 errors: {:?}",
            out_large.diagnostics
        );
        let vol_large = out_large.mass_props.volume_mm3;
        assert!(
            vol_large > vol_small * 1.5,
            "DN140_Heavy volume ({vol_large}) must be significantly larger than DN110_Standard ({vol_small})"
        );

        // 5) Invalid numeric expression must be rejected cleanly without mutating doc
        let bad_csv = "\
ConfigName,Flansch_D
Broken,100 + * ???
";
        let prev_count = doc_rt.configurations.len();
        assert!(import_configurations_csv(&mut doc_rt, bad_csv).is_err());
        assert_eq!(doc_rt.configurations.len(), prev_count);

        // 6) Downstream parameter error (division by zero in dependent param) & invalid negative
        // feature binding must both be rejected without mutating doc!
        let mut dep_doc = PartDocument::empty("DownstreamCheck");
        dep_doc.set_parameter("A", "10", "mm", "");
        dep_doc.set_parameter("B", "100 / A", "mm", "");
        let mut sk = hainbuch_sketch::Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, 20.0, 20.0, false);
        let sk_id = dep_doc.push_feature(
            "Sk",
            crate::FeatureKind::Sketch {
                plane: crate::PlaneRef::new(crate::BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        let boss_id = dep_doc.push_feature(
            "Boss",
            crate::FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 10.0,
                symmetric: false,
                reverse: false,
            },
        );
        dep_doc.bind_parameter(boss_id, "depth_mm", "A - 5");

        let div0_csv = "ConfigName,A\nDivZero,0\n";
        assert!(
            import_configurations_csv(&mut dep_doc, div0_csv).is_err(),
            "CSV causing downstream division-by-zero in parameter B must be rejected"
        );
        let neg_bind_csv = "ConfigName,A\nNegDepth,2\n";
        assert!(
            import_configurations_csv(&mut dep_doc, neg_bind_csv).is_err(),
            "CSV causing bound depth_mm <= 0 must be rejected"
        );
        assert!(dep_doc.configurations.is_empty());

        let valid_csv = "ConfigName,A\nValidRow,15\n";
        let ok = import_configurations_csv(&mut dep_doc, valid_csv).expect("valid row");
        assert_eq!(ok.configs_imported, 1);
    }
}
