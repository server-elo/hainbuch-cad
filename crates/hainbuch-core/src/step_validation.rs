//! CAx-IF Recommended Practices for STEP (ISO 10303-21 / AP214 / AP242) Geometric Validation Properties.
//!
//! Industrial CAD systems (NX, CATIA, SolidWorks, Creo, SolidCore) embed part-level
//! `PROPERTY_DEFINITION('geometric validation property', ...)` records stating the sender's exact
//! solid volume, surface area, and centroid.
//!
//! - [`parse_step_validation_properties`] reads those Part-21 records (converting m/inch to mm).
//! - [`verify_step_validation_properties`] compares them against OpenCASCADE-measured geometry on
//!   import, immediately flagging missing faces, uncut holes, or shifted assembly components.
//! - [`inject_step_validation_properties`] writes standards-compliant CAx-IF validation properties
//!   into Hainbuch CAD exported STEP files so downstream receivers can verify geometry integrity.

use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

/// Relative mismatch tolerance (0.1% — matching CAx-IF & SolidCore recommended practice).
pub const CAXIF_DEFAULT_REL_TOL: f64 = 1e-3;

/// One geometric validation quantity declared inside a STEP Part-21 file (normalized to mm).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum StepValidationQuantity {
    /// Solid volume (`volume measure`) in mm³.
    VolumeMm3(f64),
    /// Total solid surface area (`surface area measure`) in mm².
    SurfaceAreaMm2(f64),
    /// Outer shell wetted area (`wetted area measure`) in mm².
    WettedAreaMm2(f64),
    /// Independent open surface model area (`independent surface area measure`) in mm².
    SheetAreaMm2(f64),
    /// Solid centre of gravity (`centre point`) in mm.
    CentroidMm([f64; 3]),
    /// Surface model centre (`surface centre point`) in mm.
    SheetCentroidMm([f64; 3]),
}

/// One parsed CAx-IF validation entry extracted from a STEP file.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StatedValidationProperty {
    pub property_entity_id: u64,
    pub product_shape_entity_id: u64,
    pub quantity: StepValidationQuantity,
}

/// Verification status of CAx-IF geometric validation properties on an imported STEP solid.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum StepValidationStatus {
    /// STEP file contained CAx-IF validation properties and every checked quantity matched within tolerance.
    Verified,
    /// STEP file contained CAx-IF validation properties and one or more quantities disagreed beyond tolerance.
    Discrepancy,
    /// STEP file did not declare any CAx-IF geometric validation properties.
    NotPresent,
}

/// Detailed CAx-IF geometric validation report comparing STEP-stated properties against measured B-Rep geometry.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StepValidationReport {
    pub status: StepValidationStatus,
    pub stated_properties: Vec<StatedValidationProperty>,
    pub checked_count: usize,
    pub volume_rel_error: Option<f64>,
    pub surface_area_rel_error: Option<f64>,
    pub centroid_error_mm: Option<f64>,
    pub warnings: Vec<String>,
    pub summary_de: String,
}

#[derive(Debug, Clone)]
struct P21Entity {
    id: u64,
    kind: String,
    args_raw: String,
}

/// Strips STEP `/* ... */` block comments outside single-quoted string literals while
/// preserving multi-byte UTF-8 text losslessly.
fn strip_p21_comments(src: &str) -> String {
    let bytes = src.as_bytes();
    let mut out = Vec::with_capacity(bytes.len());
    let mut i = 0usize;
    let mut in_str = false;
    while i < bytes.len() {
        let b = bytes[i];
        if in_str {
            out.push(b);
            if b == b'\'' {
                if i + 1 < bytes.len() && bytes[i + 1] == b'\'' {
                    out.push(b'\'');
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
            out.push(b'\'');
            i += 1;
            continue;
        }
        if b == b'/' && i + 1 < bytes.len() && bytes[i + 1] == b'*' {
            i += 2;
            while i + 1 < bytes.len() && !(bytes[i] == b'*' && bytes[i + 1] == b'/') {
                i += 1;
            }
            i = (i + 2).min(bytes.len());
            out.push(b' ');
            continue;
        }
        out.push(b);
        i += 1;
    }
    String::from_utf8(out).unwrap_or_else(|e| String::from_utf8_lossy(e.as_bytes()).into_owned())
}

/// Finds ASCII `keyword` (case-insensitive) starting at byte offset `start` strictly OUTSIDE
/// single-quoted STEP string literals and `/* ... */` block comments.
fn find_p21_keyword_outside_strings(src: &str, keyword: &str, start: usize) -> Option<usize> {
    let bytes = src.as_bytes();
    let kw = keyword.as_bytes();
    if kw.is_empty() || start >= bytes.len() {
        return None;
    }
    let mut i = start;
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
        if b == b'/' && i + 1 < bytes.len() && bytes[i + 1] == b'*' {
            i += 2;
            while i + 1 < bytes.len() && !(bytes[i] == b'*' && bytes[i + 1] == b'/') {
                i += 1;
            }
            i = (i + 2).min(bytes.len());
            continue;
        }
        if i + kw.len() <= bytes.len() && bytes[i..i + kw.len()].eq_ignore_ascii_case(kw) {
            let prev_ok = i == 0 || !bytes[i - 1].is_ascii_alphanumeric() && bytes[i - 1] != b'_';
            if prev_ok {
                return Some(i);
            }
        }
        i += 1;
    }
    None
}

/// Parses the `DATA; ... ENDSEC;` entity table of a STEP Part-21 exchange string.
fn parse_p21_entities(step_text: &str) -> BTreeMap<u64, P21Entity> {
    let clean = strip_p21_comments(step_text);
    let mut map = BTreeMap::new();
    // Locate `DATA;` section outside strings/comments
    let data_start = find_p21_keyword_outside_strings(&clean, "DATA;", 0).map_or(0, |p| p + 5);
    let data_end =
        find_p21_keyword_outside_strings(&clean, "ENDSEC;", data_start).unwrap_or(clean.len());
    let section = &clean[data_start..data_end];

    // Split into `;`-terminated statements respecting single-quoted strings
    let mut stmt = String::new();
    let mut in_str = false;
    let chars: Vec<char> = section.chars().collect();
    let mut idx = 0usize;
    while idx < chars.len() {
        let ch = chars[idx];
        if in_str {
            stmt.push(ch);
            if ch == '\'' {
                if idx + 1 < chars.len() && chars[idx + 1] == '\'' {
                    stmt.push('\'');
                    idx += 2;
                    continue;
                }
                in_str = false;
            }
            idx += 1;
            continue;
        }
        if ch == '\'' {
            in_str = true;
            stmt.push(ch);
            idx += 1;
            continue;
        }
        if ch == ';' {
            if let Some(ent) = parse_single_p21_statement(&stmt) {
                map.insert(ent.id, ent);
            }
            stmt.clear();
            idx += 1;
            continue;
        }
        stmt.push(ch);
        idx += 1;
    }
    map
}

fn parse_single_p21_statement(raw: &str) -> Option<P21Entity> {
    let s = raw.trim();
    let rest = s.strip_prefix('#')?;
    let eq_pos = rest.find('=')?;
    let id: u64 = rest[..eq_pos].trim().parse().ok()?;
    let rhs = rest[eq_pos + 1..].trim();
    // Handle both simple `ENTITY(...)` and complex `(ENTITY_A(...) ENTITY_B(...))`
    if rhs.starts_with('(') {
        return Some(P21Entity {
            id,
            kind: "__COMPLEX__".into(),
            args_raw: rhs.to_string(),
        });
    }
    let open = rhs.find('(')?;
    let close = rhs.rfind(')')?;
    if close < open {
        return None;
    }
    let kind = rhs[..open].trim().to_ascii_uppercase();
    let args_raw = rhs[open + 1..close].trim().to_string();
    Some(P21Entity { id, kind, args_raw })
}

/// Splits top-level comma-separated arguments inside a Part-21 parameter list.
fn split_p21_args(s: &str) -> Vec<String> {
    let mut out = Vec::new();
    let mut cur = String::new();
    let mut depth = 0i32;
    let mut in_str = false;
    let chars: Vec<char> = s.chars().collect();
    let mut i = 0usize;
    while i < chars.len() {
        let ch = chars[i];
        if in_str {
            cur.push(ch);
            if ch == '\'' {
                if i + 1 < chars.len() && chars[i + 1] == '\'' {
                    cur.push('\'');
                    i += 2;
                    continue;
                }
                in_str = false;
            }
            i += 1;
            continue;
        }
        match ch {
            '\'' => {
                in_str = true;
                cur.push(ch);
            }
            '(' => {
                depth += 1;
                cur.push(ch);
            }
            ')' => {
                depth = (depth - 1).max(0);
                cur.push(ch);
            }
            ',' if depth == 0 => {
                out.push(cur.trim().to_string());
                cur.clear();
            }
            _ => cur.push(ch),
        }
        i += 1;
    }
    let tail = cur.trim();
    if !tail.is_empty() || !out.is_empty() {
        out.push(tail.to_string());
    }
    out
}

fn parse_p21_string(token: &str) -> Option<String> {
    let t = token.trim();
    if t.len() >= 2 && t.starts_with('\'') && t.ends_with('\'') {
        Some(t[1..t.len() - 1].replace("''", "'"))
    } else {
        None
    }
}

fn parse_p21_ref(token: &str) -> Option<u64> {
    token.trim().strip_prefix('#')?.trim().parse().ok()
}

fn parse_p21_ref_list(token: &str) -> Vec<u64> {
    let t = token.trim();
    let inner = t
        .strip_prefix('(')
        .and_then(|r| r.strip_suffix(')'))
        .unwrap_or(t);
    split_p21_args(inner)
        .into_iter()
        .filter_map(|item| parse_p21_ref(&item))
        .collect()
}

fn parse_p21_f64(token: &str) -> Option<f64> {
    let t = token.trim();
    // Unwrap typed STEP measure literals like `VOLUME_MEASURE(1234.5)` or `LENGTH_MEASURE(25.4)`
    let num_str = if let (Some(o), Some(c)) = (t.find('('), t.rfind(')')) {
        if c > o {
            t[o + 1..c].trim()
        } else {
            t
        }
    } else {
        t
    };
    let v: f64 = num_str.parse().ok()?;
    v.is_finite().then_some(v)
}

/// Extracts SI prefix multiplier (relative to base unit = `1.0`) from a STEP `SI_UNIT(prefix, name)` clause.
fn parse_si_unit_args(text_up: &str) -> Option<(f64, String)> {
    let pos = text_up.find("SI_UNIT")?;
    let after = &text_up[pos + 7..];
    let open = after.find('(')?;
    let close = after[open + 1..].find(')')?;
    let inner = &after[open + 1..open + 1 + close];
    let args = split_p21_args(inner);
    if args.len() < 2 {
        return None;
    }
    let prefix = args[0].trim();
    let name = args[1].trim().to_string();
    let mult = match prefix {
        "$" | "*" | "" => 1.0,
        ".MILLI." => 1e-3,
        ".CENTI." => 1e-2,
        ".DECI." => 1e-1,
        ".MICRO." => 1e-6,
        ".NANO." => 1e-9,
        ".KILO." => 1e3,
        _ => return None,
    };
    Some((mult, name))
}

/// Extracts `#ref` list from a `GLOBAL_UNIT_ASSIGNED_CONTEXT((#u1, #u2, ...))` clause regardless of spacing.
fn extract_global_unit_refs(ent: &P21Entity) -> Vec<u64> {
    let raw = if ent.kind == "GLOBAL_UNIT_ASSIGNED_CONTEXT" {
        ent.args_raw.as_str()
    } else if ent.kind == "__COMPLEX__" {
        let up = ent.args_raw.to_ascii_uppercase();
        let Some(pos) = up.find("GLOBAL_UNIT_ASSIGNED_CONTEXT") else {
            return Vec::new();
        };
        let after = &ent.args_raw[pos + "GLOBAL_UNIT_ASSIGNED_CONTEXT".len()..];
        let Some(o1) = after.find('(') else {
            return Vec::new();
        };
        let rest1 = &after[o1 + 1..];
        let Some(o2) = rest1.find('(') else {
            return Vec::new();
        };
        let rest2 = &rest1[o2 + 1..];
        let Some(c2) = rest2.find(')') else {
            return Vec::new();
        };
        &rest2[..c2]
    } else {
        return Vec::new();
    };
    parse_p21_ref_list(raw)
}

/// Resolves length unit factor (in mm per file unit) from a STEP unit or representation context entity.
fn resolve_length_scale_mm(entities: &BTreeMap<u64, P21Entity>, ctx_or_unit_id: u64) -> f64 {
    let Some(ent) = entities.get(&ctx_or_unit_id) else {
        return 1.0;
    };
    let text_up = format!("{}({})", ent.kind, ent.args_raw).to_ascii_uppercase();
    if let Some((prefix_mult, unit_name)) = parse_si_unit_args(&text_up) {
        if unit_name == ".METRE." {
            return 1000.0 * prefix_mult;
        }
    }
    if text_up.contains("CONVERSION_BASED_UNIT") {
        if text_up.contains("'INCH'") {
            return 25.4;
        }
        if text_up.contains("'FOOT'") {
            return 304.8;
        }
    }
    for uid in extract_global_unit_refs(ent) {
        if uid == ctx_or_unit_id {
            continue;
        }
        let s = resolve_length_scale_mm(entities, uid);
        if (s - 1.0).abs() > 1e-9 {
            return s;
        }
    }
    1.0
}

/// Resolves an explicit unit scale (length_mm, area_mm2, vol_mm3) attached to a `MEASURE_REPRESENTATION_ITEM`.
fn resolve_measure_unit_scale(
    entities: &BTreeMap<u64, P21Entity>,
    unit_ref_id: u64,
    default_len_mm: f64,
    power: i32,
) -> f64 {
    let Some(ent) = entities.get(&unit_ref_id) else {
        return default_len_mm.powi(power);
    };
    let up = format!("{}({})", ent.kind, ent.args_raw).to_ascii_uppercase();
    if let Some((prefix_mult, unit_name)) = parse_si_unit_args(&up) {
        if unit_name == ".CUBIC_METRE." {
            // 1 m^3 = 1e9 mm^3; SI prefix applies directly to cubic metre (e.g. .MILLI. = 1e-3 m^3 = 1e6 mm^3)
            return 1e9 * prefix_mult;
        }
        if unit_name == ".SQUARE_METRE." {
            // 1 m^2 = 1e6 mm^2; SI prefix applies directly to square metre (e.g. .MILLI. = 1e-3 m^2 = 1e3 mm^2)
            return 1e6 * prefix_mult;
        }
        if unit_name == ".METRE." {
            return (1000.0 * prefix_mult).powi(power);
        }
    }
    if up.contains("CONVERSION_BASED_UNIT") {
        if up.contains("'INCH'") {
            return 25.4_f64.powi(power);
        }
        if up.contains("'FOOT'") {
            return 304.8_f64.powi(power);
        }
    }
    if ent.kind == "DERIVED_UNIT" {
        let args = split_p21_args(&ent.args_raw);
        if let Some(elems_raw) = args.first() {
            for elem_id in parse_p21_ref_list(elems_raw) {
                if let Some(elem) = entities.get(&elem_id) {
                    if elem.kind == "DERIVED_UNIT_ELEMENT" {
                        let eargs = split_p21_args(&elem.args_raw);
                        if let Some(u_id) = eargs.first().and_then(|s| parse_p21_ref(s)) {
                            let exp = eargs
                                .get(1)
                                .and_then(|s| parse_p21_f64(s))
                                .unwrap_or(power as f64)
                                .round() as i32;
                            let base_len = resolve_length_scale_mm(entities, u_id);
                            return base_len.powi(exp.max(1));
                        }
                    }
                }
            }
        }
    }
    default_len_mm.powi(power)
}

/// Parses all CAx-IF geometric validation properties declared in a STEP Part-21 text.
pub fn parse_step_validation_properties(step_text: &str) -> Vec<StatedValidationProperty> {
    let entities = parse_p21_entities(step_text);
    let mut out = Vec::new();
    let mut seen: BTreeSet<(u64, u64)> = BTreeSet::new();

    for ent in entities.values() {
        if ent.kind != "PROPERTY_DEFINITION_REPRESENTATION" {
            continue;
        }
        let args = split_p21_args(&ent.args_raw);
        let (Some(prop_id), Some(rep_id)) = (
            args.first().and_then(|a| parse_p21_ref(a)),
            args.get(1).and_then(|a| parse_p21_ref(a)),
        ) else {
            continue;
        };
        let Some(prop) = entities.get(&prop_id) else {
            continue;
        };
        if prop.kind != "PROPERTY_DEFINITION" {
            continue;
        }
        let pargs = split_p21_args(&prop.args_raw);
        let is_gvp = pargs
            .first()
            .and_then(|a| parse_p21_string(a))
            .is_some_and(|name| {
                name.trim()
                    .eq_ignore_ascii_case("geometric validation property")
            });
        if !is_gvp {
            continue;
        }
        let shape_id = pargs.get(2).and_then(|a| parse_p21_ref(a)).unwrap_or(0);
        let Some(rep) = entities.get(&rep_id) else {
            continue;
        };
        if rep.kind != "REPRESENTATION" && rep.kind != "SHAPE_REPRESENTATION" {
            continue;
        }
        let rargs = split_p21_args(&rep.args_raw);
        let item_ids = rargs
            .get(1)
            .map(|a| parse_p21_ref_list(a))
            .unwrap_or_default();
        let ctx_len_mm = rargs
            .get(2)
            .and_then(|a| parse_p21_ref(a))
            .map_or(1.0, |cid| resolve_length_scale_mm(&entities, cid));

        for item_id in item_ids {
            if !seen.insert((shape_id, item_id)) {
                continue;
            }
            let Some(item) = entities.get(&item_id) else {
                continue;
            };
            let quantity = match item.kind.as_str() {
                "MEASURE_REPRESENTATION_ITEM" => {
                    let iargs = split_p21_args(&item.args_raw);
                    let name = iargs
                        .first()
                        .and_then(|a| parse_p21_string(a))
                        .unwrap_or_default()
                        .trim()
                        .to_ascii_lowercase();
                    let val = iargs.get(1).and_then(|a| parse_p21_f64(a));
                    let unit_id = iargs.get(2).and_then(|a| parse_p21_ref(a));
                    match (name.as_str(), val) {
                        ("volume measure", Some(v)) => {
                            let scale = unit_id.map_or(ctx_len_mm.powi(3), |u| {
                                resolve_measure_unit_scale(&entities, u, ctx_len_mm, 3)
                            });
                            Some(StepValidationQuantity::VolumeMm3(v * scale))
                        }
                        ("surface area measure", Some(v)) => {
                            let scale = unit_id.map_or(ctx_len_mm.powi(2), |u| {
                                resolve_measure_unit_scale(&entities, u, ctx_len_mm, 2)
                            });
                            Some(StepValidationQuantity::SurfaceAreaMm2(v * scale))
                        }
                        ("wetted area measure", Some(v)) => {
                            let scale = unit_id.map_or(ctx_len_mm.powi(2), |u| {
                                resolve_measure_unit_scale(&entities, u, ctx_len_mm, 2)
                            });
                            Some(StepValidationQuantity::WettedAreaMm2(v * scale))
                        }
                        ("independent surface area measure", Some(v)) => {
                            let scale = unit_id.map_or(ctx_len_mm.powi(2), |u| {
                                resolve_measure_unit_scale(&entities, u, ctx_len_mm, 2)
                            });
                            Some(StepValidationQuantity::SheetAreaMm2(v * scale))
                        }
                        _ => None,
                    }
                }
                "CARTESIAN_POINT" => {
                    let iargs = split_p21_args(&item.args_raw);
                    let name = iargs
                        .first()
                        .and_then(|a| parse_p21_string(a))
                        .unwrap_or_default()
                        .trim()
                        .to_ascii_lowercase();
                    let coords_raw = iargs.get(1).map(String::as_str).unwrap_or("");
                    let inner = coords_raw
                        .trim()
                        .strip_prefix('(')
                        .and_then(|r| r.strip_suffix(')'))
                        .unwrap_or(coords_raw);
                    let nums: Vec<f64> = split_p21_args(inner)
                        .into_iter()
                        .filter_map(|x| parse_p21_f64(&x))
                        .collect();
                    if nums.len() == 3 {
                        let p = [
                            nums[0] * ctx_len_mm,
                            nums[1] * ctx_len_mm,
                            nums[2] * ctx_len_mm,
                        ];
                        match name.as_str() {
                            "centre point" | "center point" => {
                                Some(StepValidationQuantity::CentroidMm(p))
                            }
                            "surface centre point" | "surface center point" => {
                                Some(StepValidationQuantity::SheetCentroidMm(p))
                            }
                            _ => None,
                        }
                    } else {
                        None
                    }
                }
                _ => None,
            };
            if let Some(q) = quantity {
                out.push(StatedValidationProperty {
                    property_entity_id: prop_id,
                    product_shape_entity_id: shape_id,
                    quantity: q,
                });
            }
        }
    }

    out
}

/// Verifies STEP-declared CAx-IF geometric validation properties against measured OpenCASCADE solid properties.
pub fn verify_step_validation_properties(
    step_text: &str,
    measured_vol_mm3: f64,
    measured_area_mm2: f64,
    measured_cog_mm: [f64; 3],
    char_len_mm: f64,
    rel_tol: f64,
) -> StepValidationReport {
    let stated = parse_step_validation_properties(step_text);
    if stated.is_empty() {
        return StepValidationReport {
            status: StepValidationStatus::NotPresent,
            stated_properties: Vec::new(),
            checked_count: 0,
            volume_rel_error: None,
            surface_area_rel_error: None,
            centroid_error_mm: None,
            warnings: Vec::new(),
            summary_de: "STEP-Datei enthaelt keine CAx-IF Geometric Validation Properties".into(),
        };
    }

    let tol = if rel_tol.is_finite() && rel_tol > 0.0 {
        rel_tol
    } else {
        CAXIF_DEFAULT_REL_TOL
    };
    let char_l = if char_len_mm.is_finite() && char_len_mm > 1e-6 {
        char_len_mm
    } else {
        1.0
    };

    let mut warnings = Vec::new();
    let mut checked_count = 0usize;
    let mut vol_err_opt: Option<f64> = None;
    let mut area_err_opt: Option<f64> = None;
    let mut cog_err_opt: Option<f64> = None;

    for prop in &stated {
        match prop.quantity {
            StepValidationQuantity::VolumeMm3(stated_v) => {
                checked_count += 1;
                let denom = stated_v.abs().max(measured_vol_mm3.abs()).max(1e-9);
                let rel = (measured_vol_mm3 - stated_v).abs() / denom;
                vol_err_opt = Some(if rel.is_finite() {
                    vol_err_opt.map_or(rel, |prev| prev.max(rel))
                } else {
                    f64::INFINITY
                });
                if !measured_vol_mm3.is_finite() || !rel.is_finite() || rel > tol {
                    warnings.push(format!(
                        "CAx-IF Volumen-Abweichung {:.3}% (STEP-Soll {:.3} mm³, OCCT-Ist {:.3} mm³ > Limit {:.3}%)",
                        rel * 100.0,
                        stated_v,
                        measured_vol_mm3,
                        tol * 100.0
                    ));
                }
            }
            StepValidationQuantity::SurfaceAreaMm2(stated_a)
            | StepValidationQuantity::WettedAreaMm2(stated_a) => {
                checked_count += 1;
                let denom = stated_a.abs().max(measured_area_mm2.abs()).max(1e-9);
                let rel = (measured_area_mm2 - stated_a).abs() / denom;
                area_err_opt = Some(if rel.is_finite() {
                    area_err_opt.map_or(rel, |prev| prev.max(rel))
                } else {
                    f64::INFINITY
                });
                if !measured_area_mm2.is_finite() || !rel.is_finite() || rel > tol {
                    warnings.push(format!(
                        "CAx-IF Oberflaechen-Abweichung {:.3}% (STEP-Soll {:.3} mm², OCCT-Ist {:.3} mm² > Limit {:.3}%)",
                        rel * 100.0,
                        stated_a,
                        measured_area_mm2,
                        tol * 100.0
                    ));
                }
            }
            StepValidationQuantity::CentroidMm(stated_c) => {
                checked_count += 1;
                let dx = measured_cog_mm[0] - stated_c[0];
                let dy = measured_cog_mm[1] - stated_c[1];
                let dz = measured_cog_mm[2] - stated_c[2];
                let dist = (dx * dx + dy * dy + dz * dz).sqrt();
                cog_err_opt = Some(if dist.is_finite() {
                    cog_err_opt.map_or(dist, |prev| prev.max(dist))
                } else {
                    f64::INFINITY
                });
                let limit_mm = tol * char_l;
                if !measured_cog_mm.iter().all(|v| v.is_finite())
                    || !dist.is_finite()
                    || dist > limit_mm
                {
                    warnings.push(format!(
                        "CAx-IF Schwerpunkt-Abweichung {:.4} mm (STEP-Soll [{:.3}, {:.3}, {:.3}] vs OCCT-Ist [{:.3}, {:.3}, {:.3}] > Limit {:.4} mm)",
                        dist,
                        stated_c[0],
                        stated_c[1],
                        stated_c[2],
                        measured_cog_mm[0],
                        measured_cog_mm[1],
                        measured_cog_mm[2],
                        limit_mm
                    ));
                }
            }
            StepValidationQuantity::SheetAreaMm2(_)
            | StepValidationQuantity::SheetCentroidMm(_) => {}
        }
    }

    let status = if checked_count == 0 {
        StepValidationStatus::NotPresent
    } else if warnings.is_empty() {
        StepValidationStatus::Verified
    } else {
        StepValidationStatus::Discrepancy
    };

    let summary_de = match status {
        StepValidationStatus::Verified => format!(
            "CAx-IF STEP Validation PASS ({checked_count} Eigenschaften verifiziert; dV={:.4}%, dA={:.4}%, dCoG={:.4} mm)",
            vol_err_opt.unwrap_or(0.0) * 100.0,
            area_err_opt.unwrap_or(0.0) * 100.0,
            cog_err_opt.unwrap_or(0.0)
        ),
        StepValidationStatus::Discrepancy => format!(
            "CAx-IF STEP Validation ABWEICHUNG ({} Befunde von {checked_count} Eigenschaften): {}",
            warnings.len(),
            warnings.first().map(String::as_str).unwrap_or("")
        ),
        StepValidationStatus::NotPresent => {
            "STEP-Datei enthaelt keine pruefbaren CAx-IF Solid-Eigenschaften".into()
        }
    };

    StepValidationReport {
        status,
        stated_properties: stated,
        checked_count,
        volume_rel_error: vol_err_opt,
        surface_area_rel_error: area_err_opt,
        centroid_error_mm: cog_err_opt,
        warnings,
        summary_de,
    }
}

/// Injects standards-compliant CAx-IF Geometric Validation Properties (`volume measure`,
/// `surface area measure`, `centre point`) into an exported STEP Part-21 text.
///
/// The injected entities link cleanly to the file's existing `PRODUCT_DEFINITION_SHAPE` and
/// geometric `REPRESENTATION_CONTEXT` (in mm), using strictly fresh sequential `#id`s before
/// the `DATA;` section's `ENDSEC;`.
pub fn inject_step_validation_properties(
    step_text: &str,
    vol_mm3: f64,
    area_mm2: f64,
    cog_mm: [f64; 3],
) -> Result<String, String> {
    if !vol_mm3.is_finite()
        || vol_mm3 <= 0.0
        || !area_mm2.is_finite()
        || area_mm2 <= 0.0
        || !cog_mm.iter().all(|v| v.is_finite())
    {
        return Err("Ungueltige Massen-/Volumeneigenschaften fuer CAx-IF STEP-Export".into());
    }

    let entities = parse_p21_entities(step_text);
    if entities.is_empty() {
        return Err("STEP-Datei enthaelt keine gueltige DATA-Sektion".into());
    }
    // Avoid double-injection if CAx-IF validation properties already exist
    if !parse_step_validation_properties(step_text).is_empty() {
        return Ok(step_text.to_string());
    }

    let max_id = entities.keys().next_back().copied().unwrap_or(0);
    let pds_id = entities
        .values()
        .find(|e| e.kind == "PRODUCT_DEFINITION_SHAPE")
        .map(|e| e.id)
        .ok_or_else(|| "Keine PRODUCT_DEFINITION_SHAPE in STEP-Datei gefunden".to_string())?;
    let ctx_id = entities
        .values()
        .find(|e| {
            e.kind == "GEOMETRIC_REPRESENTATION_CONTEXT"
                || (e.kind == "__COMPLEX__"
                    && e.args_raw
                        .to_ascii_uppercase()
                        .contains("GEOMETRIC_REPRESENTATION_CONTEXT"))
        })
        .map(|e| e.id)
        .ok_or_else(|| {
            "Kein GEOMETRIC_REPRESENTATION_CONTEXT in STEP-Datei gefunden".to_string()
        })?;

    // Locate the `ENDSEC;` that closes `DATA;` strictly outside string literals and comments
    let data_pos = find_p21_keyword_outside_strings(step_text, "DATA;", 0)
        .ok_or_else(|| "DATA;-Abschnitt in STEP-Datei fehlt".to_string())?;
    let insert_at = find_p21_keyword_outside_strings(step_text, "ENDSEC;", data_pos + 5)
        .ok_or_else(|| "ENDSEC; in DATA-Abschnitt der STEP-Datei fehlt".to_string())?;

    // Convert centroid from mm into the file's representation context length unit (e.g. mm, m, inch)
    let ctx_len_scale_mm = resolve_length_scale_mm(&entities, ctx_id);
    let inv_ctx_scale = if ctx_len_scale_mm.is_finite() && ctx_len_scale_mm > 1e-12 {
        1.0 / ctx_len_scale_mm
    } else {
        1.0
    };
    let cog_ctx = [
        cog_mm[0] * inv_ctx_scale,
        cog_mm[1] * inv_ctx_scale,
        cog_mm[2] * inv_ctx_scale,
    ];

    let id_len_unit = max_id + 1;
    let id_area_elem = max_id + 2;
    let id_area_unit = max_id + 3;
    let id_vol_elem = max_id + 4;
    let id_vol_unit = max_id + 5;
    let id_vol_item = max_id + 6;
    let id_area_item = max_id + 7;
    let id_cog_item = max_id + 8;
    let id_rep = max_id + 9;
    let id_prop = max_id + 10;
    let id_pdr = max_id + 11;

    let block = format!(
        "#{id_len_unit} = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
         #{id_area_elem} = DERIVED_UNIT_ELEMENT(#{id_len_unit},2.0);\n\
         #{id_area_unit} = DERIVED_UNIT((#{id_area_elem}));\n\
         #{id_vol_elem} = DERIVED_UNIT_ELEMENT(#{id_len_unit},3.0);\n\
         #{id_vol_unit} = DERIVED_UNIT((#{id_vol_elem}));\n\
         #{id_vol_item} = MEASURE_REPRESENTATION_ITEM('volume measure',VOLUME_MEASURE({vol_mm3:.6}),#{id_vol_unit});\n\
         #{id_area_item} = MEASURE_REPRESENTATION_ITEM('surface area measure',AREA_MEASURE({area_mm2:.6}),#{id_area_unit});\n\
         #{id_cog_item} = CARTESIAN_POINT('centre point',({:.6},{:.6},{:.6}));\n\
         #{id_rep} = REPRESENTATION('geometric validation property',(#{id_vol_item},#{id_area_item},#{id_cog_item}),#{ctx_id});\n\
         #{id_prop} = PROPERTY_DEFINITION('geometric validation property','Hainbuch CAD CAx-IF GVP',#{pds_id});\n\
         #{id_pdr} = PROPERTY_DEFINITION_REPRESENTATION(#{id_prop},#{id_rep});\n",
        cog_ctx[0], cog_ctx[1], cog_ctx[2]
    );

    let mut out = String::with_capacity(step_text.len() + block.len() + 16);
    out.push_str(&step_text[..insert_at]);
    if !out.ends_with('\n') {
        out.push('\n');
    }
    out.push_str(&block);
    out.push_str(&step_text[insert_at..]);
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    const SAMPLE_STEP: &str = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));\nENDSEC;\nDATA;\n#1 = PRODUCT_DEFINITION_SHAPE('','',#2);\n#3 = ( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#4)) REPRESENTATION_CONTEXT('','3D') );\n#4 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\nENDSEC;\nEND-ISO-10303-21;\n";

    #[test]
    fn inject_and_verify_caxif_roundtrip_and_detect_discrepancy() {
        let injected =
            inject_step_validation_properties(SAMPLE_STEP, 125_000.0, 15_000.0, [10.0, 20.0, -5.0])
                .unwrap();
        let ok_rep = verify_step_validation_properties(
            &injected,
            125_010.0,
            15_002.0,
            [10.005, 19.998, -5.002],
            50.0,
            CAXIF_DEFAULT_REL_TOL,
        );
        assert_eq!(ok_rep.status, StepValidationStatus::Verified);
        assert_eq!(ok_rep.checked_count, 3);
        assert!(ok_rep.warnings.is_empty());

        // Missing hole / lost face changes volume by 5% -> Discrepancy!
        let bad_rep = verify_step_validation_properties(
            &injected,
            131_250.0,
            15_000.0,
            [10.0, 20.0, -5.0],
            50.0,
            CAXIF_DEFAULT_REL_TOL,
        );
        assert_eq!(bad_rep.status, StepValidationStatus::Discrepancy);
        assert!(bad_rep.volume_rel_error.unwrap() > 0.04);
        assert!(!bad_rep.warnings.is_empty());
    }
}
