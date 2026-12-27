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

/// Finds a Part-21 section marker (`DATA;` or `ENDSEC;`) with optional whitespace and
/// `/* ... */` comments between keyword and `;`, strictly OUTSIDE single-quoted string literals
/// and block comments. Returns `(keyword_start, offset_after_semicolon)`.
fn find_p21_section_marker_outside_strings(
    src: &str,
    keyword: &str,
    start: usize,
) -> Option<(usize, usize)> {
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
            let prev_ok = i == 0 || (!bytes[i - 1].is_ascii_alphanumeric() && bytes[i - 1] != b'_');
            if prev_ok {
                let mut j = i + kw.len();
                let next_ok =
                    j >= bytes.len() || (!bytes[j].is_ascii_alphanumeric() && bytes[j] != b'_');
                if next_ok {
                    while j < bytes.len() {
                        if bytes[j].is_ascii_whitespace() {
                            j += 1;
                            continue;
                        }
                        if bytes[j] == b'/' && j + 1 < bytes.len() && bytes[j + 1] == b'*' {
                            j += 2;
                            while j + 1 < bytes.len() && !(bytes[j] == b'*' && bytes[j + 1] == b'/')
                            {
                                j += 1;
                            }
                            j = (j + 2).min(bytes.len());
                            continue;
                        }
                        break;
                    }
                    if j < bytes.len() && bytes[j] == b';' {
                        return Some((i, j + 1));
                    }
                }
            }
        }
        i += 1;
    }
    None
}

/// Extracts the exact balanced parenthesized argument slice immediately following `keyword`
/// (case-insensitive, outside single-quoted STEP string literals).
fn extract_clause_paren_inner<'a>(src: &'a str, keyword: &str) -> Option<&'a str> {
    let bytes = src.as_bytes();
    let kw = keyword.as_bytes();
    if kw.is_empty() {
        return None;
    }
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
        if i + kw.len() <= bytes.len() && bytes[i..i + kw.len()].eq_ignore_ascii_case(kw) {
            let prev_ok = i == 0 || (!bytes[i - 1].is_ascii_alphanumeric() && bytes[i - 1] != b'_');
            let mut j = i + kw.len();
            let next_ok =
                j >= bytes.len() || (!bytes[j].is_ascii_alphanumeric() && bytes[j] != b'_');
            if prev_ok && next_ok {
                while j < bytes.len() && bytes[j].is_ascii_whitespace() {
                    j += 1;
                }
                if j < bytes.len() && bytes[j] == b'(' {
                    let inner_start = j + 1;
                    let mut depth = 1i32;
                    let mut k = inner_start;
                    let mut k_in_str = false;
                    while k < bytes.len() {
                        let c = bytes[k];
                        if k_in_str {
                            if c == b'\'' {
                                if k + 1 < bytes.len() && bytes[k + 1] == b'\'' {
                                    k += 2;
                                    continue;
                                }
                                k_in_str = false;
                            }
                            k += 1;
                            continue;
                        }
                        match c {
                            b'\'' => k_in_str = true,
                            b'(' => depth += 1,
                            b')' => {
                                depth -= 1;
                                if depth == 0 {
                                    return Some(&src[inner_start..k]);
                                }
                            }
                            _ => {}
                        }
                        k += 1;
                    }
                    return None;
                }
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
    // Locate `DATA;` section outside strings/comments (supporting `DATA ;` / `DATA\n;`)
    let data_start =
        find_p21_section_marker_outside_strings(&clean, "DATA", 0).map_or(0, |(_, end)| end);
    let data_end = find_p21_section_marker_outside_strings(&clean, "ENDSEC", data_start)
        .map_or(clean.len(), |(pos, _)| pos);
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

/// Extracts `#ref` list strictly from a `GLOBAL_UNIT_ASSIGNED_CONTEXT((#u1, #u2, ...))` clause
/// using balanced quote-aware parenthesis matching (never leaks into sibling clauses).
fn extract_global_unit_refs(ent: &P21Entity) -> Vec<u64> {
    let raw = if ent.kind == "GLOBAL_UNIT_ASSIGNED_CONTEXT" {
        ent.args_raw.as_str()
    } else if ent.kind == "__COMPLEX__" {
        let Some(inner) = extract_clause_paren_inner(&ent.args_raw, "GLOBAL_UNIT_ASSIGNED_CONTEXT")
        else {
            return Vec::new();
        };
        inner
    } else {
        return Vec::new();
    };
    parse_p21_ref_list(raw)
}

/// Extracts `(factor, base_unit_ref)` from a simple or `__COMPLEX__` `MEASURE_WITH_UNIT` entity.
fn extract_measure_with_unit_args(mwu: &P21Entity) -> Option<(f64, u64)> {
    let raw = if mwu.kind == "__COMPLEX__" {
        extract_clause_paren_inner(&mwu.args_raw, "MEASURE_WITH_UNIT")
            .or_else(|| extract_clause_paren_inner(&mwu.args_raw, "LENGTH_MEASURE_WITH_UNIT"))
            .or_else(|| extract_clause_paren_inner(&mwu.args_raw, "AREA_MEASURE_WITH_UNIT"))
            .or_else(|| extract_clause_paren_inner(&mwu.args_raw, "VOLUME_MEASURE_WITH_UNIT"))?
    } else {
        mwu.args_raw.as_str()
    };
    let margs = split_p21_args(raw);
    let factor = margs.first().and_then(|a| parse_p21_f64(a))?;
    let base_ref = margs.get(1).and_then(|a| parse_p21_ref(a))?;
    (factor.is_finite() && factor > 0.0).then_some((factor, base_ref))
}

/// Resolves a `CONVERSION_BASED_UNIT` conversion factor to mm (or mm^2/mm^3 for direct
/// `AREA_UNIT`/`VOLUME_UNIT` conversion units), following its referenced `MEASURE_WITH_UNIT`
/// entity with quote-aware parsing and strict cycle detection.
fn resolve_conversion_based_unit_scale(
    entities: &BTreeMap<u64, P21Entity>,
    ent: &P21Entity,
    power: i32,
    visited: &mut BTreeSet<u64>,
) -> Result<f64, String> {
    let raw = if ent.kind == "CONVERSION_BASED_UNIT" {
        ent.args_raw.as_str()
    } else if ent.kind == "__COMPLEX__" {
        extract_clause_paren_inner(&ent.args_raw, "CONVERSION_BASED_UNIT")
            .unwrap_or(ent.args_raw.as_str())
    } else {
        ent.args_raw.as_str()
    };
    let up = format!("{}({})", ent.kind, ent.args_raw).to_ascii_uppercase();
    let is_area_unit = up.contains("AREA_UNIT") && !up.contains("LENGTH_UNIT");
    let is_vol_unit = up.contains("VOLUME_UNIT") && !up.contains("LENGTH_UNIT");
    if is_area_unit && power != 2 {
        return Err(format!(
            "Inkompatible STEP-AREA_UNIT CONVERSION_BASED_UNIT #{} fuer Dimension ^{power}",
            ent.id
        ));
    }
    if is_vol_unit && power != 3 {
        return Err(format!(
            "Inkompatible STEP-VOLUME_UNIT CONVERSION_BASED_UNIT #{} fuer Dimension ^{power}",
            ent.id
        ));
    }

    let args = split_p21_args(raw);
    if let Some(mwu_id) = args.get(1).and_then(|a| parse_p21_ref(a)) {
        if visited.len() >= MAX_STEP_UNIT_RECURSION_DEPTH {
            return Err(format!(
                "STEP-Einheiten-Rekursionstiefe ueberschritten (max {MAX_STEP_UNIT_RECURSION_DEPTH}) bei MEASURE_WITH_UNIT #{mwu_id}"
            ));
        }
        if !visited.insert(mwu_id) {
            return Err(format!(
                "Zyklische STEP-Einheitenreferenz bei MEASURE_WITH_UNIT #{mwu_id}"
            ));
        }
        let Some(mwu) = entities.get(&mwu_id) else {
            visited.remove(&mwu_id);
            return Err(format!(
                "Fehlende STEP-MEASURE_WITH_UNIT-Entitaet #{mwu_id} fuer CONVERSION_BASED_UNIT #{}",
                ent.id
            ));
        };
        let res = match extract_measure_with_unit_args(mwu) {
            Some((f, bu_id)) => {
                let base_res = if is_area_unit {
                    resolve_measure_unit_scale_checked(entities, bu_id, 2, visited)
                } else if is_vol_unit {
                    resolve_measure_unit_scale_checked(entities, bu_id, 3, visited)
                } else {
                    resolve_length_scale_mm_checked(entities, bu_id, visited)
                };
                base_res.and_then(|base| {
                    let unit_val = f * base;
                    if !unit_val.is_finite() || unit_val <= 0.0 {
                        return Err(format!(
                            "Ungueltiger oder uebergelaufener Umrechnungsfaktor in MEASURE_WITH_UNIT #{mwu_id}"
                        ));
                    }
                    let final_scale = if is_area_unit || is_vol_unit {
                        unit_val
                    } else {
                        unit_val.powi(power)
                    };
                    if !final_scale.is_finite() || final_scale <= 0.0 {
                        return Err(format!(
                            "Uebergelaufener Skalierungsfaktor fuer CONVERSION_BASED_UNIT #{}",
                            ent.id
                        ));
                    }
                    Ok(final_scale)
                })
            }
            None => Err(format!(
                "Ungueltige STEP-MEASURE_WITH_UNIT-Definition in #{mwu_id}"
            )),
        };
        visited.remove(&mwu_id);
        return res;
    }

    let unit_name = args
        .first()
        .and_then(|a| parse_p21_string(a))
        .unwrap_or_default()
        .trim()
        .to_ascii_uppercase();
    // Strict fail-closed policy: NEVER guess conversion factors from unit names like 'INCH' or
    // 'FOOT' when `MEASURE_WITH_UNIT` is missing (`$`) or unresolvable.
    Err(format!(
        "STEP-CONVERSION_BASED_UNIT #{} ('{}') besitzt keine aufloesbare MEASURE_WITH_UNIT-Referenz (stillschweigender Namens-Fallback unzulaessig)",
        ent.id, unit_name
    ))
}

fn resolve_conversion_based_unit_mm(
    entities: &BTreeMap<u64, P21Entity>,
    ent: &P21Entity,
    visited: &mut BTreeSet<u64>,
) -> Result<f64, String> {
    resolve_conversion_based_unit_scale(entities, ent, 1, visited)
}

fn is_non_length_unit_entity(text_up: &str) -> bool {
    let mentions_length = text_up.contains("LENGTH_UNIT") || text_up.contains(".METRE.");
    if mentions_length {
        return false;
    }
    text_up.contains("PLANE_ANGLE_UNIT")
        || text_up.contains("SOLID_ANGLE_UNIT")
        || text_up.contains("AREA_UNIT")
        || text_up.contains("VOLUME_UNIT")
        || text_up.contains(".RADIAN.")
        || text_up.contains(".STERADIAN.")
        || text_up.contains(".SQUARE_METRE.")
        || text_up.contains(".CUBIC_METRE.")
}

/// Hard upper bound on STEP Part-21 unit reference chain nesting to guarantee O(1) stack usage
/// and fail-closed rejection on pathological acyclic `CONVERSION_BASED_UNIT` / `DERIVED_UNIT` chains.
pub const MAX_STEP_UNIT_RECURSION_DEPTH: usize = 64;

/// Resolves length unit factor (in mm per file unit) from a STEP unit or representation context
/// with explicit cycle detection (`visited`), bounded recursion depth
/// ([`MAX_STEP_UNIT_RECURSION_DEPTH`]), and fail-closed rejection of unknown/missing units
/// (NEVER silently substitutes `1.0` mm on cyclic, overly deep, or unrecognized STEP units).
fn resolve_length_scale_mm_checked(
    entities: &BTreeMap<u64, P21Entity>,
    ctx_or_unit_id: u64,
    visited: &mut BTreeSet<u64>,
) -> Result<f64, String> {
    if visited.len() >= MAX_STEP_UNIT_RECURSION_DEPTH {
        return Err(format!(
            "STEP-Einheiten-Rekursionstiefe ueberschritten (max {MAX_STEP_UNIT_RECURSION_DEPTH}) bei #{ctx_or_unit_id}"
        ));
    }
    if !visited.insert(ctx_or_unit_id) {
        return Err(format!(
            "Zyklische STEP-Einheitenreferenz erkannt bei #{ctx_or_unit_id}"
        ));
    }
    let result = (|| {
        let Some(ent) = entities.get(&ctx_or_unit_id) else {
            return Err(format!(
                "Fehlende STEP-Einheiten-Entitaet #{ctx_or_unit_id}"
            ));
        };
        let text_up = format!("{}({})", ent.kind, ent.args_raw).to_ascii_uppercase();
        if text_up.contains("SI_UNIT") {
            let Some((prefix_mult, unit_name)) = parse_si_unit_args(&text_up) else {
                return Err(format!(
                    "Unbekanntes oder ungueltiges STEP-SI_UNIT-Praefix in #{ctx_or_unit_id}"
                ));
            };
            if unit_name == ".METRE." {
                return Ok(1000.0 * prefix_mult);
            }
            return Err(format!(
                "STEP-SI_UNIT #{ctx_or_unit_id} ist keine Laengeneinheit ({unit_name})"
            ));
        }
        if text_up.contains("CONVERSION_BASED_UNIT") {
            return resolve_conversion_based_unit_mm(entities, ent, visited);
        }
        let unit_refs = extract_global_unit_refs(ent);
        if !unit_refs.is_empty() {
            let mut last_err: Option<String> = None;
            for uid in unit_refs {
                if let Some(u_ent) = entities.get(&uid) {
                    let u_up = format!("{}({})", u_ent.kind, u_ent.args_raw).to_ascii_uppercase();
                    if is_non_length_unit_entity(&u_up) {
                        continue;
                    }
                }
                match resolve_length_scale_mm_checked(entities, uid, visited) {
                    Ok(scale) if scale.is_finite() && scale > 0.0 => return Ok(scale),
                    Ok(_) => {
                        last_err =
                            Some(format!("Ungueltiger Laengenfaktor in STEP-Einheit #{uid}"));
                    }
                    Err(e) => {
                        if e.contains("Zyklische") || e.contains("Rekursionstiefe") {
                            return Err(e);
                        }
                        last_err = Some(e);
                    }
                }
            }
            return Err(last_err.unwrap_or_else(|| {
                format!(
                    "Keine gueltige STEP-Laengeneinheit in GLOBAL_UNIT_ASSIGNED_CONTEXT #{ctx_or_unit_id}"
                )
            }));
        }
        Err(format!(
            "Unbekannte oder fehlende STEP-Laengeneinheit bei #{ctx_or_unit_id} ({})",
            ent.kind
        ))
    })();
    visited.remove(&ctx_or_unit_id);
    result
}

/// Resolves an explicit unit scale (length_mm, area_mm2, vol_mm3) attached to a
/// `MEASURE_REPRESENTATION_ITEM` with strict cycle detection, bounded recursion depth,
/// and zero silent fallback to mm.
fn resolve_measure_unit_scale_checked(
    entities: &BTreeMap<u64, P21Entity>,
    unit_ref_id: u64,
    power: i32,
    visited: &mut BTreeSet<u64>,
) -> Result<f64, String> {
    if visited.len() >= MAX_STEP_UNIT_RECURSION_DEPTH {
        return Err(format!(
            "STEP-Masseinheiten-Rekursionstiefe ueberschritten (max {MAX_STEP_UNIT_RECURSION_DEPTH}) bei #{unit_ref_id}"
        ));
    }
    if !visited.insert(unit_ref_id) {
        return Err(format!(
            "Zyklische STEP-Masseinheitenreferenz erkannt bei #{unit_ref_id}"
        ));
    }
    let result = (|| {
        let Some(ent) = entities.get(&unit_ref_id) else {
            return Err(format!(
                "Fehlende STEP-Masseinheit #{unit_ref_id} fuer MEASURE_REPRESENTATION_ITEM"
            ));
        };
        let up = format!("{}({})", ent.kind, ent.args_raw).to_ascii_uppercase();
        if up.contains("SI_UNIT") {
            let Some((prefix_mult, unit_name)) = parse_si_unit_args(&up) else {
                return Err(format!(
                    "Unbekanntes STEP-SI_UNIT-Praefix in #{unit_ref_id}"
                ));
            };
            if unit_name == ".CUBIC_METRE." && power == 3 {
                let s = (1000.0 * prefix_mult).powi(3);
                if s.is_finite() && s > 0.0 {
                    return Ok(s);
                }
                return Err(format!("Ungueltige SI_UNIT-Skalierung in #{unit_ref_id}"));
            }
            if unit_name == ".SQUARE_METRE." && power == 2 {
                let s = (1000.0 * prefix_mult).powi(2);
                if s.is_finite() && s > 0.0 {
                    return Ok(s);
                }
                return Err(format!("Ungueltige SI_UNIT-Skalierung in #{unit_ref_id}"));
            }
            if unit_name == ".METRE." {
                let s = (1000.0 * prefix_mult).powi(power);
                if s.is_finite() && s > 0.0 {
                    return Ok(s);
                }
                return Err(format!("Ungueltige SI_UNIT-Skalierung in #{unit_ref_id}"));
            }
            return Err(format!(
                "Inkompatible STEP-SI_UNIT ({unit_name}) in #{unit_ref_id} fuer Dimension ^{power}"
            ));
        }
        if up.contains("CONVERSION_BASED_UNIT") {
            return resolve_conversion_based_unit_scale(entities, ent, power, visited);
        }
        if ent.kind == "DERIVED_UNIT" || (ent.kind == "__COMPLEX__" && up.contains("DERIVED_UNIT"))
        {
            let derived_raw = if ent.kind == "DERIVED_UNIT" {
                ent.args_raw.as_str()
            } else {
                match extract_clause_paren_inner(&ent.args_raw, "DERIVED_UNIT") {
                    Some(inner) => inner,
                    None => {
                        return Err(format!(
                            "Ungueltige komplexe STEP-DERIVED_UNIT in #{unit_ref_id}"
                        ));
                    }
                }
            };
            let args = split_p21_args(derived_raw);
            let Some(elems_raw) = args.first() else {
                return Err(format!("Leere STEP-DERIVED_UNIT in #{unit_ref_id}"));
            };
            let elem_ids = parse_p21_ref_list(elems_raw);
            if elem_ids.is_empty() {
                return Err(format!("STEP-DERIVED_UNIT #{unit_ref_id} ohne Elemente"));
            }
            let mut total_scale = 1.0_f64;
            let mut total_exp = 0_i32;
            for elem_id in elem_ids {
                if visited.len() >= MAX_STEP_UNIT_RECURSION_DEPTH {
                    return Err(format!(
                        "STEP-DERIVED_UNIT-Rekursionstiefe ueberschritten (max {MAX_STEP_UNIT_RECURSION_DEPTH}) bei #{elem_id}"
                    ));
                }
                if !visited.insert(elem_id) {
                    return Err(format!(
                        "Zyklische STEP-DERIVED_UNIT_ELEMENT-Referenz bei #{elem_id}"
                    ));
                }
                let elem_res = (|| {
                    let Some(elem) = entities.get(&elem_id) else {
                        return Err(format!("Fehlendes STEP-DERIVED_UNIT_ELEMENT #{elem_id}"));
                    };
                    if elem.kind != "DERIVED_UNIT_ELEMENT" {
                        return Err(format!(
                            "Ungueltiger Typ '{}' fuer DERIVED_UNIT_ELEMENT #{elem_id}",
                            elem.kind
                        ));
                    }
                    let eargs = split_p21_args(&elem.args_raw);
                    let Some(u_id) = eargs.first().and_then(|s| parse_p21_ref(s)) else {
                        return Err(format!(
                            "Fehlende Basiseinheitsreferenz in DERIVED_UNIT_ELEMENT #{elem_id}"
                        ));
                    };
                    let Some(exp_f) = eargs.get(1).and_then(|s| parse_p21_f64(s)) else {
                        return Err(format!(
                            "Fehlender Exponent in DERIVED_UNIT_ELEMENT #{elem_id}"
                        ));
                    };
                    if !exp_f.is_finite() || !(1.0..=16.0).contains(&exp_f) {
                        return Err(format!(
                            "Ungueltiger Exponent {exp_f} in DERIVED_UNIT_ELEMENT #{elem_id}"
                        ));
                    }
                    let exp = exp_f.round() as i32;
                    if (exp_f - f64::from(exp)).abs() > 1e-6 || exp <= 0 {
                        return Err(format!(
                            "Ungueltiger Exponent {exp_f} in DERIVED_UNIT_ELEMENT #{elem_id}"
                        ));
                    }
                    let base_len = resolve_length_scale_mm_checked(entities, u_id, visited)?;
                    let elem_scale = base_len.powi(exp);
                    if !elem_scale.is_finite() || elem_scale <= 0.0 {
                        return Err(format!(
                            "Uebergelaufene Skalierung in DERIVED_UNIT_ELEMENT #{elem_id}"
                        ));
                    }
                    Ok((elem_scale, exp))
                })();
                visited.remove(&elem_id);
                let (s, e) = elem_res?;
                total_scale *= s;
                let Some(next_exp) = total_exp.checked_add(e) else {
                    return Err(format!(
                        "Exponenten-Ueberlauf in STEP-DERIVED_UNIT #{unit_ref_id}"
                    ));
                };
                total_exp = next_exp;
                if !total_scale.is_finite() || total_scale <= 0.0 {
                    return Err(format!(
                        "Skalierungs-Ueberlauf in STEP-DERIVED_UNIT #{unit_ref_id}"
                    ));
                }
            }
            if total_exp != power || !total_scale.is_finite() || total_scale <= 0.0 {
                return Err(format!(
                    "STEP-DERIVED_UNIT #{unit_ref_id} Dimension ^{total_exp} stimmt nicht mit ^{power} ueberein"
                ));
            }
            return Ok(total_scale);
        }
        Err(format!(
            "Unbekannte STEP-Masseinheit #{unit_ref_id} ({})",
            ent.kind
        ))
    })();
    visited.remove(&unit_ref_id);
    result
}

/// Parses all CAx-IF geometric validation properties AND returns any explicit unit-resolution
/// errors (cyclic references, dangling unit `#id`s, unrecognized units) so callers fail closed
/// instead of silently assuming millimetres.
pub fn parse_step_validation_properties_detailed(
    step_text: &str,
) -> (Vec<StatedValidationProperty>, Vec<String>) {
    let entities = parse_p21_entities(step_text);
    let mut out = Vec::new();
    let mut unit_errors = Vec::new();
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
        let ctx_len_res: Result<f64, String> = match rargs.get(2).and_then(|a| parse_p21_ref(a)) {
            Some(cid) => resolve_length_scale_mm_checked(&entities, cid, &mut BTreeSet::new()),
            None => Err(format!(
                "CAx-IF REPRESENTATION #{rep_id} besitzt keinen REPRESENTATION_CONTEXT fuer Einheiten"
            )),
        };

        for item_id in item_ids {
            if !seen.insert((shape_id, item_id)) {
                continue;
            }
            let Some(item) = entities.get(&item_id) else {
                unit_errors.push(format!(
                    "Fehlende CAx-IF Item-Entitaet #{item_id} in REPRESENTATION #{rep_id}"
                ));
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
                    let resolve_scale = |power: i32| -> Result<f64, String> {
                        if let Some(u) = unit_id {
                            resolve_measure_unit_scale_checked(
                                &entities,
                                u,
                                power,
                                &mut BTreeSet::new(),
                            )
                        } else {
                            ctx_len_res.clone().and_then(|l| {
                                let s = l.powi(power);
                                if s.is_finite() && s > 0.0 {
                                    Ok(s)
                                } else {
                                    Err(format!(
                                        "Uebergelaufene Kontext-Skalierung (^{power}) in REPRESENTATION #{rep_id}"
                                    ))
                                }
                            })
                        }
                    };
                    let mut scale_measure = |label: &str, v: f64, power: i32| -> Option<f64> {
                        match resolve_scale(power) {
                            Ok(scale) => {
                                let scaled = v * scale;
                                if scaled.is_finite() {
                                    Some(scaled)
                                } else {
                                    unit_errors.push(format!(
                                        "Item #{item_id} ({label}): skalierter Wert nicht endlich"
                                    ));
                                    None
                                }
                            }
                            Err(e) => {
                                unit_errors.push(format!("Item #{item_id} ({label}): {e}"));
                                None
                            }
                        }
                    };
                    match (name.as_str(), val) {
                        ("volume measure", Some(v)) => scale_measure("volume measure", v, 3)
                            .map(StepValidationQuantity::VolumeMm3),
                        ("surface area measure", Some(v)) => {
                            scale_measure("surface area measure", v, 2)
                                .map(StepValidationQuantity::SurfaceAreaMm2)
                        }
                        ("wetted area measure", Some(v)) => {
                            scale_measure("wetted area measure", v, 2)
                                .map(StepValidationQuantity::WettedAreaMm2)
                        }
                        ("independent surface area measure", Some(v)) => {
                            scale_measure("independent surface area measure", v, 2)
                                .map(StepValidationQuantity::SheetAreaMm2)
                        }
                        (
                            "volume measure"
                            | "surface area measure"
                            | "wetted area measure"
                            | "independent surface area measure",
                            None,
                        ) => {
                            unit_errors.push(format!(
                                "Item #{item_id} ({name}): ungueltiger oder nicht-endlicher Zahlenwert"
                            ));
                            None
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
                    let is_solid_cog = matches!(name.as_str(), "centre point" | "center point");
                    let is_sheet_cog = matches!(
                        name.as_str(),
                        "surface centre point" | "surface center point"
                    );
                    if is_solid_cog || is_sheet_cog {
                        let coords_raw = iargs.get(1).map(String::as_str).unwrap_or("");
                        let inner = coords_raw
                            .trim()
                            .strip_prefix('(')
                            .and_then(|r| r.strip_suffix(')'))
                            .unwrap_or(coords_raw);
                        let raw_parts = split_p21_args(inner);
                        let nums: Vec<f64> =
                            raw_parts.iter().filter_map(|x| parse_p21_f64(x)).collect();
                        if raw_parts.len() != 3 || nums.len() != 3 {
                            unit_errors.push(format!(
                                "Item #{item_id} ({name}): CARTESIAN_POINT benoetigt exakt 3 endliche Koordinaten"
                            ));
                            None
                        } else {
                            match &ctx_len_res {
                                Ok(ctx_len_mm) => {
                                    let scaled = [
                                        nums[0] * ctx_len_mm,
                                        nums[1] * ctx_len_mm,
                                        nums[2] * ctx_len_mm,
                                    ];
                                    if !scaled.iter().all(|c| c.is_finite()) {
                                        unit_errors.push(format!(
                                            "Item #{item_id} ({name}): skalierte Schwerpunktkoordinaten nicht endlich"
                                        ));
                                        None
                                    } else if is_solid_cog {
                                        Some(StepValidationQuantity::CentroidMm(scaled))
                                    } else {
                                        Some(StepValidationQuantity::SheetCentroidMm(scaled))
                                    }
                                }
                                Err(e) => {
                                    unit_errors.push(format!("Item #{item_id} ({name}): {e}"));
                                    None
                                }
                            }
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

    (out, unit_errors)
}

/// Parses all CAx-IF geometric validation properties declared in a STEP Part-21 text.
pub fn parse_step_validation_properties(step_text: &str) -> Vec<StatedValidationProperty> {
    parse_step_validation_properties_detailed(step_text).0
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
    let (stated, unit_errors) = parse_step_validation_properties_detailed(step_text);
    if stated.is_empty() && unit_errors.is_empty() {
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

    let mut warnings = unit_errors;
    let mut checked_count = 0usize;
    let mut vol_err_opt: Option<f64> = None;
    let mut area_err_opt: Option<f64> = None;
    let mut cog_err_opt: Option<f64> = None;

    for prop in &stated {
        match prop.quantity {
            StepValidationQuantity::VolumeMm3(stated_v) => {
                checked_count += 1;
                if !stated_v.is_finite()
                    || stated_v <= 0.0
                    || !measured_vol_mm3.is_finite()
                    || measured_vol_mm3 <= 0.0
                {
                    vol_err_opt = Some(f64::INFINITY);
                    warnings.push(format!(
                        "CAx-IF Volumen ungueltig oder nicht positiv (STEP-Soll {stated_v:.3} mm³, OCCT-Ist {measured_vol_mm3:.3} mm³)"
                    ));
                } else {
                    let denom = stated_v.max(measured_vol_mm3).max(f64::MIN_POSITIVE);
                    let rel = (measured_vol_mm3 - stated_v).abs() / denom;
                    vol_err_opt = Some(if rel.is_finite() {
                        vol_err_opt.map_or(rel, |prev| prev.max(rel))
                    } else {
                        f64::INFINITY
                    });
                    if !rel.is_finite() || rel > tol {
                        warnings.push(format!(
                            "CAx-IF Volumen-Abweichung {:.3}% (STEP-Soll {:.3} mm³, OCCT-Ist {:.3} mm³ > Limit {:.3}%)",
                            rel * 100.0,
                            stated_v,
                            measured_vol_mm3,
                            tol * 100.0
                        ));
                    }
                }
            }
            StepValidationQuantity::SurfaceAreaMm2(stated_a)
            | StepValidationQuantity::WettedAreaMm2(stated_a) => {
                checked_count += 1;
                if !stated_a.is_finite()
                    || stated_a <= 0.0
                    || !measured_area_mm2.is_finite()
                    || measured_area_mm2 <= 0.0
                {
                    area_err_opt = Some(f64::INFINITY);
                    warnings.push(format!(
                        "CAx-IF Oberflaeche ungueltig oder nicht positiv (STEP-Soll {stated_a:.3} mm², OCCT-Ist {measured_area_mm2:.3} mm²)"
                    ));
                } else {
                    let denom = stated_a.max(measured_area_mm2).max(f64::MIN_POSITIVE);
                    let rel = (measured_area_mm2 - stated_a).abs() / denom;
                    area_err_opt = Some(if rel.is_finite() {
                        area_err_opt.map_or(rel, |prev| prev.max(rel))
                    } else {
                        f64::INFINITY
                    });
                    if !rel.is_finite() || rel > tol {
                        warnings.push(format!(
                            "CAx-IF Oberflaechen-Abweichung {:.3}% (STEP-Soll {:.3} mm², OCCT-Ist {:.3} mm² > Limit {:.3}%)",
                            rel * 100.0,
                            stated_a,
                            measured_area_mm2,
                            tol * 100.0
                        ));
                    }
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
                if !stated_c.iter().all(|v| v.is_finite())
                    || !measured_cog_mm.iter().all(|v| v.is_finite())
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

    let status = if !warnings.is_empty() {
        StepValidationStatus::Discrepancy
    } else if checked_count == 0 {
        StepValidationStatus::NotPresent
    } else {
        StepValidationStatus::Verified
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
    // Avoid double-injection if valid solid CAx-IF validation properties already exist;
    // fail closed if existing GVP records have unit/syntax errors.
    let (existing_props, existing_errs) = parse_step_validation_properties_detailed(step_text);
    if !existing_errs.is_empty() {
        return Err(format!(
            "STEP-Datei enthaelt bereits fehlerhafte CAx-IF Validation Properties: {}",
            existing_errs.join("; ")
        ));
    }
    let has_solid_gvp = existing_props.iter().any(|p| {
        matches!(
            p.quantity,
            StepValidationQuantity::VolumeMm3(_)
                | StepValidationQuantity::SurfaceAreaMm2(_)
                | StepValidationQuantity::WettedAreaMm2(_)
                | StepValidationQuantity::CentroidMm(_)
        )
    });
    if has_solid_gvp {
        return Ok(step_text.to_string());
    }

    let max_id = entities.keys().next_back().copied().unwrap_or(0);
    let pds_id = entities
        .values()
        .find(|e| e.kind == "PRODUCT_DEFINITION_SHAPE")
        .map(|e| e.id)
        .ok_or_else(|| "Keine PRODUCT_DEFINITION_SHAPE in STEP-Datei gefunden".to_string())?;
    // Prefer the 3D GEOMETRIC_REPRESENTATION_CONTEXT that carries GLOBAL_UNIT_ASSIGNED_CONTEXT
    // (OpenCASCADE STEP exports also emit a 2D PARAMETRIC_REPRESENTATION_CONTEXT for pcurves first!).
    let ctx_id = entities
        .values()
        .find(|e| {
            if e.kind != "__COMPLEX__" {
                return false;
            }
            let up = e.args_raw.to_ascii_uppercase();
            up.contains("GEOMETRIC_REPRESENTATION_CONTEXT")
                && up.contains("GLOBAL_UNIT_ASSIGNED_CONTEXT")
        })
        .or_else(|| {
            entities.values().find(|e| {
                e.kind == "GEOMETRIC_REPRESENTATION_CONTEXT"
                    || (e.kind == "__COMPLEX__"
                        && e.args_raw
                            .to_ascii_uppercase()
                            .contains("GEOMETRIC_REPRESENTATION_CONTEXT"))
            })
        })
        .map(|e| e.id)
        .ok_or_else(|| {
            "Kein GEOMETRIC_REPRESENTATION_CONTEXT in STEP-Datei gefunden".to_string()
        })?;

    // Locate the `ENDSEC;` that closes `DATA;` strictly outside string literals and comments
    let (_, data_after) = find_p21_section_marker_outside_strings(step_text, "DATA", 0)
        .ok_or_else(|| "DATA;-Abschnitt in STEP-Datei fehlt".to_string())?;
    let (insert_at, _) =
        find_p21_section_marker_outside_strings(step_text, "ENDSEC", data_after)
            .ok_or_else(|| "ENDSEC; in DATA-Abschnitt der STEP-Datei fehlt".to_string())?;

    // Convert centroid from mm into the file's representation context length unit (fail-closed on
    // cyclic or unrecognized context units — NEVER silently assume millimetres!)
    let ctx_len_scale_mm =
        resolve_length_scale_mm_checked(&entities, ctx_id, &mut BTreeSet::new())?;
    if !ctx_len_scale_mm.is_finite() || ctx_len_scale_mm <= 1e-12 {
        return Err(format!(
            "Ungueltiger Laengeneinheits-Skalierungsfaktor ({ctx_len_scale_mm}) fuer STEP-Kontext #{ctx_id}"
        ));
    }
    let inv_ctx_scale = 1.0 / ctx_len_scale_mm;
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

// ============================================================================
// ISO 10303-242 Semantic PMI Extractor, Part-21 Entity-Graph Auditor & XCAF Readback
// ============================================================================

/// Surface classification extracted directly from a STEP Part-21 `ADVANCED_FACE` entity.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum StepPmiFaceSurfaceKind {
    Plane,
    Cylinder,
    Cone,
    Sphere,
    Torus,
    BSpline,
    Other,
}

/// Target B-Rep face metadata resolved from an AP242 `SHAPE_ASPECT` / `DATUM_FEATURE`
/// via `GEOMETRIC_ITEM_SPECIFIC_USAGE`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StepTargetFaceInfo {
    pub entity_id: u64,
    pub name: String,
    pub surface_kind: StepPmiFaceSurfaceKind,
    pub cylinder_diameter_mm: Option<f64>,
    pub plane_origin_mm: Option<[f64; 3]>,
    pub plane_normal: Option<[f64; 3]>,
}

/// Semantic ISO 10303-242 Datum feature record (`DATUM` + `DATUM_FEATURE` + target faces).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StepPmiDatumRecord {
    pub datum_entity_id: u64,
    pub letter: String,
    pub datum_feature_entity_id: Option<u64>,
    pub target_face_entity_ids: Vec<u64>,
    pub target_faces: Vec<StepTargetFaceInfo>,
}

/// Kind of ISO 10303-242 semantic dimensional characteristic.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum StepPmiDimensionKind {
    Size,
    Location,
}

/// Semantic ISO 10303-242 Dimension (`DIMENSIONAL_SIZE` or `DIMENSIONAL_LOCATION`) with nominal,
/// limits/tolerances in both native STEP units and normalized millimetres, plus target faces.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StepPmiDimensionRecord {
    pub entity_id: u64,
    pub kind: StepPmiDimensionKind,
    pub name: String,
    pub nominal_native: Option<f64>,
    pub nominal_mm: Option<f64>,
    pub unit_name: String,
    pub lower_tol_native: Option<f64>,
    pub lower_tol_mm: Option<f64>,
    pub upper_tol_native: Option<f64>,
    pub upper_tol_mm: Option<f64>,
    pub lower_limit_native: Option<f64>,
    pub lower_limit_mm: Option<f64>,
    pub upper_limit_native: Option<f64>,
    pub upper_limit_mm: Option<f64>,
    pub target_face_entity_ids: Vec<u64>,
    pub secondary_face_entity_ids: Vec<u64>,
    pub target_faces: Vec<StepTargetFaceInfo>,
}

/// ISO 10303-242 Geometric Tolerance characteristic type.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum StepPmiGeomTolKind {
    Flatness,
    Straightness,
    Circularity,
    Cylindricity,
    ProfileOfLine,
    ProfileOfSurface,
    Parallelism,
    Perpendicularity,
    Angularity,
    Position,
    Concentricity,
    Coaxiality,
    Symmetry,
    CircularRunout,
    TotalRunout,
    Unknown,
}

/// Semantic ISO 10303-242 Geometric Tolerance (`GEOMETRIC_TOLERANCE` and subtypes) with value,
/// unit, diametral zone flag, ordered datum reference frame, modifiers, and target faces.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StepPmiGeomToleranceRecord {
    pub entity_id: u64,
    pub kind: StepPmiGeomTolKind,
    pub name: String,
    pub value_native: f64,
    pub value_mm: f64,
    pub unit_name: String,
    pub is_diametral: bool,
    pub datum_letters: Vec<String>,
    pub modifiers: Vec<String>,
    pub applies_to_product_shape: bool,
    pub target_face_entity_ids: Vec<u64>,
    pub target_faces: Vec<StepTargetFaceInfo>,
}

/// Complete ISO 10303-242 semantic PMI report extracted directly from Part-21 STEP text.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StepAp242PmiReport {
    pub schema_names: Vec<String>,
    pub is_ap242: bool,
    pub is_ap203: bool,
    pub is_ap214: bool,
    pub file_unit_name: String,
    pub file_length_scale_mm: Option<f64>,
    pub datums: Vec<StepPmiDatumRecord>,
    pub dimensions: Vec<StepPmiDimensionRecord>,
    pub geom_tolerances: Vec<StepPmiGeomToleranceRecord>,
    pub warnings: Vec<String>,
}

/// Strict ISO 10303-21 / AP242 Part-21 structural and entity-graph verification report.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct StepPart21GraphAudit {
    pub has_iso_envelope: bool,
    pub has_header_section: bool,
    pub has_data_section: bool,
    pub schema_names: Vec<String>,
    pub is_ap242_mim_lf: bool,
    pub total_entities: usize,
    pub duplicate_entity_ids: Vec<u64>,
    pub dangling_refs: Vec<(u64, u64)>,
    pub invalid_unit_entities: Vec<u64>,
    pub solid_count: usize,
    pub closed_shell_count: usize,
    pub open_shell_count: usize,
    pub advanced_face_count: usize,
    pub datum_count: usize,
    pub datum_feature_count: usize,
    pub datum_system_count: usize,
    pub dimensional_size_count: usize,
    pub dimensional_location_count: usize,
    pub geom_tolerance_count: usize,
    pub draughting_model_count: usize,
    pub gvp_property_count: usize,
    pub pmi_aspects_with_valid_faces: usize,
    pub pmi_aspects_without_faces: usize,
    pub issues: Vec<String>,
}

/// Datum record read back independently by OpenCASCADE `STEPCAFControl_Reader` (`XCAFDoc_DimTolTool`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct XcafPmiDatum {
    pub name: String,
    pub semantic_name: String,
    pub position: i32,
    pub face_ids: Vec<u32>,
}

/// Dimension record read back independently by OpenCASCADE `STEPCAFControl_Reader` (`XCAFDoc_DimTolTool`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct XcafPmiDimension {
    pub kind: String,
    pub value: f64,
    pub is_plus_minus: bool,
    pub lower_tol: f64,
    pub upper_tol: f64,
    pub is_range: bool,
    pub lower_bound: f64,
    pub upper_bound: f64,
    pub semantic_name: String,
    pub face_ids_first: Vec<u32>,
    pub face_ids_second: Vec<u32>,
}

/// Geometric tolerance record read back independently by OpenCASCADE `STEPCAFControl_Reader` (`XCAFDoc_DimTolTool`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct XcafPmiGeomTolerance {
    pub kind: String,
    pub value_mm: f64,
    pub is_diametral: bool,
    pub datum_letters: Vec<String>,
    pub semantic_name: String,
    pub face_ids: Vec<u32>,
}

/// Independent OpenCASCADE `STEPCAFControl_Reader` + `XCAFDoc_DimTolTool` semantic PMI readback report.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StepXcafPmiReport {
    pub occt_version: String,
    pub root_count: usize,
    pub root_face_count: usize,
    pub datums: Vec<XcafPmiDatum>,
    pub dimensions: Vec<XcafPmiDimension>,
    pub geom_tolerances: Vec<XcafPmiGeomTolerance>,
}

/// Independently inspects semantic AP242 PMI inside a STEP file using OpenCASCADE
/// `STEPCAFControl_Reader` (`SetGDTMode(true)`) + `XCAFDoc_DimTolTool`.
pub fn inspect_step_xcaf_pmi(path: &std::path::Path) -> Result<StepXcafPmiReport, String> {
    let json = hainbuch_kernel::BrepSolid::inspect_step_xcaf_pmi_json(path)
        .map_err(|e| format!("OCCT XCAF PMI readback failed: {e}"))?;
    serde_json::from_str(&json)
        .map_err(|e| format!("OCCT XCAF PMI JSON deserialization failed: {e}"))
}

fn extract_header_file_schemas(step_text: &str) -> Vec<String> {
    let clean = strip_p21_comments(step_text);
    let Some((_, hdr_start)) = find_p21_section_marker_outside_strings(&clean, "HEADER", 0) else {
        return Vec::new();
    };
    let hdr_end = find_p21_section_marker_outside_strings(&clean, "ENDSEC", hdr_start)
        .map_or(clean.len(), |(pos, _)| pos);
    let hdr = &clean[hdr_start..hdr_end];
    let Some(outer) = extract_clause_paren_inner(hdr, "FILE_SCHEMA") else {
        return Vec::new();
    };
    let trimmed = outer.trim();
    let inner = trimmed
        .strip_prefix('(')
        .and_then(|s| s.strip_suffix(')'))
        .unwrap_or(trimmed);
    split_p21_args(inner)
        .into_iter()
        .filter_map(|tok| parse_p21_string(&tok))
        .map(|s| s.trim().to_string())
        .filter(|s| !s.is_empty())
        .collect()
}

fn extract_signed_measure_with_unit_args(mwu: &P21Entity) -> Option<(f64, u64)> {
    let raw = if mwu.kind == "__COMPLEX__" {
        extract_clause_paren_inner(&mwu.args_raw, "MEASURE_WITH_UNIT")
            .filter(|s| !s.trim().is_empty())
            .or_else(|| {
                extract_clause_paren_inner(&mwu.args_raw, "LENGTH_MEASURE_WITH_UNIT")
                    .filter(|s| !s.trim().is_empty())
            })
            .or_else(|| {
                extract_clause_paren_inner(&mwu.args_raw, "PLANE_ANGLE_MEASURE_WITH_UNIT")
                    .filter(|s| !s.trim().is_empty())
            })?
    } else {
        mwu.args_raw.as_str()
    };
    let margs = split_p21_args(raw);
    let val = margs.first().and_then(|a| parse_p21_f64(a))?;
    let unit_ref = margs.get(1).and_then(|a| parse_p21_ref(a))?;
    val.is_finite().then_some((val, unit_ref))
}

fn resolve_unit_display_name(entities: &BTreeMap<u64, P21Entity>, unit_id: u64) -> String {
    let Some(ent) = entities.get(&unit_id) else {
        return format!("unknown(#{unit_id})");
    };
    let up = format!("{}({})", ent.kind, ent.args_raw).to_ascii_uppercase();
    if up.contains("CONVERSION_BASED_UNIT") {
        let raw = if ent.kind == "CONVERSION_BASED_UNIT" {
            ent.args_raw.as_str()
        } else {
            extract_clause_paren_inner(&ent.args_raw, "CONVERSION_BASED_UNIT")
                .unwrap_or(ent.args_raw.as_str())
        };
        if let Some(name) = split_p21_args(raw)
            .first()
            .and_then(|a| parse_p21_string(a))
        {
            let clean = name.trim();
            if !clean.is_empty() {
                return clean.to_string();
            }
        }
    }
    if up.contains("SI_UNIT") {
        if let Some((mult, uname)) = parse_si_unit_args(&up) {
            if uname == ".METRE." {
                return if (mult - 1e-3).abs() < 1e-12 {
                    "mm".into()
                } else if (mult - 1.0).abs() < 1e-12 {
                    "m".into()
                } else if (mult - 1e-2).abs() < 1e-12 {
                    "cm".into()
                } else if (mult - 1e-6).abs() < 1e-12 {
                    "um".into()
                } else {
                    format!("{mult:e} m")
                };
            }
            if uname == ".RADIAN." {
                return "rad".into();
            }
            return uname;
        }
    }
    let refs = extract_global_unit_refs(ent);
    for uid in refs {
        if let Some(u_ent) = entities.get(&uid) {
            let u_up = format!("{}({})", u_ent.kind, u_ent.args_raw).to_ascii_uppercase();
            if !is_non_length_unit_entity(&u_up) {
                return resolve_unit_display_name(entities, uid);
            }
        }
    }
    ent.kind.clone()
}

fn parse_p21_vec3(token: &str) -> Option<[f64; 3]> {
    let t = token.trim();
    let inner = t
        .strip_prefix('(')
        .and_then(|r| r.strip_suffix(')'))
        .unwrap_or(t);
    let parts = split_p21_args(inner);
    if parts.len() != 3 {
        return None;
    }
    let x = parse_p21_f64(&parts[0])?;
    let y = parse_p21_f64(&parts[1])?;
    let z = parse_p21_f64(&parts[2])?;
    Some([x, y, z])
}

fn inspect_advanced_face_info(
    entities: &BTreeMap<u64, P21Entity>,
    face_id: u64,
    length_scale_mm: f64,
) -> Option<StepTargetFaceInfo> {
    let face = entities.get(&face_id)?;
    if face.kind != "ADVANCED_FACE" {
        return None;
    }
    let fargs = split_p21_args(&face.args_raw);
    let name = fargs
        .first()
        .and_then(|a| parse_p21_string(a))
        .unwrap_or_default();
    let surf_id = fargs.get(2).and_then(|a| parse_p21_ref(a));
    let mut surface_kind = StepPmiFaceSurfaceKind::Other;
    let mut cylinder_diameter_mm = None;
    let mut plane_origin_mm = None;
    let mut plane_normal = None;

    if let Some(sid) = surf_id {
        if let Some(surf) = entities.get(&sid) {
            let sargs = split_p21_args(&surf.args_raw);
            let axis_id = sargs.get(1).and_then(|a| parse_p21_ref(a));
            let axis_origin_normal = axis_id.and_then(|aid| {
                let ax = entities.get(&aid)?;
                if ax.kind != "AXIS2_PLACEMENT_3D" {
                    return None;
                }
                let aargs = split_p21_args(&ax.args_raw);
                let orig = aargs
                    .get(1)
                    .and_then(|a| parse_p21_ref(a))
                    .and_then(|pid| entities.get(&pid))
                    .filter(|p| p.kind == "CARTESIAN_POINT")
                    .and_then(|p| {
                        let pa = split_p21_args(&p.args_raw);
                        pa.get(1).and_then(|c| parse_p21_vec3(c))
                    })
                    .map(|p| {
                        [
                            p[0] * length_scale_mm,
                            p[1] * length_scale_mm,
                            p[2] * length_scale_mm,
                        ]
                    });
                let norm = aargs
                    .get(2)
                    .and_then(|a| parse_p21_ref(a))
                    .and_then(|did| entities.get(&did))
                    .filter(|d| d.kind == "DIRECTION")
                    .and_then(|d| {
                        let da = split_p21_args(&d.args_raw);
                        da.get(1).and_then(|c| parse_p21_vec3(c))
                    });
                Some((orig, norm))
            });

            match surf.kind.as_str() {
                "PLANE" => {
                    surface_kind = StepPmiFaceSurfaceKind::Plane;
                    if let Some((orig, norm)) = axis_origin_normal {
                        plane_origin_mm = orig;
                        plane_normal = norm;
                    }
                }
                "CYLINDRICAL_SURFACE" => {
                    surface_kind = StepPmiFaceSurfaceKind::Cylinder;
                    if let Some(r_native) = sargs.get(2).and_then(|a| parse_p21_f64(a)) {
                        let d_mm = 2.0 * r_native * length_scale_mm;
                        if d_mm.is_finite() && d_mm > 0.0 {
                            cylinder_diameter_mm = Some(d_mm);
                        }
                    }
                    if let Some((orig, norm)) = axis_origin_normal {
                        plane_origin_mm = orig;
                        plane_normal = norm;
                    }
                }
                "CONICAL_SURFACE" => surface_kind = StepPmiFaceSurfaceKind::Cone,
                "SPHERICAL_SURFACE" => surface_kind = StepPmiFaceSurfaceKind::Sphere,
                "TOROIDAL_SURFACE" => surface_kind = StepPmiFaceSurfaceKind::Torus,
                "B_SPLINE_SURFACE_WITH_KNOTS"
                | "B_SPLINE_SURFACE"
                | "RATIONAL_B_SPLINE_SURFACE" => {
                    surface_kind = StepPmiFaceSurfaceKind::BSpline;
                }
                "__COMPLEX__"
                    if surf
                        .args_raw
                        .to_ascii_uppercase()
                        .contains("B_SPLINE_SURFACE") =>
                {
                    surface_kind = StepPmiFaceSurfaceKind::BSpline;
                }
                _ => {}
            }
        }
    }

    Some(StepTargetFaceInfo {
        entity_id: face_id,
        name,
        surface_kind,
        cylinder_diameter_mm,
        plane_origin_mm,
        plane_normal,
    })
}

fn entity_has_clause(ent: &P21Entity, clause_up: &str) -> bool {
    if ent.kind == clause_up {
        return true;
    }
    if ent.kind == "__COMPLEX__" {
        return extract_clause_paren_inner(&ent.args_raw, clause_up).is_some();
    }
    false
}

fn classify_geom_tol_kind(ent: &P21Entity) -> Option<StepPmiGeomTolKind> {
    let checks: &[(&str, StepPmiGeomTolKind)] = &[
        ("FLATNESS_TOLERANCE", StepPmiGeomTolKind::Flatness),
        ("STRAIGHTNESS_TOLERANCE", StepPmiGeomTolKind::Straightness),
        ("ROUNDNESS_TOLERANCE", StepPmiGeomTolKind::Circularity),
        ("CIRCULARITY_TOLERANCE", StepPmiGeomTolKind::Circularity),
        ("CYLINDRICITY_TOLERANCE", StepPmiGeomTolKind::Cylindricity),
        ("LINE_PROFILE_TOLERANCE", StepPmiGeomTolKind::ProfileOfLine),
        (
            "SURFACE_PROFILE_TOLERANCE",
            StepPmiGeomTolKind::ProfileOfSurface,
        ),
        ("PARALLELISM_TOLERANCE", StepPmiGeomTolKind::Parallelism),
        (
            "PERPENDICULARITY_TOLERANCE",
            StepPmiGeomTolKind::Perpendicularity,
        ),
        ("ANGULARITY_TOLERANCE", StepPmiGeomTolKind::Angularity),
        ("POSITION_TOLERANCE", StepPmiGeomTolKind::Position),
        ("CONCENTRICITY_TOLERANCE", StepPmiGeomTolKind::Concentricity),
        ("COAXIALITY_TOLERANCE", StepPmiGeomTolKind::Coaxiality),
        ("SYMMETRY_TOLERANCE", StepPmiGeomTolKind::Symmetry),
        (
            "CIRCULAR_RUNOUT_TOLERANCE",
            StepPmiGeomTolKind::CircularRunout,
        ),
        ("TOTAL_RUNOUT_TOLERANCE", StepPmiGeomTolKind::TotalRunout),
    ];
    for &(kw, kind) in checks {
        if entity_has_clause(ent, kw) {
            return Some(kind);
        }
    }
    if entity_has_clause(ent, "GEOMETRIC_TOLERANCE") {
        return Some(StepPmiGeomTolKind::Unknown);
    }
    None
}

fn collect_datum_letters_from_ref(
    entities: &BTreeMap<u64, P21Entity>,
    ref_id: u64,
    visited: &mut BTreeSet<u64>,
    out: &mut Vec<String>,
) {
    if visited.len() >= MAX_STEP_UNIT_RECURSION_DEPTH || !visited.insert(ref_id) {
        return;
    }
    if let Some(ent) = entities.get(&ref_id) {
        match ent.kind.as_str() {
            "DATUM" => {
                let args = split_p21_args(&ent.args_raw);
                if let Some(letter) = args.get(4).and_then(|a| parse_p21_string(a)) {
                    let clean = letter.trim().to_string();
                    if !clean.is_empty() {
                        out.push(clean);
                    }
                }
            }
            "DATUM_SYSTEM" => {
                let args = split_p21_args(&ent.args_raw);
                if let Some(constituents_raw) = args.get(4) {
                    for cid in parse_p21_ref_list(constituents_raw) {
                        collect_datum_letters_from_ref(entities, cid, visited, out);
                    }
                }
            }
            "DATUM_REFERENCE_COMPARTMENT" | "DATUM_REFERENCE_ELEMENT" => {
                let args = split_p21_args(&ent.args_raw);
                if let Some(base_raw) = args.get(4) {
                    if let Some(bid) = parse_p21_ref(base_raw) {
                        collect_datum_letters_from_ref(entities, bid, visited, out);
                    } else {
                        for bid in parse_p21_ref_list(base_raw) {
                            collect_datum_letters_from_ref(entities, bid, visited, out);
                        }
                    }
                }
            }
            "DATUM_REFERENCE" => {
                let args = split_p21_args(&ent.args_raw);
                if let Some(did) = args.get(1).and_then(|a| parse_p21_ref(a)) {
                    collect_datum_letters_from_ref(entities, did, visited, out);
                }
            }
            "__COMPLEX__" => {
                if let Some(inner) = extract_clause_paren_inner(&ent.args_raw, "DATUM") {
                    let args = split_p21_args(inner);
                    if let Some(letter) = args.last().and_then(|a| parse_p21_string(a)) {
                        let clean = letter.trim().to_string();
                        if !clean.is_empty() {
                            out.push(clean);
                        }
                    }
                }
                if let Some(inner) =
                    extract_clause_paren_inner(&ent.args_raw, "DATUM_REFERENCE_COMPARTMENT")
                        .or_else(|| {
                            extract_clause_paren_inner(&ent.args_raw, "DATUM_REFERENCE_ELEMENT")
                        })
                {
                    for bid in parse_p21_ref_list(inner) {
                        collect_datum_letters_from_ref(entities, bid, visited, out);
                    }
                }
            }
            _ => {}
        }
    }
    visited.remove(&ref_id);
}

/// Extracts all ISO 10303-242 semantic PMI entities (Datums, Dimensions, Geometric Tolerances,
/// and their linked target `ADVANCED_FACE` geometry) directly from STEP Part-21 exchange text.
pub fn parse_step_ap242_semantic_pmi(step_text: &str) -> StepAp242PmiReport {
    let schema_names = extract_header_file_schemas(step_text);
    let schema_up: Vec<String> = schema_names
        .iter()
        .map(|s| s.to_ascii_uppercase())
        .collect();
    let is_ap242 = schema_up
        .iter()
        .any(|s| s.contains("AP242") || s.contains("MANAGED_MODEL_BASED_3D_ENGINEERING"));
    let is_ap203 = schema_up
        .iter()
        .any(|s| s.contains("CONFIG_CONTROL_DESIGN") || s.contains("AP203"));
    let is_ap214 = schema_up
        .iter()
        .any(|s| s.contains("AUTOMOTIVE_DESIGN") || s.contains("AP214"));

    let entities = parse_p21_entities(step_text);
    let mut warnings = Vec::new();

    // Locate the primary 3D GEOMETRIC_REPRESENTATION_CONTEXT for file length units.
    let file_ctx_id = entities
        .values()
        .find(|e| {
            e.kind == "__COMPLEX__" && {
                let up = e.args_raw.to_ascii_uppercase();
                up.contains("GEOMETRIC_REPRESENTATION_CONTEXT")
                    && up.contains("GLOBAL_UNIT_ASSIGNED_CONTEXT")
            }
        })
        .or_else(|| {
            entities
                .values()
                .find(|e| entity_has_clause(e, "GLOBAL_UNIT_ASSIGNED_CONTEXT"))
        })
        .map(|e| e.id);

    let (file_unit_name, file_length_scale_mm) = match file_ctx_id {
        Some(cid) => {
            let uname = resolve_unit_display_name(&entities, cid);
            match resolve_length_scale_mm_checked(&entities, cid, &mut BTreeSet::new()) {
                Ok(scale) => (uname, Some(scale)),
                Err(e) => {
                    warnings.push(format!("Datei-Laengeneinheit nicht aufloesbar: {e}"));
                    (uname, None)
                }
            }
        }
        None => ("unknown".into(), None),
    };
    let geom_scale_mm = file_length_scale_mm.unwrap_or(1.0);

    // Build SHAPE_ASPECT -> target ADVANCED_FACE graph via GEOMETRIC_ITEM_SPECIFIC_USAGE
    // and SHAPE_ASPECT_RELATIONSHIP (composite/group aspects).
    let mut gisu_faces_by_aspect: BTreeMap<u64, Vec<u64>> = BTreeMap::new();
    let mut aspect_children: BTreeMap<u64, Vec<u64>> = BTreeMap::new();
    let mut datum_to_feature: BTreeMap<u64, u64> = BTreeMap::new();
    let mut dim_char_reps: BTreeMap<u64, Vec<u64>> = BTreeMap::new();
    let mut plus_minus_by_dim: BTreeMap<u64, Vec<u64>> = BTreeMap::new();
    let mut diametral_gt_ids: BTreeSet<u64> = BTreeSet::new();
    let mut tol_zone_to_gts: BTreeMap<u64, Vec<u64>> = BTreeMap::new();
    let mut projected_gt_ids: BTreeSet<u64> = BTreeSet::new();

    for ent in entities.values() {
        match ent.kind.as_str() {
            "GEOMETRIC_ITEM_SPECIFIC_USAGE" => {
                let args = split_p21_args(&ent.args_raw);
                if let (Some(sa_id), Some(item_id)) = (
                    args.get(2).and_then(|a| parse_p21_ref(a)),
                    args.get(4).and_then(|a| parse_p21_ref(a)),
                ) {
                    if entities
                        .get(&item_id)
                        .is_some_and(|e| e.kind == "ADVANCED_FACE")
                    {
                        gisu_faces_by_aspect.entry(sa_id).or_default().push(item_id);
                    }
                }
            }
            "SHAPE_ASPECT_RELATIONSHIP" => {
                let args = split_p21_args(&ent.args_raw);
                if let (Some(relating_id), Some(related_id)) = (
                    args.get(2).and_then(|a| parse_p21_ref(a)),
                    args.get(3).and_then(|a| parse_p21_ref(a)),
                ) {
                    let relating_is_datum = entities
                        .get(&relating_id)
                        .is_some_and(|e| entity_has_clause(e, "DATUM"));
                    let related_is_datum = entities
                        .get(&related_id)
                        .is_some_and(|e| entity_has_clause(e, "DATUM"));
                    let relating_is_df = entities
                        .get(&relating_id)
                        .is_some_and(|e| entity_has_clause(e, "DATUM_FEATURE"));
                    let related_is_df = entities
                        .get(&related_id)
                        .is_some_and(|e| entity_has_clause(e, "DATUM_FEATURE"));

                    if related_is_datum && (relating_is_df || !relating_is_datum) {
                        datum_to_feature.entry(related_id).or_insert(relating_id);
                    } else if relating_is_datum && related_is_df {
                        datum_to_feature.entry(relating_id).or_insert(related_id);
                    } else if !related_is_datum {
                        aspect_children
                            .entry(relating_id)
                            .or_default()
                            .push(related_id);
                    }
                }
            }
            "DIMENSIONAL_CHARACTERISTIC_REPRESENTATION" => {
                let args = split_p21_args(&ent.args_raw);
                if let (Some(dim_id), Some(rep_id)) = (
                    args.first().and_then(|a| parse_p21_ref(a)),
                    args.get(1).and_then(|a| parse_p21_ref(a)),
                ) {
                    dim_char_reps.entry(dim_id).or_default().push(rep_id);
                }
            }
            "PLUS_MINUS_TOLERANCE" => {
                let args = split_p21_args(&ent.args_raw);
                if let (Some(tv_id), Some(dim_id)) = (
                    args.first().and_then(|a| parse_p21_ref(a)),
                    args.get(1).and_then(|a| parse_p21_ref(a)),
                ) {
                    plus_minus_by_dim.entry(dim_id).or_default().push(tv_id);
                }
            }
            "TOLERANCE_ZONE" => {
                let args = split_p21_args(&ent.args_raw);
                let gts = args
                    .get(4)
                    .map(|a| parse_p21_ref_list(a))
                    .unwrap_or_default();
                let form_is_diametral = args
                    .get(5)
                    .and_then(|a| parse_p21_ref(a))
                    .and_then(|fid| entities.get(&fid))
                    .is_some_and(|f| {
                        let low = f.args_raw.to_ascii_lowercase();
                        low.contains("cylindrical")
                            || low.contains("circular")
                            || low.contains("spherical")
                            || low.contains("diameter")
                    });
                if form_is_diametral {
                    for &gid in &gts {
                        diametral_gt_ids.insert(gid);
                    }
                }
                tol_zone_to_gts.insert(ent.id, gts);
            }
            _ => {}
        }
    }

    for ent in entities.values() {
        if ent.kind == "PROJECTED_ZONE_DEFINITION" {
            let args = split_p21_args(&ent.args_raw);
            if let Some(tz_id) = args.first().and_then(|a| parse_p21_ref(a)) {
                if let Some(gts) = tol_zone_to_gts.get(&tz_id) {
                    for &gid in gts {
                        projected_gt_ids.insert(gid);
                    }
                }
            }
        }
    }

    let resolve_aspect_faces = |root_sa: u64| -> Vec<u64> {
        let mut faces = Vec::new();
        let mut seen_faces: BTreeSet<u64> = BTreeSet::new();
        let mut seen_sa: BTreeSet<u64> = BTreeSet::new();
        let mut queue: std::collections::VecDeque<(u64, usize)> = std::collections::VecDeque::new();
        seen_sa.insert(root_sa);
        queue.push_back((root_sa, 0));
        while let Some((sa, depth)) = queue.pop_front() {
            if let Some(direct) = gisu_faces_by_aspect.get(&sa) {
                for &fid in direct {
                    if seen_faces.insert(fid) {
                        faces.push(fid);
                    }
                }
            }
            if depth < 32 {
                if let Some(kids) = aspect_children.get(&sa) {
                    for &kid in kids {
                        if seen_sa.insert(kid) {
                            queue.push_back((kid, depth + 1));
                        }
                    }
                }
            }
        }
        faces
    };

    let build_face_infos = |face_ids: &[u64]| -> Vec<StepTargetFaceInfo> {
        face_ids
            .iter()
            .filter_map(|&fid| inspect_advanced_face_info(&entities, fid, geom_scale_mm))
            .collect()
    };

    // 1. Extract Datums
    let mut datums = Vec::new();
    for ent in entities.values() {
        if ent.kind != "DATUM" {
            continue;
        }
        let args = split_p21_args(&ent.args_raw);
        let letter = args
            .get(4)
            .and_then(|a| parse_p21_string(a))
            .unwrap_or_default()
            .trim()
            .to_string();
        if letter.is_empty() {
            continue;
        }
        let df_id = datum_to_feature.get(&ent.id).copied();
        let face_ids = df_id.map_or_else(Vec::new, &resolve_aspect_faces);
        let target_faces = build_face_infos(&face_ids);
        datums.push(StepPmiDatumRecord {
            datum_entity_id: ent.id,
            letter,
            datum_feature_entity_id: df_id,
            target_face_entity_ids: face_ids,
            target_faces,
        });
    }

    // 2. Extract Semantic Dimensions (DIMENSIONAL_SIZE + DIMENSIONAL_LOCATION)
    let mut dimensions = Vec::new();
    for ent in entities.values() {
        let (kind, name, primary_sa, secondary_sa) = match ent.kind.as_str() {
            "DIMENSIONAL_SIZE" => {
                let args = split_p21_args(&ent.args_raw);
                let sa = args.first().and_then(|a| parse_p21_ref(a));
                let nm = args
                    .get(1)
                    .and_then(|a| parse_p21_string(a))
                    .unwrap_or_default();
                (StepPmiDimensionKind::Size, nm, sa, None)
            }
            "DIMENSIONAL_LOCATION" => {
                let args = split_p21_args(&ent.args_raw);
                let nm = args
                    .first()
                    .and_then(|a| parse_p21_string(a))
                    .unwrap_or_default();
                let sa1 = args.get(2).and_then(|a| parse_p21_ref(a));
                let sa2 = args.get(3).and_then(|a| parse_p21_ref(a));
                (StepPmiDimensionKind::Location, nm, sa1, sa2)
            }
            _ => continue,
        };

        let mut nominal_native = None;
        let mut nominal_mm = None;
        let mut lower_limit_native = None;
        let mut lower_limit_mm = None;
        let mut upper_limit_native = None;
        let mut upper_limit_mm = None;
        let mut unit_name = file_unit_name.clone();

        if let Some(rep_ids) = dim_char_reps.get(&ent.id) {
            for &rep_id in rep_ids {
                let Some(rep) = entities.get(&rep_id) else {
                    continue;
                };
                let rargs = split_p21_args(&rep.args_raw);
                let item_ids = rargs
                    .get(1)
                    .map(|a| parse_p21_ref_list(a))
                    .unwrap_or_default();
                for item_id in item_ids {
                    let Some(item) = entities.get(&item_id) else {
                        continue;
                    };
                    let Some((val_native, uid)) = extract_signed_measure_with_unit_args(item)
                    else {
                        continue;
                    };
                    let uname = resolve_unit_display_name(&entities, uid);
                    let scale_res =
                        resolve_length_scale_mm_checked(&entities, uid, &mut BTreeSet::new());
                    let val_mm = match scale_res {
                        Ok(s) if (val_native * s).is_finite() => Some(val_native * s),
                        Ok(_) => None,
                        Err(e) => {
                            warnings.push(format!(
                                "Dimension #{} Item #{item_id} Einheit nicht aufloesbar: {e}",
                                ent.id
                            ));
                            None
                        }
                    };
                    unit_name = uname;

                    let item_label = if item.kind == "__COMPLEX__" {
                        extract_clause_paren_inner(&item.args_raw, "REPRESENTATION_ITEM")
                            .and_then(parse_p21_string)
                            .unwrap_or_default()
                            .trim()
                            .to_ascii_lowercase()
                    } else {
                        split_p21_args(&item.args_raw)
                            .first()
                            .and_then(|a| parse_p21_string(a))
                            .unwrap_or_default()
                            .trim()
                            .to_ascii_lowercase()
                    };

                    if item_label.contains("lower") {
                        lower_limit_native = Some(val_native);
                        lower_limit_mm = val_mm;
                    } else if item_label.contains("upper") {
                        upper_limit_native = Some(val_native);
                        upper_limit_mm = val_mm;
                    } else {
                        nominal_native = Some(val_native);
                        nominal_mm = val_mm;
                    }
                }
            }
        }

        let mut lower_tol_native = None;
        let mut lower_tol_mm = None;
        let mut upper_tol_native = None;
        let mut upper_tol_mm = None;

        if let Some(tv_ids) = plus_minus_by_dim.get(&ent.id) {
            for &tv_id in tv_ids {
                let Some(tv) = entities.get(&tv_id) else {
                    continue;
                };
                if tv.kind != "TOLERANCE_VALUE" {
                    continue;
                }
                let targs = split_p21_args(&tv.args_raw);
                if let Some(lo_id) = targs.first().and_then(|a| parse_p21_ref(a)) {
                    if let Some(lo_ent) = entities.get(&lo_id) {
                        if let Some((v, uid)) = extract_signed_measure_with_unit_args(lo_ent) {
                            lower_tol_native = Some(v);
                            if let Ok(s) = resolve_length_scale_mm_checked(
                                &entities,
                                uid,
                                &mut BTreeSet::new(),
                            ) {
                                lower_tol_mm = Some(v * s);
                            }
                        }
                    }
                }
                if let Some(hi_id) = targs.get(1).and_then(|a| parse_p21_ref(a)) {
                    if let Some(hi_ent) = entities.get(&hi_id) {
                        if let Some((v, uid)) = extract_signed_measure_with_unit_args(hi_ent) {
                            upper_tol_native = Some(v);
                            if let Ok(s) = resolve_length_scale_mm_checked(
                                &entities,
                                uid,
                                &mut BTreeSet::new(),
                            ) {
                                upper_tol_mm = Some(v * s);
                            }
                        }
                    }
                }
            }
        }

        let target_face_entity_ids = primary_sa.map_or_else(Vec::new, &resolve_aspect_faces);
        let secondary_face_entity_ids = secondary_sa.map_or_else(Vec::new, &resolve_aspect_faces);
        let target_faces = build_face_infos(&target_face_entity_ids);

        dimensions.push(StepPmiDimensionRecord {
            entity_id: ent.id,
            kind,
            name,
            nominal_native,
            nominal_mm,
            unit_name,
            lower_tol_native,
            lower_tol_mm,
            upper_tol_native,
            upper_tol_mm,
            lower_limit_native,
            lower_limit_mm,
            upper_limit_native,
            upper_limit_mm,
            target_face_entity_ids,
            secondary_face_entity_ids,
            target_faces,
        });
    }

    // 3. Extract Semantic Geometric Tolerances (simple + complex ISO 10303-242 forms)
    let mut geom_tolerances = Vec::new();
    for ent in entities.values() {
        let Some(kind) = classify_geom_tol_kind(ent) else {
            continue;
        };
        let (name, mag_id, target_sa_id, datum_ref_ids, mut modifiers) = if ent.kind
            == "__COMPLEX__"
        {
            let Some(gt_inner) = extract_clause_paren_inner(&ent.args_raw, "GEOMETRIC_TOLERANCE")
            else {
                continue;
            };
            let gargs = split_p21_args(gt_inner);
            let nm = gargs
                .first()
                .and_then(|a| parse_p21_string(a))
                .unwrap_or_default();
            let mid = gargs.get(2).and_then(|a| parse_p21_ref(a));
            let tid = gargs.get(3).and_then(|a| parse_p21_ref(a));
            let drefs = extract_clause_paren_inner(
                &ent.args_raw,
                "GEOMETRIC_TOLERANCE_WITH_DATUM_REFERENCE",
            )
            .map(parse_p21_ref_list)
            .unwrap_or_default();

            let mut mods = Vec::new();
            if let Some(m_inner) =
                extract_clause_paren_inner(&ent.args_raw, "GEOMETRIC_TOLERANCE_WITH_MODIFIERS")
            {
                let trimmed = m_inner.trim();
                let inner = trimmed
                    .strip_prefix('(')
                    .and_then(|s| s.strip_suffix(')'))
                    .unwrap_or(trimmed);
                for tok in split_p21_args(inner) {
                    let clean = tok.trim().trim_matches('.').to_string();
                    if !clean.is_empty() {
                        mods.push(clean);
                    }
                }
            }
            if extract_clause_paren_inner(
                &ent.args_raw,
                "GEOMETRIC_TOLERANCE_WITH_DEFINED_AREA_UNIT",
            )
            .is_some()
            {
                mods.push("DEFINED_AREA_UNIT".into());
            }
            (nm, mid, tid, drefs, mods)
        } else {
            let gargs = split_p21_args(&ent.args_raw);
            let nm = gargs
                .first()
                .and_then(|a| parse_p21_string(a))
                .unwrap_or_default();
            let mid = gargs.get(2).and_then(|a| parse_p21_ref(a));
            let tid = gargs.get(3).and_then(|a| parse_p21_ref(a));
            let drefs = gargs
                .get(4)
                .map(|a| parse_p21_ref_list(a))
                .unwrap_or_default();
            (nm, mid, tid, drefs, Vec::new())
        };

        if projected_gt_ids.contains(&ent.id) {
            modifiers.push("PROJECTED_ZONE".into());
        }

        let Some(mag_eid) = mag_id else {
            warnings.push(format!(
                "GEOMETRIC_TOLERANCE #{} besitzt keine Magnitude-Referenz",
                ent.id
            ));
            continue;
        };
        let Some(mag_ent) = entities.get(&mag_eid) else {
            warnings.push(format!(
                "GEOMETRIC_TOLERANCE #{} referenziert fehlende Magnitude #{mag_eid}",
                ent.id
            ));
            continue;
        };
        let Some((val_native, uid)) = extract_signed_measure_with_unit_args(mag_ent) else {
            warnings.push(format!(
                "GEOMETRIC_TOLERANCE #{} besitzt ungueltige Magnitude #{mag_eid}",
                ent.id
            ));
            continue;
        };
        let unit_name = resolve_unit_display_name(&entities, uid);
        let value_mm = match resolve_length_scale_mm_checked(&entities, uid, &mut BTreeSet::new()) {
            Ok(scale) if (val_native * scale).is_finite() => val_native * scale,
            Ok(_) => {
                warnings.push(format!(
                    "GEOMETRIC_TOLERANCE #{} skalierter Wert nicht endlich",
                    ent.id
                ));
                continue;
            }
            Err(e) => {
                warnings.push(format!(
                    "GEOMETRIC_TOLERANCE #{} Einheit #{uid} nicht aufloesbar: {e}",
                    ent.id
                ));
                continue;
            }
        };

        let mut datum_letters = Vec::new();
        for did in datum_ref_ids {
            collect_datum_letters_from_ref(
                &entities,
                did,
                &mut BTreeSet::new(),
                &mut datum_letters,
            );
        }

        let applies_to_product_shape = target_sa_id
            .and_then(|tid| entities.get(&tid))
            .is_some_and(|t| t.kind == "PRODUCT_DEFINITION_SHAPE");
        let target_face_entity_ids = target_sa_id.map_or_else(Vec::new, &resolve_aspect_faces);
        let target_faces = build_face_infos(&target_face_entity_ids);

        geom_tolerances.push(StepPmiGeomToleranceRecord {
            entity_id: ent.id,
            kind,
            name,
            value_native: val_native,
            value_mm,
            unit_name,
            is_diametral: diametral_gt_ids.contains(&ent.id),
            datum_letters,
            modifiers,
            applies_to_product_shape,
            target_face_entity_ids,
            target_faces,
        });
    }

    StepAp242PmiReport {
        schema_names,
        is_ap242,
        is_ap203,
        is_ap214,
        file_unit_name,
        file_length_scale_mm,
        datums,
        dimensions,
        geom_tolerances,
        warnings,
    }
}

/// Extracts all `#id` numeric references appearing strictly OUTSIDE single-quoted STEP string literals.
fn extract_all_p21_refs_outside_strings(raw: &str) -> Vec<u64> {
    let bytes = raw.as_bytes();
    let mut out = Vec::new();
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
                if let Ok(id) = raw[start..j].parse::<u64>() {
                    out.push(id);
                }
                i = j;
                continue;
            }
        }
        i += 1;
    }
    out
}

/// Performs a strict ISO 10303-21 / AP242 Part-21 structural, schema, unit, and entity-graph
/// reference integrity audit (checking zero dangling `#id` references, duplicate `#id`s, unit
/// validity, and PMI `SHAPE_ASPECT`/`DATUM_FEATURE` -> `ADVANCED_FACE` target coverage).
pub fn audit_step_part21_graph(step_text: &str) -> StepPart21GraphAudit {
    let clean = strip_p21_comments(step_text);
    let has_iso_envelope = clean.contains("ISO-10303-21;") && clean.contains("END-ISO-10303-21;");
    let has_header_section = find_p21_section_marker_outside_strings(&clean, "HEADER", 0).is_some();
    let data_marker = find_p21_section_marker_outside_strings(&clean, "DATA", 0);
    let has_data_section = data_marker.is_some();
    let schema_names = extract_header_file_schemas(&clean);
    let is_ap242_mim_lf = schema_names.iter().any(|s| {
        s.to_ascii_uppercase()
            .contains("AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF")
    });

    let mut duplicate_entity_ids = Vec::new();
    let mut entities: BTreeMap<u64, P21Entity> = BTreeMap::new();
    if let Some((_, data_start)) = data_marker {
        let data_end = find_p21_section_marker_outside_strings(&clean, "ENDSEC", data_start)
            .map_or(clean.len(), |(pos, _)| pos);
        let section = &clean[data_start..data_end];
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
                    if entities.insert(ent.id, ent.clone()).is_some() {
                        duplicate_entity_ids.push(ent.id);
                    }
                }
                stmt.clear();
                idx += 1;
                continue;
            }
            stmt.push(ch);
            idx += 1;
        }
    }

    let mut dangling_refs = Vec::new();
    let mut invalid_unit_entities = Vec::new();
    let mut solid_count = 0usize;
    let mut closed_shell_count = 0usize;
    let mut open_shell_count = 0usize;
    let mut advanced_face_count = 0usize;
    let mut datum_count = 0usize;
    let mut datum_feature_count = 0usize;
    let mut datum_system_count = 0usize;
    let mut dimensional_size_count = 0usize;
    let mut dimensional_location_count = 0usize;
    let mut geom_tolerance_count = 0usize;
    let mut draughting_model_count = 0usize;

    for ent in entities.values() {
        for target_id in extract_all_p21_refs_outside_strings(&ent.args_raw) {
            if !entities.contains_key(&target_id) {
                dangling_refs.push((ent.id, target_id));
            }
        }
        let up = format!("{}({})", ent.kind, ent.args_raw).to_ascii_uppercase();
        if up.contains("PLANE_ANGLE_UNIT") && up.contains(".METRE.") {
            invalid_unit_entities.push(ent.id);
        }
        if ent.kind == "MANIFOLD_SOLID_BREP" {
            solid_count += 1;
        }
        if ent.kind == "CLOSED_SHELL" {
            closed_shell_count += 1;
        }
        if ent.kind == "OPEN_SHELL" {
            open_shell_count += 1;
        }
        if ent.kind == "ADVANCED_FACE" {
            advanced_face_count += 1;
        }
        if ent.kind == "DATUM" {
            datum_count += 1;
        }
        if entity_has_clause(ent, "DATUM_FEATURE") {
            datum_feature_count += 1;
        }
        if ent.kind == "DATUM_SYSTEM" {
            datum_system_count += 1;
        }
        if ent.kind == "DIMENSIONAL_SIZE" {
            dimensional_size_count += 1;
        }
        if ent.kind == "DIMENSIONAL_LOCATION" {
            dimensional_location_count += 1;
        }
        if classify_geom_tol_kind(ent).is_some() {
            geom_tolerance_count += 1;
        }
        if entity_has_clause(ent, "DRAUGHTING_MODEL") {
            draughting_model_count += 1;
        }
    }

    let pmi = parse_step_ap242_semantic_pmi(step_text);
    let mut pmi_aspects_with_valid_faces = 0usize;
    let mut pmi_aspects_without_faces = 0usize;
    for d in &pmi.datums {
        if d.target_face_entity_ids.is_empty() {
            pmi_aspects_without_faces += 1;
        } else {
            pmi_aspects_with_valid_faces += 1;
        }
    }
    for gt in &pmi.geom_tolerances {
        if gt.applies_to_product_shape || !gt.target_face_entity_ids.is_empty() {
            pmi_aspects_with_valid_faces += 1;
        } else {
            pmi_aspects_without_faces += 1;
        }
    }
    for dim in &pmi.dimensions {
        if !dim.target_face_entity_ids.is_empty() {
            pmi_aspects_with_valid_faces += 1;
        } else {
            pmi_aspects_without_faces += 1;
        }
    }

    let gvp_property_count = parse_step_validation_properties(step_text).len();

    let mut issues = Vec::new();
    if !has_iso_envelope {
        issues.push("Missing ISO-10303-21; / END-ISO-10303-21; envelope".into());
    }
    if !has_header_section || !has_data_section {
        issues.push("Missing HEADER; or DATA; section".into());
    }
    if !duplicate_entity_ids.is_empty() {
        issues.push(format!(
            "Duplicate Part-21 entity IDs detected ({})",
            duplicate_entity_ids.len()
        ));
    }
    if !dangling_refs.is_empty() {
        issues.push(format!(
            "Dangling Part-21 #id references detected ({})",
            dangling_refs.len()
        ));
    }
    if !invalid_unit_entities.is_empty() {
        issues.push(format!(
            "Invalid STEP unit entities (e.g. PLANE_ANGLE_UNIT with .METRE.) detected ({:?})",
            invalid_unit_entities
        ));
    }
    if pmi_aspects_without_faces > 0 {
        issues.push(format!(
            "{pmi_aspects_without_faces} semantic PMI entity/entities have no resolved ADVANCED_FACE target"
        ));
    }

    StepPart21GraphAudit {
        has_iso_envelope,
        has_header_section,
        has_data_section,
        schema_names,
        is_ap242_mim_lf,
        total_entities: entities.len(),
        duplicate_entity_ids,
        dangling_refs,
        invalid_unit_entities,
        solid_count,
        closed_shell_count,
        open_shell_count,
        advanced_face_count,
        datum_count,
        datum_feature_count,
        datum_system_count,
        dimensional_size_count,
        dimensional_location_count,
        geom_tolerance_count,
        draughting_model_count,
        gvp_property_count,
        pmi_aspects_with_valid_faces,
        pmi_aspects_without_faces,
        issues,
    }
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

    #[test]
    fn cyclic_and_unrecognized_step_units_fail_closed_without_stack_overflow_or_mm_substitution() {
        // 1. Cyclic 2-node unit reference (#10 <-> #11) must NEVER recurse infinitely or assume mm!
        let cyclic_step = "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n\
#1 = PRODUCT_DEFINITION_SHAPE('','',#2);\n\
#10 = ( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#11)) REPRESENTATION_CONTEXT('','3D') );\n\
#11 = ( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#10)) REPRESENTATION_CONTEXT('','3D') );\n\
#20 = MEASURE_REPRESENTATION_ITEM('volume measure',VOLUME_MEASURE(1000.0),#10);\n\
#21 = CARTESIAN_POINT('centre point',(0.0,0.0,0.0));\n\
#22 = REPRESENTATION('geometric validation property',(#20,#21),#10);\n\
#23 = PROPERTY_DEFINITION('geometric validation property','',#1);\n\
#24 = PROPERTY_DEFINITION_REPRESENTATION(#23,#22);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let cyc_rep =
            verify_step_validation_properties(cyclic_step, 1000.0, 600.0, [0.0; 3], 10.0, 1e-3);
        assert_eq!(
            cyc_rep.status,
            StepValidationStatus::Discrepancy,
            "cyclic STEP units must fail closed as Discrepancy, got {cyc_rep:?}"
        );
        assert!(cyc_rep.warnings.iter().any(|w| w.contains("Zyklische")));
        assert!(
            inject_step_validation_properties(cyclic_step, 1000.0, 600.0, [0.0; 3]).is_err(),
            "inject must reject cyclic context unit"
        );

        // 2. Unrecognized unit ('CUBIT') without MEASURE_WITH_UNIT must NOT silently substitute 1.0 mm!
        let unknown_unit_step = "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n\
#1 = PRODUCT_DEFINITION_SHAPE('','',#2);\n\
#10 = ( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#11)) REPRESENTATION_CONTEXT('','3D') );\n\
#11 = CONVERSION_BASED_UNIT('CUBIT',$);\n\
#20 = MEASURE_REPRESENTATION_ITEM('volume measure',VOLUME_MEASURE(1000.0),#11);\n\
#22 = REPRESENTATION('geometric validation property',(#20),#10);\n\
#23 = PROPERTY_DEFINITION('geometric validation property','',#1);\n\
#24 = PROPERTY_DEFINITION_REPRESENTATION(#23,#22);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let unk_rep = verify_step_validation_properties(
            unknown_unit_step,
            1000.0,
            600.0,
            [0.0; 3],
            10.0,
            1e-3,
        );
        assert_eq!(
            unk_rep.status,
            StepValidationStatus::Discrepancy,
            "unknown STEP unit must fail closed as Discrepancy instead of assuming mm"
        );
        assert!(
            inject_step_validation_properties(unknown_unit_step, 1000.0, 600.0, [0.0; 3]).is_err()
        );

        // 3. Explicit LENGTH_MEASURE_WITH_UNIT (custom unit = 10 mm = 1 cm) resolves accurately!
        let cm_step = "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n\
#1 = PRODUCT_DEFINITION_SHAPE('','',#2);\n\
#4 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#5 = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(10.0),#4);\n\
#6 = ( CONVERSION_BASED_UNIT('CM_CUSTOM',#5) LENGTH_UNIT() NAMED_UNIT(*) );\n\
#10 = ( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#6)) REPRESENTATION_CONTEXT('','3D') );\n\
#20 = MEASURE_REPRESENTATION_ITEM('volume measure',VOLUME_MEASURE(1.0),#6);\n\
#21 = CARTESIAN_POINT('centre point',(2.0,3.0,4.0));\n\
#22 = REPRESENTATION('geometric validation property',(#20,#21),#10);\n\
#23 = PROPERTY_DEFINITION('geometric validation property','',#1);\n\
#24 = PROPERTY_DEFINITION_REPRESENTATION(#23,#22);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let cm_rep = verify_step_validation_properties(
            cm_step,
            1000.0,
            600.0,
            [20.0, 30.0, 40.0],
            10.0,
            1e-3,
        );
        assert_eq!(
            cm_rep.status,
            StepValidationStatus::Verified,
            "custom LENGTH_MEASURE_WITH_UNIT must scale accurately: {cm_rep:?}"
        );
    }

    #[test]
    fn parse_ap242_semantic_pmi_inch_nist_schema_and_graph_audit() {
        // Minimal self-contained ISO 10303-242 Ed.2 fixture mirroring NIST FTC-07's exact
        // Part-21 encoding (INCH units, composite DATUM_FEATURE -> SHAPE_ASPECT_RELATIONSHIP
        // -> GEOMETRIC_ITEM_SPECIFIC_USAGE -> ADVANCED_FACE, DIMENSIONAL_SIZE + PLUS_MINUS_TOLERANCE,
        // and datum-linked PERPENDICULARITY_TOLERANCE + complex POSITION_TOLERANCE + FLATNESS_TOLERANCE).
        let ap242 = "ISO-10303-21;\n\
HEADER;\n\
FILE_DESCRIPTION(('NIST-schema AP242 PMI unit test'),'2;1');\n\
FILE_NAME('nist_schema_unit.stp','2026-01-01T00:00:00',(''),(''),'','','');\n\
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF { 1 0 10303 442 3 1 4 }'));\n\
ENDSEC;\n\
DATA;\n\
#1 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2 = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#1);\n\
#3 = ( CONVERSION_BASED_UNIT('INCH',#2) LENGTH_UNIT() NAMED_UNIT(*) );\n\
#4 = ( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#3)) REPRESENTATION_CONTEXT('','3D') );\n\
#5 = PRODUCT_DEFINITION_SHAPE('','',#6);\n\
#6 = PRODUCT_DEFINITION('design','',#7,#8);\n\
#7 = PRODUCT_DEFINITION_FORMATION('','',#9);\n\
#8 = PRODUCT_DEFINITION_CONTEXT('part definition',#10,'design');\n\
#9 = PRODUCT('FTC07_MINI','FTC07_MINI','',(#11));\n\
#10 = APPLICATION_CONTEXT('managed model based 3d engineering');\n\
#11 = PRODUCT_CONTEXT('',#10,'mechanical');\n\
#12 = ADVANCED_BREP_SHAPE_REPRESENTATION('',(#13),#4);\n\
#13 = MANIFOLD_SOLID_BREP('Solid1',#14);\n\
#14 = CLOSED_SHELL('',(#20,#30));\n\
#15 = CARTESIAN_POINT('',(0.0,0.5,0.0));\n\
#16 = DIRECTION('',(0.0,1.0,0.0));\n\
#17 = DIRECTION('',(0.0,0.0,1.0));\n\
#18 = AXIS2_PLACEMENT_3D('',#15,#16,#17);\n\
#19 = PLANE('',#18);\n\
#20 = ADVANCED_FACE('DatumA_Plane',(),#19,.T.);\n\
#25 = CARTESIAN_POINT('',(-5.625,0.35,3.875));\n\
#26 = DIRECTION('',(0.0,1.0,0.0));\n\
#27 = DIRECTION('',(1.0,0.0,0.0));\n\
#28 = AXIS2_PLACEMENT_3D('',#25,#26,#27);\n\
#29 = CYLINDRICAL_SURFACE('',#28,0.125);\n\
#30 = ADVANCED_FACE('DatumB_Cyl',(),#29,.F.);\n\
#40 = DATUM('',$,#5,.F.,'A');\n\
#41 = ( COMPOSITE_SHAPE_ASPECT() DATUM_FEATURE() SHAPE_ASPECT('Simple Datum.1','',#5,.T.) );\n\
#42 = SHAPE_ASPECT('F1.1',$,#5,.T.);\n\
#43 = GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#42,#12,#20);\n\
#44 = SHAPE_ASPECT_RELATIONSHIP('Simple Datum.1','',#41,#42);\n\
#45 = SHAPE_ASPECT_RELATIONSHIP('Simple Datum.1',$,#41,#40);\n\
#50 = DATUM('',$,#5,.F.,'B');\n\
#51 = ( COMPOSITE_SHAPE_ASPECT() DATUM_FEATURE() SHAPE_ASPECT('Simple Datum.2','',#5,.T.) );\n\
#52 = SHAPE_ASPECT('F3',$,#5,.T.);\n\
#53 = GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#52,#12,#30);\n\
#54 = SHAPE_ASPECT_RELATIONSHIP('Simple Datum.2','',#51,#52);\n\
#55 = SHAPE_ASPECT_RELATIONSHIP('Simple Datum.2',$,#51,#50);\n\
#60 = DATUM_REFERENCE_COMPARTMENT('',$,#5,.F.,#40,$);\n\
#61 = DATUM_SYSTEM('',$,#5,.F.,(#60));\n\
#62 = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.015),#3);\n\
#63 = PERPENDICULARITY_TOLERANCE('Perpendicularity.1','',#62,#51,(#61));\n\
#64 = TOLERANCE_ZONE_FORM('cylindrical or circular');\n\
#65 = TOLERANCE_ZONE('',$,#5,.F.,(#63),#64);\n\
#70 = DIMENSIONAL_SIZE(#51,'diameter');\n\
#71 = ( LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(POSITIVE_LENGTH_MEASURE(0.25),#3) REPRESENTATION_ITEM('nominal value') );\n\
#72 = SHAPE_DIMENSION_REPRESENTATION('',(#71),#4);\n\
#73 = DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#70,#72);\n\
#74 = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.0),#3);\n\
#75 = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.003),#3);\n\
#76 = TOLERANCE_VALUE(#74,#75);\n\
#77 = PLUS_MINUS_TOLERANCE(#76,#70);\n\
#80 = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.01),#3);\n\
#81 = ( FLATNESS_TOLERANCE() GEOMETRIC_TOLERANCE('Flatness.1','',#80,#42) GEOMETRIC_TOLERANCE_WITH_DEFINED_AREA_UNIT(.CIRCULAR.,$) );\n\
ENDSEC;\n\
END-ISO-10303-21;\n";

        let audit = audit_step_part21_graph(ap242);
        assert!(audit.has_iso_envelope && audit.is_ap242_mim_lf);
        assert!(
            audit.dangling_refs.is_empty(),
            "unexpected dangling refs: {:?}",
            audit.dangling_refs
        );
        assert!(
            audit.issues.is_empty(),
            "unexpected Part-21 audit issues: {:?}",
            audit.issues
        );

        let pmi = parse_step_ap242_semantic_pmi(ap242);
        assert!(pmi.is_ap242 && !pmi.is_ap203);
        assert_eq!(pmi.file_unit_name, "INCH");
        assert!((pmi.file_length_scale_mm.unwrap() - 25.4).abs() < 1e-9);
        assert_eq!(pmi.datums.len(), 2);
        let dat_b = pmi.datums.iter().find(|d| d.letter == "B").unwrap();
        assert_eq!(dat_b.target_face_entity_ids, vec![30]);
        assert_eq!(
            dat_b.target_faces[0].surface_kind,
            StepPmiFaceSurfaceKind::Cylinder
        );
        assert!((dat_b.target_faces[0].cylinder_diameter_mm.unwrap() - 6.35).abs() < 1e-6);

        assert_eq!(pmi.dimensions.len(), 1);
        let d1 = &pmi.dimensions[0];
        assert_eq!(d1.kind, StepPmiDimensionKind::Size);
        assert_eq!(d1.name, "diameter");
        assert_eq!(d1.unit_name, "INCH");
        assert!((d1.nominal_native.unwrap() - 0.25).abs() < 1e-9);
        assert!((d1.nominal_mm.unwrap() - 6.35).abs() < 1e-6);
        assert!((d1.lower_tol_native.unwrap() - 0.0).abs() < 1e-9);
        assert!((d1.upper_tol_native.unwrap() - 0.003).abs() < 1e-9);
        assert!((d1.upper_tol_mm.unwrap() - 0.0762).abs() < 1e-6);
        assert_eq!(d1.target_face_entity_ids, vec![30]);

        assert_eq!(pmi.geom_tolerances.len(), 2);
        let perp = pmi
            .geom_tolerances
            .iter()
            .find(|g| g.kind == StepPmiGeomTolKind::Perpendicularity)
            .unwrap();
        assert!((perp.value_native - 0.015).abs() < 1e-9);
        assert!((perp.value_mm - 0.381).abs() < 1e-6);
        assert_eq!(perp.unit_name, "INCH");
        assert!(perp.is_diametral);
        assert_eq!(perp.datum_letters, vec!["A".to_string()]);
        assert_eq!(perp.target_face_entity_ids, vec![30]);

        let flat = pmi
            .geom_tolerances
            .iter()
            .find(|g| g.kind == StepPmiGeomTolKind::Flatness)
            .unwrap();
        assert!((flat.value_mm - 0.254).abs() < 1e-6);
        assert!(flat.modifiers.iter().any(|m| m == "DEFINED_AREA_UNIT"));
        assert_eq!(flat.target_face_entity_ids, vec![20]);

        // Dangling reference must be caught by audit_step_part21_graph
        let broken = ap242.replace(
            "#63 = PERPENDICULARITY_TOLERANCE('Perpendicularity.1','',#62,#51,(#61));",
            "#63 = PERPENDICULARITY_TOLERANCE('Perpendicularity.1','',#62,#99999,(#61));",
        );
        let bad_audit = audit_step_part21_graph(&broken);
        assert!(bad_audit.dangling_refs.contains(&(63, 99999)));
        assert!(!bad_audit.issues.is_empty());
    }
}
