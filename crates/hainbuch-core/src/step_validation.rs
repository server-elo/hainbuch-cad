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
}
