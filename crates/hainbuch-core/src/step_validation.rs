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
    /// Bounding box corner (`bounding box corner point`) in mm.
    BoundingBoxCornerMm([f64; 3]),
}

/// Geometry scope under which CAx-IF Geometric Validation Properties were evaluated.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum StepGvpGeometryScope {
    /// Clean solid-only B-Rep (`open_shell_count == 0`, no supplemental surfaces).
    #[default]
    SolidOnly,
    /// Clean primary solid(s) separated from supplemental construction/PMI open shells
    /// (e.g. NIST FTC-07 AP242 `'Fill.1'` helper patches).
    SolidOnlySeparatedFromSupplemental,
    /// Primary solid(s) accompanied by ambiguous/unsupported non-solid shells or faces;
    /// GVP is explicitly flagged fail-closed rather than silently reported clean.
    SolidWithAmbiguousMixedGeometry,
    /// Zero solids; open shell/surface-only STEP file evaluated against sheet properties.
    ShellOnly,
    /// Primary B-Rep compound still contains open shells alongside solids; solid GVP MUST NOT
    /// be reported clean over polluted open shells.
    PollutedWithOpenShells,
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
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bbox_max_error_mm: Option<f64>,
    #[serde(default)]
    pub geometry_scope: StepGvpGeometryScope,
    pub warnings: Vec<String>,
    pub summary_de: String,
}

/// Maximum ASCII BREP size (`256 KiB`) embedded directly inside persisted
/// [`StepImportSupplementalProvenance`] records so `.hcad`/`.hcproj` files stay compact while
/// preserving construction/PMI patches such as NIST FTC-07 `'Fill.1'` losslessly.
pub const MAX_PERSISTED_SUPPLEMENTAL_BREP_BYTES: usize = 256 * 1024;

/// Persistent source provenance & geometry-completeness record for an imported STEP feature,
/// explicitly documenting when supplemental construction/PMI surfaces (such as NIST FTC-07
/// `'Fill.1'`) were separated from the primary solid B-Rep.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StepImportSupplementalProvenance {
    pub source_path: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source_sha256: Option<String>,
    pub classification: hainbuch_kernel::StepMixedGeometryClassification,
    /// Explicitly `true` whenever supplemental/mixed shells or faces were separated from the
    /// primary modeling solid (marking the primary solid geometry-incomplete wrt supplemental
    /// construction surfaces while preserving full source provenance).
    #[serde(default)]
    pub supplemental_geometry_omitted_from_primary_solid: bool,
    pub supplemental_shell_count: u32,
    pub supplemental_open_shell_count: u32,
    pub supplemental_closed_shell_count: u32,
    pub supplemental_face_count: u32,
    pub supplemental_area_mm2: f64,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub supplemental_entity_names: Vec<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub supplemental_bbox_min_mm: Option<[f64; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub supplemental_bbox_max_mm: Option<[f64; 3]>,
    #[serde(default)]
    pub supplemental_preview_triangle_count: usize,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub supplemental_brep_ascii: Option<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub ambiguity_reasons: Vec<String>,
}

impl StepImportSupplementalProvenance {
    /// Reconstructs the preserved separated supplemental surface geometry (e.g. NIST FTC-07
    /// `'Fill.1'`) as a live OpenCASCADE [`hainbuch_kernel::BrepSolid`] for inspection,
    /// tessellation, or separate export.
    pub fn restore_supplemental_shape(&self) -> Result<Option<hainbuch_kernel::BrepSolid>, String> {
        let Some(ref brep) = self.supplemental_brep_ascii else {
            return Ok(None);
        };
        hainbuch_kernel::BrepSolid::from_brep_ascii(brep)
            .map(Some)
            .map_err(|e| format!("Supplemental BREP reconstruction failed: {e}"))
    }
}

/// Combined STEP geometry classification and CAx-IF GVP evaluation report recorded per imported STEP feature.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StepImportEvaluationReport {
    pub path: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source_sha256: Option<String>,
    pub classification: hainbuch_kernel::StepImportClassification,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gvp: Option<StepValidationReport>,
    #[serde(default)]
    pub supplemental_geometry_omitted_from_primary_solid: bool,
    #[serde(default)]
    pub supplemental_preview_triangle_count: usize,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub supplemental_brep_ascii: Option<String>,
}

impl StepImportEvaluationReport {
    /// Reconstructs the separated supplemental B-Rep surface geometry (if present) as a live
    /// OpenCASCADE [`hainbuch_kernel::BrepSolid`].
    pub fn restore_supplemental_shape(&self) -> Result<Option<hainbuch_kernel::BrepSolid>, String> {
        let Some(ref brep) = self.supplemental_brep_ascii else {
            return Ok(None);
        };
        hainbuch_kernel::BrepSolid::from_brep_ascii(brep)
            .map(Some)
            .map_err(|e| format!("Supplemental BREP reconstruction failed: {e}"))
    }

    /// Projects this evaluation report into a persistent [`StepImportSupplementalProvenance`]
    /// suitable for storage on [`crate::PartDocument`] across `.hcad`/`.hcproj` save/reopen.
    pub fn to_supplemental_provenance(&self) -> StepImportSupplementalProvenance {
        let embedded_brep = self
            .supplemental_brep_ascii
            .as_ref()
            .filter(|s| s.len() <= MAX_PERSISTED_SUPPLEMENTAL_BREP_BYTES)
            .cloned();
        StepImportSupplementalProvenance {
            source_path: self.path.clone(),
            source_sha256: self.source_sha256.clone(),
            classification: self.classification.mixed_geometry_classification,
            supplemental_geometry_omitted_from_primary_solid: self
                .supplemental_geometry_omitted_from_primary_solid
                || self
                    .classification
                    .supplemental_geometry_omitted_from_primary_solid,
            supplemental_shell_count: self.classification.supplemental_shell_count,
            supplemental_open_shell_count: self.classification.supplemental_open_shell_count,
            supplemental_closed_shell_count: self.classification.supplemental_closed_shell_count,
            supplemental_face_count: self.classification.supplemental_face_count,
            supplemental_area_mm2: self.classification.supplemental_area_mm2,
            supplemental_entity_names: self.classification.supplemental_entity_names.clone(),
            supplemental_bbox_min_mm: self.classification.supplemental_bbox_min_mm,
            supplemental_bbox_max_mm: self.classification.supplemental_bbox_max_mm,
            supplemental_preview_triangle_count: self.supplemental_preview_triangle_count,
            supplemental_brep_ascii: embedded_brep,
            ambiguity_reasons: self.classification.ambiguity_reasons.clone(),
        }
    }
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
        ".MEGA." => 1e6,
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
            .or_else(|| extract_clause_paren_inner(&mwu.args_raw, "VOLUME_MEASURE_WITH_UNIT"))
            .or_else(|| extract_clause_paren_inner(&mwu.args_raw, "MASS_MEASURE_WITH_UNIT"))?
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
                    let is_bbox_corner = matches!(
                        name.as_str(),
                        "bounding box corner point" | "bounding box corner"
                    );
                    if is_solid_cog || is_sheet_cog || is_bbox_corner {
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
                                    } else if is_sheet_cog {
                                        Some(StepValidationQuantity::SheetCentroidMm(scaled))
                                    } else {
                                        Some(StepValidationQuantity::BoundingBoxCornerMm(scaled))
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
    verify_step_validation_properties_classified(
        step_text,
        measured_vol_mm3,
        measured_area_mm2,
        measured_cog_mm,
        None,
        char_len_mm,
        rel_tol,
        None,
    )
}

/// Verifies STEP-declared CAx-IF geometric validation properties with full awareness of STEP
/// geometry classification (clean solid, solid separated from supplemental surfaces, ambiguous
/// mixed geometry, shell-only, or polluted compound containing open shells) and optional exact
/// bounding-box corner verification.
#[allow(clippy::too_many_arguments)]
pub fn verify_step_validation_properties_classified(
    step_text: &str,
    measured_vol_mm3: f64,
    measured_area_mm2: f64,
    measured_cog_mm: [f64; 3],
    measured_bbox_mm: Option<([f64; 3], [f64; 3])>,
    char_len_mm: f64,
    rel_tol: f64,
    classification: Option<&hainbuch_kernel::StepImportClassification>,
) -> StepValidationReport {
    use hainbuch_kernel::StepMixedGeometryClassification as MixCls;

    let geometry_scope = match classification {
        Some(c) if c.solid_count > 0 && c.primary_open_shell_count > 0 => {
            StepGvpGeometryScope::PollutedWithOpenShells
        }
        Some(c) => match c.mixed_geometry_classification {
            MixCls::CleanSingleSolid | MixCls::CleanMultiSolid => StepGvpGeometryScope::SolidOnly,
            MixCls::SolidWithSupplementalSurfaces => {
                StepGvpGeometryScope::SolidOnlySeparatedFromSupplemental
            }
            MixCls::AmbiguousMixedGeometry => StepGvpGeometryScope::SolidWithAmbiguousMixedGeometry,
            MixCls::ShellOnly => StepGvpGeometryScope::ShellOnly,
        },
        None => StepGvpGeometryScope::SolidOnly,
    };

    let (stated, unit_errors) = parse_step_validation_properties_detailed(step_text);
    if stated.is_empty() && unit_errors.is_empty() {
        return StepValidationReport {
            status: StepValidationStatus::NotPresent,
            stated_properties: Vec::new(),
            checked_count: 0,
            volume_rel_error: None,
            surface_area_rel_error: None,
            centroid_error_mm: None,
            bbox_max_error_mm: None,
            geometry_scope,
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
    let mut bbox_err_opt: Option<f64> = None;

    if geometry_scope == StepGvpGeometryScope::PollutedWithOpenShells {
        let open_n = classification.map_or(0, |c| c.primary_open_shell_count);
        warnings.push(format!(
            "CAx-IF Solid-GVP kann nicht als sauber verifiziert gelten: primaere B-Rep enthaelt noch {open_n} offene Shell(s)"
        ));
    } else if geometry_scope == StepGvpGeometryScope::SolidWithAmbiguousMixedGeometry {
        let reason_txt = classification
            .map(|c| c.ambiguity_reasons.join("; "))
            .unwrap_or_default();
        warnings.push(format!(
            "CAx-IF GVP nur auf extrahiertem Volumenkoerper geprueft, aber unklare Mischgeometrie erkannt: {reason_txt}"
        ));
    }

    let mut bbox_corners_by_prop: BTreeMap<u64, Vec<[f64; 3]>> = BTreeMap::new();

    for prop in &stated {
        match prop.quantity {
            StepValidationQuantity::VolumeMm3(stated_v) => {
                checked_count += 1;
                if geometry_scope == StepGvpGeometryScope::ShellOnly {
                    vol_err_opt = Some(f64::INFINITY);
                    warnings.push(format!(
                        "CAx-IF Solid-Volumen ({stated_v:.3} mm³) angegeben, aber importierte Geometrie ist ShellOnly (0 Volumenkoerper)"
                    ));
                } else if !stated_v.is_finite()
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
            StepValidationQuantity::SheetAreaMm2(stated_a) => {
                if geometry_scope == StepGvpGeometryScope::ShellOnly {
                    checked_count += 1;
                    if !stated_a.is_finite()
                        || stated_a <= 0.0
                        || !measured_area_mm2.is_finite()
                        || measured_area_mm2 <= 0.0
                    {
                        area_err_opt = Some(f64::INFINITY);
                        warnings.push(format!(
                            "CAx-IF Flaechenmodell-Oberflaeche ungueltig (STEP-Soll {stated_a:.3} mm², OCCT-Ist {measured_area_mm2:.3} mm²)"
                        ));
                    } else {
                        let denom = stated_a.max(measured_area_mm2).max(f64::MIN_POSITIVE);
                        let rel = (measured_area_mm2 - stated_a).abs() / denom;
                        area_err_opt = Some(area_err_opt.map_or(rel, |prev| prev.max(rel)));
                        if !rel.is_finite() || rel > tol {
                            warnings.push(format!(
                                "CAx-IF Flaechenmodell-Oberflaechen-Abweichung {:.3}% (STEP-Soll {:.3} mm², OCCT-Ist {:.3} mm² > Limit {:.3}%)",
                                rel * 100.0,
                                stated_a,
                                measured_area_mm2,
                                tol * 100.0
                            ));
                        }
                    }
                }
            }
            StepValidationQuantity::SheetCentroidMm(stated_c) => {
                if geometry_scope == StepGvpGeometryScope::ShellOnly {
                    checked_count += 1;
                    let dx = measured_cog_mm[0] - stated_c[0];
                    let dy = measured_cog_mm[1] - stated_c[1];
                    let dz = measured_cog_mm[2] - stated_c[2];
                    let dist = (dx * dx + dy * dy + dz * dz).sqrt();
                    cog_err_opt = Some(cog_err_opt.map_or(dist, |prev| prev.max(dist)));
                    let limit_mm = tol * char_l;
                    if !dist.is_finite() || dist > limit_mm {
                        warnings.push(format!(
                            "CAx-IF Flaechenmodell-Schwerpunkt-Abweichung {:.4} mm (> Limit {:.4} mm)",
                            dist, limit_mm
                        ));
                    }
                }
            }
            StepValidationQuantity::BoundingBoxCornerMm(pt) => {
                bbox_corners_by_prop
                    .entry(prop.property_entity_id)
                    .or_default()
                    .push(pt);
            }
        }
    }

    if let Some((m_min, m_max)) = measured_bbox_mm {
        let limit_mm = (tol * char_l).max(0.05);
        for corners in bbox_corners_by_prop.values() {
            if corners.len() >= 2 {
                let mut s_min = [f64::INFINITY; 3];
                let mut s_max = [f64::NEG_INFINITY; 3];
                for c in corners {
                    for k in 0..3 {
                        s_min[k] = s_min[k].min(c[k]);
                        s_max[k] = s_max[k].max(c[k]);
                    }
                }
                checked_count += 1;
                let mut max_err = 0.0_f64;
                for k in 0..3 {
                    max_err = max_err
                        .max((m_min[k] - s_min[k]).abs())
                        .max((m_max[k] - s_max[k]).abs());
                }
                bbox_err_opt = Some(bbox_err_opt.map_or(max_err, |prev| prev.max(max_err)));
                if !max_err.is_finite() || max_err > limit_mm {
                    warnings.push(format!(
                        "CAx-IF Bounding-Box-Abweichung {:.4} mm (STEP-Soll [{:.3},{:.3},{:.3}]..[{:.3},{:.3},{:.3}] vs OCCT-Ist [{:.3},{:.3},{:.3}]..[{:.3},{:.3},{:.3}] > Limit {:.4} mm)",
                        max_err,
                        s_min[0], s_min[1], s_min[2],
                        s_max[0], s_max[1], s_max[2],
                        m_min[0], m_min[1], m_min[2],
                        m_max[0], m_max[1], m_max[2],
                        limit_mm
                    ));
                }
            }
        }
    }

    let status = if !warnings.is_empty() {
        StepValidationStatus::Discrepancy
    } else if checked_count == 0 {
        StepValidationStatus::NotPresent
    } else {
        StepValidationStatus::Verified
    };

    let scope_note = match geometry_scope {
        StepGvpGeometryScope::SolidOnly => "Solid",
        StepGvpGeometryScope::SolidOnlySeparatedFromSupplemental => {
            "Solid-only, Hilfsflaechen getrennt"
        }
        StepGvpGeometryScope::SolidWithAmbiguousMixedGeometry => "Unklare Mischgeometrie",
        StepGvpGeometryScope::ShellOnly => "Flaechenmodell/ShellOnly",
        StepGvpGeometryScope::PollutedWithOpenShells => "Kontaminiert durch offene Shells",
    };

    let summary_de = match status {
        StepValidationStatus::Verified => format!(
            "CAx-IF STEP Validation PASS ({checked_count} Eigenschaften [{scope_note}] verifiziert; dV={:.4}%, dA={:.4}%, dCoG={:.4} mm)",
            vol_err_opt.unwrap_or(0.0) * 100.0,
            area_err_opt.unwrap_or(0.0) * 100.0,
            cog_err_opt.unwrap_or(0.0)
        ),
        StepValidationStatus::Discrepancy => format!(
            "CAx-IF STEP Validation ABWEICHUNG ({} Befunde von {checked_count} Eigenschaften [{scope_note}]): {}",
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
        bbox_max_error_mm: bbox_err_opt,
        geometry_scope,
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
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub same_sense: Option<bool>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub vertex_bbox_min_mm: Option<[f64; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub vertex_bbox_max_mm: Option<[f64; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub vertex_centroid_mm: Option<[f64; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cone_or_torus_radius_mm: Option<f64>,
}

/// Semantic ISO 10303-242 Datum feature record (`DATUM` + `DATUM_FEATURE` + target faces).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StepPmiDatumRecord {
    pub datum_entity_id: u64,
    pub letter: String,
    pub datum_feature_entity_id: Option<u64>,
    pub target_face_entity_ids: Vec<u64>,
    pub target_faces: Vec<StepTargetFaceInfo>,
    /// Any non-`ADVANCED_FACE` geometry items (e.g. `EDGE_CURVE`, `VERTEX_POINT`) bound via
    /// `GEOMETRIC_ITEM_SPECIFIC_USAGE` to this datum aspect (surfaced fail-closed).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub non_face_target_entity_ids: Vec<(u64, String)>,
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
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub secondary_faces: Vec<StepTargetFaceInfo>,
    #[serde(default)]
    pub is_angular: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub nominal_rad: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lower_tol_rad: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub upper_tol_rad: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lower_limit_rad: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub upper_limit_rad: Option<f64>,
    /// Whether the Part-21 entity explicitly declared a secondary `SHAPE_ASPECT` reference.
    #[serde(default)]
    pub has_secondary_aspect_ref: bool,
    /// Non-`ADVANCED_FACE` items (e.g. `EDGE_CURVE`) referenced on the primary aspect.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub primary_non_face_entity_ids: Vec<(u64, String)>,
    /// Non-`ADVANCED_FACE` items (e.g. `EDGE_CURVE`) referenced on the secondary aspect.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub secondary_non_face_entity_ids: Vec<(u64, String)>,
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
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub projected_zone_length_mm: Option<f64>,
    #[serde(default)]
    pub is_composite_member: bool,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub datum_modifiers: Vec<String>,
    /// Non-`ADVANCED_FACE` items (e.g. `EDGE_CURVE`) referenced on the tolerance target aspect.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub non_face_target_entity_ids: Vec<(u64, String)>,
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
    /// Raw OCCT XCAF `GetLowerTolValue()` magnitude (negated relative to ISO signed lower deviation).
    pub lower_tol: f64,
    /// Signed lower tolerance deviation (`-lower_tol` when `is_plus_minus`, avoiding `-0.0`).
    #[serde(default)]
    pub lower_tol_signed: f64,
    pub upper_tol: f64,
    pub is_range: bool,
    pub lower_bound: f64,
    pub upper_bound: f64,
    #[serde(default)]
    pub is_angular: bool,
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
    /// Material requirement modifier read from OCCT XCAF (`""`, `"M"`, or `"L"`).
    #[serde(default)]
    pub material_requirement: String,
    /// Zone modifier read from OCCT XCAF (`""`, `"projected"`, `"runout"`, `"non_uniform"`).
    #[serde(default)]
    pub zone_modifier: String,
    #[serde(default)]
    pub zone_modifier_value_mm: f64,
    /// Additional XCAF modifiers (`"STATISTICAL_TOLERANCE"`, `"FREE_STATE"`, `"TANGENT_PLANE"`, etc.).
    #[serde(default)]
    pub modifiers: Vec<String>,
    pub semantic_name: String,
    pub face_ids: Vec<u32>,
}

/// Exact OCCT B-Rep face geometry (in mm) emitted by `STEPCAFControl_Reader` for every
/// XCAF PMI-referenced face so hydration resolves faces strictly by 3D geometric correspondence.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct XcafPmiFaceGeometry {
    pub face_id: u32,
    pub surface_kind: String,
    pub area_mm2: f64,
    pub centroid_mm: [f64; 3],
    pub normal: [f64; 3],
    pub radius_mm: f64,
    pub axis_origin_mm: [f64; 3],
    pub bbox_min_mm: [f64; 3],
    pub bbox_max_mm: [f64; 3],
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
    #[serde(default)]
    pub face_geometries: Vec<XcafPmiFaceGeometry>,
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

fn resolve_plane_angle_scale_rad_checked(
    entities: &BTreeMap<u64, P21Entity>,
    unit_id: u64,
    visited: &mut BTreeSet<u64>,
) -> Result<f64, String> {
    if visited.len() >= MAX_STEP_UNIT_RECURSION_DEPTH {
        return Err(format!(
            "STEP-Winkeleinheiten-Rekursionstiefe ueberschritten bei #{unit_id}"
        ));
    }
    if !visited.insert(unit_id) {
        return Err(format!(
            "Zyklische STEP-Winkeleinheitenreferenz bei #{unit_id}"
        ));
    }
    let res = (|| {
        let Some(ent) = entities.get(&unit_id) else {
            return Err(format!("Fehlende STEP-Winkeleinheit #{unit_id}"));
        };
        let up = format!("{}({})", ent.kind, ent.args_raw).to_ascii_uppercase();
        if up.contains("SI_UNIT") {
            let Some((mult, uname)) = parse_si_unit_args(&up) else {
                return Err(format!("Ungueltige STEP-Winkel-SI_UNIT in #{unit_id}"));
            };
            if uname == ".RADIAN." {
                return Ok(mult);
            }
            return Err(format!(
                "STEP-SI_UNIT #{unit_id} ist keine Winkeleinheit ({uname})"
            ));
        }
        if up.contains("CONVERSION_BASED_UNIT") {
            let raw = if ent.kind == "CONVERSION_BASED_UNIT" {
                ent.args_raw.as_str()
            } else {
                extract_clause_paren_inner(&ent.args_raw, "CONVERSION_BASED_UNIT")
                    .unwrap_or(ent.args_raw.as_str())
            };
            let args = split_p21_args(raw);
            if let Some(mwu_id) = args.get(1).and_then(|a| parse_p21_ref(a)) {
                let Some(mwu) = entities.get(&mwu_id) else {
                    return Err(format!(
                        "Fehlende PLANE_ANGLE_MEASURE_WITH_UNIT #{mwu_id} fuer #{unit_id}"
                    ));
                };
                if let Some((f, bu_id)) = extract_signed_measure_with_unit_args(mwu) {
                    if f.is_finite() && f > 0.0 {
                        let base = resolve_plane_angle_scale_rad_checked(entities, bu_id, visited)?;
                        let s = f * base;
                        if s.is_finite() && s > 0.0 {
                            return Ok(s);
                        }
                    }
                }
            }
            return Err(format!(
                "STEP-Winkel-CONVERSION_BASED_UNIT #{unit_id} ohne aufloesbare MEASURE_WITH_UNIT"
            ));
        }
        Err(format!(
            "Unbekannte STEP-Winkeleinheit #{unit_id} ({})",
            ent.kind
        ))
    })();
    visited.remove(&unit_id);
    res
}

fn is_plane_angle_unit_entity(entities: &BTreeMap<u64, P21Entity>, unit_id: u64) -> bool {
    let Some(ent) = entities.get(&unit_id) else {
        return false;
    };
    let up = format!("{}({})", ent.kind, ent.args_raw).to_ascii_uppercase();
    up.contains("PLANE_ANGLE_UNIT") || up.contains(".RADIAN.") || up.contains("'DEGREE'")
}

fn unitize_vec3(v: [f64; 3]) -> Option<[f64; 3]> {
    let len = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if len.is_finite() && len > 1e-12 {
        Some([v[0] / len, v[1] / len, v[2] / len])
    } else {
        None
    }
}

type AxisPlacementTriple = (Option<[f64; 3]>, Option<[f64; 3]>, Option<[f64; 3]>);
type VertexBoundsTriple = (Option<[f64; 3]>, Option<[f64; 3]>, Option<[f64; 3]>);

fn extract_axis2_placement(
    entities: &BTreeMap<u64, P21Entity>,
    axis_id: u64,
    length_scale_mm: f64,
) -> Option<AxisPlacementTriple> {
    let ax = entities.get(&axis_id)?;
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
    let z_dir = aargs
        .get(2)
        .and_then(|a| parse_p21_ref(a))
        .and_then(|did| entities.get(&did))
        .filter(|d| d.kind == "DIRECTION")
        .and_then(|d| {
            let da = split_p21_args(&d.args_raw);
            da.get(1).and_then(|c| parse_p21_vec3(c))
        })
        .and_then(unitize_vec3);
    let x_dir = aargs
        .get(3)
        .and_then(|a| parse_p21_ref(a))
        .and_then(|did| entities.get(&did))
        .filter(|d| d.kind == "DIRECTION")
        .and_then(|d| {
            let da = split_p21_args(&d.args_raw);
            da.get(1).and_then(|c| parse_p21_vec3(c))
        })
        .and_then(unitize_vec3);
    Some((orig, z_dir, x_dir))
}

fn extract_face_boundary_points_mm(
    entities: &BTreeMap<u64, P21Entity>,
    bounds_raw: &str,
    length_scale_mm: f64,
) -> VertexBoundsTriple {
    let mut bmin = [f64::INFINITY; 3];
    let mut bmax = [f64::NEG_INFINITY; 3];
    let mut sum = [0.0_f64; 3];
    let mut count = 0usize;

    let mut push_pt = |pt: [f64; 3]| {
        if pt.iter().all(|v| v.is_finite()) {
            for k in 0..3 {
                bmin[k] = bmin[k].min(pt[k]);
                bmax[k] = bmax[k].max(pt[k]);
                sum[k] += pt[k];
            }
            count += 1;
        }
    };

    let vertex_point_mm = |vp_id: u64| -> Option<[f64; 3]> {
        let vp = entities.get(&vp_id)?;
        if vp.kind != "VERTEX_POINT" {
            return None;
        }
        let vargs = split_p21_args(&vp.args_raw);
        let cp_id = vargs.get(1).and_then(|a| parse_p21_ref(a))?;
        let cp = entities.get(&cp_id)?;
        if cp.kind != "CARTESIAN_POINT" {
            return None;
        }
        let cargs = split_p21_args(&cp.args_raw);
        let p = cargs.get(1).and_then(|a| parse_p21_vec3(a))?;
        Some([
            p[0] * length_scale_mm,
            p[1] * length_scale_mm,
            p[2] * length_scale_mm,
        ])
    };

    let mut seen_edges: BTreeSet<u64> = BTreeSet::new();
    for bound_id in parse_p21_ref_list(bounds_raw) {
        let Some(bound) = entities.get(&bound_id) else {
            continue;
        };
        if bound.kind != "FACE_OUTER_BOUND" && bound.kind != "FACE_BOUND" {
            continue;
        }
        let bargs = split_p21_args(&bound.args_raw);
        let Some(loop_id) = bargs.get(1).and_then(|a| parse_p21_ref(a)) else {
            continue;
        };
        let Some(loop_ent) = entities.get(&loop_id) else {
            continue;
        };
        if loop_ent.kind != "EDGE_LOOP" {
            continue;
        }
        let largs = split_p21_args(&loop_ent.args_raw);
        let Some(oe_list) = largs.get(1) else {
            continue;
        };
        for oe_id in parse_p21_ref_list(oe_list) {
            let Some(oe) = entities.get(&oe_id) else {
                continue;
            };
            let ec_id = if oe.kind == "ORIENTED_EDGE" {
                split_p21_args(&oe.args_raw)
                    .get(3)
                    .and_then(|a| parse_p21_ref(a))
            } else if oe.kind == "EDGE_CURVE" {
                Some(oe_id)
            } else {
                None
            };
            let Some(ec_id) = ec_id else {
                continue;
            };
            if !seen_edges.insert(ec_id) {
                continue;
            }
            let Some(ec) = entities.get(&ec_id) else {
                continue;
            };
            if ec.kind != "EDGE_CURVE" {
                continue;
            }
            let eargs = split_p21_args(&ec.args_raw);
            let v1_id = eargs.get(1).and_then(|a| parse_p21_ref(a));
            let v2_id = eargs.get(2).and_then(|a| parse_p21_ref(a));
            let p1_opt = v1_id.and_then(&vertex_point_mm);
            let p2_opt = v2_id.and_then(&vertex_point_mm);
            if let Some(p1) = p1_opt {
                push_pt(p1);
            }
            if let Some(p2) = p2_opt {
                if v2_id != v1_id {
                    push_pt(p2);
                }
            }
            let same_sense = !eargs
                .get(4)
                .is_some_and(|a| a.trim().eq_ignore_ascii_case(".F."));
            // Sample interior points along curved edges (`CIRCLE` full circles & partial arcs, and
            // `B_SPLINE_CURVE*` control poles) so split half-cylinders and fillet arcs sharing
            // identical seam vertices still obtain distinct, true 3D bounding boxes and centroids!
            if let Some(curve_id) = eargs.get(3).and_then(|a| parse_p21_ref(a)) {
                if let Some(curve) = entities.get(&curve_id) {
                    if curve.kind == "CIRCLE" {
                        let cargs = split_p21_args(&curve.args_raw);
                        if let (Some(ax_id), Some(r_nat)) = (
                            cargs.get(1).and_then(|a| parse_p21_ref(a)),
                            cargs.get(2).and_then(|a| parse_p21_f64(a)),
                        ) {
                            let r_mm = r_nat * length_scale_mm;
                            if r_mm.is_finite() && r_mm > 0.0 {
                                if let Some((Some(c), Some(z), x_opt)) =
                                    extract_axis2_placement(entities, ax_id, length_scale_mm)
                                {
                                    let u = x_opt.unwrap_or_else(|| {
                                        let seed = if z[0].abs() < 0.9 {
                                            [1.0, 0.0, 0.0]
                                        } else {
                                            [0.0, 1.0, 0.0]
                                        };
                                        unitize_vec3([
                                            z[1] * seed[2] - z[2] * seed[1],
                                            z[2] * seed[0] - z[0] * seed[2],
                                            z[0] * seed[1] - z[1] * seed[0],
                                        ])
                                        .unwrap_or([1.0, 0.0, 0.0])
                                    });
                                    let v = unitize_vec3([
                                        z[1] * u[2] - z[2] * u[1],
                                        z[2] * u[0] - z[0] * u[2],
                                        z[0] * u[1] - z[1] * u[0],
                                    ])
                                    .unwrap_or([0.0, 1.0, 0.0]);
                                    if v1_id.is_some() && v1_id == v2_id {
                                        for (su, sv) in
                                            [(1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)]
                                        {
                                            push_pt([
                                                c[0] + r_mm * (su * u[0] + sv * v[0]),
                                                c[1] + r_mm * (su * u[1] + sv * v[1]),
                                                c[2] + r_mm * (su * u[2] + sv * v[2]),
                                            ]);
                                        }
                                    } else if let (Some(p1), Some(p2)) = (p1_opt, p2_opt) {
                                        let d1 = [p1[0] - c[0], p1[1] - c[1], p1[2] - c[2]];
                                        let d2 = [p2[0] - c[0], p2[1] - c[1], p2[2] - c[2]];
                                        let t1 = vec3_dot_f64(d1, v).atan2(vec3_dot_f64(d1, u));
                                        let t2 = vec3_dot_f64(d2, v).atan2(vec3_dot_f64(d2, u));
                                        let tau = std::f64::consts::TAU;
                                        let (sign, raw_dt) = if same_sense {
                                            (1.0, (t2 - t1).rem_euclid(tau))
                                        } else {
                                            (-1.0, (t1 - t2).rem_euclid(tau))
                                        };
                                        let dt = if raw_dt < 1e-6 { tau } else { raw_dt };
                                        for frac in [0.25_f64, 0.5, 0.75] {
                                            let ang = t1 + sign * frac * dt;
                                            let (s_ang, c_ang) = ang.sin_cos();
                                            push_pt([
                                                c[0] + r_mm * (c_ang * u[0] + s_ang * v[0]),
                                                c[1] + r_mm * (c_ang * u[1] + s_ang * v[1]),
                                                c[2] + r_mm * (c_ang * u[2] + s_ang * v[2]),
                                            ]);
                                        }
                                    }
                                }
                            }
                        }
                    } else if curve.kind == "B_SPLINE_CURVE_WITH_KNOTS"
                        || curve.kind == "B_SPLINE_CURVE"
                        || (curve.kind == "__COMPLEX__"
                            && curve
                                .args_raw
                                .to_ascii_uppercase()
                                .contains("B_SPLINE_CURVE"))
                    {
                        let cp_ids = if curve.kind == "__COMPLEX__" {
                            extract_clause_paren_inner(&curve.args_raw, "B_SPLINE_CURVE")
                                .and_then(|inner| {
                                    split_p21_args(inner).get(1).map(|a| parse_p21_ref_list(a))
                                })
                                .unwrap_or_default()
                        } else {
                            split_p21_args(&curve.args_raw)
                                .get(2)
                                .map(|a| parse_p21_ref_list(a))
                                .unwrap_or_default()
                        };
                        let cps: Vec<[f64; 3]> = cp_ids
                            .into_iter()
                            .filter_map(|cp_id| {
                                let cp = entities.get(&cp_id)?;
                                if cp.kind != "CARTESIAN_POINT" {
                                    return None;
                                }
                                let p = split_p21_args(&cp.args_raw)
                                    .get(1)
                                    .and_then(|a| parse_p21_vec3(a))?;
                                Some([
                                    p[0] * length_scale_mm,
                                    p[1] * length_scale_mm,
                                    p[2] * length_scale_mm,
                                ])
                            })
                            .collect();
                        if cps.len() >= 3 {
                            let interior = &cps[1..cps.len() - 1];
                            if interior.len() <= 3 {
                                for &pt in interior {
                                    push_pt(pt);
                                }
                            } else {
                                let n = interior.len();
                                for idx in [n / 4, n / 2, (3 * n) / 4] {
                                    if let Some(&pt) = interior.get(idx) {
                                        push_pt(pt);
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    if count == 0 || !bmin[0].is_finite() || !bmax[0].is_finite() {
        return (None, None, None);
    }
    let inv = 1.0 / (count as f64);
    (
        Some(bmin),
        Some(bmax),
        Some([sum[0] * inv, sum[1] * inv, sum[2] * inv]),
    )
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
    let bounds_raw = fargs.get(1).map(String::as_str).unwrap_or("");
    let surf_id = fargs.get(2).and_then(|a| parse_p21_ref(a));
    let same_sense = fargs
        .get(3)
        .and_then(|a| match a.trim().to_ascii_uppercase().as_str() {
            ".T." => Some(true),
            ".F." => Some(false),
            _ => None,
        });
    let mut surface_kind = StepPmiFaceSurfaceKind::Other;
    let mut cylinder_diameter_mm = None;
    let mut plane_origin_mm = None;
    let mut plane_normal = None;
    let mut cone_or_torus_radius_mm = None;

    if let Some(sid) = surf_id {
        if let Some(surf) = entities.get(&sid) {
            let sargs = split_p21_args(&surf.args_raw);
            let axis_id = sargs.get(1).and_then(|a| parse_p21_ref(a));
            let axis_origin_normal = axis_id.and_then(|aid| {
                let (orig, z_dir, _) = extract_axis2_placement(entities, aid, length_scale_mm)?;
                Some((orig, z_dir))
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
                "CONICAL_SURFACE" => {
                    surface_kind = StepPmiFaceSurfaceKind::Cone;
                    if let Some((orig, norm)) = axis_origin_normal {
                        plane_origin_mm = orig;
                        plane_normal = norm;
                    }
                    if let Some(r_native) = sargs.get(2).and_then(|a| parse_p21_f64(a)) {
                        let r_mm = r_native * length_scale_mm;
                        if r_mm.is_finite() && r_mm > 0.0 {
                            cone_or_torus_radius_mm = Some(r_mm);
                        }
                    }
                }
                "SPHERICAL_SURFACE" => {
                    surface_kind = StepPmiFaceSurfaceKind::Sphere;
                    if let Some((orig, norm)) = axis_origin_normal {
                        plane_origin_mm = orig;
                        plane_normal = norm;
                    }
                    if let Some(r_native) = sargs.get(2).and_then(|a| parse_p21_f64(a)) {
                        let r_mm = r_native * length_scale_mm;
                        if r_mm.is_finite() && r_mm > 0.0 {
                            cone_or_torus_radius_mm = Some(r_mm);
                        }
                    }
                }
                "TOROIDAL_SURFACE" => {
                    surface_kind = StepPmiFaceSurfaceKind::Torus;
                    if let Some((orig, norm)) = axis_origin_normal {
                        plane_origin_mm = orig;
                        plane_normal = norm;
                    }
                    if let Some(r_minor_nat) = sargs.get(3).and_then(|a| parse_p21_f64(a)) {
                        let r_mm = r_minor_nat * length_scale_mm;
                        if r_mm.is_finite() && r_mm > 0.0 {
                            cone_or_torus_radius_mm = Some(r_mm);
                        }
                    }
                }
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

    let (vertex_bbox_min_mm, vertex_bbox_max_mm, vertex_centroid_mm) =
        extract_face_boundary_points_mm(entities, bounds_raw, length_scale_mm);

    Some(StepTargetFaceInfo {
        entity_id: face_id,
        name,
        surface_kind,
        cylinder_diameter_mm,
        plane_origin_mm,
        plane_normal,
        same_sense,
        vertex_bbox_min_mm,
        vertex_bbox_max_mm,
        vertex_centroid_mm,
        cone_or_torus_radius_mm,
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

fn collect_datum_letters_and_modifiers_from_ref(
    entities: &BTreeMap<u64, P21Entity>,
    ref_id: u64,
    visited: &mut BTreeSet<u64>,
    out_letters: &mut Vec<String>,
    out_modifiers: &mut Vec<String>,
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
                        out_letters.push(clean);
                    }
                }
            }
            "DATUM_SYSTEM" => {
                let args = split_p21_args(&ent.args_raw);
                if let Some(constituents_raw) = args.get(4) {
                    for cid in parse_p21_ref_list(constituents_raw) {
                        collect_datum_letters_and_modifiers_from_ref(
                            entities,
                            cid,
                            visited,
                            out_letters,
                            out_modifiers,
                        );
                    }
                }
            }
            "DATUM_REFERENCE_COMPARTMENT" | "DATUM_REFERENCE_ELEMENT" => {
                let args = split_p21_args(&ent.args_raw);
                if let Some(base_raw) = args.get(4) {
                    if let Some(bid) = parse_p21_ref(base_raw) {
                        collect_datum_letters_and_modifiers_from_ref(
                            entities,
                            bid,
                            visited,
                            out_letters,
                            out_modifiers,
                        );
                    } else {
                        for bid in parse_p21_ref_list(base_raw) {
                            collect_datum_letters_and_modifiers_from_ref(
                                entities,
                                bid,
                                visited,
                                out_letters,
                                out_modifiers,
                            );
                        }
                    }
                }
                if let Some(mod_raw) = args.get(5) {
                    let t = mod_raw.trim();
                    if !t.is_empty() && t != "$" && t != "()" {
                        let inner = t
                            .strip_prefix('(')
                            .and_then(|r| r.strip_suffix(')'))
                            .unwrap_or(t);
                        for tok in split_p21_args(inner) {
                            let clean = tok
                                .trim()
                                .trim_start_matches("SIMPLE_DATUM_REFERENCE_MODIFIER(")
                                .trim_end_matches(')')
                                .trim_matches('.')
                                .to_string();
                            if !clean.is_empty() && clean != "$" {
                                out_modifiers.push(format!("DATUM_MODIFIER:{clean}"));
                            }
                        }
                    }
                }
            }
            "DATUM_REFERENCE" => {
                let args = split_p21_args(&ent.args_raw);
                if let Some(did) = args.get(1).and_then(|a| parse_p21_ref(a)) {
                    collect_datum_letters_and_modifiers_from_ref(
                        entities,
                        did,
                        visited,
                        out_letters,
                        out_modifiers,
                    );
                }
            }
            "__COMPLEX__" => {
                if let Some(inner) = extract_clause_paren_inner(&ent.args_raw, "DATUM") {
                    let args = split_p21_args(inner);
                    if let Some(letter) = args.last().and_then(|a| parse_p21_string(a)) {
                        let clean = letter.trim().to_string();
                        if !clean.is_empty() {
                            out_letters.push(clean);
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
                        collect_datum_letters_and_modifiers_from_ref(
                            entities,
                            bid,
                            visited,
                            out_letters,
                            out_modifiers,
                        );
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

    // Build SHAPE_ASPECT -> target ADVANCED_FACE (and non-face, e.g. EDGE_CURVE) graph via
    // GEOMETRIC_ITEM_SPECIFIC_USAGE and SHAPE_ASPECT_RELATIONSHIP (composite/group aspects).
    let mut gisu_faces_by_aspect: BTreeMap<u64, Vec<u64>> = BTreeMap::new();
    let mut gisu_non_face_by_aspect: BTreeMap<u64, Vec<(u64, String)>> = BTreeMap::new();
    let mut aspect_children: BTreeMap<u64, Vec<u64>> = BTreeMap::new();
    let mut datum_to_feature: BTreeMap<u64, u64> = BTreeMap::new();
    let mut dim_char_reps: BTreeMap<u64, Vec<u64>> = BTreeMap::new();
    let mut plus_minus_by_dim: BTreeMap<u64, Vec<u64>> = BTreeMap::new();
    let mut diametral_gt_ids: BTreeSet<u64> = BTreeSet::new();
    let mut tol_zone_to_gts: BTreeMap<u64, Vec<u64>> = BTreeMap::new();
    let mut projected_gt_lengths_mm: BTreeMap<u64, Option<f64>> = BTreeMap::new();
    let mut composite_gt_ids: BTreeSet<u64> = BTreeSet::new();

    for ent in entities.values() {
        match ent.kind.as_str() {
            "GEOMETRIC_ITEM_SPECIFIC_USAGE" => {
                let args = split_p21_args(&ent.args_raw);
                if let (Some(sa_id), Some(item_id)) = (
                    args.get(2).and_then(|a| parse_p21_ref(a)),
                    args.get(4).and_then(|a| parse_p21_ref(a)),
                ) {
                    if let Some(target_ent) = entities.get(&item_id) {
                        if target_ent.kind == "ADVANCED_FACE" {
                            gisu_faces_by_aspect.entry(sa_id).or_default().push(item_id);
                        } else {
                            gisu_non_face_by_aspect
                                .entry(sa_id)
                                .or_default()
                                .push((item_id, target_ent.kind.clone()));
                        }
                    } else {
                        gisu_non_face_by_aspect
                            .entry(sa_id)
                            .or_default()
                            .push((item_id, "MISSING_ENTITY".into()));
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
            let proj_len_mm = args
                .get(3)
                .and_then(|a| parse_p21_ref(a))
                .and_then(|mid| entities.get(&mid))
                .and_then(extract_signed_measure_with_unit_args)
                .and_then(|(v, uid)| {
                    resolve_length_scale_mm_checked(&entities, uid, &mut BTreeSet::new())
                        .ok()
                        .map(|s| v * s)
                        .filter(|x| x.is_finite())
                });
            if let Some(tz_id) = args.first().and_then(|a| parse_p21_ref(a)) {
                if let Some(gts) = tol_zone_to_gts.get(&tz_id) {
                    for &gid in gts {
                        projected_gt_lengths_mm.insert(gid, proj_len_mm);
                    }
                }
            }
        } else if ent.kind == "GEOMETRIC_TOLERANCE_RELATIONSHIP" {
            let args = split_p21_args(&ent.args_raw);
            let rel_name = args
                .first()
                .and_then(|a| parse_p21_string(a))
                .unwrap_or_default()
                .to_ascii_lowercase();
            if rel_name.contains("composite") {
                if let Some(g1) = args.get(2).and_then(|a| parse_p21_ref(a)) {
                    composite_gt_ids.insert(g1);
                }
                if let Some(g2) = args.get(3).and_then(|a| parse_p21_ref(a)) {
                    composite_gt_ids.insert(g2);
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

    let resolve_aspect_non_face_items = |root_sa: u64| -> Vec<(u64, String)> {
        let mut items = Vec::new();
        let mut seen_items: BTreeSet<u64> = BTreeSet::new();
        let mut seen_sa: BTreeSet<u64> = BTreeSet::new();
        let mut queue: std::collections::VecDeque<(u64, usize)> = std::collections::VecDeque::new();
        seen_sa.insert(root_sa);
        queue.push_back((root_sa, 0));
        while let Some((sa, depth)) = queue.pop_front() {
            if let Some(direct) = gisu_non_face_by_aspect.get(&sa) {
                for (iid, kind) in direct {
                    if seen_items.insert(*iid) {
                        items.push((*iid, kind.clone()));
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
        items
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
        let non_face_target_entity_ids =
            df_id.map_or_else(Vec::new, &resolve_aspect_non_face_items);
        let target_faces = build_face_infos(&face_ids);
        datums.push(StepPmiDatumRecord {
            datum_entity_id: ent.id,
            letter,
            datum_feature_entity_id: df_id,
            target_face_entity_ids: face_ids,
            target_faces,
            non_face_target_entity_ids,
        });
    }

    // 2. Extract Semantic Dimensions (DIMENSIONAL_SIZE + DIMENSIONAL_LOCATION + ANGULAR_*)
    let mut dimensions = Vec::new();
    for ent in entities.values() {
        let (kind, name, primary_sa, secondary_sa, mut is_angular) = match ent.kind.as_str() {
            "DIMENSIONAL_SIZE" => {
                let args = split_p21_args(&ent.args_raw);
                let sa = args.first().and_then(|a| parse_p21_ref(a));
                let nm = args
                    .get(1)
                    .and_then(|a| parse_p21_string(a))
                    .unwrap_or_default();
                (StepPmiDimensionKind::Size, nm, sa, None, false)
            }
            "ANGULAR_SIZE" => {
                let args = split_p21_args(&ent.args_raw);
                let sa = args.first().and_then(|a| parse_p21_ref(a));
                let nm = args
                    .get(1)
                    .and_then(|a| parse_p21_string(a))
                    .unwrap_or_default();
                (StepPmiDimensionKind::Size, nm, sa, None, true)
            }
            "DIMENSIONAL_LOCATION" => {
                let args = split_p21_args(&ent.args_raw);
                let nm = args
                    .first()
                    .and_then(|a| parse_p21_string(a))
                    .unwrap_or_default();
                let sa1 = args.get(2).and_then(|a| parse_p21_ref(a));
                let sa2 = args.get(3).and_then(|a| parse_p21_ref(a));
                (StepPmiDimensionKind::Location, nm, sa1, sa2, false)
            }
            "ANGULAR_LOCATION" => {
                let args = split_p21_args(&ent.args_raw);
                let nm = args
                    .first()
                    .and_then(|a| parse_p21_string(a))
                    .unwrap_or_default();
                let sa1 = args.get(2).and_then(|a| parse_p21_ref(a));
                let sa2 = args.get(3).and_then(|a| parse_p21_ref(a));
                (StepPmiDimensionKind::Location, nm, sa1, sa2, true)
            }
            _ => continue,
        };

        let mut nominal_native = None;
        let mut nominal_mm = None;
        let mut nominal_rad = None;
        let mut lower_limit_native = None;
        let mut lower_limit_mm = None;
        let mut lower_limit_rad = None;
        let mut upper_limit_native = None;
        let mut upper_limit_mm = None;
        let mut upper_limit_rad = None;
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
                    let item_is_angle = is_angular
                        || is_plane_angle_unit_entity(&entities, uid)
                        || item
                            .args_raw
                            .to_ascii_uppercase()
                            .contains("PLANE_ANGLE_MEASURE");
                    if item_is_angle {
                        is_angular = true;
                    }
                    let (val_mm, val_rad) = if item_is_angle {
                        match resolve_plane_angle_scale_rad_checked(
                            &entities,
                            uid,
                            &mut BTreeSet::new(),
                        ) {
                            Ok(s) if (val_native * s).is_finite() => (None, Some(val_native * s)),
                            Ok(_) => (None, None),
                            Err(e) => {
                                warnings.push(format!(
                                    "Winkel-Dimension #{} Item #{item_id} Einheit nicht aufloesbar: {e}",
                                    ent.id
                                ));
                                (None, None)
                            }
                        }
                    } else {
                        match resolve_length_scale_mm_checked(&entities, uid, &mut BTreeSet::new())
                        {
                            Ok(s) if (val_native * s).is_finite() => (Some(val_native * s), None),
                            Ok(_) => (None, None),
                            Err(e) => {
                                warnings.push(format!(
                                    "Dimension #{} Item #{item_id} Einheit nicht aufloesbar: {e}",
                                    ent.id
                                ));
                                (None, None)
                            }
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
                        lower_limit_rad = val_rad;
                    } else if item_label.contains("upper") {
                        upper_limit_native = Some(val_native);
                        upper_limit_mm = val_mm;
                        upper_limit_rad = val_rad;
                    } else {
                        nominal_native = Some(val_native);
                        nominal_mm = val_mm;
                        nominal_rad = val_rad;
                    }
                }
            }
        }

        let mut lower_tol_native = None;
        let mut lower_tol_mm = None;
        let mut lower_tol_rad = None;
        let mut upper_tol_native = None;
        let mut upper_tol_mm = None;
        let mut upper_tol_rad = None;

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
                            if is_angular || is_plane_angle_unit_entity(&entities, uid) {
                                if let Ok(s) = resolve_plane_angle_scale_rad_checked(
                                    &entities,
                                    uid,
                                    &mut BTreeSet::new(),
                                ) {
                                    lower_tol_rad = Some(v * s);
                                }
                            } else if let Ok(s) = resolve_length_scale_mm_checked(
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
                            if is_angular || is_plane_angle_unit_entity(&entities, uid) {
                                if let Ok(s) = resolve_plane_angle_scale_rad_checked(
                                    &entities,
                                    uid,
                                    &mut BTreeSet::new(),
                                ) {
                                    upper_tol_rad = Some(v * s);
                                }
                            } else if let Ok(s) = resolve_length_scale_mm_checked(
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
        let primary_non_face_entity_ids =
            primary_sa.map_or_else(Vec::new, &resolve_aspect_non_face_items);
        let secondary_non_face_entity_ids =
            secondary_sa.map_or_else(Vec::new, &resolve_aspect_non_face_items);
        let target_faces = build_face_infos(&target_face_entity_ids);
        let secondary_faces = build_face_infos(&secondary_face_entity_ids);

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
            secondary_faces,
            is_angular,
            nominal_rad,
            lower_tol_rad,
            upper_tol_rad,
            lower_limit_rad,
            upper_limit_rad,
            has_secondary_aspect_ref: secondary_sa.is_some(),
            primary_non_face_entity_ids,
            secondary_non_face_entity_ids,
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
            if extract_clause_paren_inner(&ent.args_raw, "UNEQUALLY_DISPOSED_GEOMETRIC_TOLERANCE")
                .is_some()
            {
                mods.push("UNEQUAL_BILATERAL".into());
            }
            if extract_clause_paren_inner(
                &ent.args_raw,
                "GEOMETRIC_TOLERANCE_WITH_MAXIMUM_TOLERANCE",
            )
            .is_some()
            {
                mods.push("MAX_TOLERANCE".into());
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

        let projected_zone_length_mm = if let Some(&plen) = projected_gt_lengths_mm.get(&ent.id) {
            modifiers.push("PROJECTED_ZONE".into());
            plen
        } else {
            None
        };
        let is_composite_member = composite_gt_ids.contains(&ent.id);
        if is_composite_member {
            modifiers.push("COMPOSITE_FCF".into());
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
        let mut datum_modifiers = Vec::new();
        for did in datum_ref_ids {
            collect_datum_letters_and_modifiers_from_ref(
                &entities,
                did,
                &mut BTreeSet::new(),
                &mut datum_letters,
                &mut datum_modifiers,
            );
        }

        let applies_to_product_shape = target_sa_id
            .and_then(|tid| entities.get(&tid))
            .is_some_and(|t| t.kind == "PRODUCT_DEFINITION_SHAPE");
        let target_face_entity_ids = target_sa_id.map_or_else(Vec::new, &resolve_aspect_faces);
        let non_face_target_entity_ids =
            target_sa_id.map_or_else(Vec::new, &resolve_aspect_non_face_items);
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
            projected_zone_length_mm,
            is_composite_member,
            datum_modifiers,
            non_face_target_entity_ids,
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
        if ent.kind == "DIMENSIONAL_SIZE" || ent.kind == "ANGULAR_SIZE" {
            dimensional_size_count += 1;
        }
        if ent.kind == "DIMENSIONAL_LOCATION" || ent.kind == "ANGULAR_LOCATION" {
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
        let has_required_faces = !dim.target_face_entity_ids.is_empty()
            && (dim.kind != StepPmiDimensionKind::Location
                || !dim.secondary_face_entity_ids.is_empty());
        if has_required_faces {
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

// ============================================================================
// Desktop ISO 10303-242 Semantic PMI Hydration Engine (Strict SI + Geometric Face Binding)
// ============================================================================

/// Persistent TNP + geometric face binding for a single resolved STEP `ADVANCED_FACE` target.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct HydratedStepFaceBinding {
    pub step_face_entity_id: u64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub target_face_id: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tnp_face_key: Option<crate::tnp::TnpFaceKey>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub target_face_signature: Option<crate::FaceSignature>,
    pub match_source: String,
}

/// Hydrated ISO 10303-242 dimensional tolerance persisted on [`crate::PartDocument`] in strict
/// SI units (`mm` for linear dimensions, `rad` for angular dimensions).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct HydratedStepDimension {
    pub step_entity_id: u64,
    pub kind: StepPmiDimensionKind,
    pub name: String,
    #[serde(default)]
    pub is_angular: bool,
    pub source_unit_name: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub nominal_si: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lower_tol_si: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub upper_tol_si: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lower_limit_si: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub upper_limit_si: Option<f64>,
    pub formatted_si: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub target_face_id: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tnp_face_key: Option<crate::tnp::TnpFaceKey>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub target_face_signature: Option<crate::FaceSignature>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub target_faces: Vec<HydratedStepFaceBinding>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub secondary_faces: Vec<HydratedStepFaceBinding>,
}

impl HydratedStepDimension {
    /// Expected number of member faces on the primary feature aspect.
    pub fn expected_primary_members(&self) -> usize {
        if !self.target_faces.is_empty() {
            self.target_faces.len()
        } else {
            usize::from(self.target_face_id.is_some() || self.tnp_face_key.is_some())
        }
    }

    /// Number of currently resolved member faces on the primary feature aspect.
    pub fn resolved_primary_members(&self) -> usize {
        if !self.target_faces.is_empty() {
            self.target_faces
                .iter()
                .filter(|fb| fb.target_face_id.is_some())
                .count()
        } else {
            usize::from(self.target_face_id.is_some())
        }
    }

    /// Expected number of member faces on the secondary feature aspect (non-zero for `Location`).
    pub fn expected_secondary_members(&self) -> usize {
        self.secondary_faces.len()
    }

    /// Number of currently resolved member faces on the secondary feature aspect.
    pub fn resolved_secondary_members(&self) -> usize {
        self.secondary_faces
            .iter()
            .filter(|fb| fb.target_face_id.is_some())
            .count()
    }

    /// Whether this dimension requires a secondary feature reference (`DIMENSIONAL_LOCATION` / `ANGULAR_LOCATION`).
    pub fn requires_secondary_target(&self) -> bool {
        self.kind == StepPmiDimensionKind::Location
    }

    /// True if any declared primary or secondary multi-face member failed to resolve.
    pub fn has_partial_member_loss(&self) -> bool {
        let prim_partial = !self.target_faces.is_empty()
            && self.resolved_primary_members() < self.target_faces.len();
        let sec_partial = !self.secondary_faces.is_empty()
            && self.resolved_secondary_members() < self.secondary_faces.len();
        prim_partial || sec_partial
    }
}

/// Persistent multi-face binding scope (`resolved_members / expected_members`) for a hydrated
/// ISO 10303-242 Datum feature (e.g. split cylindrical Datum B or coplanar multi-pad Datum A),
/// surviving `.hcad`/`.hcproj` Save/Reopen and parametric TNP-Edits.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct HydratedStepDatumScope {
    pub letter: String,
    pub datum_entity_id: u64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub datum_feature_entity_id: Option<u64>,
    pub expected_members: usize,
    pub resolved_members: usize,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub member_faces: Vec<HydratedStepFaceBinding>,
}

impl HydratedStepDatumScope {
    pub fn is_complete(&self) -> bool {
        self.expected_members > 0 && self.resolved_members >= self.expected_members
    }

    pub fn resolved_live_face_ids(&self) -> Vec<u32> {
        let mut out = Vec::new();
        for fb in &self.member_faces {
            if let Some(fid) = fb.target_face_id {
                if !out.contains(&fid) {
                    out.push(fid);
                }
            }
        }
        out
    }
}

/// Persistent multi-face binding scope (`resolved_members / expected_members`) for a hydrated
/// ISO 10303-242 GD&T feature control frame, surviving `.hcad`/`.hcproj` Save/Reopen and TNP-Edits.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct HydratedStepGdtScope {
    /// Index into `PartDocument::pmi_gdt`.
    pub gdt_index: usize,
    pub step_entity_id: u64,
    pub expected_members: usize,
    pub resolved_members: usize,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub member_faces: Vec<HydratedStepFaceBinding>,
}

impl HydratedStepGdtScope {
    pub fn is_complete(&self) -> bool {
        self.expected_members > 0 && self.resolved_members >= self.expected_members
    }

    pub fn resolved_live_face_ids(&self) -> Vec<u32> {
        let mut out = Vec::new();
        for fb in &self.member_faces {
            if let Some(fid) = fb.target_face_id {
                if !out.contains(&fid) {
                    out.push(fid);
                }
            }
        }
        out
    }
}

/// Explicit fail-closed category for unsupported, complex, or unresolved STEP AP242 PMI items.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum StepPmiUnsupportedKind {
    ProjectedToleranceZone,
    MaterialConditionModifier,
    UnequalBilateralProfile,
    CompositeFeatureControlFrame,
    DefinedAreaUnit,
    OtherComplexModifier,
    ProductWideWithoutExplicitFaces,
    UnsupportedToleranceType,
    UnresolvedTargetFace,
    UnresolvableUnit,
    /// Two or more live B-Rep faces matched a STEP target face with indistinguishable 3D geometry
    /// (fail-closed: never broken by arbitrary `FaceId` tie-breaker or cross-feature XCAF union).
    AmbiguousTargetFace,
    /// A multi-face STEP feature (`COMPOSITE_SHAPE_ASPECT` / split cylinder / multi-pad datum)
    /// resolved only a strict subset of its expected member faces (`resolved < expected`).
    PartialMultiFaceResolution,
    /// A two-feature dimension (`DIMENSIONAL_LOCATION` / `ANGULAR_LOCATION`) lacked a resolved
    /// required secondary feature reference (missing aspect, unreachable face, or non-face
    /// `EDGE_CURVE` target).
    MissingRequiredSecondaryTarget,
}

/// Transparent fail-closed record of an unsupported/complex PMI construct or unresolved target
/// persisted on [`crate::PartDocument`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StepPmiUnsupportedRecord {
    pub entity_kind: String,
    pub step_entity_id: u64,
    pub label: String,
    pub kind: StepPmiUnsupportedKind,
    pub modifier_code: String,
    pub hydrated_base_callout: bool,
    pub detail: String,
}

/// Typed OCCT-XCAF-verified geometric tolerance modifier attached to a hydrated `pmi_gdt`
/// callout on [`crate::PartDocument`] (persisted across `.hcad`/`.hcproj` save/reopen).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct HydratedStepGdtModifier {
    /// Index into `PartDocument::pmi_gdt`.
    pub gdt_index: usize,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub step_entity_id: Option<u64>,
    pub modifier: hainbuch_kernel::PmiGdtModifier,
}

/// Maps an ISO 10303-242 tolerance-level modifier token to a verified native OCCT 7.9.3 XCAF
/// [`hainbuch_kernel::PmiGdtModifier`].
///
/// Only modifiers proven to round-trip faithfully through BOTH Part-21 inspection AND independent
/// OCCT 7.9.3 `STEPCAFControl_Reader` readback are returned as `Some(...)`. Any modifier dropped
/// or mangled by OCCT 7.9.3 (notably `PROJECTED_ZONE` `(P)`, `DEFINED_AREA_UNIT`, `COMPOSITE_FCF`,
/// `UNEQUAL_BILATERAL`, datum-level modifiers) returns `None` and remains strictly fail-closed.
pub fn map_step_modifier_to_native_xcaf(mod_code: &str) -> Option<hainbuch_kernel::PmiGdtModifier> {
    let up = mod_code.trim().trim_matches('.').to_ascii_uppercase();
    match up.as_str() {
        "MAXIMUM_MATERIAL_REQUIREMENT" | "M" | "(M)" | "MMC" => {
            Some(hainbuch_kernel::PmiGdtModifier::MaximumMaterialRequirement)
        }
        "LEAST_MATERIAL_REQUIREMENT" | "L" | "(L)" | "LMC" => {
            Some(hainbuch_kernel::PmiGdtModifier::LeastMaterialRequirement)
        }
        "STATISTICAL_TOLERANCE" | "ST" | "<ST>" => {
            Some(hainbuch_kernel::PmiGdtModifier::StatisticalTolerance)
        }
        "FREE_STATE" | "F" | "(F)" => Some(hainbuch_kernel::PmiGdtModifier::FreeState),
        "TANGENT_PLANE" | "T" | "(T)" => Some(hainbuch_kernel::PmiGdtModifier::TangentPlane),
        _ => None,
    }
}

/// Summary report from hydrating ISO 10303-242 semantic PMI into a [`crate::PartDocument`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StepPmiHydrationReport {
    pub source_path: String,
    pub schema_names: Vec<String>,
    pub is_ap242: bool,
    pub source_unit_name: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source_length_scale_mm: Option<f64>,
    pub total_step_datums: usize,
    pub hydrated_datums: usize,
    pub total_step_gdt: usize,
    pub hydrated_gdt: usize,
    #[serde(default)]
    pub hydrated_gdt_modifiers: usize,
    pub total_step_dimensions: usize,
    pub hydrated_dimensions: usize,
    pub unresolved_target_count: usize,
    #[serde(default)]
    pub ambiguous_target_count: usize,
    #[serde(default)]
    pub partial_multi_face_count: usize,
    #[serde(default)]
    pub missing_secondary_target_count: usize,
    pub unsupported_or_complex_count: usize,
    /// Fail-closed release-readiness gate: `true` ONLY when every datum, dimension (primary AND
    /// required secondary roles), and tolerance resolved all expected members cleanly and
    /// unambiguously to live solid faces in SI units with zero unsupported/complex modifiers.
    pub is_release_grade_complete: bool,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub warnings: Vec<String>,
}

/// Complete output of [`hydrate_step_semantic_pmi_from_parts`].
#[derive(Debug, Clone)]
pub struct StepPmiHydrationOutput {
    pub datums: Vec<crate::drawing::DatumTag>,
    pub datum_scopes: Vec<HydratedStepDatumScope>,
    pub gdt: Vec<crate::drawing::GdtCallout>,
    pub gdt_scopes: Vec<HydratedStepGdtScope>,
    pub gdt_modifiers: Vec<HydratedStepGdtModifier>,
    pub dimensions: Vec<HydratedStepDimension>,
    pub unsupported_or_complex: Vec<StepPmiUnsupportedRecord>,
    pub report: StepPmiHydrationReport,
}

fn face_centroid_f64(f: &hainbuch_kernel::FaceInfo) -> [f64; 3] {
    f.centroid_f64.unwrap_or([
        f64::from(f.centroid[0]),
        f64::from(f.centroid[1]),
        f64::from(f.centroid[2]),
    ])
}

fn face_axis_origin_f64(f: &hainbuch_kernel::FaceInfo) -> [f64; 3] {
    f.axis_origin_f64.unwrap_or([
        f64::from(f.axis_origin[0]),
        f64::from(f.axis_origin[1]),
        f64::from(f.axis_origin[2]),
    ])
}

fn face_bbox_f64(f: &hainbuch_kernel::FaceInfo) -> ([f64; 3], [f64; 3]) {
    let bmin = f.bbox_min_f64.unwrap_or([
        f64::from(f.bbox_min[0]),
        f64::from(f.bbox_min[1]),
        f64::from(f.bbox_min[2]),
    ]);
    let bmax = f.bbox_max_f64.unwrap_or([
        f64::from(f.bbox_max[0]),
        f64::from(f.bbox_max[1]),
        f64::from(f.bbox_max[2]),
    ]);
    (bmin, bmax)
}

fn vec3_dist_f64(a: [f64; 3], b: [f64; 3]) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}

fn vec3_dot_f64(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn point_to_line_dist_f64(pt: [f64; 3], line_origin: [f64; 3], line_dir_unit: [f64; 3]) -> f64 {
    let d = [
        pt[0] - line_origin[0],
        pt[1] - line_origin[1],
        pt[2] - line_origin[2],
    ];
    let proj = vec3_dot_f64(d, line_dir_unit);
    let perp = [
        d[0] - proj * line_dir_unit[0],
        d[1] - proj * line_dir_unit[1],
        d[2] - proj * line_dir_unit[2],
    ];
    (perp[0] * perp[0] + perp[1] * perp[1] + perp[2] * perp[2]).sqrt()
}

fn bbox_gap_f64(a_min: [f64; 3], a_max: [f64; 3], b_min: [f64; 3], b_max: [f64; 3]) -> f64 {
    let mut sq = 0.0_f64;
    for k in 0..3 {
        let g = if a_max[k] < b_min[k] {
            b_min[k] - a_max[k]
        } else if b_max[k] < a_min[k] {
            a_min[k] - b_max[k]
        } else {
            0.0
        };
        sq += g * g;
    }
    sq.sqrt()
}

fn bbox_corner_diff_f64(a_min: [f64; 3], a_max: [f64; 3], b_min: [f64; 3], b_max: [f64; 3]) -> f64 {
    let mut err = 0.0_f64;
    for k in 0..3 {
        err = err
            .max((a_min[k] - b_min[k]).abs())
            .max((a_max[k] - b_max[k]).abs());
    }
    err
}

fn surface_kind_matches_step(
    live: hainbuch_kernel::SurfaceKind,
    step: StepPmiFaceSurfaceKind,
) -> bool {
    use hainbuch_kernel::SurfaceKind as SK;
    match step {
        StepPmiFaceSurfaceKind::Plane => live == SK::Plane,
        StepPmiFaceSurfaceKind::Cylinder => live == SK::Cylinder,
        StepPmiFaceSurfaceKind::Cone => live == SK::Cone,
        StepPmiFaceSurfaceKind::Sphere => live == SK::Sphere,
        StepPmiFaceSurfaceKind::Torus => live == SK::Torus,
        StepPmiFaceSurfaceKind::BSpline => matches!(live, SK::BSpline | SK::Other),
        StepPmiFaceSurfaceKind::Other => true,
    }
}

fn surface_kind_matches_xcaf_str(live: hainbuch_kernel::SurfaceKind, xcaf_kind: &str) -> bool {
    use hainbuch_kernel::SurfaceKind as SK;
    match xcaf_kind {
        "plane" => live == SK::Plane,
        "cylinder" => live == SK::Cylinder,
        "cone" => live == SK::Cone,
        "sphere" => live == SK::Sphere,
        "torus" => live == SK::Torus,
        "bspline" => matches!(live, SK::BSpline | SK::Other),
        _ => true,
    }
}

/// Maps XCAF `STEPCAFControl_Reader` face IDs to live imported solid `FaceInfo::id` strictly by
/// unambiguous 6-DOF 3D geometric correspondence (surface type, area, centroid, normal, bbox, radius)
/// — NEVER blindly trusting raw face indices across readers or tie-breaking ambiguous matches by
/// arbitrary `FaceId`.
fn map_xcaf_faces_to_live_solid(
    xcaf: &StepXcafPmiReport,
    mesh: &hainbuch_kernel::RenderMesh,
    char_len_mm: f64,
) -> BTreeMap<u32, u32> {
    let mut out = BTreeMap::new();
    let pos_tol = (char_len_mm * 1e-3).clamp(0.05, 0.5);
    let ambig_eps = (char_len_mm * 2e-4).clamp(0.02, 0.15);
    for xg in &xcaf.face_geometries {
        let mut cands: Vec<(u32, f64)> = Vec::new();
        for f in &mesh.faces {
            if !surface_kind_matches_xcaf_str(f.surface_type, &xg.surface_kind) {
                continue;
            }
            let area_denom = f.area_mm2.abs().max(xg.area_mm2.abs()).max(1e-6);
            let area_rel = (f.area_mm2 - xg.area_mm2).abs() / area_denom;
            if area_rel > 0.03 {
                continue;
            }
            let cen = face_centroid_f64(f);
            let cen_dist = vec3_dist_f64(cen, xg.centroid_mm);
            if !cen_dist.is_finite() || cen_dist > pos_tol {
                continue;
            }
            let (fbmin, fbmax) = face_bbox_f64(f);
            let bdiff = bbox_corner_diff_f64(fbmin, fbmax, xg.bbox_min_mm, xg.bbox_max_mm);
            if !bdiff.is_finite() || bdiff > pos_tol * 2.0 {
                continue;
            }
            if let (Some(fnorm), Some(xnorm)) = (
                unitize_vec3([
                    f64::from(f.normal[0]),
                    f64::from(f.normal[1]),
                    f64::from(f.normal[2]),
                ]),
                unitize_vec3(xg.normal),
            ) {
                if vec3_dot_f64(fnorm, xnorm).abs() < 0.995 {
                    continue;
                }
            }
            if xg.surface_kind == "cylinder" && xg.radius_mm > 0.0 {
                let r_tol = (xg.radius_mm * 0.005).max(0.02);
                if (f.radius_mm - xg.radius_mm).abs() > r_tol {
                    continue;
                }
            }
            let score = cen_dist + 0.5 * bdiff + 5.0 * area_rel;
            cands.push((f.id, score));
        }
        cands.sort_by(|a, b| a.1.total_cmp(&b.1));
        if let Some(&(best_id, s0)) = cands.first() {
            let is_ambig = cands
                .get(1)
                .is_some_and(|&(_, s1)| (s1 - s0) <= ambig_eps && s1 <= s0 * 1.25 + ambig_eps);
            if !is_ambig {
                out.insert(xg.face_id, best_id);
            }
        }
    }
    out
}

enum StepFaceMatchOutcome {
    Resolved { live_face_id: u32 },
    Ambiguous { candidate_face_ids: Vec<u32> },
    Unresolved,
}

/// Resolves a single STEP Part-21 `StepTargetFaceInfo` to a live solid face strictly via pure 3D
/// geometric correspondence (surface type, cylinder axis/diameter, plane normal/offset, and
/// boundary vertex/arc/B-spline bbox & centroid). Fails closed as `Ambiguous` when two or more
/// live faces are geometrically indistinguishable (NEVER tie-breaking by arbitrary `FaceId` or
/// allowing a cross-feature XCAF hint union to override geometric distance).
fn resolve_step_face_to_live_solid(
    step_face: &StepTargetFaceInfo,
    mesh: &hainbuch_kernel::RenderMesh,
    char_len_mm: f64,
) -> StepFaceMatchOutcome {
    let linear_tol = (char_len_mm * 1e-3).clamp(0.05, 0.5);
    let bbox_tol = (char_len_mm * 5e-3).clamp(0.5, 3.0);
    let ambig_eps = (char_len_mm * 2e-4).clamp(0.02, 0.15);

    let has_plane_geom = step_face.plane_normal.is_some() && step_face.plane_origin_mm.is_some();
    let has_vertex_bbox =
        step_face.vertex_bbox_min_mm.is_some() && step_face.vertex_bbox_max_mm.is_some();
    match step_face.surface_kind {
        StepPmiFaceSurfaceKind::Plane => {
            if !has_plane_geom && !has_vertex_bbox {
                return StepFaceMatchOutcome::Unresolved;
            }
        }
        StepPmiFaceSurfaceKind::Cylinder => {
            if step_face.cylinder_diameter_mm.is_none() && !has_plane_geom && !has_vertex_bbox {
                return StepFaceMatchOutcome::Unresolved;
            }
        }
        _ => {
            if !has_vertex_bbox {
                return StepFaceMatchOutcome::Unresolved;
            }
        }
    }

    let mut candidates: Vec<(u32, f64)> = Vec::new();
    for f in &mesh.faces {
        if !surface_kind_matches_step(f.surface_type, step_face.surface_kind) {
            continue;
        }
        let cen = face_centroid_f64(f);
        let (fbmin, fbmax) = face_bbox_f64(f);
        let fnorm = unitize_vec3([
            f64::from(f.normal[0]),
            f64::from(f.normal[1]),
            f64::from(f.normal[2]),
        ]);
        let mut score = 0.0_f64;

        match step_face.surface_kind {
            StepPmiFaceSurfaceKind::Cylinder => {
                if let Some(d_mm) = step_face.cylinder_diameter_mm {
                    let d_tol = (d_mm * 0.005).max(0.05);
                    let d_err = (2.0 * f.radius_mm - d_mm).abs();
                    if !d_err.is_finite() || d_err > d_tol {
                        continue;
                    }
                    score += d_err * 10.0;
                }
                if let Some(s_axis) = step_face.plane_normal.and_then(unitize_vec3) {
                    let Some(fn_u) = fnorm else {
                        continue;
                    };
                    let align = vec3_dot_f64(fn_u, s_axis).abs();
                    if align < 0.995 {
                        continue;
                    }
                    score += (1.0 - align) * 100.0;
                    if let Some(s_orig) = step_face.plane_origin_mm {
                        let f_orig = face_axis_origin_f64(f);
                        let ax_dist = point_to_line_dist_f64(f_orig, s_orig, s_axis);
                        if !ax_dist.is_finite() || ax_dist > linear_tol {
                            continue;
                        }
                        score += ax_dist * 5.0;
                    }
                }
                if let (Some(vbmin), Some(vbmax)) =
                    (step_face.vertex_bbox_min_mm, step_face.vertex_bbox_max_mm)
                {
                    let r_pad = step_face
                        .cylinder_diameter_mm
                        .map_or(0.5, |d| (0.55 * d).max(0.5));
                    let gap = bbox_gap_f64(fbmin, fbmax, vbmin, vbmax);
                    if !gap.is_finite() || gap > bbox_tol + r_pad {
                        continue;
                    }
                    let bdiff = bbox_corner_diff_f64(fbmin, fbmax, vbmin, vbmax);
                    score += gap + 0.5 * bdiff;
                    if let Some(vcen) = step_face.vertex_centroid_mm {
                        score += 0.5 * vec3_dist_f64(cen, vcen);
                    }
                }
            }
            StepPmiFaceSurfaceKind::Plane => {
                if let Some(s_norm) = step_face.plane_normal.and_then(unitize_vec3) {
                    let Some(fn_u) = fnorm else {
                        continue;
                    };
                    let align = vec3_dot_f64(fn_u, s_norm).abs();
                    if align < 0.995 {
                        continue;
                    }
                    score += (1.0 - align) * 100.0;
                    if let Some(s_orig) = step_face.plane_origin_mm {
                        let plane_dist = vec3_dot_f64(
                            [cen[0] - s_orig[0], cen[1] - s_orig[1], cen[2] - s_orig[2]],
                            s_norm,
                        )
                        .abs();
                        if !plane_dist.is_finite() || plane_dist > linear_tol {
                            continue;
                        }
                        score += plane_dist * 10.0;
                    }
                }
                if let (Some(vbmin), Some(vbmax)) =
                    (step_face.vertex_bbox_min_mm, step_face.vertex_bbox_max_mm)
                {
                    let bdiff = bbox_corner_diff_f64(fbmin, fbmax, vbmin, vbmax);
                    let gap = bbox_gap_f64(fbmin, fbmax, vbmin, vbmax);
                    if !gap.is_finite() || gap > bbox_tol {
                        continue;
                    }
                    if bdiff > bbox_tol * 4.0 {
                        // Allow minor arc/fillet overhang where circle chords differ from exact bbox,
                        // while still rejecting far-away disjoint coplanar faces.
                        let sc = [
                            0.5 * (vbmin[0] + vbmax[0]),
                            0.5 * (vbmin[1] + vbmax[1]),
                            0.5 * (vbmin[2] + vbmax[2]),
                        ];
                        let fc = [
                            0.5 * (fbmin[0] + fbmax[0]),
                            0.5 * (fbmin[1] + fbmax[1]),
                            0.5 * (fbmin[2] + fbmax[2]),
                        ];
                        let s_diag = vec3_dist_f64(vbmin, vbmax).max(1.0);
                        if vec3_dist_f64(sc, fc) > (0.5 * s_diag).max(bbox_tol) {
                            continue;
                        }
                    }
                    score += 0.5 * bdiff;
                    if let Some(vcen) = step_face.vertex_centroid_mm {
                        score += 0.25 * vec3_dist_f64(cen, vcen);
                    }
                }
            }
            StepPmiFaceSurfaceKind::Cone
            | StepPmiFaceSurfaceKind::Sphere
            | StepPmiFaceSurfaceKind::Torus
            | StepPmiFaceSurfaceKind::BSpline
            | StepPmiFaceSurfaceKind::Other => {
                if let Some(r_mm) = step_face.cone_or_torus_radius_mm {
                    if f.radius_mm.is_finite() && f.radius_mm > 1e-6 {
                        let r_tol = (r_mm * 0.05).max(0.1);
                        if (f.radius_mm - r_mm).abs() > r_tol {
                            continue;
                        }
                    }
                }
                if let (Some(vbmin), Some(vbmax)) =
                    (step_face.vertex_bbox_min_mm, step_face.vertex_bbox_max_mm)
                {
                    let gap = bbox_gap_f64(fbmin, fbmax, vbmin, vbmax);
                    let r_pad = step_face.cone_or_torus_radius_mm.unwrap_or(0.5).max(0.5);
                    if !gap.is_finite() || gap > bbox_tol + r_pad {
                        continue;
                    }
                    score += gap + 0.5 * bbox_corner_diff_f64(fbmin, fbmax, vbmin, vbmax);
                    if let Some(vcen) = step_face.vertex_centroid_mm {
                        score += 0.25 * vec3_dist_f64(cen, vcen);
                    }
                } else {
                    continue;
                }
            }
        }

        candidates.push((f.id, score));
    }

    if candidates.is_empty() {
        return StepFaceMatchOutcome::Unresolved;
    }

    candidates.sort_by(|a, b| a.1.total_cmp(&b.1));
    let (best_id, s0) = candidates[0];
    if let Some(&(_, s1)) = candidates.get(1) {
        if (s1 - s0) <= ambig_eps && s1 <= s0 * 1.25 + ambig_eps {
            let mut tied: Vec<u32> = candidates
                .iter()
                .filter(|&&(_, s)| (s - s0) <= ambig_eps && s <= s0 * 1.25 + ambig_eps)
                .map(|&(id, _)| id)
                .collect();
            tied.sort_unstable();
            return StepFaceMatchOutcome::Ambiguous {
                candidate_face_ids: tied,
            };
        }
    }

    StepFaceMatchOutcome::Resolved {
        live_face_id: best_id,
    }
}

fn step_geom_tol_kind_to_gdt_symbol(kind: StepPmiGeomTolKind) -> Option<crate::drawing::GdtSymbol> {
    use crate::drawing::GdtSymbol as GS;
    match kind {
        StepPmiGeomTolKind::Flatness => Some(GS::Flatness),
        StepPmiGeomTolKind::Straightness => Some(GS::Straightness),
        StepPmiGeomTolKind::Circularity => Some(GS::Circularity),
        StepPmiGeomTolKind::Cylindricity => Some(GS::Cylindricity),
        StepPmiGeomTolKind::ProfileOfLine => Some(GS::ProfileLine),
        StepPmiGeomTolKind::ProfileOfSurface => Some(GS::ProfileSurface),
        StepPmiGeomTolKind::Parallelism => Some(GS::Parallelism),
        StepPmiGeomTolKind::Perpendicularity => Some(GS::Perpendicularity),
        StepPmiGeomTolKind::Angularity => Some(GS::Angularity),
        StepPmiGeomTolKind::Position => Some(GS::Position),
        StepPmiGeomTolKind::Concentricity => Some(GS::Concentricity),
        StepPmiGeomTolKind::CircularRunout => Some(GS::Runout),
        StepPmiGeomTolKind::Coaxiality
        | StepPmiGeomTolKind::Symmetry
        | StepPmiGeomTolKind::TotalRunout
        | StepPmiGeomTolKind::Unknown => None,
    }
}

fn gdt_symbol_compatible_with_live_face(
    sym: crate::drawing::GdtSymbol,
    face: &hainbuch_kernel::FaceInfo,
) -> bool {
    use crate::drawing::GdtSymbol as GS;
    match sym {
        GS::Flatness => face.is_planar,
        GS::Circularity | GS::Cylindricity | GS::Concentricity | GS::Runout => !face.is_planar,
        GS::Straightness
        | GS::Parallelism
        | GS::Perpendicularity
        | GS::Angularity
        | GS::Position
        | GS::ProfileLine
        | GS::ProfileSurface => true,
    }
}

fn classify_unsupported_modifier(mod_code: &str) -> (StepPmiUnsupportedKind, &'static str) {
    let up = mod_code.to_ascii_uppercase();
    if up.contains("PROJECTED") {
        (StepPmiUnsupportedKind::ProjectedToleranceZone, "(P)")
    } else if up.contains("MAXIMUM_MATERIAL") {
        (StepPmiUnsupportedKind::MaterialConditionModifier, "(M)")
    } else if up.contains("LEAST_MATERIAL") {
        (StepPmiUnsupportedKind::MaterialConditionModifier, "(L)")
    } else if up.contains("UNEQUAL") || up.contains("UNILATERAL") {
        (StepPmiUnsupportedKind::UnequalBilateralProfile, "(U)")
    } else if up.contains("COMPOSITE") {
        (
            StepPmiUnsupportedKind::CompositeFeatureControlFrame,
            "COMPOSITE",
        )
    } else if up.contains("DEFINED_AREA") {
        (StepPmiUnsupportedKind::DefinedAreaUnit, "UNIT_AREA")
    } else if up.contains("STATISTICAL") {
        (StepPmiUnsupportedKind::OtherComplexModifier, "<ST>")
    } else if up.contains("FREE_STATE") {
        (StepPmiUnsupportedKind::OtherComplexModifier, "(F)")
    } else if up.contains("TANGENT_PLANE") {
        (StepPmiUnsupportedKind::OtherComplexModifier, "(T)")
    } else {
        (StepPmiUnsupportedKind::OtherComplexModifier, "MOD")
    }
}

fn format_hydrated_dimension_si(dim: &StepPmiDimensionRecord) -> String {
    let prefix = if dim.name.eq_ignore_ascii_case("diameter") {
        "Ø"
    } else if dim.name.eq_ignore_ascii_case("radius") {
        "R"
    } else {
        ""
    };
    let unit = if dim.is_angular { "rad" } else { "mm" };
    let nom = if dim.is_angular {
        dim.nominal_rad
    } else {
        dim.nominal_mm
    };
    let lo_tol = if dim.is_angular {
        dim.lower_tol_rad
    } else {
        dim.lower_tol_mm
    };
    let hi_tol = if dim.is_angular {
        dim.upper_tol_rad
    } else {
        dim.upper_tol_mm
    };
    let lo_lim = if dim.is_angular {
        dim.lower_limit_rad
    } else {
        dim.lower_limit_mm
    };
    let hi_lim = if dim.is_angular {
        dim.upper_limit_rad
    } else {
        dim.upper_limit_mm
    };

    if let (Some(lo), Some(hi)) = (lo_lim, hi_lim) {
        return format!("{prefix}{lo:.4}..{hi:.4} {unit}");
    }
    if let Some(n) = nom {
        match (hi_tol, lo_tol) {
            (Some(hi), Some(lo)) => {
                if (hi + lo).abs() < 1e-9 && hi > 0.0 {
                    format!("{prefix}{n:.3} ±{hi:.4} {unit}")
                } else {
                    format!("{prefix}{n:.3} {hi:+.4}/{lo:+.4} {unit}")
                }
            }
            (Some(hi), None) => format!("{prefix}{n:.3} {hi:+.4} {unit}"),
            (None, Some(lo)) => format!("{prefix}{n:.3} {lo:+.4} {unit}"),
            (None, None) => format!("{prefix}{n:.3} {unit}"),
        }
    } else {
        format!("{} ({unit} unresolved)", dim.name)
    }
}

/// Hydrates ISO 10303-242 semantic PMI (datums, GD&T callouts, dimensional tolerances, and
/// transparent fail-closed records for unsupported/complex modifiers or unresolved targets)
/// directly from STEP text + optional OCCT XCAF readback onto a live rebuilt solid `mesh` and
/// `tnp_registry`. Reuses [`parse_step_ap242_semantic_pmi`] and [`inspect_step_xcaf_pmi`] with
/// strict SI conversion (`mm` / `rad`) and pure 3D geometric face correspondence.
pub fn hydrate_step_semantic_pmi_from_parts(
    source_path: &std::path::Path,
    step_text: &str,
    xcaf_opt: Option<&StepXcafPmiReport>,
    mesh: &hainbuch_kernel::RenderMesh,
    tnp_registry: &crate::tnp::TnpRegistry,
) -> StepPmiHydrationOutput {
    let pmi = parse_step_ap242_semantic_pmi(step_text);
    let char_len_mm = if tnp_registry.characteristic_length_mm.is_finite()
        && tnp_registry.characteristic_length_mm > 1e-6
    {
        tnp_registry.characteristic_length_mm
    } else {
        let mut bmin = [f64::INFINITY; 3];
        let mut bmax = [f64::NEG_INFINITY; 3];
        for f in &mesh.faces {
            let (fmin, fmax) = face_bbox_f64(f);
            for k in 0..3 {
                bmin[k] = bmin[k].min(fmin[k]);
                bmax[k] = bmax[k].max(fmax[k]);
            }
        }
        if bmin[0].is_finite() && bmax[0].is_finite() {
            vec3_dist_f64(bmin, bmax).max(1.0)
        } else {
            100.0
        }
    };

    let face_by_id = |fid: u32| -> Option<&hainbuch_kernel::FaceInfo> {
        mesh.faces.iter().find(|f| f.id == fid)
    };

    let xcaf_to_live: BTreeMap<u32, u32> = xcaf_opt
        .map(|xcaf| map_xcaf_faces_to_live_solid(xcaf, mesh, char_len_mm))
        .unwrap_or_default();

    struct ResolvedFaceList {
        bindings: Vec<HydratedStepFaceBinding>,
        ambiguous_entries: Vec<(u64, Vec<u32>)>,
    }

    // Resolve STEP Part-21 faces strictly by pure 3D geometry first (never letting XCAF unions
    // override geometric distance or break true ties!).
    let resolve_face_list_pure = |step_faces: &[StepTargetFaceInfo]| -> ResolvedFaceList {
        let mut bindings = Vec::with_capacity(step_faces.len());
        let mut ambiguous_entries: Vec<(u64, Vec<u32>)> = Vec::new();
        for sf in step_faces {
            match resolve_step_face_to_live_solid(sf, mesh, char_len_mm) {
                StepFaceMatchOutcome::Resolved { live_face_id } => {
                    let tnp_face_key = tnp_registry.face_id_to_key.get(&live_face_id).cloned();
                    let target_face_signature =
                        face_by_id(live_face_id).map(crate::FaceSignature::from);
                    bindings.push(HydratedStepFaceBinding {
                        step_face_entity_id: sf.entity_id,
                        target_face_id: Some(live_face_id),
                        tnp_face_key,
                        target_face_signature,
                        match_source: "Part21GeomMatch".into(),
                    });
                }
                StepFaceMatchOutcome::Ambiguous { candidate_face_ids } => {
                    let src = format!("Ambiguous({candidate_face_ids:?})");
                    ambiguous_entries.push((sf.entity_id, candidate_face_ids));
                    bindings.push(HydratedStepFaceBinding {
                        step_face_entity_id: sf.entity_id,
                        target_face_id: None,
                        tnp_face_key: None,
                        target_face_signature: None,
                        match_source: src,
                    });
                }
                StepFaceMatchOutcome::Unresolved => {
                    bindings.push(HydratedStepFaceBinding {
                        step_face_entity_id: sf.entity_id,
                        target_face_id: None,
                        tnp_face_key: None,
                        target_face_signature: None,
                        match_source: "Unresolved".into(),
                    });
                }
            }
        }
        ResolvedFaceList {
            bindings,
            ambiguous_entries,
        }
    };

    // Entity-identity XCAF corroboration for Datums: only corroborates live faces belonging to
    // an XCAF datum with matching letter AND matching mapped 3D live face geometry.
    let corroborate_datum_bindings_with_xcaf =
        |letter: &str, bindings: &mut [HydratedStepFaceBinding]| {
            let Some(xcaf) = xcaf_opt else {
                return;
            };
            let resolved_set: BTreeSet<u32> =
                bindings.iter().filter_map(|b| b.target_face_id).collect();
            if resolved_set.is_empty() {
                return;
            }
            let mut corroborated: BTreeSet<u32> = BTreeSet::new();
            for d in &xcaf.datums {
                if !d.name.trim().eq_ignore_ascii_case(letter) {
                    continue;
                }
                let x_live: BTreeSet<u32> = d
                    .face_ids
                    .iter()
                    .filter_map(|xfid| xcaf_to_live.get(xfid).copied())
                    .collect();
                if x_live.is_empty() {
                    continue;
                }
                if resolved_set.iter().any(|id| x_live.contains(id)) {
                    for id in &resolved_set {
                        if x_live.contains(id) {
                            corroborated.insert(*id);
                        }
                    }
                }
            }
            for b in bindings.iter_mut() {
                if let Some(fid) = b.target_face_id {
                    if corroborated.contains(&fid) {
                        b.match_source = "Part21+XcafGeomMatch".into();
                    }
                }
            }
        };

    // Entity-identity XCAF corroboration for GD&T: NEVER unions `(kind, value, datum)` across
    // distinct features! Each Part-21 GDT is matched strictly to an individual XCAF GDT entry
    // whose geometrically mapped live faces corroborate THIS Part-21 GDT's resolved live faces
    // (with optional semantic_name tie-check).
    let corroborate_gdt_bindings_with_xcaf =
        |gt: &StepPmiGeomToleranceRecord, bindings: &mut [HydratedStepFaceBinding]| {
            let Some(xcaf) = xcaf_opt else {
                return;
            };
            let resolved_set: BTreeSet<u32> =
                bindings.iter().filter_map(|b| b.target_face_id).collect();
            if resolved_set.is_empty() {
                return;
            }
            let kind_str = match gt.kind {
                StepPmiGeomTolKind::Flatness => "flatness",
                StepPmiGeomTolKind::Straightness => "straightness",
                StepPmiGeomTolKind::Circularity => "circularity",
                StepPmiGeomTolKind::Cylindricity => "cylindricity",
                StepPmiGeomTolKind::ProfileOfLine => "profile_of_line",
                StepPmiGeomTolKind::ProfileOfSurface => "profile_of_surface",
                StepPmiGeomTolKind::Parallelism => "parallelism",
                StepPmiGeomTolKind::Perpendicularity => "perpendicularity",
                StepPmiGeomTolKind::Angularity => "angularity",
                StepPmiGeomTolKind::Position => "position",
                StepPmiGeomTolKind::Concentricity => "concentricity",
                StepPmiGeomTolKind::Coaxiality => "coaxiality",
                StepPmiGeomTolKind::Symmetry => "symmetry",
                StepPmiGeomTolKind::CircularRunout => "circular_runout",
                StepPmiGeomTolKind::TotalRunout => "total_runout",
                StepPmiGeomTolKind::Unknown => "",
            };
            let gt_name_clean = gt.name.trim();
            let mut matched_x_live: Option<BTreeSet<u32>> = None;
            let mut best_rank: (bool, usize) = (false, 0);
            for xgt in &xcaf.geom_tolerances {
                if xgt.kind != kind_str
                    || (xgt.value_mm - gt.value_mm).abs() > (gt.value_mm * 0.01).max(1e-3)
                    || xgt.datum_letters != gt.datum_letters
                {
                    continue;
                }
                let x_live: BTreeSet<u32> = xgt
                    .face_ids
                    .iter()
                    .filter_map(|xfid| xcaf_to_live.get(xfid).copied())
                    .collect();
                if x_live.is_empty() {
                    continue;
                }
                // Strict entity-identity check: XCAF entry MUST share genuine live geometry with
                // THIS Part-21 GDT's own resolved faces (zero cross-feature union!).
                let overlap = resolved_set.intersection(&x_live).count();
                if overlap == 0 || !resolved_set.is_subset(&x_live) {
                    continue;
                }
                let x_name = xgt.semantic_name.trim();
                let name_exact = !gt_name_clean.is_empty()
                    && !x_name.is_empty()
                    && gt_name_clean.eq_ignore_ascii_case(x_name);
                let rank = (name_exact, overlap);
                if matched_x_live.is_none() || rank > best_rank {
                    best_rank = rank;
                    matched_x_live = Some(x_live);
                }
            }
            if let Some(x_live) = matched_x_live {
                for b in bindings.iter_mut() {
                    if let Some(fid) = b.target_face_id {
                        if x_live.contains(&fid) {
                            b.match_source = "Part21+XcafGeomMatch".into();
                        }
                    }
                }
            }
        };

    // Deterministic geometric display-anchor selection for multi-face features:
    // largest area first, then lexicographical 3D centroid (100% invariant to face ID ordering!).
    fn pick_primary_binding<'a>(
        bindings: &'a [HydratedStepFaceBinding],
        mesh: &hainbuch_kernel::RenderMesh,
        compat_sym: Option<crate::drawing::GdtSymbol>,
    ) -> Option<&'a HydratedStepFaceBinding> {
        bindings
            .iter()
            .filter_map(|b| {
                let fid = b.target_face_id?;
                let f = mesh.faces.iter().find(|f| f.id == fid)?;
                if let Some(sym) = compat_sym {
                    if !gdt_symbol_compatible_with_live_face(sym, f) {
                        return None;
                    }
                }
                let cen = face_centroid_f64(f);
                Some((b, f.area_mm2, cen))
            })
            .max_by(|a, b| {
                a.1.total_cmp(&b.1)
                    .then_with(|| b.2[0].total_cmp(&a.2[0]))
                    .then_with(|| b.2[1].total_cmp(&a.2[1]))
                    .then_with(|| b.2[2].total_cmp(&a.2[2]))
            })
            .map(|(b, _, _)| b)
    }

    let format_non_face_list = |items: &[(u64, String)]| -> String {
        items
            .iter()
            .take(4)
            .map(|(id, kind)| format!("#{id} ({kind})"))
            .collect::<Vec<_>>()
            .join(", ")
    };

    let mut hydrated_datums: Vec<crate::drawing::DatumTag> = Vec::new();
    let mut hydrated_datum_scopes: Vec<HydratedStepDatumScope> = Vec::new();
    let mut hydrated_datum_letters: BTreeSet<String> = BTreeSet::new();
    let mut hydrated_gdt: Vec<crate::drawing::GdtCallout> = Vec::new();
    let mut hydrated_gdt_scopes: Vec<HydratedStepGdtScope> = Vec::new();
    let mut hydrated_gdt_modifiers: Vec<HydratedStepGdtModifier> = Vec::new();
    let mut hydrated_dimensions: Vec<HydratedStepDimension> = Vec::new();
    let mut unsupported_or_complex: Vec<StepPmiUnsupportedRecord> = Vec::new();
    let mut warnings = pmi.warnings.clone();
    let mut unresolved_target_count = 0usize;
    let mut ambiguous_target_count = 0usize;
    let mut partial_multi_face_count = 0usize;
    let mut missing_secondary_target_count = 0usize;

    // 1. Hydrate Datums (A, B, C, ...) with full multi-face member scope tracking
    for (idx, d) in pmi.datums.iter().enumerate() {
        let letter = d.letter.trim().to_uppercase();
        if letter.is_empty() || hydrated_datum_letters.contains(&letter) {
            continue;
        }
        let mut res = resolve_face_list_pure(&d.target_faces);
        corroborate_datum_bindings_with_xcaf(&letter, &mut res.bindings);
        let expected_members = d.target_faces.len() + d.non_face_target_entity_ids.len();
        let resolved_members = res
            .bindings
            .iter()
            .filter(|b| b.target_face_id.is_some())
            .count();
        let mut datum_failed_integrity = false;

        if !res.ambiguous_entries.is_empty() {
            ambiguous_target_count += 1;
            datum_failed_integrity = true;
            let ambig_desc = res
                .ambiguous_entries
                .iter()
                .map(|(eid, cands)| format!("#{eid} -> Live-Flaechen {cands:?}"))
                .collect::<Vec<_>>()
                .join("; ");
            let msg = format!(
                "STEP Datum '{letter}' (#{}) besitzt geometrisch mehrdeutige Zielflaeche(n): {ambig_desc} (fail-closed, kein beliebiger FaceId-Tie-Breaker).",
                d.datum_entity_id
            );
            warnings.push(msg.clone());
            unsupported_or_complex.push(StepPmiUnsupportedRecord {
                entity_kind: "DATUM".into(),
                step_entity_id: d.datum_entity_id,
                label: format!("Datum {letter}"),
                kind: StepPmiUnsupportedKind::AmbiguousTargetFace,
                modifier_code: "AMBIGUOUS_TARGET_FACE".into(),
                hydrated_base_callout: resolved_members > 0,
                detail: msg,
            });
        }

        if let Some(primary) = pick_primary_binding(&res.bindings, mesh, None) {
            hydrated_datum_letters.insert(letter.clone());
            hydrated_datums.push(crate::drawing::DatumTag {
                letter: letter.clone(),
                x_mm: 20.0 + (idx as f64) * 18.0,
                y_mm: 20.0,
                target_face_id: primary.target_face_id,
                tnp_face_key: primary.tnp_face_key.clone(),
                target_face_signature: primary.target_face_signature.clone(),
            });
            hydrated_datum_scopes.push(HydratedStepDatumScope {
                letter: letter.clone(),
                datum_entity_id: d.datum_entity_id,
                datum_feature_entity_id: d.datum_feature_entity_id,
                expected_members,
                resolved_members,
                member_faces: res.bindings,
            });
            if resolved_members < expected_members {
                partial_multi_face_count += 1;
                datum_failed_integrity = true;
                let non_face_note = if d.non_face_target_entity_ids.is_empty() {
                    String::new()
                } else {
                    format!(
                        " (inkl. nicht-flaechengebundener Elemente: {})",
                        format_non_face_list(&d.non_face_target_entity_ids)
                    )
                };
                let msg = format!(
                    "STEP Datum '{letter}' (#{}) nur teilweise aufgeloest: {resolved_members}/{expected_members} Teilflaechen zugeordnet{non_face_note} (sichtbare Teilinfo, aber nicht release-vollstaendig).",
                    d.datum_entity_id
                );
                warnings.push(msg.clone());
                unsupported_or_complex.push(StepPmiUnsupportedRecord {
                    entity_kind: "DATUM".into(),
                    step_entity_id: d.datum_entity_id,
                    label: format!("Datum {letter}"),
                    kind: StepPmiUnsupportedKind::PartialMultiFaceResolution,
                    modifier_code: format!("PARTIAL_{resolved_members}_OF_{expected_members}"),
                    hydrated_base_callout: true,
                    detail: msg,
                });
            }
        } else if res.ambiguous_entries.is_empty() {
            datum_failed_integrity = true;
            let msg = format!(
                "STEP Datum '{letter}' (#{}) konnte keiner Live-B-Rep-Flaeche geometrisch eindeutig zugeordnet werden (fail-closed, nicht geraten).",
                d.datum_entity_id
            );
            warnings.push(msg.clone());
            unsupported_or_complex.push(StepPmiUnsupportedRecord {
                entity_kind: "DATUM".into(),
                step_entity_id: d.datum_entity_id,
                label: format!("Datum {letter}"),
                kind: StepPmiUnsupportedKind::UnresolvedTargetFace,
                modifier_code: "UNRESOLVED_FACE".into(),
                hydrated_base_callout: false,
                detail: msg,
            });
        }

        if datum_failed_integrity {
            unresolved_target_count += 1;
        }
    }

    // 2. Hydrate Semantic Geometric Tolerances (GD&T) with entity-identity XCAF corroboration
    //    and complete multi-face member scope verification
    for gt in &pmi.geom_tolerances {
        let drf = gt.datum_letters.join("|");
        let dia_sym = if gt.is_diametral { "Ø" } else { "" };
        let base_label = if drf.is_empty() {
            format!("{:?} {dia_sym}{:.4} mm", gt.kind, gt.value_mm)
        } else {
            format!("{:?} {dia_sym}{:.4} mm | {drf}", gt.kind, gt.value_mm)
        };

        if gt.applies_to_product_shape && gt.target_faces.is_empty() {
            let detail = format!(
                "STEP #{} ({}) gilt fuer gesamtes PRODUCT_DEFINITION_SHAPE ohne explizite Flaechen-Teilmenge (fail-closed: keiner willkuerlichen Flaeche zugeordnet).",
                gt.entity_id, gt.name
            );
            unsupported_or_complex.push(StepPmiUnsupportedRecord {
                entity_kind: "GDT".into(),
                step_entity_id: gt.entity_id,
                label: base_label,
                kind: StepPmiUnsupportedKind::ProductWideWithoutExplicitFaces,
                modifier_code: "PRODUCT_WIDE_GENERAL".into(),
                hydrated_base_callout: false,
                detail,
            });
            continue;
        }

        let Some(sym) = step_geom_tol_kind_to_gdt_symbol(gt.kind) else {
            let detail = format!(
                "STEP #{} ({}) Toleranzart {:?} ist noch nicht in GdtSymbol abbildbar (fail-closed).",
                gt.entity_id, gt.name, gt.kind
            );
            unsupported_or_complex.push(StepPmiUnsupportedRecord {
                entity_kind: "GDT".into(),
                step_entity_id: gt.entity_id,
                label: base_label,
                kind: StepPmiUnsupportedKind::UnsupportedToleranceType,
                modifier_code: format!("{:?}", gt.kind),
                hydrated_base_callout: false,
                detail,
            });
            continue;
        };

        let mut res = resolve_face_list_pure(&gt.target_faces);
        corroborate_gdt_bindings_with_xcaf(gt, &mut res.bindings);
        let primary = pick_primary_binding(&res.bindings, mesh, Some(sym)).cloned();
        let expected_members = gt.target_faces.len() + gt.non_face_target_entity_ids.len();
        let compatible_resolved_members = res
            .bindings
            .iter()
            .filter(|b| {
                b.target_face_id
                    .and_then(face_by_id)
                    .is_some_and(|f| gdt_symbol_compatible_with_live_face(sym, f))
            })
            .count();

        let missing_datums: Vec<String> = gt
            .datum_letters
            .iter()
            .map(|l| l.trim().to_uppercase())
            .filter(|l| !l.is_empty() && !hydrated_datum_letters.contains(l))
            .collect();

        let mut mod_badges: Vec<String> = Vec::new();
        for m in &gt.modifiers {
            let (_, badge) = classify_unsupported_modifier(m);
            if badge == "(P)" {
                if let Some(plen) = gt.projected_zone_length_mm {
                    mod_badges.push(format!("(P {plen:.3} mm)"));
                } else {
                    mod_badges.push("(P)".into());
                }
            } else {
                mod_badges.push(badge.to_string());
            }
        }
        for dm in &gt.datum_modifiers {
            mod_badges.push(dm.clone());
        }

        let mut gdt_failed_integrity = false;
        let can_hydrate = primary.is_some() && missing_datums.is_empty();
        if !res.ambiguous_entries.is_empty() {
            ambiguous_target_count += 1;
            gdt_failed_integrity = true;
            let ambig_desc = res
                .ambiguous_entries
                .iter()
                .map(|(eid, cands)| format!("#{eid} -> Live-Flaechen {cands:?}"))
                .collect::<Vec<_>>()
                .join("; ");
            let detail = format!(
                "STEP #{} ({}) besitzt geometrisch mehrdeutige Zielflaeche(n): {ambig_desc} (fail-closed, kein beliebiger FaceId-Tie-Breaker).",
                gt.entity_id, gt.name
            );
            warnings.push(detail.clone());
            unsupported_or_complex.push(StepPmiUnsupportedRecord {
                entity_kind: "GDT".into(),
                step_entity_id: gt.entity_id,
                label: base_label.clone(),
                kind: StepPmiUnsupportedKind::AmbiguousTargetFace,
                modifier_code: "AMBIGUOUS_TARGET_FACE".into(),
                hydrated_base_callout: can_hydrate,
                detail,
            });
        }

        let mut hydrated_gdt_idx: Option<usize> = None;
        if let Some(prim) = primary.filter(|_| missing_datums.is_empty()) {
            let mod_suffix = if mod_badges.is_empty() {
                String::new()
            } else {
                format!(" [{}]", mod_badges.join(", "))
            };
            let note = if gt.name.trim().is_empty() {
                format!(
                    "STEP #{} {dia_sym}{:.3} mm{mod_suffix}",
                    gt.entity_id, gt.value_mm
                )
            } else {
                format!(
                    "STEP #{} [{}] {dia_sym}{:.3} mm{mod_suffix}",
                    gt.entity_id,
                    gt.name.trim(),
                    gt.value_mm
                )
            };
            let idx_now = hydrated_gdt.len();
            hydrated_gdt.push(crate::drawing::GdtCallout {
                symbol: sym,
                tolerance_mm: gt.value_mm,
                datum: drf.clone(),
                note,
                target_face_id: prim.target_face_id,
                tnp_face_key: prim.tnp_face_key.clone(),
                target_face_signature: prim.target_face_signature.clone(),
            });
            hydrated_gdt_scopes.push(HydratedStepGdtScope {
                gdt_index: idx_now,
                step_entity_id: gt.entity_id,
                expected_members,
                resolved_members: compatible_resolved_members,
                member_faces: res.bindings,
            });
            hydrated_gdt_idx = Some(idx_now);
            if compatible_resolved_members < expected_members {
                partial_multi_face_count += 1;
                gdt_failed_integrity = true;
                let non_face_note = if gt.non_face_target_entity_ids.is_empty() {
                    String::new()
                } else {
                    format!(
                        " (inkl. nicht-flaechengebundener Elemente: {})",
                        format_non_face_list(&gt.non_face_target_entity_ids)
                    )
                };
                let detail = format!(
                    "STEP #{} ({}) nur teilweise aufgeloest: {compatible_resolved_members}/{expected_members} kompatible Teilflaechen zugeordnet{non_face_note} (sichtbare Teilinfo, nicht release-vollstaendig).",
                    gt.entity_id, gt.name
                );
                warnings.push(detail.clone());
                unsupported_or_complex.push(StepPmiUnsupportedRecord {
                    entity_kind: "GDT".into(),
                    step_entity_id: gt.entity_id,
                    label: base_label.clone(),
                    kind: StepPmiUnsupportedKind::PartialMultiFaceResolution,
                    modifier_code: format!(
                        "PARTIAL_{compatible_resolved_members}_OF_{expected_members}"
                    ),
                    hydrated_base_callout: true,
                    detail,
                });
            }
        } else if res.ambiguous_entries.is_empty() || !missing_datums.is_empty() {
            gdt_failed_integrity = true;
            let detail = if !missing_datums.is_empty() {
                format!(
                    "STEP #{} ({}) referenziert unaufgeloeste Bezuege {:?} (fail-closed).",
                    gt.entity_id, gt.name, missing_datums
                )
            } else {
                format!(
                    "STEP #{} ({}) konnte keiner kompatiblen Live-B-Rep-Flaeche geometrisch zugeordnet werden (fail-closed).",
                    gt.entity_id, gt.name
                )
            };
            warnings.push(detail.clone());
            unsupported_or_complex.push(StepPmiUnsupportedRecord {
                entity_kind: "GDT".into(),
                step_entity_id: gt.entity_id,
                label: base_label.clone(),
                kind: StepPmiUnsupportedKind::UnresolvedTargetFace,
                modifier_code: "UNRESOLVED_FACE_OR_DATUM".into(),
                hydrated_base_callout: false,
                detail,
            });
        }

        if gdt_failed_integrity {
            unresolved_target_count += 1;
        }

        // Persist OCCT-7.9.3-verified native tolerance modifiers ((M), (L), <ST>, (F), (T))
        // directly into `hydrated_gdt_modifiers` when the base callout hydrated cleanly, and
        // record EVERY non-exportable/complex modifier fail-closed (never silently dropped!).
        let mut seen_native_mods: BTreeSet<hainbuch_kernel::PmiGdtModifier> = BTreeSet::new();
        for m in &gt.modifiers {
            if let (Some(gidx), Some(native_mod)) =
                (hydrated_gdt_idx, map_step_modifier_to_native_xcaf(m))
            {
                let ml_conflict = (native_mod
                    == hainbuch_kernel::PmiGdtModifier::MaximumMaterialRequirement
                    && seen_native_mods
                        .contains(&hainbuch_kernel::PmiGdtModifier::LeastMaterialRequirement))
                    || (native_mod == hainbuch_kernel::PmiGdtModifier::LeastMaterialRequirement
                        && seen_native_mods.contains(
                            &hainbuch_kernel::PmiGdtModifier::MaximumMaterialRequirement,
                        ));
                if !ml_conflict {
                    if seen_native_mods.insert(native_mod) {
                        hydrated_gdt_modifiers.push(HydratedStepGdtModifier {
                            gdt_index: gidx,
                            step_entity_id: Some(gt.entity_id),
                            modifier: native_mod,
                        });
                    }
                    continue;
                }
            }
            let (ukind, badge) = classify_unsupported_modifier(m);
            let extra = if ukind == StepPmiUnsupportedKind::ProjectedToleranceZone {
                gt.projected_zone_length_mm
                    .map(|l| format!(" (Projektionslaenge {l:.3} mm)"))
                    .unwrap_or_default()
            } else {
                String::new()
            };
            unsupported_or_complex.push(StepPmiUnsupportedRecord {
                entity_kind: "GDT".into(),
                step_entity_id: gt.entity_id,
                label: base_label.clone(),
                kind: ukind,
                modifier_code: m.clone(),
                hydrated_base_callout: can_hydrate,
                detail: format!(
                    "STEP #{} ({}) traegt komplexen/nicht nativ exportierbaren Modifikator {badge} ('{m}'){extra}.",
                    gt.entity_id, gt.name
                ),
            });
        }
        // Datum-level modifiers (e.g. | B(M)) are NOT natively round-tripped via simple SetDatum
        // and MUST remain fail-closed!
        for dm in &gt.datum_modifiers {
            let (ukind, badge) = classify_unsupported_modifier(dm);
            unsupported_or_complex.push(StepPmiUnsupportedRecord {
                entity_kind: "GDT".into(),
                step_entity_id: gt.entity_id,
                label: base_label.clone(),
                kind: ukind,
                modifier_code: dm.clone(),
                hydrated_base_callout: can_hydrate,
                detail: format!(
                    "STEP #{} ({}) traegt Bezugs-Modifikator {badge} ('{dm}').",
                    gt.entity_id, gt.name
                ),
            });
        }
    }

    // 3. Hydrate Semantic Dimensional Tolerances (strict SI: mm / rad) with complete primary,
    //    required-secondary, partial-member, and ambiguity integrity enforcement!
    for dim in &pmi.dimensions {
        let nom_si = if dim.is_angular {
            dim.nominal_rad
        } else {
            dim.nominal_mm
        };
        let lo_tol_si = if dim.is_angular {
            dim.lower_tol_rad
        } else {
            dim.lower_tol_mm
        };
        let hi_tol_si = if dim.is_angular {
            dim.upper_tol_rad
        } else {
            dim.upper_tol_mm
        };
        let lo_lim_si = if dim.is_angular {
            dim.lower_limit_rad
        } else {
            dim.lower_limit_mm
        };
        let hi_lim_si = if dim.is_angular {
            dim.upper_limit_rad
        } else {
            dim.upper_limit_mm
        };
        let formatted_si = format_hydrated_dimension_si(dim);

        if nom_si.is_none() && (lo_lim_si.is_none() || hi_lim_si.is_none()) {
            unsupported_or_complex.push(StepPmiUnsupportedRecord {
                entity_kind: "DIMENSION".into(),
                step_entity_id: dim.entity_id,
                label: formatted_si.clone(),
                kind: StepPmiUnsupportedKind::UnresolvableUnit,
                modifier_code: dim.unit_name.clone(),
                hydrated_base_callout: false,
                detail: format!(
                    "STEP Dimension #{} ('{}') konnte nicht in SI-Einheiten (mm/rad) konvertiert werden.",
                    dim.entity_id, dim.name
                ),
            });
            continue;
        }

        let prim_res = resolve_face_list_pure(&dim.target_faces);
        let sec_res = resolve_face_list_pure(&dim.secondary_faces);
        let target_faces = prim_res.bindings;
        let secondary_faces = sec_res.bindings;
        let primary = pick_primary_binding(&target_faces, mesh, None);

        let prim_expected = dim.target_faces.len() + dim.primary_non_face_entity_ids.len();
        let prim_resolved = target_faces
            .iter()
            .filter(|b| b.target_face_id.is_some())
            .count();
        let sec_expected = dim.secondary_faces.len() + dim.secondary_non_face_entity_ids.len();
        let sec_resolved = secondary_faces
            .iter()
            .filter(|b| b.target_face_id.is_some())
            .count();
        let requires_secondary =
            dim.kind == StepPmiDimensionKind::Location || dim.has_secondary_aspect_ref;
        let mut dim_failed_integrity = false;

        // 3a. Ambiguous primary or secondary face match -> fail-closed AmbiguousTargetFace
        if !prim_res.ambiguous_entries.is_empty() || !sec_res.ambiguous_entries.is_empty() {
            ambiguous_target_count += 1;
            dim_failed_integrity = true;
            let mut parts: Vec<String> = Vec::new();
            for (eid, cands) in &prim_res.ambiguous_entries {
                parts.push(format!("Primaer #{eid} -> Live-Flaechen {cands:?}"));
            }
            for (eid, cands) in &sec_res.ambiguous_entries {
                parts.push(format!("Sekundaer #{eid} -> Live-Flaechen {cands:?}"));
            }
            let detail = format!(
                "STEP Dimension #{} ('{}' = {formatted_si}) besitzt geometrisch mehrdeutige Zielflaeche(n): {} (fail-closed, kein beliebiger FaceId-Tie-Breaker).",
                dim.entity_id,
                dim.name,
                parts.join("; ")
            );
            warnings.push(detail.clone());
            unsupported_or_complex.push(StepPmiUnsupportedRecord {
                entity_kind: "DIMENSION".into(),
                step_entity_id: dim.entity_id,
                label: formatted_si.clone(),
                kind: StepPmiUnsupportedKind::AmbiguousTargetFace,
                modifier_code: "AMBIGUOUS_TARGET_FACE".into(),
                hydrated_base_callout: primary.is_some(),
                detail,
            });
        }

        // 3b. Missing primary feature reference
        if primary.is_none() && prim_res.ambiguous_entries.is_empty() {
            dim_failed_integrity = true;
            let non_face_note = if dim.primary_non_face_entity_ids.is_empty() {
                String::new()
            } else {
                format!(
                    " (Primaer-Aspekt referenziert nicht-flaechengebundene Elemente: {})",
                    format_non_face_list(&dim.primary_non_face_entity_ids)
                )
            };
            let detail = format!(
                "STEP Dimension #{} ('{}' = {formatted_si}) konnte keiner Live-B-Rep-Primaerflaeche geometrisch zugeordnet werden{non_face_note}.",
                dim.entity_id, dim.name
            );
            warnings.push(detail.clone());
            unsupported_or_complex.push(StepPmiUnsupportedRecord {
                entity_kind: "DIMENSION".into(),
                step_entity_id: dim.entity_id,
                label: formatted_si.clone(),
                kind: StepPmiUnsupportedKind::UnresolvedTargetFace,
                modifier_code: "UNRESOLVED_PRIMARY_FACE".into(),
                hydrated_base_callout: false,
                detail,
            });
        } else if prim_resolved > 0 && prim_resolved < prim_expected {
            // 3c. Partial multi-face primary resolution (visible partial info allowed, NOT complete!)
            partial_multi_face_count += 1;
            dim_failed_integrity = true;
            let detail = format!(
                "STEP Dimension #{} ('{}' = {formatted_si}) Primaer-Feature nur teilweise aufgeloest: {prim_resolved}/{prim_expected} Teilflaechen zugeordnet (nicht release-vollstaendig).",
                dim.entity_id, dim.name
            );
            warnings.push(detail.clone());
            unsupported_or_complex.push(StepPmiUnsupportedRecord {
                entity_kind: "DIMENSION".into(),
                step_entity_id: dim.entity_id,
                label: formatted_si.clone(),
                kind: StepPmiUnsupportedKind::PartialMultiFaceResolution,
                modifier_code: format!("PARTIAL_PRIMARY_{prim_resolved}_OF_{prim_expected}"),
                hydrated_base_callout: true,
                detail,
            });
        }

        // 3d. Required secondary role for DIMENSIONAL_LOCATION / ANGULAR_LOCATION
        if requires_secondary && sec_resolved == 0 && sec_res.ambiguous_entries.is_empty() {
            missing_secondary_target_count += 1;
            dim_failed_integrity = true;
            let (mod_code, reason) = if !dim.secondary_non_face_entity_ids.is_empty() {
                (
                    "NON_FACE_SECONDARY_TARGET".to_string(),
                    format!(
                        "Sekundaer-Aspekt referenziert nicht-flaechengebundene STEP-Elemente ({})",
                        format_non_face_list(&dim.secondary_non_face_entity_ids)
                    ),
                )
            } else if !dim.secondary_faces.is_empty() {
                (
                    "UNRESOLVED_SECONDARY_FACE".to_string(),
                    format!(
                        "alle {} deklarierten Sekundaer-Flaeche(n) konnten keiner Live-B-Rep-Flaeche zugeordnet werden",
                        dim.secondary_faces.len()
                    ),
                )
            } else {
                (
                    "MISSING_SECONDARY_ASPECT".to_string(),
                    "erforderlicher Sekundaer-Aspekt fehlt oder enthaelt keine aufloesbaren Ziel-Elemente"
                        .to_string(),
                )
            };
            let detail = format!(
                "STEP Lage-Dimension #{} ('{}' = {formatted_si}): {reason} (fail-closed).",
                dim.entity_id, dim.name
            );
            warnings.push(detail.clone());
            unsupported_or_complex.push(StepPmiUnsupportedRecord {
                entity_kind: "DIMENSION".into(),
                step_entity_id: dim.entity_id,
                label: formatted_si.clone(),
                kind: StepPmiUnsupportedKind::MissingRequiredSecondaryTarget,
                modifier_code: mod_code,
                hydrated_base_callout: false,
                detail,
            });
        } else if sec_resolved > 0 && sec_resolved < sec_expected {
            // 3e. Partial multi-face secondary resolution (visible partial info allowed, NOT complete!)
            partial_multi_face_count += 1;
            dim_failed_integrity = true;
            let detail = format!(
                "STEP Lage-Dimension #{} ('{}' = {formatted_si}) Sekundaer-Feature nur teilweise aufgeloest: {sec_resolved}/{sec_expected} Teilflaechen zugeordnet (nicht release-vollstaendig).",
                dim.entity_id, dim.name
            );
            warnings.push(detail.clone());
            unsupported_or_complex.push(StepPmiUnsupportedRecord {
                entity_kind: "DIMENSION".into(),
                step_entity_id: dim.entity_id,
                label: formatted_si.clone(),
                kind: StepPmiUnsupportedKind::PartialMultiFaceResolution,
                modifier_code: format!("PARTIAL_SECONDARY_{sec_resolved}_OF_{sec_expected}"),
                hydrated_base_callout: true,
                detail,
            });
        }

        if dim_failed_integrity {
            unresolved_target_count += 1;
        }

        hydrated_dimensions.push(HydratedStepDimension {
            step_entity_id: dim.entity_id,
            kind: dim.kind,
            name: dim.name.clone(),
            is_angular: dim.is_angular,
            source_unit_name: dim.unit_name.clone(),
            nominal_si: nom_si,
            lower_tol_si: lo_tol_si,
            upper_tol_si: hi_tol_si,
            lower_limit_si: lo_lim_si,
            upper_limit_si: hi_lim_si,
            formatted_si,
            target_face_id: primary.and_then(|p| p.target_face_id),
            tnp_face_key: primary.and_then(|p| p.tnp_face_key.clone()),
            target_face_signature: primary.and_then(|p| p.target_face_signature.clone()),
            target_faces,
            secondary_faces,
        });
    }

    let is_release_grade_complete = unsupported_or_complex.is_empty()
        && unresolved_target_count == 0
        && ambiguous_target_count == 0
        && partial_multi_face_count == 0
        && missing_secondary_target_count == 0
        && pmi.warnings.is_empty();

    let report = StepPmiHydrationReport {
        source_path: source_path.display().to_string(),
        schema_names: pmi.schema_names,
        is_ap242: pmi.is_ap242,
        source_unit_name: pmi.file_unit_name,
        source_length_scale_mm: pmi.file_length_scale_mm,
        total_step_datums: pmi.datums.len(),
        hydrated_datums: hydrated_datums.len(),
        total_step_gdt: pmi.geom_tolerances.len(),
        hydrated_gdt: hydrated_gdt.len(),
        hydrated_gdt_modifiers: hydrated_gdt_modifiers.len(),
        total_step_dimensions: pmi.dimensions.len(),
        hydrated_dimensions: hydrated_dimensions.len(),
        unresolved_target_count,
        ambiguous_target_count,
        partial_multi_face_count,
        missing_secondary_target_count,
        unsupported_or_complex_count: unsupported_or_complex.len(),
        is_release_grade_complete,
        warnings,
    };

    StepPmiHydrationOutput {
        datums: hydrated_datums,
        datum_scopes: hydrated_datum_scopes,
        gdt: hydrated_gdt,
        gdt_scopes: hydrated_gdt_scopes,
        gdt_modifiers: hydrated_gdt_modifiers,
        dimensions: hydrated_dimensions,
        unsupported_or_complex,
        report,
    }
}

/// Reads a STEP file from disk, extracts semantic AP242 PMI via [`parse_step_ap242_semantic_pmi`]
/// and [`inspect_step_xcaf_pmi`] (when AP242 PMI is present), and resolves every datum, GD&T
/// tolerance, and dimensional tolerance onto the live rebuilt `mesh` and `tnp_registry`.
pub fn hydrate_step_semantic_pmi_file(
    path: &std::path::Path,
    mesh: &hainbuch_kernel::RenderMesh,
    tnp_registry: &crate::tnp::TnpRegistry,
) -> Result<StepPmiHydrationOutput, String> {
    let step_text = std::fs::read_to_string(path)
        .map_err(|e| format!("STEP-Datei fuer PMI-Hydrierung nicht lesbar: {e}"))?;
    let xcaf_opt = inspect_step_xcaf_pmi(path).ok();
    Ok(hydrate_step_semantic_pmi_from_parts(
        path,
        &step_text,
        xcaf_opt.as_ref(),
        mesh,
        tnp_registry,
    ))
}

// ============================================================================
// Shared Strict Export Format vs File Extension Validation
// ============================================================================

/// Canonical CAD / drawing / project export format validated against target file extensions.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CanonicalExportFormat {
    Step,
    StepAp242,
    Stl,
    Iges,
    ThreeMf,
    Brep,
    Obj,
    Gltf,
    Svg,
    Pdf,
    Dxf,
    Hcad,
    Hcproj,
    Hcasm,
}

impl CanonicalExportFormat {
    /// Strictly parses an export format string without silent fallback.
    pub fn parse_strict(format: &str) -> Result<Self, String> {
        let low = format.trim().to_ascii_lowercase();
        match low.as_str() {
            "step" | "stp" | "step_ap214" | "ap214" => Ok(Self::Step),
            "step_ap242" | "ap242" | "step-ap242" => Ok(Self::StepAp242),
            "stl" => Ok(Self::Stl),
            "iges" | "igs" => Ok(Self::Iges),
            "3mf" => Ok(Self::ThreeMf),
            "brep" | "brp" => Ok(Self::Brep),
            "obj" => Ok(Self::Obj),
            "gltf" => Ok(Self::Gltf),
            "svg" => Ok(Self::Svg),
            "pdf" => Ok(Self::Pdf),
            "dxf" => Ok(Self::Dxf),
            "hcad" => Ok(Self::Hcad),
            "hcproj" => Ok(Self::Hcproj),
            "hcasm" => Ok(Self::Hcasm),
            _ => Err(format!(
                "Unsupported export format '{format}' (supported: step|stp|step_ap242|ap242|stl|iges|igs|3mf|brep|obj|gltf|svg|pdf|dxf|hcad|hcproj|hcasm)"
            )),
        }
    }

    /// Canonical lowercase file extensions permitted for this export format.
    pub const fn allowed_extensions(self) -> &'static [&'static str] {
        match self {
            Self::Step | Self::StepAp242 => &["step", "stp"],
            Self::Stl => &["stl"],
            Self::Iges => &["iges", "igs"],
            Self::ThreeMf => &["3mf"],
            Self::Brep => &["brep", "brp"],
            Self::Obj => &["obj"],
            Self::Gltf => &["gltf"],
            Self::Svg => &["svg"],
            Self::Pdf => &["pdf"],
            Self::Dxf => &["dxf"],
            Self::Hcad => &["hcad"],
            Self::Hcproj => &["hcproj"],
            Self::Hcasm => &["hcasm"],
        }
    }

    /// Canonical format identifier string.
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Step => "step",
            Self::StepAp242 => "step_ap242",
            Self::Stl => "stl",
            Self::Iges => "iges",
            Self::ThreeMf => "3mf",
            Self::Brep => "brep",
            Self::Obj => "obj",
            Self::Gltf => "gltf",
            Self::Svg => "svg",
            Self::Pdf => "pdf",
            Self::Dxf => "dxf",
            Self::Hcad => "hcad",
            Self::Hcproj => "hcproj",
            Self::Hcasm => "hcasm",
        }
    }
}

/// Strictly validates that `format` and `path`'s file extension agree BEFORE any file is created,
/// opened, or truncated.
///
/// Examples:
/// - `("step", "part.step")` -> `Ok(CanonicalExportFormat::Step)`
/// - `("step_ap242", "part.stp")` -> `Ok(CanonicalExportFormat::StepAp242)`
/// - `("step", "mislabeled.stl")` -> `Err(...)` (fail-closed BEFORE writing 0 bytes!)
pub fn validate_export_format_extension(
    format: &str,
    path: &std::path::Path,
) -> Result<CanonicalExportFormat, String> {
    let canonical = CanonicalExportFormat::parse_strict(format)?;
    let allowed = canonical.allowed_extensions();
    let expected_list = allowed
        .iter()
        .map(|ext| format!(".{ext}"))
        .collect::<Vec<_>>()
        .join(" or ");
    let raw_ext = path
        .extension()
        .and_then(|e| e.to_str())
        .map(str::trim)
        .filter(|e| !e.is_empty());
    let Some(ext) = raw_ext else {
        return Err(format!(
            "Export format/extension conflict: target path '{}' has no file extension for format '{}' (expected {expected_list}); no file written.",
            path.display(),
            canonical.as_str()
        ));
    };
    let ext_low = ext.to_ascii_lowercase();
    if !allowed.iter().any(|&a| a == ext_low) {
        return Err(format!(
            "Export format/extension conflict: requested format '{}' conflicts with target extension '.{}' on '{}' (expected {expected_list}); no file written.",
            canonical.as_str(),
            ext,
            path.display()
        ));
    }
    Ok(canonical)
}

// ============================================================================
// ISO 10303-214 / AP242 Semantic Material Provenance & Verified Sidecar Checks
// ============================================================================

/// Structured report produced by [`parse_step_semantic_material`] from standard ISO 10303-214 /
/// AP242 Part-21 semantic entities (strictly ignoring `/* ... */` comments and sidecar files).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StepSemanticMaterialReport {
    /// `true` iff at least one standard ISO 10303 material entity (`MATERIAL_DESIGNATION`,
    /// `MATERIAL_PROPERTY`, `PROPERTY_DEFINITION('material ...')`, or `MASS_DENSITY_MEASURE`)
    /// was found in the STEP `DATA;` section.
    pub found_semantic_entities: bool,
    /// `true` when the STEP `FILE_SCHEMA` declares AP242.
    pub is_ap242: bool,
    /// Distinct non-empty material designation / descriptive strings parsed from Part-21 entities.
    pub material_names: Vec<String>,
    /// Primary material designation string (if present).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub primary_material_name: Option<String>,
    /// Parsed mass density normalized to `g/cm³` (if present and unit-verified).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub density_g_cm3: Option<f64>,
    /// Authoritative [`crate::MaterialKind`] ONLY when semantic name & optional density match
    /// cleanly without conflict or unit error (`None` => fail-closed `UnassignedUnknown`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub resolved_material: Option<crate::MaterialKind>,
    /// Unit resolution errors encountered while parsing density units (fail-closed).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub unit_errors: Vec<String>,
    /// Conflict or mapping diagnostics explaining why material could not be verified.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub warnings: Vec<String>,
}

/// Outcome of cryptographically & geometrically verifying an optional `.pmi.json` sidecar file
/// against an imported STEP file.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum StepSidecarMaterialCheck {
    /// No `<stem>.pmi.json` sidecar file exists alongside the STEP file.
    NotPresent,
    /// Sidecar matched exact `step_sha256`, `volume_mm3` (within 0.1%), `face_count`, seal,
    /// and declared a verified [`crate::MaterialKind`].
    Verified {
        material: crate::MaterialKind,
        step_sha256: String,
        volume_mm3: f64,
        face_count: u32,
    },
    /// Sidecar existed but failed cryptographic, geometric, schema, or consistency verification.
    Rejected { reason: String },
}

/// Computes the deterministic SHA-256 material-binding seal stored in `.pmi.json` sidecars to
/// detect single-field tampering of sidecar material metadata.
pub fn compute_sidecar_material_seal_sha256(
    step_sha256: &str,
    volume_mm3: f64,
    face_count: u32,
    material: crate::MaterialKind,
    density_g_cm3: f64,
) -> String {
    let mat_json = serde_json::to_string(&material).unwrap_or_else(|_| format!("{material:?}"));
    let payload = format!(
        "hainbuch-pmi-sidecar-material-v1|{}|{:.6}|{}|{}|{:.6}",
        step_sha256.trim().to_ascii_lowercase(),
        volume_mm3,
        face_count,
        mat_json,
        density_g_cm3
    );
    crate::drawing::sha256_hex(payload.as_bytes())
}

fn escape_p21_string(raw: &str) -> String {
    raw.replace('\'', "''").replace(['\r', '\n'], " ")
}

/// Resolves a STEP mass unit entity to grams (`g`) per file mass unit with strict cycle detection
/// and bounded recursion depth.
fn resolve_mass_unit_grams_checked(
    entities: &BTreeMap<u64, P21Entity>,
    unit_id: u64,
    visited: &mut BTreeSet<u64>,
) -> Result<f64, String> {
    if visited.len() >= MAX_STEP_UNIT_RECURSION_DEPTH {
        return Err(format!(
            "STEP-Masseneinheiten-Rekursionstiefe ueberschritten (max {MAX_STEP_UNIT_RECURSION_DEPTH}) bei #{unit_id}"
        ));
    }
    if !visited.insert(unit_id) {
        return Err(format!(
            "Zyklische STEP-Masseneinheitenreferenz bei #{unit_id}"
        ));
    }
    let result = (|| {
        let Some(ent) = entities.get(&unit_id) else {
            return Err(format!("Fehlende STEP-Masseneinheit #{unit_id}"));
        };
        let up = format!("{}({})", ent.kind, ent.args_raw).to_ascii_uppercase();
        if up.contains("SI_UNIT") {
            let Some((prefix_mult, unit_name)) = parse_si_unit_args(&up) else {
                return Err(format!(
                    "Unbekanntes STEP-SI_UNIT-Praefix fuer Masseneinheit #{unit_id}"
                ));
            };
            if unit_name == ".GRAM." {
                return Ok(prefix_mult);
            }
            return Err(format!(
                "STEP-SI_UNIT #{unit_id} ist keine Masseneinheit ({unit_name})"
            ));
        }
        if up.contains("CONVERSION_BASED_UNIT") {
            let raw = if ent.kind == "CONVERSION_BASED_UNIT" {
                ent.args_raw.as_str()
            } else {
                extract_clause_paren_inner(&ent.args_raw, "CONVERSION_BASED_UNIT")
                    .unwrap_or(ent.args_raw.as_str())
            };
            let args = split_p21_args(raw);
            let Some(mwu_id) = args.get(1).and_then(|a| parse_p21_ref(a)) else {
                return Err(format!(
                    "STEP-Masseneinheit CONVERSION_BASED_UNIT #{unit_id} ohne MEASURE_WITH_UNIT"
                ));
            };
            if visited.len() >= MAX_STEP_UNIT_RECURSION_DEPTH {
                return Err(format!(
                    "STEP-Masseneinheiten-Rekursionstiefe ueberschritten bei #{mwu_id}"
                ));
            }
            if !visited.insert(mwu_id) {
                return Err(format!(
                    "Zyklische STEP-Masseneinheitenreferenz bei #{mwu_id}"
                ));
            }
            let mwu_res = match entities.get(&mwu_id).and_then(extract_measure_with_unit_args) {
                Some((factor, base_uid)) => {
                    resolve_mass_unit_grams_checked(entities, base_uid, visited).and_then(|base| {
                        let v = factor * base;
                        if v.is_finite() && v > 0.0 {
                            Ok(v)
                        } else {
                            Err(format!(
                                "Ungueltiger Massenumrechnungsfaktor in MEASURE_WITH_UNIT #{mwu_id}"
                            ))
                        }
                    })
                }
                None => Err(format!(
                    "Fehlende oder ungueltige STEP-MEASURE_WITH_UNIT #{mwu_id} fuer Masseneinheit #{unit_id}"
                )),
            };
            visited.remove(&mwu_id);
            return mwu_res;
        }
        Err(format!(
            "Unbekannte STEP-Masseneinheit #{unit_id} ({})",
            ent.kind
        ))
    })();
    visited.remove(&unit_id);
    result
}

/// Resolves a STEP density unit (`DERIVED_UNIT` of `mass^1 * length^-3` or `mass^1 * volume^-1`,
/// or a `CONVERSION_BASED_UNIT` thereof) to a multiplier converting native numeric values into
/// `g/cm³` (`1 kg/m³ = 1e-3 g/cm³`, `1 g/cm³ = 1.0 g/cm³`, `1 lb/in³ ≈ 27.6799 g/cm³`).
fn resolve_density_unit_to_g_cm3_checked(
    entities: &BTreeMap<u64, P21Entity>,
    unit_id: u64,
    visited: &mut BTreeSet<u64>,
) -> Result<f64, String> {
    if visited.len() >= MAX_STEP_UNIT_RECURSION_DEPTH {
        return Err(format!(
            "STEP-Dichteeinheiten-Rekursionstiefe ueberschritten (max {MAX_STEP_UNIT_RECURSION_DEPTH}) bei #{unit_id}"
        ));
    }
    if !visited.insert(unit_id) {
        return Err(format!(
            "Zyklische STEP-Dichteeinheitenreferenz bei #{unit_id}"
        ));
    }
    let result = (|| {
        let Some(ent) = entities.get(&unit_id) else {
            return Err(format!("Fehlende STEP-Dichteeinheit #{unit_id}"));
        };
        let up = format!("{}({})", ent.kind, ent.args_raw).to_ascii_uppercase();
        if ent.kind == "DERIVED_UNIT" || (ent.kind == "__COMPLEX__" && up.contains("DERIVED_UNIT"))
        {
            let derived_raw = if ent.kind == "DERIVED_UNIT" {
                ent.args_raw.as_str()
            } else {
                extract_clause_paren_inner(&ent.args_raw, "DERIVED_UNIT")
                    .ok_or_else(|| format!("Ungueltige komplexe STEP-DERIVED_UNIT in #{unit_id}"))?
            };
            let args = split_p21_args(derived_raw);
            let Some(elems_raw) = args.first() else {
                return Err(format!("Leere STEP-DERIVED_UNIT #{unit_id}"));
            };
            let elem_ids = parse_p21_ref_list(elems_raw);
            if elem_ids.is_empty() {
                return Err(format!("STEP-DERIVED_UNIT #{unit_id} ohne Elemente"));
            }
            let mut mass_exp: i32 = 0;
            let mut len_exp: i32 = 0;
            let mut total_factor: f64 = 1.0;

            for elem_id in elem_ids {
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
                let Some(base_uid) = eargs.first().and_then(|s| parse_p21_ref(s)) else {
                    return Err(format!(
                        "Fehlende Einheitsreferenz in DERIVED_UNIT_ELEMENT #{elem_id}"
                    ));
                };
                let Some(exp_f) = eargs.get(1).and_then(|s| parse_p21_f64(s)) else {
                    return Err(format!(
                        "Fehlender Exponent in DERIVED_UNIT_ELEMENT #{elem_id}"
                    ));
                };
                let exp = exp_f.round() as i32;
                if !exp_f.is_finite()
                    || (exp_f - f64::from(exp)).abs() > 1e-6
                    || exp == 0
                    || exp.abs() > 12
                {
                    return Err(format!(
                        "Ungueltiger Exponent {exp_f} in DERIVED_UNIT_ELEMENT #{elem_id}"
                    ));
                }
                let Some(base_ent) = entities.get(&base_uid) else {
                    return Err(format!(
                        "Fehlende Basiseinheit #{base_uid} in DERIVED_UNIT_ELEMENT #{elem_id}"
                    ));
                };
                let base_up =
                    format!("{}({})", base_ent.kind, base_ent.args_raw).to_ascii_uppercase();
                let is_mass = base_up.contains("MASS_UNIT") || base_up.contains(".GRAM.");
                let is_vol = base_up.contains("VOLUME_UNIT") || base_up.contains(".CUBIC_METRE.");
                if is_mass {
                    let g_per_unit = resolve_mass_unit_grams_checked(entities, base_uid, visited)?;
                    let factor = g_per_unit.powi(exp);
                    if !factor.is_finite() || factor <= 0.0 {
                        return Err(format!(
                            "Uebergelaufener Massenfaktor in DERIVED_UNIT_ELEMENT #{elem_id}"
                        ));
                    }
                    total_factor *= factor;
                    mass_exp = mass_exp.saturating_add(exp);
                } else if is_vol {
                    let mm3_per_unit =
                        resolve_measure_unit_scale_checked(entities, base_uid, 3, visited)?;
                    let cm3_per_unit = mm3_per_unit * 1e-3;
                    let factor = cm3_per_unit.powi(exp);
                    if !factor.is_finite() || factor <= 0.0 {
                        return Err(format!(
                            "Uebergelaufener Volumenfaktor in DERIVED_UNIT_ELEMENT #{elem_id}"
                        ));
                    }
                    total_factor *= factor;
                    len_exp = len_exp.saturating_add(3 * exp);
                } else {
                    let mm_per_unit = resolve_length_scale_mm_checked(entities, base_uid, visited)?;
                    let cm_per_unit = mm_per_unit * 0.1;
                    let factor = cm_per_unit.powi(exp);
                    if !factor.is_finite() || factor <= 0.0 {
                        return Err(format!(
                            "Uebergelaufener Laengenfaktor in DERIVED_UNIT_ELEMENT #{elem_id}"
                        ));
                    }
                    total_factor *= factor;
                    len_exp = len_exp.saturating_add(exp);
                }
            }
            if mass_exp != 1 || len_exp != -3 {
                return Err(format!(
                    "STEP-DERIVED_UNIT #{unit_id} hat Dimension mass^{mass_exp} * length^{len_exp} (erwartet mass^1 * length^-3 fuer Dichte)"
                ));
            }
            if !total_factor.is_finite() || total_factor <= 0.0 {
                return Err(format!(
                    "Ungueltiger Dichte-Umrechnungsfaktor fuer STEP-DERIVED_UNIT #{unit_id}"
                ));
            }
            return Ok(total_factor);
        }
        if up.contains("CONVERSION_BASED_UNIT") {
            let raw = if ent.kind == "CONVERSION_BASED_UNIT" {
                ent.args_raw.as_str()
            } else {
                extract_clause_paren_inner(&ent.args_raw, "CONVERSION_BASED_UNIT")
                    .unwrap_or(ent.args_raw.as_str())
            };
            let args = split_p21_args(raw);
            let Some(mwu_id) = args.get(1).and_then(|a| parse_p21_ref(a)) else {
                return Err(format!(
                    "STEP-Dichteeinheit CONVERSION_BASED_UNIT #{unit_id} ohne MEASURE_WITH_UNIT"
                ));
            };
            let Some((factor, base_uid)) = entities
                .get(&mwu_id)
                .and_then(extract_measure_with_unit_args)
            else {
                return Err(format!(
                    "Ungueltige MEASURE_WITH_UNIT #{mwu_id} fuer Dichteeinheit #{unit_id}"
                ));
            };
            let base_scale = resolve_density_unit_to_g_cm3_checked(entities, base_uid, visited)?;
            let scaled = factor * base_scale;
            if scaled.is_finite() && scaled > 0.0 {
                return Ok(scaled);
            }
            return Err(format!(
                "Ungueltiger Dichtefaktor in CONVERSION_BASED_UNIT #{unit_id}"
            ));
        }
        Err(format!(
            "Unbekannte STEP-Dichteeinheit #{unit_id} ({})",
            ent.kind
        ))
    })();
    visited.remove(&unit_id);
    result
}

fn is_material_property_label(label: &str) -> bool {
    let low = label.trim().to_ascii_lowercase();
    low.contains("material")
        || low.contains("werkstoff")
        || low == "density"
        || low == "mass density"
        || low == "mass_density"
        || low == "dichte"
        || low == "physical property"
        || low == "physical_property"
        || low == "mechanical property"
        || low == "mechanical_property"
}

fn is_density_item_label(label: &str) -> bool {
    let low = label.trim().to_ascii_lowercase();
    (low.contains("density") || low.contains("dichte"))
        && !low.contains("linear")
        && !low.contains("surface")
        && !low.contains("area")
        && !low.contains("flux")
        && !low.contains("current")
}

fn extract_measure_rep_item_fields(ent: &P21Entity) -> Option<(String, String, Option<u64>)> {
    if ent.kind == "MEASURE_REPRESENTATION_ITEM" {
        let args = split_p21_args(&ent.args_raw);
        let name = args
            .first()
            .and_then(|a| parse_p21_string(a))
            .unwrap_or_default();
        let val_expr = args.get(1)?.trim().to_string();
        let unit_id = args.get(2).and_then(|a| parse_p21_ref(a));
        return Some((name, val_expr, unit_id));
    }
    if ent.kind == "__COMPLEX__" {
        let up = ent.args_raw.to_ascii_uppercase();
        if up.contains("MEASURE_REPRESENTATION_ITEM") || up.contains("MEASURE_WITH_UNIT") {
            let mwu_raw = extract_clause_paren_inner(&ent.args_raw, "MEASURE_WITH_UNIT")?;
            let margs = split_p21_args(mwu_raw);
            let val_expr = margs.first()?.trim().to_string();
            let unit_id = margs.get(1).and_then(|a| parse_p21_ref(a));
            let name = extract_clause_paren_inner(&ent.args_raw, "REPRESENTATION_ITEM")
                .and_then(|r| split_p21_args(r).first().and_then(|a| parse_p21_string(a)))
                .unwrap_or_default();
            return Some((name, val_expr, unit_id));
        }
    }
    None
}

fn extract_descriptive_rep_item_fields(ent: &P21Entity) -> Option<(String, String)> {
    if ent.kind == "DESCRIPTIVE_REPRESENTATION_ITEM" {
        let args = split_p21_args(&ent.args_raw);
        let name = args
            .first()
            .and_then(|a| parse_p21_string(a))
            .unwrap_or_default();
        let desc = args
            .get(1)
            .and_then(|a| parse_p21_string(a))
            .unwrap_or_default();
        return Some((name, desc));
    }
    if ent.kind == "__COMPLEX__"
        && ent
            .args_raw
            .to_ascii_uppercase()
            .contains("DESCRIPTIVE_REPRESENTATION_ITEM")
    {
        let raw = extract_clause_paren_inner(&ent.args_raw, "DESCRIPTIVE_REPRESENTATION_ITEM")?;
        let args = split_p21_args(raw);
        let desc = args
            .first()
            .and_then(|a| parse_p21_string(a))
            .unwrap_or_default();
        let name = extract_clause_paren_inner(&ent.args_raw, "REPRESENTATION_ITEM")
            .and_then(|r| split_p21_args(r).first().and_then(|a| parse_p21_string(a)))
            .unwrap_or_default();
        return Some((name, desc));
    }
    None
}

/// Parses standard ISO 10303-214 / AP242 semantic material entities (`MATERIAL_DESIGNATION`,
/// `MATERIAL_PROPERTY`, `PROPERTY_DEFINITION` + `PROPERTY_DEFINITION_REPRESENTATION` /
/// `MATERIAL_PROPERTY_REPRESENTATION` -> `DESCRIPTIVE_REPRESENTATION_ITEM` +
/// `MEASURE_REPRESENTATION_ITEM` with `MASS_DENSITY_MEASURE` / `DENSITY_MEASURE`) from `step_text`.
///
/// Strictly ignores `/* ... */` comments (never relies on Hainbuch-only comment blocks or sidecars)
/// and fails closed (`resolved_material = None`) on missing entities, unrecognized alloy names,
/// invalid density units, or conflicting name vs density declarations.
pub fn parse_step_semantic_material(step_text: &str) -> StepSemanticMaterialReport {
    let clean = strip_p21_comments(step_text);
    let schema_names = extract_header_file_schemas(&clean);
    let is_ap242 = schema_names.iter().any(|s| {
        let up = s.to_ascii_uppercase();
        up.contains("AP242") || up.contains("MANAGED_MODEL_BASED_3D_ENGINEERING")
    });
    let entities = parse_p21_entities(step_text);

    let mut found_semantic_entities = false;
    let mut material_names: Vec<String> = Vec::new();
    let mut densities_g_cm3: Vec<f64> = Vec::new();
    let mut unit_errors: Vec<String> = Vec::new();
    let mut warnings: Vec<String> = Vec::new();

    let mut push_name = |raw: &str| {
        let t = raw.trim();
        if !t.is_empty() && !material_names.iter().any(|existing| existing == t) {
            material_names.push(t.to_string());
        }
    };

    // Map PROPERTY_DEFINITION #id linked via GENERAL_PROPERTY_ASSOCIATION -> GENERAL_PROPERTY('material...')
    let mut general_material_prop_ids: BTreeSet<u64> = BTreeSet::new();
    for ent in entities.values() {
        if ent.kind == "GENERAL_PROPERTY_ASSOCIATION" {
            let args = split_p21_args(&ent.args_raw);
            let gp_id = args.get(2).and_then(|a| parse_p21_ref(a));
            let pd_id = args.get(3).and_then(|a| parse_p21_ref(a));
            if let (Some(gpid), Some(pdid)) = (gp_id, pd_id) {
                if let Some(gp) = entities.get(&gpid) {
                    let gargs = split_p21_args(&gp.args_raw);
                    let gp_name = gargs
                        .get(1)
                        .and_then(|a| parse_p21_string(a))
                        .unwrap_or_default();
                    let gp_desc = gargs
                        .get(2)
                        .and_then(|a| parse_p21_string(a))
                        .unwrap_or_default();
                    if is_material_property_label(&gp_name) || is_material_property_label(&gp_desc)
                    {
                        general_material_prop_ids.insert(pdid);
                    }
                }
            }
        }
    }

    // 1. Scan MATERIAL_DESIGNATION and MATERIAL_PROPERTY entities directly
    let mut material_prop_ids: BTreeSet<u64> = general_material_prop_ids;
    for ent in entities.values() {
        if ent.kind == "MATERIAL_DESIGNATION" {
            found_semantic_entities = true;
            let args = split_p21_args(&ent.args_raw);
            if let Some(name) = args.first().and_then(|a| parse_p21_string(a)) {
                push_name(&name);
            }
        } else if ent.kind == "__COMPLEX__"
            && ent
                .args_raw
                .to_ascii_uppercase()
                .contains("MATERIAL_DESIGNATION(")
        {
            found_semantic_entities = true;
            if let Some(inner) = extract_clause_paren_inner(&ent.args_raw, "MATERIAL_DESIGNATION") {
                let args = split_p21_args(inner);
                if let Some(name) = args.first().and_then(|a| parse_p21_string(a)) {
                    push_name(&name);
                }
            }
        } else if ent.kind == "MATERIAL_PROPERTY"
            || (ent.kind == "__COMPLEX__"
                && ent
                    .args_raw
                    .to_ascii_uppercase()
                    .contains("MATERIAL_PROPERTY"))
        {
            found_semantic_entities = true;
            material_prop_ids.insert(ent.id);
            let raw = if ent.kind == "MATERIAL_PROPERTY" {
                ent.args_raw.as_str()
            } else {
                extract_clause_paren_inner(&ent.args_raw, "PROPERTY_DEFINITION")
                    .or_else(|| extract_clause_paren_inner(&ent.args_raw, "MATERIAL_PROPERTY"))
                    .unwrap_or("")
            };
            let args = split_p21_args(raw);
            if let Some(name) = args.first().and_then(|a| parse_p21_string(a)) {
                if !is_material_property_label(&name) {
                    push_name(&name);
                }
            }
        } else if ent.kind == "MATERIAL_DESIGNATION_CHARACTERIZATION" {
            found_semantic_entities = true;
            let args = split_p21_args(&ent.args_raw);
            if let Some(prop_id) = args.get(3).and_then(|a| parse_p21_ref(a)) {
                material_prop_ids.insert(prop_id);
            }
        } else if ent.kind == "PROPERTY_DEFINITION" {
            let args = split_p21_args(&ent.args_raw);
            let pname = args
                .first()
                .and_then(|a| parse_p21_string(a))
                .unwrap_or_default();
            let pdesc = args
                .get(1)
                .and_then(|a| parse_p21_string(a))
                .unwrap_or_default();
            if is_material_property_label(&pname) || is_material_property_label(&pdesc) {
                found_semantic_entities = true;
                material_prop_ids.insert(ent.id);
            }
        }
    }

    // 2. Follow PROPERTY_DEFINITION_REPRESENTATION & MATERIAL_PROPERTY_REPRESENTATION -> REPRESENTATION
    let mut visited_rep_items: BTreeSet<u64> = BTreeSet::new();
    for ent in entities.values() {
        let is_pdr = ent.kind == "PROPERTY_DEFINITION_REPRESENTATION"
            || ent.kind == "MATERIAL_PROPERTY_REPRESENTATION"
            || (ent.kind == "__COMPLEX__"
                && (ent
                    .args_raw
                    .to_ascii_uppercase()
                    .contains("PROPERTY_DEFINITION_REPRESENTATION")
                    || ent
                        .args_raw
                        .to_ascii_uppercase()
                        .contains("MATERIAL_PROPERTY_REPRESENTATION")));
        if !is_pdr {
            continue;
        }
        let raw = if ent.kind == "__COMPLEX__" {
            extract_clause_paren_inner(&ent.args_raw, "PROPERTY_DEFINITION_REPRESENTATION")
                .or_else(|| {
                    extract_clause_paren_inner(&ent.args_raw, "MATERIAL_PROPERTY_REPRESENTATION")
                })
                .unwrap_or("")
        } else {
            ent.args_raw.as_str()
        };
        let args = split_p21_args(raw);
        let Some(prop_id) = args.first().and_then(|a| parse_p21_ref(a)) else {
            continue;
        };
        let Some(rep_id) = args.get(1).and_then(|a| parse_p21_ref(a)) else {
            continue;
        };
        let Some(rep) = entities.get(&rep_id) else {
            continue;
        };
        let rep_raw = if rep.kind == "__COMPLEX__" {
            extract_clause_paren_inner(&rep.args_raw, "REPRESENTATION").unwrap_or("")
        } else {
            rep.args_raw.as_str()
        };
        let rargs = split_p21_args(rep_raw);
        let rep_name = rargs
            .first()
            .and_then(|a| parse_p21_string(a))
            .unwrap_or_default();
        let item_ids = rargs
            .get(1)
            .map(|a| parse_p21_ref_list(a))
            .unwrap_or_default();

        // Check if this property/representation is material-related OR directly holds a density measure
        let rep_has_density_measure = item_ids.iter().any(|iid| {
            entities
                .get(iid)
                .and_then(extract_measure_rep_item_fields)
                .is_some_and(|(iname, vexpr, _)| {
                    let vu = vexpr.to_ascii_uppercase();
                    vu.contains("MASS_DENSITY_MEASURE")
                        || vu.contains("DENSITY_MEASURE")
                        || is_density_item_label(&iname)
                })
        });
        let is_mat_rep = ent.kind == "MATERIAL_PROPERTY_REPRESENTATION"
            || material_prop_ids.contains(&prop_id)
            || is_material_property_label(&rep_name)
            || rep_has_density_measure;
        if !is_mat_rep {
            continue;
        }
        found_semantic_entities = true;

        for item_id in item_ids {
            if !visited_rep_items.insert(item_id) {
                continue;
            }
            let Some(item) = entities.get(&item_id) else {
                continue;
            };
            if let Some((iname, idesc)) = extract_descriptive_rep_item_fields(item) {
                let iname_low = iname.trim().to_ascii_lowercase();
                let accepts_desc = iname_low.is_empty()
                    || iname_low.contains("material")
                    || iname_low.contains("name")
                    || iname_low.contains("designation")
                    || iname_low.contains("grade")
                    || iname_low.contains("alloy")
                    || iname_low.contains("spec")
                    || iname_low.contains("standard")
                    || iname_low.contains("werkstoff");
                if accepts_desc && !idesc.trim().is_empty() {
                    push_name(&idesc);
                }
            } else if let Some((iname, val_expr, unit_id_opt)) =
                extract_measure_rep_item_fields(item)
            {
                let vu = val_expr.to_ascii_uppercase();
                let is_density_typed =
                    vu.contains("MASS_DENSITY_MEASURE") || vu.contains("DENSITY_MEASURE");
                let is_density_named = is_density_item_label(&iname);
                let is_density_unit = unit_id_opt.is_some_and(|uid| {
                    resolve_density_unit_to_g_cm3_checked(&entities, uid, &mut BTreeSet::new())
                        .is_ok()
                });
                if is_density_typed || is_density_named || is_density_unit {
                    let Some(raw_val) = parse_p21_f64(&val_expr) else {
                        unit_errors.push(format!(
                            "STEP-Dichte-Entitaet #{item_id} enthaelt keinen gueltigen Zahlenwert ('{val_expr}')"
                        ));
                        continue;
                    };
                    let Some(uid) = unit_id_opt else {
                        unit_errors.push(format!(
                            "STEP-Dichte-Entitaet #{item_id} besitzt keine explizite Dichteeinheit (fail-closed)"
                        ));
                        continue;
                    };
                    match resolve_density_unit_to_g_cm3_checked(
                        &entities,
                        uid,
                        &mut BTreeSet::new(),
                    ) {
                        Ok(scale_g_cm3) => {
                            let rho = raw_val * scale_g_cm3;
                            if rho.is_finite() && (0.05..=25.0).contains(&rho) {
                                densities_g_cm3.push(rho);
                            } else {
                                unit_errors.push(format!(
                                    "STEP-Dichte-Entitaet #{item_id} liefert unphysikalische Dichte {rho:.6} g/cm³"
                                ));
                            }
                        }
                        Err(e) => {
                            unit_errors.push(format!("STEP-Dichte-Entitaet #{item_id}: {e}"));
                        }
                    }
                }
            }
        }
    }

    // 3. Reconcile parsed material names and densities strictly (fail-closed on conflict/unknown)
    let primary_material_name = material_names.first().cloned();
    let mut distinct_densities: Vec<f64> = Vec::new();
    for rho in densities_g_cm3 {
        if !distinct_densities
            .iter()
            .any(|&d| ((rho - d) / d.max(1e-9)).abs() <= 1e-3)
        {
            distinct_densities.push(rho);
        }
    }
    let density_g_cm3 = if distinct_densities.len() == 1 {
        Some(distinct_densities[0])
    } else if distinct_densities.len() > 1 {
        warnings.push(format!(
            "Widerspruechliche STEP-Dichtewerte erkannt ({:?} g/cm³) — fail-closed UnassignedUnknown",
            distinct_densities
        ));
        None
    } else {
        None
    };

    let mut matched_kinds: Vec<crate::MaterialKind> = Vec::new();
    for name in &material_names {
        if let Some(mk) = crate::MaterialKind::from_step_designation(name) {
            if !matched_kinds.contains(&mk) {
                matched_kinds.push(mk);
            }
        }
    }

    let mut resolved_material: Option<crate::MaterialKind> = None;
    if matched_kinds.len() > 1 {
        warnings.push(format!(
            "Mehrdeutige/widerspruechliche STEP-Werkstoffangaben ({:?}) — fail-closed UnassignedUnknown",
            matched_kinds
        ));
    } else if matched_kinds.len() == 1 {
        let candidate = matched_kinds[0];
        if !unit_errors.is_empty() || !warnings.is_empty() {
            warnings.push(format!(
                "STEP-Werkstoff {:?} wegen Einheiten- oder Dichtekonflikt nicht verifiziert",
                candidate
            ));
        } else if let Some(rho) = density_g_cm3 {
            let expected = candidate.density_g_cm3();
            let rel_diff = ((rho - expected) / expected).abs();
            if rel_diff <= 0.05 {
                resolved_material = Some(candidate);
            } else {
                warnings.push(format!(
                    "STEP-Werkstoffkonflikt: Bezeichnung '{}' ({:?}, Soll-Dichte {:.2} g/cm³) widerspricht STEP MASS_DENSITY_MEASURE {:.4} g/cm³ (Abweichung {:.1}% > 5%)",
                    primary_material_name.as_deref().unwrap_or(""),
                    candidate,
                    expected,
                    rho,
                    rel_diff * 100.0
                ));
            }
        } else {
            resolved_material = Some(candidate);
        }
    } else if found_semantic_entities {
        warnings.push(format!(
            "STEP-Werkstoffangabe '{}' (Dichte: {:?} g/cm³) konnte keinem bekannten Hainbuch-Werkstoff eindeutig zugeordnet werden — fail-closed UnassignedUnknown",
            primary_material_name.as_deref().unwrap_or("<ohne Bezeichnung>"),
            density_g_cm3
        ));
    }

    StepSemanticMaterialReport {
        found_semantic_entities,
        is_ap242,
        material_names,
        primary_material_name,
        density_g_cm3,
        resolved_material,
        unit_errors,
        warnings,
    }
}

/// Injects standard ISO 10303-214 / AP242 semantic material entities (`MATERIAL_DESIGNATION`,
/// `PROPERTY_DEFINITION`, `PROPERTY_DEFINITION_REPRESENTATION`, `REPRESENTATION`,
/// `DESCRIPTIVE_REPRESENTATION_ITEM`, and `MEASURE_REPRESENTATION_ITEM` with `MASS_DENSITY_MEASURE`
/// in SI `kg/m³` via `DERIVED_UNIT`) into a STEP Part-21 exchange string.
///
/// Anchors cleanly to the file's existing `PRODUCT_DEFINITION` / `PRODUCT_DEFINITION_SHAPE` and
/// 3D `GEOMETRIC_REPRESENTATION_CONTEXT` with strictly fresh sequential `#id`s (`0` dangling refs).
pub fn inject_step_semantic_material(
    step_text: &str,
    material: crate::MaterialKind,
) -> Result<String, String> {
    let entities = parse_p21_entities(step_text);
    if entities.is_empty() {
        return Err("STEP-Datei enthaelt keine gueltige DATA-Sektion".into());
    }

    // Idempotent when identical semantic material is already present
    let existing = parse_step_semantic_material(step_text);
    if existing.resolved_material == Some(material) && existing.density_g_cm3.is_some() {
        return Ok(step_text.to_string());
    }

    let max_id = entities.keys().next_back().copied().unwrap_or(0);
    let pds_id = entities
        .values()
        .find(|e| e.kind == "PRODUCT_DEFINITION_SHAPE")
        .map(|e| e.id)
        .ok_or_else(|| "Keine PRODUCT_DEFINITION_SHAPE in STEP-Datei gefunden".to_string())?;
    let pd_from_pds = entities.get(&pds_id).and_then(|pds| {
        let args = split_p21_args(&pds.args_raw);
        args.get(2)
            .and_then(|a| parse_p21_ref(a))
            .filter(|id| entities.contains_key(id))
    });
    let anchor_pd_id = pd_from_pds
        .or_else(|| {
            entities
                .values()
                .find(|e| e.kind == "PRODUCT_DEFINITION")
                .map(|e| e.id)
        })
        .unwrap_or(pds_id);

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

    let (_, data_after) = find_p21_section_marker_outside_strings(step_text, "DATA", 0)
        .ok_or_else(|| "DATA;-Abschnitt in STEP-Datei fehlt".to_string())?;
    let (insert_at, _) =
        find_p21_section_marker_outside_strings(step_text, "ENDSEC", data_after)
            .ok_or_else(|| "ENDSEC; in DATA-Abschnitt der STEP-Datei fehlt".to_string())?;

    let designation = escape_p21_string(material.step_designation());
    let density_kg_m3 = material.density_g_cm3() * 1000.0;
    if !density_kg_m3.is_finite() || density_kg_m3 <= 0.0 {
        return Err(format!(
            "Ungueltige Werkstoffdichte ({density_kg_m3} kg/m³) fuer {:?}",
            material
        ));
    }

    let id_mass_unit = max_id + 1;
    let id_len_unit = max_id + 2;
    let id_dm = max_id + 3;
    let id_dl = max_id + 4;
    let id_dens_unit = max_id + 5;
    let id_desc = max_id + 6;
    let id_dens = max_id + 7;
    let id_rep = max_id + 8;
    let id_prop = max_id + 9;
    let id_pdr = max_id + 10;
    let id_desig = max_id + 11;

    let block = format!(
        "#{id_mass_unit} = ( MASS_UNIT() NAMED_UNIT(*) SI_UNIT(.KILO.,.GRAM.) );\n\
         #{id_len_unit} = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT($,.METRE.) );\n\
         #{id_dm} = DERIVED_UNIT_ELEMENT(#{id_mass_unit},1.0);\n\
         #{id_dl} = DERIVED_UNIT_ELEMENT(#{id_len_unit},-3.0);\n\
         #{id_dens_unit} = DERIVED_UNIT((#{id_dm},#{id_dl}));\n\
         #{id_desc} = DESCRIPTIVE_REPRESENTATION_ITEM('material name','{designation}');\n\
         #{id_dens} = MEASURE_REPRESENTATION_ITEM('mass density',MASS_DENSITY_MEASURE({density_kg_m3:.6}),#{id_dens_unit});\n\
         #{id_rep} = REPRESENTATION('material property',(#{id_desc},#{id_dens}),#{ctx_id});\n\
         #{id_prop} = PROPERTY_DEFINITION('material property','ISO 10303-214/AP242 material definition',#{pds_id});\n\
         #{id_pdr} = PROPERTY_DEFINITION_REPRESENTATION(#{id_prop},#{id_rep});\n\
         #{id_desig} = MATERIAL_DESIGNATION('{designation}',(#{anchor_pd_id}));\n"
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

/// Cryptographically and geometrically verifies an optional `.pmi.json` sidecar alongside a STEP
/// file against the STEP file's exact `actual_step_sha256`, `actual_volume_mm3`, and
/// `actual_face_count`.
///
/// Strict fail-closed policy:
/// - Rejects symlinks, non-regular files, oversized (> 16 MiB) files, and invalid JSON.
/// - Requires exact `step_sha256` match AND `geometry_binding.{volume_mm3, face_count}` match
///   (`<= 0.1%` volume relative tolerance and exact `face_count`).
/// - Rejects sidecars whose `material_verified` is `false`, `material_status` is
///   `UnassignedUnknown`, `density_g_cm3` contradicts `material_kind`, or `sidecar_material_seal_sha256`
///   does not match!
pub fn verify_step_material_sidecar(
    sidecar_path: &std::path::Path,
    actual_step_sha256: &str,
    actual_volume_mm3: f64,
    actual_face_count: u32,
) -> StepSidecarMaterialCheck {
    const MAX_SIDECAR_BYTES: usize = 16 * 1024 * 1024;
    let Ok(meta) = std::fs::symlink_metadata(sidecar_path) else {
        return StepSidecarMaterialCheck::NotPresent;
    };
    if meta.file_type().is_symlink() || !meta.file_type().is_file() {
        return StepSidecarMaterialCheck::Rejected {
            reason: format!(
                "Sidecar '{}' rejected: symlink or non-regular file",
                sidecar_path.display()
            ),
        };
    }
    let raw = match crate::project::read_regular_text_bounded(
        sidecar_path,
        MAX_SIDECAR_BYTES,
        "STEP PMI sidecar (.pmi.json)",
    ) {
        Ok(s) => s,
        Err(e) => {
            return StepSidecarMaterialCheck::Rejected {
                reason: format!("Sidecar read failed: {e}"),
            };
        }
    };
    let val: serde_json::Value = match serde_json::from_str(&raw) {
        Ok(v) => v,
        Err(e) => {
            return StepSidecarMaterialCheck::Rejected {
                reason: format!("Malformed sidecar JSON: {e}"),
            };
        }
    };
    let Some(obj) = val.as_object() else {
        return StepSidecarMaterialCheck::Rejected {
            reason: "Sidecar JSON root is not an object".into(),
        };
    };

    // 1. Cryptographic STEP SHA-256 match (mandatory!)
    let geom_obj = obj.get("geometry_binding").and_then(|v| v.as_object());
    let sidecar_sha = obj.get("step_sha256").and_then(|v| v.as_str()).or_else(|| {
        geom_obj
            .and_then(|g| g.get("step_sha256"))
            .and_then(|v| v.as_str())
    });
    let Some(sidecar_sha) = sidecar_sha else {
        return StepSidecarMaterialCheck::Rejected {
            reason: "Sidecar missing mandatory cryptographic step_sha256 binding".into(),
        };
    };
    if sidecar_sha.len() != 64
        || !sidecar_sha.bytes().all(|b| b.is_ascii_hexdigit())
        || !sidecar_sha.eq_ignore_ascii_case(actual_step_sha256.trim())
    {
        return StepSidecarMaterialCheck::Rejected {
            reason: format!(
                "Sidecar step_sha256 mismatch (sidecar={}, actual={})",
                sidecar_sha,
                actual_step_sha256.trim()
            ),
        };
    }
    if let Some(g_sha) = geom_obj
        .and_then(|g| g.get("step_sha256"))
        .and_then(|v| v.as_str())
    {
        if !g_sha.eq_ignore_ascii_case(actual_step_sha256.trim()) {
            return StepSidecarMaterialCheck::Rejected {
                reason: format!(
                    "Sidecar geometry_binding.step_sha256 mismatch ({g_sha} != {})",
                    actual_step_sha256.trim()
                ),
            };
        }
    }

    // 2. Geometry binding match (volume_mm3 + face_count mandatory!)
    let sidecar_vol = geom_obj
        .and_then(|g| g.get("volume_mm3"))
        .or_else(|| obj.get("volume_mm3"))
        .and_then(|v| v.as_f64());
    let sidecar_faces = geom_obj
        .and_then(|g| g.get("face_count"))
        .or_else(|| obj.get("face_count"))
        .and_then(|v| v.as_u64())
        .and_then(|n| u32::try_from(n).ok());
    let (Some(svol), Some(sfaces)) = (sidecar_vol, sidecar_faces) else {
        return StepSidecarMaterialCheck::Rejected {
            reason: "Sidecar missing mandatory geometry_binding (volume_mm3 / face_count)".into(),
        };
    };
    if !svol.is_finite()
        || svol <= 0.0
        || !actual_volume_mm3.is_finite()
        || actual_volume_mm3 <= 0.0
    {
        return StepSidecarMaterialCheck::Rejected {
            reason: format!(
                "Sidecar invalid volume_mm3 binding (sidecar={svol}, actual={actual_volume_mm3})"
            ),
        };
    }
    let vol_rel_err = ((svol - actual_volume_mm3) / actual_volume_mm3).abs();
    if vol_rel_err > CAXIF_DEFAULT_REL_TOL {
        return StepSidecarMaterialCheck::Rejected {
            reason: format!(
                "Sidecar volume_mm3 mismatch (sidecar={svol:.4} mm³ vs actual={actual_volume_mm3:.4} mm³, rel_err={:.4}% > 0.10%)",
                vol_rel_err * 100.0
            ),
        };
    }
    if sfaces != actual_face_count {
        return StepSidecarMaterialCheck::Rejected {
            reason: format!(
                "Sidecar face_count mismatch (sidecar={sfaces} vs actual={actual_face_count})"
            ),
        };
    }

    // 3. Verified material claim check (NEVER accept unassigned/unverified!)
    if obj.get("material_verified").and_then(|v| v.as_bool()) == Some(false) {
        return StepSidecarMaterialCheck::Rejected {
            reason: "Sidecar explicitly marks material_verified=false (UnassignedUnknown)".into(),
        };
    }
    if let Some(st_val) = obj.get("material_status") {
        if let Ok(status) =
            serde_json::from_value::<crate::MaterialAssignmentStatus>(st_val.clone())
        {
            if !status.is_verified() {
                return StepSidecarMaterialCheck::Rejected {
                    reason: "Sidecar material_status is UnassignedUnknown".into(),
                };
            }
        }
    }

    let mat_from_kind = obj
        .get("material_kind")
        .filter(|v| !v.is_null())
        .and_then(|v| serde_json::from_value::<crate::MaterialKind>(v.clone()).ok());
    let mat_from_name = obj
        .get("material")
        .and_then(|v| v.as_str())
        .and_then(crate::MaterialKind::from_step_designation);
    if let (Some(mk), Some(mn)) = (mat_from_kind, mat_from_name) {
        if mk != mn {
            return StepSidecarMaterialCheck::Rejected {
                reason: format!(
                    "Sidecar material_kind ({mk:?}) conflicts with sidecar material name ({mn:?})"
                ),
            };
        }
    }
    let Some(material) = mat_from_kind.or(mat_from_name) else {
        return StepSidecarMaterialCheck::Rejected {
            reason: "Sidecar contains no recognized verified material_kind".into(),
        };
    };

    // 4. Density consistency check
    let sidecar_density = obj.get("density_g_cm3").and_then(|v| v.as_f64());
    if let Some(sd) = sidecar_density {
        let expected = material.density_g_cm3();
        if !sd.is_finite() || ((sd - expected) / expected).abs() > 0.02 {
            return StepSidecarMaterialCheck::Rejected {
                reason: format!(
                    "Sidecar density_g_cm3 ({sd:.4}) conflicts with {:?} ({expected:.2} g/cm³)",
                    material
                ),
            };
        }
    }

    // 5. Optional integrity seal check (always present on Hainbuch-exported AP242 sidecars)
    if let Some(seal) = obj
        .get("sidecar_material_seal_sha256")
        .and_then(|v| v.as_str())
    {
        let expected_seal = compute_sidecar_material_seal_sha256(
            sidecar_sha,
            svol,
            sfaces,
            material,
            sidecar_density.unwrap_or_else(|| material.density_g_cm3()),
        );
        if !seal.eq_ignore_ascii_case(&expected_seal) {
            return StepSidecarMaterialCheck::Rejected {
                reason: "Sidecar material integrity seal mismatch (tampered .pmi.json)".into(),
            };
        }
    }

    StepSidecarMaterialCheck::Verified {
        material,
        step_sha256: sidecar_sha.to_ascii_lowercase(),
        volume_mm3: svol,
        face_count: sfaces,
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

    #[test]
    fn semantic_material_inject_parse_units_conflicts_and_format_extension_validation() {
        // 1. Inject ISO 10303-214/AP242 semantic material into SAMPLE_STEP & audit graph (0 dangling refs!)
        let enriched =
            inject_step_semantic_material(SAMPLE_STEP, crate::MaterialKind::Aluminum6061)
                .expect("inject semantic material");
        let parsed = parse_step_semantic_material(&enriched);
        assert!(parsed.found_semantic_entities);
        assert_eq!(
            parsed.resolved_material,
            Some(crate::MaterialKind::Aluminum6061)
        );
        assert!((parsed.density_g_cm3.expect("density") - 2.70).abs() < 1e-4);
        assert!(parsed.unit_errors.is_empty() && parsed.warnings.is_empty());
        // Idempotent re-injection must not duplicate entities
        let enriched2 = inject_step_semantic_material(&enriched, crate::MaterialKind::Aluminum6061)
            .expect("idempotent re-inject");
        assert_eq!(enriched, enriched2);

        // 2. Third-party ISO 10303 STEP with imperial lb/in^3 density (0.0975 lb/in^3 ~= 2.70 g/cm^3)
        let third_party_imperial = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\nENDSEC;\nDATA;\n\
#1 = PRODUCT_DEFINITION('design','',#2,#3);\n\
#4 = PRODUCT_DEFINITION_SHAPE('','',#1);\n\
#5 = ( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#10)) REPRESENTATION_CONTEXT('','3D') );\n\
#10 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#11 = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#10);\n\
#12 = ( CONVERSION_BASED_UNIT('INCH',#11) LENGTH_UNIT() NAMED_UNIT(*) );\n\
#13 = ( MASS_UNIT() NAMED_UNIT(*) SI_UNIT(.KILO.,.GRAM.) );\n\
#14 = MASS_MEASURE_WITH_UNIT(MASS_MEASURE(0.45359237),#13);\n\
#15 = ( CONVERSION_BASED_UNIT('POUND',#14) MASS_UNIT() NAMED_UNIT(*) );\n\
#16 = DERIVED_UNIT_ELEMENT(#15,1.0);\n\
#17 = DERIVED_UNIT_ELEMENT(#12,-3.0);\n\
#18 = DERIVED_UNIT((#16,#17));\n\
#19 = MEASURE_REPRESENTATION_ITEM('density',MASS_DENSITY_MEASURE(0.097544),#18);\n\
#20 = REPRESENTATION('material property',(#19),#5);\n\
#21 = PROPERTY_DEFINITION('material property','',#4);\n\
#22 = PROPERTY_DEFINITION_REPRESENTATION(#21,#20);\n\
#23 = MATERIAL_DESIGNATION('AA 6061-T6',(#1));\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let imp_rep = parse_step_semantic_material(third_party_imperial);
        assert_eq!(
            imp_rep.resolved_material,
            Some(crate::MaterialKind::Aluminum6061)
        );
        assert!((imp_rep.density_g_cm3.expect("imperial density") - 2.70).abs() < 0.01);

        // 3. Conflicting name vs density (Aluminum 6061 name + Steel 7850 kg/m^3 density) -> FAIL CLOSED!
        let conflicting = enriched.replace(
            "MASS_DENSITY_MEASURE(2700.000000)",
            "MASS_DENSITY_MEASURE(7850.000000)",
        );
        let conf_rep = parse_step_semantic_material(&conflicting);
        assert_eq!(conf_rep.resolved_material, None);
        assert!(!conf_rep.warnings.is_empty());

        // 4. Comment-only material MUST NEVER be parsed as semantic ISO 10303 material!
        let comment_only = format!("/* MATERIAL: Aluminium 6061-T6 */\n{SAMPLE_STEP}");
        let com_rep = parse_step_semantic_material(&comment_only);
        assert!(!com_rep.found_semantic_entities);
        assert_eq!(com_rep.resolved_material, None);

        // 5. Strict export format vs file extension validation
        assert_eq!(
            validate_export_format_extension("step", std::path::Path::new("part.step")).unwrap(),
            CanonicalExportFormat::Step
        );
        assert_eq!(
            validate_export_format_extension("ap242", std::path::Path::new("part.STP")).unwrap(),
            CanonicalExportFormat::StepAp242
        );
        assert_eq!(
            validate_export_format_extension("iges", std::path::Path::new("part.igs")).unwrap(),
            CanonicalExportFormat::Iges
        );
        assert_eq!(
            validate_export_format_extension("stl", std::path::Path::new("part.stl")).unwrap(),
            CanonicalExportFormat::Stl
        );
        assert!(
            validate_export_format_extension("step", std::path::Path::new("mislabeled.stl"))
                .is_err()
        );
        assert!(validate_export_format_extension(
            "step_ap242",
            std::path::Path::new("mislabeled.stl")
        )
        .is_err());
        assert!(
            validate_export_format_extension("stl", std::path::Path::new("mislabeled.step"))
                .is_err()
        );
        assert!(
            validate_export_format_extension("3mf", std::path::Path::new("wrong.stl")).is_err()
        );
        assert!(
            validate_export_format_extension("svg", std::path::Path::new("wrong.pdf")).is_err()
        );
        assert!(
            validate_export_format_extension("step", std::path::Path::new("no_extension")).is_err()
        );
    }
}
