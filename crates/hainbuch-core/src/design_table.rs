//! CSV Configuration Design Tables (Hainbuch CAD Konfigurationstabellen).
//!
//! Exports and imports parametric part configurations with per-configuration global parameter
//! overrides, `$MATERIAL` overrides, and `$SUPPRESS:<FeatureName>` suppression columns.
//!
//! # RFC 4180 Whitespace, Quoting & Roundtrip Policy
//! - **Quoted cells** (`"..."`) preserve their content **verbatim**, including leading/trailing
//!   whitespace, embedded line breaks (`\n`, `\r\n`), `#` characters, delimiters, and escaped
//!   double quotes (`""` -> `"`).
//! - **Unquoted cells** strip outer horizontal whitespace (`' '`, `'\t'`) only and reject stray
//!   `"` characters fail-closed.
//! - **Comment lines** starting with `#` (after optional horizontal whitespace) and blank lines
//!   are skipped **only outside quoted fields**.
//! - **Export escaping** quotes any cell containing `,`, `;`, `"`, `\n`, `\r`, leading/trailing
//!   horizontal whitespace, or a leading `#` so valid tables roundtrip losslessly.
//! - **Delimiter & decimal-locale policy** is explicit via [`DesignTableDelimiterPolicy`] and
//!   [`DesignTableDecimalLocale`]: comma-delimited tables never convert decimal commas (unquoted
//!   `18,5` fails exact row-width checks; quoted `"18,5"` fails locale validation), whereas
//!   semicolon-delimited tables reject decimal commas under [`DesignTableDecimalLocale::DotOnly`]
//!   and convert unambiguous non-function-call decimal-comma literals under
//!   [`DesignTableDecimalLocale::AllowCommaUnderSemicolon`] without ever corrupting multi-argument
//!   function calls such as `min(10,20)`.

use crate::eval::{DiagCode, RebuildCache, RebuildOutput, Severity};
use crate::job::CancellationToken;
use crate::{
    eval_expression, resolve_parameters, CoreError, DependencyGraph, FeatureId, GlobalParameter,
    MaterialKind, PartConfiguration, PartDocument,
};
use hainbuch_kernel::BrepSolid;
use hainbuch_sketch::SolveStatus;
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};
use std::path::Path;
use std::time::Instant;

/// Maximum permitted CSV byte size (`16 MiB`) enforced fail-closed on both file reads and in-memory
/// parsing.
pub const MAX_DESIGN_TABLE_CSV_BYTES: usize = 16 * 1024 * 1024;
/// Maximum permitted number of configuration data rows in a single CSV design table.
pub const MAX_DESIGN_TABLE_ROWS: usize = 4_096;
/// Maximum permitted number of columns in a single CSV design table.
pub const MAX_DESIGN_TABLE_COLS: usize = 512;
/// Maximum permitted UTF-8 byte length of a single CSV cell.
pub const MAX_DESIGN_TABLE_CELL_BYTES: usize = 64 * 1024;
/// Default tessellation deflection (`mm`) used during off-live staged B-Rep validation.
pub const DEFAULT_DESIGN_TABLE_DEFLECTION_MM: f64 = 0.2;

const SKETCH_MAX_RESIDUAL: f64 = 1e-6;

/// Summary returned by [`import_configurations_csv`].
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct DesignTableImportReport {
    pub configs_imported: usize,
    pub parameters_mapped: usize,
    pub warnings: Vec<String>,
}

/// Delimiter selection policy for CSV design table parsing.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum DesignTableDelimiterPolicy {
    #[default]
    Auto,
    Comma,
    Semicolon,
}

/// Decimal-separator locale policy for numeric expressions inside CSV cells.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum DesignTableDecimalLocale {
    #[default]
    DotOnly,
    AllowCommaUnderSemicolon,
}

/// Explicit conflict-handling policy when CSV configuration names already exist in the document.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum DesignTableReplacePolicy {
    #[default]
    RequireExplicitConfirmation,
    RejectExisting,
    ReplaceExisting,
    AppendNewOnly,
}

/// Severity of a structured [`DesignTableDiagnostic`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum DesignTableDiagnosticSeverity {
    Error,
    Warning,
}

/// Machine-readable diagnostic classification for CSV design-table parsing and staged validation.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum DesignTableDiagnosticCode {
    CsvTooLarge,
    NulByte,
    TooManyRows,
    TooManyColumns,
    CellTooLarge,
    EmptyCsv,
    MissingDataRows,
    UnclosedQuote,
    InvalidQuoteInUnquotedField,
    TrailingCharsAfterQuote,
    RowWidthMismatch,
    MissingConfigNameHeader,
    EmptyConfigName,
    InvalidConfigName,
    DuplicateHeader,
    DuplicateMaterialColumn,
    DuplicateSuppressColumn,
    AmbiguousSuppressTarget,
    MissingSuppressTarget,
    UnknownSystemColumn,
    InvalidParameterHeader,
    DuplicateConfigRow,
    ExistingConfigRejected,
    ExistingConfigSkipped,
    UnknownMaterial,
    InvalidSuppressValue,
    LocaleDecimalComma,
    InvalidExpression,
    InvalidParameterBinding,
    InvalidSketch,
    TnpReferenceLoss,
    BrepRebuildError,
    NonFiniteDocument,
    Cancelled,
}

/// Structured table- or row-level diagnostic emitted during CSV design table validation.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DesignTableDiagnostic {
    /// 1-based physical CSV line number where the issue occurred, if applicable.
    pub row: Option<usize>,
    /// 1-based column index where the issue occurred, if applicable.
    pub col: Option<usize>,
    /// Configuration name associated with this diagnostic, if known.
    pub config_name: Option<String>,
    pub severity: DesignTableDiagnosticSeverity,
    pub code: DesignTableDiagnosticCode,
    pub message_de: String,
}

impl DesignTableDiagnostic {
    fn error(
        row: Option<usize>,
        col: Option<usize>,
        config_name: Option<String>,
        code: DesignTableDiagnosticCode,
        message_de: impl Into<String>,
    ) -> Self {
        Self {
            row,
            col,
            config_name,
            severity: DesignTableDiagnosticSeverity::Error,
            code,
            message_de: message_de.into(),
        }
    }

    fn warning(
        row: Option<usize>,
        col: Option<usize>,
        config_name: Option<String>,
        code: DesignTableDiagnosticCode,
        message_de: impl Into<String>,
    ) -> Self {
        Self {
            row,
            col,
            config_name,
            severity: DesignTableDiagnosticSeverity::Warning,
            code,
            message_de: message_de.into(),
        }
    }
}

/// Configuration options for off-live staged design-table validation.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DesignTableValidationOptions {
    pub delimiter_policy: DesignTableDelimiterPolicy,
    pub decimal_locale: DesignTableDecimalLocale,
    pub replace_policy: DesignTableReplacePolicy,
    pub deflection_mm: f64,
    pub validate_brep: bool,
}

impl Default for DesignTableValidationOptions {
    fn default() -> Self {
        Self {
            delimiter_policy: DesignTableDelimiterPolicy::default(),
            decimal_locale: DesignTableDecimalLocale::default(),
            replace_policy: DesignTableReplacePolicy::default(),
            deflection_mm: DEFAULT_DESIGN_TABLE_DEFLECTION_MM,
            validate_brep: true,
        }
    }
}

/// Immutable provenance identity binding a staged design-table validation batch to the exact live
/// document revision, live B-Rep solid, CSV payload, and validation options.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DesignTableRequestIdentity {
    pub doc_name: String,
    pub doc_content_hash: String,
    pub brep_solid_sha256: String,
    pub csv_sha256: String,
    pub delimiter_policy: DesignTableDelimiterPolicy,
    pub decimal_locale: DesignTableDecimalLocale,
    pub replace_policy: DesignTableReplacePolicy,
    pub deflection_mm_bits: u64,
    pub combined_sha256: String,
}

impl DesignTableRequestIdentity {
    /// Computes the deterministic provenance identity for `(doc, live_solid, csv, opts)`.
    pub fn compute(
        doc: &PartDocument,
        live_solid: Option<&BrepSolid>,
        csv: &str,
        opts: &DesignTableValidationOptions,
    ) -> Self {
        let doc_name = doc.name.clone();
        let doc_content_hash = crate::evidence::ContentHash::from_json(doc).0;
        let brep_solid_sha256 = compute_brep_solid_sha256(live_solid);
        let csv_sha256 = crate::drawing::sha256_hex(csv.as_bytes());
        let deflection_mm_bits = canonical_deflection_mm(opts.deflection_mm).to_bits();
        let mut id = Self {
            doc_name,
            doc_content_hash,
            brep_solid_sha256,
            csv_sha256,
            delimiter_policy: opts.delimiter_policy,
            decimal_locale: opts.decimal_locale,
            replace_policy: opts.replace_policy,
            deflection_mm_bits,
            combined_sha256: String::new(),
        };
        id.combined_sha256 = id.recompute_combined_sha256();
        id
    }

    /// Recomputes the live document/solid portion of this request identity while keeping the
    /// captured CSV digest and validation policy fixed (for Frame-0 UI staleness checks).
    pub fn compute_live_against(&self, doc: &PartDocument, live_solid: Option<&BrepSolid>) -> Self {
        let mut live = Self {
            doc_name: doc.name.clone(),
            doc_content_hash: crate::evidence::ContentHash::from_json(doc).0,
            brep_solid_sha256: compute_brep_solid_sha256(live_solid),
            csv_sha256: self.csv_sha256.clone(),
            delimiter_policy: self.delimiter_policy,
            decimal_locale: self.decimal_locale,
            replace_policy: self.replace_policy,
            deflection_mm_bits: self.deflection_mm_bits,
            combined_sha256: String::new(),
        };
        live.combined_sha256 = live.recompute_combined_sha256();
        live
    }

    /// Returns human-readable German drift reasons comparing `self` (captured) against `live`.
    /// Returns an empty vector iff `self == live`.
    pub fn diff_reasons_de(&self, live: &Self) -> Vec<String> {
        let mut reasons = Vec::new();
        if self.doc_name != live.doc_name {
            reasons.push(format!(
                "Bauteil gewechselt ('{}' -> '{}')",
                self.doc_name, live.doc_name
            ));
        }
        if self.doc_content_hash != live.doc_content_hash {
            reasons.push(
                "Bauteil-Dokument geaendert (Parameter, Features, Konfigurationen oder Undo/Redo)"
                    .to_string(),
            );
        }
        if self.brep_solid_sha256 != live.brep_solid_sha256 {
            reasons.push("Aktiver 3D-B-Rep-Volumenkoerper geaendert".to_string());
        }
        if self.csv_sha256 != live.csv_sha256 {
            reasons.push("CSV-Tabelleninhalt geaendert".to_string());
        }
        if self.delimiter_policy != live.delimiter_policy {
            reasons.push("CSV-Trennzeichen-Richtlinie geaendert".to_string());
        }
        if self.decimal_locale != live.decimal_locale {
            reasons.push("CSV-Dezimaltrennzeichen-Richtlinie geaendert".to_string());
        }
        if self.replace_policy != live.replace_policy {
            reasons.push("Konfigurations-Ersetzungsrichtlinie geaendert".to_string());
        }
        if self.deflection_mm_bits != live.deflection_mm_bits {
            reasons.push("Tessellierungs-Genauigkeit geaendert".to_string());
        }
        if reasons.is_empty() && self.combined_sha256 != live.combined_sha256 {
            reasons.push("Design-Table-Anfrage-Identitaet geaendert".to_string());
        }
        reasons
    }

    /// Convenience helper comparing `self` directly against live `(doc, live_solid)`.
    pub fn live_diff_reasons_de(
        &self,
        doc: &PartDocument,
        live_solid: Option<&BrepSolid>,
    ) -> Vec<String> {
        let live = self.compute_live_against(doc, live_solid);
        self.diff_reasons_de(&live)
    }

    fn recompute_combined_sha256(&self) -> String {
        let payload = format!(
            "design_table_req_v1|doc:{}|hash:{}|brep:{}|csv:{}|delim:{:?}|locale:{:?}|replace:{:?}|defl:{:016x}",
            self.doc_name,
            self.doc_content_hash,
            self.brep_solid_sha256,
            self.csv_sha256,
            self.delimiter_policy,
            self.decimal_locale,
            self.replace_policy,
            self.deflection_mm_bits,
        );
        crate::drawing::sha256_hex(payload.as_bytes())
    }
}

/// Per-row staged validation result for a CSV design table.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DesignTableRowValidation {
    /// 1-based physical CSV line number where this row begins.
    pub row_number: usize,
    pub config_name: String,
    pub replaces_existing: bool,
    pub replaces_active: bool,
    pub valid: bool,
    pub volume_mm3: Option<f64>,
    pub mass_grams: Option<f64>,
    pub brep_sha256: Option<String>,
    pub effective_suppressed: Vec<FeatureId>,
    pub errors: Vec<String>,
    pub warnings: Vec<String>,
    pub elapsed_ms: f64,
}

/// Complete off-live staged validation result for a CSV design table import.
pub struct StagedDesignTableBatch {
    pub request_identity: DesignTableRequestIdentity,
    pub table_diagnostics: Vec<DesignTableDiagnostic>,
    pub row_reports: Vec<DesignTableRowValidation>,
    pub existing_conflicts: Vec<String>,
    pub replaces_active_config: bool,
    pub staged_configs: Vec<PartConfiguration>,
    pub staged_doc: Option<PartDocument>,
    pub staged_active_build: Option<RebuildOutput>,
    pub parameters_mapped: usize,
    pub all_valid: bool,
    pub cancelled: bool,
    pub total_elapsed_ms: f64,
    pub per_variant_avg_ms: f64,
}

impl StagedDesignTableBatch {
    /// Returns `true` when existing configurations would be overwritten and explicit confirmation
    /// is required by `request_identity.replace_policy`.
    pub fn requires_replace_confirmation(&self) -> bool {
        !self.existing_conflicts.is_empty()
            && self.request_identity.replace_policy
                == DesignTableReplacePolicy::RequireExplicitConfirmation
    }

    /// Total number of hard error entries across table diagnostics and per-row reports.
    pub fn error_count(&self) -> usize {
        let table_errs = self
            .table_diagnostics
            .iter()
            .filter(|d| d.severity == DesignTableDiagnosticSeverity::Error)
            .count();
        let row_errs: usize = self.row_reports.iter().map(|r| r.errors.len()).sum();
        table_errs + row_errs
    }
}

/// Result of off-live staged configuration activation via
/// [`stage_configuration_activation_off_live`].
pub struct StagedConfigActivation {
    pub config_name: String,
    pub staged_doc: PartDocument,
    pub build: RebuildOutput,
    pub changed: bool,
    pub geometry_changed: bool,
    pub elapsed_ms: f64,
}

fn canonical_deflection_mm(deflection_mm: f64) -> f64 {
    if deflection_mm.is_finite() && deflection_mm > 0.0 {
        deflection_mm
    } else {
        DEFAULT_DESIGN_TABLE_DEFLECTION_MM
    }
}

fn compute_brep_solid_sha256(live_solid: Option<&BrepSolid>) -> String {
    match live_solid {
        Some(s) => s
            .canonical_brep_sha256()
            .unwrap_or_else(|_| "BREP_UNAVAILABLE".to_string()),
        None => "BREP_MISSING".to_string(),
    }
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

fn contains_disallowed_control_char(s: &str) -> bool {
    s.chars()
        .any(|c| c == '\0' || (c.is_control() && c != '\n' && c != '\r' && c != '\t'))
}

fn csv_escape(field: &str) -> String {
    let needs_quotes = field.contains([',', '"', '\n', '\r', ';'])
        || field.starts_with([' ', '\t', '#'])
        || field.ends_with([' ', '\t']);
    if needs_quotes {
        format!("\"{}\"", field.replace('"', "\"\""))
    } else {
        field.to_string()
    }
}

fn trim_horizontal_ws(s: &str) -> &str {
    s.trim_matches([' ', '\t'])
}

fn is_config_name_header(col: &str) -> bool {
    matches!(
        col.trim().to_ascii_uppercase().as_str(),
        "CONFIGNAME" | "CONFIG" | "CONFIGURATION" | "KONFIGURATION" | "NAME"
    )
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

/// Generates a guaranteed collision-free configuration name (`"<prefix> <n>"`) that never
/// collides with any existing configuration name (case-insensitively), even after earlier numbered
/// configurations (such as `"Konfig 1"`) were deleted while `"Konfig 2"` still exists.
pub fn next_unique_configuration_name(existing: &[PartConfiguration], prefix: &str) -> String {
    let base = prefix.trim();
    let base = if base.is_empty() { "Konfig" } else { base };
    let base_lower = base.to_ascii_lowercase();
    let existing_keys: HashSet<String> = existing
        .iter()
        .map(|c| c.name.trim().to_ascii_lowercase())
        .collect();

    let mut max_suffix: usize = 0;
    for cfg in existing {
        let trimmed = cfg.name.trim();
        let lower = trimmed.to_ascii_lowercase();
        if let Some(rest) = lower.strip_prefix(&base_lower) {
            if let Some(num_str) = rest.strip_prefix(' ') {
                if let Ok(n) = num_str.trim().parse::<usize>() {
                    if n > max_suffix {
                        max_suffix = n;
                    }
                }
            }
        }
    }

    let mut candidate_n = max_suffix.saturating_add(1).max(1);
    for _ in 0..=existing.len().saturating_add(1) {
        let candidate = format!("{base} {candidate_n}");
        if !existing_keys.contains(&candidate.to_ascii_lowercase()) {
            return candidate;
        }
        if let Some(next_n) = candidate_n.checked_add(1) {
            candidate_n = next_n;
        } else {
            break;
        }
    }

    // Fallback scan from 1 upward if max_suffix was near usize::MAX.
    for n in 1..=existing.len().saturating_add(2) {
        let candidate = format!("{base} {n}");
        if !existing_keys.contains(&candidate.to_ascii_lowercase()) {
            return candidate;
        }
    }

    format!("{base}_neu")
}

/// Extracts the first logical non-blank, non-comment CSV record slice (respecting quoted fields)
/// for deterministic delimiter detection under [`DesignTableDelimiterPolicy::Auto`].
fn detect_delimiter_from_csv(cleaned: &str, policy: DesignTableDelimiterPolicy) -> char {
    match policy {
        DesignTableDelimiterPolicy::Comma => return ',',
        DesignTableDelimiterPolicy::Semicolon => return ';',
        DesignTableDelimiterPolicy::Auto => {}
    }

    let mut chars = cleaned.chars().peekable();
    // Skip leading blank lines and `#` comment lines.
    loop {
        while let Some(&c) = chars.peek() {
            if c == ' ' || c == '\t' {
                chars.next();
            } else {
                break;
            }
        }
        match chars.peek().copied() {
            None => return ',',
            Some('\n') => {
                chars.next();
                continue;
            }
            Some('\r') => {
                chars.next();
                if chars.peek() == Some(&'\n') {
                    chars.next();
                }
                continue;
            }
            Some('#') => {
                while let Some(c) = chars.next() {
                    if c == '\n' {
                        break;
                    }
                    if c == '\r' {
                        if chars.peek() == Some(&'\n') {
                            chars.next();
                        }
                        break;
                    }
                }
                continue;
            }
            Some(_) => break,
        }
    }

    let mut in_quotes = false;
    let mut commas = 0usize;
    let mut semis = 0usize;
    let mut first_before_comma = String::new();
    let mut first_before_semi = String::new();
    let mut seen_comma = false;
    let mut seen_semi = false;

    while let Some(c) = chars.next() {
        if in_quotes {
            if c == '"' {
                if chars.peek() == Some(&'"') {
                    chars.next();
                    if !seen_comma {
                        first_before_comma.push('"');
                    }
                    if !seen_semi {
                        first_before_semi.push('"');
                    }
                } else {
                    in_quotes = false;
                }
            } else {
                if !seen_comma {
                    first_before_comma.push(c);
                }
                if !seen_semi {
                    first_before_semi.push(c);
                }
            }
        } else {
            match c {
                '"' => in_quotes = true,
                '\r' | '\n' => break,
                ',' => {
                    commas += 1;
                    seen_comma = true;
                    if !seen_semi {
                        first_before_semi.push(c);
                    }
                }
                ';' => {
                    semis += 1;
                    seen_semi = true;
                    if !seen_comma {
                        first_before_comma.push(c);
                    }
                }
                _ => {
                    if !seen_comma {
                        first_before_comma.push(c);
                    }
                    if !seen_semi {
                        first_before_semi.push(c);
                    }
                }
            }
        }
    }

    if semis > 0 && commas == 0 {
        ';'
    } else if commas > 0 && semis == 0 {
        ','
    } else if semis > 0 && commas > 0 {
        let semi_header_ok = is_config_name_header(&first_before_semi);
        let comma_header_ok = is_config_name_header(&first_before_comma);
        if semi_header_ok && !comma_header_ok {
            ';'
        } else if comma_header_ok && !semi_header_ok {
            ','
        } else if semis > commas {
            ';'
        } else {
            ','
        }
    } else {
        ','
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct ParsedCell {
    value: String,
    was_quoted: bool,
    start_line: usize,
    col_index: usize,
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct ParsedRecord {
    start_line: usize,
    cells: Vec<ParsedCell>,
}

/// Bounded RFC 4180-like character-state-machine CSV record parser.
///
/// Enforces byte, row, column, and cell caps; strips UTF-8 BOM; rejects NUL bytes, unclosed
/// quotes, stray quotes inside unquoted fields, and non-whitespace trailing characters after a
/// closing quote; handles `\r\n`, `\n`, multiline quoted cells, `""` escaped quotes, and `#`
/// comment lines strictly outside quoted fields.
fn parse_csv_records(
    csv: &str,
    policy: DesignTableDelimiterPolicy,
) -> Result<(char, Vec<ParsedRecord>), DesignTableDiagnostic> {
    if csv.len() > MAX_DESIGN_TABLE_CSV_BYTES {
        return Err(DesignTableDiagnostic::error(
            None,
            None,
            None,
            DesignTableDiagnosticCode::CsvTooLarge,
            format!(
                "CSV-Konfigurationstabelle ueberschreitet die maximale Groesse ({} > {} Bytes)",
                csv.len(),
                MAX_DESIGN_TABLE_CSV_BYTES
            ),
        ));
    }
    if csv.as_bytes().contains(&0) {
        return Err(DesignTableDiagnostic::error(
            None,
            None,
            None,
            DesignTableDiagnosticCode::NulByte,
            "CSV-Konfigurationstabelle enthaelt unzulaessige NUL-Bytes (0x00)",
        ));
    }

    let cleaned = csv.strip_prefix('\u{feff}').unwrap_or(csv);
    let delim = detect_delimiter_from_csv(cleaned, policy);

    let mut records: Vec<ParsedRecord> = Vec::new();
    let mut chars = cleaned.chars().peekable();
    let mut line_num: usize = 1;

    while chars.peek().is_some() {
        // 1) Skip blank lines and `#` comment lines outside quoted fields.
        let mut leading_ws = String::new();
        while let Some(&c) = chars.peek() {
            if c == ' ' || c == '\t' {
                leading_ws.push(c);
                chars.next();
            } else {
                break;
            }
        }
        match chars.peek().copied() {
            None => break,
            Some('\n') => {
                chars.next();
                line_num += 1;
                continue;
            }
            Some('\r') => {
                chars.next();
                if chars.peek() == Some(&'\n') {
                    chars.next();
                }
                line_num += 1;
                continue;
            }
            Some('#') => {
                while let Some(c) = chars.next() {
                    if c == '\n' {
                        line_num += 1;
                        break;
                    }
                    if c == '\r' {
                        if chars.peek() == Some(&'\n') {
                            chars.next();
                        }
                        line_num += 1;
                        break;
                    }
                }
                continue;
            }
            Some(_) => {}
        }

        // Enforce maximum row count (header + MAX_DESIGN_TABLE_ROWS data rows).
        if records.len() > MAX_DESIGN_TABLE_ROWS {
            return Err(DesignTableDiagnostic::error(
                Some(line_num),
                None,
                None,
                DesignTableDiagnosticCode::TooManyRows,
                format!(
                    "Zeile {line_num}: CSV ueberschreitet die maximale Zeilenanzahl ({MAX_DESIGN_TABLE_ROWS} Konfigurationszeilen)"
                ),
            ));
        }

        let record_start_line = line_num;
        let mut cells: Vec<ParsedCell> = Vec::new();
        let mut col_index: usize = 1;
        let mut pending_ws = leading_ws;

        loop {
            if col_index > MAX_DESIGN_TABLE_COLS {
                return Err(DesignTableDiagnostic::error(
                    Some(record_start_line),
                    Some(col_index),
                    None,
                    DesignTableDiagnosticCode::TooManyColumns,
                    format!(
                        "Zeile {record_start_line}, Spalte {col_index}: CSV ueberschreitet die maximale Spaltenanzahl ({MAX_DESIGN_TABLE_COLS})"
                    ),
                ));
            }

            // Collect horizontal whitespace at start of field (if not already collected at record start).
            while let Some(&c) = chars.peek() {
                if c == ' ' || c == '\t' {
                    pending_ws.push(c);
                    chars.next();
                } else {
                    break;
                }
            }

            let cell_start_line = line_num;
            match chars.peek().copied() {
                None => {
                    cells.push(ParsedCell {
                        value: String::new(),
                        was_quoted: false,
                        start_line: cell_start_line,
                        col_index,
                    });
                    break;
                }
                Some('\n') => {
                    chars.next();
                    line_num += 1;
                    cells.push(ParsedCell {
                        value: String::new(),
                        was_quoted: false,
                        start_line: cell_start_line,
                        col_index,
                    });
                    break;
                }
                Some('\r') => {
                    chars.next();
                    if chars.peek() == Some(&'\n') {
                        chars.next();
                    }
                    line_num += 1;
                    cells.push(ParsedCell {
                        value: String::new(),
                        was_quoted: false,
                        start_line: cell_start_line,
                        col_index,
                    });
                    break;
                }
                Some(c) if c == delim => {
                    chars.next();
                    cells.push(ParsedCell {
                        value: String::new(),
                        was_quoted: false,
                        start_line: cell_start_line,
                        col_index,
                    });
                    col_index += 1;
                    pending_ws.clear();
                    continue;
                }
                Some('"') => {
                    // Quoted field: discard outer unquoted separator spaces, preserve inside verbatim!
                    chars.next();
                    pending_ws.clear();
                    let mut val = String::new();
                    let mut closed = false;

                    while let Some(ch) = chars.next() {
                        if ch == '"' {
                            if chars.peek() == Some(&'"') {
                                chars.next();
                                val.push('"');
                            } else {
                                closed = true;
                                break;
                            }
                        } else if ch == '\n' {
                            line_num += 1;
                            val.push('\n');
                        } else if ch == '\r' {
                            if chars.peek() == Some(&'\n') {
                                chars.next();
                                line_num += 1;
                                val.push_str("\r\n");
                            } else {
                                line_num += 1;
                                val.push('\r');
                            }
                        } else {
                            val.push(ch);
                        }

                        if val.len() > MAX_DESIGN_TABLE_CELL_BYTES {
                            return Err(DesignTableDiagnostic::error(
                                Some(cell_start_line),
                                Some(col_index),
                                None,
                                DesignTableDiagnosticCode::CellTooLarge,
                                format!(
                                    "Zeile {cell_start_line}, Spalte {col_index}: CSV-Zelle ueberschreitet die maximale Groesse ({MAX_DESIGN_TABLE_CELL_BYTES} Bytes)"
                                ),
                            ));
                        }
                    }

                    if !closed {
                        return Err(DesignTableDiagnostic::error(
                            Some(cell_start_line),
                            Some(col_index),
                            None,
                            DesignTableDiagnosticCode::UnclosedQuote,
                            format!(
                                "Zeile {cell_start_line}, Spalte {col_index}: Nicht geschlossenes Anfuehrungszeichen '\"' im CSV-Feld"
                            ),
                        ));
                    }

                    // After closing quote: only optional horizontal whitespace before delim / EOL / EOF.
                    while let Some(&ws) = chars.peek() {
                        if ws == ' ' || ws == '\t' {
                            chars.next();
                        } else {
                            break;
                        }
                    }

                    cells.push(ParsedCell {
                        value: val,
                        was_quoted: true,
                        start_line: cell_start_line,
                        col_index,
                    });

                    match chars.peek().copied() {
                        None => break,
                        Some('\n') => {
                            chars.next();
                            line_num += 1;
                            break;
                        }
                        Some('\r') => {
                            chars.next();
                            if chars.peek() == Some(&'\n') {
                                chars.next();
                            }
                            line_num += 1;
                            break;
                        }
                        Some(c) if c == delim => {
                            chars.next();
                            col_index += 1;
                            continue;
                        }
                        Some(other) => {
                            return Err(DesignTableDiagnostic::error(
                                Some(line_num),
                                Some(col_index),
                                None,
                                DesignTableDiagnosticCode::TrailingCharsAfterQuote,
                                format!(
                                    "Zeile {line_num}, Spalte {col_index}: Unerwartetes Zeichen '{other}' nach schliessendem Anfuehrungszeichen"
                                ),
                            ));
                        }
                    }
                }
                Some(_) => {
                    // Unquoted field: outer horizontal whitespace is trimmed; stray `"` is rejected.
                    let mut val = String::new();
                    pending_ws.clear();
                    let mut record_ended = false;

                    while let Some(&ch) = chars.peek() {
                        if ch == delim {
                            chars.next();
                            break;
                        }
                        if ch == '\n' {
                            chars.next();
                            line_num += 1;
                            record_ended = true;
                            break;
                        }
                        if ch == '\r' {
                            chars.next();
                            if chars.peek() == Some(&'\n') {
                                chars.next();
                            }
                            line_num += 1;
                            record_ended = true;
                            break;
                        }
                        if ch == '"' {
                            return Err(DesignTableDiagnostic::error(
                                Some(line_num),
                                Some(col_index),
                                None,
                                DesignTableDiagnosticCode::InvalidQuoteInUnquotedField,
                                format!(
                                    "Zeile {line_num}, Spalte {col_index}: Unerwartetes Anfuehrungszeichen '\"' innerhalb eines nicht zitierten CSV-Felds"
                                ),
                            ));
                        }
                        chars.next();
                        val.push(ch);
                        if val.len() > MAX_DESIGN_TABLE_CELL_BYTES {
                            return Err(DesignTableDiagnostic::error(
                                Some(cell_start_line),
                                Some(col_index),
                                None,
                                DesignTableDiagnosticCode::CellTooLarge,
                                format!(
                                    "Zeile {cell_start_line}, Spalte {col_index}: CSV-Zelle ueberschreitet die maximale Groesse ({MAX_DESIGN_TABLE_CELL_BYTES} Bytes)"
                                ),
                            ));
                        }
                    }

                    let end_of_input = chars.peek().is_none() && !record_ended;
                    let trimmed = trim_horizontal_ws(&val).to_string();
                    cells.push(ParsedCell {
                        value: trimmed,
                        was_quoted: false,
                        start_line: cell_start_line,
                        col_index,
                    });

                    if record_ended || end_of_input {
                        break;
                    }
                    col_index += 1;
                }
            }
        }

        records.push(ParsedRecord {
            start_line: record_start_line,
            cells,
        });
    }

    Ok((delim, records))
}

/// Validates and optionally normalizes decimal commas inside a numeric parameter expression
/// according to `(delim, decimal_locale)` without ever corrupting multi-argument function calls.
fn normalize_numeric_expr_for_locale(
    raw_expr: &str,
    delim: char,
    locale: DesignTableDecimalLocale,
) -> Result<String, String> {
    let expr = raw_expr.trim();
    if !expr.contains(',') {
        return Ok(expr.to_string());
    }

    let allow_convert =
        delim == ';' && locale == DesignTableDecimalLocale::AllowCommaUnderSemicolon;

    let bytes = expr.as_bytes();
    let mut out = String::with_capacity(expr.len());
    let mut paren_is_func_call: Vec<bool> = Vec::new();
    let mut prev_was_ident = false;
    let mut i = 0usize;

    while i < bytes.len() {
        let ch = bytes[i] as char;
        if ch.is_ascii_whitespace() {
            out.push(ch);
            i += 1;
            continue;
        }

        if ch.is_ascii_alphabetic() || ch == '_' {
            let start = i;
            i += 1;
            while i < bytes.len() {
                let c = bytes[i] as char;
                if c.is_ascii_alphanumeric() || c == '_' {
                    i += 1;
                } else {
                    break;
                }
            }
            out.push_str(&expr[start..i]);
            prev_was_ident = true;
            continue;
        }

        if ch == '(' {
            paren_is_func_call.push(prev_was_ident);
            prev_was_ident = false;
            out.push('(');
            i += 1;
            continue;
        }

        if ch == ')' {
            let _ = paren_is_func_call.pop();
            prev_was_ident = false;
            out.push(')');
            i += 1;
            continue;
        }

        let in_func_arg_list = paren_is_func_call.last().copied().unwrap_or(false);

        if ch.is_ascii_digit() || ch == '.' {
            let start = i;
            let mut dot_count = usize::from(ch == '.');
            let mut comma_count = 0usize;
            let mut comma_pos_rel: Option<usize> = None;
            let mut in_exp = false;
            let mut malformed_comma = false;
            i += 1;

            while i < bytes.len() {
                let c = bytes[i] as char;
                if c.is_ascii_digit() {
                    i += 1;
                } else if c == '.' && !in_exp {
                    dot_count += 1;
                    i += 1;
                } else if c == ',' && !in_exp && !in_func_arg_list {
                    comma_count += 1;
                    comma_pos_rel = Some(i - start);
                    let prev_digit = i > start && (bytes[i - 1] as char).is_ascii_digit();
                    let next_digit = i + 1 < bytes.len() && (bytes[i + 1] as char).is_ascii_digit();
                    if !prev_digit || !next_digit {
                        malformed_comma = true;
                    }
                    i += 1;
                } else if (c == 'e' || c == 'E') && !in_exp && i > start {
                    in_exp = true;
                    i += 1;
                    if i < bytes.len() && matches!(bytes[i] as char, '+' | '-') {
                        i += 1;
                    }
                } else {
                    break;
                }
            }

            let token = &expr[start..i];
            if comma_count == 0 {
                out.push_str(token);
            } else if !allow_convert {
                let reason = if delim != ';' {
                    format!(
                        "Dezimalkomma in '{token}' ist bei Komma-CSV unzulaessig (erwartet Dezimalpunkt '.' oder Semikolon-CSV mit AllowCommaUnderSemicolon)"
                    )
                } else {
                    format!(
                        "Dezimalkomma in '{token}' wird von der Locale-Richtlinie DotOnly abgelehnt (erwartet Dezimalpunkt '.' oder AllowCommaUnderSemicolon)"
                    )
                };
                return Err(reason);
            } else if comma_count > 1 || dot_count > 0 || malformed_comma {
                return Err(format!(
                    "Mehrdeutige oder ungueltige Dezimalkomma-Zahl '{token}'"
                ));
            } else if let Some(rel) = comma_pos_rel {
                out.push_str(&token[..rel]);
                out.push('.');
                out.push_str(&token[rel + 1..]);
            } else {
                out.push_str(token);
            }
            prev_was_ident = false;
            continue;
        }

        if ch == ',' {
            if in_func_arg_list {
                out.push(',');
                prev_was_ident = false;
                i += 1;
                continue;
            }
            return Err(format!(
                "Unerwartetes Komma in Ausdruck '{expr}' ausserhalb eines Funktionsaufrufs (erwartet Dezimalpunkt '.' oder gueltige Dezimalzahl unter Semikolon + AllowCommaUnderSemicolon)"
            ));
        }

        // Preserve any remaining ASCII/UTF-8 character verbatim so params::eval_expression reports
        // any syntax issue cleanly.
        let Some(full_ch) = expr[i..].chars().next() else {
            break;
        };
        out.push(full_ch);
        i += full_ch.len_utf8();
        prev_was_ident = false;
    }

    Ok(out)
}

fn collect_export_parts(
    doc: &PartDocument,
) -> (Vec<GlobalParameter>, Vec<(FeatureId, String)>, MaterialKind) {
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

    (baseline_params, suppress_cols, baseline_material)
}

fn build_export_table(doc: &PartDocument) -> (Vec<String>, Vec<Vec<String>>) {
    let (baseline_params, suppress_cols, baseline_material) = collect_export_parts(doc);

    let mut header = Vec::with_capacity(2 + baseline_params.len() + suppress_cols.len());
    header.push("ConfigName".to_string());
    for p in &baseline_params {
        header.push(p.name.clone());
    }
    header.push("$MATERIAL".to_string());
    for (_, fname) in &suppress_cols {
        header.push(format!("$SUPPRESS:{fname}"));
    }

    let mut rows = Vec::new();
    if doc.configurations.is_empty() {
        let mut row = Vec::with_capacity(header.len());
        row.push(
            doc.active_configuration
                .as_deref()
                .unwrap_or("Standard")
                .to_string(),
        );
        for p in &baseline_params {
            let expr = doc
                .parameters
                .iter()
                .find(|dp| dp.name == p.name)
                .map(|dp| dp.expr.as_str())
                .unwrap_or(p.expr.as_str());
            row.push(expr.to_string());
        }
        row.push(material_csv_token(doc.material).to_string());
        for (fid, _) in &suppress_cols {
            let is_sup = doc.feature(*fid).map(|f| f.suppressed).unwrap_or(false);
            row.push(if is_sup { "S" } else { "U" }.to_string());
        }
        rows.push(row);
    } else {
        for cfg in &doc.configurations {
            let mut row = Vec::with_capacity(header.len());
            row.push(cfg.name.clone());
            for p in &baseline_params {
                let expr = cfg
                    .parameter_overrides
                    .get(&p.name)
                    .map(String::as_str)
                    .unwrap_or(p.expr.as_str());
                row.push(expr.to_string());
            }
            let mat = cfg.material_override.unwrap_or(baseline_material);
            row.push(material_csv_token(mat).to_string());
            for (fid, _) in &suppress_cols {
                let is_sup = cfg.suppressed_features.contains(fid);
                row.push(if is_sup { "S" } else { "U" }.to_string());
            }
            rows.push(row);
        }
    }

    (header, rows)
}

fn serialize_table_csv(header: &[String], rows: &[Vec<String>]) -> String {
    let mut lines = Vec::with_capacity(1 + rows.len());
    lines.push(
        header
            .iter()
            .map(|h| csv_escape(h))
            .collect::<Vec<_>>()
            .join(","),
    );
    for row in rows {
        lines.push(
            row.iter()
                .map(|cell| csv_escape(cell))
                .collect::<Vec<_>>()
                .join(","),
        );
    }
    let mut out = lines.join("\n");
    out.push('\n');
    out
}

/// Exports the document's configurations as a CSV Design Table.
///
/// Columns:
/// - `ConfigName`
/// - Every `GlobalParameter.name` in `doc.parameters` (and baseline/config overrides)
/// - `$MATERIAL`
/// - `$SUPPRESS:<FeatureName>` for every feature suppressed in the document or in any configuration
pub fn export_configurations_csv(doc: &PartDocument) -> String {
    let (header, rows) = build_export_table(doc);
    serialize_table_csv(&header, &rows)
}

/// Validates exportable identifiers, uniqueness, bounds, and exact RFC 4180 roundtrip fidelity
/// before returning the exported CSV design table.
pub fn export_configurations_csv_checked(doc: &PartDocument) -> Result<String, String> {
    let (baseline_params, suppress_cols, _) = collect_export_parts(doc);

    let mut seen_params: HashSet<String> = HashSet::new();
    for p in &baseline_params {
        if contains_disallowed_control_char(&p.name) || !is_valid_param_name(&p.name) {
            return Err(format!(
                "Parametername '{}' ist fuer den CSV-Export ungueltig",
                p.name
            ));
        }
        let key = p.name.to_ascii_lowercase();
        if !seen_params.insert(key) {
            return Err(format!(
                "Doppelter Parametername '{}' (Gross-/Kleinschreibung) blockiert verlustfreien CSV-Export",
                p.name
            ));
        }
    }

    for (_, fname) in &suppress_cols {
        if fname.trim().is_empty() || contains_disallowed_control_char(fname) {
            return Err(format!(
                "Feature-Name '{fname}' ist fuer den $SUPPRESS-Export ungueltig"
            ));
        }
        if fname.trim() != fname.as_str() {
            return Err(format!(
                "Feature-Name '{fname}' enthaelt fuehrende/nachfolgende Leerzeichen und kann ueber $SUPPRESS nicht verlustfrei exportiert werden"
            ));
        }
        let exact_matches = doc.features.iter().filter(|f| f.name == *fname).count();
        if exact_matches > 1 {
            return Err(format!(
                "Mehrdeutiger Feature-Name '{fname}' ({exact_matches} Treffer) blockiert eindeutigen $SUPPRESS-Export"
            ));
        }
    }

    let (header, rows) = build_export_table(doc);

    if header.len() > MAX_DESIGN_TABLE_COLS {
        return Err(format!(
            "Export ueberschreitet maximale Spaltenanzahl ({} > {MAX_DESIGN_TABLE_COLS})",
            header.len()
        ));
    }
    if rows.len() > MAX_DESIGN_TABLE_ROWS {
        return Err(format!(
            "Export ueberschreitet maximale Zeilenanzahl ({} > {MAX_DESIGN_TABLE_ROWS})",
            rows.len()
        ));
    }

    let mut seen_config_keys: HashSet<String> = HashSet::new();
    for (r_idx, row) in rows.iter().enumerate() {
        let Some(cfg_name) = row.first() else {
            return Err(format!("Interne Exportzeile {} ist leer", r_idx + 2));
        };
        if cfg_name.trim().is_empty() {
            return Err(format!(
                "Konfigurationsname in Exportzeile {} darf nicht leer sein",
                r_idx + 2
            ));
        }
        let key = cfg_name.trim().to_ascii_lowercase();
        if !seen_config_keys.insert(key) {
            return Err(format!(
                "Doppelter Konfigurationsname '{}' blockiert eindeutigen CSV-Export",
                cfg_name
            ));
        }
        for (c_idx, cell) in row.iter().enumerate() {
            if contains_disallowed_control_char(cell) {
                return Err(format!(
                    "Unzulaessiges Steuerzeichen in Exportzeile {}, Spalte {}",
                    r_idx + 2,
                    c_idx + 1
                ));
            }
            if cell.len() > MAX_DESIGN_TABLE_CELL_BYTES {
                return Err(format!(
                    "Exportzelle in Zeile {}, Spalte {} ueberschreitet maximale Groesse ({MAX_DESIGN_TABLE_CELL_BYTES} Bytes)",
                    r_idx + 2,
                    c_idx + 1
                ));
            }
        }
    }

    let csv = serialize_table_csv(&header, &rows);
    if csv.len() > MAX_DESIGN_TABLE_CSV_BYTES {
        return Err(format!(
            "Exportierte CSV ueberschreitet maximale Groesse ({} > {MAX_DESIGN_TABLE_CSV_BYTES} Bytes)",
            csv.len()
        ));
    }

    // Prove exact RFC 4180 roundtrip before returning.
    let (_, parsed) = parse_csv_records(&csv, DesignTableDelimiterPolicy::Comma).map_err(|d| {
        format!(
            "CSV-Export Roundtrip-Pruefung fehlgeschlagen: {}",
            d.message_de
        )
    })?;
    if parsed.len() != 1 + rows.len() {
        return Err(format!(
            "CSV-Export Roundtrip-Pruefung: Zeilenanzahl weicht ab ({} vs {})",
            parsed.len(),
            1 + rows.len()
        ));
    }
    let parsed_header: Vec<&str> = parsed[0].cells.iter().map(|c| c.value.as_str()).collect();
    let expected_header: Vec<&str> = header.iter().map(String::as_str).collect();
    if parsed_header != expected_header {
        return Err("CSV-Export Roundtrip-Pruefung: Kopfzeile nicht verlustfrei".to_string());
    }
    for (idx, (p_rec, exp_row)) in parsed[1..].iter().zip(rows.iter()).enumerate() {
        let p_vals: Vec<&str> = p_rec.cells.iter().map(|c| c.value.as_str()).collect();
        let e_vals: Vec<&str> = exp_row.iter().map(String::as_str).collect();
        if p_vals != e_vals {
            return Err(format!(
                "CSV-Export Roundtrip-Pruefung: Zeile {} nicht verlustfrei",
                idx + 2
            ));
        }
    }

    Ok(csv)
}

/// Validates and atomically writes the document's CSV design table to `path` using Cycle 13
/// durable atomic file I/O (`dirfd`, `O_CREAT | O_EXCL | O_NOFOLLOW`, `fsync`, symlink guard,
/// and `.bak` rollback protection).
pub fn export_configurations_csv_to_file(
    doc: &PartDocument,
    path: &Path,
) -> Result<usize, CoreError> {
    let csv = export_configurations_csv_checked(doc).map_err(CoreError::InvalidDocument)?;
    crate::project::save_file_atomic_durable(path, csv.as_bytes(), "CSV-Konfigurationstabelle")?;
    Ok(csv.len())
}

/// Reads an existing regular non-symlink UTF-8 CSV design table file up to
/// [`MAX_DESIGN_TABLE_CSV_BYTES`] fail-closed (rejects symlinks, FIFOs without blocking,
/// directories, devices, oversized files, invalid UTF-8, and NUL bytes).
pub fn read_configurations_csv_file_bounded(path: &Path) -> Result<String, CoreError> {
    let text = crate::project::read_regular_text_bounded(
        path,
        MAX_DESIGN_TABLE_CSV_BYTES,
        "CSV-Konfigurationstabelle",
    )?;
    if text.as_bytes().contains(&0) {
        return Err(CoreError::InvalidDocument(format!(
            "CSV-Konfigurationstabelle '{}' enthaelt unzulaessige NUL-Bytes (0x00)",
            path.display()
        )));
    }
    Ok(text)
}

#[derive(Debug, Clone)]
enum ColumnKind {
    ConfigName,
    Parameter(String),
    Material,
    Suppress(FeatureId),
    Invalid,
}

fn active_geometry_state_changed(before: &PartDocument, after: &PartDocument) -> bool {
    before.material != after.material
        || before.parameters.len() != after.parameters.len()
        || before
            .parameters
            .iter()
            .zip(after.parameters.iter())
            .any(|(a, b)| a.name != b.name || a.expr != b.expr)
        || before.features.len() != after.features.len()
        || before
            .features
            .iter()
            .zip(after.features.iter())
            .any(|(a, b)| a.id != b.id || a.suppressed != b.suppressed)
}

fn doc_configuration_state_changed(before: &PartDocument, after: &PartDocument) -> bool {
    before.configurations != after.configurations
        || before.active_configuration != after.active_configuration
        || before.config_baseline_parameters != after.config_baseline_parameters
        || before.config_baseline_material != after.config_baseline_material
        || before.config_baseline_captured != after.config_baseline_captured
        || active_geometry_state_changed(before, after)
}

fn compute_effective_suppressed_with_tnp(
    doc: &PartDocument,
    explicit_suppressed: &[FeatureId],
) -> Vec<FeatureId> {
    // Mirror `PartDocument::activate_configuration` (document/mod.rs:1816-1838) exactly so
    // previously active suppressions in `doc` never leak into this configuration's cascade!
    let mut working_features = doc.features.clone();
    let mut eff: HashSet<FeatureId> = HashSet::new();
    for feat in &mut working_features {
        feat.suppressed = explicit_suppressed.contains(&feat.id);
        if feat.suppressed {
            eff.insert(feat.id);
        }
    }
    let initial_ids: Vec<FeatureId> = working_features
        .iter()
        .filter(|f| f.suppressed)
        .map(|f| f.id)
        .collect();
    for sid in initial_ids {
        let cascade = DependencyGraph::suppression_cascade_with_tnp(
            &working_features,
            sid,
            &doc.tnp_face_refs,
            &doc.tnp_edge_refs,
        );
        for cid in cascade {
            eff.insert(cid);
            if let Some(f) = working_features.iter_mut().find(|n| n.id == cid) {
                f.suppressed = true;
            }
        }
    }
    let mut sorted: Vec<FeatureId> = eff.into_iter().collect();
    sorted.sort_unstable();
    sorted
}

struct RebuildValidationSummary {
    errors: Vec<(DesignTableDiagnosticCode, String)>,
    warnings: Vec<String>,
    volume_mm3: Option<f64>,
    mass_grams: Option<f64>,
    brep_sha256: Option<String>,
}

fn validate_staged_rebuild_output(
    doc: &PartDocument,
    build: &RebuildOutput,
) -> RebuildValidationSummary {
    let mut errors: Vec<(DesignTableDiagnosticCode, String)> = Vec::new();
    let mut warnings: Vec<String> = Vec::new();

    if let Err(e) = doc.validate_finite_fields() {
        errors.push((
            DesignTableDiagnosticCode::NonFiniteDocument,
            format!("Nicht-finite Dokumentwerte: {e}"),
        ));
    }

    if build.cancelled {
        errors.push((
            DesignTableDiagnosticCode::Cancelled,
            "B-Rep-Validierung abgebrochen".to_string(),
        ));
        return RebuildValidationSummary {
            errors,
            warnings,
            volume_mm3: None,
            mass_grams: None,
            brep_sha256: None,
        };
    }

    for diag in &build.diagnostics {
        match diag.severity {
            Severity::Error => {
                let code = match diag.code {
                    DiagCode::SketchInconsistent | DiagCode::SketchNotConverged => {
                        DesignTableDiagnosticCode::InvalidSketch
                    }
                    DiagCode::MissingReference | DiagCode::AmbiguousReference => {
                        DesignTableDiagnosticCode::TnpReferenceLoss
                    }
                    _ => DesignTableDiagnosticCode::BrepRebuildError,
                };
                errors.push((
                    code,
                    format!(
                        "Feature #{} ({:?}): {}",
                        diag.feature_id, diag.code, diag.message
                    ),
                ));
            }
            Severity::Warning => {
                warnings.push(format!(
                    "Feature #{} ({:?}): {}",
                    diag.feature_id, diag.code, diag.message
                ));
            }
        }
    }

    // Belt-and-suspenders check on solved sketch reports (Cycle 14 strictness).
    let already_has_sketch_err = errors
        .iter()
        .any(|(c, _)| *c == DesignTableDiagnosticCode::InvalidSketch);
    if !already_has_sketch_err {
        for (&fid, report) in &build.sketch_reports {
            let residual_bad = report.has_non_finite
                || !report.max_residual.is_finite()
                || report.max_residual > SKETCH_MAX_RESIDUAL;
            if matches!(
                report.status,
                SolveStatus::Inconsistent | SolveStatus::NotConverged
            ) || !report.conflicting_constraints.is_empty()
                || residual_bad
            {
                errors.push((
                    DesignTableDiagnosticCode::InvalidSketch,
                    format!(
                        "Skizze #{fid} ungueltig (Status {:?}, Restfehler {:.6})",
                        report.status, report.max_residual
                    ),
                ));
            }
        }
    }

    if build.geometry_stale && errors.is_empty() {
        errors.push((
            DesignTableDiagnosticCode::BrepRebuildError,
            "Geometrie ist durch blockierte Features oder zyklischen DAG veraltet".to_string(),
        ));
    }

    let (volume_mm3, mass_grams, brep_sha256) = match build.solid.as_ref() {
        Some(solid) => {
            let mp = &build.mass_props;
            let props_finite = mp.volume_mm3.is_finite()
                && mp.surface_area_mm2.is_finite()
                && mp.surface_area_mm2 >= 0.0
                && build.mass_grams.is_finite()
                && mp.center_of_mass.iter().all(|v| v.is_finite())
                && mp.bbox_min.iter().all(|v| v.is_finite())
                && mp.bbox_max.iter().all(|v| v.is_finite());
            if !props_finite {
                errors.push((
                    DesignTableDiagnosticCode::BrepRebuildError,
                    "B-Rep-Masseneigenschaften enthalten nicht-finite Werte (NaN/Infinity)"
                        .to_string(),
                ));
            } else if mp.volume_mm3 <= 0.0 || build.mass_grams <= 0.0 {
                errors.push((
                    DesignTableDiagnosticCode::BrepRebuildError,
                    format!(
                        "Ungueltiger B-Rep-Volumenkoerper (Volumen {:.4} mm³, Masse {:.4} g)",
                        mp.volume_mm3, build.mass_grams
                    ),
                ));
            }

            if let Some(ref audit) = build.geometry_audit {
                if !audit.is_valid {
                    let detail = if audit.issues.is_empty() {
                        format!(
                            "Solids={}, offene Shells={}",
                            audit.solid_count, audit.open_shell_count
                        )
                    } else {
                        audit.issues.join("; ")
                    };
                    errors.push((
                        DesignTableDiagnosticCode::BrepRebuildError,
                        format!("OCCT B-Rep-Geometrieaudit fehlgeschlagen: {detail}"),
                    ));
                }
            }

            let sha = match solid.canonical_brep_sha256() {
                Ok(s) => Some(s),
                Err(e) => {
                    errors.push((
                        DesignTableDiagnosticCode::BrepRebuildError,
                        format!("Kanonischer B-Rep-SHA256 fehlgeschlagen: {e}"),
                    ));
                    None
                }
            };

            let vol = if mp.volume_mm3.is_finite() && mp.volume_mm3 > 0.0 {
                Some(mp.volume_mm3)
            } else {
                None
            };
            let mass = if build.mass_grams.is_finite() && build.mass_grams > 0.0 {
                Some(build.mass_grams)
            } else {
                None
            };
            (vol, mass, sha)
        }
        None => {
            errors.push((
                DesignTableDiagnosticCode::BrepRebuildError,
                "Rebuild erzeugte keinen gueltigen 3D-B-Rep-Volumenkoerper".to_string(),
            ));
            (None, None, None)
        }
    };

    RebuildValidationSummary {
        errors,
        warnings,
        volume_mm3,
        mass_grams,
        brep_sha256,
    }
}

fn clone_rebuild_output(out: &RebuildOutput) -> Result<RebuildOutput, String> {
    let solid = match out.solid.as_ref() {
        Some(s) => Some(
            s.deep_copy()
                .map_err(|e| format!("B-Rep-Solid konnte nicht kopiert werden: {e}"))?,
        ),
        None => None,
    };
    Ok(RebuildOutput {
        solid,
        mesh: out.mesh.clone(),
        mesh_arc: out.mesh_arc.clone(),
        mass_props: out.mass_props,
        mass_grams: out.mass_grams,
        diagnostics: out.diagnostics.clone(),
        sketch_reports: out.sketch_reports.clone(),
        reference_geometry: out.reference_geometry.clone(),
        resolved_planes: out.resolved_planes.clone(),
        resolved_parameters: out.resolved_parameters.clone(),
        dag: out.dag.clone(),
        detected_threads: out.detected_threads.clone(),
        detected_knurls: out.detected_knurls.clone(),
        feature_timings: out.feature_timings.clone(),
        geometry_audit: out.geometry_audit.clone(),
        last_operation_quality: out.last_operation_quality.clone(),
        last_heal_report: out.last_heal_report.clone(),
        step_import_reports: out.step_import_reports.clone(),
        surface_continuity_reports: out.surface_continuity_reports.clone(),
        tnp_registry: out.tnp_registry.clone(),
        elapsed_ms: out.elapsed_ms,
        reused_features: out.reused_features,
        evaluated_features: out.evaluated_features,
        selective_cache_hits: out.selective_cache_hits,
        blocked_feature_ids: out.blocked_feature_ids.clone(),
        geometry_stale: out.geometry_stale,
        cancelled: out.cancelled,
    })
}

/// Parses and validates a CSV design table completely off-live on isolated document clones with
/// strict RFC 4180 parsing, exact row-width enforcement, zero silent collisions/drops, TNP-aware
/// suppression cascades, real OCCT B-Rep / TNP / Sketch validation per row, and cooperative
/// cancellation (propagated into OCCT via [`hainbuch_kernel::ScopedOcctCancelGuard`]).
///
/// Builds `staged_doc` (and `staged_active_build` if the active configuration changes) **only**
/// when every table check and every configuration row passes and cancellation did not occur.
pub fn stage_design_table_csv_cancellable(
    doc: &PartDocument,
    live_solid: Option<&BrepSolid>,
    csv: &str,
    opts: &DesignTableValidationOptions,
    cancel: Option<&CancellationToken>,
) -> StagedDesignTableBatch {
    let t0 = Instant::now();
    let request_identity = DesignTableRequestIdentity::compute(doc, live_solid, csv, opts);
    let deflection_mm = canonical_deflection_mm(opts.deflection_mm);
    let is_cancelled = || cancel.is_some_and(CancellationToken::is_cancelled);
    let _occt_cancel_guard =
        cancel.map(|tok| hainbuch_kernel::ScopedOcctCancelGuard::bind(tok.kernel_flag()));

    let mut table_diagnostics: Vec<DesignTableDiagnostic> = Vec::new();
    let mut row_reports: Vec<DesignTableRowValidation> = Vec::new();
    let mut existing_conflicts: Vec<String> = Vec::new();
    let mut replaces_active_config = false;
    let mut staged_configs: Vec<PartConfiguration> = Vec::new();

    let make_final = |table_diagnostics: Vec<DesignTableDiagnostic>,
                      row_reports: Vec<DesignTableRowValidation>,
                      existing_conflicts: Vec<String>,
                      replaces_active_config: bool,
                      staged_configs: Vec<PartConfiguration>,
                      staged_doc: Option<PartDocument>,
                      staged_active_build: Option<RebuildOutput>,
                      parameters_mapped: usize,
                      all_valid: bool,
                      cancelled: bool| {
        let total_elapsed_ms = t0.elapsed().as_secs_f64() * 1000.0;
        let per_variant_avg_ms = if row_reports.is_empty() {
            0.0
        } else {
            total_elapsed_ms / row_reports.len() as f64
        };
        StagedDesignTableBatch {
            request_identity,
            table_diagnostics,
            row_reports,
            existing_conflicts,
            replaces_active_config,
            staged_configs,
            staged_doc,
            staged_active_build,
            parameters_mapped,
            all_valid,
            cancelled,
            total_elapsed_ms,
            per_variant_avg_ms,
        }
    };

    if is_cancelled() {
        table_diagnostics.push(DesignTableDiagnostic::error(
            None,
            None,
            None,
            DesignTableDiagnosticCode::Cancelled,
            "Design-Table-Validierung vor Start abgebrochen",
        ));
        return make_final(
            table_diagnostics,
            row_reports,
            existing_conflicts,
            false,
            staged_configs,
            None,
            None,
            0,
            false,
            true,
        );
    }

    let (delim, records) = match parse_csv_records(csv, opts.delimiter_policy) {
        Ok(res) => res,
        Err(diag) => {
            table_diagnostics.push(diag);
            return make_final(
                table_diagnostics,
                row_reports,
                existing_conflicts,
                false,
                staged_configs,
                None,
                None,
                0,
                false,
                false,
            );
        }
    };

    if records.is_empty() {
        table_diagnostics.push(DesignTableDiagnostic::error(
            None,
            None,
            None,
            DesignTableDiagnosticCode::EmptyCsv,
            "Konfigurationstabelle (CSV) ist leer",
        ));
        return make_final(
            table_diagnostics,
            row_reports,
            existing_conflicts,
            false,
            staged_configs,
            None,
            None,
            0,
            false,
            false,
        );
    }

    if records.len() < 2 {
        table_diagnostics.push(DesignTableDiagnostic::error(
            Some(records[0].start_line),
            None,
            None,
            DesignTableDiagnosticCode::MissingDataRows,
            "Konfigurationstabelle benoetigt mindestens eine Kopfzeile und eine Datenzeile",
        ));
        return make_final(
            table_diagnostics,
            row_reports,
            existing_conflicts,
            false,
            staged_configs,
            None,
            None,
            0,
            false,
            false,
        );
    }

    let header_rec = &records[0];
    let header_line = header_rec.start_line;
    let header_width = header_rec.cells.len();
    if header_width == 0 {
        table_diagnostics.push(DesignTableDiagnostic::error(
            Some(header_line),
            Some(1),
            None,
            DesignTableDiagnosticCode::EmptyCsv,
            "Ungueltige leere CSV-Kopfzeile",
        ));
        return make_final(
            table_diagnostics,
            row_reports,
            existing_conflicts,
            false,
            staged_configs,
            None,
            None,
            0,
            false,
            false,
        );
    }

    // Parse & strictly validate header columns (zero silent duplicates or unknown ignores!).
    let mut columns: Vec<ColumnKind> = Vec::with_capacity(header_width);
    let mut config_col_idx: Option<usize> = None;
    let mut first_material_col: Option<usize> = None;
    let mut seen_param_cols: HashMap<String, (usize, String)> = HashMap::new();
    let mut seen_suppress_cols: HashMap<FeatureId, (usize, String)> = HashMap::new();
    let mut mapped_param_names: HashSet<String> = HashSet::new();
    let first_header_trimmed = header_rec.cells[0].value.trim();

    for (idx, cell) in header_rec.cells.iter().enumerate() {
        let col_num = idx + 1;
        let col = cell.value.trim();
        let upper = col.to_ascii_uppercase();

        if idx == 0 {
            if is_config_name_header(col) {
                config_col_idx = Some(idx);
                columns.push(ColumnKind::ConfigName);
            } else {
                table_diagnostics.push(DesignTableDiagnostic::error(
                    Some(header_line),
                    Some(col_num),
                    None,
                    DesignTableDiagnosticCode::MissingConfigNameHeader,
                    format!(
                        "Zeile {header_line}, Spalte 1: Erste Spalte muss 'ConfigName' sein (gefunden: '{col}')"
                    ),
                ));
                columns.push(ColumnKind::Invalid);
            }
            continue;
        }

        if col.is_empty() {
            table_diagnostics.push(DesignTableDiagnostic::error(
                Some(header_line),
                Some(col_num),
                None,
                DesignTableDiagnosticCode::InvalidParameterHeader,
                format!("Zeile {header_line}, Spalte {col_num}: Leerer Spaltenname in Kopfzeile"),
            ));
            columns.push(ColumnKind::Invalid);
            continue;
        }

        if contains_disallowed_control_char(col) {
            table_diagnostics.push(DesignTableDiagnostic::error(
                Some(header_line),
                Some(col_num),
                None,
                DesignTableDiagnosticCode::InvalidParameterHeader,
                format!(
                    "Zeile {header_line}, Spalte {col_num}: Spaltenname '{col}' enthaelt unzulaessige Steuerzeichen"
                ),
            ));
            columns.push(ColumnKind::Invalid);
            continue;
        }

        if upper == "$MATERIAL" {
            if let Some(prev_col) = first_material_col {
                table_diagnostics.push(DesignTableDiagnostic::error(
                    Some(header_line),
                    Some(col_num),
                    None,
                    DesignTableDiagnosticCode::DuplicateMaterialColumn,
                    format!(
                        "Zeile {header_line}, Spalte {col_num}: Doppelte '$MATERIAL'-Spalte (bereits in Spalte {prev_col})"
                    ),
                ));
                columns.push(ColumnKind::Invalid);
            } else {
                first_material_col = Some(col_num);
                columns.push(ColumnKind::Material);
            }
            continue;
        }

        if upper.starts_with("$SUPPRESS:") {
            let target = col["$SUPPRESS:".len()..].trim();
            if target.is_empty() {
                table_diagnostics.push(DesignTableDiagnostic::error(
                    Some(header_line),
                    Some(col_num),
                    None,
                    DesignTableDiagnosticCode::MissingSuppressTarget,
                    format!(
                        "Zeile {header_line}, Spalte {col_num}: Spalte '{col}' enthaelt keinen Ziel-Featurenamen"
                    ),
                ));
                columns.push(ColumnKind::Invalid);
                continue;
            }

            let resolved_fid = if let Some(id_str) = target.strip_prefix('#') {
                match id_str.parse::<FeatureId>().ok().and_then(|id| doc.feature(id)) {
                    Some(feat) => Ok(feat.id),
                    None => Err((
                        DesignTableDiagnosticCode::MissingSuppressTarget,
                        format!(
                            "Zeile {header_line}, Spalte {col_num}: Feature-ID '{target}' fuer Spalte '{col}' nicht im Bauteil gefunden"
                        ),
                    )),
                }
            } else {
                let exact_matches: Vec<FeatureId> = doc
                    .features
                    .iter()
                    .filter(|f| f.name == target)
                    .map(|f| f.id)
                    .collect();
                if exact_matches.len() == 1 {
                    Ok(exact_matches[0])
                } else if exact_matches.len() > 1 {
                    Err((
                        DesignTableDiagnosticCode::AmbiguousSuppressTarget,
                        format!(
                            "Zeile {header_line}, Spalte {col_num}: Feature-Ziel '{target}' in '{col}' ist mehrdeutig ({} Treffer — bitte '$SUPPRESS:#<ID>' verwenden)",
                            exact_matches.len()
                        ),
                    ))
                } else {
                    let ci_matches: Vec<FeatureId> = doc
                        .features
                        .iter()
                        .filter(|f| f.name.eq_ignore_ascii_case(target))
                        .map(|f| f.id)
                        .collect();
                    if ci_matches.len() == 1 {
                        Ok(ci_matches[0])
                    } else if ci_matches.len() > 1 {
                        Err((
                            DesignTableDiagnosticCode::AmbiguousSuppressTarget,
                            format!(
                                "Zeile {header_line}, Spalte {col_num}: Feature-Ziel '{target}' in '{col}' ist mehrdeutig ({} Treffer — bitte '$SUPPRESS:#<ID>' verwenden)",
                                ci_matches.len()
                            ),
                        ))
                    } else {
                        Err((
                            DesignTableDiagnosticCode::MissingSuppressTarget,
                            format!(
                                "Zeile {header_line}, Spalte {col_num}: Feature '{target}' fuer Spalte '{col}' im Bauteil nicht gefunden"
                            ),
                        ))
                    }
                }
            };

            match resolved_fid {
                Ok(fid) => {
                    if let Some((prev_col, prev_hdr)) = seen_suppress_cols.get(&fid) {
                        table_diagnostics.push(DesignTableDiagnostic::error(
                            Some(header_line),
                            Some(col_num),
                            None,
                            DesignTableDiagnosticCode::DuplicateSuppressColumn,
                            format!(
                                "Zeile {header_line}, Spalte {col_num}: Doppelte '$SUPPRESS'-Spalte '{col}' fuer Feature #{fid} (kollidiert mit Spalte {prev_col} '{prev_hdr}')"
                            ),
                        ));
                        columns.push(ColumnKind::Invalid);
                    } else {
                        seen_suppress_cols.insert(fid, (col_num, col.to_string()));
                        columns.push(ColumnKind::Suppress(fid));
                    }
                }
                Err((code, msg)) => {
                    table_diagnostics.push(DesignTableDiagnostic::error(
                        Some(header_line),
                        Some(col_num),
                        None,
                        code,
                        msg,
                    ));
                    columns.push(ColumnKind::Invalid);
                }
            }
            continue;
        }

        if col.starts_with('$') {
            table_diagnostics.push(DesignTableDiagnostic::error(
                Some(header_line),
                Some(col_num),
                None,
                DesignTableDiagnosticCode::UnknownSystemColumn,
                format!(
                    "Zeile {header_line}, Spalte {col_num}: Unbekannte Systemspalte '{col}' nicht zulaessig"
                ),
            ));
            columns.push(ColumnKind::Invalid);
            continue;
        }

        // Reject duplicate ConfigName column unless an explicit document parameter has that name.
        if col.eq_ignore_ascii_case(first_header_trimmed)
            && !doc
                .parameters
                .iter()
                .any(|p| p.name.eq_ignore_ascii_case(col))
        {
            table_diagnostics.push(DesignTableDiagnostic::error(
                Some(header_line),
                Some(col_num),
                None,
                DesignTableDiagnosticCode::DuplicateHeader,
                format!(
                    "Zeile {header_line}, Spalte {col_num}: Doppelte Konfigurationsnamen-Spalte '{col}' (bereits in Spalte 1)"
                ),
            ));
            columns.push(ColumnKind::Invalid);
            continue;
        }

        // Parameter column: resolve canonical name against doc.parameters (exact first, then CI).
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

        if !is_valid_param_name(&canonical_name) {
            table_diagnostics.push(DesignTableDiagnostic::error(
                Some(header_line),
                Some(col_num),
                None,
                DesignTableDiagnosticCode::InvalidParameterHeader,
                format!(
                    "Zeile {header_line}, Spalte {col_num}: Ungueltiger Parameter-Spaltenname '{col}'"
                ),
            ));
            columns.push(ColumnKind::Invalid);
            continue;
        }

        let canonical_lower = canonical_name.to_ascii_lowercase();
        if let Some((prev_col, prev_raw)) = seen_param_cols.get(&canonical_lower) {
            table_diagnostics.push(DesignTableDiagnostic::error(
                Some(header_line),
                Some(col_num),
                None,
                DesignTableDiagnosticCode::DuplicateHeader,
                format!(
                    "Zeile {header_line}, Spalte {col_num}: Doppelte Parameterspalte '{col}' (kollidiert mit Spalte {prev_col} '{prev_raw}' -> '{canonical_name}')"
                ),
            ));
            columns.push(ColumnKind::Invalid);
            continue;
        }

        seen_param_cols.insert(canonical_lower, (col_num, col.to_string()));
        mapped_param_names.insert(canonical_name.clone());
        columns.push(ColumnKind::Parameter(canonical_name));
    }

    let parameters_mapped = mapped_param_names.len();

    let base_params: &[GlobalParameter] =
        if doc.config_baseline_captured || !doc.config_baseline_parameters.is_empty() {
            &doc.config_baseline_parameters
        } else {
            &doc.parameters
        };
    let (_, baseline_param_errs) = resolve_parameters(base_params);
    let baseline_broken_names: HashSet<String> =
        baseline_param_errs.into_iter().map(|(n, _)| n).collect();

    let mut seen_row_names: HashMap<String, (usize, String)> = HashMap::new();
    let mut existing_conflict_set: HashSet<String> = HashSet::new();
    let mut batch_cache = RebuildCache::default();
    let mut cancelled = false;
    let header_has_errors = !table_diagnostics.is_empty();

    for rec in &records[1..] {
        if is_cancelled() {
            cancelled = true;
            table_diagnostics.push(DesignTableDiagnostic::error(
                Some(rec.start_line),
                None,
                None,
                DesignTableDiagnosticCode::Cancelled,
                format!(
                    "Design-Table-Validierung vor Zeile {} abgebrochen",
                    rec.start_line
                ),
            ));
            break;
        }

        let row_t0 = Instant::now();
        let row_num = rec.start_line;
        let mut row_errors: Vec<String> = Vec::new();
        let mut row_warnings: Vec<String> = Vec::new();

        let config_name = config_col_idx
            .and_then(|idx| rec.cells.get(idx))
            .map(|c| c.value.clone())
            .unwrap_or_default();

        // Exact row-width enforcement (zero silent truncation or padding!).
        if rec.cells.len() != header_width {
            let msg = format!(
                "Zeile {row_num}: Spaltenanzahl stimmt nicht mit Kopfzeile ueberein (erwartet {header_width}, gefunden {})",
                rec.cells.len()
            );
            table_diagnostics.push(DesignTableDiagnostic::error(
                Some(row_num),
                None,
                if config_name.trim().is_empty() {
                    None
                } else {
                    Some(config_name.clone())
                },
                DesignTableDiagnosticCode::RowWidthMismatch,
                msg.clone(),
            ));
            row_errors.push(msg);
        }

        if config_col_idx.is_some() {
            if config_name.trim().is_empty() {
                let msg = format!("Zeile {row_num}, Spalte 1: Leerer Konfigurationsname");
                table_diagnostics.push(DesignTableDiagnostic::error(
                    Some(row_num),
                    Some(1),
                    None,
                    DesignTableDiagnosticCode::EmptyConfigName,
                    msg.clone(),
                ));
                row_errors.push(msg);
            } else if contains_disallowed_control_char(&config_name) {
                let msg = format!(
                    "Zeile {row_num}, Spalte 1: Konfigurationsname enthaelt unzulaessige Steuerzeichen"
                );
                table_diagnostics.push(DesignTableDiagnostic::error(
                    Some(row_num),
                    Some(1),
                    Some(config_name.clone()),
                    DesignTableDiagnosticCode::InvalidConfigName,
                    msg.clone(),
                ));
                row_errors.push(msg);
            }
        }

        let canonical_row_key = config_name.trim().to_ascii_lowercase();
        if !canonical_row_key.is_empty() {
            if let Some((first_row, first_name)) = seen_row_names.get(&canonical_row_key) {
                let msg = format!(
                    "Zeile {row_num}: Doppelter Konfigurationsname '{config_name}' kollidiert mit Zeile {first_row} ('{first_name}')"
                );
                table_diagnostics.push(DesignTableDiagnostic::error(
                    Some(row_num),
                    Some(1),
                    Some(config_name.clone()),
                    DesignTableDiagnosticCode::DuplicateConfigRow,
                    msg.clone(),
                ));
                row_errors.push(msg);
            } else {
                seen_row_names.insert(canonical_row_key.clone(), (row_num, config_name.clone()));
            }
        }

        // Check conflict with existing configurations in `doc`.
        let exact_existing =
            !config_name.is_empty() && doc.configurations.iter().any(|c| c.name == config_name);
        if !exact_existing && !canonical_row_key.is_empty() {
            if let Some(near_dup) = doc
                .configurations
                .iter()
                .find(|c| c.name.trim().eq_ignore_ascii_case(config_name.trim()))
            {
                let msg = format!(
                    "Zeile {row_num}: Konfigurationsname '{config_name}' kollidiert (Gross-/Kleinschreibung/Leerzeichen) mit bestehender Konfiguration '{}'",
                    near_dup.name
                );
                table_diagnostics.push(DesignTableDiagnostic::error(
                    Some(row_num),
                    Some(1),
                    Some(config_name.clone()),
                    DesignTableDiagnosticCode::DuplicateConfigRow,
                    msg.clone(),
                ));
                row_errors.push(msg);
            }
        }

        let replaces_existing = exact_existing;
        let mut replaces_active =
            replaces_existing && doc.active_configuration.as_deref() == Some(config_name.as_str());

        if replaces_existing {
            if existing_conflict_set.insert(config_name.clone()) {
                existing_conflicts.push(config_name.clone());
            }
            match opts.replace_policy {
                DesignTableReplacePolicy::RejectExisting => {
                    let msg = format!(
                        "Zeile {row_num} ('{config_name}'): Konfiguration existiert bereits (Richtlinie RejectExisting)"
                    );
                    table_diagnostics.push(DesignTableDiagnostic::error(
                        Some(row_num),
                        Some(1),
                        Some(config_name.clone()),
                        DesignTableDiagnosticCode::ExistingConfigRejected,
                        msg.clone(),
                    ));
                    row_errors.push(msg);
                }
                DesignTableReplacePolicy::AppendNewOnly => {
                    let msg = format!(
                        "Zeile {row_num} ('{config_name}'): Bestehende Konfiguration wird bei AppendNewOnly unveraendert belassen"
                    );
                    table_diagnostics.push(DesignTableDiagnostic::warning(
                        Some(row_num),
                        Some(1),
                        Some(config_name.clone()),
                        DesignTableDiagnosticCode::ExistingConfigSkipped,
                        msg.clone(),
                    ));
                    row_warnings.push(msg);
                    replaces_active = false;
                }
                DesignTableReplacePolicy::RequireExplicitConfirmation
                | DesignTableReplacePolicy::ReplaceExisting => {
                    if replaces_active {
                        replaces_active_config = true;
                    }
                }
            }
        }

        let mut parameter_overrides: HashMap<String, String> = HashMap::new();
        let mut material_override: Option<MaterialKind> = None;
        let mut suppressed_features: Vec<FeatureId> = Vec::new();

        if rec.cells.len() == header_width {
            for (col_idx, kind) in columns.iter().enumerate() {
                let col_num = col_idx + 1;
                let Some(parsed_cell) = rec.cells.get(col_idx) else {
                    continue;
                };
                if contains_disallowed_control_char(&parsed_cell.value) {
                    let msg = format!(
                        "Zeile {row_num}, Spalte {col_num} ('{config_name}'): Zelle enthaelt unzulaessige Steuerzeichen"
                    );
                    table_diagnostics.push(DesignTableDiagnostic::error(
                        Some(row_num),
                        Some(col_num),
                        Some(config_name.clone()),
                        DesignTableDiagnosticCode::InvalidExpression,
                        msg.clone(),
                    ));
                    row_errors.push(msg);
                    continue;
                }

                match kind {
                    ColumnKind::ConfigName | ColumnKind::Invalid => {}
                    ColumnKind::Parameter(pname) => {
                        let cell_trimmed = parsed_cell.value.trim();
                        if !cell_trimmed.is_empty() {
                            match normalize_numeric_expr_for_locale(
                                cell_trimmed,
                                delim,
                                opts.decimal_locale,
                            ) {
                                Ok(norm_expr) => {
                                    parameter_overrides.insert(pname.clone(), norm_expr);
                                }
                                Err(locale_err) => {
                                    let msg = format!(
                                        "Zeile {row_num}, Spalte {col_num} ('{config_name}', Parameter '{pname}'): {locale_err}"
                                    );
                                    table_diagnostics.push(DesignTableDiagnostic::error(
                                        Some(row_num),
                                        Some(col_num),
                                        Some(config_name.clone()),
                                        DesignTableDiagnosticCode::LocaleDecimalComma,
                                        msg.clone(),
                                    ));
                                    row_errors.push(msg);
                                }
                            }
                        }
                    }
                    ColumnKind::Material => {
                        let cell_trimmed = parsed_cell.value.trim();
                        if !cell_trimmed.is_empty() {
                            if let Some(mat) = MaterialKind::from_str_alias(cell_trimmed) {
                                material_override = Some(mat);
                            } else {
                                let msg = format!(
                                    "Zeile {row_num}, Spalte {col_num} ('{config_name}'): Unbekanntes Material '{cell_trimmed}'"
                                );
                                table_diagnostics.push(DesignTableDiagnostic::error(
                                    Some(row_num),
                                    Some(col_num),
                                    Some(config_name.clone()),
                                    DesignTableDiagnosticCode::UnknownMaterial,
                                    msg.clone(),
                                ));
                                row_errors.push(msg);
                            }
                        }
                    }
                    ColumnKind::Suppress(fid) => match parse_suppress_cell(&parsed_cell.value) {
                        Some(true) => {
                            if !suppressed_features.contains(fid) {
                                suppressed_features.push(*fid);
                            }
                        }
                        Some(false) => {}
                        None => {
                            let msg = format!(
                                "Zeile {row_num}, Spalte {col_num} ('{config_name}'): Ungueltiger Unterdrueckungswert '{}' (erwartet S/U oder 1/0)",
                                parsed_cell.value.trim()
                            );
                            table_diagnostics.push(DesignTableDiagnostic::error(
                                Some(row_num),
                                Some(col_num),
                                Some(config_name.clone()),
                                DesignTableDiagnosticCode::InvalidSuppressValue,
                                msg.clone(),
                            ));
                            row_errors.push(msg);
                        }
                    },
                }
            }
        }

        // Compute TNP-aware effective suppression cascade (exact parity with document/mod.rs:1827).
        let effective_suppressed = compute_effective_suppressed_with_tnp(doc, &suppressed_features);
        let eff_suppressed_set: HashSet<FeatureId> = effective_suppressed.iter().copied().collect();

        // Validate parameter expressions, downstream parameters, and active parameter bindings.
        if row_errors.is_empty() {
            let mut test_params: Vec<GlobalParameter> = base_params.to_vec();
            for (pname, pexpr) in &parameter_overrides {
                if let Some(existing) = test_params.iter_mut().find(|p| p.name == *pname) {
                    existing.expr = pexpr.clone();
                } else {
                    test_params.push(GlobalParameter::new(pname, pexpr));
                }
            }
            let (resolved, param_errs) = resolve_parameters(&test_params);
            for (bad_name, err) in param_errs {
                if parameter_overrides.contains_key(&bad_name)
                    || !baseline_broken_names.contains(&bad_name)
                {
                    let msg = format!(
                        "Zeile {row_num} ('{config_name}'): Ungueltiger Ausdruck oder Folge-Parameterfehler fuer '{bad_name}': {err}"
                    );
                    table_diagnostics.push(DesignTableDiagnostic::error(
                        Some(row_num),
                        None,
                        Some(config_name.clone()),
                        DesignTableDiagnosticCode::InvalidExpression,
                        msg.clone(),
                    ));
                    row_errors.push(msg);
                }
            }

            if row_errors.is_empty() {
                for b in &doc.parameter_bindings {
                    if eff_suppressed_set.contains(&b.feature_id) {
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
                                let msg = format!(
                                    "Zeile {row_num} ('{config_name}'): Parameterbindung '{}' ({}) ergibt ungueltigen Wert {val:.4} <= 0",
                                    b.field, b.expr
                                );
                                table_diagnostics.push(DesignTableDiagnostic::error(
                                    Some(row_num),
                                    None,
                                    Some(config_name.clone()),
                                    DesignTableDiagnosticCode::InvalidParameterBinding,
                                    msg.clone(),
                                ));
                                row_errors.push(msg);
                            }
                        }
                        Ok(val) => {
                            let msg = format!(
                                "Zeile {row_num} ('{config_name}'): Parameterbindung '{}' ({}) ergibt nicht-endlichen Wert ({val})",
                                b.field, b.expr
                            );
                            table_diagnostics.push(DesignTableDiagnostic::error(
                                Some(row_num),
                                None,
                                Some(config_name.clone()),
                                DesignTableDiagnosticCode::InvalidParameterBinding,
                                msg.clone(),
                            ));
                            row_errors.push(msg);
                        }
                        Err(e) => {
                            let msg = format!(
                                "Zeile {row_num} ('{config_name}'): Parameterbindung '{}' ({}) fehlgeschlagen: {e}",
                                b.field, b.expr
                            );
                            table_diagnostics.push(DesignTableDiagnostic::error(
                                Some(row_num),
                                None,
                                Some(config_name.clone()),
                                DesignTableDiagnosticCode::InvalidParameterBinding,
                                msg.clone(),
                            ));
                            row_errors.push(msg);
                        }
                    }
                }
            }
        }

        let candidate_cfg = PartConfiguration {
            name: config_name.clone(),
            suppressed_features,
            parameter_overrides,
            material_override,
        };

        let mut volume_mm3: Option<f64> = None;
        let mut mass_grams: Option<f64> = None;
        let mut brep_sha256: Option<String> = None;

        // Real off-live OCCT B-Rep / TNP / Sketch / Finite-Field verification per variant row.
        if opts.validate_brep && row_errors.is_empty() && !header_has_errors {
            if is_cancelled() {
                cancelled = true;
                table_diagnostics.push(DesignTableDiagnostic::error(
                    Some(row_num),
                    None,
                    Some(config_name.clone()),
                    DesignTableDiagnosticCode::Cancelled,
                    format!(
                        "Design-Table-Validierung vor B-Rep-Pruefung von Zeile {row_num} ('{config_name}') abgebrochen"
                    ),
                ));
                break;
            }

            let mut variant_doc = doc.clone();
            if let Some(existing) = variant_doc
                .configurations
                .iter_mut()
                .find(|c| c.name == candidate_cfg.name)
            {
                *existing = candidate_cfg.clone();
            } else {
                variant_doc.configurations.push(candidate_cfg.clone());
            }
            let activated = variant_doc.activate_configuration(&candidate_cfg.name);
            if !activated {
                let msg = format!(
                    "Zeile {row_num} ('{config_name}'): Gestagedte Aktivierung fehlgeschlagen"
                );
                table_diagnostics.push(DesignTableDiagnostic::error(
                    Some(row_num),
                    None,
                    Some(config_name.clone()),
                    DesignTableDiagnosticCode::BrepRebuildError,
                    msg.clone(),
                ));
                row_errors.push(msg);
            } else {
                let build = variant_doc.rebuild_incremental_cancellable(
                    &mut batch_cache,
                    deflection_mm,
                    cancel,
                );
                if build.cancelled || is_cancelled() {
                    batch_cache.clear();
                    cancelled = true;
                    table_diagnostics.push(DesignTableDiagnostic::error(
                        Some(row_num),
                        None,
                        Some(config_name.clone()),
                        DesignTableDiagnosticCode::Cancelled,
                        format!(
                            "Design-Table-Validierung waehrend B-Rep-Rebuild von Zeile {row_num} ('{config_name}') abgebrochen"
                        ),
                    ));
                    break;
                }

                let summary = validate_staged_rebuild_output(&variant_doc, &build);
                if !summary.errors.is_empty() {
                    batch_cache.clear();
                }
                volume_mm3 = summary.volume_mm3;
                mass_grams = summary.mass_grams;
                brep_sha256 = summary.brep_sha256;
                row_warnings.extend(summary.warnings);
                for (code, err_msg) in summary.errors {
                    let full_msg = format!("Zeile {row_num} ('{config_name}'): {err_msg}");
                    table_diagnostics.push(DesignTableDiagnostic::error(
                        Some(row_num),
                        None,
                        Some(config_name.clone()),
                        code,
                        full_msg.clone(),
                    ));
                    row_errors.push(full_msg);
                }
            }
        }

        let row_valid = row_errors.is_empty();
        if row_valid {
            staged_configs.push(candidate_cfg);
        }

        row_reports.push(DesignTableRowValidation {
            row_number: row_num,
            config_name,
            replaces_existing,
            replaces_active,
            valid: row_valid,
            volume_mm3,
            mass_grams,
            brep_sha256,
            effective_suppressed,
            errors: row_errors,
            warnings: row_warnings,
            elapsed_ms: row_t0.elapsed().as_secs_f64() * 1000.0,
        });
    }

    let has_table_errors = table_diagnostics
        .iter()
        .any(|d| d.severity == DesignTableDiagnosticSeverity::Error);
    let all_rows_valid = !row_reports.is_empty() && row_reports.iter().all(|r| r.valid);
    let mut all_valid = !cancelled && !has_table_errors && all_rows_valid;

    let mut staged_doc: Option<PartDocument> = None;
    let mut staged_active_build: Option<RebuildOutput> = None;

    if all_valid {
        let mut candidate_doc = doc.clone();
        for cfg in &staged_configs {
            if let Some(existing) = candidate_doc
                .configurations
                .iter_mut()
                .find(|c| c.name == cfg.name)
            {
                if opts.replace_policy != DesignTableReplacePolicy::AppendNewOnly {
                    *existing = cfg.clone();
                }
            } else {
                candidate_doc.configurations.push(cfg.clone());
            }
        }

        if let Err(e) = candidate_doc.validate_finite_fields() {
            table_diagnostics.push(DesignTableDiagnostic::error(
                None,
                None,
                None,
                DesignTableDiagnosticCode::NonFiniteDocument,
                format!("Gestagedtes Dokument enthaelt nicht-finite Werte: {e}"),
            ));
            all_valid = false;
        } else if replaces_active_config {
            if let Some(active_name) = candidate_doc.active_configuration.clone() {
                if !candidate_doc.activate_configuration(&active_name) {
                    table_diagnostics.push(DesignTableDiagnostic::error(
                        None,
                        None,
                        Some(active_name.clone()),
                        DesignTableDiagnosticCode::BrepRebuildError,
                        format!(
                            "Ersetzte aktive Konfiguration '{active_name}' konnte im gestagedten Dokument nicht erneut aktiviert werden"
                        ),
                    ));
                    all_valid = false;
                } else if active_geometry_state_changed(doc, &candidate_doc) {
                    if is_cancelled() {
                        cancelled = true;
                        all_valid = false;
                        table_diagnostics.push(DesignTableDiagnostic::error(
                            None,
                            None,
                            Some(active_name),
                            DesignTableDiagnosticCode::Cancelled,
                            "Design-Table-Validierung vor Rebuild der aktiven Konfiguration abgebrochen",
                        ));
                    } else {
                        let active_build = candidate_doc.rebuild_incremental_cancellable(
                            &mut batch_cache,
                            deflection_mm,
                            cancel,
                        );
                        if active_build.cancelled || is_cancelled() {
                            cancelled = true;
                            all_valid = false;
                            table_diagnostics.push(DesignTableDiagnostic::error(
                                None,
                                None,
                                Some(active_name),
                                DesignTableDiagnosticCode::Cancelled,
                                "Design-Table-Validierung waehrend Rebuild der aktiven Konfiguration abgebrochen",
                            ));
                        } else {
                            let summary =
                                validate_staged_rebuild_output(&candidate_doc, &active_build);
                            if summary.errors.is_empty() {
                                staged_doc = Some(candidate_doc);
                                staged_active_build = Some(active_build);
                            } else {
                                for (code, err_msg) in summary.errors {
                                    table_diagnostics.push(DesignTableDiagnostic::error(
                                        None,
                                        None,
                                        Some(active_name.clone()),
                                        code,
                                        format!(
                                            "Aktive Konfiguration '{active_name}' nach Uebernahme fehlerhaft: {err_msg}"
                                        ),
                                    ));
                                }
                                all_valid = false;
                            }
                        }
                    }
                } else {
                    staged_doc = Some(candidate_doc);
                }
            } else {
                staged_doc = Some(candidate_doc);
            }
        } else {
            staged_doc = Some(candidate_doc);
        }
    }

    make_final(
        table_diagnostics,
        row_reports,
        existing_conflicts,
        replaces_active_config,
        staged_configs,
        staged_doc,
        staged_active_build,
        parameters_mapped,
        all_valid,
        cancelled,
    )
}

/// Applies an already-validated [`StagedDesignTableBatch`] to `(doc, live_solid)` fail-closed.
///
/// Rejects if the batch was cancelled, is invalid, has drifted from live `(doc, live_solid)`, or
/// would overwrite existing configurations without explicit confirmation under
/// [`DesignTableReplacePolicy::RequireExplicitConfirmation`].
///
/// Returns `(new_doc, rebuilt_if_active_changed, doc_changed)`.
pub fn apply_staged_design_table_batch(
    doc: &PartDocument,
    live_solid: Option<&BrepSolid>,
    batch: &StagedDesignTableBatch,
    confirm_replace: bool,
) -> Result<(PartDocument, Option<RebuildOutput>, bool), String> {
    if batch.cancelled {
        return Err(
            "Design-Table-Validierung wurde abgebrochen — Uebernahme verweigert.".to_string(),
        );
    }
    if !batch.all_valid {
        let first_err = batch
            .table_diagnostics
            .iter()
            .find(|d| d.severity == DesignTableDiagnosticSeverity::Error)
            .map(|d| d.message_de.clone())
            .or_else(|| {
                batch
                    .row_reports
                    .iter()
                    .find_map(|r| r.errors.first().cloned())
            })
            .unwrap_or_else(|| "Design-Table-Validierung fehlgeschlagen".to_string());
        return Err(format!("Ungueltige Konfigurationstabelle: {first_err}"));
    }

    let drift_reasons = batch.request_identity.live_diff_reasons_de(doc, live_solid);
    if !drift_reasons.is_empty() {
        return Err(format!(
            "Vorschau ist veraltet (Live-Dokument geaendert): {}",
            drift_reasons.join("; ")
        ));
    }

    if !batch.existing_conflicts.is_empty() {
        match batch.request_identity.replace_policy {
            DesignTableReplacePolicy::RejectExisting => {
                return Err(format!(
                    "Bestehende Konfiguration(en) ({}) duerfen laut Richtlinie RejectExisting nicht ueberschrieben werden",
                    batch.existing_conflicts.join(", ")
                ));
            }
            DesignTableReplacePolicy::RequireExplicitConfirmation if !confirm_replace => {
                return Err(format!(
                    "Bestehende Konfiguration(en) ({}) wuerden ersetzt — bitte Ersetzen explizit bestaetigen",
                    batch.existing_conflicts.join(", ")
                ));
            }
            DesignTableReplacePolicy::RequireExplicitConfirmation
            | DesignTableReplacePolicy::ReplaceExisting
            | DesignTableReplacePolicy::AppendNewOnly => {}
        }
    }

    let Some(ref staged_doc) = batch.staged_doc else {
        return Err(
            "Kein vollstaendig validiertes Dokument im StagedDesignTableBatch vorhanden"
                .to_string(),
        );
    };

    staged_doc
        .validate_finite_fields()
        .map_err(|e| format!("Gestagedtes Dokument enthaelt ungueltige Werte: {e}"))?;

    let doc_changed = doc_configuration_state_changed(doc, staged_doc);
    if !doc_changed {
        return Ok((doc.clone(), None, false));
    }

    let active_build = match batch.staged_active_build.as_ref() {
        Some(build) => Some(clone_rebuild_output(build)?),
        None => None,
    };

    Ok((staged_doc.clone(), active_build, true))
}

/// Stages activating configuration `cname` on an isolated clone of `doc`, runs a real OCCT B-Rep
/// rebuild, and verifies zero rebuild/TNP/sketch/finite-field errors **before** any live state is
/// mutated.
pub fn stage_configuration_activation_off_live(
    doc: &PartDocument,
    cname: &str,
    deflection_mm: f64,
) -> Result<StagedConfigActivation, String> {
    let t0 = Instant::now();
    if !doc.configurations.iter().any(|c| c.name == cname) {
        return Err(format!("Konfiguration '{cname}' nicht gefunden"));
    }

    let mut staged_doc = doc.clone();
    if !staged_doc.activate_configuration(cname) {
        return Err(format!(
            "Konfiguration '{cname}' konnte nicht aktiviert werden"
        ));
    }

    let geometry_changed = active_geometry_state_changed(doc, &staged_doc);
    let changed = doc.active_configuration != staged_doc.active_configuration || geometry_changed;

    staged_doc.validate_finite_fields().map_err(|e| {
        format!("Aktivierung von Konfiguration '{cname}' blockiert (nicht-finite Werte): {e}")
    })?;

    let defl = canonical_deflection_mm(deflection_mm);
    let build = staged_doc.rebuild(defl);
    let summary = validate_staged_rebuild_output(&staged_doc, &build);
    if !summary.errors.is_empty() {
        let joined = summary
            .errors
            .iter()
            .map(|(_, msg)| msg.as_str())
            .collect::<Vec<_>>()
            .join("; ");
        return Err(format!(
            "Aktivierung von Konfiguration '{cname}' fehlgeschlagen (Live-Dokument unveraendert): {joined}"
        ));
    }

    Ok(StagedConfigActivation {
        config_name: cname.to_string(),
        staged_doc,
        build,
        changed,
        geometry_changed,
        elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
    })
}

/// Imports a CSV Design Table into `doc.configurations` (creating or updating entries by name)
/// using strict RFC 4180 parsing, exact row widths, duplicate/unknown rejection, TNP-aware
/// suppression cascades, and staged B-Rep verification.
///
/// All-or-nothing: on any error `doc` is left 100% untouched.
pub fn import_configurations_csv(
    doc: &mut PartDocument,
    csv: &str,
) -> Result<DesignTableImportReport, String> {
    let opts = DesignTableValidationOptions {
        delimiter_policy: DesignTableDelimiterPolicy::Auto,
        decimal_locale: DesignTableDecimalLocale::DotOnly,
        replace_policy: DesignTableReplacePolicy::ReplaceExisting,
        deflection_mm: DEFAULT_DESIGN_TABLE_DEFLECTION_MM,
        validate_brep: !doc.features.is_empty(),
    };
    let batch = stage_design_table_csv_cancellable(doc, None, csv, &opts, None);
    let (new_doc, _, _) = apply_staged_design_table_batch(doc, None, &batch, true)?;

    let mut warnings: Vec<String> = batch
        .table_diagnostics
        .iter()
        .filter(|d| d.severity == DesignTableDiagnosticSeverity::Warning)
        .map(|d| d.message_de.clone())
        .collect();
    for row in &batch.row_reports {
        warnings.extend(row.warnings.iter().cloned());
    }

    let configs_imported = batch.staged_configs.len();
    let parameters_mapped = batch.parameters_mapped;
    *doc = new_doc;

    Ok(DesignTableImportReport {
        configs_imported,
        parameters_mapped,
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

    #[test]
    fn staged_batch_and_activation_are_send() {
        fn assert_send<T: Send>() {}
        assert_send::<StagedDesignTableBatch>();
        assert_send::<StagedConfigActivation>();
        assert_send::<DesignTableRequestIdentity>();
    }
}
