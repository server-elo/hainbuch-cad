//! Unit System (`MMGS` / `IPS Inch`) and Bilingual UI Localization (`DE` / `EN`)
//! for Hainbuch CAD Desktop - supporting bidirectional mm <-> Inch numeric input & display
//! and full UI localization across Ribbon, Status Bar, FeatureManager, PropertyManager,
//! Manager Tabs, Heads-Up Toolbar, and Task Pane.

use std::ops::RangeInclusive;
use std::sync::atomic::{AtomicU8, Ordering};

// Authoritative version metadata is defined strictly once in `crate::startup`
// and re-exported here so Ribbon, About dialog, and UI modules never duplicate literals.
#[allow(unused_imports)]
pub use crate::startup::{
    display_version_about_subtitle, display_version_about_title, display_version_badge,
    display_version_badge_compact, APP_CANDIDATE_VERSION as UI_CANDIDATE_VERSION,
    APP_CARGO_VERSION as UI_CARGO_VERSION, APP_CYCLE_TAG as UI_CYCLE_TAG,
};

fn is_ident_boundary_char(ch: char) -> bool {
    ch.is_ascii_alphanumeric() || ch == '_'
}

/// Case-insensitive ASCII phrase replacement that preserves UTF-8 non-ASCII characters,
/// filenames, paths, numbers, and error codes verbatim.
fn replace_ascii_phrase_ci(
    input: &str,
    needle: &str,
    replacement: &str,
    check_bounds: bool,
) -> String {
    if needle.is_empty() || input.len() < needle.len() {
        return input.to_string();
    }
    let lower_input = input.to_ascii_lowercase();
    let lower_needle = needle.to_ascii_lowercase();
    let mut out = String::with_capacity(input.len() + 16);
    let mut cursor = 0usize;

    while let Some(rel) = lower_input[cursor..].find(&lower_needle) {
        let start = cursor + rel;
        let end = start + lower_needle.len();
        let boundary_ok = if check_bounds {
            let prev_ok = input[..start]
                .chars()
                .next_back()
                .map(|c| !is_ident_boundary_char(c) && c != '/' && c != '\\')
                .unwrap_or(true);
            let next_ok = input[end..]
                .chars()
                .next()
                .map(|c| !is_ident_boundary_char(c))
                .unwrap_or(true);
            prev_ok && next_ok
        } else {
            true
        };
        if boundary_ok {
            out.push_str(&input[cursor..start]);
            out.push_str(replacement);
            cursor = end;
        } else {
            out.push_str(&input[cursor..end]);
            cursor = end;
        }
    }
    out.push_str(&input[cursor..]);
    out
}

/// Translates serde_json's `"at line <N> column <M>"` location suffix into
/// `"in Zeile <N>, Spalte <M>"` while keeping exact line/column numbers intact.
fn localize_line_column_suffix_de(input: &str) -> String {
    let lower = input.to_ascii_lowercase();
    let Some(rel) = lower.find("at line ") else {
        return input.to_string();
    };
    let after_line = rel + "at line ".len();
    let line_digits_len = input[after_line..]
        .bytes()
        .take_while(|b| b.is_ascii_digit())
        .count();
    if line_digits_len == 0 {
        return input.to_string();
    }
    let line_num = &input[after_line..after_line + line_digits_len];
    let after_num = after_line + line_digits_len;
    let rest_lower = &lower[after_num..];
    if let Some(after_col_rel) = rest_lower.strip_prefix(" column ") {
        let col_start = after_num + " column ".len();
        let col_digits_len = after_col_rel
            .bytes()
            .take_while(|b| b.is_ascii_digit())
            .count();
        if col_digits_len > 0 {
            let col_num = &input[col_start..col_start + col_digits_len];
            let tail = &input[col_start + col_digits_len..];
            return format!(
                "{}in Zeile {line_num}, Spalte {col_num}{}",
                &input[..rel],
                localize_line_column_suffix_de(tail)
            );
        }
    }
    format!(
        "{}in Zeile {line_num}{}",
        &input[..rel],
        localize_line_column_suffix_de(&input[after_num..])
    )
}

/// Translates common raw English Rust I/O, `serde_json`, `zip`, STEP/IGES/BREP/STL, OCCT, and FEM
/// error phrases cleanly into idiomatic German with proper umlauts while preserving filenames,
/// file paths, numbers, and OS/error codes verbatim.
pub fn localize_error_message_de(raw: &str) -> String {
    let trimmed = raw.trim();
    if trimmed.is_empty() {
        return String::new();
    }

    // Ordered from most specific phrases to general fallback clauses so compound English
    // diagnostics translate cleanly without truncating paths, numbers, or error codes.
    const PHRASE_MAP: &[(&str, &str, bool)] = &[
        // --- CAD Import / Export / Kernel / FEM ---
        ("Failed to import STEP", "STEP-Import fehlgeschlagen", true),
        ("STEP import failed", "STEP-Import fehlgeschlagen", true),
        ("Failed to import IGES", "IGES-Import fehlgeschlagen", true),
        ("IGES import failed", "IGES-Import fehlgeschlagen", true),
        ("Failed to import BREP", "BREP-Import fehlgeschlagen", true),
        ("BREP import failed", "BREP-Import fehlgeschlagen", true),
        ("Failed to import STL", "STL-Import fehlgeschlagen", true),
        ("STL import failed", "STL-Import fehlgeschlagen", true),
        ("Failed to export STEP", "STEP-Export fehlgeschlagen", true),
        ("STEP export failed", "STEP-Export fehlgeschlagen", true),
        ("Failed to export IGES", "IGES-Export fehlgeschlagen", true),
        ("IGES export failed", "IGES-Export fehlgeschlagen", true),
        ("Failed to export BREP", "BREP-Export fehlgeschlagen", true),
        ("BREP export failed", "BREP-Export fehlgeschlagen", true),
        ("Failed to export STL", "STL-Export fehlgeschlagen", true),
        ("STL export failed", "STL-Export fehlgeschlagen", true),
        (
            "Failed to parse STEP",
            "STEP-Datei konnte nicht gelesen werden",
            true,
        ),
        (
            "Failed to parse IGES",
            "IGES-Datei konnte nicht gelesen werden",
            true,
        ),
        (
            "Failed to parse BREP",
            "BREP-Datei konnte nicht gelesen werden",
            true,
        ),
        (
            "Failed to parse STL",
            "STL-Datei konnte nicht gelesen werden",
            true,
        ),
        (
            "Failed to parse JSON",
            "JSON-Daten konnten nicht gelesen werden",
            true,
        ),
        (
            "Failed to read file",
            "Datei konnte nicht gelesen werden",
            true,
        ),
        (
            "Failed to open file",
            "Datei konnte nicht geöffnet werden",
            true,
        ),
        (
            "Failed to write file",
            "Datei konnte nicht geschrieben werden",
            true,
        ),
        (
            "Failed to save file",
            "Datei konnte nicht gespeichert werden",
            true,
        ),
        (
            "Failed to create file",
            "Datei konnte nicht erstellt werden",
            true,
        ),
        (
            "Failed to deserialize",
            "Daten konnten nicht deserialisiert werden",
            true,
        ),
        (
            "Failed to serialize",
            "Daten konnten nicht serialisiert werden",
            true,
        ),
        (
            "No valid geometry found",
            "Keine gültige 3D-Geometrie enthalten",
            true,
        ),
        (
            "no valid geometry",
            "Keine gültige 3D-Geometrie enthalten",
            true,
        ),
        ("Empty solid", "Keine gültige 3D-Geometrie enthalten", true),
        ("Shape is null", "Leere oder ungültige 3D-Geometrie", true),
        ("Null shape", "Leere oder ungültige 3D-Geometrie", true),
        (
            "Boolean operation failed",
            "Boolesche Operation fehlgeschlagen",
            true,
        ),
        ("Fillet failed", "Verrundung fehlgeschlagen", true),
        ("Chamfer failed", "Fase fehlgeschlagen", true),
        ("Tessellation failed", "Triangulierung fehlgeschlagen", true),
        (
            "Mesh generation failed",
            "Netzgenerierung fehlgeschlagen",
            true,
        ),
        (
            "Solver failed to converge",
            "Löser ist nicht konvergiert",
            true,
        ),
        ("failed to converge", "Löser ist nicht konvergiert", true),
        (
            "Singular stiffness matrix",
            "Singuläre Steifigkeitsmatrix (Lagerung prüfen)",
            true,
        ),
        (
            "Unsupported file format",
            "Nicht unterstütztes Dateiformat",
            true,
        ),
        (
            "Unsupported file extension",
            "Nicht unterstützte Dateiendung",
            true,
        ),
        (
            "unsupported format",
            "Nicht unterstütztes Dateiformat",
            true,
        ),
        // --- ZIP / Project Archive (`zip` crate) ---
        (
            "Could not find central directory end",
            "ZIP-Verzeichnisende nicht gefunden (beschädigtes Archiv)",
            true,
        ),
        ("Invalid Zip archive", "Ungültiges ZIP-/Projektarchiv", true),
        (
            "Unsupported Zip archive",
            "Nicht unterstütztes ZIP-/Projektarchiv",
            true,
        ),
        (
            "File not found in archive",
            "Datei im Projektarchiv nicht gefunden",
            true,
        ),
        // --- JSON (`serde_json`) ---
        (
            "EOF while parsing a value",
            "Unerwartetes Dateiende beim Lesen eines Werts",
            true,
        ),
        (
            "EOF while parsing a string",
            "Unerwartetes Dateiende beim Lesen einer Zeichenkette",
            true,
        ),
        (
            "EOF while parsing an object",
            "Unerwartetes Dateiende beim Lesen eines Objekts",
            true,
        ),
        (
            "EOF while parsing a list",
            "Unerwartetes Dateiende beim Lesen einer Liste",
            true,
        ),
        (
            "EOF while parsing",
            "Unerwartetes Dateiende beim Lesen",
            true,
        ),
        ("expected value", "Wert erwartet", true),
        ("expected ident", "Bezeichner erwartet", true),
        (
            "expected `,` or `}`",
            "Komma oder schließende Klammer erwartet",
            false,
        ),
        (
            "expected `,` or `]`",
            "Komma oder schließende eckige Klammer erwartet",
            false,
        ),
        (
            "trailing characters",
            "Unerwartete Zeichen am Dateiende",
            true,
        ),
        ("trailing comma", "Überzähliges Komma", true),
        (
            "key must be a string",
            "Schlüssel muss eine Zeichenkette sein",
            true,
        ),
        (
            "data did not match any variant",
            "Daten passen zu keinem unterstützten Format",
            true,
        ),
        ("missing field", "Fehlendes Feld", true),
        ("unknown field", "Unbekanntes Feld", true),
        ("unknown variant", "Unbekannte Variante", true),
        ("invalid type:", "Ungültiger Datentyp:", false),
        ("invalid value:", "Ungültiger Wert:", false),
        // --- Rust `std::io::Error` / OS Diagnostics ---
        (
            "No such file or directory",
            "Datei oder Verzeichnis nicht gefunden",
            true,
        ),
        (
            "The system cannot find the file specified",
            "Datei oder Verzeichnis nicht gefunden",
            true,
        ),
        (
            "The system cannot find the path specified",
            "Pfad nicht gefunden",
            true,
        ),
        ("File not found", "Datei nicht gefunden", true),
        ("Permission denied", "Zugriff verweigert", true),
        ("Access is denied", "Zugriff verweigert", true),
        ("Is a directory", "Pfad ist ein Verzeichnis", true),
        ("Not a directory", "Pfad ist kein Verzeichnis", true),
        ("File exists", "Datei existiert bereits", true),
        ("Directory not empty", "Verzeichnis ist nicht leer", true),
        (
            "Read-only file system",
            "Schreibgeschütztes Dateisystem",
            true,
        ),
        (
            "No space left on device",
            "Kein Speicherplatz auf dem Datenträger verfügbar",
            true,
        ),
        (
            "Disk quota exceeded",
            "Speicherkontingent überschritten",
            true,
        ),
        ("File name too long", "Dateiname zu lang", true),
        ("Too many open files", "Zu viele geöffnete Dateien", true),
        ("Broken pipe", "Unterbrochene Datenverbindung", true),
        ("Connection refused", "Verbindung verweigert", true),
        ("Connection reset", "Verbindung zurückgesetzt", true),
        (
            "unexpected end of file",
            "Unerwartetes Dateiende beim Lesen",
            true,
        ),
        (
            "failed to fill whole buffer",
            "Unerwartetes Dateiende beim Lesen",
            true,
        ),
        (
            "stream did not contain valid UTF-8",
            "Datei enthält kein gültiges UTF-8",
            true,
        ),
        ("Operation timed out", "Zeitüberschreitung", true),
        ("timed out", "Zeitüberschreitung", true),
        ("Operation interrupted", "Vorgang unterbrochen", true),
        ("Invalid input", "Ungültige Eingabe", true),
        ("Invalid data", "Ungültige Daten", true),
        ("Open failed", "Öffnen fehlgeschlagen", true),
        ("Load failed", "Laden fehlgeschlagen", true),
        ("Save failed", "Speichern fehlgeschlagen", true),
        ("Read failed", "Lesen fehlgeschlagen", true),
        ("Write failed", "Schreiben fehlgeschlagen", true),
        ("Import failed", "Import fehlgeschlagen", true),
        ("Export failed", "Export fehlgeschlagen", true),
        ("Parse error", "Lesefehler", true),
        ("I/O error", "E/A-Fehler", true),
        ("IO error", "E/A-Fehler", true),
        ("(os error ", "(Systemfehler ", false),
    ];

    let mut localized = trimmed.to_string();
    for &(en, de, check_bounds) in PHRASE_MAP {
        localized = replace_ascii_phrase_ci(&localized, en, de, check_bounds);
    }
    localize_line_column_suffix_de(&localized)
}

/// Active engineering unit system for coordinate readouts and bidirectional length inputs.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum UnitSystem {
    /// Millimeter-Gram-Second (`MMGS`, `mm`).
    #[default]
    Mm,
    /// Inch-Pound-Second (`IPS`, `in`).
    Inch,
}

impl UnitSystem {
    /// Exact ISO/NIST conversion factor from millimeters to this unit system (`1.0` or `1.0 / 25.4`).
    pub fn factor_from_mm(self) -> f64 {
        match self {
            UnitSystem::Mm => 1.0,
            UnitSystem::Inch => 1.0 / 25.4,
        }
    }

    /// Converts a user-entered value in this unit system back to canonical internal millimeters.
    pub fn to_mm(self, display_val: f64) -> f64 {
        match self {
            UnitSystem::Mm => display_val,
            UnitSystem::Inch => display_val * 25.4,
        }
    }

    /// Converts canonical internal millimeters to display value in this unit system.
    pub fn display_from_mm(self, mm: f64) -> f64 {
        mm * self.factor_from_mm()
    }

    /// Standard CAD unit system short code shown in the bottom status bar.
    pub fn short_code(self) -> &'static str {
        match self {
            UnitSystem::Mm => "MMGS",
            UnitSystem::Inch => "IPS",
        }
    }

    /// Length unit suffix (`"mm"` or `"in"`).
    pub fn length_suffix(self) -> &'static str {
        match self {
            UnitSystem::Mm => "mm",
            UnitSystem::Inch => "in",
        }
    }

    /// Formats a length value given in millimeters into the active unit system.
    pub fn format_length(self, mm: f64) -> String {
        let v = self.display_from_mm(mm);
        match self {
            UnitSystem::Mm => format!("{v:.2} mm"),
            UnitSystem::Inch => format!("{v:.3} in"),
        }
    }

    /// Formats a 2D sketch dimension with adjustable metric precision (default `3` decimals =
    /// `0.001 mm` / `1 µm` in MMGS, `4` decimals = `0.0001 in` in IPS) without truncating
    /// micron-scale values (`0.020 mm`, `0.005 mm`).
    pub fn format_sketch_length_with_decimals(self, mm: f64, decimals_mm: usize) -> String {
        let dec_mm = decimals_mm.clamp(1, 6);
        let v = self.display_from_mm(mm);
        match self {
            UnitSystem::Mm => format!("{v:.dec_mm$} mm"),
            UnitSystem::Inch => {
                let dec_in = dec_mm + 1;
                format!("{v:.dec_in$} in")
            }
        }
    }

    /// Formats a 2D sketch dimension at default `0.001 mm` (`3` mm / `4` in decimals).
    pub fn format_sketch_length(self, mm: f64) -> String {
        self.format_sketch_length_with_decimals(mm, 3)
    }

    /// Formats an editable sketch dimension value in `self` (without unit suffix) while preserving
    /// full `f64` sub-micron precision if the stored value has more significant decimals than `decimals_mm`.
    pub fn format_sketch_edit_value(self, mm: f64, decimals_mm: usize) -> String {
        let dec_mm = decimals_mm.clamp(1, 6);
        let dec = match self {
            UnitSystem::Mm => dec_mm,
            UnitSystem::Inch => dec_mm + 1,
        };
        let v = self.display_from_mm(mm);
        if !v.is_finite() {
            return format!("{v}");
        }
        let base = format!("{v:.dec$}");
        let parsed_base = base.parse::<f64>().unwrap_or(v);
        if (parsed_base - v).abs() <= 1e-12 * v.abs().max(1.0) {
            base
        } else {
            let precise = format!("{v:.9}");
            let trimmed = precise.trim_end_matches('0').trim_end_matches('.');
            if trimmed.is_empty() || trimmed == "-0" {
                base
            } else {
                trimmed.to_string()
            }
        }
    }

    /// High-resolution measurement length formatter preserving sub-micron (`0.0001 mm` / `µm`)
    /// precision for the interactive 3D Measure tool without altering coarse general UI labels.
    pub fn format_length_measure(self, mm: f64) -> String {
        let v = self.display_from_mm(mm);
        match self {
            UnitSystem::Mm => {
                if mm.abs() < 1.0 && mm.abs() > 0.0 {
                    format!("{v:.4} mm ({:.2} um)", mm * 1000.0)
                } else {
                    format!("{v:.4} mm")
                }
            }
            UnitSystem::Inch => format!("{v:.5} in"),
        }
    }

    /// Formats a surface area given in `mm^2` into `mm²` (`MMGS`) or `in²` (`IPS`, `1 in² = 645.16 mm²`).
    pub fn format_area_mm2(self, mm2: f64) -> String {
        match self {
            UnitSystem::Mm => format!("{mm2:.2} mm²"),
            UnitSystem::Inch => format!("{:.4} in²", mm2 / 645.16),
        }
    }

    /// Formats a volume given in `mm^3` into `mm³`/`cm³` (`MMGS`) or `in³` (`IPS`, `1 in³ = 16387.064 mm³`).
    pub fn format_volume_mm3(self, mm3: f64) -> String {
        match self {
            UnitSystem::Mm => {
                if mm3.abs() >= 1000.0 {
                    format!("{:.2} cm³", mm3 / 1000.0)
                } else {
                    format!("{mm3:.1} mm³")
                }
            }
            UnitSystem::Inch => format!("{:.4} in³", mm3 / 16_387.064),
        }
    }

    /// Formats a mass given in grams into `g`/`kg` (`MMGS`) or `lb` (`IPS`, `1 lb = 453.59237 g`).
    pub fn format_mass_grams(self, g: f64) -> String {
        match self {
            UnitSystem::Mm => {
                if g.abs() >= 1000.0 {
                    format!("{:.3} kg", g / 1000.0)
                } else {
                    format!("{g:.2} g")
                }
            }
            UnitSystem::Inch => format!("{:.4} lb", g / 453.59237),
        }
    }

    /// Formats a force given in Newtons into `N` (`MMGS`) or `lbf` (`IPS`, `1 N = 0.22480894 lbf`).
    pub fn format_force_n(self, n: f64) -> String {
        match self {
            UnitSystem::Mm => format!("{n:.1} {}", self.force_suffix()),
            UnitSystem::Inch => {
                format!(
                    "{:.2} {}",
                    self.display_force_from_n(n),
                    self.force_suffix()
                )
            }
        }
    }

    /// Force unit suffix (`"N"` or `"lbf"`).
    pub fn force_suffix(self) -> &'static str {
        match self {
            UnitSystem::Mm => "N",
            UnitSystem::Inch => "lbf",
        }
    }

    /// Converts canonical Newtons (`N`) to display value in this unit system (`N` or `lbf`).
    pub fn display_force_from_n(self, n: f64) -> f64 {
        match self {
            UnitSystem::Mm => n,
            UnitSystem::Inch => n * 0.2248089431,
        }
    }

    /// Converts a user-entered force value in this unit system back to canonical Newtons (`N`).
    pub fn force_to_n(self, display_val: f64) -> f64 {
        match self {
            UnitSystem::Mm => display_val,
            UnitSystem::Inch => display_val / 0.2248089431,
        }
    }

    /// Formats a mechanical stress given in `MPa` into `MPa` (`MMGS`) or `psi`/`ksi` (`IPS`, `1 MPa = 145.03774 psi`).
    pub fn format_stress_mpa(self, mpa: f64) -> String {
        match self {
            UnitSystem::Mm => format!("{mpa:.2} MPa"),
            UnitSystem::Inch => {
                let psi = mpa * 145.03774;
                if psi.abs() >= 1000.0 {
                    format!("{:.2} ksi", psi / 1000.0)
                } else {
                    format!("{psi:.1} psi")
                }
            }
        }
    }

    /// Toggles between `MMGS` (`Mm`) and `IPS` (`Inch`).
    pub fn toggle(self) -> Self {
        match self {
            UnitSystem::Mm => UnitSystem::Inch,
            UnitSystem::Inch => UnitSystem::Mm,
        }
    }
}

/// Active desktop UI language (`DE` / `EN`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum UiLanguage {
    #[default]
    De,
    En,
}

impl UiLanguage {
    /// Two-letter uppercase language code (`"DE"` or `"EN"`).
    #[cfg_attr(not(test), allow(dead_code))]
    pub fn code(self) -> &'static str {
        match self {
            UiLanguage::De => "DE",
            UiLanguage::En => "EN",
        }
    }

    /// Honest status-bar pill label (`"DE"` or `"EN*"` indicating partial EN coverage where
    /// specialist FEM/CAM/workholding panels remain partially German).
    pub fn pill_label(self) -> &'static str {
        match self {
            UiLanguage::De => "DE",
            UiLanguage::En => "EN*",
        }
    }

    /// Explicit tooltip explaining language switch & honest partial-EN status.
    pub fn pill_tooltip(self) -> &'static str {
        match self {
            UiLanguage::De => "Sprache umschalten: DE <-> EN (EN*: Kern-UI Englisch; Fach-Module FEM/CAM/Spanntechnik teilweise DE)",
            UiLanguage::En => "English (partial — core UI EN; specialist FEM/CAM/workholding panels partially DE) — click to switch DE <-> EN",
        }
    }

    /// Toggles between German (`De`) and English (`En`).
    pub fn toggle(self) -> Self {
        match self {
            UiLanguage::De => UiLanguage::En,
            UiLanguage::En => UiLanguage::De,
        }
    }
}

static ACTIVE_UNIT: AtomicU8 = AtomicU8::new(0);
static ACTIVE_LANG: AtomicU8 = AtomicU8::new(0);

/// Synchronizes the global UI unit system for the current frame.
pub fn set_active_unit_system(unit: UnitSystem) {
    ACTIVE_UNIT.store(
        match unit {
            UnitSystem::Mm => 0,
            UnitSystem::Inch => 1,
        },
        Ordering::Relaxed,
    );
}

/// Returns the active desktop UI unit system (`Mm` or `Inch`).
pub fn active_unit_system() -> UnitSystem {
    if ACTIVE_UNIT.load(Ordering::Relaxed) == 1 {
        UnitSystem::Inch
    } else {
        UnitSystem::Mm
    }
}

/// Synchronizes the global UI language for the current frame.
pub fn set_active_language(lang: UiLanguage) {
    ACTIVE_LANG.store(
        match lang {
            UiLanguage::De => 0,
            UiLanguage::En => 1,
        },
        Ordering::Relaxed,
    );
}

/// Returns the active desktop UI language (`De` or `En`).
pub fn active_language() -> UiLanguage {
    if ACTIVE_LANG.load(Ordering::Relaxed) == 1 {
        UiLanguage::En
    } else {
        UiLanguage::De
    }
}

/// Returns the German or English UI string according to `lang`.
pub fn tr(lang: UiLanguage, de: &'static str, en: &'static str) -> &'static str {
    match lang {
        UiLanguage::De => de,
        UiLanguage::En => en,
    }
}

/// Returns the German or English UI string according to the active desktop language.
pub fn t(de: &'static str, en: &'static str) -> &'static str {
    tr(active_language(), de, en)
}

/// Structured validation error for strict manual sketch dimension input (never silently clamps or drops).
#[derive(Debug, Clone, PartialEq)]
pub enum LengthParseError {
    Empty,
    NonFinite,
    InvalidSyntax,
    NonPositive(f64),
    BelowMinimum { value_mm: f64, min_mm: f64 },
    AboveMaximum { value_mm: f64, max_mm: f64 },
}

impl LengthParseError {
    /// Human-readable bilingual (`DE` / `EN`) diagnostic message for UI banners & tests.
    pub fn message(&self, lang: UiLanguage, unit: UnitSystem) -> String {
        match *self {
            LengthParseError::Empty => tr(
                lang,
                "Eingabe leer - bitte gültiges positives Maß eingeben.",
                "Input is empty - please enter a valid positive dimension.",
            )
            .to_string(),
            LengthParseError::NonFinite => tr(
                lang,
                "Ungültiger Zahlenwert (NaN / Unendlich nicht zulässig).",
                "Invalid numeric value (NaN / Infinity is not allowed).",
            )
            .to_string(),
            LengthParseError::InvalidSyntax => tr(
                lang,
                "Maß konnte nicht gelesen werden (z. B. 40.000 mm, 0.020, 1.5 in, 3/8 in).",
                "Could not parse dimension (e.g. 40.000 mm, 0.020, 1.5 in, 3/8 in).",
            )
            .to_string(),
            LengthParseError::NonPositive(v) => match lang {
                UiLanguage::De => format!(
                    "Maß muss größer als 0 sein (eingegeben: {}).",
                    unit.format_sketch_length(v)
                ),
                UiLanguage::En => format!(
                    "Dimension must be strictly positive (entered: {}).",
                    unit.format_sketch_length(v)
                ),
            },
            LengthParseError::BelowMinimum { value_mm, min_mm } => match lang {
                UiLanguage::De => format!(
                    "Maß {value_mm:.6} mm liegt unter der Minimalgrenze ({min_mm:.3} mm / 1 µm) - nicht still geklemmt.",
                ),
                UiLanguage::En => format!(
                    "Dimension {value_mm:.6} mm is below the minimum limit ({min_mm:.3} mm / 1 µm) - not silently clamped.",
                ),
            },
            LengthParseError::AboveMaximum { value_mm, max_mm } => match lang {
                UiLanguage::De => format!(
                    "Maß {value_mm:.3} mm überschreitet das Maximum ({max_mm:.0} mm) - nicht still geklemmt.",
                ),
                UiLanguage::En => format!(
                    "Dimension {value_mm:.3} mm exceeds the maximum limit ({max_mm:.0} mm) - not silently clamped.",
                ),
            },
        }
    }
}

/// Validates a canonical millimeter `f64` value strictly against `[min_mm, max_mm]` without clamping.
pub fn validate_positive_length_mm(
    mm: f64,
    min_mm: f64,
    max_mm: f64,
) -> Result<f64, LengthParseError> {
    if !mm.is_finite() {
        return Err(LengthParseError::NonFinite);
    }
    if mm <= 0.0 {
        return Err(LengthParseError::NonPositive(mm));
    }
    if mm < min_mm {
        return Err(LengthParseError::BelowMinimum {
            value_mm: mm,
            min_mm,
        });
    }
    if mm > max_mm {
        return Err(LengthParseError::AboveMaximum {
            value_mm: mm,
            max_mm,
        });
    }
    Ok(mm)
}

/// Strictly parses a user-typed positive length string into canonical `f64` millimeters.
/// Rejects empty strings, `NaN`/`±Infinity`, syntax errors, `<= 0`, `< min_mm`, and `> max_mm`
/// with an explicit [`LengthParseError`] — NEVER silently clamps or drops input.
pub fn parse_positive_length_strict_mm(
    raw: &str,
    default_unit: UnitSystem,
    min_mm: f64,
    max_mm: f64,
) -> Result<f64, LengthParseError> {
    let trimmed = raw.trim();
    if trimmed.is_empty() {
        return Err(LengthParseError::Empty);
    }
    let norm = trimmed.replace(',', ".");
    let lower = norm.to_ascii_lowercase();
    let stripped_unit = lower
        .strip_suffix("mm")
        .or_else(|| lower.strip_suffix("cm"))
        .or_else(|| lower.strip_suffix("um"))
        .or_else(|| lower.strip_suffix("µm"))
        .or_else(|| lower.strip_suffix("in"))
        .or_else(|| lower.strip_suffix('"'))
        .or_else(|| lower.strip_suffix('m'))
        .unwrap_or(lower.as_str())
        .trim();
    let core_no_sign = stripped_unit
        .strip_prefix('+')
        .or_else(|| stripped_unit.strip_prefix('-'))
        .unwrap_or(stripped_unit)
        .trim();
    if matches!(core_no_sign, "nan" | "inf" | "infinity") {
        return Err(LengthParseError::NonFinite);
    }
    if let Ok(raw_f) = stripped_unit.parse::<f64>() {
        if !raw_f.is_finite() {
            return Err(LengthParseError::NonFinite);
        }
    }
    let Some(mm) = parse_length_to_mm(trimmed, default_unit) else {
        return Err(LengthParseError::InvalidSyntax);
    };
    validate_positive_length_mm(mm, min_mm, max_mm)
}

/// Parses a user-typed length string into canonical millimeters.
///
/// Supports explicit unit suffixes regardless of active unit system:
/// - `"10 in"`, `"10in"`, `"10\""`, `"3/8 in"`, `"1-1/2 in"` -> inches (`* 25.4`)
/// - `"25.4 mm"`, `"25,4mm"` -> millimeters (`* 1.0`)
/// - `"5 um"`, `"5 µm"` -> micrometers (`* 0.001`)
/// - `"2.5 cm"` -> centimeters (`* 10.0`)
/// - `"0.1 m"` -> meters (`* 1000.0`)
/// - Plain numbers (with `.` or German `,`) -> interpreted in `default_unit`.
pub fn parse_length_to_mm(raw: &str, default_unit: UnitSystem) -> Option<f64> {
    let s = raw.trim().replace(',', ".");
    if s.is_empty() {
        return None;
    }
    let lower = s.to_ascii_lowercase();
    let (num_part, factor_to_mm, is_inch) = if let Some(p) = lower.strip_suffix("mm") {
        (p.trim(), 1.0, false)
    } else if let Some(p) = lower
        .strip_suffix("um")
        .or_else(|| lower.strip_suffix("µm"))
    {
        (p.trim(), 0.001, false)
    } else if let Some(p) = lower.strip_suffix("cm") {
        (p.trim(), 10.0, false)
    } else if let Some(p) = lower.strip_suffix("in") {
        (p.trim(), 25.4, true)
    } else if let Some(p) = lower.strip_suffix('"') {
        (p.trim(), 25.4, true)
    } else if let Some(p) = lower.strip_suffix('m') {
        (p.trim(), 1000.0, false)
    } else {
        (
            lower.as_str(),
            default_unit.to_mm(1.0),
            default_unit == UnitSystem::Inch,
        )
    };

    let val = parse_number_or_fraction(num_part, is_inch)?;
    let mm = val * factor_to_mm;
    if mm.is_finite() {
        Some(mm)
    } else {
        None
    }
}

fn parse_number_or_fraction(s: &str, allow_mixed_fraction: bool) -> Option<f64> {
    let s = s.trim();
    if s.is_empty() {
        return None;
    }
    if s.contains('/') {
        let (sign, body) = if let Some(rest) = s.strip_prefix('-') {
            (-1.0, rest.trim())
        } else if let Some(rest) = s.strip_prefix('+') {
            (1.0, rest.trim())
        } else {
            (1.0, s)
        };
        if body.starts_with(['+', '-']) {
            return None;
        }
        let (left_raw, den_raw) = body.split_once('/')?;
        let left = left_raw.trim();
        let den_str = den_raw.trim();
        if den_str.contains('/') {
            return None;
        }
        let den: f64 = den_str.parse().ok()?;
        if !den.is_finite() || den <= 1e-12 {
            return None;
        }
        // Mixed imperial fraction like "1-1/2", "1 - 1/2", or "1 1/2":
        // STRICT: only valid for inch inputs where whole >= 0 integer and 0 < num < den integer
        // so arithmetic expressions like "100-20/2" or "1-0/2 in" are rejected!
        let split_pos = left.rfind('-').or_else(|| left.rfind(' '));
        if let Some(sep) = split_pos {
            if !allow_mixed_fraction {
                return None;
            }
            let whole_str = left[..sep].trim();
            let num_str = left[sep + 1..].trim();
            let whole_u: u64 = whole_str.parse().ok()?;
            let num_u: u64 = num_str.parse().ok()?;
            let den_u: u64 = den_str.parse().ok()?;
            if den_u == 0 || num_u == 0 || num_u >= den_u {
                return None;
            }
            let v = sign * ((whole_u as f64) + (num_u as f64) / (den_u as f64));
            return v.is_finite().then_some(v);
        }
        let num: f64 = left.parse().ok()?;
        let v = sign * (num / den);
        return v.is_finite().then_some(v);
    }
    let v: f64 = s.parse().ok()?;
    v.is_finite().then_some(v)
}

/// Bidirectional unit-aware length `egui::DragValue`:
/// - Displays and accepts numeric input in `mm` (MMGS) or `in` (IPS)
/// - Parses explicit suffixes (`"10 in"`, `"3/8 in"`, `"1 - 1/2 in"`, `"25.4 mm"`, `"2 cm"`) in ANY unit mode
/// - Uses `update_while_editing(false)` so typing `"25.4 mm"` never spikes 1000x on the first `'m'`!
/// - Converts user input back to canonical millimeters automatically!
pub fn drag_length_mm(
    ui: &mut egui::Ui,
    mm: &mut f64,
    speed_mm: f64,
    range_mm: RangeInclusive<f64>,
) -> egui::Response {
    drag_length_mm_precision(ui, mm, "", speed_mm, range_mm, 2)
}

/// Bidirectional unit-aware length `egui::DragValue` with an optional prefix (e.g. `"B "`, `"X "`).
pub fn drag_length_mm_prefixed(
    ui: &mut egui::Ui,
    mm: &mut f64,
    prefix: &str,
    speed_mm: f64,
    range_mm: RangeInclusive<f64>,
) -> egui::Response {
    drag_length_mm_precision(ui, mm, prefix, speed_mm, range_mm, 2)
}

#[derive(Debug, Clone, Default)]
struct DragLengthEditState {
    editing: bool,
    buf: String,
    error_msg: Option<String>,
}

#[derive(Debug, Clone, Default)]
struct LengthInputErrorScope {
    active: bool,
    errors: Vec<String>,
}

fn length_input_error_scope_id() -> egui::Id {
    egui::Id::new("hainbuch_drag_length_error_scope")
}

/// Starts collecting active `drag_length_mm*` validation errors rendered inside the current panel pass.
pub fn begin_length_input_error_scope(ctx: &egui::Context) {
    ctx.data_mut(|d| {
        d.insert_temp(
            length_input_error_scope_id(),
            LengthInputErrorScope {
                active: true,
                errors: Vec::new(),
            },
        );
    });
}

/// Records an active `drag_length_mm*` validation error into the current scope (when active).
pub fn record_length_input_error(ctx: &egui::Context, msg: &str) {
    if msg.trim().is_empty() {
        return;
    }
    ctx.data_mut(|d| {
        let scope =
            d.get_temp_mut_or_default::<LengthInputErrorScope>(length_input_error_scope_id());
        if scope.active {
            scope.errors.push(msg.to_string());
        }
    });
}

/// Returns all validation errors recorded so far in the active scope without closing it.
pub fn active_length_input_errors(ctx: &egui::Context) -> Vec<String> {
    ctx.data(|d| {
        d.get_temp::<LengthInputErrorScope>(length_input_error_scope_id())
            .filter(|s| s.active)
            .map(|s| s.errors)
            .unwrap_or_default()
    })
}

/// Closes the current validation error scope and returns all recorded active errors.
pub fn take_length_input_errors(ctx: &egui::Context) -> Vec<String> {
    ctx.data_mut(|d| {
        let scope =
            d.get_temp_mut_or_default::<LengthInputErrorScope>(length_input_error_scope_id());
        let out = if scope.active {
            std::mem::take(&mut scope.errors)
        } else {
            Vec::new()
        };
        scope.active = false;
        out
    })
}

fn validate_drag_length_input_mm(
    raw: &str,
    prefix: &str,
    unit: UnitSystem,
    range_mm: &RangeInclusive<f64>,
    decimals_mm: usize,
) -> Result<f64, String> {
    let lang = active_language();
    let prefix_trimmed = prefix.trim();
    let cleaned = if !prefix_trimmed.is_empty() {
        raw.trim()
            .strip_prefix(prefix_trimmed)
            .unwrap_or(raw)
            .trim()
    } else {
        raw.trim()
    };
    if cleaned.is_empty() {
        return Err(tr(
            lang,
            "Ungültige Eingabe: Wert darf nicht leer sein.",
            "Invalid input: value must not be empty.",
        )
        .to_string());
    }
    let Some(parsed_mm) = parse_length_to_mm(cleaned, unit) else {
        return Err(match lang {
            UiLanguage::De => format!("Ungültige Zahl '{cleaned}' (z. B. 60 oder 60,5 mm)."),
            UiLanguage::En => format!("Invalid number '{cleaned}' (e.g. 60 or 60.5 mm)."),
        });
    };
    if !parsed_mm.is_finite() {
        return Err(tr(
            lang,
            "Ungültiger Zahlenwert (NaN / Unendlich nicht zulässig).",
            "Invalid numeric value (NaN / Infinity not allowed).",
        )
        .to_string());
    }
    let min_mm = *range_mm.start();
    let max_mm = *range_mm.end();
    let dec = match unit {
        UnitSystem::Mm => decimals_mm,
        UnitSystem::Inch => decimals_mm + 1,
    };
    let min_disp = unit.display_from_mm(min_mm);
    let max_disp = unit.display_from_mm(max_mm);
    let suf = unit.length_suffix();
    if parsed_mm < min_mm - 1e-9 {
        if min_mm > 0.0 && parsed_mm <= 0.0 {
            return Err(match lang {
                UiLanguage::De => format!(
                    "Ungültiger Wert '{cleaned}': muss > 0 sein ({min_disp:.dec$}..{max_disp:.dec$} {suf})."
                ),
                UiLanguage::En => format!(
                    "Invalid value '{cleaned}': must be > 0 ({min_disp:.dec$}..{max_disp:.dec$} {suf})."
                ),
            });
        }
        return Err(match lang {
            UiLanguage::De => {
                format!("Ungültiger Wert '{cleaned}': Minimum ist {min_disp:.dec$} {suf}.")
            }
            UiLanguage::En => {
                format!("Invalid value '{cleaned}': minimum is {min_disp:.dec$} {suf}.")
            }
        });
    }
    if parsed_mm > max_mm + 1e-9 {
        return Err(match lang {
            UiLanguage::De => {
                format!("Ungültiger Wert '{cleaned}': Maximum ist {max_disp:.dec$} {suf}.")
            }
            UiLanguage::En => {
                format!("Invalid value '{cleaned}': maximum is {max_disp:.dec$} {suf}.")
            }
        });
    }
    Ok(parsed_mm.clamp(min_mm, max_mm))
}

/// Bidirectional unit-aware length numeric control (`Drag` OR click-to-type with strict Enter validation):
/// - Displays and accepts numeric input in `mm` (MMGS) or `in` (IPS)
/// - Parses explicit suffixes (`"10 in"`, `"3/8 in"`, `"1 - 1/2 in"`, `"25.4 mm"`, `"2 cm"`) in ANY unit mode
/// - Preserves keyboard focus cleanly across frames while typing (NEVER emits premature `changed()` mid-typing!)
/// - Commits on `Enter` (or focus loss) and displays an explicit red validation error on invalid/out-of-range input
///   instead of silently discarding or clamping!
pub fn drag_length_mm_precision(
    ui: &mut egui::Ui,
    mm: &mut f64,
    prefix: &str,
    speed_mm: f64,
    range_mm: RangeInclusive<f64>,
    decimals_mm: usize,
) -> egui::Response {
    let unit = active_unit_system();
    let f = unit.factor_from_mm();
    let old_mm = *mm;
    let disp = unit.display_from_mm(old_mm);
    let min_mm = *range_mm.start();
    let max_mm = *range_mm.end();
    let suffix = match unit {
        UnitSystem::Mm => " mm",
        UnitSystem::Inch => " in",
    };
    let decimals = match unit {
        UnitSystem::Mm => decimals_mm,
        UnitSystem::Inch => decimals_mm + 1,
    };

    let mut value_committed = false;
    let mut scope_resp = ui
        .vertical(|ui| {
            ui.spacing_mut().item_spacing.y = 2.0;
            // Derive a unique, frame-stable ID from this `ui.vertical` child scope's auto-ID salt
            // (`unique_id + 1`). Because `ui.vertical` advances its parent's auto-ID counter by
            // exactly 1 regardless of child widgets inside (Button vs TextEdit + optional error
            // label), sibling `drag_length_mm*` controls — both across separate `ui.horizontal`
            // rows AND inside the same `ui.horizontal` row, even with identical prefixes — NEVER
            // collide and NEVER shift IDs when an earlier sibling edits or shows a red error.
            let state_id = ui.auto_id_with("hainbuch_drag_len_state");
            let edit_id = state_id.with("edit");

            let mut state = ui
                .data_mut(|d| d.get_temp::<DragLengthEditState>(state_id))
                .unwrap_or_default();

            let has_edit_focus = ui.memory(|m| m.has_focus(edit_id));
            if !state.editing && has_edit_focus {
                state.editing = true;
                state.buf = format!("{disp:.decimals$}");
                state.error_msg = None;
            }

            if state.editing {
                let text_style = ui.style().drag_value_text_style.clone();
                let desired_w = ui.spacing().interact_size.x.clamp(76.0, 140.0);
                let te_resp = ui.add(
                    egui::TextEdit::singleline(&mut state.buf)
                        .id(edit_id)
                        .clip_text(false)
                        .margin(ui.spacing().button_padding)
                        .min_size(ui.spacing().interact_size)
                        .desired_width(desired_w)
                        .font(text_style),
                );
                let escape_pressed = ui.input(|i| i.key_pressed(egui::Key::Escape));
                let enter_pressed = ui.input(|i| i.key_pressed(egui::Key::Enter));

                if escape_pressed {
                    state.editing = false;
                    state.error_msg = None;
                    ui.memory_mut(|m| m.surrender_focus(edit_id));
                } else if enter_pressed || te_resp.lost_focus() {
                    match validate_drag_length_input_mm(
                        &state.buf,
                        prefix,
                        unit,
                        &range_mm,
                        decimals_mm,
                    ) {
                        Ok(new_mm) => {
                            if (new_mm - old_mm).abs() > 1e-12 {
                                *mm = new_mm;
                                value_committed = true;
                            }
                            state.editing = false;
                            state.error_msg = None;
                            ui.memory_mut(|m| m.surrender_focus(edit_id));
                        }
                        Err(err_msg) => {
                            state.editing = false;
                            state.error_msg = Some(err_msg);
                            ui.memory_mut(|m| m.surrender_focus(edit_id));
                        }
                    }
                } else if te_resp.changed() {
                    state.error_msg = None;
                }
            } else {
                let text_style = ui.style().drag_value_text_style.clone();
                let display_text = format!("{prefix}{disp:.decimals$}{suffix}");
                let btn =
                    egui::Button::new(egui::RichText::new(display_text).text_style(text_style))
                        .wrap_mode(egui::TextWrapMode::Extend)
                        .sense(egui::Sense::click_and_drag())
                        .min_size(ui.spacing().interact_size);
                let btn_resp = ui
                    .add(btn)
                    .on_hover_cursor(egui::CursorIcon::ResizeHorizontal);

                if btn_resp.clicked() {
                    let initial_buf = format!("{disp:.decimals$}");
                    let char_len = initial_buf.chars().count();
                    state.editing = true;
                    state.buf = initial_buf;
                    state.error_msg = None;
                    ui.memory_mut(|m| m.request_focus(edit_id));
                    let mut te_state =
                        egui::TextEdit::load_state(ui.ctx(), edit_id).unwrap_or_default();
                    te_state
                        .cursor
                        .set_char_range(Some(egui::text::CCursorRange::two(
                            egui::text::CCursor::default(),
                            egui::text::CCursor::new(char_len),
                        )));
                    te_state.store(ui.ctx(), edit_id);
                } else if btn_resp.dragged() {
                    ui.ctx().set_cursor_icon(egui::CursorIcon::ResizeHorizontal);
                    let shift = ui.input(|i| i.modifiers.shift_only());
                    let mdelta = btn_resp.drag_delta();
                    let delta_pts = (mdelta.x - mdelta.y) as f64;
                    let step_mm = if shift { speed_mm * 0.1 } else { speed_mm };
                    let delta_mm = delta_pts * step_mm.max(1e-5 / f.max(1e-9));
                    if delta_mm.abs() > 0.0 {
                        let new_mm = (old_mm + delta_mm).clamp(min_mm, max_mm);
                        if (new_mm - old_mm).abs() > 1e-12 {
                            *mm = new_mm;
                            value_committed = true;
                            state.error_msg = None;
                        }
                    }
                }
            }

            if let Some(ref err_msg) = state.error_msg {
                record_length_input_error(ui.ctx(), err_msg);
                let tk = crate::ui::theme::active_theme_tokens();
                ui.label(
                    egui::RichText::new(err_msg)
                        .small()
                        .color(tk.accent_primary),
                );
            }

            ui.data_mut(|d| d.insert_temp(state_id, state));
        })
        .response;

    if value_committed {
        scope_resp.mark_changed();
    }
    scope_resp
}

/// Parses a user-typed force string (`"500 N"`, `"100 lbf"`, `"2.5 kN"`, or bare number in `default_unit`)
/// into canonical Newtons (`N`).
pub fn parse_force_to_n(raw: &str, default_unit: UnitSystem) -> Option<f64> {
    let s = raw.trim().replace(',', ".");
    if s.is_empty() {
        return None;
    }
    let lower = s.to_ascii_lowercase();
    let (num_part, factor_to_n) = if let Some(p) = lower.strip_suffix("lbf") {
        (p.trim(), 1.0 / 0.2248089431)
    } else if let Some(p) = lower.strip_suffix("kn") {
        (p.trim(), 1000.0)
    } else if let Some(p) = lower.strip_suffix('n') {
        (p.trim(), 1.0)
    } else {
        (lower.as_str(), default_unit.force_to_n(1.0))
    };
    let val: f64 = num_part.parse().ok()?;
    let n = val * factor_to_n;
    n.is_finite().then_some(n)
}

/// Bidirectional unit-aware force `egui::DragValue` (`N` in MMGS, `lbf` in IPS) storing canonical Newtons.
pub fn drag_force_n_prefixed(
    ui: &mut egui::Ui,
    force_n: &mut f64,
    prefix: &str,
    speed_n: f64,
    range_n: RangeInclusive<f64>,
) -> egui::Response {
    let unit = active_unit_system();
    let f = unit.display_force_from_n(1.0);
    let mut disp = unit.display_force_from_n(*force_n);
    let min_d = *range_n.start() * f;
    let max_d = *range_n.end() * f;
    let speed_d = (speed_n * f).max(1e-4);
    let suffix = match unit {
        UnitSystem::Mm => " N",
        UnitSystem::Inch => " lbf",
    };
    let decimals = match unit {
        UnitSystem::Mm => 1,
        UnitSystem::Inch => 2,
    };
    let prefix_owned = prefix.trim().to_string();
    let mut dv = egui::DragValue::new(&mut disp)
        .speed(speed_d)
        .range(min_d..=max_d)
        .fixed_decimals(decimals)
        .suffix(suffix)
        .update_while_editing(false)
        .custom_parser(move |text| {
            let cleaned = if !prefix_owned.is_empty() {
                text.trim()
                    .strip_prefix(prefix_owned.as_str())
                    .unwrap_or(text)
            } else {
                text
            };
            parse_force_to_n(cleaned, unit).map(|parsed_n| unit.display_force_from_n(parsed_n))
        });
    if !prefix.is_empty() {
        dv = dv.prefix(prefix);
    }
    let resp = ui.add(dv);
    if resp.changed() {
        *force_n = unit.force_to_n(disp);
    }
    resp
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_length_handles_explicit_units_and_imperial_fractions() {
        assert!((parse_length_to_mm("10 in", UnitSystem::Mm).unwrap() - 254.0).abs() < 1e-9);
        assert!((parse_length_to_mm("1.5\"", UnitSystem::Mm).unwrap() - 38.1).abs() < 1e-9);
        assert!((parse_length_to_mm("3/8 in", UnitSystem::Mm).unwrap() - 9.525).abs() < 1e-9);
        assert!((parse_length_to_mm("1-1/2 in", UnitSystem::Mm).unwrap() - 38.1).abs() < 1e-9);
        assert!((parse_length_to_mm("1 - 1/2 in", UnitSystem::Mm).unwrap() - 38.1).abs() < 1e-9);
        assert!((parse_length_to_mm("1 3/8 in", UnitSystem::Mm).unwrap() - 34.925).abs() < 1e-9);
        assert!((parse_length_to_mm("25,4 mm", UnitSystem::Inch).unwrap() - 25.4).abs() < 1e-9);
        assert!((parse_length_to_mm("2.5 cm", UnitSystem::Mm).unwrap() - 25.0).abs() < 1e-9);
        assert!((parse_length_to_mm("0.1 m", UnitSystem::Mm).unwrap() - 100.0).abs() < 1e-9);
        assert!((parse_length_to_mm("2.0", UnitSystem::Inch).unwrap() - 50.8).abs() < 1e-9);
        assert!((parse_length_to_mm("2.0", UnitSystem::Mm).unwrap() - 2.0).abs() < 1e-9);
        assert!(parse_length_to_mm("1/0 in", UnitSystem::Mm).is_none());
        // Arithmetic expression and malformed fractions must be rejected
        assert!(parse_length_to_mm("100-20/2", UnitSystem::Mm).is_none());
        assert!(parse_length_to_mm("100-20/2 in", UnitSystem::Inch).is_none());
        assert!(parse_length_to_mm("1-0/2 in", UnitSystem::Inch).is_none());
        assert!(parse_length_to_mm("--1/2 in", UnitSystem::Inch).is_none());
    }

    #[test]
    fn unit_system_exact_mm_inch_conversion_and_bidirectional_roundtrip() {
        assert_eq!(UnitSystem::default(), UnitSystem::Mm);
        assert_eq!(UnitSystem::Mm.short_code(), "MMGS");
        assert_eq!(UnitSystem::Mm.length_suffix(), "mm");
        assert!((UnitSystem::Mm.factor_from_mm() - 1.0).abs() < 1e-12);
        assert_eq!(UnitSystem::Mm.format_length(25.4), "25.40 mm");

        let inch = UnitSystem::Mm.toggle();
        assert_eq!(inch, UnitSystem::Inch);
        assert_eq!(inch.short_code(), "IPS");
        assert_eq!(inch.length_suffix(), "in");
        assert!((25.4 * inch.factor_from_mm() - 1.0).abs() < 1e-12);
        assert_eq!(inch.format_length(25.4), "1.000 in");
        assert_eq!(inch.format_length(50.8), "2.000 in");
        // Bidirectional input roundtrip: user types 1.500 in -> stored as 38.100 mm -> displayed 1.500 in
        let stored_mm = inch.to_mm(1.5);
        assert!((stored_mm - 38.1).abs() < 1e-12);
        assert!((inch.display_from_mm(stored_mm) - 1.5).abs() < 1e-12);
        assert_eq!(inch.toggle(), UnitSystem::Mm);
    }

    #[test]
    fn unit_system_formats_area_volume_mass_force_and_stress_in_mmgs_and_ips() {
        assert_eq!(UnitSystem::Mm.format_area_mm2(645.16), "645.16 mm²");
        assert_eq!(UnitSystem::Inch.format_area_mm2(645.16), "1.0000 in²");

        assert_eq!(UnitSystem::Mm.format_volume_mm3(500.0), "500.0 mm³");
        assert_eq!(UnitSystem::Mm.format_volume_mm3(16_387.064), "16.39 cm³");
        assert_eq!(UnitSystem::Inch.format_volume_mm3(16_387.064), "1.0000 in³");

        assert_eq!(UnitSystem::Mm.format_mass_grams(453.59237), "453.59 g");
        assert_eq!(UnitSystem::Mm.format_mass_grams(2500.0), "2.500 kg");
        assert_eq!(UnitSystem::Inch.format_mass_grams(453.59237), "1.0000 lb");

        assert_eq!(UnitSystem::Mm.format_force_n(100.0), "100.0 N");
        assert_eq!(UnitSystem::Inch.format_force_n(100.0), "22.48 lbf");

        assert_eq!(UnitSystem::Mm.format_stress_mpa(250.0), "250.00 MPa");
        assert_eq!(UnitSystem::Inch.format_stress_mpa(2.0), "290.1 psi");
        assert_eq!(UnitSystem::Inch.format_stress_mpa(250.0), "36.26 ksi");
    }

    #[test]
    fn ui_language_translation_and_active_toggle() {
        assert_eq!(UiLanguage::default(), UiLanguage::De);
        assert_eq!(UiLanguage::De.code(), "DE");
        assert_eq!(tr(UiLanguage::De, "Datei", "File"), "Datei");
        assert_eq!(tr(UiLanguage::De, "Blech", "Sheet Metal"), "Blech");

        let en = UiLanguage::De.toggle();
        assert_eq!(en, UiLanguage::En);
        assert_eq!(en.code(), "EN");
        assert_eq!(tr(en, "Datei", "File"), "File");
        assert_eq!(tr(en, "Blech", "Sheet Metal"), "Sheet Metal");
        set_active_language(UiLanguage::En);
        assert_eq!(t("Eigenschaften", "Properties"), "Properties");
        set_active_language(UiLanguage::De);
        assert_eq!(t("Eigenschaften", "Properties"), "Eigenschaften");
        assert_eq!(en.toggle(), UiLanguage::De);
    }

    #[test]
    fn sketch_precision_formatting_and_strict_length_parser_reject_bad_inputs_without_clamping() {
        assert_eq!(UnitSystem::Mm.format_sketch_length(40.0), "40.000 mm");
        assert_eq!(UnitSystem::Mm.format_sketch_length(0.02), "0.020 mm");
        assert_eq!(UnitSystem::Mm.format_sketch_length(0.005), "0.005 mm");
        assert_eq!(UnitSystem::Inch.format_sketch_length(25.4), "1.0000 in");
        assert_eq!(UnitSystem::Mm.format_sketch_edit_value(40.0, 3), "40.000");
        assert_eq!(
            UnitSystem::Mm.format_sketch_edit_value(0.00125, 3),
            "0.00125"
        );

        let min_mm = 1e-3;
        let max_mm = 1_000_000.0;
        assert!(
            (parse_positive_length_strict_mm("0.02", UnitSystem::Mm, min_mm, max_mm).unwrap()
                - 0.02)
                .abs()
                < 1e-12
        );
        assert!(
            (parse_positive_length_strict_mm("5 um", UnitSystem::Mm, min_mm, max_mm).unwrap()
                - 0.005)
                .abs()
                < 1e-12
        );
        assert!(
            (parse_positive_length_strict_mm("5 µm", UnitSystem::Mm, min_mm, max_mm).unwrap()
                - 0.005)
                .abs()
                < 1e-12
        );
        assert!(
            (parse_positive_length_strict_mm("1.0", UnitSystem::Inch, min_mm, max_mm).unwrap()
                - 25.4)
                .abs()
                < 1e-12
        );
        assert!(
            (parse_positive_length_strict_mm("1000000 mm", UnitSystem::Mm, min_mm, max_mm)
                .unwrap()
                - 1_000_000.0)
                .abs()
                < 1e-9
        );

        assert_eq!(
            parse_positive_length_strict_mm("", UnitSystem::Mm, min_mm, max_mm),
            Err(LengthParseError::Empty)
        );
        for bad_nf in ["NaN", "-nan", "Inf", "+infinity", "-inf", "1e400"] {
            let err = parse_positive_length_strict_mm(bad_nf, UnitSystem::Mm, min_mm, max_mm)
                .unwrap_err();
            assert_eq!(err, LengthParseError::NonFinite, "input '{bad_nf}'");
            assert!(!err.message(UiLanguage::De, UnitSystem::Mm).is_empty());
            assert!(!err.message(UiLanguage::En, UnitSystem::Inch).is_empty());
        }
        assert!(matches!(
            parse_positive_length_strict_mm("0", UnitSystem::Mm, min_mm, max_mm),
            Err(LengthParseError::NonPositive(_))
        ));
        assert!(matches!(
            parse_positive_length_strict_mm("-5.0", UnitSystem::Mm, min_mm, max_mm),
            Err(LengthParseError::NonPositive(_))
        ));
        assert!(matches!(
            parse_positive_length_strict_mm("0.0005", UnitSystem::Mm, min_mm, max_mm),
            Err(LengthParseError::BelowMinimum { .. })
        ));
        assert!(matches!(
            parse_positive_length_strict_mm("1000001", UnitSystem::Mm, min_mm, max_mm),
            Err(LengthParseError::AboveMaximum { .. })
        ));
        assert_eq!(
            parse_positive_length_strict_mm("abc", UnitSystem::Mm, min_mm, max_mm),
            Err(LengthParseError::InvalidSyntax)
        );
    }

    #[test]
    fn localize_error_message_de_translates_mixed_rust_io_json_zip_and_cad_errors_preserving_context(
    ) {
        let io_err = localize_error_message_de(
            "Öffnen fehlgeschlagen: /tmp/spannflansch_dn110.hcad: No such file or directory (os error 2)",
        );
        assert!(
            io_err.contains("/tmp/spannflansch_dn110.hcad"),
            "path must be preserved verbatim: {io_err}"
        );
        assert!(
            io_err.contains("Datei oder Verzeichnis nicht gefunden"),
            "IO error must be German: {io_err}"
        );
        assert!(
            io_err.contains("(Systemfehler 2)"),
            "OS error code must stay verbatim: {io_err}"
        );
        assert!(!io_err.contains("No such file"));

        let perm_err =
            localize_error_message_de("/protected/part_42.step: Permission denied (os error 13)");
        assert!(perm_err.contains("/protected/part_42.step"));
        assert!(perm_err.contains("Zugriff verweigert"));
        assert!(perm_err.contains("13"));

        let dir_err = localize_error_message_de("Is a directory: /Users/cad/projekte");
        assert!(dir_err.contains("Pfad ist ein Verzeichnis"));
        assert!(dir_err.contains("/Users/cad/projekte"));

        let json_err = localize_error_message_de(
            "Failed to parse JSON in teil_01.hcad: EOF while parsing a value at line 14 column 7",
        );
        assert!(json_err.contains("JSON-Daten konnten nicht gelesen werden"));
        assert!(json_err.contains("teil_01.hcad"));
        assert!(json_err.contains("Unerwartetes Dateiende beim Lesen eines Werts"));
        assert!(json_err.contains("in Zeile 14, Spalte 7"));

        let zip_err = localize_error_message_de(
            "Projektpaket 'baugruppe.hcproj': invalid zip archive: Could not find central directory end",
        );
        assert!(zip_err.contains("baugruppe.hcproj"));
        assert!(zip_err.contains("Ungültiges ZIP-/Projektarchiv"));
        assert!(zip_err.contains("ZIP-Verzeichnisende nicht gefunden"));

        let step_err = localize_error_message_de(
            "Failed to import STEP '/data/broken.step': Empty solid (no valid geometry)",
        );
        assert!(step_err.contains("STEP-Import fehlgeschlagen"));
        assert!(step_err.contains("'/data/broken.step'"));
        assert!(step_err.contains("Keine gültige 3D-Geometrie enthalten"));

        let stl_err = localize_error_message_de(
            "STL import failed (defekt.stl): unexpected end of file / Invalid input / timed out",
        );
        assert!(stl_err.contains("STL-Import fehlgeschlagen"));
        assert!(stl_err.contains("defekt.stl"));
        assert!(stl_err.contains("Unerwartetes Dateiende beim Lesen"));
        assert!(stl_err.contains("Ungültige Eingabe"));
        assert!(stl_err.contains("Zeitüberschreitung"));

        assert_eq!(localize_error_message_de("   "), "");
        let declared =
            crate::startup::version_ssot_test_support::load_live_declared_candidate_from_repo_docs(
            );
        assert_eq!(UI_CARGO_VERSION, declared.cargo_version);
        assert_eq!(UI_CYCLE_TAG, declared.cycle_tag);
        assert_eq!(UI_CANDIDATE_VERSION, declared.candidate_version);
        assert_eq!(
            display_version_badge(),
            declared.expected_ribbon_badge_full()
        );
        assert_eq!(
            display_version_badge_compact(),
            declared.expected_ribbon_badge_compact()
        );
        assert_eq!(
            display_version_about_title(),
            declared.expected_about_title()
        );
        assert_eq!(
            display_version_about_subtitle(),
            declared.expected_about_subtitle()
        );
    }

    #[test]
    fn c19c7_bug1_sibling_drag_length_controls_independent_ids_across_and_within_rows() {
        use egui::{Pos2, Rect, Vec2};

        fn collect_texts(out: &egui::FullOutput) -> Vec<(String, Rect)> {
            fn walk(shape: &egui::Shape, acc: &mut Vec<(String, Rect)>) {
                match shape {
                    egui::Shape::Text(ts) => {
                        let rect = ts.galley.rect.translate(ts.pos.to_vec2());
                        acc.push((ts.galley.text().to_string(), rect));
                    }
                    egui::Shape::Vec(list) => {
                        for s in list {
                            walk(s, acc);
                        }
                    }
                    _ => {}
                }
            }
            let mut acc = Vec::new();
            for clipped in &out.shapes {
                walk(&clipped.shape, &mut acc);
            }
            acc
        }

        fn base_raw(time: f64) -> egui::RawInput {
            egui::RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(640.0, 480.0))),
                time: Some(time),
                ..Default::default()
            }
        }

        set_active_unit_system(UnitSystem::Mm);
        set_active_language(UiLanguage::De);

        let ctx = egui::Context::default();
        let mut diam = 10.0_f64;
        let mut depth = 10.0_f64;
        let mut x_val = 1.0_f64;
        let mut y_val = 2.0_f64;
        let mut z_val = 3.0_f64;
        let mut bare_a = 4.0_f64;
        let mut bare_b = 5.0_f64;

        let run_panel = |ctx: &egui::Context,
                         raw: egui::RawInput,
                         diam: &mut f64,
                         depth: &mut f64,
                         x_val: &mut f64,
                         y_val: &mut f64,
                         z_val: &mut f64,
                         bare_a: &mut f64,
                         bare_b: &mut f64|
         -> egui::FullOutput {
            ctx.run(raw, |ctx| {
                egui::CentralPanel::default().show(ctx, |ui| {
                    // Separate ui.horizontal rows (exact FeatureWorks Hole Edit layout)
                    ui.horizontal(|ui| {
                        ui.label("Ziel-Durchmesser:");
                        drag_length_mm_precision(ui, diam, "Ø ", 0.1, 0.5..=200.0, 3);
                    });
                    ui.horizontal(|ui| {
                        ui.label("Ziel-Tiefe:");
                        drag_length_mm_precision(ui, depth, "T ", 0.1, 0.5..=200.0, 3);
                    });
                    // Same ui.horizontal row with X/Y/Z prefixes
                    ui.horizontal(|ui| {
                        drag_length_mm_precision(ui, x_val, "X ", 0.1, -500.0..=500.0, 2);
                        drag_length_mm_precision(ui, y_val, "Y ", 0.1, -500.0..=500.0, 2);
                        drag_length_mm_precision(ui, z_val, "Z ", 0.1, -500.0..=500.0, 2);
                    });
                    // Same ui.horizontal row with IDENTICAL empty "" prefixes!
                    ui.horizontal(|ui| {
                        drag_length_mm_precision(ui, bare_a, "", 0.1, 0.1..=500.0, 2);
                        drag_length_mm_precision(ui, bare_b, "", 0.1, 0.1..=500.0, 2);
                    });
                });
            })
        };

        let click_and_type = |ctx: &egui::Context,
                              t0: f64,
                              target_text: &str,
                              typed: &str,
                              diam: &mut f64,
                              depth: &mut f64,
                              x_val: &mut f64,
                              y_val: &mut f64,
                              z_val: &mut f64,
                              bare_a: &mut f64,
                              bare_b: &mut f64|
         -> egui::FullOutput {
            let out_pre = run_panel(
                ctx,
                base_raw(t0),
                diam,
                depth,
                x_val,
                y_val,
                z_val,
                bare_a,
                bare_b,
            );
            let texts = collect_texts(&out_pre);
            let pos = texts
                .iter()
                .find(|(t, _)| t == target_text)
                .unwrap_or_else(|| panic!("Expected widget '{target_text}' in {texts:?}"))
                .1
                .center();
            let mut click = base_raw(t0 + 0.05);
            click.events.push(egui::Event::PointerMoved(pos));
            click.events.push(egui::Event::PointerButton {
                pos,
                button: egui::PointerButton::Primary,
                pressed: true,
                modifiers: egui::Modifiers::NONE,
            });
            click.events.push(egui::Event::PointerButton {
                pos,
                button: egui::PointerButton::Primary,
                pressed: false,
                modifiers: egui::Modifiers::NONE,
            });
            let _ = run_panel(ctx, click, diam, depth, x_val, y_val, z_val, bare_a, bare_b);

            let mut enter = base_raw(t0 + 0.10);
            enter.events.push(egui::Event::Text(typed.to_string()));
            enter.events.push(egui::Event::Key {
                key: egui::Key::Enter,
                physical_key: None,
                pressed: true,
                repeat: false,
                modifiers: egui::Modifiers::NONE,
            });
            let out_commit =
                run_panel(ctx, enter, diam, depth, x_val, y_val, z_val, bare_a, bare_b);
            // Settle one frame so any error label / committed value renders cleanly
            let _ = &out_commit;
            run_panel(
                ctx,
                base_raw(t0 + 0.15),
                diam,
                depth,
                x_val,
                y_val,
                z_val,
                bare_a,
                bare_b,
            )
        };

        // 1. Click Depth ("T 10.000 mm") in row 2, type "9.0" + Enter -> ONLY depth changes!
        let _ = click_and_type(
            &ctx,
            0.1,
            "T 10.000 mm",
            "9.0",
            &mut diam,
            &mut depth,
            &mut x_val,
            &mut y_val,
            &mut z_val,
            &mut bare_a,
            &mut bare_b,
        );
        assert!(
            (depth - 9.0).abs() < 1e-9,
            "depth must commit 9.0, got {depth}"
        );
        assert!(
            (diam - 10.0).abs() < 1e-9,
            "diameter must stay untouched at 10.0, got {diam}"
        );

        // 2. Click Diameter ("Ø 10.000 mm") in row 1, type invalid "abc" + Enter (renders red error
        //    label inside row 1!), THEN click Depth ("T 9.000 mm") in row 2 and type "25.0" + Enter!
        let out_err = click_and_type(
            &ctx,
            0.4,
            "Ø 10.000 mm",
            "abc",
            &mut diam,
            &mut depth,
            &mut x_val,
            &mut y_val,
            &mut z_val,
            &mut bare_a,
            &mut bare_b,
        );
        let err_texts = collect_texts(&out_err);
        assert!(
            err_texts
                .iter()
                .any(|(t, _)| t.to_lowercase().contains("ungültig")),
            "Expected red validation error under row 1 diameter: {err_texts:?}"
        );
        assert!((diam - 10.0).abs() < 1e-9);

        let _ = click_and_type(
            &ctx,
            0.7,
            "T 9.000 mm",
            "25.0",
            &mut diam,
            &mut depth,
            &mut x_val,
            &mut y_val,
            &mut z_val,
            &mut bare_a,
            &mut bare_b,
        );
        assert!(
            (depth - 25.0).abs() < 1e-9,
            "row 2 depth must commit 25.0 even while row 1 shows error label, got {depth}"
        );
        assert!((diam - 10.0).abs() < 1e-9);

        // 3. Same ui.horizontal row (X / Y / Z): edit Y -> ONLY Y changes!
        let _ = click_and_type(
            &ctx,
            1.0,
            "Y 2.00 mm",
            "12.5",
            &mut diam,
            &mut depth,
            &mut x_val,
            &mut y_val,
            &mut z_val,
            &mut bare_a,
            &mut bare_b,
        );
        assert!((x_val - 1.0).abs() < 1e-9);
        assert!(
            (y_val - 12.5).abs() < 1e-9,
            "Y must commit 12.5, got {y_val}"
        );
        assert!((z_val - 3.0).abs() < 1e-9);

        // 4. Same ui.horizontal row with IDENTICAL "" prefixes: put error on sibling #1, then edit sibling #2!
        let _ = click_and_type(
            &ctx,
            1.3,
            "4.00 mm",
            "abc",
            &mut diam,
            &mut depth,
            &mut x_val,
            &mut y_val,
            &mut z_val,
            &mut bare_a,
            &mut bare_b,
        );
        let _ = click_and_type(
            &ctx,
            1.6,
            "5.00 mm",
            "18.25",
            &mut diam,
            &mut depth,
            &mut x_val,
            &mut y_val,
            &mut z_val,
            &mut bare_a,
            &mut bare_b,
        );
        assert!(
            (bare_a - 4.0).abs() < 1e-9,
            "bare_a must stay 4.0, got {bare_a}"
        );
        assert!(
            (bare_b - 18.25).abs() < 1e-9,
            "bare_b (same row, identical empty prefix, sibling #1 has error) must commit 18.25, got {bare_b}"
        );
    }
}
