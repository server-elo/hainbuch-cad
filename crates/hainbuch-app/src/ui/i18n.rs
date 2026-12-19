//! Unit System (`MMGS` / `IPS Inch`) and Bilingual UI Localization (`DE` / `EN`)
//! for Hainbuch CAD Desktop - supporting bidirectional mm <-> Inch numeric input & display
//! and full UI localization across Ribbon, Status Bar, FeatureManager, PropertyManager,
//! Manager Tabs, Heads-Up Toolbar, and Task Pane.

use std::ops::RangeInclusive;
use std::sync::atomic::{AtomicU8, Ordering};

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
    #[allow(dead_code)]
    pub fn format_length(self, mm: f64) -> String {
        let v = self.display_from_mm(mm);
        match self {
            UnitSystem::Mm => format!("{v:.2} mm"),
            UnitSystem::Inch => format!("{v:.3} in"),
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
    pub fn code(self) -> &'static str {
        match self {
            UiLanguage::De => "DE",
            UiLanguage::En => "EN",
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

/// Bidirectional unit-aware length `egui::DragValue`:
/// - Displays and accepts numeric input in `mm` (MMGS) or `in` (IPS)
/// - Converts user input back to canonical millimeters automatically!
pub fn drag_length_mm(
    ui: &mut egui::Ui,
    mm: &mut f64,
    speed_mm: f64,
    range_mm: RangeInclusive<f64>,
) -> egui::Response {
    let unit = active_unit_system();
    let f = unit.factor_from_mm();
    let mut disp = unit.display_from_mm(*mm);
    let min_d = *range_mm.start() * f;
    let max_d = *range_mm.end() * f;
    let speed_d = (speed_mm * f).max(1e-4);
    let suffix = match unit {
        UnitSystem::Mm => " mm",
        UnitSystem::Inch => " in",
    };
    let decimals = match unit {
        UnitSystem::Mm => 2,
        UnitSystem::Inch => 3,
    };
    let resp = ui.add(
        egui::DragValue::new(&mut disp)
            .speed(speed_d)
            .range(min_d..=max_d)
            .fixed_decimals(decimals)
            .suffix(suffix),
    );
    if resp.changed() {
        *mm = unit.to_mm(disp);
    }
    resp
}

#[cfg(test)]
mod tests {
    use super::*;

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
}
