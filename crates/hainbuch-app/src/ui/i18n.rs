//! Unit System (`MMGS` / `IPS Inch`) and Bilingual UI Localization (`DE` / `EN`)
//! for Hainbuch CAD Desktop.

/// Active engineering unit system for coordinate readouts and length formatting.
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
        let v = mm * self.factor_from_mm();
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

/// Returns the German or English UI string according to `lang`.
pub fn tr(lang: UiLanguage, de: &'static str, en: &'static str) -> &'static str {
    match lang {
        UiLanguage::De => de,
        UiLanguage::En => en,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unit_system_exact_mm_inch_conversion_and_toggle() {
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
        assert_eq!(inch.toggle(), UnitSystem::Mm);
    }

    #[test]
    fn ui_language_translation_and_toggle() {
        assert_eq!(UiLanguage::default(), UiLanguage::De);
        assert_eq!(UiLanguage::De.code(), "DE");
        assert_eq!(tr(UiLanguage::De, "Datei", "File"), "Datei");
        assert_eq!(tr(UiLanguage::De, "Blech", "Sheet Metal"), "Blech");

        let en = UiLanguage::De.toggle();
        assert_eq!(en, UiLanguage::En);
        assert_eq!(en.code(), "EN");
        assert_eq!(tr(en, "Datei", "File"), "File");
        assert_eq!(tr(en, "Blech", "Sheet Metal"), "Sheet Metal");
        assert_eq!(en.toggle(), UiLanguage::De);
    }
}
