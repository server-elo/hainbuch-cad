//! Authoritative single-source workspace version metadata shared across
//! `hainbuch-core`, `hainbuch-app` (Desktop GUI), and `hainbuch-agent` (`hainbuch-cli` / `hainbuch-mcp`).
//!
//! Keeps `Cargo.toml` (`CARGO_VERSION = "19.4.0"`) untouched while exposing one canonical
//! cycle tag (`19C10`) and candidate label (`v19.25.15-Kandidat`) so GUI, CLI, and About
//! surfaces can never drift apart.

/// Underlying Cargo package version (`env!("CARGO_PKG_VERSION")`, kept at `19.4.0`).
pub const CARGO_VERSION: &str = env!("CARGO_PKG_VERSION");

/// Authoritative engineering cycle tag for this build (single workspace source of truth).
pub const CYCLE_TAG: &str = "19C10";

/// Authoritative pre-release candidate identifier (kept distinct from `Cargo.toml` `19.4.0`
/// and published GitHub Release `v19.2.1`).
pub const CANDIDATE_VERSION: &str = "v19.25.15-Kandidat";

/// Short display version string: `"19.4.0 (19C10)"`.
pub fn display_version_short() -> String {
    format!("{CARGO_VERSION} ({CYCLE_TAG})")
}

/// Full display version string: `"19.4.0 (Zyklus 19C10 / v19.25.15-Kandidat)"`.
pub fn display_version_long() -> String {
    format!("{CARGO_VERSION} (Zyklus {CYCLE_TAG} / {CANDIDATE_VERSION})")
}

/// Full top-menubar brand badge (`"HAINBUCH CAD 19.4.0 (19C10)"`).
pub fn display_version_badge() -> String {
    format!("HAINBUCH CAD {CARGO_VERSION} ({CYCLE_TAG})")
}

/// Compact top-menubar brand badge for narrow windows (`< 1120 px`): `"HAINBUCH 19C10"`.
pub fn display_version_badge_compact() -> String {
    format!("HAINBUCH {CYCLE_TAG}")
}

/// Full About-dialog headline (`"HAINBUCH CAD v19.4.0 (Zyklus 19C10 / v19.25.15-Kandidat)"`).
pub fn display_version_about_title() -> String {
    format!("HAINBUCH CAD v{CARGO_VERSION} (Zyklus {CYCLE_TAG} / {CANDIDATE_VERSION})")
}

/// Honest About-dialog Cargo-base & release-state subtitle.
pub fn display_version_about_subtitle() -> String {
    format!(
        "Cargo-Basis: {CARGO_VERSION} | Entwicklungsstand: Zyklus {CYCLE_TAG} (nicht veröffentlicht)"
    )
}

/// Default German startup ready toast displayed in the bottom status bar.
pub fn default_startup_ready_toast() -> String {
    format!(
        "Hainbuch CAD {} bereit — Bitte zuerst eine Ebene im 3D-Fenster wählen (Vorne / Oben / Rechts)",
        display_version_short()
    )
}

/// Formats a clean German desktop window title including `Hainbuch CAD <cargo> (<cycle>)`,
/// optional active document name, and `" *"` when unsaved changes exist.
pub fn window_title_for_doc(doc_name: Option<&str>, dirty: bool) -> String {
    let base = format!("Hainbuch CAD {}", display_version_short());
    let dirty_suffix = if dirty { " *" } else { "" };
    match doc_name.map(str::trim).filter(|name| !name.is_empty()) {
        Some(name) => format!("{base} — {name}{dirty_suffix}"),
        None => format!("{base}{dirty_suffix} — Parametrisches 3D-CAD"),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn single_source_version_metadata_matches_cycle_19c10_contract() {
        assert_eq!(CARGO_VERSION, "19.4.0");
        assert_eq!(CYCLE_TAG, "19C10");
        assert_eq!(CANDIDATE_VERSION, "v19.25.15-Kandidat");
        assert_eq!(display_version_short(), "19.4.0 (19C10)");
        assert_eq!(
            display_version_long(),
            "19.4.0 (Zyklus 19C10 / v19.25.15-Kandidat)"
        );
        assert_eq!(display_version_badge(), "HAINBUCH CAD 19.4.0 (19C10)");
        assert_eq!(display_version_badge_compact(), "HAINBUCH 19C10");
        assert_eq!(
            display_version_about_title(),
            "HAINBUCH CAD v19.4.0 (Zyklus 19C10 / v19.25.15-Kandidat)"
        );
        assert_eq!(
            display_version_about_subtitle(),
            "Cargo-Basis: 19.4.0 | Entwicklungsstand: Zyklus 19C10 (nicht veröffentlicht)"
        );
        assert_eq!(
            window_title_for_doc(None, false),
            "Hainbuch CAD 19.4.0 (19C10) — Parametrisches 3D-CAD"
        );
        assert_eq!(
            window_title_for_doc(None, true),
            "Hainbuch CAD 19.4.0 (19C10) * — Parametrisches 3D-CAD"
        );
        assert_eq!(
            window_title_for_doc(Some("Spannflansch_DN110"), false),
            "Hainbuch CAD 19.4.0 (19C10) — Spannflansch_DN110"
        );
        assert_eq!(
            window_title_for_doc(Some("  Spannflansch_DN110  "), true),
            "Hainbuch CAD 19.4.0 (19C10) — Spannflansch_DN110 *"
        );
        assert_eq!(
            window_title_for_doc(Some("   "), false),
            "Hainbuch CAD 19.4.0 (19C10) — Parametrisches 3D-CAD"
        );
        assert!(default_startup_ready_toast().contains("19.4.0 (19C10)"));
    }
}
