//! Semantic Design System for Hainbuch CAD (Light, Dark & High-Contrast Modes).
//!
//! Centralizes semantic surface, border, typography, accent, status, and 3D viewport
//! studio backdrop tokens so every Desktop panel and 3D viewport adapts seamlessly to
//! [`ThemeMode::Light`], [`ThemeMode::Dark`], and [`ThemeMode::HighContrast`], while staying
//! 1:1 synchronized with the Web CAD CSS custom properties.

use egui::{Color32, CornerRadius, Margin, Stroke, Vec2};
use serde::{Deserialize, Serialize};
use std::sync::atomic::{AtomicU8, Ordering};

// Legacy constant aliases retained for backwards-compatible accents & light defaults
pub const HAINBUCH_RED: Color32 = Color32::from_rgb(209, 18, 26);
pub const CAD_NAVY: Color32 = Color32::from_rgb(24, 34, 48);
pub const CAD_BLUE: Color32 = Color32::from_rgb(22, 101, 216);
pub const CAD_GREEN: Color32 = Color32::from_rgb(16, 124, 65);
pub const CAD_AMBER: Color32 = Color32::from_rgb(186, 114, 12);
pub const CAD_GOLD: Color32 = Color32::from_rgb(214, 158, 18);
pub const CAD_MUTED: Color32 = Color32::from_gray(102);

pub const SW_MENUBAR_BG: Color32 = Color32::from_rgb(240, 242, 245);
pub const SW_RIBBON_BG: Color32 = Color32::from_rgb(248, 249, 251);
pub const SW_PANEL_BG: Color32 = Color32::from_rgb(246, 247, 249);
pub const SW_SURFACE_WHITE: Color32 = Color32::from_rgb(255, 255, 255);
pub const SW_BORDER: Color32 = Color32::from_rgb(208, 213, 221);
pub const SW_TAB_ACTIVE_BG: Color32 = Color32::from_rgb(255, 255, 255);
pub const SW_STATUS_BG: Color32 = Color32::from_rgb(242, 244, 247);

/// Supported Hainbuch CAD visual themes across Desktop and Web CAD.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum ThemeMode {
    #[default]
    Light,
    Dark,
    HighContrast,
}

impl ThemeMode {
    pub const fn to_u8(self) -> u8 {
        match self {
            Self::Light => 0,
            Self::Dark => 1,
            Self::HighContrast => 2,
        }
    }

    pub const fn from_u8(v: u8) -> Self {
        match v {
            1 => Self::Dark,
            2 => Self::HighContrast,
            _ => Self::Light,
        }
    }

    pub const fn next(self) -> Self {
        match self {
            Self::Light => Self::Dark,
            Self::Dark => Self::HighContrast,
            Self::HighContrast => Self::Light,
        }
    }

    pub const fn label_de(self) -> &'static str {
        match self {
            Self::Light => "Hell",
            Self::Dark => "Dunkel",
            Self::HighContrast => "Kontrast",
        }
    }

    pub const fn label_en(self) -> &'static str {
        match self {
            Self::Light => "Light",
            Self::Dark => "Dark",
            Self::HighContrast => "High Contrast",
        }
    }

    #[cfg(test)]
    pub const fn css_attr(self) -> &'static str {
        match self {
            Self::Light => "light",
            Self::Dark => "dark",
            Self::HighContrast => "high-contrast",
        }
    }
}

/// Complete semantic color, surface, status, and 3D viewport token bundle for a [`ThemeMode`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ThemeTokens {
    pub mode: ThemeMode,
    pub accent_primary: Color32,
    pub accent_info: Color32,
    pub accent_success: Color32,
    pub accent_warning: Color32,
    pub text_primary: Color32,
    pub text_secondary: Color32,
    pub text_muted: Color32,
    pub menubar_bg: Color32,
    pub ribbon_bg: Color32,
    pub panel_bg: Color32,
    pub surface_bg: Color32,
    pub faint_bg: Color32,
    pub tab_active_bg: Color32,
    pub status_bg: Color32,
    pub border: Color32,
    pub border_strong: Color32,
    pub hover_bg: Color32,
    pub active_bg: Color32,
    pub error_bg: Color32,
    pub warning_bg: Color32,
    pub info_bg: Color32,
    pub viewport_bg_top: [u8; 3],
    pub viewport_bg_bottom: [u8; 3],
}

impl ThemeTokens {
    pub const fn for_mode(mode: ThemeMode) -> Self {
        match mode {
            ThemeMode::Light => Self {
                mode,
                accent_primary: HAINBUCH_RED,
                accent_info: CAD_BLUE,
                accent_success: CAD_GREEN,
                accent_warning: CAD_AMBER,
                text_primary: CAD_NAVY,
                text_secondary: Color32::from_rgb(55, 65, 81),
                text_muted: CAD_MUTED,
                menubar_bg: SW_MENUBAR_BG,
                ribbon_bg: SW_RIBBON_BG,
                panel_bg: SW_PANEL_BG,
                surface_bg: SW_SURFACE_WHITE,
                faint_bg: Color32::from_rgb(239, 242, 246),
                tab_active_bg: SW_TAB_ACTIVE_BG,
                status_bg: SW_STATUS_BG,
                border: SW_BORDER,
                border_strong: Color32::from_rgb(176, 184, 196),
                hover_bg: Color32::from_rgb(232, 240, 254),
                active_bg: Color32::from_rgb(253, 236, 237),
                error_bg: Color32::from_rgb(255, 245, 244),
                warning_bg: Color32::from_rgb(255, 249, 234),
                info_bg: Color32::from_rgb(238, 245, 255),
                viewport_bg_top: crate::viewport::STUDIO_BG_TOP,
                viewport_bg_bottom: crate::viewport::STUDIO_BG_BOTTOM,
            },
            ThemeMode::Dark => Self {
                mode,
                accent_primary: Color32::from_rgb(239, 51, 64),
                accent_info: Color32::from_rgb(96, 165, 250),
                accent_success: Color32::from_rgb(52, 211, 153),
                accent_warning: Color32::from_rgb(251, 191, 36),
                text_primary: Color32::from_rgb(241, 245, 249),
                text_secondary: Color32::from_rgb(203, 213, 225),
                text_muted: Color32::from_rgb(148, 163, 184),
                menubar_bg: Color32::from_rgb(17, 21, 28),
                ribbon_bg: Color32::from_rgb(24, 29, 38),
                panel_bg: Color32::from_rgb(21, 26, 34),
                surface_bg: Color32::from_rgb(30, 37, 48),
                faint_bg: Color32::from_rgb(35, 43, 56),
                tab_active_bg: Color32::from_rgb(36, 44, 58),
                status_bg: Color32::from_rgb(17, 21, 28),
                border: Color32::from_rgb(51, 62, 79),
                border_strong: Color32::from_rgb(78, 92, 114),
                hover_bg: Color32::from_rgb(37, 54, 82),
                active_bg: Color32::from_rgb(72, 30, 37),
                error_bg: Color32::from_rgb(62, 24, 29),
                warning_bg: Color32::from_rgb(58, 44, 18),
                info_bg: Color32::from_rgb(24, 42, 68),
                viewport_bg_top: [22, 28, 38],
                viewport_bg_bottom: [42, 50, 64],
            },
            ThemeMode::HighContrast => Self {
                mode,
                accent_primary: Color32::from_rgb(255, 64, 76),
                accent_info: Color32::from_rgb(112, 200, 255),
                accent_success: Color32::from_rgb(74, 242, 146),
                accent_warning: Color32::from_rgb(255, 220, 48),
                text_primary: Color32::WHITE,
                text_secondary: Color32::from_rgb(235, 240, 245),
                text_muted: Color32::from_rgb(200, 210, 222),
                menubar_bg: Color32::BLACK,
                ribbon_bg: Color32::from_rgb(10, 12, 16),
                panel_bg: Color32::from_rgb(8, 10, 14),
                surface_bg: Color32::from_rgb(18, 22, 28),
                faint_bg: Color32::from_rgb(24, 28, 36),
                tab_active_bg: Color32::from_rgb(28, 34, 44),
                status_bg: Color32::BLACK,
                border: Color32::from_rgb(180, 194, 214),
                border_strong: Color32::WHITE,
                hover_bg: Color32::from_rgb(0, 68, 138),
                active_bg: Color32::from_rgb(120, 12, 24),
                error_bg: Color32::from_rgb(80, 8, 16),
                warning_bg: Color32::from_rgb(72, 54, 0),
                info_bg: Color32::from_rgb(0, 46, 96),
                viewport_bg_top: [10, 12, 16],
                viewport_bg_bottom: [26, 31, 40],
            },
        }
    }

    /// Computes exact WCAG 2.1 contrast ratio between `text_primary` and `panel_bg`.
    #[cfg(test)]
    pub fn wcag_text_contrast_ratio(&self) -> f64 {
        wcag_contrast_ratio(self.text_primary, self.panel_bg)
    }
}

#[cfg(test)]
fn srgb_channel_linear(c: u8) -> f64 {
    let v = f64::from(c) / 255.0;
    if v <= 0.03928 {
        v / 12.92
    } else {
        ((v + 0.055) / 1.055).powf(2.4)
    }
}

#[cfg(test)]
fn relative_luminance(c: Color32) -> f64 {
    0.2126 * srgb_channel_linear(c.r())
        + 0.7152 * srgb_channel_linear(c.g())
        + 0.0722 * srgb_channel_linear(c.b())
}

/// Computes exact WCAG 2.1 luminance contrast ratio in `[1.0, 21.0]`.
#[cfg(test)]
pub fn wcag_contrast_ratio(fg: Color32, bg: Color32) -> f64 {
    let l1 = relative_luminance(fg);
    let l2 = relative_luminance(bg);
    let (hi, lo) = if l1 >= l2 { (l1, l2) } else { (l2, l1) };
    (hi + 0.05) / (lo + 0.05)
}

static ACTIVE_THEME_MODE: AtomicU8 = AtomicU8::new(ThemeMode::Light.to_u8());

pub fn set_active_theme_mode(mode: ThemeMode) {
    ACTIVE_THEME_MODE.store(mode.to_u8(), Ordering::Release);
}

pub fn active_theme_mode() -> ThemeMode {
    ThemeMode::from_u8(ACTIVE_THEME_MODE.load(Ordering::Acquire))
}

pub fn active_theme_tokens() -> ThemeTokens {
    ThemeTokens::for_mode(active_theme_mode())
}

pub fn apply_hainbuch_theme(ctx: &egui::Context) {
    apply_hainbuch_theme_mode(ctx, active_theme_mode());
}

/// Applies the full semantic design system (`Light`, `Dark`, or `HighContrast`) to `egui`.
pub fn apply_hainbuch_theme_mode(ctx: &egui::Context, mode: ThemeMode) {
    set_active_theme_mode(mode);
    let tk = ThemeTokens::for_mode(mode);

    let mut style = (*ctx.global_style()).clone();
    style.spacing.item_spacing = Vec2::new(6.0, 4.0);
    style.spacing.button_padding = Vec2::new(7.0, 3.5);
    style.spacing.window_margin = Margin::same(8);

    let mut visuals = match mode {
        ThemeMode::Light => egui::Visuals::light(),
        ThemeMode::Dark | ThemeMode::HighContrast => egui::Visuals::dark(),
    };
    let border_w = if mode == ThemeMode::HighContrast {
        1.5_f32
    } else {
        1.0_f32
    };

    visuals.panel_fill = tk.panel_bg;
    visuals.window_fill = tk.surface_bg;
    visuals.window_stroke = Stroke::new(border_w, tk.border);
    visuals.extreme_bg_color = tk.surface_bg;
    visuals.faint_bg_color = tk.faint_bg;
    // Do NOT set `override_text_color`: keep `selection.stroke` (WHITE on HAINBUCH_RED) and
    // disabled widget dimming intact while `widgets.*.fg_stroke` applies `tk.text_primary`.

    visuals.selection.bg_fill = tk.accent_primary;
    visuals.selection.stroke = Stroke::new(1.0_f32, Color32::WHITE);

    visuals.widgets.noninteractive.bg_fill = tk.panel_bg;
    visuals.widgets.noninteractive.bg_stroke = Stroke::new(border_w, tk.border);
    visuals.widgets.noninteractive.fg_stroke = Stroke::new(1.0_f32, tk.text_primary);

    let inactive_fill = match mode {
        ThemeMode::Light => Color32::from_rgb(250, 251, 253),
        ThemeMode::Dark => Color32::from_rgb(34, 42, 54),
        ThemeMode::HighContrast => Color32::from_rgb(20, 24, 32),
    };
    let weak_inactive_fill = match mode {
        ThemeMode::Light => Color32::from_rgb(244, 246, 249),
        ThemeMode::Dark => Color32::from_rgb(28, 35, 46),
        ThemeMode::HighContrast => Color32::from_rgb(14, 18, 24),
    };

    visuals.widgets.inactive.bg_fill = inactive_fill;
    visuals.widgets.inactive.weak_bg_fill = weak_inactive_fill;
    visuals.widgets.inactive.bg_stroke = Stroke::new(border_w, tk.border);
    visuals.widgets.inactive.fg_stroke = Stroke::new(1.0_f32, tk.text_primary);
    visuals.widgets.inactive.corner_radius = CornerRadius::same(3);

    visuals.widgets.hovered.bg_fill = tk.hover_bg;
    visuals.widgets.hovered.weak_bg_fill = tk.hover_bg;
    visuals.widgets.hovered.bg_stroke = Stroke::new(border_w, tk.accent_info);
    visuals.widgets.hovered.fg_stroke = Stroke::new(1.0_f32, tk.text_primary);
    visuals.widgets.hovered.corner_radius = CornerRadius::same(3);

    visuals.widgets.active.bg_fill = tk.active_bg;
    visuals.widgets.active.weak_bg_fill = tk.active_bg;
    visuals.widgets.active.bg_stroke = Stroke::new(border_w, tk.accent_primary);
    visuals.widgets.active.fg_stroke = Stroke::new(1.0_f32, tk.text_primary);
    visuals.widgets.active.corner_radius = CornerRadius::same(3);

    visuals.widgets.open.bg_fill = tk.surface_bg;
    visuals.widgets.open.weak_bg_fill = tk.faint_bg;
    visuals.widgets.open.bg_stroke = Stroke::new(border_w, tk.accent_info);
    visuals.widgets.open.fg_stroke = Stroke::new(1.0_f32, tk.text_primary);
    visuals.widgets.open.corner_radius = CornerRadius::same(3);

    style.visuals = visuals;
    ctx.set_global_style(style);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn all_three_theme_modes_meet_wcag_aaa_contrast_and_cycle_cleanly() {
        let light = ThemeTokens::for_mode(ThemeMode::Light);
        let dark = ThemeTokens::for_mode(ThemeMode::Dark);
        let hc = ThemeTokens::for_mode(ThemeMode::HighContrast);

        assert!(
            light.wcag_text_contrast_ratio() >= 10.0,
            "Light contrast too low: {:.2}",
            light.wcag_text_contrast_ratio()
        );
        assert!(
            dark.wcag_text_contrast_ratio() >= 10.0,
            "Dark contrast too low: {:.2}",
            dark.wcag_text_contrast_ratio()
        );
        assert!(
            hc.wcag_text_contrast_ratio() >= 15.0,
            "HighContrast ratio too low: {:.2}",
            hc.wcag_text_contrast_ratio()
        );

        assert_eq!(ThemeMode::Light.next(), ThemeMode::Dark);
        assert_eq!(ThemeMode::Dark.next(), ThemeMode::HighContrast);
        assert_eq!(ThemeMode::HighContrast.next(), ThemeMode::Light);

        set_active_theme_mode(ThemeMode::Dark);
        assert_eq!(active_theme_mode(), ThemeMode::Dark);
        assert_eq!(active_theme_tokens().mode, ThemeMode::Dark);
        set_active_theme_mode(ThemeMode::Light);
        assert_eq!(active_theme_mode(), ThemeMode::Light);
    }
}
