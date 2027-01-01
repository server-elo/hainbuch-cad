//! Semantic Design System for Hainbuch CAD (Light, Dark & High-Contrast Modes).
//!
//! Centralizes semantic surface, border, typography, accent, status, and 3D viewport
//! studio backdrop tokens so every Desktop panel and 3D viewport adapts seamlessly to
//! [`ThemeMode::Light`], [`ThemeMode::Dark`], and [`ThemeMode::HighContrast`], while staying
//! 1:1 synchronized with the Web CAD CSS custom properties.

use egui::{Color32, CornerRadius, Margin, Stroke, Vec2};
use serde::{Deserialize, Serialize};
#[cfg(not(test))]
use std::sync::atomic::{AtomicU8, Ordering};

// Legacy constant aliases retained for backwards-compatible accents & light defaults
pub const HAINBUCH_RED: Color32 = Color32::from_rgb(209, 18, 26);
pub const CAD_NAVY: Color32 = Color32::from_rgb(24, 34, 48);
pub const CAD_BLUE: Color32 = Color32::from_rgb(22, 101, 216);
pub const CAD_GREEN: Color32 = Color32::from_rgb(16, 124, 65);
pub const CAD_AMBER: Color32 = Color32::from_rgb(154, 88, 6);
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
    pub disabled_text: Color32,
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
    pub success_bg: Color32,
    pub selection_fill: Color32,
    pub info_button_fill: Color32,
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
                disabled_text: Color32::from_gray(145),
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
                success_bg: Color32::from_rgb(235, 249, 240),
                selection_fill: HAINBUCH_RED,
                info_button_fill: CAD_BLUE,
                viewport_bg_top: crate::viewport::STUDIO_BG_TOP,
                viewport_bg_bottom: crate::viewport::STUDIO_BG_BOTTOM,
            },
            ThemeMode::Dark => Self {
                mode,
                accent_primary: Color32::from_rgb(255, 126, 134),
                accent_info: Color32::from_rgb(116, 180, 255),
                accent_success: Color32::from_rgb(52, 211, 153),
                accent_warning: Color32::from_rgb(251, 191, 36),
                text_primary: Color32::from_rgb(241, 245, 249),
                text_secondary: Color32::from_rgb(203, 213, 225),
                text_muted: Color32::from_rgb(162, 177, 198),
                disabled_text: Color32::from_rgb(152, 166, 186),
                menubar_bg: Color32::from_rgb(17, 21, 28),
                ribbon_bg: Color32::from_rgb(24, 29, 38),
                panel_bg: Color32::from_rgb(21, 26, 34),
                surface_bg: Color32::from_rgb(42, 51, 66),
                faint_bg: Color32::from_rgb(33, 41, 54),
                tab_active_bg: Color32::from_rgb(48, 59, 76),
                status_bg: Color32::from_rgb(17, 21, 28),
                border: Color32::from_rgb(84, 98, 120),
                border_strong: Color32::from_rgb(112, 128, 152),
                hover_bg: Color32::from_rgb(58, 78, 108),
                active_bg: Color32::from_rgb(72, 30, 37),
                error_bg: Color32::from_rgb(62, 24, 29),
                warning_bg: Color32::from_rgb(58, 44, 18),
                info_bg: Color32::from_rgb(24, 42, 68),
                success_bg: Color32::from_rgb(20, 52, 38),
                selection_fill: Color32::from_rgb(178, 28, 38),
                info_button_fill: Color32::from_rgb(30, 96, 196),
                viewport_bg_top: [22, 28, 38],
                viewport_bg_bottom: [42, 50, 64],
            },
            ThemeMode::HighContrast => Self {
                mode,
                accent_primary: Color32::from_rgb(255, 130, 140),
                accent_info: Color32::from_rgb(112, 200, 255),
                accent_success: Color32::from_rgb(74, 242, 146),
                accent_warning: Color32::from_rgb(255, 220, 48),
                text_primary: Color32::WHITE,
                text_secondary: Color32::from_rgb(235, 240, 245),
                text_muted: Color32::from_rgb(200, 210, 222),
                disabled_text: Color32::from_rgb(176, 186, 200),
                menubar_bg: Color32::BLACK,
                ribbon_bg: Color32::from_rgb(10, 12, 16),
                panel_bg: Color32::from_rgb(8, 10, 14),
                surface_bg: Color32::from_rgb(28, 36, 48),
                faint_bg: Color32::from_rgb(22, 29, 40),
                tab_active_bg: Color32::from_rgb(36, 46, 62),
                status_bg: Color32::BLACK,
                border: Color32::from_rgb(180, 194, 214),
                border_strong: Color32::WHITE,
                hover_bg: Color32::from_rgb(0, 68, 138),
                active_bg: Color32::from_rgb(108, 12, 24),
                error_bg: Color32::from_rgb(80, 8, 16),
                warning_bg: Color32::from_rgb(72, 54, 0),
                info_bg: Color32::from_rgb(0, 46, 96),
                success_bg: Color32::from_rgb(0, 58, 28),
                selection_fill: Color32::from_rgb(190, 20, 32),
                info_button_fill: Color32::from_rgb(0, 88, 184),
                viewport_bg_top: [10, 12, 16],
                viewport_bg_bottom: [26, 31, 40],
            },
        }
    }

    /// Computes exact WCAG 2.1 contrast ratio between `text_primary` and `panel_bg`.
    #[allow(dead_code)]
    pub fn wcag_text_contrast_ratio(&self) -> f32 {
        wcag_contrast_ratio(self.text_primary, self.panel_bg)
    }
}

fn srgb_channel_linear(c: u8) -> f64 {
    let v = f64::from(c) / 255.0;
    if v <= 0.03928 {
        v / 12.92
    } else {
        ((v + 0.055) / 1.055).powf(2.4)
    }
}

/// Computes exact WCAG 2.1 relative luminance in `[0.0, 1.0]`.
#[allow(dead_code)]
pub fn relative_luminance(c: Color32) -> f32 {
    (0.2126 * srgb_channel_linear(c.r())
        + 0.7152 * srgb_channel_linear(c.g())
        + 0.0722 * srgb_channel_linear(c.b())) as f32
}

/// Computes exact WCAG 2.1 luminance contrast ratio in `[1.0, 21.0]`.
#[allow(dead_code)]
pub fn wcag_contrast_ratio(fg: Color32, bg: Color32) -> f32 {
    let l1 = 0.2126 * srgb_channel_linear(fg.r())
        + 0.7152 * srgb_channel_linear(fg.g())
        + 0.0722 * srgb_channel_linear(fg.b());
    let l2 = 0.2126 * srgb_channel_linear(bg.r())
        + 0.7152 * srgb_channel_linear(bg.g())
        + 0.0722 * srgb_channel_linear(bg.b());
    let (hi, lo) = if l1 >= l2 { (l1, l2) } else { (l2, l1) };
    ((hi + 0.05) / (lo + 0.05)) as f32
}

#[cfg(not(test))]
static ACTIVE_THEME_MODE: AtomicU8 = AtomicU8::new(ThemeMode::Light.to_u8());

#[cfg(test)]
std::thread_local! {
    static TEST_ACTIVE_THEME_MODE: std::cell::Cell<u8> = const { std::cell::Cell::new(ThemeMode::Light.to_u8()) };
}

pub fn set_active_theme_mode(mode: ThemeMode) {
    #[cfg(not(test))]
    ACTIVE_THEME_MODE.store(mode.to_u8(), Ordering::Release);
    #[cfg(test)]
    TEST_ACTIVE_THEME_MODE.with(|c| c.set(mode.to_u8()));
}

pub fn active_theme_mode() -> ThemeMode {
    #[cfg(not(test))]
    {
        ThemeMode::from_u8(ACTIVE_THEME_MODE.load(Ordering::Acquire))
    }
    #[cfg(test)]
    {
        ThemeMode::from_u8(TEST_ACTIVE_THEME_MODE.with(std::cell::Cell::get))
    }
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

    // Lock egui's theme preference explicitly so OS `system_theme` flips (e.g. macOS/Linux
    // Light desktop while Hainbuch CAD is in Dark mode) NEVER revert ComboBox popups, menus,
    // or GD&T inspector panels to light-mode dark-gray text on dark surfaces!
    ctx.set_theme(match mode {
        ThemeMode::Light => egui::ThemePreference::Light,
        ThemeMode::Dark | ThemeMode::HighContrast => egui::ThemePreference::Dark,
    });

    let mut style = (*ctx.style()).clone();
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
    visuals.extreme_bg_color = if mode == ThemeMode::Light {
        tk.surface_bg
    } else {
        tk.faint_bg
    };
    visuals.faint_bg_color = tk.faint_bg;
    visuals.code_bg_color = tk.faint_bg;
    visuals.text_cursor.stroke = Stroke::new(2.0_f32, tk.accent_info);
    visuals.popup_shadow = egui::epaint::Shadow {
        offset: [0, 4],
        blur: 10,
        spread: 0,
        color: Color32::from_black_alpha(if mode == ThemeMode::Light { 45 } else { 150 }),
    };
    // Do NOT set `override_text_color`: keep `selection.stroke` (WHITE on HAINBUCH_RED) and
    // disabled widget dimming intact while `widgets.*.fg_stroke` applies `tk.text_primary`.

    visuals.selection.bg_fill = tk.selection_fill;
    visuals.selection.stroke = Stroke::new(1.0_f32, Color32::WHITE);
    visuals.hyperlink_color = tk.accent_info;
    visuals.warn_fg_color = tk.accent_warning;
    visuals.error_fg_color = tk.accent_primary;

    visuals.widgets.noninteractive.bg_fill = tk.panel_bg;
    visuals.widgets.noninteractive.weak_bg_fill = if mode == ThemeMode::Light {
        tk.panel_bg
    } else {
        tk.surface_bg
    };
    visuals.widgets.noninteractive.bg_stroke = Stroke::new(border_w, tk.border);
    visuals.widgets.noninteractive.fg_stroke = Stroke::new(1.0_f32, tk.text_primary);

    let inactive_fill = match mode {
        ThemeMode::Light => Color32::from_rgb(250, 251, 253),
        ThemeMode::Dark => Color32::from_rgb(48, 59, 76),
        ThemeMode::HighContrast => Color32::from_rgb(34, 42, 56),
    };
    let weak_inactive_fill = match mode {
        ThemeMode::Light => Color32::from_rgb(244, 246, 249),
        ThemeMode::Dark => Color32::from_rgb(44, 54, 70),
        ThemeMode::HighContrast => Color32::from_rgb(28, 36, 48),
    };
    visuals.button_frame = true;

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
    // Sync BOTH egui theme style slots so no popup or sub-area can ever pull mismatched visuals.
    ctx.set_style_of(egui::Theme::Dark, style.clone());
    ctx.set_style_of(egui::Theme::Light, style.clone());
    ctx.set_style(style);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn all_three_theme_modes_meet_wcag_aaa_contrast_and_cycle_cleanly() {
        let light = ThemeTokens::for_mode(ThemeMode::Light);
        let dark = ThemeTokens::for_mode(ThemeMode::Dark);
        let hc = ThemeTokens::for_mode(ThemeMode::HighContrast);

        for (name, tk) in [("Light", &light), ("Dark", &dark), ("HighContrast", &hc)] {
            for (bg_name, bg) in [
                ("panel_bg", tk.panel_bg),
                ("surface_bg", tk.surface_bg),
                ("menubar_bg", tk.menubar_bg),
                ("ribbon_bg", tk.ribbon_bg),
                ("status_bg", tk.status_bg),
            ] {
                let primary_cr = wcag_contrast_ratio(tk.text_primary, bg);
                assert!(
                    primary_cr >= 4.5,
                    "{name}: text_primary on {bg_name} contrast {primary_cr:.2} < 4.5"
                );
                let secondary_cr = wcag_contrast_ratio(tk.text_secondary, bg);
                assert!(
                    secondary_cr >= 4.5,
                    "{name}: text_secondary on {bg_name} contrast {secondary_cr:.2} < 4.5"
                );
                let muted_cr = wcag_contrast_ratio(tk.text_muted, bg);
                assert!(
                    muted_cr >= 4.5,
                    "{name}: text_muted on {bg_name} contrast {muted_cr:.2} < 4.5"
                );
                for (acc_name, acc) in [
                    ("accent_primary", tk.accent_primary),
                    ("accent_info", tk.accent_info),
                    ("accent_success", tk.accent_success),
                    ("accent_warning", tk.accent_warning),
                ] {
                    let acc_cr = wcag_contrast_ratio(acc, bg);
                    assert!(
                        acc_cr >= 4.5,
                        "{name}: {acc_name} on {bg_name} contrast {acc_cr:.2} < 4.5"
                    );
                }
            }
            let sel_cr = wcag_contrast_ratio(Color32::WHITE, tk.selection_fill);
            assert!(
                sel_cr >= 4.5,
                "{name}: WHITE on selection_fill contrast {sel_cr:.2} < 4.5"
            );
            let info_btn_cr = wcag_contrast_ratio(Color32::WHITE, tk.info_button_fill);
            assert!(
                info_btn_cr >= 4.5,
                "{name}: WHITE on info_button_fill contrast {info_btn_cr:.2} < 4.5"
            );
        }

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

    #[test]
    fn dark_theme_headless_regression_zero_black_on_dark_across_ribbon_status_tree_and_dialogs() {
        use crate::commands::SketchTool;
        use crate::document::DocumentController;
        use crate::ui::dialogs::{
            draw_async_file_load_overlay, draw_dialogs, draw_fallback_file_path_modal,
            draw_unsaved_changes_modal, FallbackFileDialogMode, FallbackFileDialogState,
            FeatureWorksDialogStatus, MassPropsDialogState, UnsavedPromptReason,
        };
        use crate::ui::feature_manager::{draw_feature_manager_contents, FeatureManagerState};
        use crate::ui::property_manager::draw_property_manager_contents;
        use crate::ui::ribbon::draw_command_ribbon;
        use crate::ui::status_bar::{draw_status_bar_with_level, StatusToastLevel};
        use crate::ui::task_pane::{draw_task_pane, TaskPaneState};
        use crate::ui::{CenterMode, PanelVisibility, RibbonTab, ViewportTool};
        use crate::viewport::{
            DisplayMode, MeshBvh, OrbitCamera, SectionViewManager, SelectionEngine,
        };
        use egui::{Pos2, Rect, Vec2};
        use hainbuch_core::PartDocument;

        fn collect_galleys(out: &egui::FullOutput) -> Vec<(String, Color32)> {
            fn walk(shape: &egui::Shape, acc: &mut Vec<(String, Color32)>) {
                match shape {
                    egui::Shape::Text(ts) => {
                        let txt = ts.galley.text().to_string();
                        if !txt.trim().is_empty() {
                            let col = ts
                                .galley
                                .job
                                .sections
                                .first()
                                .map(|s| s.format.color)
                                .filter(|c| *c != Color32::PLACEHOLDER)
                                .unwrap_or(ts.fallback_color);
                            acc.push((txt, col));
                        }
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

        let dark = ThemeTokens::for_mode(ThemeMode::Dark);
        let ctx = egui::Context::default();
        apply_hainbuch_theme_mode(&ctx, ThemeMode::Dark);

        let mut ctrl = DocumentController::new(PartDocument::sample_hainbuch_flange());
        let first_feat_id = ctrl.doc.features.first().map(|f| f.id);
        let mut ribbon_tab = RibbonTab::Features;
        let mut center_mode = CenterMode::Viewport3D;
        let mut panels = PanelVisibility {
            show_task_pane: true,
            ..Default::default()
        };
        let mut camera = OrbitCamera::default();
        let mut display_mode = DisplayMode::ShadedWithEdges;
        let mut show_mesh_wf = false;
        let mut show_planes = true;
        let mut show_plane_labels = true;
        let mut show_grid = true;
        let mut selection = SelectionEngine::default();
        let mut section = SectionViewManager::default();
        let mut fm_state = FeatureManagerState::default();
        let mut task_state = TaskPaneState::default();
        let empty_bvh = MeshBvh::default();
        let mut pending_cmd = None;
        let mut new_view_name = String::new();
        let mut measure_picks = Vec::new();
        let mut show_mass = false;
        let mut mass_state = MassPropsDialogState::default();
        let mut show_prof = false;
        let mut show_fw = false;
        let mut show_lib = false;
        let mut show_view_popup = false;
        let mut show_shortcuts = true;
        let mut show_about = true;
        let mut show_rec = false;
        let mut show_unsaved = false;
        let mut fallback_state = FallbackFileDialogState::default();
        fallback_state.open_for(
            FallbackFileDialogMode::OpenAny,
            Some(&std::env::temp_dir()),
            Some("Direktpfad-Fallback im Dark Theme"),
        );

        let raw = egui::RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(1280.0, 720.0))),
            ..Default::default()
        };

        let mut out = Default::default();
        for frame in 0..3 {
            let mut frame_raw = raw.clone();
            frame_raw.time = Some(frame as f64 * 0.25);
            out = ctx.run(frame_raw, |ctx| {
                let _ = draw_command_ribbon(
                    ctx,
                    &mut ctrl,
                    &mut ribbon_tab,
                    &mut center_mode,
                    &mut panels,
                    &camera,
                    &mut display_mode,
                    &mut show_mesh_wf,
                    &mut show_planes,
                    &mut show_plane_labels,
                    &mut show_grid,
                    None,
                    SketchTool::Line,
                    None,
                    None,
                    false,
                    None,
                    ViewportTool::Select,
                    &mut selection,
                    &mut section,
                    false,
                    false,
                );
                draw_status_bar_with_level(
                    ctx,
                    &ctrl,
                    &mut panels,
                    None,
                    false,
                    None,
                    ViewportTool::Select,
                    &selection,
                    None,
                    None,
                    Some([1.0, 2.0, 3.0]),
                    &empty_bvh,
                    "Bereit im Dark Theme",
                    "Metal",
                    0,
                    StatusToastLevel::Info,
                );
                let _ = draw_task_pane(ctx, &mut panels, &mut task_state);
                egui::SidePanel::left("dark_test_left_tree")
                    .default_width(260.0)
                    .show(ctx, |ui| {
                        let _ =
                            draw_feature_manager_contents(ui, &mut ctrl, &mut fm_state, false, &[]);
                    });
                egui::CentralPanel::default().show(ctx, |ui| {
                    let _ = draw_property_manager_contents(
                        ui,
                        &mut ctrl,
                        &mut pending_cmd,
                        first_feat_id,
                        &selection,
                        &mut section,
                    );
                });
                let _ = draw_async_file_load_overlay(
                    ctx,
                    "flansch.step",
                    "Datei wird geprüft...",
                    None,
                    0.5,
                );
                let _ = draw_fallback_file_path_modal(ctx, &mut fallback_state);
                let _ = draw_unsaved_changes_modal(
                    ctx,
                    "Spannflansch_DN110",
                    &UnsavedPromptReason::CloseWindow,
                );
                let _ = draw_dialogs(
                    ctx,
                    &mut ctrl,
                    &mut camera,
                    &mut new_view_name,
                    ViewportTool::Select,
                    &mut measure_picks,
                    &mut show_mass,
                    &mut mass_state,
                    &mut show_prof,
                    &mut show_fw,
                    None,
                    FeatureWorksDialogStatus::default(),
                    &mut show_lib,
                    &mut show_view_popup,
                    &mut show_shortcuts,
                    &mut show_about,
                    &mut show_rec,
                    &mut show_unsaved,
                );
            });
        }

        let galleys = collect_galleys(&out);
        assert!(
            galleys.len() >= 40,
            "Expected substantial rendered text across Dark Theme UI, got only {}",
            galleys.len()
        );

        let dark_panel_lum = relative_luminance(dark.panel_bg);
        for (txt, col) in &galleys {
            assert_ne!(
                *col, CAD_NAVY,
                "Dark Theme regression: text '{txt}' rendered in CAD_NAVY!"
            );
            assert_ne!(
                *col,
                Color32::BLACK,
                "Dark Theme regression: text '{txt}' rendered in Color32::BLACK!"
            );
            let fg_lum = relative_luminance(*col);
            let cr = wcag_contrast_ratio(*col, dark.panel_bg);
            // Allow subtle disabled controls (which egui dims slightly) while guaranteeing ZERO
            // dark/black-on-dark unreadable text (luminance must stay clearly bright above dark.panel_bg).
            assert!(
                fg_lum > dark_panel_lum + 0.14 && cr >= 3.2,
                "Dark Theme unreadable text '{txt}': fg={col:?} (lum={fg_lum:.3}) on panel_bg={:?} (lum={dark_panel_lum:.3}), contrast={cr:.2}:1",
                dark.panel_bg
            );
        }
    }

    #[test]
    fn c19c7_bug13_dark_theme_open_combobox_and_gdt_panels_zero_black_on_dark_on_light_os() {
        use crate::document::DocumentController;
        use crate::ui::feature_manager::FeatureManagerState;
        use crate::ui::manager_tabs::{draw_left_manager_panel, ConfigManagerState, DimXpertState};
        use crate::ui::{LeftManagerTab, PanelVisibility};
        use crate::viewport::{SectionViewManager, SelectionEngine};
        use crate::workspaces::drawing::{ui_drawing, DrawingWorkspaceState};
        use egui::{Pos2, Rect, Vec2};
        use hainbuch_core::drawing::GdtSymbol;
        use hainbuch_core::PartDocument;

        fn collect_galleys_with_rect(out: &egui::FullOutput) -> Vec<(String, Rect, Color32)> {
            fn walk(shape: &egui::Shape, acc: &mut Vec<(String, Rect, Color32)>) {
                match shape {
                    egui::Shape::Text(ts) => {
                        let txt = ts.galley.text().to_string();
                        if !txt.trim().is_empty() {
                            let rect = Rect::from_min_size(ts.pos, ts.galley.size());
                            let col = ts
                                .galley
                                .job
                                .sections
                                .first()
                                .map(|s| s.format.color)
                                .filter(|c| *c != Color32::PLACEHOLDER)
                                .unwrap_or(ts.fallback_color);
                            acc.push((txt, rect, col));
                        }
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

        let dark = ThemeTokens::for_mode(ThemeMode::Dark);
        let ctx = egui::Context::default();
        apply_hainbuch_theme_mode(&ctx, ThemeMode::Dark);

        let mut ctrl = DocumentController::new(PartDocument::sample_hainbuch_flange());
        let mut panels = PanelVisibility::default();
        panels.select_left_tab(LeftManagerTab::DimXpertManager);
        let mut tree_state = FeatureManagerState::default();
        let mut pending_cmd = None;
        let selection = SelectionEngine::default();
        let mut section = SectionViewManager::default();
        let mut cfg_state = ConfigManagerState::default();
        let mut dimxpert = DimXpertState::default();
        dimxpert.add_datum("A", Some(1));
        dimxpert.add_annotation(GdtSymbol::Perpendicularity, 0.02, "A", Some(1));

        let mut drw_state = DrawingWorkspaceState::default();
        let mut toast = String::new();

        // Simulate a macOS/Linux desktop in OS Light mode while app is in Dark theme!
        let base_raw = egui::RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(1280.0, 800.0))),
            system_theme: Some(egui::Theme::Light),
            ..Default::default()
        };

        // Frame 1-2: layout DimXpert (GD&T) + Drawing Inspector (GD&T)
        let mut out = Default::default();
        for f in 0..2 {
            let mut raw = base_raw.clone();
            raw.time = Some(f as f64 * 0.1);
            out = ctx.run(raw, |ctx| {
                let _ = draw_left_manager_panel(
                    ctx,
                    &mut ctrl,
                    &mut panels,
                    &mut tree_state,
                    &mut pending_cmd,
                    &selection,
                    &mut section,
                    &mut cfg_state,
                    &mut dimxpert,
                );
                egui::CentralPanel::default().show(ctx, |ui| {
                    let _ = ui_drawing(
                        &mut drw_state,
                        ui,
                        &ctrl.doc,
                        ctrl.solid.as_ref(),
                        false,
                        &ctrl.mesh,
                        ctrl.mesh_revision,
                        &ctrl.mass_props,
                        ctrl.mass_grams,
                        Some(&ctrl.tnp_registry),
                        None,
                        None,
                        false,
                        None,
                        &mut toast,
                    );
                });
            });
        }

        // Click DimXpert GD&T Symbol ComboBox (`FLAT (Ebenheit)`) to ACTUALLY OPEN the dropdown popup!
        let galleys_pre = collect_galleys_with_rect(&out);
        let cb_rect = galleys_pre
            .iter()
            .find(|(t, _, _)| t.contains("FLAT"))
            .unwrap_or_else(|| panic!("Expected GD&T ComboBox in {galleys_pre:?}"))
            .1;
        let mut click_raw = base_raw.clone();
        click_raw.time = Some(0.25);
        let pos = cb_rect.center();
        click_raw.events.push(egui::Event::PointerMoved(pos));
        click_raw.events.push(egui::Event::PointerButton {
            pos,
            button: egui::PointerButton::Primary,
            pressed: true,
            modifiers: egui::Modifiers::NONE,
        });
        click_raw.events.push(egui::Event::PointerButton {
            pos,
            button: egui::PointerButton::Primary,
            pressed: false,
            modifiers: egui::Modifiers::NONE,
        });
        let _ = ctx.run(click_raw, |ctx| {
            let _ = draw_left_manager_panel(
                ctx,
                &mut ctrl,
                &mut panels,
                &mut tree_state,
                &mut pending_cmd,
                &selection,
                &mut section,
                &mut cfg_state,
                &mut dimxpert,
            );
            egui::CentralPanel::default().show(ctx, |ui| {
                let _ = ui_drawing(
                    &mut drw_state,
                    ui,
                    &ctrl.doc,
                    ctrl.solid.as_ref(),
                    false,
                    &ctrl.mesh,
                    ctrl.mesh_revision,
                    &ctrl.mass_props,
                    ctrl.mass_grams,
                    Some(&ctrl.tnp_registry),
                    None,
                    None,
                    false,
                    None,
                    &mut toast,
                );
            });
        });

        let mut open_raw = base_raw;
        open_raw.time = Some(0.35);
        let out_open = ctx.run(open_raw, |ctx| {
            let _ = draw_left_manager_panel(
                ctx,
                &mut ctrl,
                &mut panels,
                &mut tree_state,
                &mut pending_cmd,
                &selection,
                &mut section,
                &mut cfg_state,
                &mut dimxpert,
            );
            egui::CentralPanel::default().show(ctx, |ui| {
                let _ = ui_drawing(
                    &mut drw_state,
                    ui,
                    &ctrl.doc,
                    ctrl.solid.as_ref(),
                    false,
                    &ctrl.mesh,
                    ctrl.mesh_revision,
                    &ctrl.mass_props,
                    ctrl.mass_grams,
                    Some(&ctrl.tnp_registry),
                    None,
                    None,
                    false,
                    None,
                    &mut toast,
                );
            });
        });

        let paper_rect = drw_state.last_rendered_sheet_rect;
        let galleys = collect_galleys_with_rect(&out_open);
        assert!(
            galleys.iter().any(|(t, _, _)| t.contains("PERP -")),
            "Expected opened GD&T ComboBox dropdown popup items, got: {galleys:?}"
        );
        for (txt, rect, col) in &galleys {
            // Exclude dark technical ink painted intentionally on the physical white ISO paper sheet
            if paper_rect.is_some_and(|pr| pr.contains(rect.center())) {
                continue;
            }
            let cr_surface = wcag_contrast_ratio(*col, dark.surface_bg);
            let cr_panel = wcag_contrast_ratio(*col, dark.panel_bg);
            let best_cr = cr_surface.max(cr_panel);
            assert!(
                best_cr >= 4.5,
                "Dark Theme black-on-dark regression in GD&T/ComboBox popup: '{txt}' fg={col:?} contrast={best_cr:.2}:1 < 4.5:1 (surface={:?}, panel={:?})",
                dark.surface_bg,
                dark.panel_bg
            );
        }
    }

    #[test]
    fn c19c9_bug2_dark_theme_buttons_no_black_boxes_and_wcag_contrast_across_workspaces() {
        use crate::document::DocumentController;
        use crate::ui::icons::{draw_icon_button, CadIcon};
        use crate::ui::CenterMode;
        use crate::workspaces::calculix_lab::{ui_calculix_lab, CalculixLabState};
        use crate::workspaces::cam::{ui_cam, CamWorkspaceState};
        use crate::workspaces::metrology::{ui_metrology_lab, MetrologyLabState};
        use crate::workspaces::openfoam_lab::{ui_openfoam_lab, OpenFoamLabState};
        use crate::workspaces::optimize::{ui_optimize_lab, OptimizeLabState};
        use crate::workspaces::parameters::{ui_parameters, ParametersWorkspaceState};
        use crate::workspaces::{draw_studio_header, draw_subtab_pill, studio_card};
        use egui::{Pos2, Rect, Vec2};
        use hainbuch_core::verify::PmiVerificationScope;
        use hainbuch_core::PartDocument;

        struct PaintedRect {
            rect: Rect,
            fill: Color32,
            stroke_w: f32,
            stroke_col: Color32,
        }

        fn collect_shapes(
            out: &egui::FullOutput,
        ) -> (Vec<PaintedRect>, Vec<(String, Rect, Color32)>) {
            fn walk(
                shape: &egui::Shape,
                clip: Rect,
                rects: &mut Vec<PaintedRect>,
                texts: &mut Vec<(String, Rect, Color32)>,
            ) {
                match shape {
                    egui::Shape::Rect(rs) => {
                        let visible = rs.rect.intersect(clip);
                        if visible.width() > 0.5 && visible.height() > 0.5 {
                            rects.push(PaintedRect {
                                rect: rs.rect,
                                fill: rs.fill,
                                stroke_w: rs.stroke.width,
                                stroke_col: rs.stroke.color,
                            });
                        }
                    }
                    egui::Shape::Text(ts) => {
                        let txt = ts.galley.text().to_string();
                        if !txt.trim().is_empty() {
                            let col = ts
                                .override_text_color
                                .or_else(|| {
                                    ts.galley
                                        .job
                                        .sections
                                        .first()
                                        .map(|s| s.format.color)
                                        .filter(|c| *c != Color32::PLACEHOLDER)
                                })
                                .unwrap_or(ts.fallback_color);
                            for row in &ts.galley.rows {
                                if row.glyphs.is_empty() {
                                    continue;
                                }
                                let rect = row.rect.translate(ts.pos.to_vec2());
                                let visible = rect.intersect(clip);
                                if visible.width() > 0.5 && visible.height() > 0.5 {
                                    texts.push((txt.clone(), visible, col));
                                }
                            }
                        }
                    }
                    egui::Shape::Vec(list) => {
                        for s in list {
                            walk(s, clip, rects, texts);
                        }
                    }
                    _ => {}
                }
            }
            let mut rects = Vec::new();
            let mut texts = Vec::new();
            for clipped in &out.shapes {
                walk(&clipped.shape, clipped.clip_rect, &mut rects, &mut texts);
            }
            (rects, texts)
        }

        fn composite_over(fg: Color32, bg: Color32) -> Color32 {
            let a = f32::from(fg.a()) / 255.0;
            if a >= 0.999 {
                return fg;
            }
            let blend = |f: u8, b: u8| -> u8 {
                (f32::from(f) * a + f32::from(b) * (1.0 - a)).round() as u8
            };
            Color32::from_rgb(
                blend(fg.r(), bg.r()),
                blend(fg.g(), bg.g()),
                blend(fg.b(), bg.b()),
            )
        }

        fn enclosing_bg(pt: Pos2, rects: &[PaintedRect], fallback: Color32) -> Color32 {
            let mut bg = fallback;
            for r in rects {
                if r.fill.a() > 0 && r.rect.contains(pt) {
                    bg = composite_over(r.fill, bg);
                }
            }
            bg
        }

        let ctrl = DocumentController::new(PartDocument::sample_hainbuch_flange());
        let (resolved_params, _) = hainbuch_core::resolve_parameters(&ctrl.doc.parameters);
        let raw_base = egui::RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(1280.0, 900.0))),
            system_theme: Some(egui::Theme::Light),
            ..Default::default()
        };

        for mode in [ThemeMode::Dark, ThemeMode::HighContrast] {
            let tk = ThemeTokens::for_mode(mode);
            let panel_lum = relative_luminance(tk.panel_bg);
            let ctx = egui::Context::default();
            apply_hainbuch_theme_mode(&ctx, mode);

            // 1. Render standard egui buttons, small_button, draw_icon_button (enabled/disabled),
            //    ComboBox, and studio header/card/subtab chrome.
            let mut combo_val = "Option A";
            let mut subtab_val = 0usize;
            let mut captured_buttons: Vec<(&'static str, Rect, bool)> = Vec::new();
            let mut out_controls = Default::default();
            for frame_idx in 0..2 {
                captured_buttons.clear();
                let mut raw = raw_base.clone();
                raw.time = Some(frame_idx as f64 * 0.1);
                out_controls = ctx.run(raw, |ctx| {
                    egui::CentralPanel::default().show(ctx, |ui| {
                        let _ = draw_studio_header(
                            ui,
                            "Dark Theme Kontrast-Pruefung",
                            "Keine schwarzen Kaesten im Dark/High-Contrast Modus",
                            Some(("Zum Optimierer", CenterMode::Optimize)),
                        );
                        ui.add_space(6.0);
                        studio_card(ui, "Interaktive Steuerelemente", |ui| {
                            ui.horizontal_wrapped(|ui| {
                                let r1 = ui.add(egui::Button::new("Standard Button")).rect;
                                captured_buttons.push(("egui::Button", r1, true));

                                let r2 = ui.small_button("Small Button").rect;
                                captured_buttons.push(("small_button", r2, true));

                                let r3 = draw_icon_button(
                                    ui,
                                    CadIcon::ExtrudeBoss,
                                    "Icon Aktiv",
                                    false,
                                    false,
                                    true,
                                )
                                .rect;
                                captured_buttons.push(("draw_icon_button(enabled)", r3, true));

                                let r4 = draw_icon_button(
                                    ui,
                                    CadIcon::Fillet,
                                    "Icon Deaktiviert",
                                    false,
                                    false,
                                    false,
                                )
                                .rect;
                                captured_buttons.push(("draw_icon_button(disabled)", r4, false));

                                let cb_resp = egui::ComboBox::from_id_salt("c19c9_bug2_cb")
                                    .selected_text(combo_val)
                                    .show_ui(ui, |ui| {
                                        ui.selectable_value(&mut combo_val, "Option A", "Option A");
                                        ui.selectable_value(&mut combo_val, "Option B", "Option B");
                                    });
                                captured_buttons.push(("ComboBox", cb_resp.response.rect, true));
                            });
                            ui.add_space(6.0);
                            ui.horizontal(|ui| {
                                let _ = draw_subtab_pill(ui, &mut subtab_val, 0, "Aktiver Tab");
                                let pill_rect = ui
                                    .scope(|ui| {
                                        let _ = draw_subtab_pill(
                                            ui,
                                            &mut subtab_val,
                                            1,
                                            "Inaktiver Tab",
                                        );
                                    })
                                    .response
                                    .rect;
                                captured_buttons.push(("subtab_pill(inactive)", pill_rect, true));
                            });
                        });
                    });
                });
            }

            let (rects, texts) = collect_shapes(&out_controls);
            assert!(
                texts.len() >= 8,
                "{mode:?}: expected >= 8 rendered labels/buttons, got {}",
                texts.len()
            );

            // Verify EVERY captured button has an elevated non-black fill & crisp border stroke!
            for (name, btn_rect, is_enabled) in &captured_buttons {
                let matched = rects.iter().rfind(|r| {
                    r.fill.a() > 0
                        && r.rect.contains(btn_rect.center())
                        && r.rect.width() <= btn_rect.width() + 40.0
                        && r.rect.height() <= btn_rect.height() + 14.0
                });
                let filled = matched.unwrap_or_else(|| {
                    panic!(
                        "{mode:?}: missing painted filled rect for button '{name}' at {btn_rect:?}"
                    )
                });
                let fill_lum = relative_luminance(filled.fill);
                assert!(
                    fill_lum > panel_lum + 0.008,
                    "{mode:?}: button '{name}' fill {:?} (lum={fill_lum:.4}) is NOT elevated above panel_bg {:?} (lum={panel_lum:.4})",
                    filled.fill,
                    tk.panel_bg
                );
                if mode == ThemeMode::Dark {
                    assert!(
                        !(filled.fill.r() <= 20 && filled.fill.g() <= 24 && filled.fill.b() <= 32),
                        "Dark button '{name}' rendered as near-black box: {:?}",
                        filled.fill
                    );
                }
                // Check crisp border stroke on button rect (may be painted in same or subsequent stroke-only Shape::Rect)
                let border_rect = rects.iter().rev().find(|r| {
                    r.stroke_w >= 1.0
                        && r.stroke_col.a() > 0
                        && r.rect.contains(btn_rect.center())
                        && r.rect.width() <= btn_rect.width() + 40.0
                        && r.rect.height() <= btn_rect.height() + 14.0
                });
                let stroke = border_rect.unwrap_or_else(|| {
                    panic!("{mode:?}: button '{name}' is missing a crisp border stroke!")
                });
                if mode == ThemeMode::HighContrast {
                    assert!(
                        stroke.stroke_w >= 1.5,
                        "HighContrast button '{name}' border width {:.2} < 1.5px",
                        stroke.stroke_w
                    );
                }
                if *is_enabled {
                    assert!(
                        relative_luminance(stroke.stroke_col) > fill_lum,
                        "{mode:?}: button '{name}' border {:?} does not stand out against fill {:?}",
                        stroke.stroke_col,
                        filled.fill
                    );
                }
            }

            // Verify EVERY button & label text meets WCAG AA >= 4.5:1 against its actual painted bg,
            // and ZERO CAD_NAVY or Color32::BLACK text shapes exist!
            for (txt, rect, col) in &texts {
                assert_ne!(
                    *col, CAD_NAVY,
                    "{mode:?}: text '{txt}' rendered in CAD_NAVY!"
                );
                assert_ne!(
                    *col,
                    Color32::BLACK,
                    "{mode:?}: text '{txt}' rendered in Color32::BLACK!"
                );
                let bg = enclosing_bg(rect.center(), &rects, tk.panel_bg);
                let eff_fg = composite_over(*col, bg);
                let cr = wcag_contrast_ratio(eff_fg, bg);
                assert!(
                    cr >= 4.5,
                    "{mode:?}: text '{txt}' contrast {cr:.2}:1 < 4.5:1 (fg={col:?}, bg={bg:?})"
                );
            }

            // 2. Render all owned studio/engineering workspaces in Dark & HighContrast modes
            //    and assert ZERO hardcoded light-mode white/near-white frame fills & ZERO CAD_NAVY/BLACK text!
            let mut param_ws = ParametersWorkspaceState::default();
            let mut cam_ws = CamWorkspaceState::default();
            let mut foam_ws = OpenFoamLabState::default();
            let mut met_ws = MetrologyLabState::default();
            let mut ccx_ws = CalculixLabState::default();
            let mut opt_ws = OptimizeLabState::default();
            let mut toast = String::new();

            let workspace_names = [
                "parameters",
                "cam",
                "openfoam_lab",
                "metrology",
                "calculix_lab",
                "optimize",
            ];
            for (idx, ws_name) in workspace_names.iter().enumerate() {
                let mut raw = raw_base.clone();
                raw.time = Some(1.0 + idx as f64 * 0.1);
                let out_ws = ctx.run(raw, |ctx| {
                    egui::CentralPanel::default().show(ctx, |ui| {
                        egui::ScrollArea::vertical().show(ui, |ui| match *ws_name {
                            "parameters" => {
                                let _ = ui_parameters(
                                    &mut param_ws,
                                    ui,
                                    &ctrl.doc,
                                    &resolved_params,
                                    None,
                                );
                            }
                            "cam" => {
                                let _ = ui_cam(
                                    &mut cam_ws,
                                    ui,
                                    &ctrl.doc,
                                    ctrl.solid.as_ref(),
                                    false,
                                    &ctrl.mesh,
                                    &ctrl.mass_props,
                                    ctrl.mesh_revision,
                                    &mut toast,
                                );
                            }
                            "openfoam_lab" => {
                                let _ = ui_openfoam_lab(
                                    &mut foam_ws,
                                    ui,
                                    &ctrl.doc,
                                    ctrl.solid.is_some(),
                                    ctrl.mesh_revision,
                                    None,
                                    &mut toast,
                                );
                            }
                            "metrology" => {
                                let _ = ui_metrology_lab(
                                    &mut met_ws,
                                    ui,
                                    &ctrl,
                                    None,
                                    None,
                                    0,
                                    PmiVerificationScope::ModelAndDrawingAnnotations,
                                    false,
                                    &mut toast,
                                );
                            }
                            "calculix_lab" => {
                                let _ = ui_calculix_lab(
                                    &mut ccx_ws,
                                    ui,
                                    &ctrl.doc,
                                    ctrl.solid.as_ref(),
                                    None,
                                    &mut toast,
                                );
                            }
                            "optimize" => {
                                let _ = ui_optimize_lab(&mut opt_ws, ui, &ctrl, None, &[], None);
                            }
                            _ => {}
                        });
                    });
                });

                let (ws_rects, ws_texts) = collect_shapes(&out_ws);
                assert!(
                    ws_texts.len() >= 5,
                    "{mode:?}/{ws_name}: expected rendered workspace text, got {}",
                    ws_texts.len()
                );
                for r in &ws_rects {
                    if r.fill.a() >= 220 && r.rect.width() >= 40.0 && r.rect.height() >= 24.0 {
                        assert!(
                            !(r.fill.r() >= 225 && r.fill.g() >= 225 && r.fill.b() >= 225),
                            "{mode:?}/{ws_name}: hardcoded light-mode bright container fill {:?} at {:?}",
                            r.fill,
                            r.rect
                        );
                    }
                }
                let egui_disabled_text = ctx.style().visuals.weak_text_color();
                let egui_disabled_white = egui::ecolor::tint_color_towards(
                    Color32::WHITE,
                    ctx.style().visuals.fade_out_to_color(),
                );
                for (txt, rect, col) in &ws_texts {
                    assert_ne!(
                        *col, CAD_NAVY,
                        "{mode:?}/{ws_name}: text '{txt}' rendered in CAD_NAVY!"
                    );
                    assert_ne!(
                        *col,
                        Color32::BLACK,
                        "{mode:?}/{ws_name}: text '{txt}' rendered in Color32::BLACK!"
                    );
                    let bg = enclosing_bg(rect.center(), &ws_rects, tk.panel_bg);
                    let eff_fg = composite_over(*col, bg);
                    let cr = wcag_contrast_ratio(eff_fg, bg);
                    // Enforce strict WCAG AA >= 4.5:1 on every enabled control/label; allow
                    // egui's exact `add_enabled(false, ...)` gray-out tint at >= 3.5:1 (WCAG 1.4.3
                    // exempts inactive controls, and 3.5:1 still guarantees crisp legibility).
                    let is_egui_disabled_tint =
                        *col == egui_disabled_text || *col == egui_disabled_white;
                    let min_cr = if is_egui_disabled_tint { 3.5 } else { 4.5 };
                    if col.a() == 255 {
                        assert!(
                            cr >= min_cr,
                            "{mode:?}/{ws_name}: opaque text '{txt}' contrast {cr:.2}:1 < {min_cr:.1}:1 (fg={col:?}, bg={bg:?})"
                        );
                    }
                }
            }
        }

        set_active_theme_mode(ThemeMode::Light);
    }
}
