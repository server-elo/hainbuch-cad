//! Unified Hainbuch CAD Neutral-Gray/White & HAINBUCH-Red CAD UI Theme.

use egui::{Color32, CornerRadius, Margin, Stroke, Vec2};

pub const HAINBUCH_RED: Color32 = Color32::from_rgb(209, 18, 26);
pub const CAD_NAVY: Color32 = Color32::from_rgb(24, 34, 48);
pub const CAD_BLUE: Color32 = Color32::from_rgb(22, 101, 216);
pub const CAD_GREEN: Color32 = Color32::from_rgb(16, 124, 65);
pub const CAD_AMBER: Color32 = Color32::from_rgb(186, 114, 12);
pub const CAD_GOLD: Color32 = Color32::from_rgb(214, 158, 18);
pub const CAD_MUTED: Color32 = Color32::from_gray(102);

// Authentic Hainbuch CAD neutral-gray/white desktop surface palette
pub const SW_MENUBAR_BG: Color32 = Color32::from_rgb(240, 242, 245);
pub const SW_RIBBON_BG: Color32 = Color32::from_rgb(248, 249, 251);
pub const SW_PANEL_BG: Color32 = Color32::from_rgb(246, 247, 249);
pub const SW_SURFACE_WHITE: Color32 = Color32::from_rgb(255, 255, 255);
pub const SW_BORDER: Color32 = Color32::from_rgb(208, 213, 221);
pub const SW_TAB_ACTIVE_BG: Color32 = Color32::from_rgb(255, 255, 255);
pub const SW_STATUS_BG: Color32 = Color32::from_rgb(242, 244, 247);

pub fn apply_hainbuch_theme(ctx: &egui::Context) {
    let mut style = (*ctx.style()).clone();
    style.spacing.item_spacing = Vec2::new(6.0, 4.0);
    style.spacing.button_padding = Vec2::new(7.0, 3.5);
    style.spacing.window_margin = Margin::same(8);

    let mut visuals = egui::Visuals::light();
    visuals.panel_fill = SW_PANEL_BG;
    visuals.window_fill = SW_SURFACE_WHITE;
    visuals.window_stroke = Stroke::new(1.0_f32, SW_BORDER);
    visuals.extreme_bg_color = SW_SURFACE_WHITE;
    visuals.faint_bg_color = Color32::from_rgb(239, 242, 246);

    visuals.selection.bg_fill = HAINBUCH_RED;
    visuals.selection.stroke = Stroke::new(1.0_f32, Color32::WHITE);

    visuals.widgets.noninteractive.bg_fill = SW_PANEL_BG;
    visuals.widgets.noninteractive.bg_stroke = Stroke::new(1.0_f32, SW_BORDER);
    visuals.widgets.noninteractive.fg_stroke = Stroke::new(1.0_f32, CAD_NAVY);

    visuals.widgets.inactive.bg_fill = Color32::from_rgb(250, 251, 253);
    visuals.widgets.inactive.weak_bg_fill = Color32::from_rgb(244, 246, 249);
    visuals.widgets.inactive.bg_stroke = Stroke::new(1.0_f32, SW_BORDER);
    visuals.widgets.inactive.corner_radius = CornerRadius::same(3);

    visuals.widgets.hovered.bg_fill = Color32::from_rgb(232, 240, 254);
    visuals.widgets.hovered.weak_bg_fill = Color32::from_rgb(232, 240, 254);
    visuals.widgets.hovered.bg_stroke = Stroke::new(1.0_f32, CAD_BLUE);
    visuals.widgets.hovered.corner_radius = CornerRadius::same(3);

    visuals.widgets.active.bg_fill = Color32::from_rgb(253, 236, 237);
    visuals.widgets.active.weak_bg_fill = Color32::from_rgb(253, 236, 237);
    visuals.widgets.active.bg_stroke = Stroke::new(1.0_f32, HAINBUCH_RED);
    visuals.widgets.active.corner_radius = CornerRadius::same(3);

    style.visuals = visuals;
    ctx.set_style(style);
}
