//! Unified Industrial White & Hainbuch Red CAD UI Theme.

use egui::{Color32, CornerRadius, Stroke};

pub const HAINBUCH_RED: Color32 = Color32::from_rgb(209, 18, 26);
pub const CAD_NAVY: Color32 = Color32::from_rgb(22, 34, 52);
pub const CAD_BLUE: Color32 = Color32::from_rgb(22, 101, 216);
pub const CAD_GREEN: Color32 = Color32::from_rgb(16, 124, 65);
pub const CAD_AMBER: Color32 = Color32::from_rgb(186, 114, 12);
pub const CAD_MUTED: Color32 = Color32::from_gray(105);

pub fn apply_hainbuch_theme(ctx: &egui::Context) {
    let mut visuals = egui::Visuals::light();
    visuals.panel_fill = Color32::from_rgb(252, 253, 255);
    visuals.window_fill = Color32::from_rgb(255, 255, 255);
    visuals.extreme_bg_color = Color32::from_rgb(245, 247, 250);
    visuals.selection.bg_fill = HAINBUCH_RED;
    visuals.selection.stroke = Stroke::new(1.0_f32, Color32::WHITE);
    visuals.widgets.inactive.corner_radius = CornerRadius::same(4);
    visuals.widgets.hovered.corner_radius = CornerRadius::same(4);
    visuals.widgets.active.corner_radius = CornerRadius::same(4);
    visuals.widgets.hovered.bg_stroke = Stroke::new(1.0_f32, CAD_BLUE);
    ctx.set_visuals(visuals);
}
