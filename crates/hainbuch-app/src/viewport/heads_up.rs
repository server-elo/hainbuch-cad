//! SOLIDWORKS-Style Heads-Up View Toolbar:
//! Floating translucent action strip anchored top-center inside the 3D viewport
//! providing one-click access to Zoom-to-Fit, Previous View, Section View, Normal-To,
//! Standard Views, Display Style, Visibility toggles, and Persp/Ortho projection.

#![allow(dead_code)]

use crate::ui::theme::{CAD_BLUE, CAD_MUTED, CAD_NAVY, HAINBUCH_RED, SW_BORDER};
use crate::viewport::camera::{ProjectionMode, StandardView};
use crate::viewport::renderer::DisplayMode;
use egui::{Align2, Button, Color32, CornerRadius, Frame, Margin, RichText, Stroke};

/// Snapshot of viewport flags rendered by the Heads-Up View Toolbar.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HeadsUpState {
    pub can_go_back: bool,
    pub section_active: bool,
    pub display_mode: DisplayMode,
    pub projection: ProjectionMode,
    pub show_planes: bool,
    pub show_plane_labels: bool,
    pub show_grid: bool,
    pub show_cosmetic_threads: bool,
    pub has_normal_target: bool,
    pub in_sketch_mode: bool,
    pub mouse_gestures_enabled: bool,
}

impl Default for HeadsUpState {
    fn default() -> Self {
        Self {
            can_go_back: false,
            section_active: false,
            display_mode: DisplayMode::ShadedWithEdges,
            projection: ProjectionMode::Perspective,
            show_planes: true,
            show_plane_labels: true,
            show_grid: true,
            show_cosmetic_threads: true,
            has_normal_target: false,
            in_sketch_mode: false,
            mouse_gestures_enabled: true,
        }
    }
}

/// Command emitted when the user interacts with the Heads-Up View Toolbar.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum HeadsUpAction {
    #[default]
    None,
    ZoomToFit,
    PreviousView,
    ToggleSection,
    SetStandardView(StandardView),
    AlignNormalToTarget,
    SetDisplayMode(DisplayMode),
    ToggleProjection,
    TogglePlanes,
    TogglePlaneLabels,
    ToggleGrid,
    ToggleCosmeticThreads,
    ToggleMouseGestures,
}

impl HeadsUpAction {
    /// Returns `true` when an actionable toolbar command was triggered.
    pub fn is_triggered(self) -> bool {
        !matches!(self, HeadsUpAction::None)
    }
}

/// Standard view menu entries in German (strictly ASCII + Latin-1).
pub const STANDARD_VIEW_MENU: &[(StandardView, &str)] = &[
    (StandardView::Front, "Vorne"),
    (StandardView::Back, "Hinten"),
    (StandardView::Top, "Oben"),
    (StandardView::Bottom, "Unten"),
    (StandardView::Right, "Rechts"),
    (StandardView::Left, "Links"),
    (StandardView::Isometric, "Isometrisch"),
];

/// Display style menu entries in German (strictly ASCII + Latin-1).
pub const DISPLAY_STYLE_MENU: &[(DisplayMode, &str)] = &[
    (DisplayMode::ShadedWithEdges, "Schattiert + Kanten"),
    (DisplayMode::Shaded, "Schattiert"),
    (DisplayMode::Transparent, "Transparent"),
    (DisplayMode::Wireframe, "Drahtmodell"),
];

/// Compact button labels used by the Heads-Up View Toolbar (strictly ASCII + Latin-1).
pub const HEADS_UP_LABELS: &[&str] = &[
    "Fit",
    "Zurueck",
    "Schnitt",
    "Normal",
    "Ansicht v",
    "Stil v",
    "Sichtbar v",
    "Persp",
    "Ortho",
];

fn compact_btn(label: &str, active: bool, accent: Color32) -> Button<'_> {
    let text_col = if active { accent } else { CAD_NAVY };
    let fill = if active {
        Color32::from_rgba_unmultiplied(accent.r(), accent.g(), accent.b(), 26)
    } else {
        Color32::from_rgba_unmultiplied(255, 255, 255, 210)
    };
    let stroke = if active {
        Stroke::new(1.1_f32, accent)
    } else {
        Stroke::new(0.8_f32, Color32::from_rgb(206, 212, 222))
    };
    Button::new(RichText::new(label).size(11.0).strong().color(text_col))
        .fill(fill)
        .stroke(stroke)
        .corner_radius(CornerRadius::same(4))
        .min_size(egui::vec2(0.0, 22.0))
}

/// Renders the floating SOLIDWORKS-style Heads-Up View Toolbar anchored at top-center
/// of `viewport_rect` and returns any triggered `HeadsUpAction`.
pub fn draw_heads_up_toolbar(
    ctx: &egui::Context,
    viewport_rect: egui::Rect,
    state: &HeadsUpState,
) -> HeadsUpAction {
    if viewport_rect.width() < 160.0 || viewport_rect.height() < 80.0 {
        return HeadsUpAction::None;
    }

    let mut action = HeadsUpAction::None;
    let anchor = viewport_rect.center_top() + egui::vec2(0.0, 8.0);

    egui::Area::new(egui::Id::new("sw_heads_up_toolbar"))
        .order(egui::Order::Foreground)
        .pivot(Align2::CENTER_TOP)
        .fixed_pos(anchor)
        .constrain_to(viewport_rect)
        .show(ctx, |ui| {
            let frame = Frame::NONE
                .fill(Color32::from_rgba_unmultiplied(248, 250, 253, 228))
                .stroke(Stroke::new(1.0_f32, SW_BORDER))
                .corner_radius(CornerRadius::same(6))
                .inner_margin(Margin::symmetric(6, 3))
                .shadow(egui::epaint::Shadow {
                    offset: [0, 2],
                    blur: 6,
                    spread: 0,
                    color: Color32::from_black_alpha(26),
                });

            frame.show(ui, |ui| {
                ui.spacing_mut().item_spacing = egui::vec2(4.0, 2.0);
                ui.spacing_mut().button_padding = egui::vec2(6.0, 2.5);

                ui.horizontal(|ui| {
                    // Fit
                    if ui
                        .add(compact_btn("Fit", false, CAD_BLUE))
                        .on_hover_text("In Fenster zoomen [F]")
                        .clicked()
                    {
                        action = HeadsUpAction::ZoomToFit;
                    }

                    // Previous View
                    let back_text_col = if state.can_go_back {
                        CAD_NAVY
                    } else {
                        CAD_MUTED
                    };
                    let back_btn = Button::new(
                        RichText::new("Zurueck")
                            .size(11.0)
                            .strong()
                            .color(back_text_col),
                    )
                    .fill(Color32::from_rgba_unmultiplied(255, 255, 255, 210))
                    .stroke(Stroke::new(0.8_f32, Color32::from_rgb(206, 212, 222)))
                    .corner_radius(CornerRadius::same(4))
                    .min_size(egui::vec2(0.0, 22.0));
                    if ui
                        .add_enabled(state.can_go_back, back_btn)
                        .on_hover_text("Vorherige Ansicht [Alt+Links]")
                        .on_disabled_hover_text("Vorherige Ansicht [Alt+Links] (keine Historie)")
                        .clicked()
                    {
                        action = HeadsUpAction::PreviousView;
                    }

                    ui.separator();

                    // Section View
                    if ui
                        .add(compact_btn("Schnitt", state.section_active, HAINBUCH_RED))
                        .on_hover_text("Schnittansicht [X]")
                        .clicked()
                    {
                        action = HeadsUpAction::ToggleSection;
                    }

                    // Normal-To
                    let normal_active = state.has_normal_target || state.in_sketch_mode;
                    if ui
                        .add(compact_btn("Normal", normal_active, CAD_BLUE))
                        .on_hover_text("Normal auf ausgewaehlte Ebene/Flaeche")
                        .clicked()
                    {
                        action = HeadsUpAction::AlignNormalToTarget;
                    }

                    ui.separator();

                    // Standard Views dropdown
                    ui.menu_button(
                        RichText::new("Ansicht v")
                            .size(11.0)
                            .strong()
                            .color(CAD_NAVY),
                        |ui| {
                            ui.set_min_width(126.0);
                            for &(view, label) in STANDARD_VIEW_MENU {
                                if ui.button(label).clicked() {
                                    action = HeadsUpAction::SetStandardView(view);
                                    ui.close_menu();
                                }
                            }
                        },
                    )
                    .response
                    .on_hover_text("Standardansichten auswaehlen");

                    // Display Style dropdown
                    ui.menu_button(
                        RichText::new("Stil v").size(11.0).strong().color(CAD_NAVY),
                        |ui| {
                            ui.set_min_width(148.0);
                            for &(mode, label) in DISPLAY_STYLE_MENU {
                                let selected = state.display_mode == mode;
                                if ui.selectable_label(selected, label).clicked() {
                                    action = HeadsUpAction::SetDisplayMode(mode);
                                    ui.close_menu();
                                }
                            }
                        },
                    )
                    .response
                    .on_hover_text("Darstellungsstil aendern");

                    // Visibility toggles dropdown
                    ui.menu_button(
                        RichText::new("Sichtbar v")
                            .size(11.0)
                            .strong()
                            .color(CAD_NAVY),
                        |ui| {
                            ui.set_min_width(164.0);
                            let mut planes = state.show_planes;
                            if ui.checkbox(&mut planes, "Ebenen").changed() {
                                action = HeadsUpAction::TogglePlanes;
                            }
                            let mut plane_labels = state.show_plane_labels;
                            if ui.checkbox(&mut plane_labels, "Ebenen-Namen").changed() {
                                action = HeadsUpAction::TogglePlaneLabels;
                            }
                            let mut grid = state.show_grid;
                            if ui.checkbox(&mut grid, "Raster").changed() {
                                action = HeadsUpAction::ToggleGrid;
                            }
                            let mut threads = state.show_cosmetic_threads;
                            if ui.checkbox(&mut threads, "Kosmetische Gewinde").changed() {
                                action = HeadsUpAction::ToggleCosmeticThreads;
                            }
                            ui.separator();
                            let mut gestures = state.mouse_gestures_enabled;
                            if ui.checkbox(&mut gestures, "Mausgesten").changed() {
                                action = HeadsUpAction::ToggleMouseGestures;
                            }
                        },
                    )
                    .response
                    .on_hover_text("Sichtbare Elemente ein-/ausblenden");

                    ui.separator();

                    // Perspective / Orthographic toggle
                    let is_ortho = state.projection == ProjectionMode::Orthographic;
                    if ui
                        .add(compact_btn(
                            state.projection.short_label(),
                            is_ortho,
                            CAD_BLUE,
                        ))
                        .on_hover_text("Projektion umschalten: Perspektive / Orthografisch")
                        .clicked()
                    {
                        action = HeadsUpAction::ToggleProjection;
                    }
                });
            });
        });

    action
}

#[cfg(test)]
mod tests {
    use super::*;

    fn is_ascii_or_latin1(s: &str) -> bool {
        s.chars().all(|c| (c as u32) <= 0xFF)
    }

    #[test]
    fn heads_up_state_defaults_are_sane() {
        let st = HeadsUpState::default();
        assert!(!st.can_go_back);
        assert!(!st.section_active);
        assert_eq!(st.display_mode, DisplayMode::ShadedWithEdges);
        assert_eq!(st.projection, ProjectionMode::Perspective);
        assert!(st.show_planes);
        assert!(st.show_plane_labels);
        assert!(st.show_grid);
        assert!(st.show_cosmetic_threads);
        assert!(!st.has_normal_target);
        assert!(!st.in_sketch_mode);
        assert!(st.mouse_gestures_enabled);
    }

    #[test]
    fn heads_up_labels_and_menus_are_strictly_latin1_and_complete() {
        for &lbl in HEADS_UP_LABELS {
            assert!(
                is_ascii_or_latin1(lbl),
                "label must be ASCII/Latin-1: {lbl}"
            );
        }
        assert_eq!(STANDARD_VIEW_MENU.len(), 7);
        for &(_, lbl) in STANDARD_VIEW_MENU {
            assert!(is_ascii_or_latin1(lbl));
        }
        assert_eq!(DISPLAY_STYLE_MENU.len(), 4);
        for &(_, lbl) in DISPLAY_STYLE_MENU {
            assert!(is_ascii_or_latin1(lbl));
        }
    }

    #[test]
    fn heads_up_action_helpers_work() {
        assert!(!HeadsUpAction::default().is_triggered());
        assert!(!HeadsUpAction::None.is_triggered());
        assert!(HeadsUpAction::ZoomToFit.is_triggered());
        assert!(HeadsUpAction::PreviousView.is_triggered());
        assert!(HeadsUpAction::ToggleSection.is_triggered());
        assert!(HeadsUpAction::SetStandardView(StandardView::Isometric).is_triggered());
        assert!(HeadsUpAction::AlignNormalToTarget.is_triggered());
        assert!(HeadsUpAction::SetDisplayMode(DisplayMode::Wireframe).is_triggered());
        assert!(HeadsUpAction::ToggleProjection.is_triggered());
        assert!(HeadsUpAction::TogglePlanes.is_triggered());
        assert!(HeadsUpAction::TogglePlaneLabels.is_triggered());
        assert!(HeadsUpAction::ToggleGrid.is_triggered());
        assert!(HeadsUpAction::ToggleCosmeticThreads.is_triggered());
        assert!(HeadsUpAction::ToggleMouseGestures.is_triggered());
    }
}
