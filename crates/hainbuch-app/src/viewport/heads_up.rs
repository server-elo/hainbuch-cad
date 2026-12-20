//! Hainbuch CAD Heads-Up View Toolbar:
//! Floating translucent action strip anchored top-center inside the 3D viewport
//! providing one-click access to Zoom-to-Fit, Previous View, Section View, Normal-To,
//! Standard Views, Display Style, Visibility toggles, and Persp/Ortho projection.

use crate::document::MeshQualityPreset;
use crate::ui::i18n::t;
use crate::ui::icons::{draw_icon_button, draw_icon_chip, draw_inline_icon, CadIcon};
use crate::ui::theme::{CAD_NAVY, SW_BORDER};
use crate::viewport::camera::{ProjectionMode, StandardView};
use crate::viewport::renderer::DisplayMode;
use egui::{Align2, Color32, CornerRadius, Frame, Margin, RichText, Stroke};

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
    pub show_mesh_wireframe: bool,
    pub mesh_quality: MeshQualityPreset,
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
            show_mesh_wireframe: false,
            mesh_quality: MeshQualityPreset::Standard,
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
    ToggleMeshWireframe,
    SetMeshQuality(MeshQualityPreset),
    ToggleMouseGestures,
}

impl HeadsUpAction {
    /// Returns `true` when an actionable toolbar command was triggered.
    #[cfg(test)]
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
    (DisplayMode::ZebraStripes, "Zebrastreifen (G1/G2)"),
    (DisplayMode::CurvatureAnalysis, "Kruemmungsanalyse"),
];

/// Compact button labels used by the Heads-Up View Toolbar (strictly ASCII + Latin-1).
#[cfg(test)]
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

/// Renders the floating Hainbuch CAD Heads-Up View Toolbar anchored at top-center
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
                .fill(Color32::from_rgba_unmultiplied(248, 250, 253, 232))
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
                ui.spacing_mut().button_padding = egui::vec2(5.0, 2.5);

                ui.horizontal(|ui| {
                    // Fit
                    if draw_icon_chip(
                        ui,
                        CadIcon::FitView,
                        23.0,
                        false,
                        false,
                        true,
                        t("In Fenster zoomen [F]", "Zoom to Fit [F]"),
                    )
                    .clicked()
                    {
                        action = HeadsUpAction::ZoomToFit;
                    }

                    // Previous View
                    let back_tip = if state.can_go_back {
                        t("Vorherige Ansicht [Alt+Links]", "Previous View [Alt+Left]")
                    } else {
                        t(
                            "Vorherige Ansicht [Alt+Links] (keine Historie)",
                            "Previous View [Alt+Left] (no history)",
                        )
                    };
                    if draw_icon_chip(
                        ui,
                        CadIcon::PrevView,
                        23.0,
                        false,
                        false,
                        state.can_go_back,
                        back_tip,
                    )
                    .clicked()
                    {
                        action = HeadsUpAction::PreviousView;
                    }

                    ui.separator();

                    // Section View
                    if draw_icon_button(
                        ui,
                        CadIcon::SectionView,
                        t("Schnitt", "Section"),
                        state.section_active,
                        false,
                        true,
                    )
                    .on_hover_text(t("Schnittansicht [X]", "Section View [X]"))
                    .clicked()
                    {
                        action = HeadsUpAction::ToggleSection;
                    }

                    // Normal-To
                    let normal_active = state.has_normal_target || state.in_sketch_mode;
                    if draw_icon_button(
                        ui,
                        CadIcon::NormalTo,
                        t("Normal", "Normal To"),
                        false,
                        normal_active,
                        true,
                    )
                    .on_hover_text(t(
                        "Normal auf ausgewaehlte Ebene/Flaeche",
                        "Align normal to selected plane/face",
                    ))
                    .clicked()
                    {
                        action = HeadsUpAction::AlignNormalToTarget;
                    }

                    ui.separator();

                    // Standard Views dropdown
                    draw_inline_icon(ui, CadIcon::ViewOrientation, 14.0, None);
                    ui.menu_button(
                        RichText::new(t("Ansicht v", "View v"))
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
                    .on_hover_text(t("Standardansichten auswaehlen", "Select standard view"));

                    // Display Style dropdown
                    let style_icon = match state.display_mode {
                        DisplayMode::Wireframe => CadIcon::DisplayWireframe,
                        _ => CadIcon::DisplayShaded,
                    };
                    draw_inline_icon(ui, style_icon, 14.0, None);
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
                    draw_inline_icon(ui, CadIcon::Visibility, 14.0, None);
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
                            let mut mesh_wire = state.show_mesh_wireframe;
                            if ui.checkbox(&mut mesh_wire, "Dreiecks-Netz (Wireframe)").changed() {
                                action = HeadsUpAction::ToggleMeshWireframe;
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

                    // 1-click Triangle Mesh Wireframe toggle
                    if draw_icon_button(
                        ui,
                        CadIcon::DisplayWireframe,
                        t("Netz", "Mesh"),
                        state.show_mesh_wireframe,
                        false,
                        true,
                    )
                    .on_hover_text(t(
                        "Dreiecks-Netz (Mesh-Wireframe) ein-/ausblenden",
                        "Toggle triangle mesh wireframe overlay",
                    ))
                    .clicked()
                    {
                        action = HeadsUpAction::ToggleMeshWireframe;
                    }

                    // Live Mesh Quality Preset selector
                    ui.menu_button(
                        RichText::new(format!("{} v", state.mesh_quality.short_label()))
                            .size(11.0)
                            .strong()
                            .color(CAD_NAVY),
                        |ui| {
                            ui.set_min_width(156.0);
                            ui.label(
                                RichText::new(t(
                                    "Tessellierungs-Qualitaet:",
                                    "Tessellation Quality:",
                                ))
                                .small()
                                .strong()
                                .color(CAD_NAVY),
                            );
                            ui.separator();
                            for preset in MeshQualityPreset::ALL {
                                let selected = state.mesh_quality == preset;
                                if ui.selectable_label(selected, preset.label_de()).clicked() {
                                    action = HeadsUpAction::SetMeshQuality(preset);
                                    ui.close_menu();
                                }
                            }
                        },
                    )
                    .response
                    .on_hover_text(t(
                        "Live-Tessellierungsqualitaet umschalten (Entwurf / Standard / Fein / Ultra-Fein)",
                        "Switch live tessellation quality (Draft / Standard / Fine / Ultra-Fine)",
                    ));

                    ui.separator();

                    // Perspective / Orthographic toggle
                    let is_ortho = state.projection == ProjectionMode::Orthographic;
                    if draw_icon_button(
                        ui,
                        CadIcon::Projection,
                        state.projection.short_label(),
                        is_ortho,
                        false,
                        true,
                    )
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
        assert!(!st.show_mesh_wireframe);
        assert_eq!(st.mesh_quality, MeshQualityPreset::Standard);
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
        assert_eq!(DISPLAY_STYLE_MENU.len(), 6);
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
        assert!(HeadsUpAction::ToggleMeshWireframe.is_triggered());
        assert!(HeadsUpAction::SetMeshQuality(MeshQualityPreset::Fine).is_triggered());
        assert!(HeadsUpAction::ToggleMouseGestures.is_triggered());
    }
}
