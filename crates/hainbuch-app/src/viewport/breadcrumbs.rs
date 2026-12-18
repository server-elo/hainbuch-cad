//! Hainbuch CAD Selection Breadcrumbs:
//! Floating crisp pill hierarchy anchored top-left in the 3D viewport showing
//! the active selection chain (Part > Solid > Feature / Plane > Face > Edge).

#![allow(dead_code)]

use crate::ui::theme::{
    CAD_AMBER, CAD_BLUE, CAD_GREEN, CAD_MUTED, CAD_NAVY, HAINBUCH_RED, SW_BORDER,
};
use crate::viewport::picking::PlaneTarget;
use egui::{Button, Color32, CornerRadius, Frame, Margin, RichText, Stroke};
use hainbuch_core::FeatureId;

/// Entity category represented by a single breadcrumb pill.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum BreadcrumbKind {
    Part,
    Solid,
    Feature(FeatureId),
    Plane(PlaneTarget),
    Face(u32),
    Edge(u32),
}

/// One node in the floating selection breadcrumb chain.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BreadcrumbItem {
    pub label: String,
    pub kind: BreadcrumbKind,
    pub is_active: bool,
}

/// Selection action emitted when the user clicks a breadcrumb pill.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum BreadcrumbAction {
    #[default]
    None,
    SelectPart,
    SelectBody,
    SelectFeature(FeatureId),
    SelectPlane(PlaneTarget),
    SelectFace(u32),
    SelectEdge(u32),
}

/// Maps a `BreadcrumbKind` to the corresponding `BreadcrumbAction`.
pub fn action_for_breadcrumb(kind: &BreadcrumbKind) -> BreadcrumbAction {
    match *kind {
        BreadcrumbKind::Part => BreadcrumbAction::SelectPart,
        BreadcrumbKind::Solid => BreadcrumbAction::SelectBody,
        BreadcrumbKind::Feature(id) => BreadcrumbAction::SelectFeature(id),
        BreadcrumbKind::Plane(target) => BreadcrumbAction::SelectPlane(target),
        BreadcrumbKind::Face(face_id) => BreadcrumbAction::SelectFace(face_id),
        BreadcrumbKind::Edge(edge_id) => BreadcrumbAction::SelectEdge(edge_id),
    }
}

/// Builds the ordered Hainbuch CAD selection breadcrumb hierarchy for the current viewport state.
///
/// When nothing is selected, returns only the root `Part` entry (`len == 1`) so
/// `draw_selection_breadcrumbs` keeps the empty viewport uncluttered.
pub fn build_selection_breadcrumbs(
    part_name: &str,
    has_solid: bool,
    selected_feature: Option<(FeatureId, &str)>,
    selected_plane: Option<(PlaneTarget, String)>,
    selected_faces: &[u32],
    selected_edges: &[u32],
    body_selected: bool,
) -> Vec<BreadcrumbItem> {
    let root_label = if part_name.trim().is_empty() {
        "Bauteil".to_string()
    } else {
        part_name.trim().to_string()
    };

    let mut items = vec![BreadcrumbItem {
        label: root_label,
        kind: BreadcrumbKind::Part,
        is_active: false,
    }];

    let has_body_context =
        body_selected || !selected_faces.is_empty() || !selected_edges.is_empty();

    if has_solid && has_body_context {
        items.push(BreadcrumbItem {
            label: "Volumenkoerper".to_string(),
            kind: BreadcrumbKind::Solid,
            is_active: false,
        });
    }

    if let Some((fid, fname)) = selected_feature {
        let label = if fname.trim().is_empty() {
            "Feature".to_string()
        } else {
            fname.trim().to_string()
        };
        items.push(BreadcrumbItem {
            label,
            kind: BreadcrumbKind::Feature(fid),
            is_active: false,
        });
    }

    if let Some((plane_target, plane_name)) = selected_plane {
        let label = if plane_name.trim().is_empty() {
            "Ebene".to_string()
        } else {
            plane_name.trim().to_string()
        };
        items.push(BreadcrumbItem {
            label,
            kind: BreadcrumbKind::Plane(plane_target),
            is_active: false,
        });
    }

    if !selected_faces.is_empty() {
        let first = selected_faces[0];
        let label = if selected_faces.len() == 1 {
            format!("Flaeche #{first}")
        } else {
            format!("Flaeche #{first} (+{})", selected_faces.len() - 1)
        };
        items.push(BreadcrumbItem {
            label,
            kind: BreadcrumbKind::Face(first),
            is_active: false,
        });
    }

    if !selected_edges.is_empty() {
        let first = selected_edges[0];
        let label = if selected_edges.len() == 1 {
            format!("Kante #{first}")
        } else {
            format!("Kante #{first} (+{})", selected_edges.len() - 1)
        };
        items.push(BreadcrumbItem {
            label,
            kind: BreadcrumbKind::Edge(first),
            is_active: false,
        });
    }

    if let Some(last) = items.last_mut() {
        last.is_active = true;
    }

    items
}

fn kind_badge(kind: &BreadcrumbKind) -> (&'static str, Color32) {
    match kind {
        BreadcrumbKind::Part => ("[T]", CAD_NAVY),
        BreadcrumbKind::Solid => ("[K]", CAD_BLUE),
        BreadcrumbKind::Feature(_) => ("[F]", CAD_AMBER),
        BreadcrumbKind::Plane(_) => ("[E]", CAD_GREEN),
        BreadcrumbKind::Face(_) => ("[Fl]", CAD_BLUE),
        BreadcrumbKind::Edge(_) => ("[Ka]", HAINBUCH_RED),
    }
}

/// Renders the floating Hainbuch CAD Selection Breadcrumbs bar at top-left of `viewport_rect`.
/// Does nothing and returns `BreadcrumbAction::None` when `items.len() <= 1`.
pub fn draw_selection_breadcrumbs(
    ctx: &egui::Context,
    viewport_rect: egui::Rect,
    items: &[BreadcrumbItem],
) -> BreadcrumbAction {
    if items.len() <= 1 || viewport_rect.width() < 160.0 || viewport_rect.height() < 80.0 {
        return BreadcrumbAction::None;
    }

    let mut action = BreadcrumbAction::None;
    let anchor = viewport_rect.left_top() + egui::vec2(12.0, 10.0);

    egui::Area::new(egui::Id::new("sw_selection_breadcrumbs"))
        .order(egui::Order::Foreground)
        .fixed_pos(anchor)
        .constrain_to(viewport_rect)
        .show(ctx, |ui| {
            let frame = Frame::NONE
                .fill(Color32::from_rgba_unmultiplied(248, 250, 253, 224))
                .stroke(Stroke::new(1.0_f32, SW_BORDER))
                .corner_radius(CornerRadius::same(6))
                .inner_margin(Margin::symmetric(6, 3))
                .shadow(egui::epaint::Shadow {
                    offset: [0, 1],
                    blur: 4,
                    spread: 0,
                    color: Color32::from_black_alpha(20),
                });

            frame.show(ui, |ui| {
                ui.spacing_mut().item_spacing = egui::vec2(4.0, 2.0);
                ui.spacing_mut().button_padding = egui::vec2(5.0, 2.0);

                ui.horizontal(|ui| {
                    for (idx, item) in items.iter().enumerate() {
                        if idx > 0 {
                            ui.label(RichText::new(">").size(10.5).strong().color(CAD_MUTED));
                        }
                        let (tag, accent) = kind_badge(&item.kind);
                        let text = format!("{tag} {}", item.label);
                        let fill = if item.is_active {
                            Color32::from_rgba_unmultiplied(accent.r(), accent.g(), accent.b(), 24)
                        } else {
                            Color32::from_rgba_unmultiplied(255, 255, 255, 200)
                        };
                        let stroke = if item.is_active {
                            Stroke::new(1.1_f32, accent)
                        } else {
                            Stroke::new(0.8_f32, Color32::from_rgb(210, 216, 226))
                        };
                        let text_col = if item.is_active { accent } else { CAD_NAVY };

                        let btn = Button::new(RichText::new(text).size(10.8).color(text_col))
                            .fill(fill)
                            .stroke(stroke)
                            .corner_radius(CornerRadius::same(4))
                            .min_size(egui::vec2(0.0, 20.0));

                        if ui
                            .add(btn)
                            .on_hover_text(format!("Auswaehlen: {}", item.label))
                            .clicked()
                        {
                            action = action_for_breadcrumb(&item.kind);
                        }
                    }
                });
            });
        });

    action
}

#[cfg(test)]
mod tests {
    use super::*;
    use hainbuch_core::BasePlane;

    fn is_ascii_or_latin1(s: &str) -> bool {
        s.chars().all(|c| (c as u32) <= 0xFF)
    }

    #[test]
    fn empty_selection_yields_single_root_item_so_bar_stays_hidden() {
        let items = build_selection_breadcrumbs("Spannkopf", true, None, None, &[], &[], false);
        assert_eq!(items.len(), 1);
        assert_eq!(items[0].kind, BreadcrumbKind::Part);
        assert_eq!(items[0].label, "Spannkopf");
        assert!(items[0].is_active);
    }

    #[test]
    fn body_selection_builds_part_to_solid_chain() {
        let items = build_selection_breadcrumbs("Spannfutter", true, None, None, &[], &[], true);
        assert_eq!(items.len(), 2);
        assert_eq!(items[0].kind, BreadcrumbKind::Part);
        assert!(!items[0].is_active);
        assert_eq!(items[1].kind, BreadcrumbKind::Solid);
        assert_eq!(items[1].label, "Volumenkoerper");
        assert!(items[1].is_active);
        assert_eq!(
            action_for_breadcrumb(&items[1].kind),
            BreadcrumbAction::SelectBody
        );
    }

    #[test]
    fn feature_face_and_edge_selection_builds_full_hierarchy() {
        let fid: FeatureId = 42;
        let items = build_selection_breadcrumbs(
            "Gehaeuse",
            true,
            Some((fid, "Austragen1")),
            None,
            &[4, 7],
            &[12],
            false,
        );
        assert_eq!(items.len(), 5);
        assert_eq!(items[0].kind, BreadcrumbKind::Part);
        assert_eq!(items[1].kind, BreadcrumbKind::Solid);
        assert_eq!(items[2].kind, BreadcrumbKind::Feature(fid));
        assert_eq!(items[2].label, "Austragen1");
        assert_eq!(items[3].kind, BreadcrumbKind::Face(4));
        assert_eq!(items[3].label, "Flaeche #4 (+1)");
        assert_eq!(items[4].kind, BreadcrumbKind::Edge(12));
        assert_eq!(items[4].label, "Kante #12");
        assert!(items[4].is_active);
        assert!(items[..4].iter().all(|it| !it.is_active));

        for item in &items {
            assert!(is_ascii_or_latin1(&item.label));
            let (tag, _) = kind_badge(&item.kind);
            assert!(is_ascii_or_latin1(tag));
        }

        assert_eq!(
            action_for_breadcrumb(&items[2].kind),
            BreadcrumbAction::SelectFeature(fid)
        );
        assert_eq!(
            action_for_breadcrumb(&items[3].kind),
            BreadcrumbAction::SelectFace(4)
        );
        assert_eq!(
            action_for_breadcrumb(&items[4].kind),
            BreadcrumbAction::SelectEdge(12)
        );
    }

    #[test]
    fn plane_selection_builds_part_to_plane_chain() {
        let target = PlaneTarget::Standard(BasePlane::Front);
        let items = build_selection_breadcrumbs(
            "",
            true,
            None,
            Some((target, "Ebene Vorne".to_string())),
            &[],
            &[],
            false,
        );
        assert_eq!(items.len(), 2);
        assert_eq!(items[0].label, "Bauteil");
        assert_eq!(items[1].kind, BreadcrumbKind::Plane(target));
        assert_eq!(items[1].label, "Ebene Vorne");
        assert!(items[1].is_active);
        assert_eq!(
            action_for_breadcrumb(&items[1].kind),
            BreadcrumbAction::SelectPlane(target)
        );
    }
}
