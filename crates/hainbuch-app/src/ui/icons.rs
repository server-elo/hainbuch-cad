//! HiDPI / Retina-Ready `egui::Painter` CAD Vector Icon Library for Hainbuch CAD.
//!
//! Renders crisp, distinct vector iconography for every 3D feature, 2D sketch tool,
//! evaluation/view action, assembly/drawing/engineering module, and tree/panel control
//! using pure `egui::Painter` primitives (zero Unicode dingbats or emojis).

use crate::commands::SketchTool;
use crate::ui::theme::{
    active_theme_tokens, ThemeMode, CAD_AMBER, CAD_BLUE, CAD_GREEN, CAD_NAVY, HAINBUCH_RED,
    SW_SURFACE_WHITE,
};
use egui::{Color32, CornerRadius, FontId, Pos2, Rect, Response, Sense, Shape, Stroke, Ui, Vec2};
use hainbuch_core::FeatureKind;
use std::f32::consts::{PI, TAU};

/// Complete catalog of vector icons used across the Hainbuch CAD workspace.
#[allow(dead_code)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CadIcon {
    // 3D Features (31)
    ExtrudeBoss,
    ExtrudeCut,
    RevolveBoss,
    RevolveCut,
    Sweep,
    Loft,
    HoleWizard,
    Thread,
    Knurl,
    Groove,
    Fillet,
    Chamfer,
    Shell,
    Draft,
    Mirror,
    LinearPattern,
    CircularPattern,
    MoveFace,
    DeleteFace,
    SplitFace,
    DeepHeal,
    RefPlane,
    RefAxis,
    RefPoint,
    BooleanCombine,
    Library,
    SheetMetal,
    FlatPattern,
    TextEngrave,
    Thicken,
    FillPatch,

    // 2D & 3D Sketch (27)
    NewSketch,
    Sketch3D,
    FinishSketch,
    CancelSketch,
    EditPlane,
    Select,
    Line,
    Centerline,
    Circle,
    Arc,
    Ellipse,
    Spline,
    Rectangle,
    Slot,
    Polygon,
    Point,
    SmartDim,
    Trim,
    Extend,
    SplitEntity,
    SketchFillet,
    SketchChamfer,
    Offset,
    SketchMirror,
    ConvertEntities,
    AutoConstrain,
    ToggleConstruction,

    // Evaluate / View / Heads-Up (14)
    Measure,
    MassProps,
    Profiler,
    GeometryAudit,
    SectionView,
    FitView,
    PrevView,
    NormalTo,
    ViewOrientation,
    DisplayShaded,
    DisplayWireframe,
    Visibility,
    Projection,
    MouseGestures,

    // Assembly / Drawing / Engineering (12)
    Assembly,
    Mate,
    Explode,
    Collision,
    Motion,
    Drawing,
    PdfExport,
    DxfExport,
    Fem,
    Modal,
    Cam,
    Parameters,

    // Tree, Panels & Quick Access (17)
    PartRoot,
    SolidBody,
    Origin,
    Folder,
    Config,
    Tolerance,
    FileExplorer,
    Appearances,
    Toolbox,
    Undo,
    Redo,
    Rebuild,
    Save,
    Open,
    Import,
    Export,
    Properties,
}

/// All `CadIcon` variants for exhaustive verification and testing.
#[allow(dead_code)]
pub const ALL_CAD_ICONS: &[CadIcon] = &[
    // 3D Features
    CadIcon::ExtrudeBoss,
    CadIcon::ExtrudeCut,
    CadIcon::RevolveBoss,
    CadIcon::RevolveCut,
    CadIcon::Sweep,
    CadIcon::Loft,
    CadIcon::HoleWizard,
    CadIcon::Thread,
    CadIcon::Knurl,
    CadIcon::Groove,
    CadIcon::Fillet,
    CadIcon::Chamfer,
    CadIcon::Shell,
    CadIcon::Draft,
    CadIcon::Mirror,
    CadIcon::LinearPattern,
    CadIcon::CircularPattern,
    CadIcon::MoveFace,
    CadIcon::DeleteFace,
    CadIcon::SplitFace,
    CadIcon::DeepHeal,
    CadIcon::RefPlane,
    CadIcon::RefAxis,
    CadIcon::RefPoint,
    CadIcon::BooleanCombine,
    CadIcon::Library,
    CadIcon::SheetMetal,
    CadIcon::FlatPattern,
    CadIcon::TextEngrave,
    CadIcon::Thicken,
    CadIcon::FillPatch,
    // 2D & 3D Sketch
    CadIcon::NewSketch,
    CadIcon::Sketch3D,
    CadIcon::FinishSketch,
    CadIcon::CancelSketch,
    CadIcon::EditPlane,
    CadIcon::Select,
    CadIcon::Line,
    CadIcon::Centerline,
    CadIcon::Circle,
    CadIcon::Arc,
    CadIcon::Ellipse,
    CadIcon::Spline,
    CadIcon::Rectangle,
    CadIcon::Slot,
    CadIcon::Polygon,
    CadIcon::Point,
    CadIcon::SmartDim,
    CadIcon::Trim,
    CadIcon::Extend,
    CadIcon::SplitEntity,
    CadIcon::SketchFillet,
    CadIcon::SketchChamfer,
    CadIcon::Offset,
    CadIcon::SketchMirror,
    CadIcon::ConvertEntities,
    CadIcon::AutoConstrain,
    CadIcon::ToggleConstruction,
    // Evaluate / View / Heads-Up
    CadIcon::Measure,
    CadIcon::MassProps,
    CadIcon::Profiler,
    CadIcon::GeometryAudit,
    CadIcon::SectionView,
    CadIcon::FitView,
    CadIcon::PrevView,
    CadIcon::NormalTo,
    CadIcon::ViewOrientation,
    CadIcon::DisplayShaded,
    CadIcon::DisplayWireframe,
    CadIcon::Visibility,
    CadIcon::Projection,
    CadIcon::MouseGestures,
    // Assembly / Drawing / Engineering
    CadIcon::Assembly,
    CadIcon::Mate,
    CadIcon::Explode,
    CadIcon::Collision,
    CadIcon::Motion,
    CadIcon::Drawing,
    CadIcon::PdfExport,
    CadIcon::DxfExport,
    CadIcon::Fem,
    CadIcon::Modal,
    CadIcon::Cam,
    CadIcon::Parameters,
    // Tree, Panels & Quick Access
    CadIcon::PartRoot,
    CadIcon::SolidBody,
    CadIcon::Origin,
    CadIcon::Folder,
    CadIcon::Config,
    CadIcon::Tolerance,
    CadIcon::FileExplorer,
    CadIcon::Appearances,
    CadIcon::Toolbox,
    CadIcon::Undo,
    CadIcon::Redo,
    CadIcon::Rebuild,
    CadIcon::Save,
    CadIcon::Open,
    CadIcon::Import,
    CadIcon::Export,
    CadIcon::Properties,
];

/// Maps every `FeatureKind` variant exhaustively to its corresponding `CadIcon`.
#[allow(dead_code)]
pub fn cad_icon_for_feature(kind: &FeatureKind) -> CadIcon {
    match kind {
        FeatureKind::Sketch { .. } => CadIcon::NewSketch,
        FeatureKind::ExtrudeBoss { .. } => CadIcon::ExtrudeBoss,
        FeatureKind::ExtrudeCut { .. } => CadIcon::ExtrudeCut,
        FeatureKind::HoleWizard { .. } => CadIcon::HoleWizard,
        FeatureKind::CircularHolePattern { .. } => CadIcon::CircularPattern,
        FeatureKind::Fillet { .. } => CadIcon::Fillet,
        FeatureKind::Chamfer { .. } => CadIcon::Chamfer,
        FeatureKind::Shell { .. } => CadIcon::Shell,
        FeatureKind::LoftConic { .. } => CadIcon::Loft,
        FeatureKind::RevolveBoss { .. } => CadIcon::RevolveBoss,
        FeatureKind::MirrorBody { .. } => CadIcon::Mirror,
        FeatureKind::SweepPipe { .. } => CadIcon::Sweep,
        FeatureKind::Draft { .. } => CadIcon::Draft,
        FeatureKind::LinearPattern { .. } => CadIcon::LinearPattern,
        FeatureKind::CircularBodyPattern { .. } => CadIcon::CircularPattern,
        FeatureKind::RefPlane { .. } => CadIcon::RefPlane,
        FeatureKind::RefAxis { .. } => CadIcon::RefAxis,
        FeatureKind::RefPoint { .. } => CadIcon::RefPoint,
        FeatureKind::Rib { .. } => CadIcon::ExtrudeBoss,
        FeatureKind::MultiSketchLoft { .. } => CadIcon::Loft,
        FeatureKind::ImportedStep { .. } => CadIcon::Import,
        FeatureKind::SketchOnFace { .. } => CadIcon::NewSketch,
        FeatureKind::AsymmetricChamfer { .. } => CadIcon::Chamfer,
        FeatureKind::BooleanCombine { .. } => CadIcon::BooleanCombine,
        FeatureKind::RevolveCut { .. } => CadIcon::RevolveCut,
        FeatureKind::SweepProfile { .. } => CadIcon::Sweep,
        FeatureKind::Thread { .. } => CadIcon::Thread,
        FeatureKind::Knurl { .. } => CadIcon::Knurl,
        FeatureKind::Groove { .. } => CadIcon::Groove,
        FeatureKind::DeleteFace { .. } => CadIcon::DeleteFace,
        FeatureKind::MoveFace { .. } => CadIcon::MoveFace,
        FeatureKind::EditRecognizedHole { .. } => CadIcon::HoleWizard,
        FeatureKind::SplitFace { .. } => CadIcon::SplitFace,
        FeatureKind::DeepHeal => CadIcon::DeepHeal,
        FeatureKind::Sketch3D { .. } => CadIcon::Sketch3D,
        FeatureKind::SheetMetal { .. } => CadIcon::SheetMetal,
        FeatureKind::TextEngrave { .. } => CadIcon::TextEngrave,
        FeatureKind::ThickenSurface { .. } => CadIcon::Thicken,
        FeatureKind::FillPatch { .. } => CadIcon::FillPatch,
        FeatureKind::SurfaceKnit { .. } => CadIcon::DeepHeal,
        FeatureKind::RuledSurface { .. } => CadIcon::FillPatch,
        FeatureKind::SurfaceTrim { .. } => CadIcon::SplitFace,
        FeatureKind::SurfaceExtend { .. } => CadIcon::MoveFace,
        FeatureKind::BoundaryPatchG2 { .. } => CadIcon::FillPatch,
        FeatureKind::GuideLoft { .. } => CadIcon::Loft,
        FeatureKind::CurveDrivenPattern { .. } => CadIcon::LinearPattern,
        FeatureKind::WeldmentFrame { .. } => CadIcon::Sweep,
        FeatureKind::PipeRouting { .. } => CadIcon::Sweep,
        FeatureKind::SheetBaseFlange { .. } => CadIcon::SheetMetal,
        FeatureKind::SheetEdgeFlange { .. } => CadIcon::SheetMetal,
        FeatureKind::SheetUnfold { .. } => CadIcon::FlatPattern,
    }
}

/// Maps every 2D `SketchTool` variant exhaustively to its corresponding `CadIcon`.
pub fn cad_icon_for_sketch_tool(tool: SketchTool) -> CadIcon {
    match tool {
        SketchTool::SelectDrag => CadIcon::Select,
        SketchTool::Line => CadIcon::Line,
        SketchTool::Centerline => CadIcon::Centerline,
        SketchTool::Rectangle2Pt => CadIcon::Rectangle,
        SketchTool::CircleCenterRadius => CadIcon::Circle,
        SketchTool::Arc3Pt => CadIcon::Arc,
        SketchTool::Ellipse => CadIcon::Ellipse,
        SketchTool::Spline => CadIcon::Spline,
        SketchTool::Slot => CadIcon::Slot,
        SketchTool::Polygon => CadIcon::Polygon,
        SketchTool::Point => CadIcon::Point,
        SketchTool::SmartDimension => CadIcon::SmartDim,
        SketchTool::PowerTrim => CadIcon::Trim,
        SketchTool::Extend => CadIcon::Extend,
        SketchTool::Split => CadIcon::SplitEntity,
    }
}

/// Allocates a `size x size` inline slot and paints `icon` (ideal for FeatureManager rows).
#[allow(dead_code)]
pub fn draw_inline_icon(ui: &mut Ui, icon: CadIcon, size: f32, tint: Option<Color32>) {
    let (rect, _) = ui.allocate_exact_size(Vec2::splat(size), Sense::hover());
    if ui.is_rect_visible(rect) {
        paint_cad_icon(ui.painter(), rect, icon, tint);
    }
}

/// Renders a crisp compact CAD button with a 15x15 vector icon on the left and a German label.
pub fn draw_icon_button(
    ui: &mut Ui,
    icon: CadIcon,
    label: &str,
    active: bool,
    highlighted: bool,
    enabled: bool,
) -> Response {
    let icon_size = 15.0_f32;
    let pad_x = 6.0_f32;
    let pad_y = 3.5_f32;
    let gap = if label.is_empty() { 0.0 } else { 5.0 };

    let tk = active_theme_tokens();
    let font_id = FontId::proportional(12.0);
    let text_col = if !enabled {
        tk.disabled_text
    } else if active {
        tk.accent_primary
    } else {
        tk.text_primary
    };
    let galley = ui
        .painter()
        .layout_no_wrap(label.to_string(), font_id, text_col);

    let total_w = pad_x + icon_size + gap + galley.size().x + pad_x;
    let total_h = icon_size.max(galley.size().y) + pad_y * 2.0;

    let sense = if enabled {
        Sense::click()
    } else {
        Sense::hover()
    };
    let (rect, mut resp) = ui.allocate_exact_size(Vec2::new(total_w, total_h), sense);
    if enabled {
        resp = resp.on_hover_cursor(egui::CursorIcon::PointingHand);
    }

    if ui.is_rect_visible(rect) {
        let (fill, border, border_w) = button_visuals(
            enabled,
            active,
            highlighted,
            resp.hovered(),
            resp.is_pointer_button_down_on(),
        );
        let painter = ui.painter();
        painter.rect_filled(rect, CornerRadius::same(3), fill);
        painter.rect_stroke(
            rect,
            CornerRadius::same(3),
            Stroke::new(border_w, border),
            egui::StrokeKind::Inside,
        );

        let icon_rect = Rect::from_min_size(
            Pos2::new(rect.min.x + pad_x, rect.center().y - icon_size * 0.5),
            Vec2::splat(icon_size),
        );
        let icon_tint = if !enabled {
            Some(tk.disabled_text)
        } else {
            None
        };
        paint_cad_icon(painter, icon_rect, icon, icon_tint);

        if !label.is_empty() {
            let text_pos = Pos2::new(
                icon_rect.max.x + gap,
                rect.center().y - galley.size().y * 0.5,
            );
            painter.galley(text_pos, galley, text_col);
        }
    }

    resp
}

/// Renders a crisp square vector icon button for Heads-Up Toolbars, Left Tab Strips, and Task Panes.
#[allow(dead_code)]
pub fn draw_icon_chip(
    ui: &mut Ui,
    icon: CadIcon,
    size: f32,
    active: bool,
    highlighted: bool,
    enabled: bool,
    tooltip: &str,
) -> Response {
    let sense = if enabled {
        Sense::click()
    } else {
        Sense::hover()
    };
    let (rect, mut resp) = ui.allocate_exact_size(Vec2::splat(size), sense);
    if enabled {
        resp = resp.on_hover_cursor(egui::CursorIcon::PointingHand);
    }

    if ui.is_rect_visible(rect) {
        let (fill, border, border_w) = button_visuals(
            enabled,
            active,
            highlighted,
            resp.hovered(),
            resp.is_pointer_button_down_on(),
        );
        let painter = ui.painter();
        painter.rect_filled(rect, CornerRadius::same(3), fill);
        painter.rect_stroke(
            rect,
            CornerRadius::same(3),
            Stroke::new(border_w, border),
            egui::StrokeKind::Inside,
        );

        let tk = active_theme_tokens();
        let inset = (size * 0.16).clamp(2.5, 5.0);
        let icon_rect = rect.shrink(inset);
        let icon_tint = if !enabled {
            Some(tk.disabled_text)
        } else {
            None
        };
        paint_cad_icon(painter, icon_rect, icon, icon_tint);
    }

    if !tooltip.is_empty() {
        resp = resp.on_hover_text(tooltip);
    }
    resp
}

fn button_visuals(
    enabled: bool,
    active: bool,
    highlighted: bool,
    hovered: bool,
    pressed: bool,
) -> (Color32, Color32, f32) {
    let tk = active_theme_tokens();
    let base_w = if tk.mode == ThemeMode::HighContrast {
        1.5
    } else {
        1.0
    };
    if !enabled {
        return (tk.faint_bg, tk.border, base_w);
    }
    if pressed {
        return (tk.active_bg, tk.accent_primary, base_w.max(1.25));
    }
    if active {
        return (tk.active_bg, tk.accent_primary, base_w.max(1.25));
    }
    if hovered {
        return (tk.hover_bg, tk.accent_info, base_w.max(1.15));
    }
    if highlighted {
        return (tk.info_bg, tk.accent_info, base_w.max(1.2));
    }
    (tk.surface_bg, tk.border, base_w)
}

struct Palette {
    navy: Color32,
    blue: Color32,
    blue_fill: Color32,
    gold_top: Color32,
    gold_side: Color32,
    gold_dark: Color32,
    red: Color32,
    red_fill: Color32,
    green: Color32,
    green_fill: Color32,
    amber: Color32,
    slate: Color32,
    steel: Color32,
    white: Color32,
}

impl Palette {
    fn from_tint(tint: Option<Color32>) -> Self {
        if let Some(c) = tint {
            let soft = Color32::from_rgba_unmultiplied(c.r(), c.g(), c.b(), 44);
            let mid = Color32::from_rgba_unmultiplied(c.r(), c.g(), c.b(), 78);
            let pale = Color32::from_rgba_unmultiplied(c.r(), c.g(), c.b(), 24);
            Self {
                navy: c,
                blue: c,
                blue_fill: soft,
                gold_top: soft,
                gold_side: mid,
                gold_dark: c,
                red: c,
                red_fill: soft,
                green: c,
                green_fill: soft,
                amber: c,
                slate: c,
                steel: pale,
                white: Color32::from_rgba_unmultiplied(255, 255, 255, 180),
            }
        } else {
            let tk = active_theme_tokens();
            if tk.mode == ThemeMode::Light {
                Self {
                    navy: CAD_NAVY,
                    blue: CAD_BLUE,
                    blue_fill: Color32::from_rgb(194, 220, 252),
                    gold_top: Color32::from_rgb(248, 214, 110),
                    gold_side: Color32::from_rgb(220, 170, 52),
                    gold_dark: Color32::from_rgb(138, 92, 16),
                    red: HAINBUCH_RED,
                    red_fill: Color32::from_rgb(252, 206, 208),
                    green: CAD_GREEN,
                    green_fill: Color32::from_rgb(196, 240, 214),
                    amber: CAD_AMBER,
                    slate: Color32::from_rgb(92, 114, 146),
                    steel: Color32::from_rgb(214, 222, 234),
                    white: SW_SURFACE_WHITE,
                }
            } else {
                Self {
                    navy: tk.text_primary,
                    blue: tk.accent_info,
                    blue_fill: Color32::from_rgb(56, 98, 160),
                    gold_top: Color32::from_rgb(252, 224, 128),
                    gold_side: Color32::from_rgb(232, 184, 68),
                    gold_dark: Color32::from_rgb(184, 134, 38),
                    red: tk.accent_primary,
                    red_fill: Color32::from_rgb(138, 46, 56),
                    green: tk.accent_success,
                    green_fill: Color32::from_rgb(30, 108, 76),
                    amber: tk.accent_warning,
                    slate: tk.text_secondary,
                    steel: Color32::from_rgb(122, 140, 166),
                    white: tk.surface_bg,
                }
            }
        }
    }
}

/// Paints a crisp HiDPI CAD vector icon inside `rect`.
pub fn paint_cad_icon(painter: &egui::Painter, rect: Rect, icon: CadIcon, tint: Option<Color32>) {
    let side = rect.width().min(rect.height()).max(4.0);
    let r = Rect::from_center_size(rect.center(), Vec2::splat(side));
    let pal = Palette::from_tint(tint);
    let sw = (side / 15.0).clamp(0.85, 2.2);
    let thin = (sw * 0.8).max(0.75);
    let bold = (sw * 1.25).min(2.6);

    let pt =
        |u: f32, v: f32| -> Pos2 { Pos2::new(r.min.x + u * r.width(), r.min.y + v * r.height()) };

    match icon {
        // =====================================================================
        // 3D FEATURES
        // =====================================================================
        CadIcon::ExtrudeBoss => {
            // 2D blue base profile
            poly(
                painter,
                vec![
                    pt(0.14, 0.74),
                    pt(0.54, 0.62),
                    pt(0.86, 0.74),
                    pt(0.46, 0.88),
                ],
                pal.blue_fill,
                Stroke::new(thin, pal.blue),
            );
            // Extruded golden 3D prism rising upward
            draw_iso_prism(
                painter,
                &pt,
                (0.20, 0.72),
                (0.48, 0.82),
                (0.78, 0.70),
                0.38,
                pal.gold_top,
                pal.gold_side,
                pal.gold_dark,
                Stroke::new(thin, pal.navy),
            );
            // Upward extrusion arrow
            draw_arrow(
                painter,
                pt(0.50, 0.34),
                pt(0.50, 0.10),
                side * 0.17,
                Stroke::new(bold, pal.blue),
            );
        }
        CadIcon::ExtrudeCut => {
            // Golden solid block
            draw_iso_prism(
                painter,
                &pt,
                (0.14, 0.76),
                (0.48, 0.88),
                (0.86, 0.74),
                0.34,
                pal.gold_top,
                pal.gold_side,
                pal.gold_dark,
                Stroke::new(thin, pal.navy),
            );
            // Red recessed pocket on top face
            poly(
                painter,
                vec![
                    pt(0.32, 0.42),
                    pt(0.50, 0.34),
                    pt(0.68, 0.42),
                    pt(0.50, 0.50),
                ],
                pal.red_fill,
                Stroke::new(sw, pal.red),
            );
            // Downward cut arrow
            draw_arrow(
                painter,
                pt(0.50, 0.10),
                pt(0.50, 0.40),
                side * 0.17,
                Stroke::new(bold, pal.red),
            );
        }
        CadIcon::RevolveBoss => {
            // Centerline axis
            draw_dash_dot(
                painter,
                pt(0.22, 0.08),
                pt(0.22, 0.92),
                Stroke::new(thin, pal.slate),
                side * 0.22,
                side * 0.10,
                side * 0.06,
            );
            // Revolved half-torus / solid profile
            poly(
                painter,
                vec![
                    pt(0.34, 0.28),
                    pt(0.76, 0.28),
                    pt(0.84, 0.48),
                    pt(0.76, 0.72),
                    pt(0.34, 0.72),
                ],
                pal.gold_top,
                Stroke::new(sw, pal.navy),
            );
            painter.line_segment(
                [pt(0.34, 0.50), pt(0.82, 0.50)],
                Stroke::new(thin, pal.gold_dark),
            );
            // Curved rotation arrow around axis
            draw_arc(
                painter,
                pt(0.22, 0.20),
                side * 0.16,
                side * 0.09,
                -0.4,
                PI + 0.4,
                14,
                Stroke::new(sw, pal.blue),
            );
            draw_arrow(
                painter,
                pt(0.32, 0.22),
                pt(0.38, 0.17),
                side * 0.12,
                Stroke::new(sw, pal.blue),
            );
        }
        CadIcon::RevolveCut => {
            draw_dash_dot(
                painter,
                pt(0.22, 0.08),
                pt(0.22, 0.92),
                Stroke::new(thin, pal.slate),
                side * 0.22,
                side * 0.10,
                side * 0.06,
            );
            poly(
                painter,
                vec![
                    pt(0.34, 0.24),
                    pt(0.80, 0.24),
                    pt(0.80, 0.76),
                    pt(0.34, 0.76),
                ],
                pal.gold_top,
                Stroke::new(thin, pal.navy),
            );
            // Cut groove notch
            poly(
                painter,
                vec![
                    pt(0.56, 0.36),
                    pt(0.82, 0.36),
                    pt(0.82, 0.64),
                    pt(0.56, 0.64),
                ],
                pal.red_fill,
                Stroke::new(sw, pal.red),
            );
            draw_arc(
                painter,
                pt(0.22, 0.20),
                side * 0.15,
                side * 0.08,
                -0.4,
                PI + 0.3,
                12,
                Stroke::new(sw, pal.red),
            );
        }
        CadIcon::Sweep => {
            // Swept S-curve tube
            let mut spine = Vec::new();
            for i in 0..=16 {
                let t = i as f32 / 16.0;
                let u = 0.18 + t * 0.64;
                let v = 0.78 - t * 0.56 + (t * TAU).sin() * 0.10;
                spine.push(pt(u, v));
            }
            painter.add(Shape::line(
                spine.clone(),
                Stroke::new(side * 0.22, pal.gold_top),
            ));
            painter.add(Shape::line(spine, Stroke::new(thin, pal.blue)));
            painter.circle_filled(pt(0.18, 0.78), side * 0.11, pal.gold_side);
            painter.circle_stroke(pt(0.18, 0.78), side * 0.11, Stroke::new(thin, pal.navy));
            painter.circle_filled(pt(0.82, 0.22), side * 0.11, pal.blue_fill);
            painter.circle_stroke(pt(0.82, 0.22), side * 0.11, Stroke::new(thin, pal.blue));
        }
        CadIcon::Loft => {
            // Tapered loft body connecting bottom wide ellipse and top narrow ellipse
            poly(
                painter,
                vec![
                    pt(0.14, 0.76),
                    pt(0.28, 0.24),
                    pt(0.72, 0.24),
                    pt(0.86, 0.76),
                ],
                pal.gold_top,
                Stroke::new(thin, pal.navy),
            );
            // Bottom profile ellipse
            draw_ellipse(
                painter,
                pt(0.50, 0.76),
                side * 0.36,
                side * 0.12,
                Stroke::new(sw, pal.blue),
            );
            // Mid guide line
            draw_dashed(
                painter,
                pt(0.22, 0.50),
                pt(0.78, 0.50),
                Stroke::new(thin, pal.gold_dark),
                side * 0.12,
                side * 0.08,
            );
            // Top profile ellipse
            draw_ellipse(
                painter,
                pt(0.50, 0.24),
                side * 0.22,
                side * 0.09,
                Stroke::new(sw, pal.blue),
            );
        }
        CadIcon::HoleWizard => {
            // Left & right section walls
            poly(
                painter,
                vec![
                    pt(0.10, 0.18),
                    pt(0.28, 0.18),
                    pt(0.28, 0.42),
                    pt(0.38, 0.42),
                    pt(0.38, 0.80),
                    pt(0.10, 0.80),
                ],
                pal.gold_top,
                Stroke::new(thin, pal.navy),
            );
            poly(
                painter,
                vec![
                    pt(0.90, 0.18),
                    pt(0.72, 0.18),
                    pt(0.72, 0.42),
                    pt(0.62, 0.42),
                    pt(0.62, 0.80),
                    pt(0.90, 0.80),
                ],
                pal.gold_side,
                Stroke::new(thin, pal.navy),
            );
            // Drill point V at bottom
            painter.line_segment([pt(0.38, 0.80), pt(0.50, 0.90)], Stroke::new(sw, pal.red));
            painter.line_segment([pt(0.62, 0.80), pt(0.50, 0.90)], Stroke::new(sw, pal.red));
            // Center axis
            draw_dash_dot(
                painter,
                pt(0.50, 0.08),
                pt(0.50, 0.92),
                Stroke::new(thin, pal.blue),
                side * 0.20,
                side * 0.09,
                side * 0.06,
            );
        }
        CadIcon::Thread => {
            // Cylinder shaft
            let shaft = Rect::from_min_max(pt(0.24, 0.12), pt(0.76, 0.88));
            painter.rect_filled(shaft, 1.0, pal.steel);
            painter.rect_stroke(
                shaft,
                1.0,
                Stroke::new(thin, pal.navy),
                egui::StrokeKind::Middle,
            );
            // Helical angled thread ridges
            for i in 0..5 {
                let v = 0.20 + i as f32 * 0.14;
                painter.line_segment([pt(0.22, v), pt(0.78, v + 0.08)], Stroke::new(sw, pal.blue));
            }
            // Side crest zig-zag indicator
            painter.line_segment([pt(0.24, 0.12), pt(0.76, 0.12)], Stroke::new(sw, pal.navy));
        }
        CadIcon::Knurl => {
            let cyl = Rect::from_min_max(pt(0.20, 0.14), pt(0.80, 0.86));
            painter.rect_filled(cyl, 1.5, pal.steel);
            painter.rect_stroke(
                cyl,
                1.5,
                Stroke::new(sw, pal.navy),
                egui::StrokeKind::Middle,
            );
            // Crisp DIN 82 diamond cross-hatch
            for i in 0..4 {
                let d = 0.16 * i as f32;
                painter.line_segment(
                    [pt(0.22, 0.22 + d), pt(0.78 - d * 0.6, 0.84)],
                    Stroke::new(thin, pal.gold_dark),
                );
                painter.line_segment(
                    [pt(0.22 + d * 0.6, 0.16), pt(0.78, 0.78 - d)],
                    Stroke::new(thin, pal.gold_dark),
                );
                painter.line_segment(
                    [pt(0.78, 0.22 + d), pt(0.22 + d * 0.6, 0.84)],
                    Stroke::new(thin, pal.navy),
                );
                painter.line_segment(
                    [pt(0.78 - d * 0.6, 0.16), pt(0.22, 0.78 - d)],
                    Stroke::new(thin, pal.navy),
                );
            }
        }
        CadIcon::Groove => {
            // Horizontal turned shaft with annular undercut groove
            poly(
                painter,
                vec![
                    pt(0.10, 0.24),
                    pt(0.38, 0.24),
                    pt(0.38, 0.40),
                    pt(0.62, 0.40),
                    pt(0.62, 0.24),
                    pt(0.90, 0.24),
                    pt(0.90, 0.76),
                    pt(0.62, 0.76),
                    pt(0.62, 0.60),
                    pt(0.38, 0.60),
                    pt(0.38, 0.76),
                    pt(0.10, 0.76),
                ],
                pal.steel,
                Stroke::new(thin, pal.navy),
            );
            // Highlighted red groove slots top & bottom
            painter.rect_filled(
                Rect::from_min_max(pt(0.39, 0.22), pt(0.61, 0.39)),
                0.0,
                pal.red_fill,
            );
            painter.rect_filled(
                Rect::from_min_max(pt(0.39, 0.61), pt(0.61, 0.78)),
                0.0,
                pal.red_fill,
            );
            painter.line_segment([pt(0.38, 0.40), pt(0.62, 0.40)], Stroke::new(sw, pal.red));
            painter.line_segment([pt(0.38, 0.60), pt(0.62, 0.60)], Stroke::new(sw, pal.red));
        }
        CadIcon::Fillet => {
            // Block corner with rounded blue fillet blend
            poly(
                painter,
                vec![
                    pt(0.16, 0.84),
                    pt(0.16, 0.38),
                    pt(0.38, 0.16),
                    pt(0.84, 0.16),
                    pt(0.84, 0.84),
                ],
                pal.gold_top,
                Stroke::new(thin, pal.navy),
            );
            // Dashed original sharp corner
            draw_dashed(
                painter,
                pt(0.16, 0.38),
                pt(0.16, 0.16),
                Stroke::new(thin, pal.slate),
                side * 0.10,
                side * 0.07,
            );
            draw_dashed(
                painter,
                pt(0.16, 0.16),
                pt(0.38, 0.16),
                Stroke::new(thin, pal.slate),
                side * 0.10,
                side * 0.07,
            );
            // Smooth blue fillet arc
            draw_arc(
                painter,
                pt(0.46, 0.46),
                side * 0.30,
                side * 0.30,
                PI,
                1.5 * PI,
                14,
                Stroke::new(bold, pal.blue),
            );
        }
        CadIcon::Chamfer => {
            poly(
                painter,
                vec![
                    pt(0.16, 0.84),
                    pt(0.16, 0.44),
                    pt(0.44, 0.16),
                    pt(0.84, 0.16),
                    pt(0.84, 0.84),
                ],
                pal.gold_top,
                Stroke::new(thin, pal.navy),
            );
            draw_dashed(
                painter,
                pt(0.16, 0.44),
                pt(0.16, 0.16),
                Stroke::new(thin, pal.slate),
                side * 0.10,
                side * 0.07,
            );
            draw_dashed(
                painter,
                pt(0.16, 0.16),
                pt(0.44, 0.16),
                Stroke::new(thin, pal.slate),
                side * 0.10,
                side * 0.07,
            );
            // Crisp 45-degree chamfer bevel
            painter.line_segment(
                [pt(0.16, 0.44), pt(0.44, 0.16)],
                Stroke::new(bold, pal.blue),
            );
        }
        CadIcon::Shell => {
            // Outer hollow shell box
            let outer = Rect::from_min_max(pt(0.14, 0.18), pt(0.86, 0.86));
            let inner = Rect::from_min_max(pt(0.28, 0.32), pt(0.72, 0.72));
            painter.rect_filled(outer, 1.0, pal.gold_top);
            painter.rect_stroke(
                outer,
                1.0,
                Stroke::new(sw, pal.navy),
                egui::StrokeKind::Middle,
            );
            painter.rect_filled(inner, 0.5, pal.white);
            painter.rect_stroke(
                inner,
                0.5,
                Stroke::new(sw, pal.blue),
                egui::StrokeKind::Middle,
            );
            // Corner miter depth lines
            painter.line_segment([outer.min, inner.min], Stroke::new(thin, pal.gold_dark));
            painter.line_segment(
                [
                    Pos2::new(outer.max.x, outer.min.y),
                    Pos2::new(inner.max.x, inner.min.y),
                ],
                Stroke::new(thin, pal.gold_dark),
            );
            painter.line_segment(
                [
                    Pos2::new(outer.min.x, outer.max.y),
                    Pos2::new(inner.min.x, inner.max.y),
                ],
                Stroke::new(thin, pal.gold_dark),
            );
            painter.line_segment([outer.max, inner.max], Stroke::new(thin, pal.gold_dark));
        }
        CadIcon::Draft => {
            // Tapered draft block
            poly(
                painter,
                vec![
                    pt(0.16, 0.84),
                    pt(0.28, 0.20),
                    pt(0.72, 0.20),
                    pt(0.84, 0.84),
                ],
                pal.gold_top,
                Stroke::new(sw, pal.navy),
            );
            // Vertical reference line + angle indicator
            draw_dashed(
                painter,
                pt(0.84, 0.84),
                pt(0.84, 0.14),
                Stroke::new(thin, pal.blue),
                side * 0.12,
                side * 0.08,
            );
            draw_arc(
                painter,
                pt(0.84, 0.84),
                side * 0.34,
                side * 0.34,
                -PI * 0.58,
                -PI * 0.50,
                8,
                Stroke::new(bold, pal.red),
            );
        }
        CadIcon::Mirror => {
            draw_dash_dot(
                painter,
                pt(0.50, 0.08),
                pt(0.50, 0.92),
                Stroke::new(sw, pal.blue),
                side * 0.20,
                side * 0.09,
                side * 0.05,
            );
            poly(
                painter,
                vec![
                    pt(0.12, 0.78),
                    pt(0.38, 0.78),
                    pt(0.38, 0.24),
                    pt(0.22, 0.36),
                ],
                pal.gold_top,
                Stroke::new(thin, pal.navy),
            );
            poly(
                painter,
                vec![
                    pt(0.88, 0.78),
                    pt(0.62, 0.78),
                    pt(0.62, 0.24),
                    pt(0.78, 0.36),
                ],
                pal.blue_fill,
                Stroke::new(thin, pal.blue),
            );
        }
        CadIcon::LinearPattern => {
            for row in 0..2 {
                for col in 0..2 {
                    let x0 = 0.14 + col as f32 * 0.42;
                    let y0 = 0.16 + row as f32 * 0.40;
                    let cell = Rect::from_min_max(pt(x0, y0), pt(x0 + 0.28, y0 + 0.26));
                    let fill = if row == 0 && col == 0 {
                        pal.gold_top
                    } else {
                        pal.blue_fill
                    };
                    let col_s = if row == 0 && col == 0 {
                        pal.navy
                    } else {
                        pal.blue
                    };
                    painter.rect_filled(cell, 1.0, fill);
                    painter.rect_stroke(
                        cell,
                        1.0,
                        Stroke::new(thin, col_s),
                        egui::StrokeKind::Middle,
                    );
                }
            }
            draw_arrow(
                painter,
                pt(0.44, 0.29),
                pt(0.55, 0.29),
                side * 0.10,
                Stroke::new(thin, pal.red),
            );
        }
        CadIcon::CircularPattern => {
            painter.circle_stroke(pt(0.50, 0.50), side * 0.30, Stroke::new(thin, pal.slate));
            painter.circle_filled(pt(0.50, 0.50), side * 0.06, pal.red);
            for i in 0..4 {
                let ang = (i as f32) * PI * 0.5;
                let c = pt(0.50 + 0.30 * ang.cos(), 0.50 + 0.30 * ang.sin());
                let fill = if i == 0 { pal.gold_top } else { pal.blue_fill };
                let stroke = if i == 0 { pal.navy } else { pal.blue };
                painter.circle_filled(c, side * 0.11, fill);
                painter.circle_stroke(c, side * 0.11, Stroke::new(thin, stroke));
            }
        }
        CadIcon::MoveFace => {
            draw_iso_prism(
                painter,
                &pt,
                (0.12, 0.76),
                (0.42, 0.86),
                (0.68, 0.74),
                0.38,
                pal.gold_top,
                pal.gold_side,
                pal.blue_fill,
                Stroke::new(thin, pal.navy),
            );
            draw_arrow(
                painter,
                pt(0.58, 0.58),
                pt(0.90, 0.58),
                side * 0.16,
                Stroke::new(bold, pal.blue),
            );
        }
        CadIcon::DeleteFace => {
            draw_iso_prism(
                painter,
                &pt,
                (0.14, 0.78),
                (0.48, 0.88),
                (0.84, 0.76),
                0.38,
                pal.gold_top,
                pal.red_fill,
                pal.gold_side,
                Stroke::new(thin, pal.navy),
            );
            painter.line_segment([pt(0.22, 0.52), pt(0.42, 0.76)], Stroke::new(bold, pal.red));
            painter.line_segment([pt(0.42, 0.52), pt(0.22, 0.76)], Stroke::new(bold, pal.red));
        }
        CadIcon::SplitFace => {
            let block = Rect::from_min_max(pt(0.14, 0.18), pt(0.86, 0.82));
            painter.rect_filled(
                Rect::from_min_max(pt(0.14, 0.18), pt(0.50, 0.82)),
                1.0,
                pal.gold_top,
            );
            painter.rect_filled(
                Rect::from_min_max(pt(0.50, 0.18), pt(0.86, 0.82)),
                1.0,
                pal.blue_fill,
            );
            painter.rect_stroke(
                block,
                1.0,
                Stroke::new(thin, pal.navy),
                egui::StrokeKind::Middle,
            );
            painter.line_segment([pt(0.50, 0.08), pt(0.50, 0.92)], Stroke::new(bold, pal.red));
        }
        CadIcon::DeepHeal => {
            // Shield / body frame with crisp emerald healing cross
            poly(
                painter,
                vec![
                    pt(0.50, 0.10),
                    pt(0.84, 0.24),
                    pt(0.76, 0.72),
                    pt(0.50, 0.90),
                    pt(0.24, 0.72),
                    pt(0.16, 0.24),
                ],
                pal.green_fill,
                Stroke::new(sw, pal.green),
            );
            painter.line_segment(
                [pt(0.50, 0.30), pt(0.50, 0.70)],
                Stroke::new(bold * 1.15, pal.green),
            );
            painter.line_segment(
                [pt(0.32, 0.50), pt(0.68, 0.50)],
                Stroke::new(bold * 1.15, pal.green),
            );
        }
        CadIcon::RefPlane => {
            poly(
                painter,
                vec![
                    pt(0.24, 0.20),
                    pt(0.88, 0.20),
                    pt(0.76, 0.80),
                    pt(0.12, 0.80),
                ],
                pal.blue_fill,
                Stroke::new(sw, pal.blue),
            );
            painter.line_segment(
                [pt(0.28, 0.32), pt(0.78, 0.32)],
                Stroke::new(thin, pal.white),
            );
        }
        CadIcon::RefAxis => {
            draw_dash_dot(
                painter,
                pt(0.14, 0.86),
                pt(0.86, 0.14),
                Stroke::new(bold, pal.blue),
                side * 0.24,
                side * 0.10,
                side * 0.06,
            );
            painter.circle_filled(pt(0.14, 0.86), side * 0.07, pal.navy);
            painter.circle_filled(pt(0.86, 0.14), side * 0.07, pal.navy);
        }
        CadIcon::RefPoint => {
            painter.line_segment(
                [pt(0.16, 0.50), pt(0.84, 0.50)],
                Stroke::new(thin, pal.blue),
            );
            painter.line_segment(
                [pt(0.50, 0.16), pt(0.50, 0.84)],
                Stroke::new(thin, pal.blue),
            );
            painter.circle_stroke(pt(0.50, 0.50), side * 0.20, Stroke::new(thin, pal.navy));
            painter.circle_filled(pt(0.50, 0.50), side * 0.09, pal.red);
        }
        CadIcon::BooleanCombine => {
            painter.rect_filled(
                Rect::from_min_max(pt(0.14, 0.18), pt(0.62, 0.66)),
                1.0,
                pal.gold_top,
            );
            painter.rect_stroke(
                Rect::from_min_max(pt(0.14, 0.18), pt(0.62, 0.66)),
                1.0,
                Stroke::new(sw, pal.navy),
                egui::StrokeKind::Middle,
            );
            painter.circle_filled(pt(0.62, 0.62), side * 0.24, pal.blue_fill);
            painter.circle_stroke(pt(0.62, 0.62), side * 0.24, Stroke::new(sw, pal.blue));
        }
        CadIcon::Library => {
            let b1 = Rect::from_min_max(pt(0.14, 0.18), pt(0.36, 0.82));
            let b2 = Rect::from_min_max(pt(0.39, 0.24), pt(0.61, 0.82));
            let b3 = Rect::from_min_max(pt(0.64, 0.14), pt(0.86, 0.82));
            painter.rect_filled(b1, 1.0, pal.gold_top);
            painter.rect_filled(b2, 1.0, pal.blue_fill);
            painter.rect_filled(b3, 1.0, pal.red_fill);
            for bx in [b1, b2, b3] {
                painter.rect_stroke(
                    bx,
                    1.0,
                    Stroke::new(thin, pal.navy),
                    egui::StrokeKind::Middle,
                );
            }
            painter.line_segment([pt(0.08, 0.86), pt(0.92, 0.86)], Stroke::new(sw, pal.navy));
        }

        // =====================================================================
        // 2D SKETCH
        // =====================================================================
        CadIcon::NewSketch => {
            let frame = Rect::from_min_max(pt(0.12, 0.20), pt(0.76, 0.86));
            painter.rect_filled(frame, 1.0, pal.blue_fill);
            painter.rect_stroke(
                frame,
                1.0,
                Stroke::new(sw, pal.blue),
                egui::StrokeKind::Middle,
            );
            painter.circle_stroke(pt(0.44, 0.54), side * 0.18, Stroke::new(thin, pal.navy));
            // Crisp green '+' badge in top-right
            painter.line_segment(
                [pt(0.76, 0.12), pt(0.76, 0.40)],
                Stroke::new(bold, pal.green),
            );
            painter.line_segment(
                [pt(0.62, 0.26), pt(0.90, 0.26)],
                Stroke::new(bold, pal.green),
            );
        }
        CadIcon::FinishSketch => {
            let frame = Rect::from_min_max(pt(0.12, 0.16), pt(0.88, 0.86));
            painter.rect_filled(frame, 1.5, pal.green_fill);
            painter.rect_stroke(
                frame,
                1.5,
                Stroke::new(thin, pal.green),
                egui::StrokeKind::Middle,
            );
            painter.add(Shape::line(
                vec![pt(0.24, 0.54), pt(0.44, 0.72), pt(0.78, 0.30)],
                Stroke::new(bold * 1.15, pal.green),
            ));
        }
        CadIcon::CancelSketch => {
            let frame = Rect::from_min_max(pt(0.12, 0.16), pt(0.88, 0.86));
            painter.rect_filled(frame, 1.5, pal.red_fill);
            painter.rect_stroke(
                frame,
                1.5,
                Stroke::new(thin, pal.red),
                egui::StrokeKind::Middle,
            );
            painter.line_segment(
                [pt(0.28, 0.30), pt(0.72, 0.72)],
                Stroke::new(bold * 1.1, pal.red),
            );
            painter.line_segment(
                [pt(0.72, 0.30), pt(0.28, 0.72)],
                Stroke::new(bold * 1.1, pal.red),
            );
        }
        CadIcon::EditPlane => {
            poly(
                painter,
                vec![
                    pt(0.22, 0.28),
                    pt(0.84, 0.28),
                    pt(0.72, 0.84),
                    pt(0.10, 0.84),
                ],
                pal.blue_fill,
                Stroke::new(sw, pal.blue),
            );
            // Pencil diagonal accent
            painter.line_segment(
                [pt(0.56, 0.54), pt(0.88, 0.16)],
                Stroke::new(bold, pal.amber),
            );
            painter.circle_filled(pt(0.54, 0.56), side * 0.06, pal.navy);
        }
        CadIcon::Select => {
            poly(
                painter,
                vec![
                    pt(0.24, 0.12),
                    pt(0.24, 0.82),
                    pt(0.44, 0.64),
                    pt(0.60, 0.88),
                    pt(0.72, 0.82),
                    pt(0.56, 0.58),
                    pt(0.80, 0.56),
                ],
                pal.white,
                Stroke::new(sw, pal.navy),
            );
        }
        CadIcon::Line => {
            painter.line_segment(
                [pt(0.18, 0.82), pt(0.82, 0.18)],
                Stroke::new(bold, pal.blue),
            );
            painter.circle_filled(pt(0.18, 0.82), side * 0.09, pal.red);
            painter.circle_filled(pt(0.82, 0.18), side * 0.09, pal.red);
        }
        CadIcon::Centerline => {
            // Unmistakable DIN ISO 128 dash-dot construction centerline (Hilfslinie)
            draw_dash_dot(
                painter,
                pt(0.12, 0.84),
                pt(0.88, 0.16),
                Stroke::new(bold, pal.slate),
                side * 0.26,
                side * 0.10,
                side * 0.06,
            );
            painter.circle_stroke(pt(0.12, 0.84), side * 0.08, Stroke::new(thin, pal.blue));
            painter.circle_stroke(pt(0.88, 0.16), side * 0.08, Stroke::new(thin, pal.blue));
        }
        CadIcon::Circle => {
            painter.circle_stroke(pt(0.50, 0.50), side * 0.34, Stroke::new(bold, pal.blue));
            painter.circle_filled(pt(0.50, 0.50), side * 0.08, pal.red);
            painter.circle_filled(pt(0.84, 0.50), side * 0.07, pal.navy);
        }
        CadIcon::Arc => {
            draw_arc(
                painter,
                pt(0.52, 0.58),
                side * 0.34,
                side * 0.34,
                PI * 0.92,
                PI * 1.98,
                16,
                Stroke::new(bold, pal.blue),
            );
            painter.circle_filled(pt(0.19, 0.66), side * 0.08, pal.red);
            painter.circle_filled(pt(0.50, 0.24), side * 0.08, pal.red);
            painter.circle_filled(pt(0.86, 0.56), side * 0.08, pal.red);
        }
        CadIcon::Ellipse => {
            // Rotated analytical ellipse with major/minor axes and 3 control dots
            let c = pt(0.50, 0.50);
            let rx = side * 0.40;
            let ry = side * 0.23;
            let rot = -0.35_f32;
            let (sr, cr) = rot.sin_cos();
            let n = 24usize;
            let mut pts = Vec::with_capacity(n);
            for i in 0..n {
                let a = (i as f32) * TAU / (n as f32);
                let lx = rx * a.cos();
                let ly = ry * a.sin();
                pts.push(Pos2::new(c.x + lx * cr - ly * sr, c.y + lx * sr + ly * cr));
            }
            painter.add(Shape::closed_line(pts, Stroke::new(bold, pal.blue)));
            let maj_end = Pos2::new(c.x + rx * cr, c.y + rx * sr);
            let min_end = Pos2::new(c.x - ry * sr, c.y + ry * cr);
            draw_dashed(
                painter,
                Pos2::new(c.x - rx * cr, c.y - rx * sr),
                maj_end,
                Stroke::new(thin, pal.slate),
                side * 0.12,
                side * 0.07,
            );
            painter.line_segment([c, min_end], Stroke::new(thin, pal.slate));
            painter.circle_filled(c, side * 0.075, pal.red);
            painter.circle_filled(maj_end, side * 0.07, pal.navy);
            painter.circle_filled(min_end, side * 0.065, pal.green);
        }
        CadIcon::Spline => {
            // Smooth S-curve cubic B-spline with subtle control polygon & control points
            let p0 = pt(0.14, 0.78);
            let p1 = pt(0.34, 0.16);
            let p2 = pt(0.66, 0.84);
            let p3 = pt(0.86, 0.22);
            draw_dashed(
                painter,
                p0,
                p1,
                Stroke::new(thin, pal.slate),
                side * 0.10,
                side * 0.07,
            );
            draw_dashed(
                painter,
                p1,
                p2,
                Stroke::new(thin, pal.slate),
                side * 0.10,
                side * 0.07,
            );
            draw_dashed(
                painter,
                p2,
                p3,
                Stroke::new(thin, pal.slate),
                side * 0.10,
                side * 0.07,
            );
            let segs = 18usize;
            let mut curve = Vec::with_capacity(segs + 1);
            for i in 0..=segs {
                let t = i as f32 / segs as f32;
                let u = 1.0 - t;
                let x = u * u * u * p0.x
                    + 3.0 * u * u * t * p1.x
                    + 3.0 * u * t * t * p2.x
                    + t * t * t * p3.x;
                let y = u * u * u * p0.y
                    + 3.0 * u * u * t * p1.y
                    + 3.0 * u * t * t * p2.y
                    + t * t * t * p3.y;
                curve.push(Pos2::new(x, y));
            }
            painter.add(Shape::line(curve, Stroke::new(bold, pal.blue)));
            painter.circle_filled(p0, side * 0.075, pal.red);
            painter.circle_filled(pt(0.50, 0.50), side * 0.07, pal.red);
            painter.circle_filled(p3, side * 0.075, pal.red);
        }
        CadIcon::Sketch3D => {
            // Spatial 3D XYZ origin triad + rising 3D helical/spline path
            let o = pt(0.20, 0.78);
            painter.line_segment([o, pt(0.46, 0.84)], Stroke::new(sw, pal.red));
            painter.line_segment([o, pt(0.20, 0.48)], Stroke::new(sw, pal.green));
            painter.line_segment([o, pt(0.08, 0.90)], Stroke::new(sw, pal.navy));
            let pts_3d = vec![
                pt(0.26, 0.68),
                pt(0.44, 0.56),
                pt(0.36, 0.42),
                pt(0.62, 0.34),
                pt(0.54, 0.22),
                pt(0.84, 0.18),
            ];
            painter.add(Shape::line(pts_3d, Stroke::new(bold, pal.blue)));
            painter.circle_filled(pt(0.26, 0.68), side * 0.075, pal.amber);
            painter.circle_filled(pt(0.62, 0.34), side * 0.07, pal.red);
            painter.circle_filled(pt(0.84, 0.18), side * 0.075, pal.red);
        }
        CadIcon::Rectangle => {
            let box_r = Rect::from_min_max(pt(0.16, 0.22), pt(0.84, 0.78));
            painter.rect_filled(box_r, 0.5, pal.blue_fill);
            painter.rect_stroke(
                box_r,
                0.5,
                Stroke::new(bold, pal.blue),
                egui::StrokeKind::Middle,
            );
            painter.circle_filled(pt(0.16, 0.22), side * 0.08, pal.red);
            painter.circle_filled(pt(0.84, 0.78), side * 0.08, pal.red);
        }
        CadIcon::Slot => {
            // Obround / stadium slot with center axis
            painter.line_segment(
                [pt(0.32, 0.28), pt(0.68, 0.28)],
                Stroke::new(bold, pal.blue),
            );
            painter.line_segment(
                [pt(0.32, 0.72), pt(0.68, 0.72)],
                Stroke::new(bold, pal.blue),
            );
            draw_arc(
                painter,
                pt(0.32, 0.50),
                side * 0.22,
                side * 0.22,
                PI * 0.5,
                PI * 1.5,
                12,
                Stroke::new(bold, pal.blue),
            );
            draw_arc(
                painter,
                pt(0.68, 0.50),
                side * 0.22,
                side * 0.22,
                -PI * 0.5,
                PI * 0.5,
                12,
                Stroke::new(bold, pal.blue),
            );
            draw_dash_dot(
                painter,
                pt(0.24, 0.50),
                pt(0.76, 0.50),
                Stroke::new(thin, pal.slate),
                side * 0.16,
                side * 0.08,
                side * 0.05,
            );
            painter.circle_filled(pt(0.32, 0.50), side * 0.06, pal.red);
            painter.circle_filled(pt(0.68, 0.50), side * 0.06, pal.red);
        }
        CadIcon::Polygon => {
            let mut hex = Vec::with_capacity(6);
            for i in 0..6 {
                let a = (i as f32) * TAU / 6.0 - PI / 6.0;
                hex.push(pt(0.50 + 0.36 * a.cos(), 0.50 + 0.36 * a.sin()));
            }
            poly(painter, hex, pal.blue_fill, Stroke::new(bold, pal.blue));
            painter.circle_filled(pt(0.50, 0.50), side * 0.07, pal.red);
        }
        CadIcon::Point => {
            painter.line_segment(
                [pt(0.20, 0.50), pt(0.80, 0.50)],
                Stroke::new(thin, pal.navy),
            );
            painter.line_segment(
                [pt(0.50, 0.20), pt(0.50, 0.80)],
                Stroke::new(thin, pal.navy),
            );
            painter.circle_filled(pt(0.50, 0.50), side * 0.14, pal.red);
            painter.circle_stroke(pt(0.50, 0.50), side * 0.24, Stroke::new(thin, pal.blue));
        }
        CadIcon::SmartDim => {
            // Witness lines
            painter.line_segment(
                [pt(0.18, 0.22), pt(0.18, 0.82)],
                Stroke::new(thin, pal.navy),
            );
            painter.line_segment(
                [pt(0.82, 0.22), pt(0.82, 0.82)],
                Stroke::new(thin, pal.navy),
            );
            // Dimension line with dual arrows
            draw_arrow(
                painter,
                pt(0.50, 0.58),
                pt(0.20, 0.58),
                side * 0.14,
                Stroke::new(sw, pal.blue),
            );
            draw_arrow(
                painter,
                pt(0.50, 0.58),
                pt(0.80, 0.58),
                side * 0.14,
                Stroke::new(sw, pal.blue),
            );
            // Stylized dimension value bar above line
            painter.line_segment([pt(0.36, 0.34), pt(0.64, 0.34)], Stroke::new(bold, pal.red));
        }
        CadIcon::Trim => {
            // Vertical boundary line
            painter.line_segment([pt(0.50, 0.12), pt(0.50, 0.88)], Stroke::new(sw, pal.navy));
            // Kept left segment
            painter.line_segment(
                [pt(0.12, 0.52), pt(0.50, 0.52)],
                Stroke::new(bold, pal.blue),
            );
            // Trimmed dashed right stub + red slash
            draw_dashed(
                painter,
                pt(0.54, 0.52),
                pt(0.88, 0.52),
                Stroke::new(sw, pal.red),
                side * 0.10,
                side * 0.07,
            );
            painter.line_segment([pt(0.64, 0.36), pt(0.82, 0.68)], Stroke::new(bold, pal.red));
        }
        CadIcon::Extend => {
            // Target boundary wall
            painter.line_segment(
                [pt(0.82, 0.14), pt(0.82, 0.86)],
                Stroke::new(bold, pal.navy),
            );
            // Existing segment
            painter.line_segment(
                [pt(0.12, 0.50), pt(0.46, 0.50)],
                Stroke::new(bold, pal.blue),
            );
            // Extension arrow reaching wall
            draw_arrow(
                painter,
                pt(0.48, 0.50),
                pt(0.78, 0.50),
                side * 0.14,
                Stroke::new(sw, pal.green),
            );
        }
        CadIcon::SplitEntity => {
            painter.line_segment(
                [pt(0.12, 0.52), pt(0.40, 0.52)],
                Stroke::new(bold, pal.blue),
            );
            painter.line_segment(
                [pt(0.60, 0.52), pt(0.88, 0.52)],
                Stroke::new(bold, pal.blue),
            );
            // Red split cut indicator
            painter.line_segment([pt(0.50, 0.18), pt(0.50, 0.84)], Stroke::new(bold, pal.red));
            painter.circle_filled(pt(0.50, 0.52), side * 0.09, pal.red);
        }
        CadIcon::SketchFillet => {
            painter.line_segment(
                [pt(0.18, 0.82), pt(0.18, 0.46)],
                Stroke::new(bold, pal.navy),
            );
            painter.line_segment(
                [pt(0.46, 0.18), pt(0.82, 0.18)],
                Stroke::new(bold, pal.navy),
            );
            draw_dashed(
                painter,
                pt(0.18, 0.44),
                pt(0.18, 0.18),
                Stroke::new(thin, pal.slate),
                side * 0.09,
                side * 0.06,
            );
            draw_dashed(
                painter,
                pt(0.18, 0.18),
                pt(0.44, 0.18),
                Stroke::new(thin, pal.slate),
                side * 0.09,
                side * 0.06,
            );
            draw_arc(
                painter,
                pt(0.46, 0.46),
                side * 0.28,
                side * 0.28,
                PI,
                1.5 * PI,
                12,
                Stroke::new(bold, pal.blue),
            );
        }
        CadIcon::SketchChamfer => {
            painter.line_segment(
                [pt(0.18, 0.82), pt(0.18, 0.48)],
                Stroke::new(bold, pal.navy),
            );
            painter.line_segment(
                [pt(0.48, 0.18), pt(0.82, 0.18)],
                Stroke::new(bold, pal.navy),
            );
            draw_dashed(
                painter,
                pt(0.18, 0.46),
                pt(0.18, 0.18),
                Stroke::new(thin, pal.slate),
                side * 0.09,
                side * 0.06,
            );
            draw_dashed(
                painter,
                pt(0.18, 0.18),
                pt(0.46, 0.18),
                Stroke::new(thin, pal.slate),
                side * 0.09,
                side * 0.06,
            );
            painter.line_segment(
                [pt(0.18, 0.48), pt(0.48, 0.18)],
                Stroke::new(bold, pal.blue),
            );
        }
        CadIcon::Offset => {
            // Outer profile
            painter.add(Shape::line(
                vec![pt(0.14, 0.84), pt(0.14, 0.18), pt(0.84, 0.18)],
                Stroke::new(bold, pal.navy),
            ));
            // Inner parallel offset profile
            painter.add(Shape::line(
                vec![pt(0.42, 0.84), pt(0.42, 0.46), pt(0.84, 0.46)],
                Stroke::new(bold, pal.blue),
            ));
            draw_arrow(
                painter,
                pt(0.20, 0.24),
                pt(0.38, 0.42),
                side * 0.12,
                Stroke::new(sw, pal.red),
            );
        }
        CadIcon::SketchMirror => {
            draw_dash_dot(
                painter,
                pt(0.50, 0.10),
                pt(0.50, 0.90),
                Stroke::new(sw, pal.red),
                side * 0.20,
                side * 0.09,
                side * 0.05,
            );
            poly(
                painter,
                vec![pt(0.14, 0.74), pt(0.38, 0.74), pt(0.38, 0.26)],
                pal.navy,
                Stroke::new(thin, pal.navy),
            );
            poly(
                painter,
                vec![pt(0.86, 0.74), pt(0.62, 0.74), pt(0.62, 0.26)],
                pal.blue_fill,
                Stroke::new(sw, pal.blue),
            );
        }
        CadIcon::ConvertEntities => {
            // Projected 3D gray edge on top -> bold blue 2D edge on bottom
            painter.line_segment([pt(0.16, 0.26), pt(0.84, 0.26)], Stroke::new(sw, pal.slate));
            draw_arrow(
                painter,
                pt(0.50, 0.30),
                pt(0.50, 0.66),
                side * 0.15,
                Stroke::new(sw, pal.green),
            );
            painter.line_segment(
                [pt(0.14, 0.76), pt(0.86, 0.76)],
                Stroke::new(bold * 1.15, pal.blue),
            );
            painter.circle_filled(pt(0.14, 0.76), side * 0.07, pal.blue);
            painter.circle_filled(pt(0.86, 0.76), side * 0.07, pal.blue);
        }
        CadIcon::AutoConstrain => {
            // Green geometric constraint badge (perpendicular square + locked check)
            let badge = Rect::from_min_max(pt(0.14, 0.14), pt(0.86, 0.86));
            painter.rect_filled(badge, 2.0, pal.green_fill);
            painter.rect_stroke(
                badge,
                2.0,
                Stroke::new(sw, pal.green),
                egui::StrokeKind::Middle,
            );
            painter.line_segment(
                [pt(0.28, 0.70), pt(0.72, 0.70)],
                Stroke::new(bold, pal.navy),
            );
            painter.line_segment(
                [pt(0.50, 0.28), pt(0.50, 0.70)],
                Stroke::new(bold, pal.navy),
            );
            painter.rect_stroke(
                Rect::from_min_max(pt(0.50, 0.54), pt(0.66, 0.70)),
                0.0,
                Stroke::new(thin, pal.green),
                egui::StrokeKind::Middle,
            );
        }
        CadIcon::ToggleConstruction => {
            // Solid profile line (top) <-> Dash-dot Hilfslinie (bottom)
            painter.line_segment(
                [pt(0.12, 0.24), pt(0.88, 0.24)],
                Stroke::new(bold, pal.navy),
            );
            draw_dash_dot(
                painter,
                pt(0.12, 0.76),
                pt(0.88, 0.76),
                Stroke::new(bold, pal.blue),
                side * 0.24,
                side * 0.10,
                side * 0.06,
            );
            // Vertical swap arrows in center
            draw_arrow(
                painter,
                pt(0.36, 0.64),
                pt(0.36, 0.34),
                side * 0.12,
                Stroke::new(sw, pal.green),
            );
            draw_arrow(
                painter,
                pt(0.64, 0.34),
                pt(0.64, 0.64),
                side * 0.12,
                Stroke::new(sw, pal.blue),
            );
        }

        // =====================================================================
        // EVALUATE / VIEW / HEADS-UP
        // =====================================================================
        CadIcon::Measure => {
            // Diagonal caliper / ruler with tick marks
            poly(
                painter,
                vec![
                    pt(0.12, 0.68),
                    pt(0.68, 0.12),
                    pt(0.88, 0.32),
                    pt(0.32, 0.88),
                ],
                pal.gold_top,
                Stroke::new(sw, pal.navy),
            );
            for i in 1..4 {
                let t = i as f32 * 0.24;
                let a = pt(0.16 + t * 0.56, 0.64 - t * 0.56);
                let b = pt(0.24 + t * 0.56, 0.72 - t * 0.56);
                painter.line_segment([a, b], Stroke::new(thin, pal.navy));
            }
        }
        CadIcon::MassProps => {
            // Industrial balance scale
            painter.line_segment([pt(0.50, 0.18), pt(0.50, 0.84)], Stroke::new(sw, pal.navy));
            painter.line_segment(
                [pt(0.28, 0.84), pt(0.72, 0.84)],
                Stroke::new(bold, pal.navy),
            );
            painter.line_segment([pt(0.16, 0.34), pt(0.84, 0.34)], Stroke::new(sw, pal.blue));
            poly(
                painter,
                vec![pt(0.10, 0.62), pt(0.34, 0.62), pt(0.22, 0.36)],
                pal.gold_top,
                Stroke::new(thin, pal.navy),
            );
            poly(
                painter,
                vec![pt(0.66, 0.62), pt(0.90, 0.62), pt(0.78, 0.36)],
                pal.gold_top,
                Stroke::new(thin, pal.navy),
            );
        }
        CadIcon::Profiler => {
            painter.line_segment([pt(0.12, 0.84), pt(0.88, 0.84)], Stroke::new(sw, pal.navy));
            painter.rect_filled(
                Rect::from_min_max(pt(0.18, 0.56), pt(0.36, 0.84)),
                0.5,
                pal.green,
            );
            painter.rect_filled(
                Rect::from_min_max(pt(0.41, 0.34), pt(0.59, 0.84)),
                0.5,
                pal.blue,
            );
            painter.rect_filled(
                Rect::from_min_max(pt(0.64, 0.18), pt(0.82, 0.84)),
                0.5,
                pal.red,
            );
        }
        CadIcon::GeometryAudit => {
            painter.circle_filled(pt(0.42, 0.42), side * 0.28, pal.blue_fill);
            painter.circle_stroke(pt(0.42, 0.42), side * 0.28, Stroke::new(bold, pal.navy));
            painter.line_segment(
                [pt(0.62, 0.62), pt(0.86, 0.86)],
                Stroke::new(bold * 1.2, pal.navy),
            );
            painter.add(Shape::line(
                vec![pt(0.30, 0.44), pt(0.40, 0.54), pt(0.56, 0.34)],
                Stroke::new(sw, pal.green),
            ));
        }
        CadIcon::SectionView => {
            // Left solid half
            painter.rect_filled(
                Rect::from_min_max(pt(0.14, 0.20), pt(0.50, 0.82)),
                1.0,
                pal.gold_top,
            );
            painter.rect_stroke(
                Rect::from_min_max(pt(0.14, 0.20), pt(0.50, 0.82)),
                1.0,
                Stroke::new(thin, pal.navy),
                egui::StrokeKind::Middle,
            );
            // Hatched section half on right
            painter.rect_filled(
                Rect::from_min_max(pt(0.50, 0.20), pt(0.86, 0.82)),
                1.0,
                pal.red_fill,
            );
            painter.rect_stroke(
                Rect::from_min_max(pt(0.50, 0.20), pt(0.86, 0.82)),
                1.0,
                Stroke::new(thin, pal.red),
                egui::StrokeKind::Middle,
            );
            for i in 0..3 {
                let d = i as f32 * 0.16;
                painter.line_segment(
                    [pt(0.52, 0.34 + d), pt(0.84, 0.22 + d)],
                    Stroke::new(thin, pal.red),
                );
            }
            // Cutting plane line
            draw_dash_dot(
                painter,
                pt(0.50, 0.08),
                pt(0.50, 0.92),
                Stroke::new(bold, pal.red),
                side * 0.20,
                side * 0.08,
                side * 0.05,
            );
        }
        CadIcon::FitView => {
            // 4 corner zoom-to-fit brackets
            let b = Stroke::new(bold, pal.blue);
            painter.add(Shape::line(
                vec![pt(0.14, 0.34), pt(0.14, 0.14), pt(0.34, 0.14)],
                b,
            ));
            painter.add(Shape::line(
                vec![pt(0.66, 0.14), pt(0.86, 0.14), pt(0.86, 0.34)],
                b,
            ));
            painter.add(Shape::line(
                vec![pt(0.14, 0.66), pt(0.14, 0.86), pt(0.34, 0.86)],
                b,
            ));
            painter.add(Shape::line(
                vec![pt(0.66, 0.86), pt(0.86, 0.86), pt(0.86, 0.66)],
                b,
            ));
            painter.rect_filled(
                Rect::from_min_max(pt(0.34, 0.34), pt(0.66, 0.66)),
                1.0,
                pal.gold_top,
            );
            painter.rect_stroke(
                Rect::from_min_max(pt(0.34, 0.34), pt(0.66, 0.66)),
                1.0,
                Stroke::new(thin, pal.navy),
                egui::StrokeKind::Middle,
            );
        }
        CadIcon::PrevView => {
            draw_arc(
                painter,
                pt(0.52, 0.54),
                side * 0.30,
                side * 0.28,
                -PI * 0.85,
                PI * 0.55,
                16,
                Stroke::new(bold, pal.blue),
            );
            draw_arrow(
                painter,
                pt(0.34, 0.34),
                pt(0.20, 0.42),
                side * 0.16,
                Stroke::new(bold, pal.blue),
            );
        }
        CadIcon::NormalTo => {
            poly(
                painter,
                vec![
                    pt(0.18, 0.34),
                    pt(0.82, 0.34),
                    pt(0.72, 0.84),
                    pt(0.08, 0.84),
                ],
                pal.blue_fill,
                Stroke::new(sw, pal.blue),
            );
            draw_arrow(
                painter,
                pt(0.48, 0.58),
                pt(0.48, 0.12),
                side * 0.17,
                Stroke::new(bold, pal.red),
            );
        }
        CadIcon::ViewOrientation => {
            draw_iso_prism(
                painter,
                &pt,
                (0.16, 0.72),
                (0.50, 0.88),
                (0.84, 0.72),
                0.40,
                pal.blue_fill,
                pal.gold_top,
                pal.steel,
                Stroke::new(sw, pal.navy),
            );
        }
        CadIcon::DisplayShaded => {
            draw_iso_prism(
                painter,
                &pt,
                (0.16, 0.72),
                (0.50, 0.88),
                (0.84, 0.72),
                0.40,
                pal.steel,
                pal.blue_fill,
                pal.slate,
                Stroke::new(thin, pal.navy),
            );
        }
        CadIcon::DisplayWireframe => {
            // Wireframe isometric cube with dashed back edges
            let a = pt(0.16, 0.34);
            let b = pt(0.50, 0.18);
            let c = pt(0.84, 0.34);
            let d = pt(0.50, 0.50);
            let a2 = pt(0.16, 0.72);
            let b2 = pt(0.50, 0.56);
            let c2 = pt(0.84, 0.72);
            let d2 = pt(0.50, 0.88);
            // Hidden back edges
            draw_dashed(
                painter,
                b,
                b2,
                Stroke::new(thin, pal.slate),
                side * 0.10,
                side * 0.07,
            );
            draw_dashed(
                painter,
                b2,
                a2,
                Stroke::new(thin, pal.slate),
                side * 0.10,
                side * 0.07,
            );
            draw_dashed(
                painter,
                b2,
                c2,
                Stroke::new(thin, pal.slate),
                side * 0.10,
                side * 0.07,
            );
            // Visible front edges
            let s = Stroke::new(sw, pal.navy);
            for [p0, p1] in [
                [a, b],
                [b, c],
                [c, d],
                [d, a],
                [a, a2],
                [d, d2],
                [c, c2],
                [a2, d2],
                [d2, c2],
            ] {
                painter.line_segment([p0, p1], s);
            }
        }
        CadIcon::Visibility => {
            draw_arc(
                painter,
                pt(0.50, 0.76),
                side * 0.42,
                side * 0.44,
                PI * 1.22,
                PI * 1.78,
                12,
                Stroke::new(sw, pal.navy),
            );
            draw_arc(
                painter,
                pt(0.50, 0.24),
                side * 0.42,
                side * 0.44,
                PI * 0.22,
                PI * 0.78,
                12,
                Stroke::new(sw, pal.navy),
            );
            painter.circle_filled(pt(0.50, 0.50), side * 0.16, pal.blue_fill);
            painter.circle_stroke(pt(0.50, 0.50), side * 0.16, Stroke::new(sw, pal.blue));
            painter.circle_filled(pt(0.50, 0.50), side * 0.07, pal.navy);
        }
        CadIcon::Projection => {
            // Perspective frustum trapezoid
            poly(
                painter,
                vec![
                    pt(0.28, 0.22),
                    pt(0.72, 0.22),
                    pt(0.88, 0.80),
                    pt(0.12, 0.80),
                ],
                pal.blue_fill,
                Stroke::new(sw, pal.blue),
            );
            painter.line_segment(
                [pt(0.50, 0.10), pt(0.28, 0.22)],
                Stroke::new(thin, pal.slate),
            );
            painter.line_segment(
                [pt(0.50, 0.10), pt(0.72, 0.22)],
                Stroke::new(thin, pal.slate),
            );
        }
        CadIcon::MouseGestures => {
            painter.circle_filled(pt(0.50, 0.50), side * 0.38, pal.blue_fill);
            painter.circle_stroke(pt(0.50, 0.50), side * 0.38, Stroke::new(sw, pal.blue));
            painter.line_segment(
                [pt(0.14, 0.50), pt(0.86, 0.50)],
                Stroke::new(thin, pal.navy),
            );
            painter.line_segment(
                [pt(0.50, 0.14), pt(0.50, 0.86)],
                Stroke::new(thin, pal.navy),
            );
            painter.circle_filled(pt(0.50, 0.50), side * 0.11, pal.red);
        }

        // =====================================================================
        // ASSEMBLY / DRAWING / ENGINEERING
        // =====================================================================
        CadIcon::Assembly => {
            draw_iso_prism(
                painter,
                &pt,
                (0.10, 0.72),
                (0.36, 0.84),
                (0.60, 0.72),
                0.32,
                pal.gold_top,
                pal.gold_side,
                pal.gold_dark,
                Stroke::new(thin, pal.navy),
            );
            draw_iso_prism(
                painter,
                &pt,
                (0.42, 0.54),
                (0.66, 0.64),
                (0.90, 0.52),
                0.30,
                pal.blue_fill,
                pal.blue,
                pal.slate,
                Stroke::new(thin, pal.navy),
            );
        }
        CadIcon::Mate => {
            // Interlocking CAD constraint rings
            painter.circle_stroke(pt(0.36, 0.52), side * 0.22, Stroke::new(bold, pal.navy));
            painter.circle_stroke(pt(0.64, 0.48), side * 0.22, Stroke::new(bold, pal.blue));
            painter.circle_filled(pt(0.50, 0.50), side * 0.07, pal.red);
        }
        CadIcon::Explode => {
            painter.rect_filled(
                Rect::from_min_max(pt(0.10, 0.54), pt(0.42, 0.86)),
                1.0,
                pal.gold_top,
            );
            painter.rect_stroke(
                Rect::from_min_max(pt(0.10, 0.54), pt(0.42, 0.86)),
                1.0,
                Stroke::new(thin, pal.navy),
                egui::StrokeKind::Middle,
            );
            painter.rect_filled(
                Rect::from_min_max(pt(0.58, 0.14), pt(0.90, 0.46)),
                1.0,
                pal.blue_fill,
            );
            painter.rect_stroke(
                Rect::from_min_max(pt(0.58, 0.14), pt(0.90, 0.46)),
                1.0,
                Stroke::new(thin, pal.blue),
                egui::StrokeKind::Middle,
            );
            draw_dashed(
                painter,
                pt(0.38, 0.60),
                pt(0.62, 0.38),
                Stroke::new(sw, pal.red),
                side * 0.09,
                side * 0.06,
            );
        }
        CadIcon::Collision => {
            painter.rect_filled(
                Rect::from_min_max(pt(0.14, 0.26), pt(0.56, 0.74)),
                1.0,
                pal.gold_top,
            );
            painter.rect_stroke(
                Rect::from_min_max(pt(0.14, 0.26), pt(0.56, 0.74)),
                1.0,
                Stroke::new(thin, pal.navy),
                egui::StrokeKind::Middle,
            );
            painter.rect_filled(
                Rect::from_min_max(pt(0.44, 0.26), pt(0.86, 0.74)),
                1.0,
                pal.blue_fill,
            );
            painter.rect_stroke(
                Rect::from_min_max(pt(0.44, 0.26), pt(0.86, 0.74)),
                1.0,
                Stroke::new(thin, pal.blue),
                egui::StrokeKind::Middle,
            );
            // Red overlap alert burst
            painter.rect_filled(
                Rect::from_min_max(pt(0.44, 0.26), pt(0.56, 0.74)),
                0.0,
                pal.red,
            );
        }
        CadIcon::Motion => {
            draw_arc(
                painter,
                pt(0.46, 0.50),
                side * 0.32,
                side * 0.32,
                PI * 0.25,
                PI * 1.75,
                16,
                Stroke::new(sw, pal.blue),
            );
            // Crisp green play triangle
            poly(
                painter,
                vec![pt(0.42, 0.30), pt(0.76, 0.50), pt(0.42, 0.70)],
                pal.green_fill,
                Stroke::new(sw, pal.green),
            );
        }
        CadIcon::Drawing => {
            let sheet = Rect::from_min_max(pt(0.10, 0.16), pt(0.90, 0.84));
            painter.rect_filled(sheet, 1.0, pal.white);
            painter.rect_stroke(
                sheet,
                1.0,
                Stroke::new(sw, pal.navy),
                egui::StrokeKind::Middle,
            );
            // Orthographic views + title block
            painter.rect_stroke(
                Rect::from_min_max(pt(0.20, 0.26), pt(0.50, 0.52)),
                0.0,
                Stroke::new(thin, pal.blue),
                egui::StrokeKind::Middle,
            );
            painter.circle_stroke(pt(0.70, 0.40), side * 0.11, Stroke::new(thin, pal.blue));
            painter.rect_filled(
                Rect::from_min_max(pt(0.52, 0.66), pt(0.86, 0.80)),
                0.0,
                pal.steel,
            );
            painter.rect_stroke(
                Rect::from_min_max(pt(0.52, 0.66), pt(0.86, 0.80)),
                0.0,
                Stroke::new(thin, pal.navy),
                egui::StrokeKind::Middle,
            );
        }
        CadIcon::PdfExport => {
            let doc = Rect::from_min_max(pt(0.18, 0.10), pt(0.82, 0.90));
            painter.rect_filled(doc, 1.5, pal.white);
            painter.rect_stroke(
                doc,
                1.5,
                Stroke::new(sw, pal.navy),
                egui::StrokeKind::Middle,
            );
            painter.rect_filled(
                Rect::from_min_max(pt(0.18, 0.10), pt(0.82, 0.38)),
                1.0,
                pal.red,
            );
            painter.line_segment(
                [pt(0.30, 0.54), pt(0.70, 0.54)],
                Stroke::new(thin, pal.slate),
            );
            painter.line_segment(
                [pt(0.30, 0.70), pt(0.62, 0.70)],
                Stroke::new(thin, pal.slate),
            );
        }
        CadIcon::DxfExport => {
            let doc = Rect::from_min_max(pt(0.16, 0.12), pt(0.84, 0.88));
            painter.rect_filled(doc, 1.5, pal.blue_fill);
            painter.rect_stroke(
                doc,
                1.5,
                Stroke::new(sw, pal.blue),
                egui::StrokeKind::Middle,
            );
            painter.circle_stroke(pt(0.50, 0.50), side * 0.20, Stroke::new(sw, pal.navy));
            painter.line_segment(
                [pt(0.24, 0.50), pt(0.76, 0.50)],
                Stroke::new(thin, pal.blue),
            );
            painter.line_segment(
                [pt(0.50, 0.24), pt(0.50, 0.76)],
                Stroke::new(thin, pal.blue),
            );
        }
        CadIcon::Fem => {
            // Stress-colored finite-element triangles
            poly(
                painter,
                vec![pt(0.14, 0.82), pt(0.50, 0.18), pt(0.50, 0.82)],
                pal.blue_fill,
                Stroke::new(thin, pal.navy),
            );
            poly(
                painter,
                vec![pt(0.50, 0.18), pt(0.86, 0.82), pt(0.50, 0.82)],
                pal.gold_top,
                Stroke::new(thin, pal.navy),
            );
            poly(
                painter,
                vec![pt(0.32, 0.50), pt(0.68, 0.50), pt(0.50, 0.18)],
                pal.red_fill,
                Stroke::new(thin, pal.red),
            );
        }
        CadIcon::Modal => {
            let mut wave_a = Vec::new();
            let mut wave_b = Vec::new();
            for i in 0..=16 {
                let t = i as f32 / 16.0;
                let u = 0.10 + t * 0.80;
                let s = (t * TAU).sin() * 0.28;
                wave_a.push(pt(u, 0.50 - s));
                wave_b.push(pt(u, 0.50 + s));
            }
            painter.line_segment(
                [pt(0.10, 0.50), pt(0.90, 0.50)],
                Stroke::new(thin, pal.slate),
            );
            painter.add(Shape::line(wave_b, Stroke::new(thin, pal.red)));
            painter.add(Shape::line(wave_a, Stroke::new(bold, pal.blue)));
        }
        CadIcon::Cam => {
            // CNC Endmill over workpiece
            painter.rect_filled(
                Rect::from_min_max(pt(0.12, 0.64), pt(0.88, 0.86)),
                1.0,
                pal.steel,
            );
            painter.rect_stroke(
                Rect::from_min_max(pt(0.12, 0.64), pt(0.88, 0.86)),
                1.0,
                Stroke::new(thin, pal.navy),
                egui::StrokeKind::Middle,
            );
            // Tool spindle
            painter.rect_filled(
                Rect::from_min_max(pt(0.38, 0.12), pt(0.62, 0.54)),
                0.5,
                pal.gold_top,
            );
            painter.rect_stroke(
                Rect::from_min_max(pt(0.38, 0.12), pt(0.62, 0.54)),
                0.5,
                Stroke::new(sw, pal.navy),
                egui::StrokeKind::Middle,
            );
            painter.line_segment(
                [pt(0.38, 0.34), pt(0.62, 0.24)],
                Stroke::new(thin, pal.navy),
            );
            painter.line_segment(
                [pt(0.38, 0.48), pt(0.62, 0.38)],
                Stroke::new(thin, pal.navy),
            );
            // Green toolpath arrow
            draw_arrow(
                painter,
                pt(0.18, 0.58),
                pt(0.82, 0.58),
                side * 0.12,
                Stroke::new(sw, pal.green),
            );
        }
        CadIcon::Parameters => {
            // 3 parameter sliders
            for (v, knob_u, col) in [
                (0.24, 0.34, pal.blue),
                (0.50, 0.68, pal.red),
                (0.76, 0.46, pal.green),
            ] {
                painter.line_segment([pt(0.14, v), pt(0.86, v)], Stroke::new(sw, pal.slate));
                painter.circle_filled(pt(knob_u, v), side * 0.10, col);
                painter.circle_stroke(pt(knob_u, v), side * 0.10, Stroke::new(thin, pal.navy));
            }
        }

        // =====================================================================
        // TREE, PANELS & QUICK ACCESS
        // =====================================================================
        CadIcon::PartRoot => {
            draw_iso_prism(
                painter,
                &pt,
                (0.16, 0.72),
                (0.50, 0.88),
                (0.84, 0.72),
                0.40,
                pal.gold_top,
                pal.gold_side,
                pal.gold_dark,
                Stroke::new(sw, pal.navy),
            );
        }
        CadIcon::SolidBody => {
            draw_iso_prism(
                painter,
                &pt,
                (0.18, 0.72),
                (0.50, 0.86),
                (0.82, 0.72),
                0.38,
                pal.blue_fill,
                pal.steel,
                pal.slate,
                Stroke::new(sw, pal.blue),
            );
        }
        CadIcon::Origin => {
            // 3D Coordinate Triad (X red, Y green, Z blue)
            let o = pt(0.40, 0.60);
            draw_arrow(
                painter,
                o,
                pt(0.88, 0.60),
                side * 0.14,
                Stroke::new(bold, pal.red),
            );
            draw_arrow(
                painter,
                o,
                pt(0.40, 0.12),
                side * 0.14,
                Stroke::new(bold, pal.green),
            );
            draw_arrow(
                painter,
                o,
                pt(0.14, 0.86),
                side * 0.14,
                Stroke::new(bold, pal.blue),
            );
            painter.circle_filled(o, side * 0.08, pal.navy);
        }
        CadIcon::Folder => {
            poly(
                painter,
                vec![
                    pt(0.12, 0.22),
                    pt(0.42, 0.22),
                    pt(0.50, 0.32),
                    pt(0.88, 0.32),
                    pt(0.88, 0.82),
                    pt(0.12, 0.82),
                ],
                pal.gold_top,
                Stroke::new(sw, pal.gold_dark),
            );
        }
        CadIcon::Config => {
            // Layered configuration variant cards
            let back = Rect::from_min_max(pt(0.28, 0.14), pt(0.86, 0.70));
            let front = Rect::from_min_max(pt(0.14, 0.30), pt(0.72, 0.86));
            painter.rect_filled(back, 1.5, pal.steel);
            painter.rect_stroke(
                back,
                1.5,
                Stroke::new(thin, pal.slate),
                egui::StrokeKind::Middle,
            );
            painter.rect_filled(front, 1.5, pal.blue_fill);
            painter.rect_stroke(
                front,
                1.5,
                Stroke::new(sw, pal.blue),
                egui::StrokeKind::Middle,
            );
            painter.circle_filled(pt(0.43, 0.58), side * 0.10, pal.red);
        }
        CadIcon::Tolerance => {
            // GD&T Feature Control Frame [ O | = | A ]
            let fcf = Rect::from_min_max(pt(0.08, 0.26), pt(0.92, 0.74));
            painter.rect_filled(fcf, 1.0, pal.white);
            painter.rect_stroke(
                fcf,
                1.0,
                Stroke::new(sw, pal.navy),
                egui::StrokeKind::Middle,
            );
            painter.line_segment(
                [pt(0.38, 0.26), pt(0.38, 0.74)],
                Stroke::new(thin, pal.navy),
            );
            painter.line_segment(
                [pt(0.68, 0.26), pt(0.68, 0.74)],
                Stroke::new(thin, pal.navy),
            );
            painter.circle_stroke(pt(0.23, 0.50), side * 0.10, Stroke::new(thin, pal.blue));
            painter.line_segment([pt(0.45, 0.50), pt(0.61, 0.50)], Stroke::new(sw, pal.navy));
            painter.circle_filled(pt(0.80, 0.50), side * 0.06, pal.red);
        }
        CadIcon::FileExplorer => {
            // Folder with miniature file peeking out
            let sheet = Rect::from_min_max(pt(0.34, 0.12), pt(0.80, 0.54));
            painter.rect_filled(sheet, 1.0, pal.white);
            painter.rect_stroke(
                sheet,
                1.0,
                Stroke::new(thin, pal.blue),
                egui::StrokeKind::Middle,
            );
            poly(
                painter,
                vec![
                    pt(0.12, 0.34),
                    pt(0.42, 0.34),
                    pt(0.48, 0.42),
                    pt(0.88, 0.42),
                    pt(0.88, 0.86),
                    pt(0.12, 0.86),
                ],
                pal.gold_top,
                Stroke::new(sw, pal.gold_dark),
            );
        }
        CadIcon::Appearances => {
            // Shaded material sphere with glossy highlight
            painter.circle_filled(pt(0.50, 0.50), side * 0.36, pal.blue_fill);
            painter.circle_stroke(pt(0.50, 0.50), side * 0.36, Stroke::new(sw, pal.navy));
            painter.circle_filled(pt(0.38, 0.38), side * 0.11, pal.white);
            draw_arc(
                painter,
                pt(0.50, 0.50),
                side * 0.26,
                side * 0.26,
                0.2,
                1.4,
                10,
                Stroke::new(sw, pal.blue),
            );
        }
        CadIcon::Undo => {
            draw_arc(
                painter,
                pt(0.54, 0.58),
                side * 0.28,
                side * 0.26,
                -PI * 0.90,
                PI * 0.30,
                14,
                Stroke::new(bold, pal.blue),
            );
            draw_arrow(
                painter,
                pt(0.34, 0.36),
                pt(0.18, 0.44),
                side * 0.16,
                Stroke::new(bold, pal.blue),
            );
        }
        CadIcon::Redo => {
            draw_arc(
                painter,
                pt(0.46, 0.58),
                side * 0.28,
                side * 0.26,
                -PI * 1.30,
                -PI * 0.10,
                14,
                Stroke::new(bold, pal.blue),
            );
            draw_arrow(
                painter,
                pt(0.66, 0.36),
                pt(0.82, 0.44),
                side * 0.16,
                Stroke::new(bold, pal.blue),
            );
        }
        CadIcon::Rebuild => {
            // Twin green circular rebuild arrows
            draw_arc(
                painter,
                pt(0.50, 0.50),
                side * 0.32,
                side * 0.32,
                -PI * 0.85,
                -PI * 0.10,
                12,
                Stroke::new(bold, pal.green),
            );
            draw_arrow(
                painter,
                pt(0.76, 0.34),
                pt(0.82, 0.44),
                side * 0.14,
                Stroke::new(bold, pal.green),
            );
            draw_arc(
                painter,
                pt(0.50, 0.50),
                side * 0.32,
                side * 0.32,
                PI * 0.15,
                PI * 0.90,
                12,
                Stroke::new(bold, pal.green),
            );
            draw_arrow(
                painter,
                pt(0.24, 0.66),
                pt(0.18, 0.56),
                side * 0.14,
                Stroke::new(bold, pal.green),
            );
        }
        CadIcon::Save => {
            // Floppy disk silhouette
            poly(
                painter,
                vec![
                    pt(0.16, 0.14),
                    pt(0.72, 0.14),
                    pt(0.86, 0.28),
                    pt(0.86, 0.86),
                    pt(0.16, 0.86),
                ],
                pal.blue_fill,
                Stroke::new(sw, pal.navy),
            );
            painter.rect_filled(
                Rect::from_min_max(pt(0.30, 0.14), pt(0.66, 0.40)),
                0.5,
                pal.white,
            );
            painter.rect_stroke(
                Rect::from_min_max(pt(0.30, 0.14), pt(0.66, 0.40)),
                0.5,
                Stroke::new(thin, pal.navy),
                egui::StrokeKind::Middle,
            );
            painter.rect_filled(
                Rect::from_min_max(pt(0.28, 0.56), pt(0.74, 0.86)),
                0.5,
                pal.white,
            );
            painter.rect_stroke(
                Rect::from_min_max(pt(0.28, 0.56), pt(0.74, 0.86)),
                0.5,
                Stroke::new(thin, pal.navy),
                egui::StrokeKind::Middle,
            );
        }
        CadIcon::Open => {
            poly(
                painter,
                vec![
                    pt(0.12, 0.28),
                    pt(0.42, 0.28),
                    pt(0.48, 0.36),
                    pt(0.84, 0.36),
                    pt(0.84, 0.82),
                    pt(0.12, 0.82),
                ],
                pal.gold_top,
                Stroke::new(thin, pal.gold_dark),
            );
            poly(
                painter,
                vec![
                    pt(0.12, 0.82),
                    pt(0.24, 0.50),
                    pt(0.92, 0.50),
                    pt(0.80, 0.82),
                ],
                pal.gold_side,
                Stroke::new(sw, pal.navy),
            );
        }
        CadIcon::Import => {
            let box_r = Rect::from_min_max(pt(0.34, 0.16), pt(0.86, 0.84));
            painter.rect_filled(box_r, 1.5, pal.blue_fill);
            painter.rect_stroke(
                box_r,
                1.5,
                Stroke::new(sw, pal.navy),
                egui::StrokeKind::Middle,
            );
            draw_arrow(
                painter,
                pt(0.08, 0.50),
                pt(0.62, 0.50),
                side * 0.17,
                Stroke::new(bold, pal.green),
            );
        }
        CadIcon::Export => {
            let box_r = Rect::from_min_max(pt(0.14, 0.16), pt(0.66, 0.84));
            painter.rect_filled(box_r, 1.5, pal.steel);
            painter.rect_stroke(
                box_r,
                1.5,
                Stroke::new(sw, pal.navy),
                egui::StrokeKind::Middle,
            );
            draw_arrow(
                painter,
                pt(0.38, 0.50),
                pt(0.92, 0.50),
                side * 0.17,
                Stroke::new(bold, pal.blue),
            );
        }
        CadIcon::Properties => {
            let card = Rect::from_min_max(pt(0.14, 0.14), pt(0.86, 0.86));
            painter.rect_filled(card, 1.5, pal.white);
            painter.rect_stroke(
                card,
                1.5,
                Stroke::new(sw, pal.navy),
                egui::StrokeKind::Middle,
            );
            for (v, col) in [(0.32, pal.red), (0.50, pal.blue), (0.68, pal.green)] {
                painter.circle_filled(pt(0.28, v), side * 0.06, col);
                painter.line_segment([pt(0.40, v), pt(0.74, v)], Stroke::new(sw, pal.navy));
            }
        }
        CadIcon::SheetMetal => {
            // Crisp U-bent sheet metal bracket with highlighted bend lines
            poly(
                painter,
                vec![
                    pt(0.12, 0.22),
                    pt(0.26, 0.22),
                    pt(0.26, 0.78),
                    pt(0.12, 0.78),
                ],
                pal.steel,
                Stroke::new(sw, pal.navy),
            );
            poly(
                painter,
                vec![
                    pt(0.74, 0.22),
                    pt(0.88, 0.22),
                    pt(0.88, 0.78),
                    pt(0.74, 0.78),
                ],
                pal.steel,
                Stroke::new(sw, pal.navy),
            );
            poly(
                painter,
                vec![
                    pt(0.26, 0.64),
                    pt(0.74, 0.64),
                    pt(0.74, 0.78),
                    pt(0.26, 0.78),
                ],
                pal.blue_fill,
                Stroke::new(sw, pal.navy),
            );
            painter.line_segment([pt(0.26, 0.64), pt(0.26, 0.78)], Stroke::new(bold, pal.red));
            painter.line_segment([pt(0.74, 0.64), pt(0.74, 0.78)], Stroke::new(bold, pal.red));
        }
        CadIcon::FlatPattern => {
            // Unfolded sheet-metal blank with dashed bend lines and circular laser holes
            let sheet = Rect::from_min_max(pt(0.10, 0.22), pt(0.90, 0.78));
            painter.rect_filled(sheet, 1.0, pal.blue_fill);
            painter.rect_stroke(
                sheet,
                1.0,
                Stroke::new(sw, pal.navy),
                egui::StrokeKind::Middle,
            );
            draw_dashed(
                painter,
                pt(0.30, 0.22),
                pt(0.30, 0.78),
                Stroke::new(sw, pal.red),
                side * 0.12,
                side * 0.08,
            );
            draw_dashed(
                painter,
                pt(0.70, 0.22),
                pt(0.70, 0.78),
                Stroke::new(sw, pal.red),
                side * 0.12,
                side * 0.08,
            );
            painter.circle_stroke(pt(0.50, 0.50), side * 0.09, Stroke::new(sw, pal.navy));
        }
        CadIcon::TextEngrave => {
            // Crisp geometric 'A' + engraving baseline rule
            let plate = Rect::from_min_max(pt(0.12, 0.14), pt(0.88, 0.86));
            painter.rect_filled(plate, 1.5, pal.gold_top);
            painter.rect_stroke(
                plate,
                1.5,
                Stroke::new(sw, pal.navy),
                egui::StrokeKind::Middle,
            );
            painter.line_segment([pt(0.30, 0.72), pt(0.50, 0.24)], Stroke::new(bold, pal.red));
            painter.line_segment([pt(0.50, 0.24), pt(0.70, 0.72)], Stroke::new(bold, pal.red));
            painter.line_segment([pt(0.37, 0.54), pt(0.63, 0.54)], Stroke::new(bold, pal.red));
        }
        CadIcon::Thicken => {
            // Curved surface offset into thickened solid with upward thickness arrow
            let top_pts = vec![
                pt(0.12, 0.44),
                pt(0.38, 0.34),
                pt(0.64, 0.34),
                pt(0.88, 0.44),
            ];
            let bot_pts = vec![
                pt(0.12, 0.72),
                pt(0.38, 0.62),
                pt(0.64, 0.62),
                pt(0.88, 0.72),
            ];
            poly(
                painter,
                vec![
                    top_pts[0], top_pts[1], top_pts[2], top_pts[3], bot_pts[3], bot_pts[2],
                    bot_pts[1], bot_pts[0],
                ],
                pal.blue_fill,
                Stroke::NONE,
            );
            painter.add(Shape::line(top_pts, Stroke::new(bold, pal.blue)));
            painter.add(Shape::line(bot_pts, Stroke::new(sw, pal.navy)));
            painter.line_segment([pt(0.12, 0.44), pt(0.12, 0.72)], Stroke::new(sw, pal.navy));
            painter.line_segment([pt(0.88, 0.44), pt(0.88, 0.72)], Stroke::new(sw, pal.navy));
            draw_arrow(
                painter,
                pt(0.50, 0.58),
                pt(0.50, 0.14),
                side * 0.15,
                Stroke::new(bold, pal.green),
            );
        }
        CadIcon::FillPatch => {
            // 3D boundary loop filled with translucent patch & interior UV cross lines
            poly(
                painter,
                vec![
                    pt(0.16, 0.34),
                    pt(0.54, 0.14),
                    pt(0.86, 0.60),
                    pt(0.42, 0.84),
                ],
                pal.green_fill,
                Stroke::new(bold, pal.green),
            );
            painter.line_segment([pt(0.35, 0.24), pt(0.64, 0.72)], Stroke::new(sw, pal.blue));
            painter.line_segment([pt(0.29, 0.59), pt(0.70, 0.37)], Stroke::new(sw, pal.blue));
        }
        CadIcon::Toolbox => {
            // DIN/ISO standard bolt head (hex) + threaded shank icon
            let mut hex_pts = Vec::with_capacity(6);
            for i in 0..6 {
                let a = (i as f32) * TAU / 6.0 - PI / 6.0;
                hex_pts.push(pt(0.50 + 0.26 * a.cos(), 0.32 + 0.20 * a.sin()));
            }
            poly(painter, hex_pts, pal.gold_top, Stroke::new(sw, pal.navy));
            let shank = Rect::from_min_max(pt(0.38, 0.50), pt(0.62, 0.88));
            painter.rect_filled(shank, 1.0, pal.steel);
            painter.rect_stroke(
                shank,
                1.0,
                Stroke::new(sw, pal.navy),
                egui::StrokeKind::Middle,
            );
            for y in [0.60, 0.70, 0.80] {
                painter.line_segment([pt(0.38, y), pt(0.62, y)], Stroke::new(sw, pal.blue));
            }
        }
    }
}

fn poly(painter: &egui::Painter, pts: Vec<Pos2>, fill: Color32, stroke: Stroke) {
    painter.add(Shape::convex_polygon(pts, fill, stroke));
}

#[allow(clippy::too_many_arguments)]
fn draw_iso_prism(
    painter: &egui::Painter,
    pt: &dyn Fn(f32, f32) -> Pos2,
    b_left: (f32, f32),
    b_front: (f32, f32),
    b_right: (f32, f32),
    height: f32,
    top_fill: Color32,
    left_fill: Color32,
    right_fill: Color32,
    stroke: Stroke,
) {
    let b_back = (
        b_left.0 + b_right.0 - b_front.0,
        b_left.1 + b_right.1 - b_front.1,
    );
    let t_left = (b_left.0, b_left.1 - height);
    let t_front = (b_front.0, b_front.1 - height);
    let t_right = (b_right.0, b_right.1 - height);
    let t_back = (b_back.0, b_back.1 - height);

    // Left visible face
    poly(
        painter,
        vec![
            pt(b_left.0, b_left.1),
            pt(b_front.0, b_front.1),
            pt(t_front.0, t_front.1),
            pt(t_left.0, t_left.1),
        ],
        left_fill,
        stroke,
    );
    // Right visible face
    poly(
        painter,
        vec![
            pt(b_front.0, b_front.1),
            pt(b_right.0, b_right.1),
            pt(t_right.0, t_right.1),
            pt(t_front.0, t_front.1),
        ],
        right_fill,
        stroke,
    );
    // Top face
    poly(
        painter,
        vec![
            pt(t_left.0, t_left.1),
            pt(t_front.0, t_front.1),
            pt(t_right.0, t_right.1),
            pt(t_back.0, t_back.1),
        ],
        top_fill,
        stroke,
    );
}

fn draw_arrow(painter: &egui::Painter, a: Pos2, b: Pos2, head: f32, stroke: Stroke) {
    painter.line_segment([a, b], stroke);
    let d = b - a;
    let len = d.length();
    if len < 1e-3 {
        return;
    }
    let dir = d / len;
    let perp = Vec2::new(-dir.y, dir.x);
    let p1 = b - dir * head + perp * (head * 0.55);
    let p2 = b - dir * head - perp * (head * 0.55);
    painter.line_segment([b, p1], stroke);
    painter.line_segment([b, p2], stroke);
}

fn draw_dashed(painter: &egui::Painter, a: Pos2, b: Pos2, stroke: Stroke, dash: f32, gap: f32) {
    let d = b - a;
    let len = d.length();
    if len < 1e-3 {
        return;
    }
    let dir = d / len;
    let step = (dash + gap).max(1.0);
    let mut t = 0.0_f32;
    while t < len {
        let t_end = (t + dash).min(len);
        painter.line_segment([a + dir * t, a + dir * t_end], stroke);
        t += step;
    }
}

fn draw_dash_dot(
    painter: &egui::Painter,
    a: Pos2,
    b: Pos2,
    stroke: Stroke,
    dash: f32,
    gap: f32,
    dot: f32,
) {
    let d = b - a;
    let len = d.length();
    if len < 1e-3 {
        return;
    }
    let dir = d / len;
    let dash = dash.max(1.5);
    let gap = gap.max(1.0);
    let dot = dot.max(1.0);
    let mut t = 0.0_f32;
    while t < len {
        let t_dash_end = (t + dash).min(len);
        painter.line_segment([a + dir * t, a + dir * t_dash_end], stroke);
        t = t_dash_end + gap;
        if t >= len {
            break;
        }
        let t_dot_end = (t + dot).min(len);
        painter.line_segment([a + dir * t, a + dir * t_dot_end], stroke);
        t = t_dot_end + gap;
    }
}

#[allow(clippy::too_many_arguments)]
fn draw_arc(
    painter: &egui::Painter,
    center: Pos2,
    rx: f32,
    ry: f32,
    a0: f32,
    a1: f32,
    steps: usize,
    stroke: Stroke,
) {
    let n = steps.max(4);
    let mut pts = Vec::with_capacity(n + 1);
    for i in 0..=n {
        let t = i as f32 / n as f32;
        let a = a0 + (a1 - a0) * t;
        pts.push(Pos2::new(center.x + rx * a.cos(), center.y + ry * a.sin()));
    }
    painter.add(Shape::line(pts, stroke));
}

fn draw_ellipse(painter: &egui::Painter, center: Pos2, rx: f32, ry: f32, stroke: Stroke) {
    let n = 20usize;
    let mut pts = Vec::with_capacity(n);
    for i in 0..n {
        let a = (i as f32) * TAU / n as f32;
        pts.push(Pos2::new(center.x + rx * a.cos(), center.y + ry * a.sin()));
    }
    painter.add(Shape::closed_line(pts, stroke));
}

const APP_WINDOW_ICON_RGBA_64: &[u8; 64 * 64 * 4] = include_bytes!("app_icon_64x64.rgba");

/// Returns the 64x64 RGBA OS window / taskbar / titlebar icon (TOPlus 3-segment white hexagonal
/// clamp on Hainbuch Red `#D1121A`), pixel-identical to `HainbuchCAD.icns` / `.ico` / `.png`.
pub fn app_window_icon() -> egui::IconData {
    egui::IconData {
        rgba: APP_WINDOW_ICON_RGBA_64.to_vec(),
        width: 64,
        height: 64,
    }
}

/// Draws the Hainbuch CAD brand app icon badge (red rounded squircle + white 3-segment TOPlus
/// hexagonal clamp with 120-degree radial slots, expansion relief grooves, and concentric collar)
/// for the top menu bar and About dialog.
pub fn draw_hainbuch_brand_icon(ui: &mut Ui, size: f32) -> Response {
    let (rect, resp) = ui.allocate_exact_size(Vec2::splat(size), Sense::hover());
    if !ui.is_rect_visible(rect) {
        return resp;
    }
    let painter = ui.painter();
    let r = (size * 0.22).round().max(3.0) as u8;
    let bg_dark = Color32::from_rgb(154, 10, 17);
    let bg_red = HAINBUCH_RED;
    let hi_border = Color32::from_rgba_unmultiplied(255, 255, 255, 58);

    // Subtle bottom bezel + red squircle fill + soft inner highlight
    let shadow_rect = rect.translate(Vec2::new(0.0, (size * 0.03).max(0.5)));
    painter.rect_filled(shadow_rect.shrink(0.4), CornerRadius::same(r), bg_dark);
    painter.rect_filled(rect.shrink(0.4), CornerRadius::same(r), bg_red);
    painter.rect_stroke(
        rect.shrink(0.9),
        CornerRadius::same(r.saturating_sub(1)),
        Stroke::new((size * 0.04).clamp(0.7_f32, 1.4_f32), hi_border),
        egui::StrokeKind::Inside,
    );

    // White hexagon body
    let c = rect.center();
    let hex_r = size * 0.355;
    let mut hex_pts = Vec::with_capacity(6);
    for k in 0..6 {
        let ang = (k as f32 * 60.0 - 30.0).to_radians();
        hex_pts.push(Pos2::new(c.x + hex_r * ang.cos(), c.y + hex_r * ang.sin()));
    }
    painter.add(Shape::convex_polygon(
        hex_pts,
        Color32::WHITE,
        Stroke::new((size * 0.03).max(0.5_f32), Color32::WHITE),
    ));

    // Red radial clamping slots at 0, 120, 240 deg + partial relief grooves at 60, 180, 300 deg
    let slot_w = (size * 0.058).max(1.15_f32);
    for deg in [0.0_f32, 120.0_f32, 240.0_f32] {
        let a = deg.to_radians();
        let dir = Vec2::new(a.cos(), a.sin());
        painter.line_segment(
            [c + dir * (size * 0.11), c + dir * (hex_r * 1.05)],
            Stroke::new(slot_w, bg_red),
        );
    }
    if size >= 24.0 {
        let groove_w = (size * 0.032).max(0.8_f32);
        for deg in [60.0_f32, 180.0_f32, 300.0_f32] {
            let a = deg.to_radians();
            let dir = Vec2::new(a.cos(), a.sin());
            let inner_p = c + dir * (hex_r * 0.69);
            painter.line_segment(
                [inner_p, c + dir * (hex_r * 1.02)],
                Stroke::new(groove_w, bg_red),
            );
            painter.circle_filled(inner_p, groove_w * 0.72, bg_red);
        }
    }

    // Concentric collar groove + central bore cutout
    painter.circle_stroke(
        c,
        size * 0.172,
        Stroke::new((size * 0.026).max(0.6_f32), bg_red),
    );
    painter.circle_filled(c, size * 0.132, bg_red);
    resp
}

#[cfg(test)]
mod tests {
    use super::*;
    use hainbuch_core::{BasePlane, BooleanOp, FaceSignature, KnurlPattern, PlaneRef};
    use hainbuch_sketch::{Sketch2D, Sketch3D};
    use std::path::PathBuf;

    #[test]
    fn headless_egui_paints_all_cad_icons_without_panic() {
        assert_eq!(
            ALL_CAD_ICONS.len(),
            101,
            "ALL_CAD_ICONS should cover all 101 CadIcon variants"
        );

        let ctx = egui::Context::default();
        let _ = ctx.run(egui::RawInput::default(), |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                // Paint every icon in full color and tinted/disabled modes
                for &icon in ALL_CAD_ICONS {
                    draw_inline_icon(ui, icon, 16.0, None);
                    draw_inline_icon(ui, icon, 15.0, Some(Color32::from_gray(140)));
                }
                // Exercise interactive button & chip helpers across all visual states
                let _ = draw_icon_button(ui, CadIcon::ExtrudeBoss, "Extrusion", false, false, true);
                let _ = draw_icon_button(ui, CadIcon::Centerline, "Hilfslinie", true, false, true);
                let _ = draw_icon_button(ui, CadIcon::Fillet, "Verrundung", false, true, true);
                let _ = draw_icon_button(ui, CadIcon::DeleteFace, "Loeschen", false, false, false);
                let _ = draw_icon_chip(
                    ui,
                    CadIcon::FitView,
                    24.0,
                    false,
                    true,
                    true,
                    "Alles einpassen",
                );
                let _ = draw_icon_chip(
                    ui,
                    CadIcon::SectionView,
                    24.0,
                    true,
                    false,
                    false,
                    "Schnittansicht",
                );
                let _ = draw_hainbuch_brand_icon(ui, 19.0);
                let _ = draw_hainbuch_brand_icon(ui, 40.0);
            });
        });

        let win_icon = app_window_icon();
        assert_eq!(win_icon.width, 64);
        assert_eq!(win_icon.height, 64);
        assert_eq!(win_icon.rgba.len(), 64 * 64 * 4);
        // Verify red background pixel inside squircle (e.g. (12, 12)) and white clamp pixel (e.g. (20, 32))
        let bg_off = (12 * 64 + 12) * 4;
        assert!(
            win_icon.rgba[bg_off] > 170
                && win_icon.rgba[bg_off + 1] < 60
                && win_icon.rgba[bg_off + 3] == 255,
            "expected Hainbuch Red background pixel at (12,12), got {:?}",
            &win_icon.rgba[bg_off..bg_off + 4]
        );
        let clamp_off = (16 * 64 + 32) * 4;
        assert!(
            win_icon.rgba[clamp_off] > 230
                && win_icon.rgba[clamp_off + 1] > 230
                && win_icon.rgba[clamp_off + 2] > 230
                && win_icon.rgba[clamp_off + 3] == 255,
            "expected pure White clamp pixel at (32,16), got {:?}",
            &win_icon.rgba[clamp_off..clamp_off + 4]
        );
    }

    #[test]
    fn sketch_tool_and_feature_icon_mappings_cover_all_variants() {
        let tools = [
            SketchTool::SelectDrag,
            SketchTool::Line,
            SketchTool::Centerline,
            SketchTool::Rectangle2Pt,
            SketchTool::CircleCenterRadius,
            SketchTool::Arc3Pt,
            SketchTool::Ellipse,
            SketchTool::Spline,
            SketchTool::Slot,
            SketchTool::Polygon,
            SketchTool::Point,
            SketchTool::SmartDimension,
            SketchTool::PowerTrim,
            SketchTool::Extend,
            SketchTool::Split,
        ];
        for t in tools {
            let ic = cad_icon_for_sketch_tool(t);
            assert!(ALL_CAD_ICONS.contains(&ic));
        }

        let plane = PlaneRef::new(BasePlane::Top, 0.0);
        let sample_features = [
            FeatureKind::Sketch {
                plane,
                plane_feature_id: None,
                sketch: Sketch2D::new(),
            },
            FeatureKind::ExtrudeBoss {
                sketch_id: 1,
                depth_mm: 10.0,
                symmetric: false,
                reverse: false,
            },
            FeatureKind::ExtrudeCut {
                sketch_id: 1,
                depth_mm: 10.0,
                through_all: false,
                symmetric: false,
                reverse: false,
            },
            FeatureKind::HoleWizard {
                plane,
                x_mm: 0.0,
                y_mm: 0.0,
                diameter_mm: 6.0,
                depth_mm: 10.0,
                through_all: false,
                counterbore_dia_mm: 0.0,
                counterbore_depth_mm: 0.0,
                thread_designation: None,
                countersink_dia_mm: 0.0,
                countersink_angle_deg: 90.0,
                modeled_thread_3d: false,
            },
            FeatureKind::CircularHolePattern {
                plane,
                bolt_circle_dia_mm: 40.0,
                hole_dia_mm: 6.0,
                count: 4,
                start_angle_deg: 0.0,
                depth_mm: 10.0,
                through_all: false,
            },
            FeatureKind::Fillet {
                edge_ids: vec![],
                edge_signatures: vec![],
                radius_mm: 2.0,
                radius_end_mm: None,
            },
            FeatureKind::Chamfer {
                edge_ids: vec![],
                edge_signatures: vec![],
                distance_mm: 1.5,
            },
            FeatureKind::Shell {
                remove_face_ids: vec![],
                face_signatures: vec![],
                thickness_mm: 2.0,
                face_thickness_overrides: vec![],
            },
            FeatureKind::LoftConic {
                plane,
                bottom_dia_mm: 30.0,
                mid_dia_mm: 24.0,
                top_dia_mm: 18.0,
                height_mm: 40.0,
                ruled: false,
            },
            FeatureKind::RevolveBoss {
                sketch_id: 1,
                angle_deg: 360.0,
            },
            FeatureKind::MirrorBody { plane, fuse: true },
            FeatureKind::SweepPipe {
                spine_points: vec![],
                spine_sketch_3d_id: None,
                outer_dia_mm: 10.0,
                wall_mm: 2.0,
                cut: false,
            },
            FeatureKind::Draft {
                neutral_plane: plane,
                angle_deg: 3.0,
            },
            FeatureKind::LinearPattern {
                count_x: 2,
                spacing_x_mm: 20.0,
                count_z: 1,
                spacing_z_mm: 0.0,
            },
            FeatureKind::CircularBodyPattern {
                axis_plane: plane,
                axis_ref: None,
                count: 4,
                total_angle_deg: 360.0,
            },
            FeatureKind::RefPlane {
                plane,
                definition: None,
                visible: true,
            },
            FeatureKind::RefAxis {
                origin: [0.0; 3],
                direction: [0.0, 1.0, 0.0],
            },
            FeatureKind::RefPoint { position: [0.0; 3] },
            FeatureKind::Rib {
                plane,
                x1_mm: 0.0,
                y1_mm: 0.0,
                x2_mm: 10.0,
                y2_mm: 0.0,
                thickness_mm: 3.0,
                height_mm: 10.0,
            },
            FeatureKind::MultiSketchLoft {
                sketch_ids: vec![],
                ruled: false,
            },
            FeatureKind::ImportedStep {
                path: PathBuf::from("part.step"),
            },
            FeatureKind::SketchOnFace {
                face_id: 1,
                face_signature: FaceSignature::default(),
                fallback_plane: plane,
                sketch: Sketch2D::new(),
            },
            FeatureKind::AsymmetricChamfer {
                edge_ids: vec![],
                edge_signatures: vec![],
                dist1_mm: 1.0,
                dist2_mm: 2.0,
            },
            FeatureKind::BooleanCombine {
                op: BooleanOp::Fuse,
                secondary_sketch_id: 1,
                depth_mm: 10.0,
                symmetric: false,
            },
            FeatureKind::RevolveCut {
                sketch_id: 1,
                angle_deg: 360.0,
            },
            FeatureKind::SweepProfile {
                sketch_id: 1,
                spine_points: vec![],
                spine_sketch_3d_id: None,
                cut: false,
            },
            FeatureKind::Thread {
                face_id: 1,
                face_signature: None,
                plane,
                x_mm: 0.0,
                y_mm: 0.0,
                designation: "M10x1.5".to_string(),
                nominal_dia_mm: 10.0,
                pitch_mm: 1.5,
                length_mm: 20.0,
                through_all: false,
                is_internal: false,
                left_hand: false,
                modeled_3d: false,
                add_chamfer_lead: false,
            },
            FeatureKind::Knurl {
                face_id: 1,
                face_signature: None,
                plane,
                pattern: KnurlPattern::DiamondRGE,
                pitch_mm: 1.0,
                length_mm: 15.0,
                offset_mm: 0.0,
                depth_mm: 0.4,
                modeled_3d: false,
            },
            FeatureKind::Groove {
                face_id: 1,
                face_signature: None,
                plane,
                offset_mm: 5.0,
                width_mm: 3.0,
                depth_mm: 1.5,
                is_internal: false,
            },
            FeatureKind::DeleteFace {
                face_ids: vec![1],
                face_signatures: vec![],
            },
            FeatureKind::MoveFace {
                face_id: 1,
                face_signature: None,
                offset_mm: 2.0,
            },
            FeatureKind::EditRecognizedHole {
                classification: hainbuch_core::HoleClassification::BlindFlat,
                edit_kind: hainbuch_core::RecognizedHoleEditKind::DepthOnly,
                wall_face_ids: vec![7],
                bottom_face_ids: vec![8],
                wall_face_signatures: vec![],
                bottom_face_signatures: vec![],
                expected_entry_point_f64: [0.0, 0.0, 0.0],
                expected_axis_dir_f64: [0.0, 1.0, 0.0],
                original_diameter_mm: 10.0,
                original_depth_mm: 10.0,
                target_diameter_mm: None,
                target_depth_mm: Some(9.0),
            },
            FeatureKind::SplitFace {
                face_id: 1,
                face_signature: None,
                plane,
                plane_feature_id: None,
            },
            FeatureKind::DeepHeal,
            FeatureKind::Sketch3D {
                sketch: Sketch3D::new(),
            },
            FeatureKind::SheetMetal {
                part: hainbuch_core::SheetMetalPart::sample_bracket(),
            },
            FeatureKind::TextEngrave {
                text: "HAINBUCH".to_string(),
                plane,
                plane_feature_id: None,
                face_id: None,
                face_signature: None,
                height_mm: 8.0,
                depth_mm: 1.0,
                spacing_mm: 1.5,
                emboss: false,
            },
            FeatureKind::ThickenSurface {
                face_id: 1,
                face_signature: None,
                thickness_mm: 2.0,
                both_sides: false,
            },
            FeatureKind::FillPatch {
                boundary_3d: vec![
                    [0.0, 0.0, 0.0],
                    [20.0, 0.0, 0.0],
                    [20.0, 0.0, 20.0],
                    [0.0, 0.0, 20.0],
                ],
                boundary_ref: None,
                thickness_mm: 2.0,
            },
        ];
        assert_eq!(sample_features.len(), 39);
        for f in &sample_features {
            assert!(ALL_CAD_ICONS.contains(&cad_icon_for_feature(f)));
        }
    }
}
