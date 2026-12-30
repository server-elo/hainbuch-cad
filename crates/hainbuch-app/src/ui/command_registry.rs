//! Unified Desktop Command Registry for Ribbon, Shortcuts, Context Menus & `Ctrl+K` Palette.
//!
//! Every registered command maps onto the exact same validated [`RibbonAction`], [`CenterMode`],
//! [`ThemeMode`], or panel/unit toggle so all input paths share identical validation, undo
//! transactions, and context-sensitivity.

use crate::commands::PendingFeatureType;
use crate::ui::icons::CadIcon;
use crate::ui::ribbon::{RibbonAction, RibbonContext};
use crate::ui::theme::ThemeMode;
use crate::ui::{CenterMode, UiLanguage};
use crate::viewport::{DisplayMode, StandardView};

/// High-level grouping shown in the `Ctrl+K` Command Palette.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CommandCategory {
    Modeling,
    Sketch,
    SheetMetal,
    Surface,
    Evaluate,
    View,
    Workspace,
    File,
    ThemeAndUi,
}

impl CommandCategory {
    pub const fn label(self, lang: UiLanguage) -> &'static str {
        match (self, lang) {
            (Self::Modeling, UiLanguage::De) => "Features",
            (Self::Modeling, UiLanguage::En) => "Features",
            (Self::Sketch, UiLanguage::De) => "Skizze",
            (Self::Sketch, UiLanguage::En) => "Sketch",
            (Self::SheetMetal, UiLanguage::De) => "Blech",
            (Self::SheetMetal, UiLanguage::En) => "Sheet Metal",
            (Self::Surface, UiLanguage::De) => "Flächen",
            (Self::Surface, UiLanguage::En) => "Surfaces",
            (Self::Evaluate, UiLanguage::De) => "Auswerten",
            (Self::Evaluate, UiLanguage::En) => "Evaluate",
            (Self::View, UiLanguage::De) => "Ansicht",
            (Self::View, UiLanguage::En) => "View",
            (Self::Workspace, UiLanguage::De) => "Engineering Labs",
            (Self::Workspace, UiLanguage::En) => "Engineering Labs",
            (Self::File, UiLanguage::De) => "Datei",
            (Self::File, UiLanguage::En) => "File",
            (Self::ThemeAndUi, UiLanguage::De) => "Darstellung & UI",
            (Self::ThemeAndUi, UiLanguage::En) => "Appearance & UI",
        }
    }
}

/// Panel toggle target executed via the Command Registry.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PanelToggleTarget {
    FeatureManager,
    PropertyManager,
    TaskPane,
    ShowAll,
    Toggle3dPmi,
    ToggleMouseGestures,
}

/// Authoritative executable target of a registered UI command.
pub enum CommandTarget {
    Ribbon(RibbonAction),
    SwitchCenter(CenterMode),
    SetTheme(ThemeMode),
    ToggleUnits,
    ToggleLanguage,
    TogglePanel(PanelToggleTarget),
}

/// Declarative descriptor of a single CAD command in the unified registry.
pub struct CommandEntry {
    pub id: &'static str,
    pub label_de: &'static str,
    pub label_en: &'static str,
    pub synonyms: &'static [&'static str],
    pub shortcut: Option<&'static str>,
    pub category: CommandCategory,
    pub icon: CadIcon,
    pub requires_solid: bool,
    pub requires_sketch: bool,
    pub build_target: fn() -> CommandTarget,
}

impl CommandEntry {
    pub const fn label(&self, lang: UiLanguage) -> &'static str {
        match lang {
            UiLanguage::De => self.label_de,
            UiLanguage::En => self.label_en,
        }
    }

    /// Evaluates whether this command is currently actionable given [`RibbonContext`].
    pub fn is_enabled(&self, ctx: &RibbonContext) -> bool {
        if self.requires_solid && !ctx.has_solid {
            return false;
        }
        if self.requires_sketch && !ctx.can_extrude() {
            return false;
        }
        true
    }

    pub fn disabled_reason(&self, ctx: &RibbonContext, lang: UiLanguage) -> Option<&'static str> {
        if self.requires_solid && !ctx.has_solid {
            return Some(match lang {
                UiLanguage::De => "Benötigt zuerst einen 3D-Volumenkörper",
                UiLanguage::En => "Requires an existing 3D solid body",
            });
        }
        if self.requires_sketch && !ctx.can_extrude() {
            return Some(match lang {
                UiLanguage::De => "Benötigt zuerst eine 2D-Skizze",
                UiLanguage::En => "Requires an existing 2D sketch",
            });
        }
        None
    }
}

/// Ranked command match returned by [`search_commands`].
#[derive(Debug, Clone, Copy)]
pub struct RankedCommand {
    pub index: usize,
    pub score: i32,
    pub is_favorite: bool,
    pub is_recent: bool,
    pub enabled: bool,
}

/// Authoritative catalog of Hainbuch CAD commands searchable via `Ctrl+K` and reusable across menus.
pub static COMMAND_CATALOG: &[CommandEntry] = &[
    // --- Modeling / Features ---
    CommandEntry {
        id: "feature.extrude_boss",
        label_de: "Linear ausgetragen (Aufsatz)",
        label_en: "Extrude Boss / Base",
        synonyms: &["extrude", "boss", "pad", "austragen", "aufsatz", "block"],
        shortcut: None,
        category: CommandCategory::Modeling,
        icon: CadIcon::ExtrudeBoss,
        requires_solid: false,
        requires_sketch: true,
        build_target: || {
            CommandTarget::Ribbon(RibbonAction::StartFeatureCmd(
                PendingFeatureType::ExtrudeBoss,
            ))
        },
    },
    CommandEntry {
        id: "feature.extrude_cut",
        label_de: "Linear ausgetragener Schnitt",
        label_en: "Extrude Cut",
        synonyms: &["cut", "pocket", "schnitt", "tasche", "abtragen"],
        shortcut: None,
        category: CommandCategory::Modeling,
        icon: CadIcon::ExtrudeCut,
        requires_solid: true,
        requires_sketch: true,
        build_target: || {
            CommandTarget::Ribbon(RibbonAction::StartFeatureCmd(
                PendingFeatureType::ExtrudeCut,
            ))
        },
    },
    CommandEntry {
        id: "feature.revolve_boss",
        label_de: "Rotierter Aufsatz (Drehen)",
        label_en: "Revolve Boss",
        synonyms: &["revolve", "lathe", "rotation", "drehen", "welle", "futter"],
        shortcut: None,
        category: CommandCategory::Modeling,
        icon: CadIcon::RevolveBoss,
        requires_solid: false,
        requires_sketch: true,
        build_target: || {
            CommandTarget::Ribbon(RibbonAction::StartFeatureCmd(
                PendingFeatureType::RevolveBoss,
            ))
        },
    },
    CommandEntry {
        id: "feature.fillet",
        label_de: "Verrundung (Fillet)",
        label_en: "Fillet",
        synonyms: &["fillet", "round", "radius", "verrundung", "abrunden", "r"],
        shortcut: None,
        category: CommandCategory::Modeling,
        icon: CadIcon::Fillet,
        requires_solid: true,
        requires_sketch: false,
        build_target: || {
            CommandTarget::Ribbon(RibbonAction::StartFeatureCmd(PendingFeatureType::Fillet))
        },
    },
    CommandEntry {
        id: "feature.chamfer",
        label_de: "Fase (Chamfer 45°)",
        label_en: "Chamfer",
        synonyms: &["chamfer", "bevel", "fase", "anfasen", "45"],
        shortcut: None,
        category: CommandCategory::Modeling,
        icon: CadIcon::Chamfer,
        requires_solid: true,
        requires_sketch: false,
        build_target: || {
            CommandTarget::Ribbon(RibbonAction::StartFeatureCmd(PendingFeatureType::Chamfer))
        },
    },
    CommandEntry {
        id: "feature.shell",
        label_de: "Wandstärke (Shell)",
        label_en: "Shell",
        synonyms: &[
            "shell",
            "hollow",
            "wandstaerke",
            "wandstärke",
            "aushoehlen",
            "wall",
        ],
        shortcut: None,
        category: CommandCategory::Modeling,
        icon: CadIcon::Shell,
        requires_solid: true,
        requires_sketch: false,
        build_target: || {
            CommandTarget::Ribbon(RibbonAction::StartFeatureCmd(PendingFeatureType::Shell))
        },
    },
    CommandEntry {
        id: "feature.hole_wizard",
        label_de: "Bohrungsassistent (ISO/Gewinde)",
        label_en: "Hole Wizard",
        synonyms: &[
            "hole",
            "drill",
            "bohrung",
            "senkung",
            "gewindebohrung",
            "m6",
            "m8",
            "m10",
        ],
        shortcut: None,
        category: CommandCategory::Modeling,
        icon: CadIcon::HoleWizard,
        requires_solid: true,
        requires_sketch: false,
        build_target: || {
            CommandTarget::Ribbon(RibbonAction::StartFeatureCmd(
                PendingFeatureType::HoleWizard,
            ))
        },
    },
    CommandEntry {
        id: "feature.circular_hole_pattern",
        label_de: "Lochkreis (Bohrungsmuster)",
        label_en: "Bolt Circle Hole Pattern",
        synonyms: &[
            "bolt circle",
            "lochkreis",
            "teilkreis",
            "bohrungsmuster",
            "pcd",
        ],
        shortcut: None,
        category: CommandCategory::Modeling,
        icon: CadIcon::CircularPattern,
        requires_solid: true,
        requires_sketch: false,
        build_target: || {
            CommandTarget::Ribbon(RibbonAction::StartFeatureCmd(
                PendingFeatureType::BoltCircle,
            ))
        },
    },
    CommandEntry {
        id: "feature.thread",
        label_de: "3D-Gewinde (ISO / DIN 103)",
        label_en: "3D Helical Thread",
        synonyms: &["thread", "gewinde", "helix", "iso", "trapez", "din103"],
        shortcut: None,
        category: CommandCategory::Modeling,
        icon: CadIcon::Thread,
        requires_solid: true,
        requires_sketch: false,
        build_target: || {
            CommandTarget::Ribbon(RibbonAction::StartFeatureCmd(PendingFeatureType::Thread))
        },
    },
    CommandEntry {
        id: "feature.knurl",
        label_de: "Rändelung (DIN 82)",
        label_en: "Knurl (DIN 82)",
        synonyms: &["knurl", "raendel", "rändel", "din82", "grip"],
        shortcut: None,
        category: CommandCategory::Modeling,
        icon: CadIcon::Knurl,
        requires_solid: true,
        requires_sketch: false,
        build_target: || {
            CommandTarget::Ribbon(RibbonAction::StartFeatureCmd(PendingFeatureType::Knurl))
        },
    },
    CommandEntry {
        id: "feature.groove",
        label_de: "Einstich / Nut (DIN 76 / 3771)",
        label_en: "Revolved Groove / Undercut",
        synonyms: &["groove", "einstich", "nut", "o-ring", "freistich", "din76"],
        shortcut: None,
        category: CommandCategory::Modeling,
        icon: CadIcon::Groove,
        requires_solid: true,
        requires_sketch: false,
        build_target: || {
            CommandTarget::Ribbon(RibbonAction::StartFeatureCmd(PendingFeatureType::Groove))
        },
    },
    CommandEntry {
        id: "feature.draft",
        label_de: "Formschräge (Draft)",
        label_en: "Draft",
        synonyms: &[
            "draft",
            "taper",
            "formschraege",
            "formschräge",
            "entformung",
        ],
        shortcut: None,
        category: CommandCategory::Modeling,
        icon: CadIcon::Draft,
        requires_solid: true,
        requires_sketch: false,
        build_target: || {
            CommandTarget::Ribbon(RibbonAction::StartFeatureCmd(PendingFeatureType::Draft))
        },
    },
    CommandEntry {
        id: "feature.mirror",
        label_de: "Körper spiegeln",
        label_en: "Mirror Body",
        synonyms: &["mirror", "spiegeln", "symmetrie", "körper"],
        shortcut: None,
        category: CommandCategory::Modeling,
        icon: CadIcon::Mirror,
        requires_solid: true,
        requires_sketch: false,
        build_target: || {
            CommandTarget::Ribbon(RibbonAction::StartFeatureCmd(
                PendingFeatureType::MirrorBody,
            ))
        },
    },
    CommandEntry {
        id: "feature.ref_plane",
        label_de: "Bezugsebene erstellen",
        label_en: "Reference Plane",
        synonyms: &["plane", "ebene", "bezugsebene", "datum", "offset"],
        shortcut: None,
        category: CommandCategory::Modeling,
        icon: CadIcon::RefPlane,
        requires_solid: false,
        requires_sketch: false,
        build_target: || {
            CommandTarget::Ribbon(RibbonAction::StartFeatureCmd(PendingFeatureType::RefPlane))
        },
    },
    CommandEntry {
        id: "feature.deep_heal",
        label_de: "Geometrie heilen (DeepHeal)",
        label_en: "Deep Heal Geometry",
        synonyms: &["heal", "repair", "heilen", "shapefix", "reparieren"],
        shortcut: None,
        category: CommandCategory::Modeling,
        icon: CadIcon::DeepHeal,
        requires_solid: true,
        requires_sketch: false,
        build_target: || {
            CommandTarget::Ribbon(RibbonAction::StartFeatureCmd(PendingFeatureType::DeepHeal))
        },
    },
    CommandEntry {
        id: "feature.move_face",
        label_de: "Fläche verschieben (Direct Edit)",
        label_en: "Move Face (Direct Edit)",
        synonyms: &[
            "move face",
            "direct edit",
            "flaeche verschieben",
            "fläche verschieben",
            "push pull",
        ],
        shortcut: None,
        category: CommandCategory::Surface,
        icon: CadIcon::MoveFace,
        requires_solid: true,
        requires_sketch: false,
        build_target: || {
            CommandTarget::Ribbon(RibbonAction::StartFeatureCmd(PendingFeatureType::MoveFace))
        },
    },
    CommandEntry {
        id: "feature.delete_face",
        label_de: "Fläche löschen / Defeature",
        label_en: "Delete Face / Defeature",
        synonyms: &[
            "delete face",
            "defeature",
            "flaeche loeschen",
            "fläche löschen",
        ],
        shortcut: None,
        category: CommandCategory::Surface,
        icon: CadIcon::DeleteFace,
        requires_solid: true,
        requires_sketch: false,
        build_target: || {
            CommandTarget::Ribbon(RibbonAction::StartFeatureCmd(
                PendingFeatureType::DeleteFace,
            ))
        },
    },
    // --- Sheet Metal ---
    CommandEntry {
        id: "sheet_metal.new",
        label_de: "Blechteil (DIN 6935)",
        label_en: "Sheet Metal Part (DIN 6935)",
        synonyms: &["sheet metal", "blech", "kantung", "abwicklung", "din6935"],
        shortcut: None,
        category: CommandCategory::SheetMetal,
        icon: CadIcon::SheetMetal,
        requires_solid: false,
        requires_sketch: false,
        build_target: || {
            CommandTarget::Ribbon(RibbonAction::StartFeatureCmd(
                PendingFeatureType::SheetMetal,
            ))
        },
    },
    CommandEntry {
        id: "sheet_metal.export_dxf",
        label_de: "Blechabwicklung als Laser-DXF exportieren",
        label_en: "Export Flat Pattern Laser DXF",
        synonyms: &["dxf", "flat pattern", "abwicklung", "laser", "blech"],
        shortcut: None,
        category: CommandCategory::SheetMetal,
        icon: CadIcon::FlatPattern,
        requires_solid: true,
        requires_sketch: false,
        build_target: || CommandTarget::Ribbon(RibbonAction::ExportFlatPatternDxf),
    },
    // --- Sketch ---
    CommandEntry {
        id: "sketch.new",
        label_de: "Neue 2D-Skizze",
        label_en: "New 2D Sketch",
        synonyms: &["sketch", "skizze", "2d", "profil", "zeichnen"],
        shortcut: None,
        category: CommandCategory::Sketch,
        icon: CadIcon::NewSketch,
        requires_solid: false,
        requires_sketch: false,
        build_target: || CommandTarget::Ribbon(RibbonAction::NewSketchSmart),
    },
    CommandEntry {
        id: "sketch.3d",
        label_de: "Neue 3D-Skizze (Helix / Spline)",
        label_en: "New 3D Sketch",
        synonyms: &["sketch 3d", "3d skizze", "helix", "spline"],
        shortcut: None,
        category: CommandCategory::Sketch,
        icon: CadIcon::Sketch3D,
        requires_solid: false,
        requires_sketch: false,
        build_target: || {
            CommandTarget::Ribbon(RibbonAction::StartFeatureCmd(PendingFeatureType::Sketch3D))
        },
    },
    // --- Edit / Rebuild ---
    CommandEntry {
        id: "edit.undo",
        label_de: "Rückgängig (Undo)",
        label_en: "Undo",
        synonyms: &["undo", "rueckgaengig", "rückgängig", "zurueck", "zurück"],
        shortcut: Some("Ctrl+Z"),
        category: CommandCategory::Modeling,
        icon: CadIcon::Undo,
        requires_solid: false,
        requires_sketch: false,
        build_target: || CommandTarget::Ribbon(RibbonAction::Undo),
    },
    CommandEntry {
        id: "edit.redo",
        label_de: "Wiederholen (Redo)",
        label_en: "Redo",
        synonyms: &["redo", "wiederholen"],
        shortcut: Some("Ctrl+Y"),
        category: CommandCategory::Modeling,
        icon: CadIcon::Redo,
        requires_solid: false,
        requires_sketch: false,
        build_target: || CommandTarget::Ribbon(RibbonAction::Redo),
    },
    CommandEntry {
        id: "edit.rebuild",
        label_de: "Bauteil neu aufbauen (Rebuild)",
        label_en: "Rebuild Part",
        synonyms: &["rebuild", "regenerate", "neu aufbauen", "aktualisieren"],
        shortcut: Some("Ctrl+B"),
        category: CommandCategory::Modeling,
        icon: CadIcon::Rebuild,
        requires_solid: false,
        requires_sketch: false,
        build_target: || CommandTarget::Ribbon(RibbonAction::Rebuild),
    },
    // --- Evaluate ---
    CommandEntry {
        id: "eval.measure",
        label_de: "Messen (3D Abstand / Winkel)",
        label_en: "Measure 3D Distance / Angle",
        synonyms: &["measure", "messen", "abstand", "winkel", "durchmesser"],
        shortcut: None,
        category: CommandCategory::Evaluate,
        icon: CadIcon::Measure,
        requires_solid: true,
        requires_sketch: false,
        build_target: || CommandTarget::Ribbon(RibbonAction::ToggleMeasure),
    },
    CommandEntry {
        id: "eval.mass",
        label_de: "Masseneigenschaften & Schwerpunkt",
        label_en: "Mass Properties & Inertia",
        synonyms: &[
            "mass",
            "masse",
            "gewicht",
            "volumen",
            "schwerpunkt",
            "traegheit",
        ],
        shortcut: None,
        category: CommandCategory::Evaluate,
        icon: CadIcon::MassProps,
        requires_solid: true,
        requires_sketch: false,
        build_target: || CommandTarget::Ribbon(RibbonAction::ToggleMassModal),
    },
    CommandEntry {
        id: "eval.profiler",
        label_de: "Performance-Auswertung & Cache-Profiler",
        label_en: "Performance Evaluation & Profiler",
        synonyms: &["performance", "profiler", "benchmark", "cache", "ram"],
        shortcut: None,
        category: CommandCategory::Evaluate,
        icon: CadIcon::Profiler,
        requires_solid: false,
        requires_sketch: false,
        build_target: || CommandTarget::Ribbon(RibbonAction::ToggleProfilerModal),
    },
    CommandEntry {
        id: "eval.featureworks",
        label_de: "FeatureWorks (B-Rep Feature-Erkennung)",
        label_en: "FeatureWorks Recognition",
        synonyms: &["featureworks", "recognize", "erkennung", "step features"],
        shortcut: None,
        category: CommandCategory::Evaluate,
        icon: CadIcon::GeometryAudit,
        requires_solid: true,
        requires_sketch: false,
        build_target: || CommandTarget::Ribbon(RibbonAction::ToggleFeatureWorksModal),
    },
    CommandEntry {
        id: "eval.visual_diff",
        label_de: "3D-Geometrievergleich (Visual Diff)",
        label_en: "3D Visual Revision Diff",
        synonyms: &["diff", "vergleich", "pdm", "revision", "git"],
        shortcut: None,
        category: CommandCategory::Evaluate,
        icon: CadIcon::GeometryAudit,
        requires_solid: true,
        requires_sketch: false,
        build_target: || CommandTarget::Ribbon(RibbonAction::OpenVisualDiff),
    },
    // --- View ---
    CommandEntry {
        id: "view.fit",
        label_de: "In Fenster einpassen (Zoom Fit)",
        label_en: "Zoom to Fit",
        synonyms: &["fit", "zoom", "einpassen", "alles zeigen"],
        shortcut: Some("F"),
        category: CommandCategory::View,
        icon: CadIcon::FitView,
        requires_solid: false,
        requires_sketch: false,
        build_target: || CommandTarget::Ribbon(RibbonAction::FitView),
    },
    CommandEntry {
        id: "view.iso",
        label_de: "Isometrische Ansicht",
        label_en: "Isometric View",
        synonyms: &["iso", "isometrie", "3d ansicht"],
        shortcut: Some("7"),
        category: CommandCategory::View,
        icon: CadIcon::ViewOrientation,
        requires_solid: false,
        requires_sketch: false,
        build_target: || {
            CommandTarget::Ribbon(RibbonAction::SetStandardView(StandardView::Isometric))
        },
    },
    CommandEntry {
        id: "view.front",
        label_de: "Ansicht Vorne",
        label_en: "Front View",
        synonyms: &["front", "vorne", "vorderansicht"],
        shortcut: Some("1"),
        category: CommandCategory::View,
        icon: CadIcon::ViewOrientation,
        requires_solid: false,
        requires_sketch: false,
        build_target: || CommandTarget::Ribbon(RibbonAction::SetStandardView(StandardView::Front)),
    },
    CommandEntry {
        id: "view.top",
        label_de: "Ansicht Oben",
        label_en: "Top View",
        synonyms: &["top", "oben", "draufsicht"],
        shortcut: Some("3"),
        category: CommandCategory::View,
        icon: CadIcon::ViewOrientation,
        requires_solid: false,
        requires_sketch: false,
        build_target: || CommandTarget::Ribbon(RibbonAction::SetStandardView(StandardView::Top)),
    },
    CommandEntry {
        id: "view.projection",
        label_de: "Perspektive / Orthografisch umschalten",
        label_en: "Toggle Perspective / Orthographic",
        synonyms: &["projection", "perspektive", "ortho", "kamera"],
        shortcut: Some("O"),
        category: CommandCategory::View,
        icon: CadIcon::Projection,
        requires_solid: false,
        requires_sketch: false,
        build_target: || CommandTarget::Ribbon(RibbonAction::ToggleProjection),
    },
    CommandEntry {
        id: "view.zebra",
        label_de: "Zebrastreifen (G1/G2 Stetigkeitsanalyse)",
        label_en: "Zebra Stripes (G1/G2 Continuity)",
        synonyms: &["zebra", "g1", "g2", "stetigkeit", "continuity", "shader"],
        shortcut: None,
        category: CommandCategory::View,
        icon: CadIcon::DisplayShaded,
        requires_solid: true,
        requires_sketch: false,
        build_target: || {
            CommandTarget::Ribbon(RibbonAction::SetDisplayMode(DisplayMode::ZebraStripes))
        },
    },
    CommandEntry {
        id: "view.curvature",
        label_de: "Flächenkrümmung (Curvature Shader)",
        label_en: "Surface Curvature Analysis",
        synonyms: &["curvature", "kruemmung", "krümmung", "gauss", "shader"],
        shortcut: None,
        category: CommandCategory::View,
        icon: CadIcon::DisplayShaded,
        requires_solid: true,
        requires_sketch: false,
        build_target: || {
            CommandTarget::Ribbon(RibbonAction::SetDisplayMode(DisplayMode::CurvatureAnalysis))
        },
    },
    CommandEntry {
        id: "view.shaded_edges",
        label_de: "Schattiert mit Kanten",
        label_en: "Shaded With Edges",
        synonyms: &["shaded", "schattiert", "kanten", "normal"],
        shortcut: None,
        category: CommandCategory::View,
        icon: CadIcon::DisplayShaded,
        requires_solid: false,
        requires_sketch: false,
        build_target: || {
            CommandTarget::Ribbon(RibbonAction::SetDisplayMode(DisplayMode::ShadedWithEdges))
        },
    },
    // --- Engineering Studio Workspaces ---
    CommandEntry {
        id: "workspace.viewport3d",
        label_de: "3D-Konstruktion (Bauteil)",
        label_en: "3D Part Viewport",
        synonyms: &["3d", "part", "bauteil", "viewport"],
        shortcut: None,
        category: CommandCategory::Workspace,
        icon: CadIcon::ViewOrientation,
        requires_solid: false,
        requires_sketch: false,
        build_target: || CommandTarget::SwitchCenter(CenterMode::Viewport3D),
    },
    CommandEntry {
        id: "workspace.parameters",
        label_de: "Gleichungen & Globale Parameter",
        label_en: "Equations & Global Parameters",
        synonyms: &["parameters", "equations", "gleichungen", "variablen", "fx"],
        shortcut: None,
        category: CommandCategory::Workspace,
        icon: CadIcon::Parameters,
        requires_solid: false,
        requires_sketch: false,
        build_target: || CommandTarget::SwitchCenter(CenterMode::Parameters),
    },
    CommandEntry {
        id: "workspace.assembly",
        label_de: "Baugruppen-Studio (6-DOF Mates)",
        label_en: "Assembly Workspace",
        synonyms: &["assembly", "baugruppe", "mates", "spannfutter", "kollision"],
        shortcut: None,
        category: CommandCategory::Workspace,
        icon: CadIcon::Assembly,
        requires_solid: false,
        requires_sketch: false,
        build_target: || CommandTarget::SwitchCenter(CenterMode::Assembly),
    },
    CommandEntry {
        id: "workspace.drawing",
        label_de: "2D-Zeichnung (ISO 216 / GD&T)",
        label_en: "2D Technical Drawing",
        synonyms: &["drawing", "zeichnung", "pdf", "dxf", "iso216", "hlr"],
        shortcut: None,
        category: CommandCategory::Workspace,
        icon: CadIcon::Drawing,
        requires_solid: false,
        requires_sketch: false,
        build_target: || CommandTarget::SwitchCenter(CenterMode::Drawing),
    },
    CommandEntry {
        id: "workspace.fem",
        label_de: "FEM-Simulation (Statik / Modal / Thermik)",
        label_en: "FEM Simulation",
        synonyms: &["fem", "fea", "spannung", "von mises", "modal", "buckling"],
        shortcut: None,
        category: CommandCategory::Workspace,
        icon: CadIcon::Fem,
        requires_solid: false,
        requires_sketch: false,
        build_target: || CommandTarget::SwitchCenter(CenterMode::Fem),
    },
    CommandEntry {
        id: "workspace.metrology",
        label_de: "Messlabor, GD&T & 2-Ebenen-Wuchten",
        label_en: "Metrology, GD&T & Balancing Lab",
        synonyms: &[
            "metrology",
            "messlabor",
            "cmm",
            "wuchten",
            "rundlauf",
            "tir",
            "gdt",
        ],
        shortcut: None,
        category: CommandCategory::Workspace,
        icon: CadIcon::Measure,
        requires_solid: false,
        requires_sketch: false,
        build_target: || CommandTarget::SwitchCenter(CenterMode::Metrology),
    },
    CommandEntry {
        id: "workspace.calculix",
        label_de: "CalculiX ccx & 360°-Toleranzscanner",
        label_en: "CalculiX Contact & Tolerance Lab",
        synonyms: &["calculix", "ccx", "kontakt", "toleranz", "angst-toleranzen"],
        shortcut: None,
        category: CommandCategory::Workspace,
        icon: CadIcon::Fem,
        requires_solid: false,
        requires_sketch: false,
        build_target: || CommandTarget::SwitchCenter(CenterMode::CalculixLab),
    },
    CommandEntry {
        id: "workspace.openfoam",
        label_de: "OpenFOAM CFD (KSS / Späne / Windage)",
        label_en: "OpenFOAM CFD Coolant Lab",
        synonyms: &[
            "openfoam",
            "cfd",
            "kss",
            "kuehlmittel",
            "kühlmittel",
            "stroemung",
            "strömung",
        ],
        shortcut: None,
        category: CommandCategory::Workspace,
        icon: CadIcon::Fem,
        requires_solid: false,
        requires_sketch: false,
        build_target: || CommandTarget::SwitchCenter(CenterMode::OpenFoamLab),
    },
    CommandEntry {
        id: "workspace.optimize",
        label_de: "Bauteil- & Spannmittel-Optimierer",
        label_en: "Workholding & Part Optimizer",
        synonyms: &[
            "optimize",
            "optimierer",
            "pareto",
            "spannkraft",
            "auswuchten",
        ],
        shortcut: None,
        category: CommandCategory::Workspace,
        icon: CadIcon::Profiler,
        requires_solid: false,
        requires_sketch: false,
        build_target: || CommandTarget::SwitchCenter(CenterMode::Optimize),
    },
    CommandEntry {
        id: "workspace.cam",
        label_de: "CAM / CNC Werkzeugwege & G-Code",
        label_en: "CAM / CNC Toolpaths",
        synonyms: &["cam", "cnc", "gcode", "fraesen", "werkzeugweg"],
        shortcut: None,
        category: CommandCategory::Workspace,
        icon: CadIcon::Cam,
        requires_solid: false,
        requires_sketch: false,
        build_target: || CommandTarget::SwitchCenter(CenterMode::Cam),
    },
    // --- File ---
    CommandEntry {
        id: "file.save",
        label_de: "Speichern (.hcad)",
        label_en: "Save (.hcad)",
        synonyms: &["save", "speichern", "hcad"],
        shortcut: Some("Ctrl+S"),
        category: CommandCategory::File,
        icon: CadIcon::Save,
        requires_solid: false,
        requires_sketch: false,
        build_target: || CommandTarget::Ribbon(RibbonAction::SaveHcad),
    },
    CommandEntry {
        id: "file.open",
        label_de: "Öffnen (.hcad)",
        label_en: "Open (.hcad)",
        synonyms: &["open", "oeffnen", "öffnen", "laden"],
        shortcut: Some("Ctrl+O"),
        category: CommandCategory::File,
        icon: CadIcon::Open,
        requires_solid: false,
        requires_sketch: false,
        build_target: || CommandTarget::Ribbon(RibbonAction::OpenHcad),
    },
    CommandEntry {
        id: "file.import_step",
        label_de: "STEP / IGES / STL importieren",
        label_en: "Import STEP / IGES / STL",
        synonyms: &["import", "step", "stp", "iges", "stl"],
        shortcut: None,
        category: CommandCategory::File,
        icon: CadIcon::Import,
        requires_solid: false,
        requires_sketch: false,
        build_target: || CommandTarget::Ribbon(RibbonAction::ImportStep),
    },
    CommandEntry {
        id: "file.export_step",
        label_de: "STEP exportieren (mit CAx-IF GVP)",
        label_en: "Export STEP (with CAx-IF GVP)",
        synonyms: &["export", "step", "stp", "cax-if"],
        shortcut: None,
        category: CommandCategory::File,
        icon: CadIcon::Export,
        requires_solid: true,
        requires_sketch: false,
        build_target: || CommandTarget::Ribbon(RibbonAction::ExportStep),
    },
    CommandEntry {
        id: "file.export_step_ap242",
        label_de: "STEP AP242 Semantic PMI exportieren",
        label_en: "Export STEP AP242 Semantic PMI",
        synonyms: &["ap242", "pmi", "mbd", "step", "export"],
        shortcut: None,
        category: CommandCategory::File,
        icon: CadIcon::Export,
        requires_solid: true,
        requires_sketch: false,
        build_target: || CommandTarget::Ribbon(RibbonAction::ExportStepAp242),
    },
    // --- Theme & UI ---
    CommandEntry {
        id: "ui.theme_light",
        label_de: "Design: Helles CAD-Theme (Light)",
        label_en: "Theme: Light CAD Mode",
        synonyms: &["theme", "light", "hell", "design", "farbe"],
        shortcut: None,
        category: CommandCategory::ThemeAndUi,
        icon: CadIcon::Properties,
        requires_solid: false,
        requires_sketch: false,
        build_target: || CommandTarget::SetTheme(ThemeMode::Light),
    },
    CommandEntry {
        id: "ui.theme_dark",
        label_de: "Design: Dunkles Studio-Theme (Dark)",
        label_en: "Theme: Dark Studio Mode",
        synonyms: &["theme", "dark", "dunkel", "night", "nacht", "design"],
        shortcut: None,
        category: CommandCategory::ThemeAndUi,
        icon: CadIcon::Properties,
        requires_solid: false,
        requires_sketch: false,
        build_target: || CommandTarget::SetTheme(ThemeMode::Dark),
    },
    CommandEntry {
        id: "ui.theme_high_contrast",
        label_de: "Design: Hoher Kontrast (High Contrast)",
        label_en: "Theme: High Contrast Mode",
        synonyms: &["theme", "contrast", "kontrast", "accessibility", "hc"],
        shortcut: None,
        category: CommandCategory::ThemeAndUi,
        icon: CadIcon::Properties,
        requires_solid: false,
        requires_sketch: false,
        build_target: || CommandTarget::SetTheme(ThemeMode::HighContrast),
    },
    CommandEntry {
        id: "ui.toggle_units",
        label_de: "Einheiten umschalten (MMGS mm / IPS Inch)",
        label_en: "Toggle Units (MMGS mm / IPS Inch)",
        synonyms: &["units", "einheiten", "mm", "inch", "ips", "mmgs"],
        shortcut: None,
        category: CommandCategory::ThemeAndUi,
        icon: CadIcon::Measure,
        requires_solid: false,
        requires_sketch: false,
        build_target: || CommandTarget::ToggleUnits,
    },
    CommandEntry {
        id: "ui.toggle_lang",
        label_de: "Sprache umschalten (Deutsch / English)",
        label_en: "Toggle Language (German / English)",
        synonyms: &["language", "sprache", "deutsch", "english", "de", "en"],
        shortcut: None,
        category: CommandCategory::ThemeAndUi,
        icon: CadIcon::Properties,
        requires_solid: false,
        requires_sketch: false,
        build_target: || CommandTarget::ToggleLanguage,
    },
    CommandEntry {
        id: "ui.toggle_task_pane",
        label_de: "Task Pane ein-/ausblenden (Toolbox & Bibliothek)",
        label_en: "Toggle Task Pane (Toolbox & Library)",
        synonyms: &["task pane", "toolbox", "bibliothek", "library", "panel"],
        shortcut: None,
        category: CommandCategory::ThemeAndUi,
        icon: CadIcon::Toolbox,
        requires_solid: false,
        requires_sketch: false,
        build_target: || CommandTarget::TogglePanel(PanelToggleTarget::TaskPane),
    },
    CommandEntry {
        id: "ui.toggle_3d_pmi",
        label_de: "3D-MBD PMI Overlay ein-/ausblenden",
        label_en: "Toggle 3D MBD PMI Overlay",
        synonyms: &["pmi", "mbd", "toleranzen", "3d overlay"],
        shortcut: None,
        category: CommandCategory::ThemeAndUi,
        icon: CadIcon::Tolerance,
        requires_solid: false,
        requires_sketch: false,
        build_target: || CommandTarget::TogglePanel(PanelToggleTarget::Toggle3dPmi),
    },
    CommandEntry {
        id: "ui.toggle_feature_manager",
        label_de: "FeatureManager ein-/ausblenden (links)",
        label_en: "Toggle FeatureManager (left)",
        synonyms: &["featuremanager", "tree", "modellbaum", "panel"],
        shortcut: None,
        category: CommandCategory::ThemeAndUi,
        icon: CadIcon::PartRoot,
        requires_solid: false,
        requires_sketch: false,
        build_target: || CommandTarget::TogglePanel(PanelToggleTarget::FeatureManager),
    },
    CommandEntry {
        id: "ui.toggle_property_manager",
        label_de: "PropertyManager ein-/ausblenden (rechts)",
        label_en: "Toggle PropertyManager (right)",
        synonyms: &["propertymanager", "eigenschaften", "panel"],
        shortcut: None,
        category: CommandCategory::ThemeAndUi,
        icon: CadIcon::Properties,
        requires_solid: false,
        requires_sketch: false,
        build_target: || CommandTarget::TogglePanel(PanelToggleTarget::PropertyManager),
    },
    CommandEntry {
        id: "ui.toggle_mouse_gestures",
        label_de: "Mausgesten-Rad ein-/ausblenden",
        label_en: "Toggle Mouse Gesture Wheel",
        synonyms: &["gestures", "mausgesten", "rad", "rechtsklick"],
        shortcut: None,
        category: CommandCategory::ThemeAndUi,
        icon: CadIcon::MouseGestures,
        requires_solid: false,
        requires_sketch: false,
        build_target: || CommandTarget::TogglePanel(PanelToggleTarget::ToggleMouseGestures),
    },
    CommandEntry {
        id: "ui.show_all_panels",
        label_de: "Alle Panels wieder einblenden",
        label_en: "Show All Panels",
        synonyms: &["panels", "reset layout", "fenster", "einblenden"],
        shortcut: None,
        category: CommandCategory::ThemeAndUi,
        icon: CadIcon::Properties,
        requires_solid: false,
        requires_sketch: false,
        build_target: || CommandTarget::TogglePanel(PanelToggleTarget::ShowAll),
    },
];

/// Folds German umlauts/eszett (`ä/ö/ü/ß`) into ASCII transliterations (`ae/oe/ue/ss`) and
/// lowercases so queries like `"Fläche"`, `"Wandstärke"`, `"Rückgängig"`, or `"Öffnen"` match seamlessly.
fn fold_german_ascii(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for ch in s.chars() {
        match ch {
            'ä' | 'Ä' => out.push_str("ae"),
            'ö' | 'Ö' => out.push_str("oe"),
            'ü' | 'Ü' => out.push_str("ue"),
            'ß' => out.push_str("ss"),
            other => {
                for lc in other.to_lowercase() {
                    out.push(lc);
                }
            }
        }
    }
    out
}

/// Subsequence fuzzy score: returns `Some(score)` if every char of `needle` occurs in order in `haystack`.
fn fuzzy_subsequence_score(haystack: &str, needle: &str) -> Option<i32> {
    if needle.is_empty() {
        return Some(0);
    }
    let h = fold_german_ascii(haystack);
    let n = fold_german_ascii(needle);
    if h == n {
        return Some(240);
    }
    if h.starts_with(&n) {
        return Some(190 - (h.len().saturating_sub(n.len()) as i32).min(40));
    }
    if let Some(pos) = h.find(&n) {
        let word_start = pos == 0
            || h.as_bytes()
                .get(pos.saturating_sub(1))
                .is_some_and(|&b| !b.is_ascii_alphanumeric());
        return Some(if word_start { 160 } else { 120 } - (pos as i32).min(30));
    }
    let mut hi = h.chars();
    let mut matched = 0_i32;
    let mut gaps = 0_i32;
    for nc in n.chars() {
        let mut found = false;
        for hc in hi.by_ref() {
            if hc == nc {
                matched += 1;
                found = true;
                break;
            }
            gaps += 1;
        }
        if !found {
            return None;
        }
    }
    Some((matched * 10 - gaps.min(60)).max(1))
}

/// Scores a single command against a multi-word search query, synonyms, favorites, and recency.
pub fn score_command(
    entry: &CommandEntry,
    query: &str,
    lang: UiLanguage,
    is_favorite: bool,
    recency_rank: Option<usize>,
    enabled: bool,
) -> Option<i32> {
    let q = query.trim();
    let mut score = if q.is_empty() {
        let mut base = 50;
        if is_favorite {
            base += 120;
        }
        if let Some(r) = recency_rank {
            base += 80 - (r as i32 * 6).min(60);
        }
        base
    } else {
        // Every whitespace-separated token must match at least one of label_de, label_en, id, category, or synonyms
        let mut total = 0_i32;
        for tok in q.split_whitespace() {
            let mut best_tok: Option<i32> = None;
            for candidate in [
                entry.label(lang),
                entry.label_de,
                entry.label_en,
                entry.id,
                entry.category.label(lang),
            ] {
                if let Some(s) = fuzzy_subsequence_score(candidate, tok) {
                    best_tok = Some(best_tok.map_or(s, |prev| prev.max(s)));
                }
            }
            for &syn in entry.synonyms {
                if let Some(s) = fuzzy_subsequence_score(syn, tok) {
                    let s_syn = s - 5;
                    best_tok = Some(best_tok.map_or(s_syn, |prev| prev.max(s_syn)));
                }
            }
            total += best_tok?;
        }
        if is_favorite {
            total += 25;
        }
        if let Some(r) = recency_rank {
            total += 15 - (r as i32).min(12);
        }
        total
    };

    if !enabled {
        score -= 40;
    }
    Some(score)
}

/// Searches and ranks all commands in [`COMMAND_CATALOG`] by relevance, favorites, recency & context.
pub fn search_commands(
    query: &str,
    lang: UiLanguage,
    ctx: &RibbonContext,
    favorites: &[String],
    recent_ids: &[String],
) -> Vec<RankedCommand> {
    let mut ranked = Vec::with_capacity(COMMAND_CATALOG.len());
    for (index, entry) in COMMAND_CATALOG.iter().enumerate() {
        let is_favorite = favorites.iter().any(|id| id == entry.id);
        let recency_rank = recent_ids.iter().position(|id| id == entry.id);
        let enabled = entry.is_enabled(ctx);
        if let Some(score) = score_command(entry, query, lang, is_favorite, recency_rank, enabled) {
            ranked.push(RankedCommand {
                index,
                score,
                is_favorite,
                is_recent: recency_rank.is_some(),
                enabled,
            });
        }
    }
    ranked.sort_by(|a, b| b.score.cmp(&a.score).then_with(|| a.index.cmp(&b.index)));
    ranked
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashSet;

    #[test]
    fn command_catalog_has_unique_ids_and_synonym_fuzzy_ranking() {
        let mut ids = HashSet::new();
        for entry in COMMAND_CATALOG {
            assert!(
                ids.insert(entry.id),
                "duplicate command id in COMMAND_CATALOG: {}",
                entry.id
            );
        }
        assert!(COMMAND_CATALOG.len() >= 45);

        let ctx_solid = RibbonContext {
            has_solid: true,
            has_sketch: true,
            ..Default::default()
        };

        // English synonym "fillet" finds German "Verrundung (Fillet)" as top match
        let res_fillet = search_commands("fillet", UiLanguage::De, &ctx_solid, &[], &[]);
        assert!(!res_fillet.is_empty());
        assert_eq!(COMMAND_CATALOG[res_fillet[0].index].id, "feature.fillet");

        // German synonym "lochkreis" finds Bolt Circle Hole Pattern
        let res_pcd = search_commands("lochkreis", UiLanguage::En, &ctx_solid, &[], &[]);
        assert!(!res_pcd.is_empty());
        assert_eq!(
            COMMAND_CATALOG[res_pcd[0].index].id,
            "feature.circular_hole_pattern"
        );

        // Dark mode discovery via German or English keywords
        let res_dark = search_commands("dunkel", UiLanguage::De, &ctx_solid, &[], &[]);
        assert!(!res_dark.is_empty());
        assert_eq!(COMMAND_CATALOG[res_dark[0].index].id, "ui.theme_dark");

        // Favorite pinning boosts command to top when query is empty
        let favs = vec!["workspace.metrology".to_string()];
        let res_empty = search_commands("", UiLanguage::De, &ctx_solid, &favs, &[]);
        assert_eq!(
            COMMAND_CATALOG[res_empty[0].index].id,
            "workspace.metrology"
        );

        // Context sensitivity: without a solid, Fillet is marked disabled with a helpful reason
        let ctx_empty = RibbonContext::default();
        let fillet = COMMAND_CATALOG
            .iter()
            .find(|c| c.id == "feature.fillet")
            .expect("fillet entry");
        assert!(!fillet.is_enabled(&ctx_empty));
        assert!(fillet.disabled_reason(&ctx_empty, UiLanguage::De).is_some());

        // German umlaut folding: both real umlauts and ASCII queries match catalog entries
        let res_flaeche = search_commands("Fläche", UiLanguage::De, &ctx_solid, &[], &[]);
        assert!(
            !res_flaeche.is_empty(),
            "German umlaut query 'Fläche' must match 'Flächen...' commands"
        );
        let res_undo = search_commands("Rückgängig", UiLanguage::De, &ctx_solid, &[], &[]);
        assert!(
            res_undo
                .iter()
                .any(|r| COMMAND_CATALOG[r.index].id == "edit.undo"),
            "German umlaut query 'Rückgängig' must find edit.undo"
        );

        // `file.open` must advertise `Ctrl+O` shortcut and proper German umlaut label
        let file_open = COMMAND_CATALOG
            .iter()
            .find(|c| c.id == "file.open")
            .expect("file.open entry");
        assert_eq!(file_open.shortcut, Some("Ctrl+O"));
        assert_eq!(file_open.label_de, "Öffnen (.hcad)");
        let res_open = search_commands("Öffnen", UiLanguage::De, &ctx_solid, &[], &[]);
        assert!(res_open
            .iter()
            .any(|r| COMMAND_CATALOG[r.index].id == "file.open"));
    }

    #[test]
    fn command_palette_search_meets_60fps_frame_budget_p95() {
        let ctx_solid = RibbonContext {
            has_solid: true,
            has_sketch: true,
            ..Default::default()
        };
        let favs = vec![
            "feature.fillet".to_string(),
            "workspace.metrology".to_string(),
        ];
        let recent = vec!["edit.undo".to_string(), "feature.shell".to_string()];
        let queries = [
            "",
            "fillet",
            "verrundung",
            "lochkreis",
            "Fläche",
            "Rückgängig",
            "dunkel",
            "step",
            "fem",
            "spannkraft",
        ];
        let mut samples_us = Vec::with_capacity(200);
        for i in 0..200 {
            let q = queries[i % queries.len()];
            let lang = if i % 2 == 0 {
                UiLanguage::De
            } else {
                UiLanguage::En
            };
            let t0 = std::time::Instant::now();
            let hits = search_commands(q, lang, &ctx_solid, &favs, &recent);
            let dt_us = t0.elapsed().as_micros();
            assert!(!hits.is_empty() || q == "spannkraft");
            samples_us.push(dt_us);
        }
        samples_us.sort_unstable();
        let p95_us = samples_us[(samples_us.len() * 95) / 100];
        assert!(
            p95_us < 16_700,
            "Command Palette P95 search latency must stay well below 16.7 ms (60 FPS frame budget), got {p95_us} us"
        );
    }
}
