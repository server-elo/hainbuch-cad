//! Authentic Hainbuch CAD Top Menu Bar & CommandManager Ribbon:
//! - Menu bar: Datei | Bearbeiten | Ansicht | Einfuegen | Extras | Fenster | Hilfe
//! - CommandManager tabs: Features | Skizze | Auswerten | Ansicht | Baugruppe | Zeichnung | Engineering
//! - Neutral-gray/white Hainbuch CAD desktop aesthetic with HAINBUCH-Red accents and 1px borders.

use crate::commands::{PendingFeatureType, SketchTool};
use crate::document::{DocumentController, MeshQualityPreset};
use crate::ui::icons::{cad_icon_for_sketch_tool, draw_icon_button, draw_inline_icon, CadIcon};
use crate::ui::theme::{
    active_theme_tokens, ThemeMode, CAD_AMBER, CAD_BLUE, CAD_MUTED, CAD_NAVY, HAINBUCH_RED,
    SW_BORDER,
};
use crate::ui::{tr, CenterMode, PanelVisibility, RibbonTab, ViewportTool};
use crate::viewport::{
    DisplayMode, OrbitCamera, PlaneTarget, ProjectionMode, SectionViewManager, SelectionEngine,
    SelectionFilter, StandardView,
};
use egui::{Color32, CornerRadius, Frame, Margin, RichText, Stroke};
use hainbuch_core::{BasePlane, FeatureId, FeatureKind, MaterialKind};

/// Context snapshot computed from the active document, workspace mode, and 3D selection
/// to drive Hainbuch CAD context-sensitive CommandManager enabling, highlights, and hints.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct RibbonContext {
    pub in_sketch: bool,
    pub has_solid: bool,
    pub has_sketch: bool,
    pub selected_faces: usize,
    pub selected_planar_face: bool,
    pub selected_cylindrical_face: bool,
    pub selected_edges: usize,
    pub selected_plane: bool,
    pub in_assembly: bool,
    pub in_drawing: bool,
    pub pending_command_active: bool,
}

impl RibbonContext {
    /// Computes the current CommandManager context directly from document & selection state.
    pub fn from_document_state(
        ctrl: &DocumentController,
        center_mode: CenterMode,
        active_sketch_id: Option<FeatureId>,
        selected_plane: Option<PlaneTarget>,
        selection: &SelectionEngine,
        pending_active: bool,
    ) -> Self {
        let has_sketch = ctrl.doc.features.iter().any(|f| {
            !f.suppressed
                && matches!(
                    f.kind,
                    FeatureKind::Sketch { .. } | FeatureKind::SketchOnFace { .. }
                )
        });
        let selected_planar_face = selection
            .selected_faces
            .iter()
            .any(|&fid| ctrl.mesh.faces.iter().any(|f| f.id == fid && f.is_planar));
        let selected_cylindrical_face = selection.selected_faces.iter().any(|&fid| {
            ctrl.mesh
                .faces
                .iter()
                .any(|f| f.id == fid && f.is_cylindrical)
        });

        Self {
            in_sketch: active_sketch_id.is_some() || center_mode == CenterMode::Sketch2D,
            has_solid: ctrl.solid.is_some(),
            has_sketch,
            selected_faces: selection.selected_faces.len(),
            selected_planar_face,
            selected_cylindrical_face,
            selected_edges: selection.selected_edges.len(),
            selected_plane: selected_plane.is_some(),
            in_assembly: center_mode == CenterMode::Assembly,
            in_drawing: center_mode == CenterMode::Drawing,
            pending_command_active: pending_active,
        }
    }

    pub fn can_extrude(&self) -> bool {
        self.has_sketch || self.in_sketch
    }

    pub fn can_fillet_chamfer(&self) -> bool {
        self.has_solid
    }

    pub fn highlight_fillet_chamfer(&self) -> bool {
        self.selected_edges > 0
    }

    pub fn highlight_sketch_on_face(&self) -> bool {
        self.selected_planar_face
    }

    pub fn highlight_thread_knurl(&self) -> bool {
        self.selected_cylindrical_face
    }

    pub fn highlight_direct_edit(&self) -> bool {
        self.selected_faces > 0
    }

    /// Returns a crisp German context pill string (strictly ASCII + Latin-1) for the ribbon.
    pub fn context_summary(&self) -> String {
        if self.pending_command_active {
            "Kontext: Befehl aktiv -> Parameter im PropertyManager".to_string()
        } else if self.in_sketch {
            "Kontext: Skizze aktiv".to_string()
        } else if self.in_assembly {
            "Kontext: Baugruppe aktiv".to_string()
        } else if self.in_drawing {
            "Kontext: 2D-Zeichnung aktiv".to_string()
        } else if self.selected_edges > 0 {
            format!(
                "Kontext: {} Kante(n) -> Verrundung / Fase",
                self.selected_edges
            )
        } else if self.selected_cylindrical_face {
            "Kontext: Zylindrische Flaeche -> Gewinde / Raendeln".to_string()
        } else if self.selected_planar_face {
            "Kontext: Planare Flaeche gewaehlt -> Skizze / Bohrung".to_string()
        } else if self.selected_faces > 0 {
            format!("Kontext: {} Flaeche(n) gewaehlt", self.selected_faces)
        } else if self.selected_plane {
            "Kontext: Ebene gewaehlt -> Neue Skizze".to_string()
        } else if !self.has_solid && self.has_sketch {
            "Kontext: Skizze bereit -> Austragen / Rotation".to_string()
        } else if !self.has_solid {
            "Kontext: Leeres Teil -> Neue Skizze erstellen".to_string()
        } else {
            "Kontext: 3D-Bauteil bereit".to_string()
        }
    }
}

/// Renders a CommandManager vector-icon button with optional CAD-Blue context highlight and disabled tooltip.
fn draw_context_cmd_button(
    ui: &mut egui::Ui,
    icon: CadIcon,
    label: &str,
    enabled: bool,
    highlighted: bool,
    disabled_tip: &str,
    highlight_tip: Option<&str>,
) -> egui::Response {
    let mut resp = draw_icon_button(ui, icon, label, false, highlighted, enabled);
    if !enabled {
        if !disabled_tip.is_empty() {
            resp = resp.on_hover_text(disabled_tip);
        }
    } else if highlighted {
        if let Some(tip) = highlight_tip {
            resp = resp.on_hover_text(tip);
        }
    }
    resp
}

pub enum RibbonAction {
    None,
    StartFeatureCmd(PendingFeatureType),
    NewSketchSmart,
    CancelSketchPlaneSelection,
    NewSketchOnPlane(BasePlane),
    NewSketchOnSelectedRefPlane,
    NewSketchOnFace,
    EditSelectedSketchPlane,
    SelectSketchTool(SketchTool),
    ToggleSketchConstruction,
    FinishActiveSketch,
    FinishSketchAndFeature(PendingFeatureType),
    CancelActiveSketch,
    NewEmptyPart,
    LoadSampleFlange,
    OpenHcad,
    SaveHcad,
    SaveAsHcad,
    OpenProjectPackage,
    SaveProjectPackage,
    ImportStep,
    ExportStep,
    ExportStl,
    ExportIges,
    ExportBrep,
    ExportObj,
    ExportGltf,
    Export3mf,
    ExportStepAp242,
    ExportFlatPatternDxf,
    ExportFlatPatternSvg,
    RestoreAutosave,
    QuitApp,
    ClearSelection,
    SetStandardView(StandardView),
    FitView,
    ToggleProjection,
    SetDisplayMode(DisplayMode),
    ToggleMeshWireframe,
    SetMeshQuality(MeshQualityPreset),
    MaterialChanged,
    OpenViewPopup,
    ToggleMeasure,
    ToggleMassModal,
    ToggleProfilerModal,
    ToggleFeatureWorksModal,
    OpenVisualDiff,
    ToggleLibraryModal,
    OpenParameters,
    SaveNewConfiguration,
    ActivateConfiguration(String),
    ExportConfigCsv,
    ImportConfigCsv,
    OpenShortcutsDialog,
    OpenCommandPalette,
    SetThemeMode(ThemeMode),
    OpenAboutDialog,
    Undo,
    UndoSteps(usize),
    Redo,
    Rebuild,
}

#[allow(clippy::too_many_arguments)]
pub fn draw_command_ribbon(
    ctx: &egui::Context,
    ctrl: &mut DocumentController,
    ribbon_tab: &mut RibbonTab,
    center_mode: &mut CenterMode,
    panels: &mut PanelVisibility,
    camera: &OrbitCamera,
    display_mode: &mut DisplayMode,
    show_mesh_wireframe: &mut bool,
    show_planes: &mut bool,
    show_plane_labels: &mut bool,
    show_grid: &mut bool,
    active_sketch_id: Option<FeatureId>,
    active_sketch_tool: SketchTool,
    pending_sketch_tool: Option<SketchTool>,
    selected_feature: Option<FeatureId>,
    awaiting_sketch_plane: bool,
    selected_plane: Option<PlaneTarget>,
    tool: ViewportTool,
    selection: &mut SelectionEngine,
    section: &mut SectionViewManager,
    sketch_can_undo: bool,
    sketch_can_redo: bool,
) -> RibbonAction {
    let mut action = RibbonAction::None;
    let in_sketch_mode = *center_mode == CenterMode::Sketch2D;
    let can_undo_now = if in_sketch_mode {
        sketch_can_undo
    } else {
        ctrl.undo.can_undo() || ctrl.has_modified_transaction()
    };
    let can_redo_now = if in_sketch_mode {
        sketch_can_redo
    } else {
        ctrl.undo.can_redo()
    };
    let selected_sketch_id = active_sketch_id.or_else(|| {
        selected_feature.filter(|fid| {
            ctrl.doc
                .feature(*fid)
                .map(|f| {
                    matches!(
                        f.kind,
                        FeatureKind::Sketch { .. } | FeatureKind::SketchOnFace { .. }
                    )
                })
                .unwrap_or(false)
        })
    });
    let ctx_info = RibbonContext::from_document_state(
        ctrl,
        *center_mode,
        active_sketch_id,
        selected_plane,
        selection,
        false,
    );

    // -------------------------------------------------------------------------
    // ZONE 1A: Sleek Top Hainbuch CAD Menu Bar
    // Datei | Bearbeiten | Ansicht | Einfuegen | Extras | Fenster | Hilfe
    // -------------------------------------------------------------------------
    let tk = active_theme_tokens();
    let menubar_frame = Frame::NONE
        .fill(tk.menubar_bg)
        .stroke(Stroke::new(1.0_f32, tk.border))
        .inner_margin(Margin::symmetric(8, 2));

    egui::TopBottomPanel::top("sw_menu_bar_v4")
        .exact_height(29.0)
        .frame(menubar_frame)
        .show(ctx, |ui| {
            egui::menu::bar(ui, |ui| {
                crate::ui::icons::draw_hainbuch_brand_icon(ui, 19.0);
                ui.add_space(3.0);
                ui.label(
                    RichText::new(format!("HAINBUCH CAD {}", env!("CARGO_PKG_VERSION")))
                        .strong()
                        .size(12.5)
                        .color(HAINBUCH_RED),
                );
                ui.separator();

                // 1. Datei / File
                let lang = panels.ui_lang;
                ui.menu_button(tr(lang, "Datei", "File"), |ui| {
                    if ui.button("Neu (Leeres Teil mit Ebenen)").clicked() {
                        action = RibbonAction::NewEmptyPart;
                        ui.close_menu();
                    }
                    if ui.button("Neu aus Vorlage: HAINBUCH Spannflansch").clicked() {
                        action = RibbonAction::LoadSampleFlange;
                        ui.close_menu();
                    }
                    ui.separator();
                    if ui.button("Oeffnen (.hcad)...").clicked() {
                        action = RibbonAction::OpenHcad;
                        ui.close_menu();
                    }
                    if ui.button("Speichern (.hcad)   Ctrl+S").clicked() {
                        action = RibbonAction::SaveHcad;
                        ui.close_menu();
                    }
                    if ui.button("Speichern unter...").clicked() {
                        action = RibbonAction::SaveAsHcad;
                        ui.close_menu();
                    }
                    ui.separator();
                    if ui
                        .button(RichText::new("Projektpaket (.hcproj) oeffnen...").color(CAD_BLUE))
                        .clicked()
                    {
                        action = RibbonAction::OpenProjectPackage;
                        ui.close_menu();
                    }
                    if ui
                        .button(
                            RichText::new("Projektpaket (.hcproj) speichern...").color(CAD_BLUE),
                        )
                        .clicked()
                    {
                        action = RibbonAction::SaveProjectPackage;
                        ui.close_menu();
                    }
                    ui.separator();
                    if ui.button("CAD importieren (STEP/IGES/BREP/STL)...").clicked() {
                        action = RibbonAction::ImportStep;
                        ui.close_menu();
                    }
                    ui.menu_button("Exportieren", |ui| {
                        if ui
                            .add_enabled(ctrl.solid.is_some(), egui::Button::new("STEP AP214 (.step)..."))
                            .clicked()
                        {
                            action = RibbonAction::ExportStep;
                            ui.close_menu();
                        }
                        if ui
                            .add_enabled(ctrl.solid.is_some(), egui::Button::new("IGES (.igs)..."))
                            .clicked()
                        {
                            action = RibbonAction::ExportIges;
                            ui.close_menu();
                        }
                        if ui
                            .add_enabled(ctrl.solid.is_some(), egui::Button::new("STL Mesh (.stl)..."))
                            .clicked()
                        {
                            action = RibbonAction::ExportStl;
                            ui.close_menu();
                        }
                        if ui
                            .add_enabled(ctrl.solid.is_some(), egui::Button::new("BREP (.brep)..."))
                            .clicked()
                        {
                            action = RibbonAction::ExportBrep;
                            ui.close_menu();
                        }
                        if ui
                            .add_enabled(ctrl.solid.is_some(), egui::Button::new("OBJ Mesh (.obj)..."))
                            .clicked()
                        {
                            action = RibbonAction::ExportObj;
                            ui.close_menu();
                        }
                        if ui
                            .add_enabled(ctrl.solid.is_some(), egui::Button::new("glTF 2.0 (.gltf)..."))
                            .clicked()
                        {
                            action = RibbonAction::ExportGltf;
                            ui.close_menu();
                        }
                        if ui
                            .add_enabled(ctrl.solid.is_some(), egui::Button::new("3MF 3D-Druck (.3mf)..."))
                            .clicked()
                        {
                            action = RibbonAction::Export3mf;
                            ui.close_menu();
                        }
                        if ui
                            .add_enabled(ctrl.solid.is_some(), egui::Button::new("STEP AP242 + PMI (.step)..."))
                            .clicked()
                        {
                            action = RibbonAction::ExportStepAp242;
                            ui.close_menu();
                        }
                    });
                    ui.separator();
                    if ui.button("Autosave wiederherstellen").clicked() {
                        action = RibbonAction::RestoreAutosave;
                        ui.close_menu();
                    }
                    ui.separator();
                    if ui
                        .button(RichText::new("Beenden").color(HAINBUCH_RED))
                        .clicked()
                    {
                        action = RibbonAction::QuitApp;
                        ui.close_menu();
                    }
                });

                // 2. Bearbeiten / Edit
                ui.menu_button(tr(lang, "Bearbeiten", "Edit"), |ui| {
                    if ui
                        .add_enabled(
                            can_undo_now,
                            egui::Button::new("Rueckgaengig   Ctrl+Z"),
                        )
                        .clicked()
                    {
                        action = RibbonAction::Undo;
                        ui.close_menu();
                    }
                    if ui
                        .add_enabled(
                            can_redo_now,
                            egui::Button::new("Wiederholen   Ctrl+Y"),
                        )
                        .clicked()
                    {
                        action = RibbonAction::Redo;
                        ui.close_menu();
                    }
                    ui.menu_button(
                        format!("Undo-Verlauf ({})", ctrl.undo_labels.len()),
                        |ui| {
                            if ctrl.undo_labels.is_empty() {
                                ui.label(
                                    RichText::new("(Keine gespeicherten Schritte)")
                                        .small()
                                        .color(CAD_MUTED),
                                );
                            } else {
                                for (rev_idx, lbl) in ctrl.undo_labels.iter().rev().take(15).enumerate() {
                                    let steps = rev_idx + 1;
                                    if ui
                                        .button(format!("-{steps}: {lbl}"))
                                        .clicked()
                                    {
                                        action = RibbonAction::UndoSteps(steps);
                                        ui.close_menu();
                                    }
                                }
                            }
                        },
                    );
                    ui.separator();
                    if ui.button("Neu aufbauen   Ctrl+B").clicked() {
                        action = RibbonAction::Rebuild;
                        ui.close_menu();
                    }
                    if ui.button("Auswahl aufheben   Esc").clicked() {
                        action = RibbonAction::ClearSelection;
                        ui.close_menu();
                    }
                });

                // 3. Ansicht / View
                ui.menu_button(tr(lang, "Ansicht", "View"), |ui| {
                    ui.menu_button("Standardansichten", |ui| {
                        for (lbl, view) in [
                            ("Vorne (1)", StandardView::Front),
                            ("Hinten (2)", StandardView::Back),
                            ("Oben (3)", StandardView::Top),
                            ("Unten (4)", StandardView::Bottom),
                            ("Rechts (5)", StandardView::Right),
                            ("Links (6)", StandardView::Left),
                            ("Isometrisch (7)", StandardView::Isometric),
                        ] {
                            if ui.button(lbl).clicked() {
                                action = RibbonAction::SetStandardView(view);
                                ui.close_menu();
                            }
                        }
                    });
                    if ui.button("Auf Modell einpassen   F").clicked() {
                        action = RibbonAction::FitView;
                        ui.close_menu();
                    }
                    if ui.button("Ausrichtung & Ansichten...   Leertaste").clicked() {
                        action = RibbonAction::OpenViewPopup;
                        ui.close_menu();
                    }
                    ui.separator();
                    let proj_lbl = match camera.projection {
                        ProjectionMode::Perspective => "Projektion: Perspektive -> Orthografisch (O)",
                        ProjectionMode::Orthographic => "Projektion: Orthografisch -> Perspektive (O)",
                    };
                    if ui.button(proj_lbl).clicked() {
                        action = RibbonAction::ToggleProjection;
                        ui.close_menu();
                    }
                    ui.checkbox(&mut section.enabled, "Schnittansicht (OCCT)");
                    ui.separator();
                    ui.label(RichText::new("Darstellungsart:").small().color(CAD_MUTED));
                    for (mode, lbl) in [
                        (DisplayMode::ShadedWithEdges, "Schattiert mit Kanten"),
                        (DisplayMode::Shaded, "Schattiert (ohne Kanten)"),
                        (DisplayMode::Wireframe, "Drahtgitter"),
                        (DisplayMode::Transparent, "Transparent"),
                        (DisplayMode::ZebraStripes, "Zebrastreifen (G1/G2)"),
                        (DisplayMode::CurvatureAnalysis, "Kruemmungsanalyse"),
                    ] {
                        if ui.selectable_label(*display_mode == mode, lbl).clicked() {
                            action = RibbonAction::SetDisplayMode(mode);
                            ui.close_menu();
                        }
                    }
                    ui.separator();
                    ui.checkbox(show_planes, "Ebenen ein/aus");
                    ui.checkbox(show_plane_labels, "Ebenen-Beschriftungen");
                    ui.checkbox(show_grid, "Bodenraster ein/aus");
                    ui.checkbox(&mut panels.show_3d_pmi, "3D PMI / MBD Annotationen");
                    ui.separator();
                    let mut unified = panels.unified_left_tabs;
                    if ui
                        .checkbox(&mut unified, "Linke 4-Tab-Leiste (Hainbuch CAD Kompakt)")
                        .changed()
                    {
                        panels.toggle_unified_left_tabs();
                    }
                    ui.checkbox(
                        &mut panels.show_task_pane,
                        "Task Pane (Bibliothek / Dateien / Optik)",
                    );
                    ui.checkbox(
                        &mut panels.mouse_gestures_enabled,
                        "Mausgesten (Rechtsklick-Rad)",
                    );
                });

                // 4. Einfuegen / Insert
                ui.menu_button(tr(lang, "Einfuegen", "Insert"), |ui| {
                    if ui
                        .button(RichText::new("Skizze (Neue Skizze)").strong().color(HAINBUCH_RED))
                        .clicked()
                    {
                        action = RibbonAction::NewSketchSmart;
                        ui.close_menu();
                    }
                    if ui
                        .button(RichText::new("3D-Skizze (Helix / B-Spline / Linienzug)").color(CAD_BLUE))
                        .clicked()
                    {
                        *center_mode = CenterMode::Viewport3D;
                        action = RibbonAction::StartFeatureCmd(PendingFeatureType::Sketch3D);
                        ui.close_menu();
                    }
                    ui.menu_button("Skizze auf Ebene", |ui| {
                        for plane in BasePlane::ALL_SIX {
                            if ui.button(plane.label()).clicked() {
                                action = RibbonAction::NewSketchOnPlane(plane);
                                ui.close_menu();
                            }
                        }
                        ui.separator();
                        if ui.button("Auf gewaehlter Ref-Ebene").clicked() {
                            action = RibbonAction::NewSketchOnSelectedRefPlane;
                            ui.close_menu();
                        }
                        if ui.button("Auf 3D-Planflaeche").clicked() {
                            action = RibbonAction::NewSketchOnFace;
                            ui.close_menu();
                        }
                    });
                    ui.separator();
                    ui.menu_button("Features", |ui| {
                        for (lbl, cmd) in [
                            ("Austragen (Boss)", PendingFeatureType::ExtrudeBoss),
                            ("Schnitt (Cut)", PendingFeatureType::ExtrudeCut),
                            ("Rotation (Revolve)", PendingFeatureType::RevolveBoss),
                            ("Rotationsschnitt", PendingFeatureType::RevolveCut),
                            ("Bohrung (ISO-Assistent)", PendingFeatureType::HoleWizard),
                            ("Gewinde (ISO / DIN)", PendingFeatureType::Thread),
                            ("Raendeln (DIN 82)", PendingFeatureType::Knurl),
                            ("Einstich / Freistich", PendingFeatureType::Groove),
                            ("Verrundung (Fillet)", PendingFeatureType::Fillet),
                            ("Fase (Chamfer)", PendingFeatureType::Chamfer),
                            ("Asymmetrische Fase", PendingFeatureType::AsymmetricChamfer),
                            ("Wandung (Shell)", PendingFeatureType::Shell),
                            ("Rippe (Rib)", PendingFeatureType::Rib),
                            ("Loft (Ausformung)", PendingFeatureType::LoftConic),
                            ("Sweep (Profil-Sweep)", PendingFeatureType::SweepProfile),
                            ("Rohr-Sweep (3D-Leitkurve)", PendingFeatureType::SweepPipe),
                            ("Spiegeln (Koerper)", PendingFeatureType::MirrorBody),
                            ("Formschraege (Draft)", PendingFeatureType::Draft),
                            ("Boolesche Operation", PendingFeatureType::BooleanCombine),
                            ("Basis-Blech (DIN 6935)", PendingFeatureType::SheetMetal),
                            ("3D-Gravur / Praegen", PendingFeatureType::TextEngrave),
                            ("Flaeche aufdicken", PendingFeatureType::ThickenSurface),
                            ("Flaeche fuellen (3D-Patch)", PendingFeatureType::FillPatch),
                            ("Flaechen zusammenfuegen (Knit)", PendingFeatureType::SurfaceKnit),
                            ("Regelflaeche (Ruled Surface)", PendingFeatureType::RuledSurface),
                            ("Flaeche trimmen (Trim)", PendingFeatureType::SurfaceTrim),
                            ("Flaeche verlaengern (Extend)", PendingFeatureType::SurfaceExtend),
                            ("G2-Grenzflicken (Boundary Patch)", PendingFeatureType::BoundaryPatchG2),
                            ("Leitkurven-Loft (Guide Loft)", PendingFeatureType::GuideLoft),
                            ("Kurvenmuster (Curve Pattern)", PendingFeatureType::CurveDrivenPattern),
                            ("Schweisskonstruktion (Stahlprofil)", PendingFeatureType::WeldmentFrame),
                            ("Rohrleitung (DIN 2605 Routing)", PendingFeatureType::PipeRouting),
                        ] {
                            if ui.button(lbl).clicked() {
                                *center_mode = CenterMode::Viewport3D;
                                action = RibbonAction::StartFeatureCmd(cmd);
                                ui.close_menu();
                            }
                        }
                        ui.separator();
                        ui.menu_button("Muster", |ui| {
                            if ui.button("Lochkreis-Muster").clicked() {
                                *center_mode = CenterMode::Viewport3D;
                                action = RibbonAction::StartFeatureCmd(PendingFeatureType::BoltCircle);
                                ui.close_menu();
                            }
                            if ui.button("Lineares Muster").clicked() {
                                *center_mode = CenterMode::Viewport3D;
                                action =
                                    RibbonAction::StartFeatureCmd(PendingFeatureType::LinearPattern);
                                ui.close_menu();
                            }
                            if ui.button("Kreismuster (Koerper)").clicked() {
                                *center_mode = CenterMode::Viewport3D;
                                action = RibbonAction::StartFeatureCmd(
                                    PendingFeatureType::CircularBodyPattern,
                                );
                                ui.close_menu();
                            }
                        });
                        if ui
                            .button(RichText::new("Norm-Bibliothek").color(CAD_BLUE))
                            .on_hover_text("Design Library: DIN/ISO Norm-Bausteine einfuegen")
                            .clicked()
                        {
                            action = RibbonAction::ToggleLibraryModal;
                        }
                    });
                    ui.menu_button("Referenzgeometrie", |ui| {
                        if ui.button("Ebene (Ref-Ebene)").clicked() {
                            *center_mode = CenterMode::Viewport3D;
                            action = RibbonAction::StartFeatureCmd(PendingFeatureType::RefPlane);
                            ui.close_menu();
                        }
                        if ui.button("Achse (Ref-Achse)").clicked() {
                            *center_mode = CenterMode::Viewport3D;
                            action = RibbonAction::StartFeatureCmd(PendingFeatureType::RefAxis);
                            ui.close_menu();
                        }
                        if ui.button("Punkt (Ref-Punkt)").clicked() {
                            *center_mode = CenterMode::Viewport3D;
                            action = RibbonAction::StartFeatureCmd(PendingFeatureType::RefPoint);
                            ui.close_menu();
                        }
                    });
                    ui.menu_button("Direktbearbeitung", |ui| {
                        for (lbl, cmd) in [
                            ("Flaeche verschieben...", PendingFeatureType::MoveFace),
                            ("Flaeche loeschen...", PendingFeatureType::DeleteFace),
                            ("Flaeche teilen...", PendingFeatureType::SplitFace),
                            ("Geometrie heilen (Deep Heal)...", PendingFeatureType::DeepHeal),
                        ] {
                            if ui
                                .add_enabled(ctx_info.has_solid, egui::Button::new(lbl))
                                .clicked()
                            {
                                *center_mode = CenterMode::Viewport3D;
                                action = RibbonAction::StartFeatureCmd(cmd);
                                ui.close_menu();
                            }
                        }
                    });
                    ui.separator();
                    if ui
                        .button(
                            RichText::new("Design Library (Norm-Bausteine)...")
                                .strong()
                                .color(CAD_BLUE),
                        )
                        .clicked()
                    {
                        action = RibbonAction::ToggleLibraryModal;
                        ui.close_menu();
                    }
                });

                // 5. Extras / Tools
                ui.menu_button(tr(lang, "Extras", "Tools"), |ui| {
                    let measuring = tool == ViewportTool::Measure;
                    if ui.selectable_label(measuring, "Messen (MMGS)").clicked() {
                        action = RibbonAction::ToggleMeasure;
                        ui.close_menu();
                    }
                    if ui.button("Masseneigenschaften...").clicked() {
                        action = RibbonAction::ToggleMassModal;
                        ui.close_menu();
                    }
                    if ui.button("Leistungsbewertung (Profiler)...").clicked() {
                        action = RibbonAction::ToggleProfilerModal;
                        ui.close_menu();
                    }
                    if ui.button("Geometriepruefung & Feature-Erkennung...").clicked() {
                        action = RibbonAction::ToggleFeatureWorksModal;
                        ui.close_menu();
                    }
                    ui.separator();
                    if ui.button("Globale Parameter & Gleichungen").clicked() {
                        action = RibbonAction::OpenParameters;
                        ui.close_menu();
                    }
                    ui.menu_button("Konfigurationen", |ui| {
                        let cfg_names: Vec<String> = ctrl
                            .doc
                            .configurations
                            .iter()
                            .map(|c| c.name.clone())
                            .collect();
                        if cfg_names.is_empty() {
                            ui.label(
                                RichText::new("(Keine gespeicherten Konfigurationen)")
                                    .small()
                                    .color(CAD_MUTED),
                            );
                        } else {
                            for name in cfg_names {
                                let is_cur = ctrl.doc.active_configuration.as_deref() == Some(&name);
                                if ui.selectable_label(is_cur, &name).clicked() {
                                    action = RibbonAction::ActivateConfiguration(name);
                                    ui.close_menu();
                                }
                            }
                        }
                        ui.separator();
                        if ui.button("+ Aktuellen Stand als Konfiguration speichern").clicked() {
                            action = RibbonAction::SaveNewConfiguration;
                            ui.close_menu();
                        }
                        if ui.button("CSV exportieren (Konfigurationstabelle)...").clicked() {
                            action = RibbonAction::ExportConfigCsv;
                            ui.close_menu();
                        }
                        if ui.button("CSV importieren (Konfigurationstabelle)...").clicked() {
                            action = RibbonAction::ImportConfigCsv;
                            ui.close_menu();
                        }
                    });
                });

                // 6. Fenster / Window
                ui.menu_button(tr(lang, "Fenster", "Window"), |ui| {
                    let mut unified = panels.unified_left_tabs;
                    if ui
                        .checkbox(&mut unified, "Linke 4-Tab-Leiste (Hainbuch CAD Kompakt)")
                        .on_hover_text(
                            "Vereint Modellbaum, Eigenschaften, Konfigurationen und Toleranzen links",
                        )
                        .changed()
                    {
                        panels.toggle_unified_left_tabs();
                    }
                    ui.checkbox(
                        &mut panels.show_task_pane,
                        "Task Pane (Bibliothek / Dateien / Optik)",
                    );
                    ui.checkbox(
                        &mut panels.mouse_gestures_enabled,
                        "Mausgesten (Rechtsklick-Rad)",
                    );
                    ui.separator();
                    let mut show_fm = panels.show_feature_manager;
                    if ui.checkbox(&mut show_fm, "FeatureManager (links)").changed() {
                        panels.toggle_feature_manager();
                    }
                    let mut show_pm = panels.show_property_manager;
                    if ui.checkbox(&mut show_pm, "PropertyManager (rechts)").changed() {
                        panels.toggle_property_manager();
                    }
                    ui.separator();
                    if ui.button("Alle Panels einblenden").clicked() {
                        panels.show_all();
                        ui.close_menu();
                    }
                });

                // 7. Hilfe / Help
                ui.menu_button(tr(lang, "Hilfe", "Help"), |ui| {
                    if ui.button("Befehlspalette oeffnen (Ctrl+K)...").clicked() {
                        action = RibbonAction::OpenCommandPalette;
                        ui.close_menu();
                    }
                    if ui.button("Tastenkuerzel & Maussteuerung...").clicked() {
                        action = RibbonAction::OpenShortcutsDialog;
                        ui.close_menu();
                    }
                    if ui.button("Ueber Hainbuch CAD...").clicked() {
                        action = RibbonAction::OpenAboutDialog;
                        ui.close_menu();
                    }
                });

                // Compact Ctrl+K Command Palette & Theme Mode controls
                ui.separator();
                if ui
                    .add(
                        egui::Button::new(
                            RichText::new(tr(lang, "Suche (Ctrl+K)", "Search (Ctrl+K)"))
                                .small()
                                .color(tk.text_secondary),
                        )
                        .fill(tk.surface_bg)
                        .stroke(Stroke::new(1.0_f32, tk.border))
                        .corner_radius(CornerRadius::same(4)),
                    )
                    .on_hover_text(tr(
                        lang,
                        "Globale Befehlspalette mit Fuzzy-Suche oeffnen (Ctrl+K)",
                        "Open global Command Palette with fuzzy search (Ctrl+K)",
                    ))
                    .clicked()
                {
                    action = RibbonAction::OpenCommandPalette;
                }
                let theme_lbl = match lang {
                    crate::ui::UiLanguage::De => format!("Theme: {}", panels.theme_mode.label_de()),
                    crate::ui::UiLanguage::En => format!("Theme: {}", panels.theme_mode.label_en()),
                };
                if ui
                    .small_button(theme_lbl)
                    .on_hover_text(tr(
                        lang,
                        "Designmodus umschalten: Hell / Dunkel / Hoher Kontrast",
                        "Cycle theme: Light / Dark / High Contrast",
                    ))
                    .clicked()
                {
                    action = RibbonAction::SetThemeMode(panels.theme_mode.next());
                }

                // Right-aligned Quick Access Toolbar (Hainbuch CAD standard: Neu aufbauen / Wiederholen / Rueckgaengig + Part Title)
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if draw_icon_button(ui, CadIcon::Rebuild, "Neu aufbauen", false, false, true)
                        .on_hover_text("Bauteil neu aufbauen (Ctrl+B)")
                        .clicked()
                    {
                        action = RibbonAction::Rebuild;
                    }
                    if draw_icon_button(
                        ui,
                        CadIcon::Redo,
                        "Wiederholen",
                        false,
                        false,
                        can_redo_now,
                    )
                    .on_hover_text("Wiederholen (Ctrl+Y)")
                    .clicked()
                    {
                        action = RibbonAction::Redo;
                    }
                    if draw_icon_button(
                        ui,
                        CadIcon::Undo,
                        "Rueckgaengig",
                        false,
                        false,
                        can_undo_now,
                    )
                    .on_hover_text("Rueckgaengig (Ctrl+Z)")
                    .clicked()
                    {
                        action = RibbonAction::Undo;
                    }
                    if !ctrl.undo_labels.is_empty() {
                        ui.menu_button(
                            RichText::new(format!("Verlauf ({})", ctrl.undo_labels.len()))
                                .small()
                                .color(CAD_BLUE),
                            |ui| {
                                ui.label(
                                    RichText::new("Visueller Undo-Verlauf (Klick springt N Schritte zurueck):")
                                        .small()
                                        .strong(),
                                );
                                ui.separator();
                                for (rev_idx, lbl) in ctrl.undo_labels.iter().rev().take(15).enumerate() {
                                    let steps = rev_idx + 1;
                                    if ui.button(format!("-{steps}: {lbl}")).clicked() {
                                        action = RibbonAction::UndoSteps(steps);
                                        ui.close_menu();
                                    }
                                }
                            },
                        );
                    }
                    ui.separator();
                    let dirty_mark = if ctrl.dirty { " *" } else { "" };
                    ui.label(
                        RichText::new(format!("{}{dirty_mark}", ctrl.doc.name))
                            .small()
                            .strong()
                            .color(CAD_NAVY),
                    );
                });
            });
        });

    // -------------------------------------------------------------------------
    // ZONE 1B: Hainbuch CAD CommandManager Tabs & Grouped Toolbar
    // Tabs: Features | Skizze | Auswerten | Ansicht | Baugruppe | Zeichnung | Engineering
    // -------------------------------------------------------------------------
    let ribbon_frame = Frame::NONE
        .fill(tk.ribbon_bg)
        .stroke(Stroke::new(1.0_f32, tk.border))
        .inner_margin(Margin::symmetric(8, 4));

    egui::TopBottomPanel::top("command_manager_v4")
        .exact_height(72.0)
        .frame(ribbon_frame)
        .show(ctx, |ui| {
            // Tab strip row
            let lang = panels.ui_lang;
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 3.0;
                for (tab, label, target_mode) in [
                    (RibbonTab::Features, tr(lang, "Features", "Features"), Some(CenterMode::Viewport3D)),
                    (RibbonTab::Sketch, tr(lang, "Skizze", "Sketch"), None),
                    (RibbonTab::SheetMetal, tr(lang, "Blech", "Sheet Metal"), Some(CenterMode::Viewport3D)),
                    (RibbonTab::Evaluate, tr(lang, "Auswerten", "Evaluate"), Some(CenterMode::Viewport3D)),
                    (RibbonTab::View, tr(lang, "Ansicht", "View"), Some(CenterMode::Viewport3D)),
                    (RibbonTab::Assembly, tr(lang, "Baugruppe", "Assembly"), Some(CenterMode::Assembly)),
                    (RibbonTab::Drawing, tr(lang, "Zeichnung", "Drawing"), Some(CenterMode::Drawing)),
                    (RibbonTab::Engineering, tr(lang, "Engineering", "Engineering"), None),
                ] {
                    let is_active = *ribbon_tab == tab;
                    let text = if is_active {
                        RichText::new(label)
                            .strong()
                            .size(12.0)
                            .color(tk.accent_primary)
                    } else {
                        RichText::new(label).size(12.0).color(tk.text_primary)
                    };
                    let btn = egui::Button::new(text)
                        .fill(if is_active {
                            tk.tab_active_bg
                        } else {
                            Color32::TRANSPARENT
                        })
                        .stroke(if is_active {
                            Stroke::new(1.0_f32, tk.border)
                        } else {
                            Stroke::NONE
                        })
                        .corner_radius(CornerRadius::same(3));
                    let resp = ui.add(btn);
                    if is_active {
                        // Crisp Hainbuch CAD Red active tab bottom accent line
                        let r = resp.rect;
                        ui.painter().line_segment(
                            [
                                egui::pos2(r.left() + 2.0, r.bottom() - 1.0),
                                egui::pos2(r.right() - 2.0, r.bottom() - 1.0),
                            ],
                            Stroke::new(2.0_f32, HAINBUCH_RED),
                        );
                    }
                    if resp.clicked() {
                        *ribbon_tab = tab;
                        match tab {
                            RibbonTab::Sketch => {
                                *center_mode = if active_sketch_id.is_some() {
                                    CenterMode::Sketch2D
                                } else {
                                    CenterMode::Viewport3D
                                };
                            }
                            RibbonTab::Engineering => {
                                if !matches!(
                                    *center_mode,
                                    CenterMode::Parameters
                                        | CenterMode::Fem
                                        | CenterMode::Metrology
                                        | CenterMode::CalculixLab
                                        | CenterMode::OpenFoamLab
                                        | CenterMode::Optimize
                                        | CenterMode::Cam
                                ) {
                                    *center_mode = CenterMode::Fem;
                                }
                            }
                            _ => {
                                if let Some(m) = target_mode {
                                    *center_mode = m;
                                }
                            }
                        }
                    }
                }

                // Right-aligned compact Hainbuch CAD context hint pill
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let summary = ctx_info.context_summary();
                    let is_actionable = ctx_info.highlight_fillet_chamfer()
                        || ctx_info.highlight_thread_knurl()
                        || ctx_info.highlight_sketch_on_face()
                        || ctx_info.in_sketch
                        || ctx_info.selected_plane;
                    let (pill_bg, pill_stroke, pill_fg) = if is_actionable {
                        (
                            Color32::from_rgb(232, 240, 254),
                            Stroke::new(1.0_f32, CAD_BLUE),
                            CAD_BLUE,
                        )
                    } else {
                        (
                            Color32::from_rgb(240, 242, 246),
                            Stroke::new(1.0_f32, SW_BORDER),
                            CAD_MUTED,
                        )
                    };
                    Frame::NONE
                        .fill(pill_bg)
                        .stroke(pill_stroke)
                        .corner_radius(CornerRadius::same(10))
                        .inner_margin(Margin::symmetric(8, 1))
                        .show(ui, |ui| {
                            ui.label(RichText::new(summary).size(10.5).strong().color(pill_fg));
                        });
                });
            });

            ui.add_space(2.0);
            ui.separator();

            // Active CommandManager command row with crisp group separators
            egui::ScrollArea::horizontal()
                .id_salt("ribbon_cmd_row_scroll")
                .auto_shrink([false, true])
                .scroll_bar_visibility(egui::scroll_area::ScrollBarVisibility::VisibleWhenNeeded)
                .show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 5.0;
                match *ribbon_tab {
                    RibbonTab::Features => {
                        let no_solid_tip =
                            "Benoetigt zuerst einen 3D-Volumenkoerper (Skizze -> Austragen)";
                        // Group 1: Base / Cut / Revolve
                        ui.label(RichText::new("Basis:").small().color(CAD_MUTED));
                        let hl_extrude = !ctx_info.has_solid && ctx_info.can_extrude();
                        if draw_context_cmd_button(
                            ui,
                            CadIcon::ExtrudeBoss,
                            "Austragen",
                            true,
                            hl_extrude,
                            "",
                            Some("Aktive Skizze als 3D-Volumenkoerper austragen"),
                        )
                        .clicked()
                        {
                            *center_mode = CenterMode::Viewport3D;
                            action = RibbonAction::StartFeatureCmd(PendingFeatureType::ExtrudeBoss);
                        }
                        if draw_context_cmd_button(
                            ui,
                            CadIcon::ExtrudeCut,
                            "Schnitt",
                            ctx_info.has_solid,
                            false,
                            no_solid_tip,
                            None,
                        )
                        .clicked()
                        {
                            *center_mode = CenterMode::Viewport3D;
                            action = RibbonAction::StartFeatureCmd(PendingFeatureType::ExtrudeCut);
                        }
                        if draw_context_cmd_button(
                            ui,
                            CadIcon::RevolveBoss,
                            "Rotation",
                            true,
                            hl_extrude,
                            "",
                            Some("Aktive Skizze als Rotationskoerper erzeugen"),
                        )
                        .clicked()
                        {
                            *center_mode = CenterMode::Viewport3D;
                            action = RibbonAction::StartFeatureCmd(PendingFeatureType::RevolveBoss);
                        }
                        if draw_context_cmd_button(
                            ui,
                            CadIcon::RevolveCut,
                            "Rot.-Schnitt",
                            ctx_info.has_solid,
                            false,
                            no_solid_tip,
                            None,
                        )
                        .clicked()
                        {
                            *center_mode = CenterMode::Viewport3D;
                            action = RibbonAction::StartFeatureCmd(PendingFeatureType::RevolveCut);
                        }
                        ui.separator();

                        // Group 2: Dress-up & Engineering features (context-aware!)
                        ui.label(RichText::new("Detail:").small().color(CAD_MUTED));
                        if draw_context_cmd_button(
                            ui,
                            CadIcon::HoleWizard,
                            "Bohrung",
                            ctx_info.has_solid,
                            ctx_info.highlight_sketch_on_face(),
                            no_solid_tip,
                            Some("Planare Flaeche gewaehlt -> ISO-Bohrung direkt setzen"),
                        )
                        .clicked()
                        {
                            *center_mode = CenterMode::Viewport3D;
                            action = RibbonAction::StartFeatureCmd(PendingFeatureType::HoleWizard);
                        }
                        if draw_context_cmd_button(
                            ui,
                            CadIcon::Thread,
                            "Gewinde",
                            ctx_info.has_solid,
                            ctx_info.highlight_thread_knurl(),
                            no_solid_tip,
                            Some("Zylindrische Flaeche gewaehlt -> ISO/DIN Gewinde anbringen"),
                        )
                        .clicked()
                        {
                            *center_mode = CenterMode::Viewport3D;
                            action = RibbonAction::StartFeatureCmd(PendingFeatureType::Thread);
                        }
                        if draw_context_cmd_button(
                            ui,
                            CadIcon::Fillet,
                            "Verrundung",
                            ctx_info.can_fillet_chamfer(),
                            ctx_info.highlight_fillet_chamfer(),
                            no_solid_tip,
                            Some("Kante(n) gewaehlt -> Verrundung (Fillet) anwenden"),
                        )
                        .clicked()
                        {
                            *center_mode = CenterMode::Viewport3D;
                            action = RibbonAction::StartFeatureCmd(PendingFeatureType::Fillet);
                        }
                        if draw_context_cmd_button(
                            ui,
                            CadIcon::Chamfer,
                            "Fase",
                            ctx_info.can_fillet_chamfer(),
                            ctx_info.highlight_fillet_chamfer(),
                            no_solid_tip,
                            Some("Kante(n) gewaehlt -> Fase (Chamfer) anwenden"),
                        )
                        .clicked()
                        {
                            *center_mode = CenterMode::Viewport3D;
                            action = RibbonAction::StartFeatureCmd(PendingFeatureType::Chamfer);
                        }
                        if draw_context_cmd_button(
                            ui,
                            CadIcon::Shell,
                            "Wandung",
                            ctx_info.has_solid,
                            false,
                            no_solid_tip,
                            None,
                        )
                        .clicked()
                        {
                            *center_mode = CenterMode::Viewport3D;
                            action = RibbonAction::StartFeatureCmd(PendingFeatureType::Shell);
                        }
                        if draw_context_cmd_button(
                            ui,
                            CadIcon::ExtrudeBoss,
                            "Rippe",
                            ctx_info.has_solid,
                            false,
                            no_solid_tip,
                            None,
                        )
                        .clicked()
                        {
                            *center_mode = CenterMode::Viewport3D;
                            action = RibbonAction::StartFeatureCmd(PendingFeatureType::Rib);
                        }
                        ui.separator();

                        // Group 3: Loft / Sweep / Pattern / Mirror
                        ui.label(RichText::new("Form:").small().color(CAD_MUTED));
                        for (icon, lbl, cmd, needs_solid) in [
                            (CadIcon::Loft, "Loft", PendingFeatureType::LoftConic, false),
                            (CadIcon::Sweep, "Sweep", PendingFeatureType::SweepProfile, false),
                            (CadIcon::Mirror, "Spiegeln", PendingFeatureType::MirrorBody, true),
                        ] {
                            if draw_context_cmd_button(
                                ui,
                                icon,
                                lbl,
                                !needs_solid || ctx_info.has_solid,
                                false,
                                no_solid_tip,
                                None,
                            )
                            .clicked()
                            {
                                *center_mode = CenterMode::Viewport3D;
                                action = RibbonAction::StartFeatureCmd(cmd);
                            }
                        }
                        draw_inline_icon(ui, CadIcon::CircularPattern, 14.0, None);
                        ui.menu_button("Muster", |ui| {
                            if ui
                                .add_enabled(
                                    ctx_info.has_solid,
                                    egui::Button::new("Lochkreis-Muster"),
                                )
                                .on_disabled_hover_text(no_solid_tip)
                                .clicked()
                            {
                                *center_mode = CenterMode::Viewport3D;
                                action =
                                    RibbonAction::StartFeatureCmd(PendingFeatureType::BoltCircle);
                                ui.close_menu();
                            }
                            if ui
                                .add_enabled(
                                    ctx_info.has_solid,
                                    egui::Button::new("Lineares Muster"),
                                )
                                .on_disabled_hover_text(no_solid_tip)
                                .clicked()
                            {
                                *center_mode = CenterMode::Viewport3D;
                                action = RibbonAction::StartFeatureCmd(
                                    PendingFeatureType::LinearPattern,
                                );
                                ui.close_menu();
                            }
                            if ui
                                .add_enabled(
                                    ctx_info.has_solid,
                                    egui::Button::new("Kreismuster (Koerper)"),
                                )
                                .on_disabled_hover_text(no_solid_tip)
                                .clicked()
                            {
                                *center_mode = CenterMode::Viewport3D;
                                action = RibbonAction::StartFeatureCmd(
                                    PendingFeatureType::CircularBodyPattern,
                                );
                                ui.close_menu();
                            }
                        });
                        ui.separator();

                        // Group 4: Direct Editing & Deep Heal (context-sensitive on face selection!)
                        ui.label(RichText::new("Direkt:").small().color(CAD_MUTED));
                        let hl_direct = ctx_info.highlight_direct_edit();
                        if draw_context_cmd_button(
                            ui,
                            CadIcon::MoveFace,
                            "Flaeche verschieben",
                            ctx_info.has_solid,
                            hl_direct,
                            no_solid_tip,
                            Some("Ausgewaehlte 3D-Flaeche entlang ihrer Normalen verschieben"),
                        )
                        .clicked()
                        {
                            *center_mode = CenterMode::Viewport3D;
                            action = RibbonAction::StartFeatureCmd(PendingFeatureType::MoveFace);
                        }
                        if draw_context_cmd_button(
                            ui,
                            CadIcon::DeleteFace,
                            "Flaeche loeschen",
                            ctx_info.has_solid,
                            hl_direct,
                            no_solid_tip,
                            Some("Ausgewaehlte Flaeche(n) per B-Rep Defeaturing entfernen & schliessen"),
                        )
                        .clicked()
                        {
                            *center_mode = CenterMode::Viewport3D;
                            action = RibbonAction::StartFeatureCmd(PendingFeatureType::DeleteFace);
                        }
                        if draw_context_cmd_button(
                            ui,
                            CadIcon::SplitFace,
                            "Flaeche teilen",
                            ctx_info.has_solid,
                            hl_direct,
                            no_solid_tip,
                            Some("Ausgewaehlte 3D-Flaeche entlang einer Referenzebene teilen"),
                        )
                        .clicked()
                        {
                            *center_mode = CenterMode::Viewport3D;
                            action = RibbonAction::StartFeatureCmd(PendingFeatureType::SplitFace);
                        }
                        if draw_context_cmd_button(
                            ui,
                            CadIcon::DeepHeal,
                            "Geometrie heilen",
                            ctx_info.has_solid,
                            false,
                            no_solid_tip,
                            Some("Mehrstufige B-Rep Geometrieheilung (Deep Heal)"),
                        )
                        .clicked()
                        {
                            *center_mode = CenterMode::Viewport3D;
                            action = RibbonAction::StartFeatureCmd(PendingFeatureType::DeepHeal);
                        }
                        ui.separator();

                        // Group 5: 3D Engraving & Surface Tools (Block 5)
                        ui.label(RichText::new("Gravur & Flaechen:").small().color(CAD_MUTED));
                        if draw_context_cmd_button(
                            ui,
                            CadIcon::TextEngrave,
                            "3D-Gravur",
                            ctx_info.has_solid,
                            ctx_info.highlight_sketch_on_face(),
                            no_solid_tip,
                            Some("Planare Flaeche gewaehlt -> 3D-Text gravieren oder praegen"),
                        )
                        .clicked()
                        {
                            *center_mode = CenterMode::Viewport3D;
                            action = RibbonAction::StartFeatureCmd(PendingFeatureType::TextEngrave);
                        }
                        if draw_context_cmd_button(
                            ui,
                            CadIcon::Thicken,
                            "Flaeche aufdicken",
                            ctx_info.has_solid,
                            hl_direct,
                            no_solid_tip,
                            Some("Ausgewaehlte 3D-Flaeche zu einem Volumenkoerper aufdicken"),
                        )
                        .clicked()
                        {
                            *center_mode = CenterMode::Viewport3D;
                            action =
                                RibbonAction::StartFeatureCmd(PendingFeatureType::ThickenSurface);
                        }
                        if draw_context_cmd_button(
                            ui,
                            CadIcon::FillPatch,
                            "Flaeche fuellen",
                            true,
                            false,
                            "",
                            Some("3D-Randkurve als Flaechen-Patch fuellen und aufdicken"),
                        )
                        .clicked()
                        {
                            *center_mode = CenterMode::Viewport3D;
                            action = RibbonAction::StartFeatureCmd(PendingFeatureType::FillPatch);
                        }
                        if draw_context_cmd_button(
                            ui,
                            CadIcon::DeepHeal,
                            "Knit",
                            ctx_info.has_solid,
                            false,
                            "Kein Grundkoerper",
                            Some("Flaechen mit BRepBuilderAPI_Sewing zu wasserdichtem Koerper naehen"),
                        )
                        .clicked()
                        {
                            *center_mode = CenterMode::Viewport3D;
                            action = RibbonAction::StartFeatureCmd(PendingFeatureType::SurfaceKnit);
                        }
                        if draw_context_cmd_button(
                            ui,
                            CadIcon::Loft,
                            "Regelflaeche",
                            true,
                            false,
                            "",
                            Some("Abwickelbare Regelflaeche zwischen zwei 3D-Profilen erzeugen"),
                        )
                        .clicked()
                        {
                            *center_mode = CenterMode::Viewport3D;
                            action = RibbonAction::StartFeatureCmd(PendingFeatureType::RuledSurface);
                        }
                        if draw_context_cmd_button(
                            ui,
                            CadIcon::Sweep,
                            "Stahlbau",
                            true,
                            false,
                            "",
                            Some("DIN/EN Schweisskonstruktion (IPE/HEA/SHS/RHS/L-Profil) mit Gehrung & Zuschnittliste"),
                        )
                        .clicked()
                        {
                            *center_mode = CenterMode::Viewport3D;
                            action =
                                RibbonAction::StartFeatureCmd(PendingFeatureType::WeldmentFrame);
                        }
                        if draw_context_cmd_button(
                            ui,
                            CadIcon::Sweep,
                            "Rohrleitung",
                            true,
                            false,
                            "",
                            Some("DIN 2605 / EN 10255 3D-Rohrleitungs-Routing mit Boegen & CNC-YBC-Biegeliste"),
                        )
                        .clicked()
                        {
                            *center_mode = CenterMode::Viewport3D;
                            action = RibbonAction::StartFeatureCmd(PendingFeatureType::PipeRouting);
                        }
                        ui.separator();

                        // Group 6: Reference Geometry & More
                        draw_inline_icon(ui, CadIcon::RefPlane, 14.0, None);
                        ui.menu_button("Referenz", |ui| {
                            if ui.button("Ref-Ebene").clicked() {
                                *center_mode = CenterMode::Viewport3D;
                                action = RibbonAction::StartFeatureCmd(PendingFeatureType::RefPlane);
                                ui.close_menu();
                            }
                            if ui.button("Ref-Achse").clicked() {
                                *center_mode = CenterMode::Viewport3D;
                                action = RibbonAction::StartFeatureCmd(PendingFeatureType::RefAxis);
                                ui.close_menu();
                            }
                            if ui.button("Ref-Punkt").clicked() {
                                *center_mode = CenterMode::Viewport3D;
                                action = RibbonAction::StartFeatureCmd(PendingFeatureType::RefPoint);
                                ui.close_menu();
                            }
                        });
                        let weitere_lbl = if ctx_info.has_solid && ctx_info.highlight_thread_knurl()
                        {
                            RichText::new("Weitere*").strong().color(CAD_BLUE)
                        } else {
                            RichText::new("Weitere")
                        };
                        ui.menu_button(weitere_lbl, |ui| {
                            for (lbl, cmd, needs_solid, hl) in [
                                (
                                    "Raendeln (DIN 82)",
                                    PendingFeatureType::Knurl,
                                    true,
                                    ctx_info.highlight_thread_knurl(),
                                ),
                                ("Einstich / Freistich", PendingFeatureType::Groove, true, false),
                                (
                                    "Asymmetrische Fase",
                                    PendingFeatureType::AsymmetricChamfer,
                                    true,
                                    ctx_info.highlight_fillet_chamfer(),
                                ),
                                ("Formschraege (Draft)", PendingFeatureType::Draft, true, false),
                                (
                                    "Rohr-Sweep (3D-Leitkurve)",
                                    PendingFeatureType::SweepPipe,
                                    false,
                                    false,
                                ),
                                (
                                    "Boolesche Operation",
                                    PendingFeatureType::BooleanCombine,
                                    true,
                                    false,
                                ),
                            ] {
                                let txt = if hl && ctx_info.has_solid {
                                    RichText::new(lbl).strong().color(CAD_BLUE)
                                } else {
                                    RichText::new(lbl)
                                };
                                if ui
                                    .add_enabled(
                                        !needs_solid || ctx_info.has_solid,
                                        egui::Button::new(txt),
                                    )
                                    .on_disabled_hover_text(no_solid_tip)
                                    .clicked()
                                {
                                    *center_mode = CenterMode::Viewport3D;
                                    action = RibbonAction::StartFeatureCmd(cmd);
                                    ui.close_menu();
                                }
                            }
                        });
                        if draw_icon_button(
                            ui,
                            CadIcon::Library,
                            "Norm-Bibliothek",
                            false,
                            false,
                            true,
                        )
                        .on_hover_text("Design Library: DIN/ISO Norm-Bausteine einfuegen")
                        .clicked()
                        {
                            action = RibbonAction::ToggleLibraryModal;
                        }
                    }

                    RibbonTab::Sketch => {
                        let in_active_sketch =
                            active_sketch_id.is_some() && *center_mode == CenterMode::Sketch2D;
                        // Group 1: Sketch Lifecycle & Plane Controls
                        if in_active_sketch {
                            if draw_icon_button(
                                ui,
                                CadIcon::FinishSketch,
                                "Skizze beenden",
                                false,
                                true,
                                true,
                            )
                            .on_hover_text("Aktive Skizze uebernehmen und schliessen")
                            .clicked()
                            {
                                action = RibbonAction::FinishActiveSketch;
                            }
                            if draw_icon_button(
                                ui,
                                CadIcon::CancelSketch,
                                "Abbrechen",
                                false,
                                false,
                                true,
                            )
                            .on_hover_text("Skizzenbearbeitung abbrechen")
                            .clicked()
                            {
                                action = RibbonAction::CancelActiveSketch;
                            }
                            if draw_icon_button(
                                ui,
                                CadIcon::EditPlane,
                                "Ebene aendern",
                                false,
                                false,
                                true,
                            )
                            .on_hover_text("Skizzenebene im 3D-Viewport neu zuweisen")
                            .clicked()
                            {
                                action = RibbonAction::EditSelectedSketchPlane;
                            }
                            if draw_icon_button(
                                ui,
                                CadIcon::ExtrudeBoss,
                                "Austragen",
                                false,
                                true,
                                true,
                            )
                            .on_hover_text("Skizze beenden und sofort als 3D-Koerper austragen")
                            .clicked()
                            {
                                action = RibbonAction::FinishSketchAndFeature(
                                    PendingFeatureType::ExtrudeBoss,
                                );
                            }
                            if draw_icon_button(
                                ui,
                                CadIcon::ExtrudeCut,
                                "Schnitt",
                                false,
                                false,
                                ctx_info.has_solid,
                            )
                            .on_hover_text("Skizze beenden und 3D-Schnitt erstellen")
                            .clicked()
                            {
                                action = RibbonAction::FinishSketchAndFeature(
                                    PendingFeatureType::ExtrudeCut,
                                );
                            }
                        } else {
                            let selected_planar_face = {
                                let pf = selection.primary_face();
                                if pf != 0
                                    && ctrl.mesh.faces.iter().any(|f| f.id == pf && f.is_planar)
                                {
                                    Some(pf)
                                } else {
                                    None
                                }
                            };
                            if awaiting_sketch_plane {
                                if draw_icon_button(
                                    ui,
                                    CadIcon::NewSketch,
                                    "Ebene waehlen...",
                                    true,
                                    false,
                                    true,
                                )
                                .on_hover_text(
                                    "Klicke eine Ebene oder Planflaeche im 3D-Viewport",
                                )
                                .clicked()
                                {
                                    action = RibbonAction::CancelSketchPlaneSelection;
                                }
                                if draw_icon_button(
                                    ui,
                                    CadIcon::CancelSketch,
                                    "Abbrechen",
                                    false,
                                    false,
                                    true,
                                )
                                .clicked()
                                {
                                    action = RibbonAction::CancelSketchPlaneSelection;
                                }
                            } else {
                                let new_sk_hl =
                                    selected_plane.is_some() || selected_planar_face.is_some();
                                let new_sk_lbl = if let Some(pt) = selected_plane {
                                    match pt {
                                        PlaneTarget::Standard(bp) => {
                                            format!("Neue Skizze ({})", bp.short_label())
                                        }
                                        PlaneTarget::Feature(fid) => {
                                            format!("Neue Skizze (Ref #{fid})")
                                        }
                                    }
                                } else if let Some(pf) = selected_planar_face {
                                    format!("Neue Skizze (Fl. #{pf})")
                                } else {
                                    "Neue Skizze".to_string()
                                };
                                if draw_icon_button(
                                    ui,
                                    CadIcon::NewSketch,
                                    &new_sk_lbl,
                                    false,
                                    new_sk_hl,
                                    true,
                                )
                                .on_hover_text(
                                    "Startet die interaktive 3D-Ebenenauswahl (Vorne / Oben / Rechts, Ref-Ebene oder Planflaeche)",
                                )
                                .clicked()
                                {
                                    action = RibbonAction::NewSketchSmart;
                                }
                            }

                            draw_inline_icon(ui, CadIcon::RefPlane, 14.0, None);
                            ui.menu_button("Ebene waehlen", |ui| {
                                for plane in BasePlane::ALL_SIX {
                                    if ui.button(plane.label()).clicked() {
                                        action = RibbonAction::NewSketchOnPlane(plane);
                                        ui.close_menu();
                                    }
                                }
                                ui.separator();
                                if ui.button("Auf Ref-Ebene").clicked() {
                                    action = RibbonAction::NewSketchOnSelectedRefPlane;
                                    ui.close_menu();
                                }
                                if ui.button("Auf 3D-Planflaeche").clicked() {
                                    action = RibbonAction::NewSketchOnFace;
                                    ui.close_menu();
                                }
                            });
                            if draw_icon_button(
                                ui,
                                CadIcon::EditPlane,
                                "Ebene aendern",
                                false,
                                false,
                                selected_sketch_id.is_some(),
                            )
                            .on_hover_text(if selected_sketch_id.is_some() {
                                "Skizzenebene der gewaehlten Skizze im 3D-Viewport aendern"
                            } else {
                                "Waehle zuerst eine Skizze im Modellbaum"
                            })
                            .clicked()
                            {
                                action = RibbonAction::EditSelectedSketchPlane;
                            }
                        }

                        ui.separator();

                        // Group 2 (Zeichnen - ALWAYS visible in Skizze tab!)
                        ui.label(RichText::new("Zeichnen:").small().color(CAD_MUTED));
                        for st in [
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
                        ] {
                            let is_active = in_active_sketch && active_sketch_tool == st;
                            let is_armed = !in_active_sketch && pending_sketch_tool == Some(st);
                            if draw_icon_button(
                                ui,
                                cad_icon_for_sketch_tool(st),
                                st.label_de(),
                                is_active,
                                is_armed,
                                true,
                            )
                            .on_hover_text(st.tooltip_de())
                            .clicked()
                            {
                                action = RibbonAction::SelectSketchTool(st);
                            }
                        }
                        if draw_icon_button(
                            ui,
                            CadIcon::Sketch3D,
                            "3D-Skizze",
                            false,
                            false,
                            true,
                        )
                        .on_hover_text(
                            "3D-Skizze (3D-Helix / Feder, 3D-B-Spline, 3D-Linienzug) fuer Sweep-Leitkurven erstellen",
                        )
                        .clicked()
                        {
                            *center_mode = CenterMode::Viewport3D;
                            action = RibbonAction::StartFeatureCmd(PendingFeatureType::Sketch3D);
                        }

                        ui.separator();

                        // Group 3 (Bearbeiten)
                        ui.label(RichText::new("Bearbeiten:").small().color(CAD_MUTED));
                        for st in [SketchTool::SmartDimension, SketchTool::PowerTrim] {
                            let is_active = in_active_sketch && active_sketch_tool == st;
                            let is_armed = !in_active_sketch && pending_sketch_tool == Some(st);
                            if draw_icon_button(
                                ui,
                                cad_icon_for_sketch_tool(st),
                                st.label_de(),
                                is_active,
                                is_armed,
                                true,
                            )
                            .on_hover_text(st.tooltip_de())
                            .clicked()
                            {
                                action = RibbonAction::SelectSketchTool(st);
                            }
                        }
                        if draw_icon_button(
                            ui,
                            CadIcon::ToggleConstruction,
                            "Hilfslinie <-> Linie",
                            false,
                            false,
                            in_active_sketch,
                        )
                        .on_hover_text(if in_active_sketch {
                            "Gewaehlte Elemente zwischen Konstruktions- und Profilgeometrie umschalten"
                        } else {
                            "Verfuegbar in geoeffneter 2D-Skizze"
                        })
                        .clicked()
                        {
                            action = RibbonAction::ToggleSketchConstruction;
                        }
                    }

                    RibbonTab::SheetMetal => {
                        let has_sheet_metal = ctrl.doc.features.iter().any(|f| {
                            !f.suppressed && matches!(f.kind, FeatureKind::SheetMetal { .. })
                        });
                        let no_sm_tip = "Erstelle zuerst ein Basis-Blech-Feature im Bauteil";
                        ui.label(RichText::new("Blechkonstruktion (DIN 6935):").small().color(CAD_MUTED));
                        if draw_context_cmd_button(
                            ui,
                            CadIcon::SheetMetal,
                            "Basis-Blech (U-Winkel)",
                            true,
                            !has_sheet_metal,
                            "",
                            Some("Parametrisches Blechbauteil mit Kantenlaschen & Laser-Bohrungen erstellen"),
                        )
                        .clicked()
                        {
                            *center_mode = CenterMode::Viewport3D;
                            action = RibbonAction::StartFeatureCmd(PendingFeatureType::SheetMetal);
                        }
                        ui.separator();
                        ui.label(RichText::new("Abwicklung / Laser:").small().color(CAD_MUTED));
                        if draw_context_cmd_button(
                            ui,
                            CadIcon::FlatPattern,
                            "Abwicklung DXF",
                            has_sheet_metal,
                            has_sheet_metal,
                            no_sm_tip,
                            Some("DIN 6935 2D-Blechabwicklung als Laser-DXF (CUT/BEND) exportieren"),
                        )
                        .clicked()
                        {
                            action = RibbonAction::ExportFlatPatternDxf;
                        }
                        if draw_context_cmd_button(
                            ui,
                            CadIcon::FlatPattern,
                            "Abwicklung SVG",
                            has_sheet_metal,
                            false,
                            no_sm_tip,
                            Some("DIN 6935 2D-Blechabwicklung als vektorisiertes SVG exportieren"),
                        )
                        .clicked()
                        {
                            action = RibbonAction::ExportFlatPatternSvg;
                        }
                    }

                    RibbonTab::Evaluate => {
                        ui.label(RichText::new("Pruefen:").small().color(CAD_MUTED));
                        let measuring = tool == ViewportTool::Measure;
                        if draw_icon_button(ui, CadIcon::Measure, "Messen", measuring, false, true)
                            .on_hover_text("Abstand, Durchmesser und Flaeche messen (MMGS)")
                            .clicked()
                        {
                            action = RibbonAction::ToggleMeasure;
                        }
                        if draw_icon_button(
                            ui,
                            CadIcon::MassProps,
                            "Masseneigenschaften",
                            false,
                            false,
                            true,
                        )
                        .clicked()
                        {
                            action = RibbonAction::ToggleMassModal;
                        }
                        if draw_icon_button(
                            ui,
                            CadIcon::Profiler,
                            "Leistungsbewertung",
                            false,
                            false,
                            true,
                        )
                        .on_hover_text("Feature-Rebuild-Profiler mit Zeiten & Cache-Status")
                        .clicked()
                        {
                            action = RibbonAction::ToggleProfilerModal;
                        }
                        if draw_icon_button(
                            ui,
                            CadIcon::GeometryAudit,
                            "Feature-Erkennung",
                            false,
                            true,
                            true,
                        )
                        .on_hover_text("B-Rep Geometriepruefung & automatische Feature-Erkennung")
                        .clicked()
                        {
                            action = RibbonAction::ToggleFeatureWorksModal;
                        }
                        if draw_icon_button(
                            ui,
                            CadIcon::Measure,
                            "3D-Diff (Revision)",
                            false,
                            false,
                            true,
                        )
                        .on_hover_text("Visueller 3D-Revisionsvergleich gegen .hcad / .step (Gruen=Neu, Rot=Entfernt)")
                        .clicked()
                        {
                            action = RibbonAction::OpenVisualDiff;
                        }
                        if draw_icon_button(
                            ui,
                            CadIcon::SectionView,
                            "Schnittansicht",
                            section.enabled,
                            false,
                            true,
                        )
                        .clicked()
                        {
                            section.enabled = !section.enabled;
                        }
                        ui.separator();
                        if draw_icon_button(
                            ui,
                            CadIcon::Tolerance,
                            "Messlabor & Wuchten ->",
                            *center_mode == CenterMode::Metrology,
                            true,
                            true,
                        )
                        .on_hover_text(
                            "Oeffnet das separate Messlabor (ISO 1940-1 Wuchten, 3D-TIR, Mesh-Audit, ISO 2768 & Toleranzkette)",
                        )
                        .clicked()
                        {
                            *center_mode = CenterMode::Metrology;
                            *ribbon_tab = RibbonTab::Engineering;
                        }
                        ui.separator();
                        ui.label(RichText::new("Filter:").small().color(CAD_MUTED));
                        for f in [
                            SelectionFilter::All,
                            SelectionFilter::FacesOnly,
                            SelectionFilter::EdgesOnly,
                            SelectionFilter::PlanesOnly,
                            SelectionFilter::Body,
                        ] {
                            ui.selectable_value(&mut selection.filter, f, f.label_de());
                        }
                        ui.separator();
                        let ribbon_mat_verified =
                            ctrl.doc.has_verified_material() && !ctrl.is_linked_source_drifted();
                        ui.label(
                            RichText::new("Werkstoff:").small().color(
                                if ribbon_mat_verified {
                                    CAD_MUTED
                                } else {
                                    HAINBUCH_RED
                                },
                            ),
                        );
                        let mat_selected_txt = if ribbon_mat_verified {
                            RichText::new(ctrl.doc.material_display_name())
                        } else if ctrl.is_linked_source_drifted() {
                            RichText::new("DRIFT / UNBEKANNT")
                                .strong()
                                .color(HAINBUCH_RED)
                        } else {
                            RichText::new("UNBEKANNT / nicht zugeordnet")
                                .strong()
                                .color(HAINBUCH_RED)
                        };
                        let mat_resp = egui::ComboBox::from_id_salt("material_combo_v4")
                            .selected_text(mat_selected_txt)
                            .width(195.0)
                            .show_ui(ui, |ui| {
                                if !ribbon_mat_verified {
                                    ui.colored_label(
                                        CAD_AMBER,
                                        RichText::new(
                                            "Werkstoff unbekannt — bitte explizit zuweisen:",
                                        )
                                        .small()
                                        .strong(),
                                    );
                                    ui.separator();
                                }
                                for mat in MaterialKind::ALL {
                                    let is_cur = ribbon_mat_verified && ctrl.doc.material == mat;
                                    if ui.selectable_label(is_cur, mat.name()).clicked()
                                        && !is_cur
                                        && ctrl.assign_material_explicit_with_undo(
                                            mat,
                                            format!("Werkstoff: {}", mat.name()),
                                        )
                                    {
                                        action = RibbonAction::MaterialChanged;
                                    }
                                }
                            });
                        if !ribbon_mat_verified {
                            let prov = ctrl.doc.material_provenance_effective();
                            let tip = match prov.sidecar_rejection_reason {
                                Some(ref reason) => format!(
                                    "Material: UNBEKANNT / nicht zugeordnet — Masse nicht verifiziert\n{}\nSidecar abgelehnt: {reason}",
                                    prov.source_detail
                                ),
                                None => format!(
                                    "Material: UNBEKANNT / nicht zugeordnet — Masse nicht verifiziert\n{}",
                                    prov.source_detail
                                ),
                            };
                            let _ = mat_resp.response.on_hover_text(tip);
                        }
                    }

                    RibbonTab::View => {
                        ui.label(RichText::new("Ausrichtung:").small().color(CAD_MUTED));
                        for (lbl, v) in [
                            ("Vorne", StandardView::Front),
                            ("Hinten", StandardView::Back),
                            ("Oben", StandardView::Top),
                            ("Unten", StandardView::Bottom),
                            ("Rechts", StandardView::Right),
                            ("Links", StandardView::Left),
                            ("Iso", StandardView::Isometric),
                        ] {
                            if draw_icon_button(
                                ui,
                                CadIcon::ViewOrientation,
                                lbl,
                                false,
                                false,
                                true,
                            )
                            .clicked()
                            {
                                action = RibbonAction::SetStandardView(v);
                            }
                        }
                        if draw_icon_button(ui, CadIcon::FitView, "Fit (F)", false, false, true)
                            .clicked()
                        {
                            action = RibbonAction::FitView;
                        }
                        ui.separator();
                        let is_ortho = camera.projection == ProjectionMode::Orthographic;
                        if draw_icon_button(
                            ui,
                            CadIcon::Projection,
                            camera.projection.short_label(),
                            is_ortho,
                            false,
                            true,
                        )
                        .on_hover_text("Perspektive / Orthografisch (Taste O)")
                        .clicked()
                        {
                            action = RibbonAction::ToggleProjection;
                        }
                        ui.separator();
                        for (icon, mode, lbl) in [
                            (CadIcon::DisplayShaded, DisplayMode::ShadedWithEdges, "Schattiert+K"),
                            (CadIcon::DisplayWireframe, DisplayMode::Wireframe, "Draht"),
                            (CadIcon::Visibility, DisplayMode::Transparent, "Transp."),
                            (CadIcon::FlatPattern, DisplayMode::ZebraStripes, "Zebra"),
                            (CadIcon::GeometryAudit, DisplayMode::CurvatureAnalysis, "Kruemm."),
                        ] {
                            if draw_icon_button(ui, icon, lbl, *display_mode == mode, false, true)
                                .clicked()
                            {
                                action = RibbonAction::SetDisplayMode(mode);
                            }
                        }
                        ui.separator();
                        if draw_icon_button(
                            ui,
                            CadIcon::SectionView,
                            "Schnitt",
                            section.enabled,
                            false,
                            true,
                        )
                        .clicked()
                        {
                            section.enabled = !section.enabled;
                        }
                        if draw_icon_button(
                            ui,
                            CadIcon::RefPlane,
                            "Ebenen",
                            *show_planes,
                            false,
                            true,
                        )
                        .clicked()
                        {
                            *show_planes = !*show_planes;
                        }
                        if draw_icon_button(ui, CadIcon::Origin, "Raster", *show_grid, false, true)
                            .clicked()
                        {
                            *show_grid = !*show_grid;
                        }
                        if draw_icon_button(
                            ui,
                            CadIcon::DisplayWireframe,
                            "Mesh-Netz",
                            *show_mesh_wireframe,
                            false,
                            true,
                        )
                        .on_hover_text("Dreiecks-Netz (Mesh-Wireframe) ueber dem Koerper anzeigen")
                        .clicked()
                        {
                            action = RibbonAction::ToggleMeshWireframe;
                        }
                        ui.separator();
                        ui.label(RichText::new("Mesh:").small().color(CAD_MUTED));
                        egui::ComboBox::from_id_salt("ribbon_mesh_quality_cb")
                            .selected_text(ctrl.mesh_quality_preset.short_label())
                            .width(92.0)
                            .show_ui(ui, |ui| {
                                for preset in MeshQualityPreset::ALL {
                                    if ui
                                        .selectable_label(
                                            ctrl.mesh_quality_preset == preset,
                                            preset.label_de(),
                                        )
                                        .clicked()
                                    {
                                        action = RibbonAction::SetMeshQuality(preset);
                                    }
                                }
                            });
                    }

                    RibbonTab::Assembly => {
                        draw_inline_icon(ui, CadIcon::Assembly, 15.0, None);
                        ui.label(
                            RichText::new("Baugruppe: Komponenten, 6-DOF Mates, Explosion, Kollision, BOM")
                                .small()
                                .color(CAD_NAVY),
                        );
                        ui.separator();
                        if draw_icon_button(
                            ui,
                            CadIcon::PartRoot,
                            "Zurueck zum 3D-Viewport",
                            false,
                            false,
                            true,
                        )
                        .clicked()
                        {
                            *center_mode = CenterMode::Viewport3D;
                            *ribbon_tab = RibbonTab::Features;
                        }
                    }

                    RibbonTab::Drawing => {
                        draw_inline_icon(ui, CadIcon::Drawing, 15.0, None);
                        ui.label(
                            RichText::new("Zeichnung: 2D-Ableitung (HLR, Schnitt A-A, ISO-Masse, SVG/PDF/DXF)")
                                .small()
                                .color(CAD_NAVY),
                        );
                        ui.separator();
                        if draw_icon_button(
                            ui,
                            CadIcon::PartRoot,
                            "Zurueck zum 3D-Viewport",
                            false,
                            false,
                            true,
                        )
                        .clicked()
                        {
                            *center_mode = CenterMode::Viewport3D;
                            *ribbon_tab = RibbonTab::Features;
                        }
                    }

                    RibbonTab::Engineering => {
                        ui.label(RichText::new("Simulation & Labore:").small().color(CAD_MUTED));
                        if draw_icon_button(
                            ui,
                            CadIcon::Fem,
                            "FEM (Intern)",
                            *center_mode == CenterMode::Fem,
                            false,
                            true,
                        )
                        .on_hover_text("Interne 3D-FEM: Statik, Modal, Thermik, J2-Plastizitaet, NLGEOM & Beulen")
                        .clicked()
                        {
                            *center_mode = CenterMode::Fem;
                        }
                        if draw_icon_button(
                            ui,
                            CadIcon::MassProps,
                            "Messlabor & Wuchten",
                            *center_mode == CenterMode::Metrology,
                            false,
                            true,
                        )
                        .on_hover_text("Wuchtguete ISO 1940-1, Traegheitstensor, 3D-Rundlauf (TIR), Mesh-Audit & ISO 2768")
                        .clicked()
                        {
                            *center_mode = CenterMode::Metrology;
                        }
                        if draw_icon_button(
                            ui,
                            CadIcon::Tolerance,
                            "CalculiX & Toleranz",
                            *center_mode == CenterMode::CalculixLab,
                            false,
                            true,
                        )
                        .on_hover_text("360-Grad Angst-Toleranzen, Auto-Defeaturing, CalculiX .inp Export & Live-ccx-Solver")
                        .clicked()
                        {
                            *center_mode = CenterMode::CalculixLab;
                        }
                        if draw_icon_button(
                            ui,
                            CadIcon::Modal,
                            "OpenFOAM CFD (KSS)",
                            *center_mode == CenterMode::OpenFoamLab,
                            false,
                            true,
                        )
                        .on_hover_text("KSS-Spuelanalyse, Poiseuille Spalt-Leckage (h^3), Windage & OpenFOAM Case-Export")
                        .clicked()
                        {
                            *center_mode = CenterMode::OpenFoamLab;
                        }
                        if draw_icon_button(
                            ui,
                            CadIcon::DeepHeal,
                            "Bauteil-Optimierer",
                            *center_mode == CenterMode::Optimize,
                            false,
                            true,
                        )
                        .on_hover_text("Closed-Loop Bauteil aendern & verbessern: Auto-Wuchtbohrung, PMI, KSS-Kanaele, Werkstoff & Parameter")
                        .clicked()
                        {
                            *center_mode = CenterMode::Optimize;
                        }
                        ui.separator();
                        ui.label(RichText::new("Fertigung & Daten:").small().color(CAD_MUTED));
                        if draw_icon_button(
                            ui,
                            CadIcon::Cam,
                            "CAM",
                            *center_mode == CenterMode::Cam,
                            false,
                            true,
                        )
                        .on_hover_text("CNC Fertigung (CAM / G-Code)")
                        .clicked()
                        {
                            *center_mode = CenterMode::Cam;
                        }
                        if draw_icon_button(
                            ui,
                            CadIcon::Parameters,
                            "Parameter",
                            *center_mode == CenterMode::Parameters,
                            false,
                            true,
                        )
                        .on_hover_text("Globale Parameter & Gleichungen")
                        .clicked()
                        {
                            *center_mode = CenterMode::Parameters;
                        }
                        ui.separator();
                        if draw_icon_button(
                            ui,
                            CadIcon::PartRoot,
                            "3D-Modell",
                            *center_mode == CenterMode::Viewport3D,
                            false,
                            true,
                        )
                        .on_hover_text("Zurueck zum 3D-Viewport")
                        .clicked()
                        {
                            *center_mode = CenterMode::Viewport3D;
                            *ribbon_tab = RibbonTab::Features;
                        }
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
    use hainbuch_core::PartDocument;

    #[test]
    fn ribbon_context_enabling_and_highlighting_rules() {
        let empty = RibbonContext::default();
        assert!(!empty.can_extrude());
        assert!(!empty.can_fillet_chamfer());
        assert!(!empty.highlight_fillet_chamfer());
        assert!(!empty.highlight_sketch_on_face());
        assert!(!empty.highlight_thread_knurl());
        assert_eq!(
            empty.context_summary(),
            "Kontext: Leeres Teil -> Neue Skizze erstellen"
        );

        let with_sketch = RibbonContext {
            has_sketch: true,
            ..Default::default()
        };
        assert!(with_sketch.can_extrude());
        assert!(!with_sketch.can_fillet_chamfer());
        assert_eq!(
            with_sketch.context_summary(),
            "Kontext: Skizze bereit -> Austragen / Rotation"
        );

        let with_edges = RibbonContext {
            has_solid: true,
            selected_edges: 3,
            ..Default::default()
        };
        assert!(with_edges.can_fillet_chamfer());
        assert!(with_edges.highlight_fillet_chamfer());
        assert_eq!(
            with_edges.context_summary(),
            "Kontext: 3 Kante(n) -> Verrundung / Fase"
        );

        let with_cyl = RibbonContext {
            has_solid: true,
            selected_faces: 1,
            selected_cylindrical_face: true,
            ..Default::default()
        };
        assert!(with_cyl.highlight_thread_knurl());
        assert_eq!(
            with_cyl.context_summary(),
            "Kontext: Zylindrische Flaeche -> Gewinde / Raendeln"
        );

        let with_plane_face = RibbonContext {
            has_solid: true,
            selected_faces: 1,
            selected_planar_face: true,
            ..Default::default()
        };
        assert!(with_plane_face.highlight_sketch_on_face());
        assert!(with_plane_face.highlight_direct_edit());
        assert!(!empty.highlight_direct_edit());
        assert!(!with_edges.highlight_direct_edit());
        assert_eq!(
            with_plane_face.context_summary(),
            "Kontext: Planare Flaeche gewaehlt -> Skizze / Bohrung"
        );

        let in_sketch = RibbonContext {
            in_sketch: true,
            has_solid: true,
            ..Default::default()
        };
        assert!(in_sketch.can_extrude());
        assert_eq!(in_sketch.context_summary(), "Kontext: Skizze aktiv");
    }

    #[test]
    fn ribbon_context_from_document_state_detects_solid_and_face_types() {
        let ctrl = DocumentController::new(PartDocument::sample_hainbuch_flange());
        let mut sel = SelectionEngine::default();

        // Base solid with no selection
        let ctx_idle = RibbonContext::from_document_state(
            &ctrl,
            CenterMode::Viewport3D,
            None,
            None,
            &sel,
            false,
        );
        assert!(ctx_idle.has_solid);
        assert!(ctx_idle.has_sketch);
        assert!(ctx_idle.can_extrude());
        assert!(ctx_idle.can_fillet_chamfer());
        assert_eq!(ctx_idle.context_summary(), "Kontext: 3D-Bauteil bereit");

        // Select a planar face from the mesh
        if let Some(pf) = ctrl.mesh.faces.iter().find(|f| f.is_planar) {
            sel.selected_faces = vec![pf.id];
            let ctx_pf = RibbonContext::from_document_state(
                &ctrl,
                CenterMode::Viewport3D,
                None,
                None,
                &sel,
                false,
            );
            assert!(ctx_pf.selected_planar_face);
            assert!(ctx_pf.highlight_sketch_on_face());
            assert!(ctx_pf.context_summary().contains("Planare Flaeche"));
        }

        // Select a cylindrical face from the mesh
        if let Some(cf) = ctrl.mesh.faces.iter().find(|f| f.is_cylindrical) {
            sel.selected_faces = vec![cf.id];
            let ctx_cf = RibbonContext::from_document_state(
                &ctrl,
                CenterMode::Viewport3D,
                None,
                None,
                &sel,
                false,
            );
            assert!(ctx_cf.selected_cylindrical_face);
            assert!(ctx_cf.highlight_thread_knurl());
            assert!(ctx_cf.context_summary().contains("Zylindrische Flaeche"));
        }

        // Empty document has no solid
        let empty_ctrl = DocumentController::new(PartDocument::empty("Leer"));
        let empty_sel = SelectionEngine::default();
        let ctx_empty = RibbonContext::from_document_state(
            &empty_ctrl,
            CenterMode::Viewport3D,
            None,
            Some(PlaneTarget::Standard(BasePlane::Front)),
            &empty_sel,
            false,
        );
        assert!(!ctx_empty.has_solid);
        assert!(!ctx_empty.can_fillet_chamfer());
        assert!(ctx_empty.selected_plane);
        assert_eq!(
            ctx_empty.context_summary(),
            "Kontext: Ebene gewaehlt -> Neue Skizze"
        );
    }
}
