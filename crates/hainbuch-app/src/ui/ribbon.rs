//! Authentic SOLIDWORKS-Style Top Menu Bar & CommandManager Ribbon:
//! - Menu bar: Datei | Bearbeiten | Ansicht | Einfuegen | Extras | Fenster | Hilfe
//! - CommandManager tabs: Features | Skizze | Auswerten | Ansicht | Baugruppe | Zeichnung | Engineering
//! - Neutral-gray/white SOLIDWORKS desktop aesthetic with HAINBUCH-Red accents and 1px borders.

use crate::commands::PendingFeatureType;
use crate::document::DocumentController;
use crate::ui::theme::{
    CAD_BLUE, CAD_GREEN, CAD_MUTED, CAD_NAVY, HAINBUCH_RED, SW_BORDER, SW_MENUBAR_BG, SW_RIBBON_BG,
    SW_TAB_ACTIVE_BG,
};
use crate::ui::{CenterMode, PanelVisibility, RibbonTab, ViewportTool};
use crate::viewport::{
    DisplayMode, OrbitCamera, PlaneTarget, ProjectionMode, SectionViewManager, SelectionEngine,
    SelectionFilter, StandardView,
};
use egui::{Color32, CornerRadius, Frame, Margin, RichText, Stroke};
use hainbuch_core::{BasePlane, FeatureId, MaterialKind};

pub enum RibbonAction {
    None,
    StartFeatureCmd(PendingFeatureType),
    NewSketchSmart,
    CancelSketchPlaneSelection,
    NewSketchOnPlane(BasePlane),
    NewSketchOnSelectedRefPlane,
    NewSketchOnFace,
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
    RestoreAutosave,
    QuitApp,
    ClearSelection,
    SetStandardView(StandardView),
    FitView,
    ToggleProjection,
    SetDisplayMode(DisplayMode),
    OpenViewPopup,
    ToggleMeasure,
    ToggleMassModal,
    ToggleProfilerModal,
    ToggleFeatureWorksModal,
    ToggleLibraryModal,
    OpenParameters,
    SaveNewConfiguration,
    ActivateConfiguration(String),
    ExportConfigCsv,
    ImportConfigCsv,
    OpenShortcutsDialog,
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
    show_planes: &mut bool,
    show_plane_labels: &mut bool,
    show_grid: &mut bool,
    active_sketch_id: Option<FeatureId>,
    awaiting_sketch_plane: bool,
    selected_plane: Option<PlaneTarget>,
    tool: ViewportTool,
    selection: &mut SelectionEngine,
    section: &mut SectionViewManager,
) -> RibbonAction {
    let mut action = RibbonAction::None;

    // -------------------------------------------------------------------------
    // ZONE 1A: Sleek Top SOLIDWORKS Menu Bar
    // Datei | Bearbeiten | Ansicht | Einfuegen | Extras | Fenster | Hilfe
    // -------------------------------------------------------------------------
    let menubar_frame = Frame::NONE
        .fill(SW_MENUBAR_BG)
        .stroke(Stroke::new(1.0_f32, SW_BORDER))
        .inner_margin(Margin::symmetric(8, 2));

    egui::TopBottomPanel::top("sw_menu_bar_v4")
        .exact_height(26.0)
        .frame(menubar_frame)
        .show(ctx, |ui| {
            egui::menu::bar(ui, |ui| {
                ui.label(
                    RichText::new("HAINBUCH CAD 4.2")
                        .strong()
                        .size(12.5)
                        .color(HAINBUCH_RED),
                );
                ui.separator();

                // 1. Datei
                ui.menu_button("Datei", |ui| {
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
                    if ui.button("Import .STEP...").clicked() {
                        action = RibbonAction::ImportStep;
                        ui.close_menu();
                    }
                    ui.menu_button("Exportieren", |ui| {
                        if ui
                            .add_enabled(ctrl.solid.is_some(), egui::Button::new("Export .STEP (AP214)..."))
                            .clicked()
                        {
                            action = RibbonAction::ExportStep;
                            ui.close_menu();
                        }
                        if ui
                            .add_enabled(ctrl.solid.is_some(), egui::Button::new("Export .STL (Mesh)..."))
                            .clicked()
                        {
                            action = RibbonAction::ExportStl;
                            ui.close_menu();
                        }
                        if ui
                            .add_enabled(ctrl.solid.is_some(), egui::Button::new("Export .IGES..."))
                            .clicked()
                        {
                            action = RibbonAction::ExportIges;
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

                // 2. Bearbeiten
                ui.menu_button("Bearbeiten", |ui| {
                    if ui
                        .add_enabled(
                            ctrl.undo.can_undo() || ctrl.in_transaction(),
                            egui::Button::new("Rueckgaengig   Ctrl+Z"),
                        )
                        .clicked()
                    {
                        action = RibbonAction::Undo;
                        ui.close_menu();
                    }
                    if ui
                        .add_enabled(
                            ctrl.undo.can_redo(),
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

                // 3. Ansicht
                ui.menu_button("Ansicht", |ui| {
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
                });

                // 4. Einfuegen
                ui.menu_button("Einfuegen", |ui| {
                    if ui
                        .button(RichText::new("Skizze (Neue Skizze)").strong().color(HAINBUCH_RED))
                        .clicked()
                    {
                        action = RibbonAction::NewSketchSmart;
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
                            ("Spiegeln (Koerper)", PendingFeatureType::MirrorBody),
                            ("Formschraege (Draft)", PendingFeatureType::Draft),
                            ("Boolesche Operation", PendingFeatureType::BooleanCombine),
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

                // 5. Extras
                ui.menu_button("Extras", |ui| {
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
                    if ui.button("Geometriepruefung & FeatureWorks...").clicked() {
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

                // 6. Fenster
                ui.menu_button("Fenster", |ui| {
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

                // 7. Hilfe
                ui.menu_button("Hilfe", |ui| {
                    if ui.button("Tastenkuerzel & Maussteuerung...").clicked() {
                        action = RibbonAction::OpenShortcutsDialog;
                        ui.close_menu();
                    }
                    if ui.button("Ueber Hainbuch CAD...").clicked() {
                        action = RibbonAction::OpenAboutDialog;
                        ui.close_menu();
                    }
                });

                // Right-aligned Quick Access Toolbar (SOLIDWORKS standard: Rebuild / Redo / Undo + Part Title)
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui
                        .small_button("Rebuild")
                        .on_hover_text("Bauteil neu aufbauen (Ctrl+B)")
                        .clicked()
                    {
                        action = RibbonAction::Rebuild;
                    }
                    if ui
                        .add_enabled(ctrl.undo.can_redo(), egui::Button::new("Redo").small())
                        .on_hover_text("Wiederholen (Ctrl+Y)")
                        .clicked()
                    {
                        action = RibbonAction::Redo;
                    }
                    if ui
                        .add_enabled(
                            ctrl.undo.can_undo() || ctrl.in_transaction(),
                            egui::Button::new("Undo").small(),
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
    // ZONE 1B: SOLIDWORKS CommandManager Tabs & Grouped Toolbar
    // Tabs: Features | Skizze | Auswerten | Ansicht | Baugruppe | Zeichnung | Engineering
    // -------------------------------------------------------------------------
    let ribbon_frame = Frame::NONE
        .fill(SW_RIBBON_BG)
        .stroke(Stroke::new(1.0_f32, SW_BORDER))
        .inner_margin(Margin::symmetric(8, 4));

    egui::TopBottomPanel::top("command_manager_v4")
        .exact_height(66.0)
        .frame(ribbon_frame)
        .show(ctx, |ui| {
            // Tab strip row
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 3.0;
                for (tab, label, target_mode) in [
                    (RibbonTab::Features, "Features", Some(CenterMode::Viewport3D)),
                    (RibbonTab::Sketch, "Skizze", None),
                    (RibbonTab::Evaluate, "Auswerten", Some(CenterMode::Viewport3D)),
                    (RibbonTab::View, "Ansicht", Some(CenterMode::Viewport3D)),
                    (RibbonTab::Assembly, "Baugruppe", Some(CenterMode::Assembly)),
                    (RibbonTab::Drawing, "Zeichnung", Some(CenterMode::Drawing)),
                    (RibbonTab::Engineering, "Engineering", None),
                ] {
                    let is_active = *ribbon_tab == tab;
                    let text = if is_active {
                        RichText::new(label).strong().size(12.0).color(HAINBUCH_RED)
                    } else {
                        RichText::new(label).size(12.0).color(CAD_NAVY)
                    };
                    let btn = egui::Button::new(text)
                        .fill(if is_active {
                            SW_TAB_ACTIVE_BG
                        } else {
                            Color32::TRANSPARENT
                        })
                        .stroke(if is_active {
                            Stroke::new(1.0_f32, SW_BORDER)
                        } else {
                            Stroke::NONE
                        })
                        .corner_radius(CornerRadius::same(3));
                    let resp = ui.add(btn);
                    if is_active {
                        // Crisp SOLIDWORKS / HAINBUCH-Red active tab bottom accent line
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
                                    CenterMode::Parameters | CenterMode::Fem | CenterMode::Cam
                                ) {
                                    *center_mode = CenterMode::Parameters;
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
            });

            ui.add_space(2.0);
            ui.separator();

            // Active CommandManager command row with crisp SOLIDWORKS group separators
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 5.0;
                match *ribbon_tab {
                    RibbonTab::Features => {
                        // Group 1: Base / Cut / Revolve
                        ui.label(RichText::new("Basis:").small().color(CAD_MUTED));
                        for (lbl, cmd) in [
                            ("Austragen", PendingFeatureType::ExtrudeBoss),
                            ("Schnitt", PendingFeatureType::ExtrudeCut),
                            ("Rotation", PendingFeatureType::RevolveBoss),
                            ("Rot.-Schnitt", PendingFeatureType::RevolveCut),
                        ] {
                            if ui.button(lbl).clicked() {
                                *center_mode = CenterMode::Viewport3D;
                                action = RibbonAction::StartFeatureCmd(cmd);
                            }
                        }
                        ui.separator();

                        // Group 2: Dress-up & Engineering features
                        ui.label(RichText::new("Detail:").small().color(CAD_MUTED));
                        for (lbl, cmd) in [
                            ("Bohrung", PendingFeatureType::HoleWizard),
                            ("Gewinde", PendingFeatureType::Thread),
                            ("Verrundung", PendingFeatureType::Fillet),
                            ("Fase", PendingFeatureType::Chamfer),
                            ("Wandung", PendingFeatureType::Shell),
                            ("Rippe", PendingFeatureType::Rib),
                        ] {
                            if ui.button(lbl).clicked() {
                                *center_mode = CenterMode::Viewport3D;
                                action = RibbonAction::StartFeatureCmd(cmd);
                            }
                        }
                        ui.separator();

                        // Group 3: Loft / Sweep / Pattern / Mirror
                        ui.label(RichText::new("Form:").small().color(CAD_MUTED));
                        for (lbl, cmd) in [
                            ("Loft", PendingFeatureType::LoftConic),
                            ("Sweep", PendingFeatureType::SweepProfile),
                            ("Spiegeln", PendingFeatureType::MirrorBody),
                        ] {
                            if ui.button(lbl).clicked() {
                                *center_mode = CenterMode::Viewport3D;
                                action = RibbonAction::StartFeatureCmd(cmd);
                            }
                        }
                        ui.menu_button("Muster", |ui| {
                            if ui.button("Lochkreis-Muster").clicked() {
                                *center_mode = CenterMode::Viewport3D;
                                action =
                                    RibbonAction::StartFeatureCmd(PendingFeatureType::BoltCircle);
                                ui.close_menu();
                            }
                            if ui.button("Lineares Muster").clicked() {
                                *center_mode = CenterMode::Viewport3D;
                                action = RibbonAction::StartFeatureCmd(
                                    PendingFeatureType::LinearPattern,
                                );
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
                        ui.separator();

                        // Group 4: Reference Geometry & More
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
                        ui.menu_button("Weitere", |ui| {
                            for (lbl, cmd) in [
                                ("Raendeln (DIN 82)", PendingFeatureType::Knurl),
                                ("Einstich / Freistich", PendingFeatureType::Groove),
                                ("Asymmetrische Fase", PendingFeatureType::AsymmetricChamfer),
                                ("Formschraege (Draft)", PendingFeatureType::Draft),
                                ("Boolesche Operation", PendingFeatureType::BooleanCombine),
                            ] {
                                if ui.button(lbl).clicked() {
                                    *center_mode = CenterMode::Viewport3D;
                                    action = RibbonAction::StartFeatureCmd(cmd);
                                    ui.close_menu();
                                }
                            }
                        });
                        if ui
                            .button(RichText::new("Norm-Bibliothek").color(CAD_BLUE))
                            .on_hover_text("Design Library: DIN/ISO Norm-Bausteine einfuegen")
                            .clicked()
                        {
                            action = RibbonAction::ToggleLibraryModal;
                        }
                    }

                    RibbonTab::Sketch => {
                        if active_sketch_id.is_some() && *center_mode == CenterMode::Sketch2D {
                            if ui
                                .button(
                                    RichText::new("[OK] Skizze beenden").strong().color(CAD_GREEN),
                                )
                                .clicked()
                            {
                                action = RibbonAction::FinishActiveSketch;
                            }
                            if ui
                                .button(RichText::new("Abbrechen").color(HAINBUCH_RED))
                                .clicked()
                            {
                                action = RibbonAction::CancelActiveSketch;
                            }
                            ui.separator();
                            if ui
                                .button(
                                    RichText::new("Beenden & Austragen").strong().color(CAD_BLUE),
                                )
                                .clicked()
                            {
                                action = RibbonAction::FinishSketchAndFeature(
                                    PendingFeatureType::ExtrudeBoss,
                                );
                            }
                            if ui
                                .button(RichText::new("Beenden & Schnitt").color(CAD_BLUE))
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
                                if ui
                                    .button(
                                        RichText::new("+ Neue Skizze (Ebene waehlen...)")
                                            .strong()
                                            .color(CAD_BLUE),
                                    )
                                    .on_hover_text(
                                        "Klicke eine Ebene oder Planflaeche im 3D-Viewport",
                                    )
                                    .clicked()
                                {
                                    action = RibbonAction::CancelSketchPlaneSelection;
                                }
                                if ui
                                    .button(RichText::new("Abbrechen").color(HAINBUCH_RED))
                                    .clicked()
                                {
                                    action = RibbonAction::CancelSketchPlaneSelection;
                                }
                            } else if selected_plane.is_some() || selected_planar_face.is_some() {
                                let target_txt = if let Some(pt) = selected_plane {
                                    match pt {
                                        PlaneTarget::Standard(bp) => bp.short_label().to_string(),
                                        PlaneTarget::Feature(fid) => format!("Ref #{fid}"),
                                    }
                                } else {
                                    format!("Planflaeche #{}", selected_planar_face.unwrap_or(0))
                                };
                                if ui
                                    .button(
                                        RichText::new(format!("+ Neue Skizze ({target_txt})"))
                                            .strong()
                                            .color(HAINBUCH_RED),
                                    )
                                    .clicked()
                                {
                                    action = RibbonAction::NewSketchSmart;
                                }
                            } else if ui
                                .button(
                                    RichText::new("+ Neue Skizze").strong().color(HAINBUCH_RED),
                                )
                                .on_hover_text(
                                    "Startet die interaktive 3D-Ebenenauswahl (Vorne / Oben / Rechts, Ref-Ebene oder Planflaeche)",
                                )
                                .clicked()
                            {
                                action = RibbonAction::NewSketchSmart;
                            }

                            ui.separator();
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
                            if ui.button("Ref-Ebene").clicked() {
                                action = RibbonAction::StartFeatureCmd(PendingFeatureType::RefPlane);
                            }
                            ui.separator();
                            let hint = if awaiting_sketch_plane {
                                "Ebene oder Planflaeche im 3D oder FeatureManager anklicken - [Esc] Abbrechen"
                            } else {
                                "'+ Neue Skizze' oeffnet die 3D-Ebenenauswahl (oder zuerst Ebene/Planflaeche anklicken)"
                            };
                            ui.label(RichText::new(hint).small().color(CAD_MUTED));
                        }
                    }

                    RibbonTab::Evaluate => {
                        ui.label(RichText::new("Pruefen:").small().color(CAD_MUTED));
                        let measuring = tool == ViewportTool::Measure;
                        if ui.selectable_label(measuring, "Messen").clicked() {
                            action = RibbonAction::ToggleMeasure;
                        }
                        if ui.button("Masseneigenschaften").clicked() {
                            action = RibbonAction::ToggleMassModal;
                        }
                        if ui
                            .button("Leistungsbewertung")
                            .on_hover_text("Feature-Rebuild-Profiler mit Zeiten & Cache-Status")
                            .clicked()
                        {
                            action = RibbonAction::ToggleProfilerModal;
                        }
                        if ui
                            .button(RichText::new("FeatureWorks").strong().color(CAD_BLUE))
                            .on_hover_text("B-Rep Geometriepruefung & automatische Feature-Erkennung")
                            .clicked()
                        {
                            action = RibbonAction::ToggleFeatureWorksModal;
                        }
                        if ui.selectable_label(section.enabled, "Schnittansicht").clicked() {
                            section.enabled = !section.enabled;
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
                        ui.label(RichText::new("Werkstoff:").small().color(CAD_MUTED));
                        egui::ComboBox::from_id_salt("material_combo_v4")
                            .selected_text(ctrl.doc.material.name())
                            .width(165.0)
                            .show_ui(ui, |ui| {
                                for mat in MaterialKind::ALL {
                                    let is_cur = ctrl.doc.material == mat;
                                    if ui.selectable_label(is_cur, mat.name()).clicked() && !is_cur
                                    {
                                        ctrl.push_undo_atomic();
                                        ctrl.doc.material = mat;
                                        ctrl.mass_grams = (ctrl.mass_props.volume_mm3 / 1000.0)
                                            * ctrl.doc.material.density_g_cm3();
                                        ctrl.dirty = true;
                                    }
                                }
                            });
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
                            if ui.small_button(lbl).clicked() {
                                action = RibbonAction::SetStandardView(v);
                            }
                        }
                        if ui.small_button("Fit (F)").clicked() {
                            action = RibbonAction::FitView;
                        }
                        ui.separator();
                        if ui
                            .small_button(camera.projection.short_label())
                            .on_hover_text("Perspektive / Orthografisch (Taste O)")
                            .clicked()
                        {
                            action = RibbonAction::ToggleProjection;
                        }
                        ui.separator();
                        for (mode, lbl) in [
                            (DisplayMode::ShadedWithEdges, "Schattiert+K"),
                            (DisplayMode::Wireframe, "Draht"),
                            (DisplayMode::Transparent, "Transp."),
                        ] {
                            if ui.selectable_label(*display_mode == mode, lbl).clicked() {
                                action = RibbonAction::SetDisplayMode(mode);
                            }
                        }
                        ui.separator();
                        ui.toggle_value(&mut section.enabled, "Schnitt");
                        ui.toggle_value(show_planes, "Ebenen");
                        ui.toggle_value(show_grid, "Raster");
                    }

                    RibbonTab::Assembly => {
                        ui.label(
                            RichText::new("Baugruppe: Komponenten, 6-DOF Mates, Explosion, Kollision, BOM")
                                .small()
                                .color(CAD_NAVY),
                        );
                        ui.separator();
                        if ui.button("Zurueck zum 3D-Viewport").clicked() {
                            *center_mode = CenterMode::Viewport3D;
                            *ribbon_tab = RibbonTab::Features;
                        }
                    }

                    RibbonTab::Drawing => {
                        ui.label(
                            RichText::new("Zeichnung: 2D-Ableitung (HLR, Schnitt A-A, ISO-Masse, SVG/PDF/DXF)")
                                .small()
                                .color(CAD_NAVY),
                        );
                        ui.separator();
                        if ui.button("Zurueck zum 3D-Viewport").clicked() {
                            *center_mode = CenterMode::Viewport3D;
                            *ribbon_tab = RibbonTab::Features;
                        }
                    }

                    RibbonTab::Engineering => {
                        ui.label(RichText::new("Module:").small().color(CAD_MUTED));
                        if ui
                            .selectable_label(
                                *center_mode == CenterMode::Parameters,
                                "Globale Parameter & Gleichungen",
                            )
                            .clicked()
                        {
                            *center_mode = CenterMode::Parameters;
                        }
                        if ui
                            .selectable_label(*center_mode == CenterMode::Fem, "Simulation (FEM)")
                            .clicked()
                        {
                            *center_mode = CenterMode::Fem;
                        }
                        if ui
                            .selectable_label(*center_mode == CenterMode::Cam, "Fertigung (CAM / G-Code)")
                            .clicked()
                        {
                            *center_mode = CenterMode::Cam;
                        }
                        ui.separator();
                        if *center_mode != CenterMode::Viewport3D
                            && ui.button("Zurueck zum 3D-Viewport").clicked()
                        {
                            *center_mode = CenterMode::Viewport3D;
                            *ribbon_tab = RibbonTab::Features;
                        }
                    }
                }
            });
        });

    action
}
