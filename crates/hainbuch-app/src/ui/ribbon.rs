//! Clean, Uncluttered SOLIDWORKS-Style CommandManager Ribbon (Top Panel):
//! - Natural left-to-right CAD workflow: Datei v | Skizze | Features | Evaluieren | Engineering v
//! - Clicking 'Skizze' keeps the 3D viewport visible (never hijacks or edits existing part sketches!)
//! - 'Features' exposes the 7 core tools directly + 1 clean 'Weitere v' dropdown (zero clutter!)

use crate::commands::PendingFeatureType;
use crate::document::DocumentController;
use crate::ui::theme::{CAD_BLUE, CAD_GREEN, CAD_MUTED, HAINBUCH_RED};
use crate::ui::{CenterMode, RibbonTab, ViewportTool};
use crate::viewport::{PlaneTarget, SectionViewManager, SelectionEngine, SelectionFilter};
use egui::RichText;
use hainbuch_core::{BasePlane, FeatureId, MaterialKind};

pub enum RibbonAction {
    None,
    StartFeatureCmd(PendingFeatureType),
    NewSketchSmart,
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
    RestoreAutosave,
    ToggleMeasure,
    ToggleMassModal,
    Undo,
    Redo,
    Rebuild,
}

#[allow(clippy::too_many_arguments)]
pub fn draw_command_ribbon(
    ctx: &egui::Context,
    ctrl: &mut DocumentController,
    ribbon_tab: &mut RibbonTab,
    center_mode: &mut CenterMode,
    active_sketch_id: Option<FeatureId>,
    selected_plane: Option<PlaneTarget>,
    tool: ViewportTool,
    selection: &mut SelectionEngine,
    section: &mut SectionViewManager,
) -> RibbonAction {
    let mut action = RibbonAction::None;

    egui::TopBottomPanel::top("command_manager_v3")
        .exact_height(74.0)
        .show(ctx, |ui| {
            // Row 1: Clean Brand + File Menu + 3 Core Workflow Tabs + Engineering Dropdown + Undo/Redo/Rebuild
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new("HAINBUCH CAD 3.2")
                        .strong()
                        .size(14.0)
                        .color(HAINBUCH_RED),
                );
                ui.separator();

                // Clean File dropdown menu (keeps top bar uncluttered!)
                ui.menu_button("Datei", |ui| {
                    if ui.button("Neues Teil (leer mit Ebenen)").clicked() {
                        action = RibbonAction::NewEmptyPart;
                        ui.close_menu();
                    }
                    if ui.button("Beispiel: HAINBUCH Spannflansch").clicked() {
                        action = RibbonAction::LoadSampleFlange;
                        ui.close_menu();
                    }
                    ui.separator();
                    if ui.button("Oeffnen (.hcad)").clicked() {
                        action = RibbonAction::OpenHcad;
                        ui.close_menu();
                    }
                    if ui.button("Speichern (.hcad)").clicked() {
                        action = RibbonAction::SaveHcad;
                        ui.close_menu();
                    }
                    if ui.button("Speichern unter...").clicked() {
                        action = RibbonAction::SaveAsHcad;
                        ui.close_menu();
                    }
                    ui.separator();
                    if ui
                        .button(RichText::new("Projektpaket (.hcproj) oeffnen").color(CAD_BLUE))
                        .clicked()
                    {
                        action = RibbonAction::OpenProjectPackage;
                        ui.close_menu();
                    }
                    if ui
                        .button(RichText::new("Projektpaket (.hcproj) speichern").color(CAD_BLUE))
                        .clicked()
                    {
                        action = RibbonAction::SaveProjectPackage;
                        ui.close_menu();
                    }
                    ui.separator();
                    if ui.button("Import .STEP").clicked() {
                        action = RibbonAction::ImportStep;
                        ui.close_menu();
                    }
                    if ui
                        .add_enabled(ctrl.solid.is_some(), egui::Button::new("Export .STEP"))
                        .clicked()
                    {
                        action = RibbonAction::ExportStep;
                        ui.close_menu();
                    }
                    if ui
                        .add_enabled(ctrl.solid.is_some(), egui::Button::new("Export .STL"))
                        .clicked()
                    {
                        action = RibbonAction::ExportStl;
                        ui.close_menu();
                    }
                    ui.separator();
                    if ui.button("Autosave wiederherstellen").clicked() {
                        action = RibbonAction::RestoreAutosave;
                        ui.close_menu();
                    }
                });

                ui.separator();

                // Core 3D workflow tabs in SOLIDWORKS order: Skizze -> Features -> Evaluieren
                // IMPORTANT: Clicking 'Skizze' NEVER hijacks or auto-opens an existing sketch!
                if ui
                    .selectable_label(*ribbon_tab == RibbonTab::Sketch, "Skizze")
                    .clicked()
                {
                    *ribbon_tab = RibbonTab::Sketch;
                    *center_mode = if active_sketch_id.is_some() {
                        CenterMode::Sketch2D
                    } else {
                        CenterMode::Viewport3D
                    };
                }
                if ui
                    .selectable_label(*ribbon_tab == RibbonTab::Features, "Features")
                    .clicked()
                {
                    *ribbon_tab = RibbonTab::Features;
                    *center_mode = CenterMode::Viewport3D;
                }
                if ui
                    .selectable_label(*ribbon_tab == RibbonTab::Evaluate, "Evaluieren")
                    .clicked()
                {
                    *ribbon_tab = RibbonTab::Evaluate;
                    *center_mode = CenterMode::Viewport3D;
                }

                // Engineering modules neatly grouped in 1 dropdown menu
                let eng_label = match *ribbon_tab {
                    RibbonTab::Parameters => "Engineering: Parameter",
                    RibbonTab::Assembly => "Engineering: Baugruppe",
                    RibbonTab::Drawing => "Engineering: Zeichnung",
                    RibbonTab::Fem => "Engineering: FEM",
                    RibbonTab::Cam => "Engineering: CAM",
                    _ => "Engineering",
                };
                ui.menu_button(eng_label, |ui| {
                    for (tab, lbl, mode) in [
                        (RibbonTab::Parameters, "Parameter & Gleichungen", CenterMode::Parameters),
                        (RibbonTab::Assembly, "Baugruppe (Assembly)", CenterMode::Assembly),
                        (RibbonTab::Drawing, "Technische Zeichnung (2D)", CenterMode::Drawing),
                        (RibbonTab::Fem, "Simulation (FEM)", CenterMode::Fem),
                        (RibbonTab::Cam, "Fertigung (CAM / G-Code)", CenterMode::Cam),
                    ] {
                        if ui.selectable_label(*ribbon_tab == tab, lbl).clicked() {
                            *ribbon_tab = tab;
                            *center_mode = mode;
                            ui.close_menu();
                        }
                    }
                    if !matches!(*center_mode, CenterMode::Viewport3D | CenterMode::Sketch2D) {
                        ui.separator();
                        if ui.button("Zurueck zum 3D-Viewport").clicked() {
                            *ribbon_tab = RibbonTab::Features;
                            *center_mode = CenterMode::Viewport3D;
                            ui.close_menu();
                        }
                    }
                });

                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui.button("Rebuild").on_hover_text("Neu aufbauen (Ctrl+B)").clicked() {
                        action = RibbonAction::Rebuild;
                    }
                    if ui
                        .add_enabled(ctrl.undo.can_redo(), egui::Button::new("Redo"))
                        .clicked()
                    {
                        action = RibbonAction::Redo;
                    }
                    if ui
                        .add_enabled(
                            ctrl.undo.can_undo() || ctrl.in_transaction(),
                            egui::Button::new("Undo"),
                        )
                        .clicked()
                    {
                        action = RibbonAction::Undo;
                    }
                });
            });

            ui.separator();

            // Row 2: Focused single-row commands for the active tab (ZERO clutter!)
            ui.horizontal(|ui| match *ribbon_tab {
                RibbonTab::Sketch => {
                    if active_sketch_id.is_some() && *center_mode == CenterMode::Sketch2D {
                        if ui
                            .button(RichText::new("[OK] Skizze beenden").strong().color(CAD_GREEN))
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
                            .button(RichText::new("Beenden & Austragen").strong().color(CAD_BLUE))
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
                        // In 3D Viewport: pick a plane or planar face first, then start a BRAND NEW sketch!
                        let has_smart_target =
                            selected_plane.is_some() || selection.primary_face() != 0;
                        if has_smart_target {
                            let target_txt = if let Some(pt) = selected_plane {
                                match pt {
                                    PlaneTarget::Standard(bp) => bp.short_label().to_string(),
                                    PlaneTarget::Feature(fid) => format!("Ref #{fid}"),
                                }
                            } else {
                                format!("Flaeche #{}", selection.primary_face())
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
                        } else {
                            ui.menu_button(
                                RichText::new("+ Neue Skizze").strong().color(HAINBUCH_RED),
                                |ui| {
                                    ui.label(RichText::new("Standard-Ebenen:").small().strong());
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
                                    if ui.button("Auf markierter 3D-Planflaeche").clicked() {
                                        action = RibbonAction::NewSketchOnFace;
                                        ui.close_menu();
                                    }
                                },
                            );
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
                        ui.label(
                            RichText::new(
                                "Ebene oder Planflaeche im 3D anklicken -> '+ Neue Skizze' (bestehende Skizzen sind geschuetzt)",
                            )
                            .small()
                            .color(CAD_MUTED),
                        );
                    }
                }
                RibbonTab::Features => {
                    for (lbl, cmd) in [
                        ("Austragen", PendingFeatureType::ExtrudeBoss),
                        ("Schnitt", PendingFeatureType::ExtrudeCut),
                        ("Rotation", PendingFeatureType::RevolveBoss),
                        ("Bohrung", PendingFeatureType::HoleWizard),
                        ("Verrundung", PendingFeatureType::Fillet),
                        ("Fase", PendingFeatureType::Chamfer),
                        ("Ref-Ebene", PendingFeatureType::RefPlane),
                    ] {
                        if ui.button(lbl).clicked() {
                            *center_mode = CenterMode::Viewport3D;
                            action = RibbonAction::StartFeatureCmd(cmd);
                        }
                    }
                    ui.separator();
                    ui.menu_button("Weitere Features", |ui| {
                        for (lbl, cmd) in [
                            ("Lochkreis-Muster", PendingFeatureType::BoltCircle),
                            ("Asymmetrische Fase", PendingFeatureType::AsymmetricChamfer),
                            ("Wandung (Shell)", PendingFeatureType::Shell),
                            ("Ausformung (Loft)", PendingFeatureType::LoftConic),
                            ("Koerper spiegeln", PendingFeatureType::MirrorBody),
                            ("Formschraege (Draft)", PendingFeatureType::Draft),
                            ("Lineares Muster", PendingFeatureType::LinearPattern),
                            ("Kreismuster (Koerper)", PendingFeatureType::CircularBodyPattern),
                            ("Boolesche Operation", PendingFeatureType::BooleanCombine),
                        ] {
                            if ui.button(lbl).clicked() {
                                *center_mode = CenterMode::Viewport3D;
                                action = RibbonAction::StartFeatureCmd(cmd);
                                ui.close_menu();
                            }
                        }
                    });
                }
                RibbonTab::Evaluate => {
                    let measuring = tool == ViewportTool::Measure;
                    if ui.selectable_label(measuring, "Messen").clicked() {
                        action = RibbonAction::ToggleMeasure;
                    }
                    if ui.button("Masse").clicked() {
                        action = RibbonAction::ToggleMassModal;
                    }
                    if ui.selectable_label(section.enabled, "Schnitt").clicked() {
                        section.enabled = !section.enabled;
                    }
                    ui.separator();
                    ui.label(RichText::new("Filter:").small().strong());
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
                    egui::ComboBox::from_id_salt("material_combo_v3")
                        .selected_text(ctrl.doc.material.name())
                        .width(175.0)
                        .show_ui(ui, |ui| {
                            for mat in MaterialKind::ALL {
                                if ui
                                    .selectable_value(&mut ctrl.doc.material, mat, mat.name())
                                    .clicked()
                                {
                                    ctrl.mass_grams = (ctrl.mass_props.volume_mm3 / 1000.0)
                                        * ctrl.doc.material.density_g_cm3();
                                    ctrl.dirty = true;
                                }
                            }
                        });
                }
                RibbonTab::Parameters => {
                    ui.label("Globale Parameter & Gleichungen (automatischer Rebuild).");
                    if ui.button("Zurueck zu 3D").clicked() {
                        *center_mode = CenterMode::Viewport3D;
                        *ribbon_tab = RibbonTab::Features;
                    }
                }
                RibbonTab::Assembly => {
                    ui.label("3D-Baugruppe (Komponenten, 6-DOF Mates, Explosion, Kollision, BOM).");
                    if ui.button("Zurueck zu 3D").clicked() {
                        *center_mode = CenterMode::Viewport3D;
                        *ribbon_tab = RibbonTab::Features;
                    }
                }
                RibbonTab::Drawing => {
                    ui.label("2D-Zeichnungsableitung (HLR, Schnitt A-A, ISO-Masse, SVG/PDF/DXF).");
                    if ui.button("Zurueck zu 3D").clicked() {
                        *center_mode = CenterMode::Viewport3D;
                        *ribbon_tab = RibbonTab::Features;
                    }
                }
                RibbonTab::Fem => {
                    ui.label("Struktur-FEM (Gmsh Tet4 / Hex8, Netzkonvergenz).");
                    if ui.button("Zurueck zu 3D").clicked() {
                        *center_mode = CenterMode::Viewport3D;
                        *ribbon_tab = RibbonTab::Features;
                    }
                }
                RibbonTab::Cam => {
                    ui.label("CAM / CNC (Rohteil, Spannmittel, Werkzeugwege, G-Code Entwurf).");
                    if ui.button("Zurueck zu 3D").clicked() {
                        *center_mode = CenterMode::Viewport3D;
                        *ribbon_tab = RibbonTab::Features;
                    }
                }
            });
        });

    action
}
