//! SOLIDWORKS-style CommandManager Ribbon (Top Panel):
//! All 3D feature tools launch interactive PropertyManager commands with live 3D preview & OK/Cancel.

use crate::commands::PendingFeatureType;
use crate::document::DocumentController;
use crate::ui::theme::{CAD_BLUE, HAINBUCH_RED};
use crate::ui::{CenterMode, RibbonTab, ViewportTool};
use crate::viewport::{SectionViewManager, SelectionEngine, SelectionFilter};
use egui::RichText;
use hainbuch_core::{BasePlane, MaterialKind};

pub enum RibbonAction {
    None,
    StartFeatureCmd(PendingFeatureType),
    NewSketchOnPlane(BasePlane),
    NewSketchOnSelectedRefPlane,
    NewSketchOnFace,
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
    tool: ViewportTool,
    selection: &mut SelectionEngine,
    section: &mut SectionViewManager,
) -> RibbonAction {
    let mut action = RibbonAction::None;

    egui::TopBottomPanel::top("command_manager_v3")
        .exact_height(88.0)
        .show(ctx, |ui| {
            // Row 1: Brand + Tabs + Quick Actions (Undo / Redo / Rebuild)
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new("HAINBUCH CAD 3.1")
                        .strong()
                        .size(14.0)
                        .color(HAINBUCH_RED),
                );
                ui.separator();

                for (tab, label, mode) in [
                    (RibbonTab::Features, "Features", CenterMode::Viewport3D),
                    (RibbonTab::Sketch, "Skizze", CenterMode::Sketch2D),
                    (RibbonTab::Parameters, "Parameter", CenterMode::Parameters),
                    (RibbonTab::Assembly, "Baugruppe", CenterMode::Assembly),
                    (RibbonTab::Drawing, "Zeichnung", CenterMode::Drawing),
                    (RibbonTab::Fem, "FEM", CenterMode::Fem),
                    (RibbonTab::Cam, "CAM", CenterMode::Cam),
                    (RibbonTab::Evaluate, "Evaluieren", CenterMode::Viewport3D),
                    (RibbonTab::File, "Datei", CenterMode::Viewport3D),
                ] {
                    if ui.selectable_label(*ribbon_tab == tab, label).clicked() {
                        *ribbon_tab = tab;
                        *center_mode = mode;
                    }
                }

                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui.button("Rebuild (Ctrl+B)").clicked() {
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

            // Row 2: Active Tab Commands
            ui.horizontal_wrapped(|ui| match *ribbon_tab {
                RibbonTab::Features => {
                    for (lbl, cmd) in [
                        ("Austragen", PendingFeatureType::ExtrudeBoss),
                        ("Schnitt", PendingFeatureType::ExtrudeCut),
                        ("Rotation", PendingFeatureType::RevolveBoss),
                        ("Bohrung (ISO)", PendingFeatureType::HoleWizard),
                        ("Lochkreis", PendingFeatureType::BoltCircle),
                    ] {
                        if ui.button(lbl).clicked() {
                            *center_mode = CenterMode::Viewport3D;
                            action = RibbonAction::StartFeatureCmd(cmd);
                        }
                    }
                    ui.separator();
                    for (lbl, cmd) in [
                        ("Verrundung", PendingFeatureType::Fillet),
                        ("Fase", PendingFeatureType::Chamfer),
                        ("Asym. Fase", PendingFeatureType::AsymmetricChamfer),
                        ("Wandung", PendingFeatureType::Shell),
                        ("Ausformung", PendingFeatureType::LoftConic),
                        ("Spiegeln", PendingFeatureType::MirrorBody),
                        ("Formschraege", PendingFeatureType::Draft),
                        ("Lin. Muster", PendingFeatureType::LinearPattern),
                        ("Kreismuster", PendingFeatureType::CircularBodyPattern),
                        ("Boolesch", PendingFeatureType::BooleanCombine),
                        ("Ref-Ebene", PendingFeatureType::RefPlane),
                    ] {
                        if ui.button(lbl).clicked() {
                            *center_mode = CenterMode::Viewport3D;
                            action = RibbonAction::StartFeatureCmd(cmd);
                        }
                    }
                }
                RibbonTab::Sketch => {
                    ui.label(RichText::new("Neue Skizze:").small().strong());
                    for plane in BasePlane::ALL_SIX {
                        if ui
                            .button(plane.short_label())
                            .on_hover_text(format!("Neue 2D-Skizze auf {}", plane.label()))
                            .clicked()
                        {
                            action = RibbonAction::NewSketchOnPlane(plane);
                        }
                    }
                    ui.separator();
                    if ui
                        .button("Auf Ref-Ebene")
                        .on_hover_text("Parametrische Skizze dauerhaft an gewaehlte Referenzebene binden")
                        .clicked()
                    {
                        action = RibbonAction::NewSketchOnSelectedRefPlane;
                    }
                    if ui.button("Auf Flaeche").clicked() {
                        action = RibbonAction::NewSketchOnFace;
                    }
                    ui.separator();
                    if ui.button("Zurueck zu 3D").clicked() {
                        *center_mode = CenterMode::Viewport3D;
                        *ribbon_tab = RibbonTab::Features;
                    }
                }
                RibbonTab::Parameters => {
                    ui.label("Globale Parameter & Gleichungen (automatischer Rebuild bei Aenderung).");
                    if ui.button("Zurueck zu 3D").clicked() {
                        *center_mode = CenterMode::Viewport3D;
                        *ribbon_tab = RibbonTab::Features;
                    }
                }
                RibbonTab::Assembly => {
                    ui.label("Interaktive 3D-Baugruppe (Teile einfuegen, 6-DOF Mates, Explosion, Kollision, BOM).");
                    if ui.button("Zurueck zu 3D").clicked() {
                        *center_mode = CenterMode::Viewport3D;
                        *ribbon_tab = RibbonTab::Features;
                    }
                }
                RibbonTab::Drawing => {
                    ui.label("Interaktive 2D-Zeichnung (Ansichten ziehen, manuelle ISO-Masse, Bezugszeichen, SVG/PDF/DXF).");
                    if ui.button("Zurueck zu 3D").clicked() {
                        *center_mode = CenterMode::Viewport3D;
                        *ribbon_tab = RibbonTab::Features;
                    }
                }
                RibbonTab::Fem => {
                    ui.label("Struktur-FEM (Gmsh Conformal Tet4 / Hex8, Flaechen-Bindung, Netzkonvergenz).");
                    if ui.button("Zurueck zu 3D").clicked() {
                        *center_mode = CenterMode::Viewport3D;
                        *ribbon_tab = RibbonTab::Features;
                    }
                }
                RibbonTab::Cam => {
                    ui.label("CAM / CNC (Rohteil, Spannmittel, Werkzeugbibliothek, Swept-Capsule Safety, G-Code Entwurf).");
                    if ui.button("Zurueck zu 3D").clicked() {
                        *center_mode = CenterMode::Viewport3D;
                        *ribbon_tab = RibbonTab::Features;
                    }
                }
                RibbonTab::Evaluate => {
                    let measuring = tool == ViewportTool::Measure;
                    if ui.selectable_label(measuring, "Messen").clicked() {
                        action = RibbonAction::ToggleMeasure;
                    }
                    if ui.button("Masseneigenschaften").clicked() {
                        action = RibbonAction::ToggleMassModal;
                    }
                    if ui
                        .selectable_label(section.enabled, "Echte Schnittansicht (OCCT)")
                        .clicked()
                    {
                        section.enabled = !section.enabled;
                    }
                    ui.separator();
                    ui.label(RichText::new("Auswahlfilter:").small().strong());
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
                    ui.label("Werkstoff:");
                    egui::ComboBox::from_id_salt("material_combo_v3")
                        .selected_text(ctrl.doc.material.name())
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
                RibbonTab::File => {
                    if ui.button("Neues Teil").clicked() {
                        action = RibbonAction::NewEmptyPart;
                    }
                    if ui.button("HAINBUCH Spannflansch").clicked() {
                        action = RibbonAction::LoadSampleFlange;
                    }
                    ui.separator();
                    if ui.button("Oeffnen .hcad").clicked() {
                        action = RibbonAction::OpenHcad;
                    }
                    if ui.button("Speichern .hcad").clicked() {
                        action = RibbonAction::SaveHcad;
                    }
                    if ui.button("Speichern unter...").clicked() {
                        action = RibbonAction::SaveAsHcad;
                    }
                    ui.separator();
                    if ui
                        .button(RichText::new("Projektpaket .hcproj oeffnen").color(CAD_BLUE))
                        .clicked()
                    {
                        action = RibbonAction::OpenProjectPackage;
                    }
                    if ui
                        .button(RichText::new("Projektpaket .hcproj speichern").color(CAD_BLUE))
                        .on_hover_text("Packt Teil, Zeichnung, Baugruppe und alle externen STEP-Dateien portabel in eine .hcproj Datei")
                        .clicked()
                    {
                        action = RibbonAction::SaveProjectPackage;
                    }
                    ui.separator();
                    if ui.button("Import .STEP").clicked() {
                        action = RibbonAction::ImportStep;
                    }
                    if ui
                        .add_enabled(ctrl.solid.is_some(), egui::Button::new("Export .STEP"))
                        .clicked()
                    {
                        action = RibbonAction::ExportStep;
                    }
                    if ui
                        .add_enabled(ctrl.solid.is_some(), egui::Button::new("Export .STL"))
                        .clicked()
                    {
                        action = RibbonAction::ExportStl;
                    }
                    if ui.button("Autosave wiederherstellen").clicked() {
                        action = RibbonAction::RestoreAutosave;
                    }
                }
            });
        });

    action
}
