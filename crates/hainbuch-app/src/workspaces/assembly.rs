//! Interactive 3D Assembly Workspace:
//! - Insert external `.hcad` / `.step` parts directly from filesystem
//! - Move / Rotate / Fix / Float components interactively with live 6-DOF SE(3) solver updates
//! - Create & delete Mates (Coincident, Concentric, Distance, Angle, Parallel, Perpendicular, Revolute, Slider)
//! - Interactive 3D projected viewport of solved assembly components + Explosion lines + Collision highlight + BOM

use crate::ui::theme::{CAD_AMBER, CAD_BLUE, CAD_GREEN, CAD_NAVY, HAINBUCH_RED};
use crate::viewport::OrbitCamera;
use egui::{Color32, FontId, Pos2, RichText, Sense, Stroke, Vec2};
use glam::Vec4;
use hainbuch_core::assembly::{
    bom_to_csv, AssemblyBuildOutput, AssemblyComponent, AssemblyDocument, AssemblyMate,
    AssemblySolveStatus, ComponentDofStatus, ComponentSource, MateAxis, MateKind, MateStatus,
};
use hainbuch_core::PartDocument;
use std::collections::HashSet;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NewMateChoice {
    Coincident,
    Concentric,
    Distance,
    Angle,
    Parallel,
    Perpendicular,
    Revolute,
    Slider,
}

impl NewMateChoice {
    pub fn label_de(self) -> &'static str {
        match self {
            NewMateChoice::Coincident => "Deckungsgleich (Coincident)",
            NewMateChoice::Concentric => "Konzentrisch (Concentric)",
            NewMateChoice::Distance => "Abstand (Distance)",
            NewMateChoice::Angle => "Winkel (Angle)",
            NewMateChoice::Parallel => "Parallel",
            NewMateChoice::Perpendicular => "Senkrecht",
            NewMateChoice::Revolute => "Drehgelenk (Revolute)",
            NewMateChoice::Slider => "Schiebegelenk (Slider)",
        }
    }
}

pub struct AssemblyWorkspaceState {
    pub assembly: AssemblyDocument,
    pub assembly_out: Option<AssemblyBuildOutput>,
    pub selected_comp: Option<u32>,
    pub preview_camera: OrbitCamera,

    // Interactive Mate Creator inputs
    pub mate_comp_a: u32,
    pub mate_comp_b: u32,
    pub mate_choice: NewMateChoice,
    pub mate_axis: MateAxis,
    pub mate_value: f64,
}

impl Default for AssemblyWorkspaceState {
    fn default() -> Self {
        let asm = AssemblyDocument::sample_hainbuch_chuck_assembly();
        let a = asm.components.first().map(|c| c.id).unwrap_or(1);
        let b = asm.components.get(1).map(|c| c.id).unwrap_or(2);
        let mut cam = OrbitCamera::default();
        cam.distance = 280.0;
        Self {
            assembly: asm,
            assembly_out: None,
            selected_comp: Some(b),
            preview_camera: cam,
            mate_comp_a: a,
            mate_comp_b: b,
            mate_choice: NewMateChoice::Concentric,
            mate_axis: MateAxis::Y,
            mate_value: 20.0,
        }
    }
}

pub fn ui_assembly(
    state: &mut AssemblyWorkspaceState,
    ui: &mut egui::Ui,
    active_part: &PartDocument,
    status_toast: &mut String,
) {
    let mut need_solve = state.assembly_out.is_none();

    ui.heading(RichText::new("Interaktive Baugruppe (6-DOF SE(3) Solver & 3D-Ansicht)").color(HAINBUCH_RED));

    // Top Assembly Action Bar
    ui.horizontal_wrapped(|ui| {
        if ui.button("+ Aktives Teil einfuegen").clicked() {
            let id = next_comp_id(&state.assembly);
            let offset_x = (state.assembly.components.len() as f64) * 90.0;
            state.assembly.components.push(AssemblyComponent {
                id,
                name: format!("{}_{id}", active_part.name),
                part_number: format!("HB-P{id:03}"),
                source: ComponentSource::EmbeddedPart(Box::new(active_part.clone())),
                translation_mm: [offset_x, 0.0, 0.0],
                rotation_deg: [0.0, 0.0, 0.0],
                fixed: state.assembly.components.is_empty(),
                suppressed: false,
                color: [0.55, 0.62, 0.72],
            });
            state.selected_comp = Some(id);
            need_solve = true;
            *status_toast = format!("Aktives Teil als Komponente #{id} eingefuegt");
        }
        if ui.button("+ Datei (.hcad / .step) einfuegen").clicked() {
            if let Some(p) = rfd::FileDialog::new()
                .add_filter("CAD Teil / STEP", &["hcad", "json", "step", "stp", "STEP", "STP"])
                .pick_file()
            {
                let ext = p
                    .extension()
                    .and_then(|e| e.to_str())
                    .unwrap_or("")
                    .to_ascii_lowercase();
                let fname = p
                    .file_stem()
                    .map(|s| s.to_string_lossy().to_string())
                    .unwrap_or_else(|| "ImportTeil".into());
                let src_res: Result<ComponentSource, String> = if ext == "step" || ext == "stp" {
                    Ok(ComponentSource::StepFile { path: p.clone() })
                } else {
                    PartDocument::load_from_file(&p)
                        .map(|d| ComponentSource::EmbeddedPart(Box::new(d)))
                        .map_err(|e| e.to_string())
                };
                match src_res {
                    Ok(source) => {
                        let id = next_comp_id(&state.assembly);
                        let offset_x = (state.assembly.components.len() as f64) * 85.0;
                        state.assembly.components.push(AssemblyComponent {
                            id,
                            name: fname,
                            part_number: format!("HB-IMP-{id:03}"),
                            source,
                            translation_mm: [offset_x, 0.0, 0.0],
                            rotation_deg: [0.0, 0.0, 0.0],
                            fixed: state.assembly.components.is_empty(),
                            suppressed: false,
                            color: [0.46, 0.56, 0.70],
                        });
                        state.selected_comp = Some(id);
                        need_solve = true;
                        *status_toast = format!("Komponente aus {} hinzugefuegt", p.display());
                    }
                    Err(e) => *status_toast = format!("Ladefehler: {e}"),
                }
            }
        }
        if ui.button("HAINBUCH Spannfutter Beispiel").clicked() {
            state.assembly = AssemblyDocument::sample_hainbuch_chuck_assembly();
            state.selected_comp = state.assembly.components.get(1).map(|c| c.id);
            need_solve = true;
            *status_toast = "HAINBUCH Spannfutter-Baugruppe geladen".into();
        }
        if ui.button("Neu loesen").clicked() {
            need_solve = true;
        }
        ui.separator();
        ui.label("Explosion:");
        if ui
            .add(egui::Slider::new(&mut state.assembly.exploded_factor, 0.0..=2.0))
            .changed()
        {
            need_solve = true;
        }
        if let Some(ref out) = state.assembly_out {
            if ui.button("BOM CSV").clicked() {
                if let Some(p) = rfd::FileDialog::new()
                    .set_file_name("hainbuch_bom.csv")
                    .add_filter("CSV", &["csv"])
                    .save_file()
                {
                    let _ = std::fs::write(&p, bom_to_csv(&out.bom));
                    *status_toast = format!("BOM exportiert: {}", p.display());
                }
            }
            if let Some(ref solid) = out.compound_solid {
                if ui.button("Export .STEP").clicked() {
                    if let Some(p) = rfd::FileDialog::new()
                        .set_file_name("hainbuch_assembly.step")
                        .add_filter("STEP", &["step", "stp"])
                        .save_file()
                    {
                        if solid.export_step(&p).is_ok() {
                            *status_toast = format!("Assembly STEP exportiert: {}", p.display());
                        }
                    }
                }
            }
        }
    });

    if need_solve {
        let out = state.assembly.solve_and_build(0.35);
        state.assembly_out = Some(out);
    }

    // Live 3D Interactive Projected Assembly Preview Canvas (orbit/zoom + collision highlight + explosion lines!)
    if let Some(ref out) = state.assembly_out {
        ui.separator();
        let hits = out.collisions.iter().filter(|c| c.report.interferes).count();
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new(format!("Gesamtmasse: {:.1} g", out.total_mass_grams)).strong());
            ui.separator();
            ui.label(format!(
                "Schwerpunkt: ({:.1}, {:.1}, {:.1}) mm",
                out.center_of_gravity_mm[0],
                out.center_of_gravity_mm[1],
                out.center_of_gravity_mm[2]
            ));
            ui.separator();
            ui.label(format!(
                "Restfehler: {:.4} mm | {:.2}°",
                out.mate_residual_mm, out.mate_angular_residual_deg
            ));
            ui.separator();
            let (st_txt, st_col) = match out.solve_status {
                AssemblySolveStatus::FullyConstrained => ("Voll bestimmt (0 DOF)".to_string(), CAD_GREEN),
                AssemblySolveStatus::UnderConstrained => {
                    (format!("Unterbestimmt ({} DOF)", out.total_remaining_dof), CAD_AMBER)
                }
                AssemblySolveStatus::OverConstrained => {
                    (format!("Ueberbestimmt ({} DOF)", out.total_remaining_dof), CAD_AMBER)
                }
                AssemblySolveStatus::Inconsistent => ("INKONSISTENT / KONFLIKT!".to_string(), HAINBUCH_RED),
            };
            ui.colored_label(st_col, st_txt);
            ui.separator();
            if hits == 0 {
                ui.colored_label(CAD_GREEN, "0 Kollisionen (OK)");
            } else {
                ui.colored_label(HAINBUCH_RED, format!("[!] {hits} Kollision(en) erkannt!"));
            }
        });

        // Interactive 3D wireframe/shaded-edge preview of solved assembly
        draw_assembly_3d_preview(
            ui,
            out,
            &state.assembly,
            state.selected_comp,
            &mut state.preview_camera,
        );
    }

    ui.separator();

    // Interactive Component Position / Fix Editor + Mate Creator
    let mut comp_changed = false;
    let mut remove_comp_id: Option<u32> = None;
    let mut remove_mate_idx: Option<usize> = None;

    ui.columns(2, |cols| {
        // Left Column: Components + Interactive Move/Rotate/Fix
        cols[0].strong("Komponenten (Anklicken zum Verschieben/Fixieren)");
        for c in &mut state.assembly.components {
            let sel = state.selected_comp == Some(c.id);
            cols[0].horizontal(|ui| {
                if ui
                    .selectable_label(
                        sel,
                        format!(
                            "#{} {} {}",
                            c.id,
                            c.name,
                            if c.fixed { "[FIX]" } else { "[FREI]" }
                        ),
                    )
                    .clicked()
                {
                    state.selected_comp = Some(c.id);
                }
                if ui.checkbox(&mut c.fixed, "Fixiert").changed() {
                    comp_changed = true;
                }
                if ui.small_button("×").on_hover_text("Komponente entfernen").clicked() {
                    remove_comp_id = Some(c.id);
                }
            });
        }

        if let Some(sel_id) = state.selected_comp {
            if let Some(comp) = state.assembly.components.iter_mut().find(|c| c.id == sel_id) {
                cols[0].separator();
                cols[0].strong(format!("Position / Drehung: #{} {}", comp.id, comp.name));
                cols[0].horizontal(|ui| {
                    ui.label("Pos (mm):");
                    comp_changed |= ui.add(egui::DragValue::new(&mut comp.translation_mm[0]).prefix("X ").speed(1.0)).changed();
                    comp_changed |= ui.add(egui::DragValue::new(&mut comp.translation_mm[1]).prefix("Y ").speed(1.0)).changed();
                    comp_changed |= ui.add(egui::DragValue::new(&mut comp.translation_mm[2]).prefix("Z ").speed(1.0)).changed();
                });
                cols[0].horizontal(|ui| {
                    ui.label("Rot (°):");
                    comp_changed |= ui.add(egui::DragValue::new(&mut comp.rotation_deg[0]).prefix("Rx ").speed(2.0)).changed();
                    comp_changed |= ui.add(egui::DragValue::new(&mut comp.rotation_deg[1]).prefix("Ry ").speed(2.0)).changed();
                    comp_changed |= ui.add(egui::DragValue::new(&mut comp.rotation_deg[2]).prefix("Rz ").speed(2.0)).changed();
                });
            }
        }

        // Right Column: Interactive Mate Creator + Active Mates + BOM
        cols[1].strong("Neue Verknuepfung (Mate) hinzufuegen");
        let comp_list: Vec<(u32, String)> = state
            .assembly
            .components
            .iter()
            .map(|c| (c.id, format!("#{} {}", c.id, c.name)))
            .collect();
        cols[1].horizontal_wrapped(|ui| {
            egui::ComboBox::from_id_salt("mate_a_cb")
                .selected_text(format!("A: #{}", state.mate_comp_a))
                .width(95.0)
                .show_ui(ui, |ui| {
                    for (id, lbl) in &comp_list {
                        ui.selectable_value(&mut state.mate_comp_a, *id, lbl);
                    }
                });
            egui::ComboBox::from_id_salt("mate_b_cb")
                .selected_text(format!("B: #{}", state.mate_comp_b))
                .width(95.0)
                .show_ui(ui, |ui| {
                    for (id, lbl) in &comp_list {
                        ui.selectable_value(&mut state.mate_comp_b, *id, lbl);
                    }
                });
            egui::ComboBox::from_id_salt("mate_kind_cb")
                .selected_text(state.mate_choice.label_de())
                .show_ui(ui, |ui| {
                    for k in [
                        NewMateChoice::Coincident,
                        NewMateChoice::Concentric,
                        NewMateChoice::Distance,
                        NewMateChoice::Angle,
                        NewMateChoice::Parallel,
                        NewMateChoice::Perpendicular,
                        NewMateChoice::Revolute,
                        NewMateChoice::Slider,
                    ] {
                        ui.selectable_value(&mut state.mate_choice, k, k.label_de());
                    }
                });
        });
        cols[1].horizontal_wrapped(|ui| {
            ui.label("Achse:");
            for ax in [MateAxis::X, MateAxis::Y, MateAxis::Z] {
                ui.selectable_value(&mut state.mate_axis, ax, format!("{ax:?}"));
            }
            if matches!(state.mate_choice, NewMateChoice::Distance | NewMateChoice::Angle) {
                ui.add(
                    egui::DragValue::new(&mut state.mate_value)
                        .prefix("Wert ")
                        .speed(1.0),
                );
            }
            if ui.button("+ Mate hinzufuegen").clicked() && state.mate_comp_a != state.mate_comp_b {
                let kind = match state.mate_choice {
                    NewMateChoice::Coincident => MateKind::Coincident { axis: state.mate_axis, offset_mm: 0.0 },
                    NewMateChoice::Concentric => MateKind::Concentric { axis: state.mate_axis },
                    NewMateChoice::Distance => MateKind::Distance { axis: state.mate_axis, distance_mm: state.mate_value },
                    NewMateChoice::Angle => MateKind::Angle { axis: state.mate_axis, angle_deg: state.mate_value },
                    NewMateChoice::Parallel => MateKind::Parallel { axis: state.mate_axis },
                    NewMateChoice::Perpendicular => MateKind::Perpendicular { axis: state.mate_axis },
                    NewMateChoice::Revolute => MateKind::Revolute { axis: state.mate_axis, axial_offset_mm: 0.0 },
                    NewMateChoice::Slider => MateKind::Slider { axis: state.mate_axis, angle_deg: 0.0 },
                };
                let next_mid = state.assembly.mates.iter().map(|m| m.id).max().unwrap_or(0) + 1;
                state.assembly.mates.push(AssemblyMate {
                    id: next_mid,
                    name: format!("{:?} #{}-#{}", state.mate_choice, state.mate_comp_a, state.mate_comp_b),
                    comp_a: state.mate_comp_a,
                    comp_b: state.mate_comp_b,
                    kind,
                    anchor_a: None,
                    anchor_b: None,
                    suppressed: false,
                });
                comp_changed = true;
            }
        });

        cols[1].add_space(6.0);
        if let Some(ref out) = state.assembly_out {
            cols[1].strong("Aktive Verknuepfungen & Diagnose");
            egui::Grid::new("asm_mates_v3").striped(true).show(&mut cols[1], |ui| {
                ui.strong("Mate");
                ui.strong("Status");
                ui.strong("Fehler");
                ui.strong("");
                ui.end_row();
                for (i, md) in out.mate_diagnostics.iter().enumerate() {
                    ui.label(&md.name);
                    let (ms, mc) = match md.status {
                        MateStatus::Satisfied => ("OK", CAD_GREEN),
                        MateStatus::Redundant => ("Redundant", CAD_AMBER),
                        MateStatus::Conflicting => ("Konflikt!", HAINBUCH_RED),
                    };
                    ui.colored_label(mc, ms);
                    ui.label(format!("{:.3}mm/{:.1}°", md.residual_mm, md.angular_residual_deg));
                    if ui.small_button("×").clicked() {
                        remove_mate_idx = Some(i);
                    }
                    ui.end_row();
                }
            });

            cols[1].add_space(6.0);
            cols[1].strong("Stueckliste (BOM)");
            egui::Grid::new("asm_bom_v3").striped(true).show(&mut cols[1], |ui| {
                ui.strong("Pos");
                ui.strong("Art.-Nr.");
                ui.strong("Benennung");
                ui.strong("Menge");
                ui.strong("Masse");
                ui.end_row();
                for row in &out.bom {
                    ui.label(format!("{}", row.item_no));
                    ui.label(&row.part_number);
                    ui.label(&row.name);
                    ui.label(format!("{}x", row.quantity));
                    ui.label(format!("{:.1} g", row.total_mass_grams));
                    ui.end_row();
                }
            });

            // Per-component DOF table
            cols[0].add_space(8.0);
            cols[0].strong("Freiheitsgrade (Jacobian-Rang)");
            for c in &out.components {
                let st = match out.dof_status.get(&c.id) {
                    Some(ComponentDofStatus::Fixed) => "Fixiert (0 DOF)".to_string(),
                    Some(ComponentDofStatus::FullyConstrained) => "Voll bestimmt (0 DOF)".to_string(),
                    Some(ComponentDofStatus::UnderConstrained(d)) => format!("Unterbestimmt ({d} DOF)"),
                    None => "-".to_string(),
                };
                cols[0].label(RichText::new(format!("- {} - {:.1} g - {st}", c.name, c.mass_grams)).small());
            }
        }
    });

    if let Some(cid) = remove_comp_id {
        state.assembly.components.retain(|c| c.id != cid);
        state.assembly.mates.retain(|m| m.comp_a != cid && m.comp_b != cid);
        if state.selected_comp == Some(cid) {
            state.selected_comp = None;
        }
        comp_changed = true;
    }
    if let Some(mi) = remove_mate_idx {
        if mi < state.assembly.mates.len() {
            state.assembly.mates.remove(mi);
            comp_changed = true;
        }
    }
    if comp_changed {
        state.assembly_out = Some(state.assembly.solve_and_build(0.35));
    }
}

fn next_comp_id(asm: &AssemblyDocument) -> u32 {
    asm.components.iter().map(|c| c.id).max().unwrap_or(0) + 1
}

/// Interactive 3D projected viewport of the solved assembly with component colors,
/// collision alerts, and dashed explosion trace lines.
fn draw_assembly_3d_preview(
    ui: &mut egui::Ui,
    out: &AssemblyBuildOutput,
    asm: &AssemblyDocument,
    selected_comp: Option<u32>,
    cam: &mut OrbitCamera,
) {
    let w = (ui.available_width() - 4.0).max(320.0);
    let h = 240.0;
    let (rect, resp) = ui.allocate_exact_size(Vec2::new(w, h), Sense::click_and_drag());
    if resp.dragged() {
        let d = resp.drag_delta();
        if ui.input(|i| i.modifiers.shift) {
            cam.pan(d.x, d.y, rect.height());
        } else {
            cam.orbit(d.x, d.y);
        }
    }
    let scroll = ui.input(|i| i.smooth_scroll_delta.y);
    if resp.hovered() && scroll.abs() > 0.1 {
        cam.zoom(scroll);
    }

    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, 4.0, Color32::from_rgb(244, 247, 251));
    painter.rect_stroke(rect, 4.0_f32, Stroke::new(1.0_f32, Color32::from_rgb(205, 212, 224)), egui::StrokeKind::Inside);

    let aspect = rect.width() / rect.height().max(1.0);
    let vp = cam.view_proj(aspect);
    let project = |p: [f32; 3]| -> Option<Pos2> {
        let c = vp * Vec4::new(p[0], p[1], p[2], 1.0);
        if c.w <= 1e-4 {
            return None;
        }
        let ndc = c.truncate() / c.w;
        Some(Pos2::new(
            rect.left() + (ndc.x * 0.5 + 0.5) * rect.width(),
            rect.top() + (0.5 - ndc.y * 0.5) * rect.height(),
        ))
    };

    let colliding_ids: HashSet<u32> = out
        .collisions
        .iter()
        .filter(|c| c.report.interferes)
        .flat_map(|c| [c.comp_a_id, c.comp_b_id])
        .collect();

    // Draw each solved component's B-Rep edges
    for (idx, comp) in out.components.iter().enumerate() {
        let is_col = colliding_ids.contains(&comp.id) || comp.interferes;
        let is_sel = selected_comp == Some(comp.id);
        let base_col = if is_col {
            HAINBUCH_RED
        } else if is_sel {
            CAD_BLUE
        } else {
            let palette = [
                Color32::from_rgb(38, 52, 74),
                Color32::from_rgb(20, 118, 82),
                Color32::from_rgb(165, 92, 20),
                Color32::from_rgb(95, 60, 145),
            ];
            palette[idx % palette.len()]
        };
        let stroke = Stroke::new(if is_sel || is_col { 1.4_f32 } else { 1.0_f32 }, base_col);
        for seg in comp.mesh.edge_positions.chunks_exact(2) {
            if let (Some(a), Some(b)) = (project(seg[0]), project(seg[1])) {
                painter.line_segment([a, b], stroke);
            }
        }
        // Component label at solved translation
        let pos = [
            comp.translation_mm[0] as f32,
            comp.translation_mm[1] as f32 + 12.0,
            comp.translation_mm[2] as f32,
        ];
        if let Some(p) = project(pos) {
            painter.text(
                p,
                egui::Align2::CENTER_CENTER,
                format!("#{} {}", comp.id, comp.name),
                FontId::proportional(10.0),
                base_col,
            );
        }
        // Dashed explosion trace line back to origin when exploded view is active
        if asm.exploded_factor > 0.01 && idx > 0 {
            if let Some(orig) = asm.components.iter().find(|c| c.id == comp.id) {
                let unexploded = [
                    orig.translation_mm[0] as f32,
                    orig.translation_mm[1] as f32,
                    orig.translation_mm[2] as f32,
                ];
                let exploded = [
                    comp.translation_mm[0] as f32,
                    comp.translation_mm[1] as f32,
                    comp.translation_mm[2] as f32,
                ];
                if let (Some(p0), Some(p1)) = (project(unexploded), project(exploded)) {
                    painter.line_segment([p0, p1], Stroke::new(1.1_f32, CAD_AMBER));
                }
            }
        }
    }

    painter.text(
        rect.left_bottom() + Vec2::new(8.0, -6.0),
        egui::Align2::LEFT_BOTTOM,
        "3D Baugruppen-Ansicht: Ziehen = Orbit | Shift+Ziehen = Pan | Scroll = Zoom",
        FontId::proportional(10.0),
        CAD_NAVY,
    );
}
