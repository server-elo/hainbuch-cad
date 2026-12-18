//! Interactive 3D Assembly Workspace:
//! - Insert external `.hcad` / `.step` parts directly from filesystem
//! - Move / Rotate / Fix / Float components interactively with live 6-DOF SE(3) solver updates
//! - Create & delete Mates (Coincident, Concentric, Distance, Angle, Parallel, Perpendicular, Revolute, Slider)
//! - Interactive 3D projected viewport of solved assembly components + Explosion lines + Collision highlight + BOM

use crate::ui::theme::{CAD_AMBER, CAD_BLUE, CAD_GREEN, CAD_MUTED, CAD_NAVY, HAINBUCH_RED};
use crate::viewport::{
    CadViewportCallback, DisplayMode, OrbitCamera, STUDIO_BG_BOTTOM, STUDIO_BG_TOP,
};
use egui::{Color32, FontId, Pos2, RichText, Sense, Stroke, Vec2};
use glam::Vec4;
use hainbuch_core::assembly::{
    bom_to_csv, run_motion_study, AssemblyBuildOutput, AssemblyComponent, AssemblyDocument,
    AssemblyMate, AssemblyPattern, AssemblySolveStatus, ComponentDofStatus, ComponentSource,
    MateAxis, MateKind, MateStatus, MotionKind, MotionStudyReport,
};
use hainbuch_core::{generate_toolbox_part_document, PartDocument, ToolboxSpec};
use hainbuch_kernel::RenderMesh;
use std::collections::HashSet;
use std::sync::Arc;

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
    pub fit_camera_on_next_solve: bool,
    pub revision: u64,

    // Hardware-accelerated wgpu merged multi-color 3D assembly mesh cache
    pub gpu_mesh: Arc<RenderMesh>,
    pub gpu_vertex_colors: Arc<Vec<[f32; 3]>>,
    pub gpu_revision: u64,
    pub gpu_selected_comp: Option<u32>,
    pub display_mode: DisplayMode,
    pub show_grid: bool,

    // Interactive Mate Creator inputs
    pub mate_comp_a: u32,
    pub mate_comp_b: u32,
    pub mate_choice: NewMateChoice,
    pub mate_axis: MateAxis,
    pub mate_value: f64,

    // Kinematic Motion Study Sweep inputs & latest report
    pub motion_kind: MotionKind,
    pub motion_axis: MateAxis,
    pub motion_start: f64,
    pub motion_end: f64,
    pub motion_steps: usize,
    pub motion_report: Option<MotionStudyReport>,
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
            fit_camera_on_next_solve: true,
            revision: 0,
            gpu_mesh: Arc::new(RenderMesh::default()),
            gpu_vertex_colors: Arc::new(Vec::new()),
            gpu_revision: 1u64 << 62,
            gpu_selected_comp: None,
            display_mode: DisplayMode::ShadedWithEdges,
            show_grid: true,
            mate_comp_a: a,
            mate_comp_b: b,
            mate_choice: NewMateChoice::Concentric,
            mate_axis: MateAxis::Y,
            mate_value: 20.0,
            motion_kind: MotionKind::TranslateMm,
            motion_axis: MateAxis::Y,
            motion_start: 0.0,
            motion_end: -15.0,
            motion_steps: 6,
            motion_report: None,
        }
    }
}

impl AssemblyWorkspaceState {
    /// Replaces the active assembly document (e.g. from `.hcproj` or MCP live-sync)
    /// without bumping `revision` (preventing GUI->MCP echo loops) and schedules a
    /// fresh 6-DOF solve + camera auto-fit on the next frame.
    pub fn load_assembly(&mut self, asm: AssemblyDocument) {
        let a = asm.components.first().map(|c| c.id).unwrap_or(1);
        let b = asm.components.get(1).map(|c| c.id).unwrap_or(a);
        self.assembly = asm;
        self.assembly_out = None;
        self.selected_comp = Some(b);
        self.mate_comp_a = a;
        self.mate_comp_b = b;
        self.fit_camera_on_next_solve = true;
    }

    /// Inserts a parametric DIN/ISO Toolbox standard part directly into the active assembly.
    pub fn insert_toolbox_component(&mut self, spec: &ToolboxSpec) -> Result<u32, String> {
        let part_doc = generate_toolbox_part_document(spec).map_err(|e| e.to_string())?;
        let offset_x = (self.assembly.components.len() as f64) * 55.0;
        let id = self.assembly.add_part_component(
            spec.display_name(),
            spec.part_number(),
            part_doc,
            [offset_x, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            self.assembly.components.is_empty(),
            [0.64, 0.68, 0.74],
        );
        self.selected_comp = Some(id);
        self.assembly_out = None;
        self.revision = self.revision.saturating_add(1);
        Ok(id)
    }

    /// Rebuilds the merged per-vertex colored `RenderMesh` for the hardware-accelerated `wgpu`
    /// 3D assembly viewport (using each component's exact `.hcasm` RGB color, collision highlight,
    /// and selection highlight).
    pub fn rebuild_gpu_mesh(&mut self) {
        let Some(ref out) = self.assembly_out else {
            self.gpu_mesh = Arc::new(RenderMesh::default());
            self.gpu_vertex_colors = Arc::new(Vec::new());
            self.gpu_revision = (1u64 << 62) | ((self.gpu_revision + 1) & ((1u64 << 62) - 1));
            self.gpu_selected_comp = self.selected_comp;
            return;
        };
        let (merged, colors) =
            build_merged_colored_assembly_mesh(out, &self.assembly, self.selected_comp);
        self.gpu_mesh = Arc::new(merged);
        self.gpu_vertex_colors = Arc::new(colors);
        self.gpu_revision = (1u64 << 62) | ((self.gpu_revision + 1) & ((1u64 << 62) - 1));
        self.gpu_selected_comp = self.selected_comp;
    }
}

pub fn ui_assembly(
    state: &mut AssemblyWorkspaceState,
    ui: &mut egui::Ui,
    active_part: &PartDocument,
    status_toast: &mut String,
) {
    let mut need_solve = state.assembly_out.is_none();
    let mut user_mutated = false;

    ui.heading(
        RichText::new("Interaktive Baugruppe (6-DOF SE(3) Solver & 3D-Ansicht)")
            .color(HAINBUCH_RED),
    );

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
                flexible: false,
                suppressed: false,
                color: [0.55, 0.62, 0.72],
                material: None,
            });
            state.selected_comp = Some(id);
            need_solve = true;
            user_mutated = true;
            *status_toast = format!("Aktives Teil als Komponente #{id} eingefuegt");
        }
        if ui.button("+ Datei (.hcad / .step) einfuegen").clicked() {
            if let Some(p) = rfd::FileDialog::new()
                .add_filter(
                    "CAD Teil / STEP",
                    &["hcad", "json", "step", "stp", "STEP", "STP"],
                )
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
                            flexible: false,
                            suppressed: false,
                            color: [0.46, 0.56, 0.70],
                            material: None,
                        });
                        state.selected_comp = Some(id);
                        need_solve = true;
                        user_mutated = true;
                        *status_toast = format!("Komponente aus {} hinzugefuegt", p.display());
                    }
                    Err(e) => *status_toast = format!("Ladefehler: {e}"),
                }
            }
        }
        if ui.button("HAINBUCH Spannfutter Beispiel").clicked() {
            state.load_assembly(AssemblyDocument::sample_hainbuch_chuck_assembly());
            need_solve = true;
            user_mutated = true;
            *status_toast = "HAINBUCH Spannfutter-Baugruppe geladen".into();
        }
        if ui.button("Neu loesen").clicked() {
            need_solve = true;
        }
        if ui
            .button(format!("Ansicht: {}", state.display_mode.label()))
            .clicked()
        {
            state.display_mode = state.display_mode.next();
        }
        if ui.button("Einpassen").clicked() {
            if let Some(ref out) = state.assembly_out {
                if let Some((bmin, bmax)) = assembly_world_bbox(out) {
                    state.preview_camera.fit_bbox(bmin, bmax);
                }
            }
        }
        ui.separator();
        ui.label("Explosion:");
        if ui
            .add(egui::Slider::new(
                &mut state.assembly.exploded_factor,
                0.0..=2.0,
            ))
            .changed()
        {
            need_solve = true;
            user_mutated = true;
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
            if (out.compound_solid.is_some() || !out.component_parts.is_empty())
                && ui.button("Export .STEP").clicked()
            {
                if let Some(p) = rfd::FileDialog::new()
                    .set_file_name("hainbuch_assembly.step")
                    .add_filter("STEP", &["step", "stp"])
                    .save_file()
                {
                    if out.export_assembly_step(&p, &state.assembly.name).is_ok() {
                        *status_toast = format!("Assembly STEP exportiert: {}", p.display());
                    }
                }
            }
        }
    });

    if need_solve {
        let out = state.assembly.solve_and_build(0.35);
        if state.fit_camera_on_next_solve {
            if let Some((bmin, bmax)) = assembly_world_bbox(&out) {
                state.preview_camera.fit_bbox(bmin, bmax);
            }
            state.fit_camera_on_next_solve = false;
        }
        state.assembly_out = Some(out);
        state.rebuild_gpu_mesh();
    } else if state.gpu_selected_comp != state.selected_comp {
        state.rebuild_gpu_mesh();
    }

    // Live Hardware-Accelerated wgpu 3D Colored Shaded Assembly Viewport (PBR + depth + explosion lines)
    if let Some(ref out) = state.assembly_out {
        ui.separator();
        let hits = out
            .collisions
            .iter()
            .filter(|c| c.report.interferes)
            .count();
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
                AssemblySolveStatus::FullyConstrained => {
                    ("Voll bestimmt (0 DOF)".to_string(), CAD_GREEN)
                }
                AssemblySolveStatus::UnderConstrained => (
                    format!("Unterbestimmt ({} DOF)", out.total_remaining_dof),
                    CAD_AMBER,
                ),
                AssemblySolveStatus::OverConstrained => (
                    format!("Ueberbestimmt ({} DOF)", out.total_remaining_dof),
                    CAD_AMBER,
                ),
                AssemblySolveStatus::Inconsistent => {
                    ("INKONSISTENT / KONFLIKT!".to_string(), HAINBUCH_RED)
                }
            };
            ui.colored_label(st_col, st_txt);
            ui.separator();
            if hits == 0 {
                ui.colored_label(CAD_GREEN, "0 Kollisionen (OK)");
            } else {
                ui.colored_label(HAINBUCH_RED, format!("[!] {hits} Kollision(en) erkannt!"));
            }
        });

        draw_assembly_3d_preview(
            ui,
            out,
            &state.assembly,
            state.gpu_mesh.clone(),
            state.gpu_vertex_colors.clone(),
            state.gpu_revision,
            state.display_mode,
            state.show_grid,
            &mut state.preview_camera,
        );
    }

    ui.separator();

    // Interactive Component Position / Fix Editor + Mate Creator
    let mut comp_changed = false;
    let mut remove_comp_id: Option<u32> = None;
    let mut remove_mate_idx: Option<usize> = None;
    let mut remove_pattern_id: Option<u32> = None;

    ui.columns(2, |cols| {
        // Left Column: Components + Interactive Move/Rotate/Fix
        cols[0].strong("Komponenten (Anklicken zum Verschieben/Fixieren)");
        for c in &mut state.assembly.components {
            let sel = state.selected_comp == Some(c.id);
            let swatch = component_color32(c.color);
            cols[0].horizontal(|ui| {
                let (sw_rect, _) = ui.allocate_exact_size(Vec2::splat(10.0), Sense::hover());
                ui.painter().rect_filled(sw_rect, 2.0, swatch);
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
                if matches!(c.source, ComponentSource::SubAssembly(_))
                    && ui
                        .checkbox(&mut c.flexible, "Flexible")
                        .on_hover_text(
                            "Unterbaugruppe flexibel loesen (interne Freiheitsgrade aktivieren)",
                        )
                        .changed()
                {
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

        // Komponenten-Muster (Linear / Kreis / Spiegeln)
        cols[0].add_space(6.0);
        cols[0].separator();
        cols[0].strong("Komponenten-Muster (Linear / Kreis / Spiegeln)");
        let pat_source_id = state
            .selected_comp
            .filter(|id| state.assembly.components.iter().any(|c| c.id == *id))
            .or_else(|| state.assembly.components.first().map(|c| c.id));
        cols[0].horizontal_wrapped(|ui| {
            if ui
                .add_enabled(pat_source_id.is_some(), egui::Button::new("+ Linear-Muster"))
                .on_hover_text("Lineares 3x-Komponentenmuster entlang +X (60 mm) erzeugen")
                .clicked()
            {
                if let Some(src_id) = pat_source_id {
                    let pid = state.assembly.add_linear_pattern(
                        format!("Linear-Muster #{src_id}"),
                        src_id,
                        [1.0, 0.0, 0.0],
                        60.0,
                        3,
                        [0.0, 0.0, 1.0],
                        60.0,
                        1,
                    );
                    comp_changed = true;
                    *status_toast = format!("Lineares Komponentenmuster #{pid} hinzugefuegt");
                }
            }
            if ui
                .add_enabled(pat_source_id.is_some(), egui::Button::new("+ Kreis-Muster"))
                .on_hover_text("Kreismuster (4x 360 Grad um Y-Achse) erzeugen")
                .clicked()
            {
                if let Some(src_id) = pat_source_id {
                    let pid = state.assembly.add_circular_pattern(
                        format!("Kreis-Muster #{src_id}"),
                        src_id,
                        [0.0, 0.0, 0.0],
                        [0.0, 1.0, 0.0],
                        4,
                        360.0,
                    );
                    comp_changed = true;
                    *status_toast = format!("Kreis-Komponentenmuster #{pid} hinzugefuegt");
                }
            }
            if ui
                .add_enabled(pat_source_id.is_some(), egui::Button::new("+ Spiegeln"))
                .on_hover_text("Komponente an der YZ-Spiegelebene (X=0) spiegeln")
                .clicked()
            {
                if let Some(src_id) = pat_source_id {
                    let pid = state.assembly.add_mirror_pattern(
                        format!("Spiegeln #{src_id}"),
                        src_id,
                        [0.0, 0.0, 0.0],
                        [1.0, 0.0, 0.0],
                    );
                    comp_changed = true;
                    *status_toast = format!("Spiegelmuster #{pid} hinzugefuegt");
                }
            }
        });
        if state.assembly.patterns.is_empty() {
            cols[0].label(
                RichText::new("(Keine Komponenten-Muster aktiv)")
                    .small()
                    .color(CAD_MUTED),
            );
        } else {
            for pat in &state.assembly.patterns {
                let desc = match pat {
                    AssemblyPattern::Linear {
                        id,
                        name,
                        count_1,
                        step_1_mm,
                        ..
                    } => format!("#{id} {name} ({count_1}x, {step_1_mm:.0} mm)"),
                    AssemblyPattern::Circular {
                        id,
                        name,
                        count,
                        total_angle_deg,
                        ..
                    } => format!("#{id} {name} ({count}x, {total_angle_deg:.0}°)"),
                    AssemblyPattern::Mirror { id, name, .. } => {
                        format!("#{id} {name} (Spiegelebene)")
                    }
                };
                cols[0].horizontal(|ui| {
                    ui.label(RichText::new(desc).small().color(CAD_NAVY));
                    if ui
                        .small_button("×")
                        .on_hover_text("Komponenten-Muster entfernen")
                        .clicked()
                    {
                        remove_pattern_id = Some(pat.id());
                    }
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

            // Detailed Mate Failure / Redundancy Diagnostics (cause + suggestion)
            let problem_diags: Vec<_> = out
                .mate_diagnostics
                .iter()
                .filter(|d| d.status != MateStatus::Satisfied)
                .collect();
            if !problem_diags.is_empty() {
                cols[1].add_space(4.0);
                egui::Frame::group(cols[1].style())
                    .fill(Color32::from_rgb(254, 248, 242))
                    .show(&mut cols[1], |ui| {
                        ui.label(
                            RichText::new("Mate-Diagnose (Ursache & Loesungsvorschlag):")
                                .strong()
                                .small()
                                .color(HAINBUCH_RED),
                        );
                        for d in problem_diags {
                            let col = if d.severity == "error" { HAINBUCH_RED } else { CAD_AMBER };
                            let cause = d.cause_de.replace('\u{2194}', "<->");
                            ui.colored_label(col, RichText::new(format!("- {cause}")).small());
                            if !d.suggestion_de.is_empty() {
                                ui.label(
                                    RichText::new(format!("  Tipp: {}", d.suggestion_de))
                                        .small()
                                        .color(CAD_MUTED),
                                );
                            }
                        }
                    });
            }

            // Kinematic Motion Study (Sweep) Panel
            cols[1].add_space(6.0);
            cols[1].strong("Kinematik-Bewegungsstudie (Kollisions- & Abstandssweep)");
            cols[1].horizontal_wrapped(|ui| {
                ui.selectable_value(&mut state.motion_kind, MotionKind::TranslateMm, "Linear (mm)");
                ui.selectable_value(&mut state.motion_kind, MotionKind::RotateDeg, "Rotation (°)");
                for ax in [MateAxis::X, MateAxis::Y, MateAxis::Z] {
                    ui.selectable_value(&mut state.motion_axis, ax, format!("{ax:?}"));
                }
                ui.add(egui::DragValue::new(&mut state.motion_start).prefix("Start ").speed(1.0));
                ui.add(egui::DragValue::new(&mut state.motion_end).prefix("Ende ").speed(1.0));
                ui.add(egui::DragValue::new(&mut state.motion_steps).prefix("Schritte ").range(2..=24));
                let target_comp = state
                    .selected_comp
                    .and_then(|cid| state.assembly.components.iter().find(|c| c.id == cid))
                    .or_else(|| state.assembly.components.iter().find(|c| !c.fixed))
                    .or_else(|| state.assembly.components.first());
                if ui
                    .add_enabled(
                        target_comp.is_some(),
                        egui::Button::new(
                            RichText::new("Bewegungsstudie (Sweep)")
                                .strong()
                                .color(CAD_BLUE),
                        ),
                    )
                    .clicked()
                {
                    if let Some(tc) = target_comp {
                        let comp_id_str = tc.id.to_string();
                        let origin = tc.translation_mm;
                        let axis_dir = state.motion_axis.unit_vec();
                        let rep = run_motion_study(
                            &state.assembly,
                            &comp_id_str,
                            origin,
                            axis_dir,
                            state.motion_kind,
                            state.motion_start,
                            state.motion_end,
                            state.motion_steps,
                        );
                        *status_toast = if rep.any_collision {
                            format!(
                                "Bewegungsstudie '{}': Kollision ab {:.1} ({} Schritte, {:.0} ms)",
                                rep.component_name,
                                rep.first_collision_value.unwrap_or(0.0),
                                rep.frames.len(),
                                rep.elapsed_ms
                            )
                        } else {
                            format!(
                                "Bewegungsstudie '{}': Kollisionsfrei! Min. Abstand {:.2} mm ({:.0} ms)",
                                rep.component_name,
                                rep.overall_min_clearance_mm.unwrap_or(0.0),
                                rep.elapsed_ms
                            )
                        };
                        state.motion_report = Some(rep);
                    }
                }
            });
            if let Some(ref mrep) = state.motion_report {
                let unit = match mrep.kind {
                    MotionKind::TranslateMm => "mm",
                    MotionKind::RotateDeg => "°",
                };
                if mrep.any_collision {
                    cols[1].colored_label(
                        HAINBUCH_RED,
                        format!(
                            "Sweep '{}' ({} Frames): KOLLISION ab {:.2} {unit} | Min. Abstand {:.2} mm",
                            mrep.component_name,
                            mrep.frames.len(),
                            mrep.first_collision_value.unwrap_or(0.0),
                            mrep.overall_min_clearance_mm.unwrap_or(0.0)
                        ),
                    );
                } else {
                    cols[1].colored_label(
                        CAD_GREEN,
                        format!(
                            "Sweep '{}' ({} Frames): Kollisionsfrei! Min. Abstand {:.2} mm ({:.0} ms)",
                            mrep.component_name,
                            mrep.frames.len(),
                            mrep.overall_min_clearance_mm.unwrap_or(0.0),
                            mrep.elapsed_ms
                        ),
                    );
                }
            }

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

            // Detailed Mate Failure / Redundancy Diagnostics (cause + suggestion)
            let problem_diags: Vec<_> = out
                .mate_diagnostics
                .iter()
                .filter(|d| d.status != MateStatus::Satisfied)
                .collect();
            if !problem_diags.is_empty() {
                cols[1].add_space(4.0);
                egui::Frame::group(cols[1].style())
                    .fill(Color32::from_rgb(254, 248, 242))
                    .show(&mut cols[1], |ui| {
                        ui.label(
                            RichText::new("Mate-Diagnose (Ursache & Loesungsvorschlag):")
                                .strong()
                                .small()
                                .color(HAINBUCH_RED),
                        );
                        for d in problem_diags {
                            let col = if d.severity == "error" { HAINBUCH_RED } else { CAD_AMBER };
                            let cause = d.cause_de.replace('\u{2194}', "<->");
                            ui.colored_label(col, RichText::new(format!("- {cause}")).small());
                            if !d.suggestion_de.is_empty() {
                                ui.label(
                                    RichText::new(format!("  Tipp: {}", d.suggestion_de))
                                        .small()
                                        .color(CAD_MUTED),
                                );
                            }
                        }
                    });
            }

            // Kinematic Motion Study (Sweep) Panel
            cols[1].add_space(6.0);
            cols[1].strong("Kinematik-Bewegungsstudie (Kollisions- & Abstandssweep)");
            cols[1].horizontal_wrapped(|ui| {
                ui.selectable_value(&mut state.motion_kind, MotionKind::TranslateMm, "Linear (mm)");
                ui.selectable_value(&mut state.motion_kind, MotionKind::RotateDeg, "Rotation (°)");
                for ax in [MateAxis::X, MateAxis::Y, MateAxis::Z] {
                    ui.selectable_value(&mut state.motion_axis, ax, format!("{ax:?}"));
                }
                ui.add(egui::DragValue::new(&mut state.motion_start).prefix("Start ").speed(1.0));
                ui.add(egui::DragValue::new(&mut state.motion_end).prefix("Ende ").speed(1.0));
                ui.add(egui::DragValue::new(&mut state.motion_steps).prefix("Schritte ").range(2..=24));
                let target_comp = state
                    .selected_comp
                    .and_then(|cid| state.assembly.components.iter().find(|c| c.id == cid))
                    .or_else(|| state.assembly.components.iter().find(|c| !c.fixed))
                    .or_else(|| state.assembly.components.first());
                if ui
                    .add_enabled(
                        target_comp.is_some(),
                        egui::Button::new(
                            RichText::new("Bewegungsstudie (Sweep)")
                                .strong()
                                .color(CAD_BLUE),
                        ),
                    )
                    .clicked()
                {
                    if let Some(tc) = target_comp {
                        let comp_id_str = tc.id.to_string();
                        let origin = tc.translation_mm;
                        let axis_dir = state.motion_axis.unit_vec();
                        let rep = run_motion_study(
                            &state.assembly,
                            &comp_id_str,
                            origin,
                            axis_dir,
                            state.motion_kind,
                            state.motion_start,
                            state.motion_end,
                            state.motion_steps,
                        );
                        *status_toast = if rep.any_collision {
                            format!(
                                "Bewegungsstudie '{}': Kollision ab {:.1} ({} Schritte, {:.0} ms)",
                                rep.component_name,
                                rep.first_collision_value.unwrap_or(0.0),
                                rep.frames.len(),
                                rep.elapsed_ms
                            )
                        } else {
                            format!(
                                "Bewegungsstudie '{}': Kollisionsfrei! Min. Abstand {:.2} mm ({:.0} ms)",
                                rep.component_name,
                                rep.overall_min_clearance_mm.unwrap_or(0.0),
                                rep.elapsed_ms
                            )
                        };
                        state.motion_report = Some(rep);
                    }
                }
            });
            if let Some(ref mrep) = state.motion_report {
                let unit = match mrep.kind {
                    MotionKind::TranslateMm => "mm",
                    MotionKind::RotateDeg => "°",
                };
                if mrep.any_collision {
                    cols[1].colored_label(
                        HAINBUCH_RED,
                        format!(
                            "Sweep '{}' ({} Frames): KOLLISION ab {:.2} {unit} | Min. Abstand {:.2} mm",
                            mrep.component_name,
                            mrep.frames.len(),
                            mrep.first_collision_value.unwrap_or(0.0),
                            mrep.overall_min_clearance_mm.unwrap_or(0.0)
                        ),
                    );
                } else {
                    cols[1].colored_label(
                        CAD_GREEN,
                        format!(
                            "Sweep '{}' ({} Frames): Kollisionsfrei! Min. Abstand {:.2} mm ({:.0} ms)",
                            mrep.component_name,
                            mrep.frames.len(),
                            mrep.overall_min_clearance_mm.unwrap_or(0.0),
                            mrep.elapsed_ms
                        ),
                    );
                }
            }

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
        state
            .assembly
            .mates
            .retain(|m| m.comp_a != cid && m.comp_b != cid);
        state
            .assembly
            .patterns
            .retain(|p| p.source_component_id() != cid);
        if state.selected_comp == Some(cid) {
            state.selected_comp = None;
        }
        comp_changed = true;
    }
    if let Some(pid) = remove_pattern_id {
        state.assembly.patterns.retain(|p| p.id() != pid);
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
        state.rebuild_gpu_mesh();
        user_mutated = true;
    }
    if user_mutated {
        state.revision = state.revision.saturating_add(1);
    }
}

fn build_merged_colored_assembly_mesh(
    out: &AssemblyBuildOutput,
    asm: &AssemblyDocument,
    selected_comp: Option<u32>,
) -> (RenderMesh, Vec<[f32; 3]>) {
    let colliding_ids: HashSet<u32> = out
        .collisions
        .iter()
        .filter(|c| c.report.interferes)
        .flat_map(|c| [c.comp_a_id, c.comp_b_id])
        .collect();

    let total_verts: usize = out.components.iter().map(|c| c.mesh.positions.len()).sum();
    let total_indices: usize = out.components.iter().map(|c| c.mesh.indices.len()).sum();
    let total_edge_verts: usize = out
        .components
        .iter()
        .map(|c| c.mesh.edge_positions.len())
        .sum();

    let mut merged = RenderMesh {
        positions: Vec::with_capacity(total_verts),
        normals: Vec::with_capacity(total_verts),
        vert_face_ids: Vec::with_capacity(total_verts),
        indices: Vec::with_capacity(total_indices),
        edge_positions: Vec::with_capacity(total_edge_verts),
        edge_segment_ids: Vec::with_capacity(total_edge_verts),
        faces: Vec::new(),
        edges: Vec::new(),
    };
    let mut colors: Vec<[f32; 3]> = Vec::with_capacity(total_verts);

    for comp in &out.components {
        let base_idx = merged.positions.len() as u32;
        let n_v = comp.mesh.positions.len();
        if n_v == 0 {
            continue;
        }
        let is_col = colliding_ids.contains(&comp.id) || comp.interferes;
        let is_sel = selected_comp == Some(comp.id);
        let raw_col = asm
            .components
            .iter()
            .find(|c| c.id == comp.id)
            .map(|c| c.color)
            .unwrap_or([0.62, 0.66, 0.72]);
        let col = if is_col {
            [0.86, 0.14, 0.16]
        } else if is_sel {
            [
                raw_col[0] * 0.55 + 0.09 * 0.45,
                raw_col[1] * 0.55 + 0.42 * 0.45,
                raw_col[2] * 0.55 + 0.88 * 0.45,
            ]
        } else {
            raw_col
        };

        merged.positions.extend_from_slice(&comp.mesh.positions);
        for i in 0..n_v {
            merged
                .normals
                .push(comp.mesh.normals.get(i).copied().unwrap_or([0.0, 1.0, 0.0]));
            merged.vert_face_ids.push(0);
            colors.push(col);
        }
        for &idx in &comp.mesh.indices {
            if (idx as usize) < n_v {
                merged.indices.push(base_idx + idx);
            }
        }
        merged
            .edge_positions
            .extend_from_slice(&comp.mesh.edge_positions);
        for i in 0..comp.mesh.edge_positions.len() {
            merged
                .edge_segment_ids
                .push(comp.mesh.edge_segment_ids.get(i).copied().unwrap_or(0));
        }
    }
    (merged, colors)
}

fn component_color32(rgb: [f32; 3]) -> Color32 {
    let [r, g, b] = rgb;
    let lum = 0.299 * r + 0.587 * g + 0.114 * b;
    let scale = if lum > 0.72 { 0.72 / lum } else { 1.0 };
    Color32::from_rgb(
        (r * scale * 255.0).clamp(0.0, 255.0) as u8,
        (g * scale * 255.0).clamp(0.0, 255.0) as u8,
        (b * scale * 255.0).clamp(0.0, 255.0) as u8,
    )
}

fn assembly_world_bbox(out: &AssemblyBuildOutput) -> Option<([f64; 3], [f64; 3])> {
    let mut bmin = [f64::INFINITY; 3];
    let mut bmax = [f64::NEG_INFINITY; 3];
    let mut any = false;
    for comp in &out.components {
        for v in &comp.mesh.positions {
            any = true;
            for k in 0..3 {
                let val = v[k] as f64;
                if val < bmin[k] {
                    bmin[k] = val;
                }
                if val > bmax[k] {
                    bmax[k] = val;
                }
            }
        }
    }
    if any {
        Some((bmin, bmax))
    } else {
        None
    }
}

fn next_comp_id(asm: &AssemblyDocument) -> u32 {
    asm.components.iter().map(|c| c.id).max().unwrap_or(0) + 1
}

/// Hardware-accelerated wgpu 3D shaded multi-color assembly viewport with
/// full PBR lighting, depth buffering, orbit/pan/zoom, and optional explosion traces.
#[allow(clippy::too_many_arguments)]
fn draw_assembly_3d_preview(
    ui: &mut egui::Ui,
    out: &AssemblyBuildOutput,
    asm: &AssemblyDocument,
    gpu_mesh: Arc<RenderMesh>,
    gpu_vertex_colors: Arc<Vec<[f32; 3]>>,
    gpu_revision: u64,
    display_mode: DisplayMode,
    show_grid: bool,
    cam: &mut OrbitCamera,
) {
    let w = (ui.available_width() - 4.0).max(320.0);
    let h = (ui.available_height() * 0.54).clamp(320.0, 560.0);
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

    // Clean Hainbuch CAD studio backdrop gradient behind the wgpu 3D assembly pass
    let mut bg = egui::Mesh::default();
    let top_col = Color32::from_rgb(STUDIO_BG_TOP[0], STUDIO_BG_TOP[1], STUDIO_BG_TOP[2]);
    let bot_col = Color32::from_rgb(
        STUDIO_BG_BOTTOM[0],
        STUDIO_BG_BOTTOM[1],
        STUDIO_BG_BOTTOM[2],
    );
    bg.colored_vertex(rect.left_top(), top_col);
    bg.colored_vertex(rect.right_top(), top_col);
    bg.colored_vertex(rect.right_bottom(), bot_col);
    bg.colored_vertex(rect.left_bottom(), bot_col);
    bg.add_triangle(0, 1, 2);
    bg.add_triangle(0, 2, 3);
    ui.painter().add(egui::Shape::mesh(bg));

    let aspect = rect.width() / rect.height().max(1.0);
    let vp = cam.view_proj(aspect);

    let cb = CadViewportCallback {
        mesh: gpu_mesh,
        revision: gpu_revision,
        ghost_mesh: None,
        ghost_revision: 0,
        ghost_color: [0.0; 4],
        view_proj: vp,
        eye_pos: cam.eye().to_array(),
        base_color: [0.65, 0.70, 0.76],
        vertex_colors: Some(gpu_vertex_colors),
        cap_color: [0.82, 0.20, 0.22],
        display_mode,
        show_grid,
        show_planes: false,
        plane_items: Vec::new(),
        plane_half_size: 100.0,
        hover_face: 0,
        hover_edge: 0,
        selected_faces: Vec::new(),
        selected_edges: Vec::new(),
        cap_faces: Vec::new(),
        body_selected: false,
        fem_vertex_stress: None,
        fem_max_stress_mpa: 0.0,
        fem_overlay_revision: 0,
        cam_overlay_lines: Vec::new(),
        cam_overlay_revision: 0,
        thread_overlay_lines: Vec::new(),
        thread_overlay_revision: 0,
    };
    ui.painter()
        .add(egui_wgpu::Callback::new_paint_callback(rect, cb));

    let painter = ui.painter_at(rect);
    painter.rect_stroke(
        rect,
        4.0_f32,
        Stroke::new(1.0_f32, Color32::from_rgb(205, 212, 224)),
        egui::StrokeKind::Inside,
    );

    // Light 2D overlay: dashed explosion trace lines only when exploded view is active
    if asm.exploded_factor > 0.01 {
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
        for (idx, comp) in out.components.iter().enumerate().skip(1) {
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
                    painter.line_segment([p0, p1], Stroke::new(1.3_f32, CAD_AMBER));
                }
            }
            let _ = idx;
        }
    }

    painter.text(
        rect.left_bottom() + Vec2::new(8.0, -6.0),
        egui::Align2::LEFT_BOTTOM,
        "wgpu 3D Baugruppen-Ansicht (PBR Farbig): Ziehen = Orbit | Shift+Ziehen = Pan | Scroll = Zoom",
        FontId::proportional(10.0),
        CAD_NAVY,
    );
}
