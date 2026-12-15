//! SOLIDWORKS-level Engineering Workspaces for Hainbuch CAD Desktop:
//! - Interactive 2D Sketch Canvas
//! - Global Parameters & Equations Manager
//! - Assembly Mode (6-DOF Mates, Exploded View, Collisions, Clearance, CoG, BOM)
//! - 2D ISO Technical Drawings (Live HLR Vector Canvas + SVG/PDF/DXF Export)
//! - Structural FEM Simulation (+ 3-Level Mesh Convergence Study)
//! - CAM / CNC Toolpaths (ISO/Fanuc, Siemens 840D, Heidenhain TNC 640 + Safety Check)

use egui::{Color32, Pos2, Rect, RichText, Sense, Stroke, Vec2};
use hainbuch_core::assembly::{
    bom_to_csv, AssemblyBuildOutput, AssemblyDocument, AssemblySolveStatus, ComponentDofStatus,
    MateStatus,
};
use hainbuch_core::cam::{generate_cam_program, CamConfig, CamResult, PostProcessor};
use hainbuch_core::drawing::{
    compute_part_model_fingerprint, export_drawing_dxf, export_drawing_pdf, generate_drawing,
    DrawingApprovalChecklist, DrawingDocument, DrawingOutput, GdtCallout, GdtSymbol, SheetSize,
};
use hainbuch_core::fem::{
    find_gmsh_binary, run_fem_analysis, run_mesh_convergence, BoundarySide, FemConfig,
    FemMesherKind, FemResult, FemStatus, MeshConvergenceReport,
};
use hainbuch_core::{FeatureId, FeatureKind, PartDocument};
use hainbuch_kernel::{BrepSolid, MassProperties, RenderMesh};
use hainbuch_sketch::{Sketch2D, SketchEntity, SolveStatus};
use std::collections::HashMap;

pub struct EngineeringWorkspaces {
    // Parameters editor inputs
    pub new_param_name: String,
    pub new_param_expr: String,
    pub new_param_comment: String,
    pub bind_field: String,
    pub bind_expr: String,

    // Assembly
    pub assembly: AssemblyDocument,
    pub assembly_out: Option<AssemblyBuildOutput>,

    // Drawing
    pub drawing_cfg: DrawingDocument,
    pub drawing_out: Option<DrawingOutput>,
    pub new_gdt_sym: GdtSymbol,
    pub new_gdt_tol: f64,
    pub new_gdt_datum: String,
    pub new_gdt_note: String,
    pub drw_approver: String,
    pub drw_date_iso: String,
    pub drw_note: String,
    pub drw_checklist: DrawingApprovalChecklist,

    // FEM
    pub fem_cfg: FemConfig,
    pub fem_out: Option<FemResult>,
    pub fem_conv: Option<MeshConvergenceReport>,

    // CAM
    pub cam_cfg: CamConfig,
    pub cam_out: Option<CamResult>,
    pub cam_draft_ack: bool,

    // 2D Sketch Canvas
    pub sketch_zoom: f32,
    pub sketch_pan: Vec2,
    pub sketch_poly_sides: usize,
    pub sketch_poly_r: f64,
}

impl Default for EngineeringWorkspaces {
    fn default() -> Self {
        Self {
            new_param_name: "Neue_Groesse".into(),
            new_param_expr: "Flansch_D * 0.5".into(),
            new_param_comment: String::new(),
            bind_field: "depth_mm".into(),
            bind_expr: "Flansch_H".into(),
            assembly: AssemblyDocument::sample_hainbuch_chuck_assembly(),
            assembly_out: None,
            drawing_cfg: DrawingDocument::default(),
            drawing_out: None,
            new_gdt_sym: GdtSymbol::Flatness,
            new_gdt_tol: 0.01,
            new_gdt_datum: "A".into(),
            new_gdt_note: "Planflaeche".into(),
            drw_approver: String::new(),
            drw_date_iso: "2026-12-15".into(),
            drw_note: "Erstfreigabe".into(),
            drw_checklist: DrawingApprovalChecklist::default(),
            fem_cfg: FemConfig::default(),
            fem_out: None,
            fem_conv: None,
            cam_cfg: CamConfig::default(),
            cam_out: None,
            cam_draft_ack: false,
            sketch_zoom: 3.2,
            sketch_pan: Vec2::ZERO,
            sketch_poly_sides: 6,
            sketch_poly_r: 25.0,
        }
    }
}

impl EngineeringWorkspaces {
    /// Global Parameters & Equations panel (Stage 2). Returns true if PartDocument changed.
    pub fn ui_parameters(
        &mut self,
        ui: &mut egui::Ui,
        doc: &mut PartDocument,
        resolved: &HashMap<String, f64>,
        selected_feature: Option<FeatureId>,
    ) -> bool {
        let mut changed = false;
        ui.heading(RichText::new("Globale Parameter & Gleichungen").color(Color32::from_rgb(209, 18, 26)));
        ui.label(
            RichText::new("Unterstuetzt +, -, *, /, ^, Klammern, pi, sin, cos, tan, sqrt, abs, min, max mit Zyklenpruefung.")
                .small()
                .color(Color32::from_gray(90)),
        );
        ui.separator();

        // Existing parameters table
        let mut remove_idx: Option<usize> = None;
        egui::Grid::new("params_grid")
            .striped(true)
            .min_col_width(80.0)
            .show(ui, |ui| {
                ui.strong("Name");
                ui.strong("Gleichung");
                ui.strong("Wert");
                ui.strong("Kommentar");
                ui.strong("");
                ui.end_row();

                for (i, p) in doc.parameters.iter_mut().enumerate() {
                    ui.label(RichText::new(&p.name).strong());
                    if ui.text_edit_singleline(&mut p.expr).lost_focus() {
                        changed = true;
                    }
                    if let Some(val) = resolved.get(&p.name) {
                        ui.colored_label(
                            Color32::from_rgb(16, 124, 65),
                            format!("{val:.3} {}", p.unit),
                        );
                    } else {
                        ui.colored_label(Color32::from_rgb(200, 30, 30), "Fehler");
                    }
                    ui.label(&p.comment);
                    if ui.small_button("X").clicked() {
                        remove_idx = Some(i);
                    }
                    ui.end_row();
                }
            });
        if let Some(i) = remove_idx {
            doc.parameters.remove(i);
            changed = true;
        }

        ui.add_space(6.0);
        ui.horizontal(|ui| {
            ui.label("Neu:");
            ui.add(egui::TextEdit::singleline(&mut self.new_param_name).desired_width(110.0));
            ui.label("=");
            ui.add(egui::TextEdit::singleline(&mut self.new_param_expr).desired_width(140.0));
            ui.add(
                egui::TextEdit::singleline(&mut self.new_param_comment)
                    .hint_text("Kommentar")
                    .desired_width(130.0),
            );
            if ui.button("+ Parameter").clicked() && !self.new_param_name.trim().is_empty() {
                doc.set_parameter(
                    self.new_param_name.trim(),
                    self.new_param_expr.trim(),
                    "mm",
                    self.new_param_comment.trim(),
                );
                changed = true;
            }
        });

        ui.separator();
        ui.strong("Feature-Bindungen (Parameter -> Feature-Feld)");
        if let Some(fid) = selected_feature {
            ui.horizontal(|ui| {
                ui.label(format!("Feature #{fid} Feld:"));
                egui::ComboBox::from_id_salt("bind_field_cb")
                    .selected_text(&self.bind_field)
                    .show_ui(ui, |ui| {
                        for f in [
                            "depth_mm",
                            "radius_mm",
                            "distance_mm",
                            "dist1_mm",
                            "dist2_mm",
                            "diameter_mm",
                            "bolt_circle_dia_mm",
                            "hole_dia_mm",
                            "thickness_mm",
                            "angle_deg",
                            "offset_mm",
                            "height_mm",
                        ] {
                            ui.selectable_value(&mut self.bind_field, f.to_string(), f);
                        }
                    });
                ui.label("=");
                ui.add(egui::TextEdit::singleline(&mut self.bind_expr).desired_width(140.0));
                if ui.button("Binden").clicked() {
                    doc.bind_parameter(fid, self.bind_field.clone(), self.bind_expr.trim());
                    changed = true;
                }
            });
        } else {
            ui.label(
                RichText::new("Waehle links ein Feature aus, um eines seiner Felder an eine Gleichung zu binden.")
                    .small()
                    .color(Color32::from_gray(100)),
            );
        }

        let mut del_bind: Option<usize> = None;
        for (i, b) in doc.parameter_bindings.iter().enumerate() {
            ui.horizontal(|ui| {
                ui.label(format!("Feature #{} . {} = {}", b.feature_id, b.field, b.expr));
                if ui.small_button("X").clicked() {
                    del_bind = Some(i);
                }
            });
        }
        if let Some(i) = del_bind {
            doc.parameter_bindings.remove(i);
            changed = true;
        }
        changed
    }

    /// Assembly Workspace (Stage 4).
    pub fn ui_assembly(&mut self, ui: &mut egui::Ui, status_toast: &mut String) {
        ui.heading(RichText::new("Baugruppen (Assembly) & 6-DOF Verknuepfungen").color(Color32::from_rgb(209, 18, 26)));
        ui.horizontal(|ui| {
            if ui.button("HAINBUCH Spannfutter laden & loesen").clicked() {
                self.assembly = AssemblyDocument::sample_hainbuch_chuck_assembly();
                self.assembly_out = Some(self.assembly.solve_and_build(0.30));
                *status_toast = "Baugruppe geloest und aufgebaut".into();
            }
            if ui.button("Neu berechnen (Solve & Kollision)").clicked() {
                self.assembly_out = Some(self.assembly.solve_and_build(0.30));
                *status_toast = "Baugruppen-Solver aktualisiert".into();
            }
            ui.label("Explosion:");
            if ui
                .add(egui::Slider::new(&mut self.assembly.exploded_factor, 0.0..=2.0))
                .changed()
            {
                self.assembly_out = Some(self.assembly.solve_and_build(0.35));
            }
            if let Some(ref out) = self.assembly_out {
                if ui.button("Stueckliste CSV exportieren").clicked() {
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
                    if ui.button("Baugruppe STEP exportieren").clicked() {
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

        ui.separator();
        if self.assembly_out.is_none() {
            self.assembly_out = Some(self.assembly.solve_and_build(0.35));
        }
        if let Some(ref out) = self.assembly_out {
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
                if let Some(cl) = out.min_clearance_mm {
                    ui.label(format!("Min. Abstand: {cl:.2} mm"));
                    ui.separator();
                }
                ui.label(format!(
                    "Mate-Restfehler: {:.5} mm | {:.3} deg",
                    out.mate_residual_mm, out.mate_angular_residual_deg
                ));
                ui.separator();
                let (st_txt, st_col) = match out.solve_status {
                    AssemblySolveStatus::FullyConstrained => (
                        "Solver: Voll bestimmt (0 DOF)".to_string(),
                        Color32::from_rgb(16, 124, 65),
                    ),
                    AssemblySolveStatus::UnderConstrained => (
                        format!("Solver: Unterbestimmt ({} DOF)", out.total_remaining_dof),
                        Color32::from_rgb(180, 120, 10),
                    ),
                    AssemblySolveStatus::OverConstrained => (
                        format!("Solver: Ueberbestimmt ({} DOF)", out.total_remaining_dof),
                        Color32::from_rgb(200, 100, 20),
                    ),
                    AssemblySolveStatus::Inconsistent => (
                        "Solver: INKONSISTENT / KONFLIKT!".to_string(),
                        Color32::from_rgb(200, 30, 30),
                    ),
                };
                ui.colored_label(st_col, st_txt);
                ui.separator();
                if hits == 0 {
                    ui.colored_label(Color32::from_rgb(16, 124, 65), "0 Kollisionen (OK)");
                } else {
                    ui.colored_label(
                        Color32::from_rgb(200, 30, 30),
                        format!("{hits} Kollision(en) erkannt!"),
                    );
                }
            });

            ui.separator();
            ui.columns(2, |cols| {
                cols[0].strong("Komponenten & Freiheitsgrade (Jacobian-Rang)");
                egui::Grid::new("asm_comps").striped(true).show(&mut cols[0], |ui| {
                    ui.strong("Komponente");
                    ui.strong("Masse");
                    ui.strong("Status");
                    ui.end_row();
                    for c in &out.components {
                        ui.label(&c.name);
                        ui.label(format!("{:.1} g", c.mass_grams));
                        let st = match out.dof_status.get(&c.id) {
                            Some(ComponentDofStatus::Fixed) => "Fixiert (0 DOF)".to_string(),
                            Some(ComponentDofStatus::FullyConstrained) => "Voll bestimmt".to_string(),
                            Some(ComponentDofStatus::UnderConstrained(d)) => format!("Unterbestimmt ({d} DOF)"),
                            None => "-".to_string(),
                        };
                        ui.label(st);
                        ui.end_row();
                    }
                });

                cols[0].add_space(8.0);
                cols[0].strong("Verknuepfungen (Mates)");
                egui::Grid::new("asm_mates_diag").striped(true).show(&mut cols[0], |ui| {
                    ui.strong("Verknuepfung");
                    ui.strong("Status");
                    ui.strong("Linear / Winkel");
                    ui.end_row();
                    for md in &out.mate_diagnostics {
                        ui.label(&md.name);
                        let (ms, mc) = match md.status {
                            MateStatus::Satisfied => ("OK", Color32::from_rgb(16, 124, 65)),
                            MateStatus::Redundant => ("Redundant", Color32::from_rgb(200, 100, 20)),
                            MateStatus::Conflicting => ("Konflikt!", Color32::from_rgb(200, 30, 30)),
                        };
                        ui.colored_label(mc, ms);
                        ui.label(format!("{:.4} mm | {:.2} deg", md.residual_mm, md.angular_residual_deg));
                        ui.end_row();
                    }
                });

                cols[1].strong("Stueckliste (BOM)");
                egui::Grid::new("asm_bom").striped(true).show(&mut cols[1], |ui| {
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
            });
        }
    }

    /// 2D Technical Drawing Workspace with live vector preview (Stage 5).
    pub fn ui_drawing(
        &mut self,
        ui: &mut egui::Ui,
        doc: &PartDocument,
        solid: Option<&BrepSolid>,
        mesh: &RenderMesh,
        mass_props: &MassProperties,
        mass_grams: f64,
        status_toast: &mut String,
    ) {
        ui.heading(RichText::new("Technische 2D-Zeichnung (ISO HLR + Schnitt A-A + GD&T)").color(Color32::from_rgb(209, 18, 26)));
        ui.horizontal_wrapped(|ui| {
            egui::ComboBox::from_id_salt("drw_sheet_cb")
                .selected_text(self.drawing_cfg.sheet_size.label())
                .show_ui(ui, |ui| {
                    ui.selectable_value(&mut self.drawing_cfg.sheet_size, SheetSize::A4Landscape, "A4 Quer");
                    ui.selectable_value(&mut self.drawing_cfg.sheet_size, SheetSize::A3Landscape, "A3 Quer");
                });
            ui.checkbox(&mut self.drawing_cfg.show_hidden_lines, "Verdeckte Kanten");
            ui.checkbox(&mut self.drawing_cfg.include_section_view, "Schnitt A-A");
            ui.label("Rauheit:");
            ui.add(egui::TextEdit::singleline(&mut self.drawing_cfg.surface_finish).desired_width(60.0));
            ui.label("Toleranz:");
            ui.add(egui::TextEdit::singleline(&mut self.drawing_cfg.general_tolerance).desired_width(90.0));
            ui.label("Rev:");
            ui.add(egui::TextEdit::singleline(&mut self.drawing_cfg.revision).desired_width(34.0));

            if ui.button("Zeichnung ableiten (HLR)").clicked() {
                if let Some(s) = solid {
                    self.drawing_cfg.title = doc.name.clone();
                    self.drawing_out = Some(generate_drawing(
                        doc,
                        s,
                        mesh,
                        mass_props,
                        mass_grams,
                        &self.drawing_cfg,
                    ));
                    *status_toast = "2D-Zeichnung ueber OpenCASCADE HLR abgeleitet".into();
                }
            }
            if let Some(ref drw) = self.drawing_out {
                if ui.button("SVG").clicked() {
                    if let Some(p) = rfd::FileDialog::new()
                        .set_file_name(format!("{}.svg", doc.name))
                        .add_filter("SVG", &["svg"])
                        .save_file()
                    {
                        let _ = std::fs::write(&p, &drw.svg);
                        *status_toast = format!("SVG exportiert: {}", p.display());
                    }
                }
                if ui.button("PDF").clicked() {
                    if let Some(p) = rfd::FileDialog::new()
                        .set_file_name(format!("{}.pdf", doc.name))
                        .add_filter("PDF", &["pdf"])
                        .save_file()
                    {
                        let _ = std::fs::write(&p, export_drawing_pdf(drw));
                        *status_toast = format!("PDF exportiert: {}", p.display());
                    }
                }
                if ui.button("DXF").clicked() {
                    if let Some(p) = rfd::FileDialog::new()
                        .set_file_name(format!("{}.dxf", doc.name))
                        .add_filter("DXF", &["dxf"])
                        .save_file()
                    {
                        let _ = std::fs::write(&p, export_drawing_dxf(drw));
                        *status_toast = format!("DXF exportiert: {}", p.display());
                    }
                }
            }
        });
        // Explicit user-authored GD&T bar (0 fabricated defaults)
        ui.horizontal_wrapped(|ui| {
            ui.strong("GD&T (manuell):");
            egui::ComboBox::from_id_salt("gdt_sym_cb")
                .selected_text(self.new_gdt_sym.ascii_code())
                .show_ui(ui, |ui| {
                    for s in [
                        GdtSymbol::Flatness,
                        GdtSymbol::Parallelism,
                        GdtSymbol::Perpendicularity,
                        GdtSymbol::Concentricity,
                        GdtSymbol::Runout,
                        GdtSymbol::Position,
                    ] {
                        ui.selectable_value(&mut self.new_gdt_sym, s, s.label_de());
                    }
                });
            ui.add(egui::DragValue::new(&mut self.new_gdt_tol).range(0.001..=5.0).speed(0.005).prefix("t=").suffix(" mm"));
            ui.add(egui::TextEdit::singleline(&mut self.new_gdt_datum).desired_width(30.0).hint_text("Bezug"));
            ui.add(egui::TextEdit::singleline(&mut self.new_gdt_note).desired_width(110.0).hint_text("Hinweis"));
            if ui.small_button("+ GD&T").clicked() {
                self.drawing_cfg.gdt_callouts.push(GdtCallout {
                    symbol: self.new_gdt_sym,
                    tolerance_mm: self.new_gdt_tol,
                    datum: self.new_gdt_datum.clone(),
                    note: self.new_gdt_note.clone(),
                });
            }
            if !self.drawing_cfg.gdt_callouts.is_empty() && ui.small_button("Letztes entfernen").clicked() {
                self.drawing_cfg.gdt_callouts.pop();
            }
            ui.label(
                RichText::new(format!(
                    "{} GD&T aktiv | Automasse sind (REF)",
                    self.drawing_cfg.gdt_callouts.len()
                ))
                .small()
                .color(Color32::from_gray(95)),
            );
        });
        // Controlled auditable manufacturing approval workflow bound to true B-Rep + STEP + drawing SHA-256
        let current_model_fp = compute_part_model_fingerprint(doc, solid, mass_props, mesh);
        let invalid_reason = self.drawing_cfg.approval_invalidation_reason(&current_model_fp);
        let is_valid_now = invalid_reason.is_none();
        ui.horizontal_wrapped(|ui| {
            ui.strong("Freigabe-Workflow:");
            ui.checkbox(&mut self.drw_checklist.dimensions_verified, "Masse geprueft");
            ui.checkbox(&mut self.drw_checklist.tolerances_verified, "Toleranzen/GD&T geprueft");
            ui.checkbox(&mut self.drw_checklist.material_verified, "Werkstoff/Rauheit geprueft");
            ui.add(
                egui::TextEdit::singleline(&mut self.drw_approver)
                    .hint_text("Pruefer-Name")
                    .desired_width(110.0),
            );
            ui.add(
                egui::TextEdit::singleline(&mut self.drw_date_iso)
                    .hint_text("YYYY-MM-DD")
                    .desired_width(82.0),
            );
            if !is_valid_now {
                if ui.small_button("Fertigungsfreigabe erteilen").clicked() {
                    self.drawing_cfg.title = doc.name.clone();
                    match self.drawing_cfg.approve_for_manufacturing(
                        &self.drw_approver,
                        &self.drw_date_iso,
                        &self.drw_note,
                        self.drw_checklist.clone(),
                        &current_model_fp,
                    ) {
                        Ok(()) => {
                            if let Some(s) = solid {
                                self.drawing_out = Some(generate_drawing(
                                    doc,
                                    s,
                                    mesh,
                                    mass_props,
                                    mass_grams,
                                    &self.drawing_cfg,
                                ));
                            }
                            *status_toast = format!(
                                "Fertigungsfreigabe Rev. {} durch {} (SHA-256 gebunden) erteilt",
                                self.drawing_cfg.revision, self.drw_approver
                            );
                        }
                        Err(errs) => {
                            *status_toast = format!("Freigabe verweigert: {}", errs.join(" | "));
                        }
                    }
                }
                if self.drawing_cfg.approval.is_some() {
                    if let Some(ref reason) = invalid_reason {
                        ui.colored_label(Color32::from_rgb(200, 30, 30), format!("UNGUELTIG: {reason}"));
                    }
                }
            } else {
                ui.colored_label(
                    Color32::from_rgb(16, 124, 65),
                    format!(
                        "FREIGEGEBEN (Rev. {}, {} Hist., SHA:{})",
                        self.drawing_cfg.revision,
                        self.drawing_cfg.revision_history.len(),
                        &current_model_fp[..8.min(current_model_fp.len())]
                    ),
                );
                if ui.small_button("Freigabe widerrufen").clicked() {
                    self.drawing_cfg.revoke_approval();
                    if let Some(s) = solid {
                        self.drawing_out = Some(generate_drawing(
                            doc,
                            s,
                            mesh,
                            mass_props,
                            mass_grams,
                            &self.drawing_cfg,
                        ));
                    }
                    *status_toast = "Fertigungsfreigabe widerrufen (zurueck auf ENTWURF)".into();
                }
            }
        });
        ui.separator();

        if self.drawing_out.is_none() {
            if let Some(s) = solid {
                self.drawing_cfg.title = doc.name.clone();
                self.drawing_out = Some(generate_drawing(
                    doc,
                    s,
                    mesh,
                    mass_props,
                    mass_grams,
                    &self.drawing_cfg,
                ));
            }
        }

        if let Some(ref drw) = self.drawing_out {
            let avail = ui.available_size();
            let aspect = (drw.sheet_width_mm / drw.sheet_height_mm) as f32;
            let draw_w = (avail.x - 12.0).min((avail.y - 12.0) * aspect).max(320.0);
            let draw_h = draw_w / aspect;
            let (rect, _) = ui.allocate_exact_size(Vec2::new(draw_w, draw_h), Sense::hover());
            let painter = ui.painter_at(rect);

            let mm_to_px = |mx: f64, my: f64| -> Pos2 {
                Pos2::new(
                    rect.min.x + (mx / drw.sheet_width_mm) as f32 * rect.width(),
                    rect.min.y + (my / drw.sheet_height_mm) as f32 * rect.height(),
                )
            };

            // White sheet + ISO border
            painter.rect_filled(rect, 2.0_f32, Color32::WHITE);
            painter.rect_stroke(rect, 2.0_f32, Stroke::new(1.5_f32, Color32::from_rgb(30, 35, 45)), egui::StrokeKind::Inside);
            let inner = Rect::from_min_max(
                mm_to_px(18.0, 8.0),
                mm_to_px(drw.sheet_width_mm - 8.0, drw.sheet_height_mm - 8.0),
            );
            painter.rect_stroke(inner, 0.0_f32, Stroke::new(1.2_f32, Color32::from_rgb(20, 24, 32)), egui::StrokeKind::Inside);

            for v in &drw.views {
                let cx = 0.5 * (v.hlr.min_x + v.hlr.max_x);
                let cy = 0.5 * (v.hlr.min_y + v.hlr.max_y);
                let map_pt = |x: f32, y: f32| -> Pos2 {
                    let sx = v.center_mm[0] + (x as f64 - cx) * v.scale;
                    let sy = v.center_mm[1] - (y as f64 - cy) * v.scale;
                    mm_to_px(sx, sy)
                };
                if drw.config.show_hidden_lines {
                    let hidden_stroke = Stroke::new(0.8_f32, Color32::from_rgb(130, 145, 165));
                    for seg in &v.hlr.hidden {
                        painter.line_segment([map_pt(seg[0], seg[1]), map_pt(seg[2], seg[3])], hidden_stroke);
                    }
                }
                let vis_stroke = Stroke::new(1.3_f32, Color32::from_rgb(15, 20, 30));
                for seg in &v.hlr.visible {
                    painter.line_segment([map_pt(seg[0], seg[1]), map_pt(seg[2], seg[3])], vis_stroke);
                }
                let lbl_pos = mm_to_px(v.center_mm[0], v.center_mm[1] + 28.0);
                painter.text(
                    lbl_pos,
                    egui::Align2::CENTER_CENTER,
                    &v.label,
                    egui::FontId::proportional(10.0),
                    Color32::from_rgb(60, 68, 80),
                );
            }

            // Draft warning badge on live preview sheet whenever unapproved or invalidated after edits
            if !drw.approval_valid {
                let badge = Rect::from_min_max(
                    mm_to_px(21.0, 10.5),
                    mm_to_px(142.0, 17.5),
                );
                painter.rect_filled(badge, 2.0_f32, Color32::from_rgb(254, 242, 242));
                painter.rect_stroke(badge, 2.0_f32, Stroke::new(1.0_f32, Color32::from_rgb(209, 18, 26)), egui::StrokeKind::Inside);
                painter.text(
                    badge.center(),
                    egui::Align2::CENTER_CENTER,
                    "ENTWURF / UNVERIFIZIERT - KEINE FERTIGUNGSFREIGABE (REF)",
                    egui::FontId::proportional(9.5),
                    Color32::from_rgb(200, 16, 46),
                );
            }

            // Title block badge
            let tb = Rect::from_min_max(
                mm_to_px(drw.sheet_width_mm - 126.0, drw.sheet_height_mm - 36.0),
                mm_to_px(drw.sheet_width_mm - 8.0, drw.sheet_height_mm - 8.0),
            );
            painter.rect_filled(tb, 0.0_f32, Color32::WHITE);
            painter.rect_stroke(tb, 0.0_f32, Stroke::new(1.2_f32, Color32::from_rgb(20, 24, 32)), egui::StrokeKind::Inside);
            painter.text(
                tb.min + Vec2::new(6.0, 6.0),
                egui::Align2::LEFT_TOP,
                format!(
                    "HAINBUCH | {} | M {} | {} | {}",
                    drw.config.title, drw.scale_label, drw.config.general_tolerance, drw.config.surface_finish
                ),
                egui::FontId::proportional(10.0),
                Color32::from_rgb(209, 18, 26),
            );
        }
    }

    /// Structural FEM Simulation & Mesh Convergence Workspace (Stage 6).
    pub fn ui_fem(
        &mut self,
        ui: &mut egui::Ui,
        doc: &PartDocument,
        solid: Option<&BrepSolid>,
        mesh: &RenderMesh,
        mass_props: &MassProperties,
        status_toast: &mut String,
    ) {
        ui.heading(RichText::new("Struktur-Simulation (3D FEM: Conformal Tet4 Gmsh / Voxel Hex8)").color(Color32::from_rgb(209, 18, 26)));
        self.fem_cfg.material = doc.material;
        let gmsh_found = find_gmsh_binary().is_some();
        ui.horizontal_wrapped(|ui| {
            ui.label("Vernetzer:");
            egui::ComboBox::from_id_salt("fem_mesher_cb")
                .selected_text(match self.fem_cfg.mesher {
                    FemMesherKind::AutoConformalTet4 => "Auto: Tet4 (Gmsh) -> Hex8",
                    FemMesherKind::ConformalTet4Gmsh => "Conformal Tet4 (Gmsh)",
                    FemMesherKind::VoxelHex8 => "Voxel Hex8 (Naeherung)",
                })
                .show_ui(ui, |ui| {
                    ui.selectable_value(&mut self.fem_cfg.mesher, FemMesherKind::AutoConformalTet4, "Auto: Tet4 (Gmsh) -> Hex8");
                    ui.selectable_value(&mut self.fem_cfg.mesher, FemMesherKind::ConformalTet4Gmsh, "Conformal Tet4 (Gmsh)");
                    ui.selectable_value(&mut self.fem_cfg.mesher, FemMesherKind::VoxelHex8, "Voxel Hex8 (Naeherung)");
                });
            if gmsh_found {
                ui.colored_label(Color32::from_rgb(16, 124, 65), "Gmsh erkannt");
            } else {
                ui.colored_label(Color32::from_rgb(180, 110, 10), "Gmsh nicht gefunden (Voxel-Fallback)");
            }
            ui.separator();
            ui.label("Aufloesung:");
            ui.add(egui::Slider::new(&mut self.fem_cfg.grid_resolution, 6..=16));
            ui.label("Fixiert:");
            egui::ComboBox::from_id_salt("fem_fix")
                .selected_text(format!("{:?}", self.fem_cfg.fixed_side))
                .show_ui(ui, |ui| {
                    for s in [
                        BoundarySide::BottomY,
                        BoundarySide::TopY,
                        BoundarySide::LeftX,
                        BoundarySide::RightX,
                        BoundarySide::BackZ,
                        BoundarySide::FrontZ,
                    ] {
                        ui.selectable_value(&mut self.fem_cfg.fixed_side, s, format!("{s:?}"));
                    }
                });
            ui.label("Lastseite:");
            egui::ComboBox::from_id_salt("fem_load")
                .selected_text(format!("{:?}", self.fem_cfg.load_side))
                .show_ui(ui, |ui| {
                    for s in [
                        BoundarySide::TopY,
                        BoundarySide::BottomY,
                        BoundarySide::RightX,
                        BoundarySide::LeftX,
                        BoundarySide::FrontZ,
                        BoundarySide::BackZ,
                    ] {
                        ui.selectable_value(&mut self.fem_cfg.load_side, s, format!("{s:?}"));
                    }
                });
            ui.add(egui::DragValue::new(&mut self.fem_cfg.force_n[0]).prefix("Fx ").suffix(" N").speed(50.0));
            ui.add(egui::DragValue::new(&mut self.fem_cfg.force_n[1]).prefix("Fy ").suffix(" N").speed(50.0));
            ui.add(egui::DragValue::new(&mut self.fem_cfg.force_n[2]).prefix("Fz ").suffix(" N").speed(50.0));
        });

        ui.horizontal(|ui| {
            if ui.button("FEM-Analyse starten").clicked() {
                if let Some(s) = solid {
                    self.fem_out = Some(run_fem_analysis(s, mesh, mass_props, &self.fem_cfg));
                    *status_toast = "3D-FEM-Analyse abgeschlossen".into();
                }
            }
            if ui.button("3-Stufen Netzkonvergenz pruefen (6 / 9 / 12)").clicked() {
                if let Some(s) = solid {
                    self.fem_conv = Some(run_mesh_convergence(
                        s,
                        mesh,
                        mass_props,
                        &self.fem_cfg,
                        &[6, 9, 12],
                    ));
                    *status_toast = "Netzkonvergenzstudie abgeschlossen".into();
                }
            }
        });
        ui.separator();

        if let Some(ref r) = self.fem_out {
            if r.status != FemStatus::Valid {
                ui.colored_label(
                    Color32::from_rgb(200, 30, 30),
                    RichText::new(format!("FEM-ABBRUCH ({:?}): {}", r.status, r.errors.join(" | "))).strong(),
                );
            } else {
                egui::Grid::new("fem_res_grid").striped(true).show(ui, |ui| {
                    ui.strong("Vernetzer:");
                    ui.label(&r.mesher_used);
                    ui.end_row();
                    ui.strong("Max. Von-Mises-Spannung:");
                    ui.label(format!("{:.2} MPa (Streckgrenze: {:.0} MPa)", r.max_von_mises_mpa, r.yield_strength_mpa));
                    ui.end_row();
                    ui.strong("Max. Verformung:");
                    ui.label(format!("{:.5} mm", r.max_displacement_mm));
                    ui.end_row();
                    ui.strong("Min. Sicherheitsfaktor:");
                    let col = if r.min_safety_factor >= 2.0 {
                        Color32::from_rgb(16, 124, 65)
                    } else {
                        Color32::from_rgb(200, 30, 30)
                    };
                    ui.colored_label(col, format!("{:.2}x", r.min_safety_factor));
                    ui.end_row();
                    ui.strong("Netz / Solver:");
                    ui.label(format!(
                        "{} Elemente, {} Knoten, {} DOFs, {} PCG-Iterationen ({:.1} ms) | Fallback-Vertices: {}",
                        r.num_elements, r.num_nodes, r.num_dofs, r.cg_iterations, r.elapsed_ms, r.fallback_vertex_count
                    ));
                    ui.end_row();
                    ui.strong("Gleichgewicht (R + F = 0):");
                    ui.label(format!(
                        "Reaktion ({:.1}, {:.1}, {:.1}) N | rel. Fehler {:.2e}",
                        r.reaction_force_n[0], r.reaction_force_n[1], r.reaction_force_n[2], r.equilibrium_error_rel
                    ));
                    ui.end_row();
                });
            }
            for w in &r.warnings {
                ui.colored_label(Color32::from_rgb(180, 110, 10), format!("Hinweis: {w}"));
            }
        }

        if let Some(ref c) = self.fem_conv {
            ui.add_space(8.0);
            ui.strong(format!(
                "Netzkonvergenz (>=3 Stufen): dSpannung={:.1}% (Tol {:.0}%, {}), dVerformung={:.1}% (Tol {:.0}%, {}) -> {}",
                c.stress_delta_pct,
                c.stress_tolerance_pct,
                if c.stress_converged { "OK" } else { "OFFEN" },
                c.displacement_delta_pct,
                c.displacement_tolerance_pct,
                if c.displacement_converged { "OK" } else { "OFFEN" },
                if c.mesh_converged { "KONVERGIERT" } else { "NICHT KONVERGIERT" }
            ));
            for (res, st, err) in &c.failed_levels {
                ui.colored_label(
                    Color32::from_rgb(200, 30, 30),
                    format!("Stufe {res} fehlgeschlagen ({st:?}): {err}"),
                );
            }
            egui::Grid::new("fem_conv_grid").striped(true).show(ui, |ui| {
                ui.strong("Gitter");
                ui.strong("Elemente");
                ui.strong("DOFs");
                ui.strong("Max. Spannung");
                ui.strong("Max. Verformung");
                ui.strong("Sicherheit");
                ui.end_row();
                for l in &c.levels {
                    ui.label(format!("{}", l.grid_resolution));
                    ui.label(format!("{}", l.num_elements));
                    ui.label(format!("{}", l.num_dofs));
                    ui.label(format!("{:.2} MPa", l.max_von_mises_mpa));
                    ui.label(format!("{:.5} mm", l.max_displacement_mm));
                    ui.label(format!("{:.2}x", l.min_safety_factor));
                    ui.end_row();
                }
            });
        }
    }

    /// CAM / CNC Toolpaths & Postprocessor Workspace (Stage 7).
    pub fn ui_cam(
        &mut self,
        ui: &mut egui::Ui,
        doc: &PartDocument,
        mesh: &RenderMesh,
        mass_props: &MassProperties,
        status_toast: &mut String,
    ) {
        ui.heading(RichText::new("CAM / CNC-Fertigung & Postprozessoren").color(Color32::from_rgb(209, 18, 26)));
        ui.horizontal_wrapped(|ui| {
            ui.label("Postprozessor:");
            egui::ComboBox::from_id_salt("cam_post_cb")
                .selected_text(self.cam_cfg.post_processor.label())
                .show_ui(ui, |ui| {
                    for p in [
                        PostProcessor::IsoFanuc,
                        PostProcessor::Siemens840D,
                        PostProcessor::HeidenhainTnc,
                    ] {
                        ui.selectable_value(&mut self.cam_cfg.post_processor, p, p.label());
                    }
                });
            ui.add(egui::DragValue::new(&mut self.cam_cfg.stock_allowance_mm).prefix("Aufmass ").suffix(" mm").speed(0.2));
            ui.add(egui::DragValue::new(&mut self.cam_cfg.stepdown_mm).prefix("ap ").suffix(" mm").speed(0.5));
            ui.checkbox(&mut self.cam_cfg.enable_facing, "Planen");
            ui.checkbox(&mut self.cam_cfg.enable_contour_25d, "2.5D Kontur");
            ui.checkbox(&mut self.cam_cfg.enable_drilling, "Bohren");
            ui.checkbox(&mut self.cam_cfg.enable_3axis_surface, "3-Achs");
            ui.checkbox(&mut self.cam_cfg.enable_5axis_indexed, "5-Achs 3+2");

            if ui.button("NC-Programm erzeugen").clicked() {
                self.cam_out = Some(generate_cam_program(doc, mesh, mass_props, &self.cam_cfg));
                self.cam_draft_ack = false;
                *status_toast = format!("NC-Entwurf ({}) erzeugt - NICHT maschinengeprueft!", self.cam_cfg.post_processor.label());
            }
            if let Some(ref cam) = self.cam_out {
                let ext = cam.post_processor.file_ext();
                ui.checkbox(
                    &mut self.cam_draft_ack,
                    "Bestaetige: ENTWURF / nicht maschinengeprueft",
                );
                if ui
                    .add_enabled(self.cam_draft_ack, egui::Button::new(format!("Entwurf exportieren .{ext}")))
                    .clicked()
                {
                    if let Some(p) = rfd::FileDialog::new()
                        .set_file_name(format!("{}_ENTWURF.{ext}", doc.name))
                        .add_filter("CNC Programm", &[ext])
                        .save_file()
                    {
                        let _ = std::fs::write(&p, &cam.gcode);
                        *status_toast = format!("CNC-Entwurf exportiert: {}", p.display());
                    }
                }
            }
        });
        ui.separator();

        if let Some(ref cam) = self.cam_out {
            ui.colored_label(
                Color32::from_rgb(185, 95, 10),
                RichText::new(&cam.safety.disclaimer).strong(),
            );
            ui.horizontal_wrapped(|ui| {
                ui.label(RichText::new(format!("Laufzeit: {:.1} min", cam.estimated_time_min)).strong());
                ui.separator();
                ui.label(format!("Schnittweg: {:.0} mm", cam.total_cut_length_mm));
                ui.separator();
                ui.label(format!("Bohrungen: {}", cam.detected_holes.len()));
                ui.separator();
                ui.label(format!("Abtrag (2.5D): {:.1} cm3", cam.safety.removed_volume_cm3));
                ui.separator();
                if cam.safety.envelope_checks_passed {
                    ui.colored_label(
                        Color32::from_rgb(16, 124, 65),
                        "Vorpruefung (Swept-Capsule + Halter + Spannmittel): OK (keine vollst. 5-Achs-Kinematik!)",
                    );
                } else {
                    ui.colored_label(
                        Color32::from_rgb(200, 30, 30),
                        format!(
                            "WARNUNG: {} Verfahrweg- / {} Eilgang- / {} Halter- / {} Spannmittel-Konflikte!",
                            cam.safety.travel_violations.len(),
                            cam.safety.rapid_collisions.len(),
                            cam.safety.holder_collisions.len(),
                            cam.safety.fixture_collisions.len()
                        ),
                    );
                }
            });
            ui.add_space(4.0);
            let mut preview = cam.gcode.clone();
            egui::ScrollArea::vertical().max_height(340.0).show(ui, |ui| {
                ui.add(
                    egui::TextEdit::multiline(&mut preview)
                        .font(egui::TextStyle::Monospace)
                        .desired_width(f32::INFINITY),
                );
            });
        }
    }

    /// Interactive 2D Sketch Canvas inside Desktop App (Stage 3). Returns true if sketch edited.
    pub fn ui_sketch_canvas(
        &mut self,
        ui: &mut egui::Ui,
        doc: &mut PartDocument,
        selected_feature: Option<FeatureId>,
    ) -> bool {
        let mut changed = false;
        let target_id = selected_feature
            .filter(|fid| {
                doc.feature(*fid)
                    .map(|f| matches!(f.kind, FeatureKind::Sketch { .. } | FeatureKind::SketchOnFace { .. }))
                    .unwrap_or(false)
            })
            .or_else(|| {
                doc.features
                    .iter()
                    .rev()
                    .find(|f| matches!(f.kind, FeatureKind::Sketch { .. } | FeatureKind::SketchOnFace { .. }))
                    .map(|f| f.id)
            });

        let Some(fid) = target_id else {
            ui.label("Keine Skizze ausgewaehlt. Erstelle oben zuerst eine Skizze.");
            return false;
        };

        let Some(node) = doc.feature_mut(fid) else {
            return false;
        };
        let sk: &mut Sketch2D = match &mut node.kind {
            FeatureKind::Sketch { sketch, .. } | FeatureKind::SketchOnFace { sketch, .. } => sketch,
            _ => return false,
        };

        let report = sk.solve();
        ui.horizontal_wrapped(|ui| {
            ui.strong(format!("2D-Skizzierer: {}", node.name));
            let (st_lbl, st_col) = match report.status {
                SolveStatus::FullyDefined => ("Voll bestimmt (0 DOF)", Color32::from_rgb(16, 124, 65)),
                SolveStatus::UnderDefined => ("Unterbestimmt", Color32::from_rgb(180, 120, 10)),
                SolveStatus::OverDefined => ("Ueberbestimmt", Color32::from_rgb(200, 100, 20)),
                SolveStatus::Inconsistent => ("Widerspruechlich!", Color32::from_rgb(200, 30, 30)),
                SolveStatus::NotConverged => ("Nicht konvergiert", Color32::from_rgb(200, 30, 30)),
            };
            ui.colored_label(st_col, format!("{st_lbl} | DOF: {}", report.degrees_of_freedom));
            ui.separator();
            if ui.small_button("+ Kreis R25").clicked() {
                sk.add_circle(0.0, 0.0, 25.0, false);
                changed = true;
            }
            if ui.small_button("+ Rechteck 40x30").clicked() {
                sk.add_rectangle(0.0, 0.0, 40.0, 30.0, false);
                changed = true;
            }
            if ui.small_button("+ Sechskant").clicked() {
                sk.add_polygon(0.0, 0.0, self.sketch_poly_r, self.sketch_poly_sides, false);
                changed = true;
            }
            if ui.small_button("+ Langloch").clicked() {
                sk.add_slot(-12.0, 0.0, 12.0, 0.0, 6.0, false);
                changed = true;
            }
            if ui.small_button("Auto-Relationen").clicked() {
                sk.infer_relations(1.0, 3.0);
                changed = true;
            }
            if ui.small_button("Spiegeln Y").clicked() {
                sk.mirror_all(true);
                changed = true;
            }
            if ui.small_button("Kreismuster 6x").clicked() {
                sk.circular_pattern_all(0.0, 0.0, 6, 360.0);
                changed = true;
            }
            if ui.small_button("Offset +2mm").clicked() {
                sk.offset_all(2.0);
                changed = true;
            }
        });

        let avail = ui.available_size();
        let canvas_h = (avail.y - 8.0).max(240.0);
        let (rect, resp) = ui.allocate_exact_size(Vec2::new(avail.x, canvas_h), Sense::drag());
        if resp.dragged() {
            self.sketch_pan += resp.drag_delta();
        }
        let scroll = ui.input(|i| i.raw_scroll_delta.y);
        if resp.hovered() && scroll.abs() > 0.1 {
            self.sketch_zoom = (self.sketch_zoom * (1.0 + scroll * 0.002)).clamp(0.5, 25.0);
        }

        let painter = ui.painter_at(rect);
        painter.rect_filled(rect, 2.0, Color32::from_rgb(248, 250, 252));
        let origin = rect.center() + self.sketch_pan;
        let z = self.sketch_zoom;
        let to_scr = |x: f64, y: f64| -> Pos2 { Pos2::new(origin.x + x as f32 * z, origin.y - y as f32 * z) };

        // 10 mm grid
        let grid_col = Color32::from_rgb(228, 232, 238);
        for g in -20..=20 {
            let v = g as f64 * 10.0;
            painter.line_segment([to_scr(v, -200.0), to_scr(v, 200.0)], Stroke::new(0.6_f32, grid_col));
            painter.line_segment([to_scr(-200.0, v), to_scr(200.0, v)], Stroke::new(0.6_f32, grid_col));
        }
        painter.line_segment([to_scr(-200.0, 0.0), to_scr(200.0, 0.0)], Stroke::new(1.0_f32, Color32::from_rgb(209, 18, 26)));
        painter.line_segment([to_scr(0.0, -200.0), to_scr(0.0, 200.0)], Stroke::new(1.0_f32, Color32::from_rgb(35, 130, 75)));

        // Draw entities
        for ent in &sk.entities {
            let stroke = if ent.is_construction() {
                Stroke::new(1.2_f32, Color32::from_rgb(140, 150, 165))
            } else {
                Stroke::new(2.0_f32, Color32::from_rgb(20, 45, 95))
            };
            match *ent {
                SketchEntity::Point { x, y, .. } => {
                    painter.circle_filled(to_scr(x, y), 3.0_f32, Color32::from_rgb(209, 18, 26));
                }
                SketchEntity::Line { start, end, .. } => {
                    if let (Some(a), Some(b)) = (sk.point_coords(start), sk.point_coords(end)) {
                        painter.line_segment([to_scr(a[0], a[1]), to_scr(b[0], b[1])], stroke);
                    }
                }
                SketchEntity::Circle { center, radius, .. } => {
                    if let Some(c) = sk.point_coords(center) {
                        painter.circle_stroke(to_scr(c[0], c[1]), radius as f32 * z, stroke);
                    }
                }
                SketchEntity::Rectangle { cx, cy, width, height, .. } => {
                    let p0 = to_scr(cx - width * 0.5, cy + height * 0.5);
                    let p1 = to_scr(cx + width * 0.5, cy - height * 0.5);
                    painter.rect_stroke(Rect::from_min_max(p0, p1), 0.0_f32, stroke, egui::StrokeKind::Middle);
                }
                SketchEntity::Slot { x1, y1, x2, y2, width, .. } => {
                    let r = (width * 0.5) as f32 * z;
                    painter.line_segment([to_scr(x1, y1), to_scr(x2, y2)], Stroke::new(1.0_f32, Color32::from_rgb(150, 150, 160)));
                    painter.circle_stroke(to_scr(x1, y1), r, stroke);
                    painter.circle_stroke(to_scr(x2, y2), r, stroke);
                }
                SketchEntity::Arc { center, start, end, .. } => {
                    if let (Some(c), Some(a), Some(b)) = (sk.point_coords(center), sk.point_coords(start), sk.point_coords(end)) {
                        let r = ((a[0] - c[0]).powi(2) + (a[1] - c[1]).powi(2)).sqrt();
                        painter.line_segment([to_scr(a[0], a[1]), to_scr(b[0], b[1])], stroke);
                        painter.circle_stroke(to_scr(c[0], c[1]), r as f32 * z, Stroke::new(0.8_f32, Color32::from_rgb(160, 175, 195)));
                    }
                }
            }
        }
        changed
    }
}
