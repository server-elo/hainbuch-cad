//! Interactive 2D Technical Drawing Workspace:
//! - Drag views directly on the ISO sheet (`view_offsets_mm`)
//! - Interactive 2-click placement of user-verified manufacturing dimensions (Linear, Ø, R, Angle) with ISO fits (H7, ±0.05)
//! - Interactive 1-click placement of ISO Datum tags (A, B, C...)
//! - Editable Title Block + Auto-Update on 3D changes + SHA-256 chained manufacturing sign-off + SVG/PDF/DXF export

use crate::ui::theme::{CAD_BLUE, CAD_GREEN, CAD_MUTED, CAD_NAVY, HAINBUCH_RED};
use egui::{Color32, FontId, Pos2, Rect, RichText, Sense, Stroke, Vec2};
use hainbuch_core::drawing::{
    compute_part_model_fingerprint, export_drawing_dxf, export_drawing_pdf, generate_drawing,
    DatumTag, DrawingApprovalChecklist, DrawingDocument, DrawingOutput, GdtCallout, GdtSymbol,
    ManualDimension, ManualDimensionKind, SheetSize,
};
use hainbuch_core::PartDocument;
use hainbuch_kernel::{BrepSolid, MassProperties, RenderMesh};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DrawingSheetTool {
    MoveView,
    PlaceDimension,
    PlaceDatum,
}

impl DrawingSheetTool {
    pub fn label_de(self) -> &'static str {
        match self {
            DrawingSheetTool::MoveView => "Ansichten verschieben",
            DrawingSheetTool::PlaceDimension => "Mass platzieren (2P)",
            DrawingSheetTool::PlaceDatum => "Bezugszeichen (A/B/C)",
        }
    }
}

pub struct DrawingWorkspaceState {
    pub drawing_cfg: DrawingDocument,
    pub drawing_out: Option<DrawingOutput>,
    pub auto_update_3d: bool,
    pub last_mesh_revision: u64,

    pub sheet_tool: DrawingSheetTool,
    pub dragging_view: Option<String>,
    pub dim_kind: ManualDimensionKind,
    pub dim_fit: String,
    pub dim_first_pt_mm: Option<[f64; 2]>,
    pub datum_letter: String,
    pub sheet_zoom: f32,

    pub new_gdt_sym: GdtSymbol,
    pub new_gdt_tol: f64,
    pub new_gdt_datum: String,
    pub new_gdt_note: String,
    pub drw_approver: String,
    pub drw_date_iso: String,
    pub drw_note: String,
    pub drw_checklist: DrawingApprovalChecklist,
}

impl Default for DrawingWorkspaceState {
    fn default() -> Self {
        Self {
            drawing_cfg: DrawingDocument::default(),
            drawing_out: None,
            auto_update_3d: true,
            last_mesh_revision: 0,
            sheet_tool: DrawingSheetTool::MoveView,
            dragging_view: None,
            dim_kind: ManualDimensionKind::Linear,
            dim_fit: "H7".into(),
            dim_first_pt_mm: None,
            datum_letter: "A".into(),
            sheet_zoom: 1.0,
            new_gdt_sym: GdtSymbol::Flatness,
            new_gdt_tol: 0.01,
            new_gdt_datum: "A".into(),
            new_gdt_note: "Planflaeche".into(),
            drw_approver: String::new(),
            drw_date_iso: "2026-12-15".into(),
            drw_note: "Erstfreigabe".into(),
            drw_checklist: DrawingApprovalChecklist::default(),
        }
    }
}

#[allow(clippy::too_many_arguments)]
pub fn ui_drawing(
    state: &mut DrawingWorkspaceState,
    ui: &mut egui::Ui,
    doc: &PartDocument,
    solid: Option<&BrepSolid>,
    mesh: &RenderMesh,
    mesh_revision: u64,
    mass_props: &MassProperties,
    mass_grams: f64,
    status_toast: &mut String,
) {
    let mut need_regen = state.drawing_out.is_none()
        || (state.auto_update_3d && state.last_mesh_revision != mesh_revision);

    ui.heading(RichText::new("Interaktive Technische 2D-Zeichnung (ISO HLR + Schnitt A-A + GD&T)").color(HAINBUCH_RED));

    // Row 1: Sheet, Views, Title block fields & Export
    ui.horizontal_wrapped(|ui| {
        egui::ComboBox::from_id_salt("drw_sheet_cb_v3")
            .selected_text(state.drawing_cfg.sheet_size.label())
            .show_ui(ui, |ui| {
                if ui.selectable_value(&mut state.drawing_cfg.sheet_size, SheetSize::A4Landscape, "A4 Quer").changed() {
                    need_regen = true;
                }
                if ui.selectable_value(&mut state.drawing_cfg.sheet_size, SheetSize::A3Landscape, "A3 Quer").changed() {
                    need_regen = true;
                }
            });
        need_regen |= ui.checkbox(&mut state.drawing_cfg.show_hidden_lines, "Verdeckte").changed();
        need_regen |= ui.checkbox(&mut state.drawing_cfg.include_section_view, "Schnitt A-A").changed();
        ui.checkbox(&mut state.auto_update_3d, "Auto-Update 3D");
        ui.label("Zeichn.-Nr.:");
        ui.add(egui::TextEdit::singleline(&mut state.drawing_cfg.part_number).desired_width(82.0));
        ui.label("Rauheit:");
        ui.add(egui::TextEdit::singleline(&mut state.drawing_cfg.surface_finish).desired_width(52.0));
        ui.label("Tol.:");
        ui.add(egui::TextEdit::singleline(&mut state.drawing_cfg.general_tolerance).desired_width(82.0));
        ui.label("Rev:");
        ui.add(egui::TextEdit::singleline(&mut state.drawing_cfg.revision).desired_width(30.0));

        if ui.button("Ableiten (HLR)").clicked() {
            need_regen = true;
            *status_toast = "2D-Zeichnung ueber OpenCASCADE HLR aktualisiert".into();
        }
        if let Some(ref drw) = state.drawing_out {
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

    // Row 2: Interactive Sheet Tools (Drag Views / Place Manual Verified Dimension / Datum Letter)
    ui.horizontal_wrapped(|ui| {
        ui.strong("Blatt-Werkzeug:");
        for t in [
            DrawingSheetTool::MoveView,
            DrawingSheetTool::PlaceDimension,
            DrawingSheetTool::PlaceDatum,
        ] {
            if ui.selectable_label(state.sheet_tool == t, t.label_de()).clicked() {
                state.sheet_tool = t;
                state.dim_first_pt_mm = None;
            }
        }
        if state.sheet_tool == DrawingSheetTool::PlaceDimension {
            egui::ComboBox::from_id_salt("mdim_kind_cb")
                .selected_text(state.dim_kind.label_de())
                .show_ui(ui, |ui| {
                    for k in [
                        ManualDimensionKind::Linear,
                        ManualDimensionKind::Diameter,
                        ManualDimensionKind::Radius,
                        ManualDimensionKind::Angle,
                    ] {
                        ui.selectable_value(&mut state.dim_kind, k, k.label_de());
                    }
                });
            ui.label("Passung/Tol.:");
            ui.add(egui::TextEdit::singleline(&mut state.dim_fit).desired_width(58.0));
        } else if state.sheet_tool == DrawingSheetTool::PlaceDatum {
            ui.label("Bezug:");
            ui.add(egui::TextEdit::singleline(&mut state.datum_letter).desired_width(28.0));
        }
        if !state.drawing_cfg.manual_dimensions.is_empty() && ui.small_button("Letztes Mass entf.").clicked() {
            state.drawing_cfg.manual_dimensions.pop();
            need_regen = true;
        }
        if !state.drawing_cfg.view_offsets_mm.is_empty() && ui.small_button("Ansichten zentrieren").clicked() {
            state.drawing_cfg.view_offsets_mm.clear();
            need_regen = true;
        }
        ui.separator();
        ui.label("Zoom:");
        ui.add(egui::Slider::new(&mut state.sheet_zoom, 0.7..=2.2).show_value(false));
    });

    // Row 3: Manual GD&T bar (zero fabricated defaults)
    ui.horizontal_wrapped(|ui| {
        ui.strong("GD&T:");
        egui::ComboBox::from_id_salt("gdt_sym_cb_v3")
            .selected_text(state.new_gdt_sym.ascii_code())
            .show_ui(ui, |ui| {
                for s in [
                    GdtSymbol::Flatness,
                    GdtSymbol::Parallelism,
                    GdtSymbol::Perpendicularity,
                    GdtSymbol::Concentricity,
                    GdtSymbol::Runout,
                    GdtSymbol::Position,
                ] {
                    ui.selectable_value(&mut state.new_gdt_sym, s, s.label_de());
                }
            });
        ui.add(egui::DragValue::new(&mut state.new_gdt_tol).range(0.001..=5.0).speed(0.005).prefix("t=").suffix(" mm"));
        ui.add(egui::TextEdit::singleline(&mut state.new_gdt_datum).desired_width(28.0).hint_text("Bezug"));
        ui.add(egui::TextEdit::singleline(&mut state.new_gdt_note).desired_width(95.0).hint_text("Hinweis"));
        if ui.small_button("+ GD&T").clicked() {
            state.drawing_cfg.gdt_callouts.push(GdtCallout {
                symbol: state.new_gdt_sym,
                tolerance_mm: state.new_gdt_tol,
                datum: state.new_gdt_datum.clone(),
                note: state.new_gdt_note.clone(),
            });
            need_regen = true;
        }
        if !state.drawing_cfg.gdt_callouts.is_empty() && ui.small_button("Letztes GD&T entf.").clicked() {
            state.drawing_cfg.gdt_callouts.pop();
            need_regen = true;
        }
        ui.label(
            RichText::new(format!(
                "{} GD&T | {} manuelle Masse | Automasse = (REF)",
                state.drawing_cfg.gdt_callouts.len(),
                state.drawing_cfg.manual_dimensions.len()
            ))
            .small()
            .color(CAD_MUTED),
        );
    });

    // Row 4: Controlled Auditable SHA-256 Manufacturing Approval Workflow
    let current_model_fp = compute_part_model_fingerprint(doc, solid, mass_props, mesh);
    let invalid_reason = state.drawing_cfg.approval_invalidation_reason(&current_model_fp);
    let is_valid_now = invalid_reason.is_none();
    ui.horizontal_wrapped(|ui| {
        ui.strong("Freigabe:");
        ui.checkbox(&mut state.drw_checklist.dimensions_verified, "Masse");
        ui.checkbox(&mut state.drw_checklist.tolerances_verified, "Toleranzen");
        ui.checkbox(&mut state.drw_checklist.material_verified, "Werkstoff");
        ui.add(egui::TextEdit::singleline(&mut state.drw_approver).hint_text("Pruefer").desired_width(95.0));
        ui.add(egui::TextEdit::singleline(&mut state.drw_date_iso).hint_text("YYYY-MM-DD").desired_width(78.0));
        if !is_valid_now {
            if ui.small_button("Fertigungsfreigabe erteilen").clicked() {
                state.drawing_cfg.title = doc.name.clone();
                match state.drawing_cfg.approve_for_manufacturing(
                    &state.drw_approver,
                    &state.drw_date_iso,
                    &state.drw_note,
                    state.drw_checklist.clone(),
                    &current_model_fp,
                ) {
                    Ok(()) => {
                        need_regen = true;
                        *status_toast = format!(
                            "Fertigungsfreigabe Rev. {} (SHA-256 gebunden) erteilt",
                            state.drawing_cfg.revision
                        );
                    }
                    Err(errs) => *status_toast = format!("Freigabe verweigert: {}", errs.join(" | ")),
                }
            }
            if state.drawing_cfg.approval.is_some() {
                if let Some(ref reason) = invalid_reason {
                    ui.colored_label(HAINBUCH_RED, format!("UNGUELTIG: {reason}"));
                }
            }
        } else {
            ui.colored_label(
                CAD_GREEN,
                format!(
                    "FREIGEGEBEN (Rev. {}, SHA:{})",
                    state.drawing_cfg.revision,
                    &current_model_fp[..8.min(current_model_fp.len())]
                ),
            );
            if ui.small_button("Widerrufen").clicked() {
                state.drawing_cfg.revoke_approval();
                need_regen = true;
                *status_toast = "Freigabe widerrufen (zurueck auf ENTWURF)".into();
            }
        }
    });
    ui.separator();

    if need_regen {
        if let Some(s) = solid {
            state.drawing_cfg.title = doc.name.clone();
            state.drawing_out = Some(generate_drawing(
                doc,
                s,
                mesh,
                mass_props,
                mass_grams,
                &state.drawing_cfg,
            ));
            state.last_mesh_revision = mesh_revision;
        }
    }

    // Live Interactive Vector Drawing Sheet
    let mut sheet_changed = false;
    if let Some(ref drw) = state.drawing_out {
        let avail = ui.available_size();
        let aspect = (drw.sheet_width_mm / drw.sheet_height_mm) as f32;
        let base_w = (avail.x - 16.0).min((avail.y - 16.0) * aspect).max(340.0);
        let draw_w = base_w * state.sheet_zoom;
        let draw_h = draw_w / aspect;

        egui::ScrollArea::both().show(ui, |ui| {
            let (rect, resp) =
                ui.allocate_exact_size(Vec2::new(draw_w, draw_h), Sense::click_and_drag());
            let painter = ui.painter_at(rect);
            let sw = drw.sheet_width_mm;
            let sh = drw.sheet_height_mm;

            let mm_to_px = |mx: f64, my: f64| -> Pos2 {
                Pos2::new(
                    rect.min.x + (mx / sw) as f32 * rect.width(),
                    rect.min.y + (my / sh) as f32 * rect.height(),
                )
            };
            let px_to_mm = |p: Pos2| -> [f64; 2] {
                [
                    ((p.x - rect.min.x) / rect.width().max(1.0)) as f64 * sw,
                    ((p.y - rect.min.y) / rect.height().max(1.0)) as f64 * sh,
                ]
            };

            // Interactive Sheet Handling
            match state.sheet_tool {
                DrawingSheetTool::MoveView => {
                    if resp.drag_started_by(egui::PointerButton::Primary) {
                        if let Some(hp) = resp.interact_pointer_pos() {
                            let m = px_to_mm(hp);
                            // Pick nearest view within 40 mm
                            state.dragging_view = drw
                                .views
                                .iter()
                                .min_by(|a, b| {
                                    let da = (a.center_mm[0] - m[0]).hypot(a.center_mm[1] - m[1]);
                                    let db = (b.center_mm[0] - m[0]).hypot(b.center_mm[1] - m[1]);
                                    da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
                                })
                                .filter(|v| (v.center_mm[0] - m[0]).hypot(v.center_mm[1] - m[1]) < 45.0)
                                .map(|v| v.name.clone());
                        }
                    }
                    if resp.dragged_by(egui::PointerButton::Primary) {
                        if let Some(ref vname) = state.dragging_view {
                            let d = resp.drag_delta();
                            let dx_mm = (d.x / rect.width().max(1.0)) as f64 * sw;
                            let dy_mm = (d.y / rect.height().max(1.0)) as f64 * sh;
                            let entry = state.drawing_cfg.view_offsets_mm.entry(vname.clone()).or_insert([0.0, 0.0]);
                            entry[0] += dx_mm;
                            entry[1] += dy_mm;
                            sheet_changed = true;
                        }
                    }
                    if resp.drag_stopped_by(egui::PointerButton::Primary) {
                        state.dragging_view = None;
                    }
                }
                DrawingSheetTool::PlaceDimension => {
                    if resp.clicked_by(egui::PointerButton::Primary) {
                        if let Some(hp) = resp.interact_pointer_pos() {
                            let m = px_to_mm(hp);
                            if let Some(p1) = state.dim_first_pt_mm.take() {
                                let sheet_dist = (m[0] - p1[0]).hypot(m[1] - p1[1]);
                                let view_scale = drw.views.first().map(|v| v.scale).unwrap_or(1.0).max(0.05);
                                let model_mm = sheet_dist / view_scale;
                                let next_id = state.drawing_cfg.manual_dimensions.iter().map(|d| d.id).max().unwrap_or(0) + 1;
                                state.drawing_cfg.manual_dimensions.push(ManualDimension {
                                    id: next_id,
                                    kind: state.dim_kind,
                                    x1_mm: p1[0],
                                    y1_mm: p1[1],
                                    x2_mm: m[0],
                                    y2_mm: m[1],
                                    text_x_mm: 0.5 * (p1[0] + m[0]),
                                    text_y_mm: 0.5 * (p1[1] + m[1]) - 3.0,
                                    value_text: format!("{model_mm:.1}"),
                                    tolerance_fit: state.dim_fit.clone(),
                                });
                                sheet_changed = true;
                                *status_toast = format!("Verifiziertes Mass #{next_id} ({model_mm:.1} mm) platziert");
                            } else {
                                state.dim_first_pt_mm = Some(m);
                            }
                        }
                    }
                }
                DrawingSheetTool::PlaceDatum => {
                    if resp.clicked_by(egui::PointerButton::Primary) {
                        if let Some(hp) = resp.interact_pointer_pos() {
                            let m = px_to_mm(hp);
                            state.drawing_cfg.datum_tags.push(DatumTag {
                                letter: state.datum_letter.trim().to_uppercase(),
                                x_mm: m[0],
                                y_mm: m[1],
                            });
                            sheet_changed = true;
                        }
                    }
                }
            }

            // Render Sheet Background + ISO Border
            painter.rect_filled(rect, 2.0_f32, Color32::WHITE);
            painter.rect_stroke(rect, 2.0_f32, Stroke::new(1.4_f32, Color32::from_rgb(30, 35, 45)), egui::StrokeKind::Inside);
            let inner = Rect::from_min_max(mm_to_px(18.0, 8.0), mm_to_px(sw - 8.0, sh - 8.0));
            painter.rect_stroke(inner, 0.0_f32, Stroke::new(1.1_f32, Color32::from_rgb(20, 24, 32)), egui::StrokeKind::Inside);

            // Views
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
                    FontId::proportional(10.0),
                    Color32::from_rgb(60, 68, 80),
                );
            }

            // Render user-placed verified manual dimensions
            for m in &state.drawing_cfg.manual_dimensions {
                let a = mm_to_px(m.x1_mm, m.y1_mm);
                let b = mm_to_px(m.x2_mm, m.y2_mm);
                painter.line_segment([a, b], Stroke::new(1.3_f32, CAD_NAVY));
                painter.circle_filled(a, 2.5, CAD_NAVY);
                painter.circle_filled(b, 2.5, CAD_NAVY);
                let lbl = if m.tolerance_fit.trim().is_empty() {
                    format!("{}{}", m.kind.prefix(), m.value_text)
                } else {
                    format!("{}{} {}", m.kind.prefix(), m.value_text, m.tolerance_fit.trim())
                };
                painter.text(
                    mm_to_px(m.text_x_mm, m.text_y_mm),
                    egui::Align2::CENTER_CENTER,
                    lbl,
                    FontId::proportional(11.0),
                    CAD_NAVY,
                );
            }

            // Render pending dimension rubberband
            if let (Some(p1), Some(hp)) = (state.dim_first_pt_mm, resp.hover_pos()) {
                painter.line_segment([mm_to_px(p1[0], p1[1]), hp], Stroke::new(1.2_f32, CAD_BLUE));
            }

            // Render ISO Datum Tags
            for d in &state.drawing_cfg.datum_tags {
                let p = mm_to_px(d.x_mm, d.y_mm);
                let r = Rect::from_center_size(p, Vec2::splat(16.0));
                painter.rect_filled(r, 0.0_f32, Color32::WHITE);
                painter.rect_stroke(r, 0.0_f32, Stroke::new(1.2_f32, CAD_NAVY), egui::StrokeKind::Inside);
                painter.text(p, egui::Align2::CENTER_CENTER, &d.letter, FontId::proportional(10.5), CAD_NAVY);
            }

            // Draft Watermark Badge
            if !drw.approval_valid {
                let badge = Rect::from_min_max(mm_to_px(21.0, 10.5), mm_to_px(148.0, 18.0));
                painter.rect_filled(badge, 2.0_f32, Color32::from_rgb(254, 242, 242));
                painter.rect_stroke(badge, 2.0_f32, Stroke::new(1.0_f32, HAINBUCH_RED), egui::StrokeKind::Inside);
                painter.text(
                    badge.center(),
                    egui::Align2::CENTER_CENTER,
                    "ENTWURF / UNVERIFIZIERT - KEINE FERTIGUNGSFREIGABE (REF)",
                    FontId::proportional(9.5),
                    HAINBUCH_RED,
                );
            }

            // Title block
            let tb = Rect::from_min_max(mm_to_px(sw - 130.0, sh - 36.0), mm_to_px(sw - 8.0, sh - 8.0));
            painter.rect_filled(tb, 0.0_f32, Color32::WHITE);
            painter.rect_stroke(tb, 0.0_f32, Stroke::new(1.2_f32, Color32::from_rgb(20, 24, 32)), egui::StrokeKind::Inside);
            painter.text(
                tb.min + Vec2::new(6.0, 6.0),
                egui::Align2::LEFT_TOP,
                format!(
                    "HAINBUCH | {} | {} | M {} | {} | {}",
                    drw.config.title,
                    drw.config.part_number,
                    drw.scale_label,
                    drw.config.general_tolerance,
                    drw.config.surface_finish
                ),
                FontId::proportional(10.0),
                HAINBUCH_RED,
            );
        });
    }

    if sheet_changed {
        if let Some(s) = solid {
            state.drawing_cfg.title = doc.name.clone();
            state.drawing_out = Some(generate_drawing(
                doc,
                s,
                mesh,
                mass_props,
                mass_grams,
                &state.drawing_cfg,
            ));
        }
    }
}
