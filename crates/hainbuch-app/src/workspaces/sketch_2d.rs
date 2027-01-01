//! Full Interactive Mouse-Driven 2D CAD Sketcher:
//! - Mouse-click drawing: Line (chain), Centerline, 2-Click Rect, Center+Radius Circle, 3-Point Arc, Slot
//! - Intelligent Snap Engine (Origin, Endpoint/Center, Midpoint, H/V Inference, Grid)
//! - Direct mouse dragging of points/entities with real-time constraint solving
//! - Power Trim, Extend, Split, Fillet, Chamfer, Offset, Mirror, Smart Dimension & Click Constraints
//! - Hainbuch CAD Color Coding: Black=Fully Defined, Blue=Under-Defined, Red=Over/Conflict, Dashed=Construction

use crate::commands::sketch_cmd::{
    toggle_construction_for_entities, ActiveDimEdit, DimEditMode, SketchFeedback,
    SketchFeedbackKind,
};
use crate::commands::{SketchEditorState, SketchTool, SnapKind};
use crate::ui::i18n::{
    active_language, active_unit_system, parse_length_to_mm, parse_positive_length_strict_mm, t, tr,
};
use crate::ui::icons::{cad_icon_for_sketch_tool, draw_icon_button, CadIcon};
use crate::ui::theme::{
    active_theme_tokens, CAD_AMBER, CAD_BLUE, CAD_GREEN, CAD_MUTED, CAD_NAVY, HAINBUCH_RED,
};
use egui::{Color32, FontId, Pos2, Rect, RichText, Sense, Stroke, Vec2};
use hainbuch_core::{FeatureId, FeatureKind, PartDocument, ResolvedRefPlane};
use hainbuch_kernel::{BrepSolid, PlaneFrame, ProjectedCurve2D, RenderMesh};
use hainbuch_sketch::{
    evaluate_spline_2d, sample_ellipse_points, ConflictAnalysis, ConstraintId, EntityId,
    ProjectedInput2D, Sketch2D, SketchConstraint, SketchEntity, SolveStatus, MAX_SKETCH_DIM_MM,
    MIN_SKETCH_DIM_MM,
};
use std::collections::{HashMap, HashSet};

/// Projects 3D B-Rep face boundary or selected edges onto `frame` and imports them into `sk`
/// via `Sketch2D::add_projected_entities` (Hainbuch CAD "Elemente uebernehmen" / Convert Entities).
pub fn convert_entities_into_sketch(
    sk: &mut Sketch2D,
    solid: &BrepSolid,
    frame: PlaneFrame,
    face_id: Option<u32>,
    selected_edges: &[u32],
) -> usize {
    let projected: Vec<ProjectedCurve2D> = if !selected_edges.is_empty() {
        solid.project_edges_to_plane_2d(selected_edges, frame)
    } else if let Some(fid) = face_id {
        solid.project_face_boundary_2d(fid, frame)
    } else {
        Vec::new()
    };
    if projected.is_empty() {
        return 0;
    }
    let inputs: Vec<ProjectedInput2D> = projected
        .into_iter()
        .map(|c| match c {
            ProjectedCurve2D::Line { start, end } => ProjectedInput2D::Line { start, end },
            ProjectedCurve2D::Circle { cx, cy, radius } => {
                ProjectedInput2D::Circle { cx, cy, radius }
            }
            ProjectedCurve2D::Arc3Pt { start, mid, end } => {
                ProjectedInput2D::Arc3Pt { start, mid, end }
            }
        })
        .collect();
    sk.add_projected_entities(&inputs, false, true).len()
}

#[allow(clippy::too_many_arguments)]
pub fn ui_sketch_canvas(
    state: &mut SketchEditorState,
    ui: &mut egui::Ui,
    doc: &mut PartDocument,
    selected_feature: Option<FeatureId>,
    solid: Option<&BrepSolid>,
    resolved_planes: &[ResolvedRefPlane],
    mesh: &RenderMesh,
    selected_faces: &[u32],
    selected_edges: &[u32],
) -> bool {
    let mut changed = false;
    // STRICT SKETCH PROTECTION: ONLY edit the explicitly activated sketch ID!
    // Never silently fall back to an existing 3D part's earlier sketch.
    let target_id = selected_feature.filter(|fid| {
        doc.feature(*fid)
            .map(|f| {
                matches!(
                    f.kind,
                    FeatureKind::Sketch { .. } | FeatureKind::SketchOnFace { .. }
                )
            })
            .unwrap_or(false)
    });

    let Some(fid) = target_id else {
        ui.vertical_centered(|ui| {
            ui.add_space(40.0);
            ui.heading("Keine aktive Skizze geoeffnet");
            ui.label("Klicke oben auf '+ Neue Skizze' fuer eine neue Skizze oder doppelklicke eine bestehende Skizze im FeatureManager.");
        });
        return false;
    };

    let Some(feat_node) = doc.feature(fid) else {
        return false;
    };
    let (plane_badge, convert_frame, convert_face_id) = match &feat_node.kind {
        FeatureKind::Sketch {
            plane,
            plane_feature_id: Some(pid),
            ..
        } => {
            let lbl = doc
                .feature(*pid)
                .map(|rp| format!("Ref-Ebene #{pid}: {}", rp.name))
                .unwrap_or_else(|| format!("Ref-Ebene #{pid} ({})", plane.base.short_label()));
            let frame = resolved_planes
                .iter()
                .find(|p| p.feature_id == Some(*pid))
                .map(|p| p.frame)
                .unwrap_or_else(|| plane.to_frame());
            let target_face = selected_faces
                .first()
                .copied()
                .or_else(|| mesh.faces.iter().find(|f| f.is_planar).map(|f| f.id));
            (lbl, frame, target_face)
        }
        FeatureKind::Sketch { plane, .. } => {
            let unit = crate::ui::i18n::active_unit_system();
            let lbl = if plane.offset_mm.abs() > 1e-3 || plane.angle_deg.abs() > 1e-3 {
                format!(
                    "{} ({}, {:.1}°)",
                    plane.base.label(),
                    unit.format_length(plane.offset_mm),
                    plane.angle_deg
                )
            } else {
                plane.base.label().to_string()
            };
            let target_face = selected_faces
                .first()
                .copied()
                .or_else(|| mesh.faces.iter().find(|f| f.is_planar).map(|f| f.id));
            (lbl, plane.to_frame(), target_face)
        }
        FeatureKind::SketchOnFace {
            face_id,
            fallback_plane,
            ..
        } => {
            let frame = solid
                .and_then(|s| s.planar_face_frame(*face_id))
                .unwrap_or_else(|| fallback_plane.to_frame());
            let target_face = if *face_id > 0 {
                Some(*face_id)
            } else {
                selected_faces.first().copied()
            };
            (format!("B-Rep Flaeche #{face_id}"), frame, target_face)
        }
        _ => (String::new(), PlaneFrame::top(), None),
    };

    let Some(node) = doc.feature_mut(fid) else {
        return false;
    };
    let sketch_name = node.name.clone();
    let sk: &mut Sketch2D = match &mut node.kind {
        FeatureKind::Sketch { sketch, .. } | FeatureKind::SketchOnFace { sketch, .. } => sketch,
        _ => return false,
    };

    state.begin_frame_metrics();
    let report = state.cached_or_solve(sk).clone();
    let active_unit = active_unit_system();
    let active_lang = active_language();
    let tk = active_theme_tokens();

    // Row 1: Status & Interactive Tool Bar
    ui.horizontal_wrapped(|ui| {
        ui.strong(RichText::new(format!("2D-Skizze: {sketch_name}")).color(tk.text_primary));
        if !plane_badge.is_empty() {
            ui.label(
                RichText::new(format!("[{plane_badge}]"))
                    .small()
                    .color(tk.text_muted),
            );
        }
        let (st_lbl, st_col) = match report.status {
            SolveStatus::FullyDefined => (
                t("Voll bestimmt (0 DOF)", "Fully Defined (0 DOF)"),
                tk.accent_success,
            ),
            SolveStatus::UnderDefined => (t("Unterbestimmt", "Under-Defined"), tk.accent_info),
            SolveStatus::OverDefined => (
                t("Ueberbestimmt (redundant)", "Over-Defined (redundant)"),
                tk.accent_warning,
            ),
            SolveStatus::Inconsistent => {
                (t("Widerspruechlich!", "Contradictory!"), tk.accent_primary)
            }
            SolveStatus::NotConverged => {
                (t("Nicht konvergiert", "Not Converged"), tk.accent_primary)
            }
        };
        ui.colored_label(
            st_col,
            RichText::new(format!("{st_lbl} | DOF: {}", report.degrees_of_freedom)).strong(),
        )
        .on_hover_text(format!(
            "Solver-Cache: {} Aufrufe, {} Cache-Hits, letzter Frame: {} | Residuum: {:.2e} mm",
            state.solve_calls_total(),
            state.cache_hits_total(),
            state.last_frame_solve_calls(),
            report.max_residual
        ));
        ui.separator();
        let preserve_on = state.branch_policy == hainbuch_sketch::BranchPolicy::Preserve;
        let pol_lbl = if preserve_on {
            "Zweig erhalten"
        } else {
            "Spiegeln erlauben"
        };
        let pol_btn = egui::Button::new(RichText::new(pol_lbl).small().color(if preserve_on {
            tk.accent_success
        } else {
            tk.accent_warning
        }));
        if ui
            .add(pol_btn)
            .on_hover_text(
                "BranchPolicy fuer parametrischen Skizzenloeser: 'Zweig erhalten' verhindert unbeabsichtigte Spiegelungen (Rollback); 'Spiegeln erlauben' erlaubt explizite Umklappungen.",
            )
            .clicked()
        {
            state.branch_policy = if preserve_on {
                hainbuch_sketch::BranchPolicy::AllowExplicitFlip
            } else {
                hainbuch_sketch::BranchPolicy::Preserve
            };
            state.last_branch_flip_warning = None;
        }
        if !report.branch_preserved || report.branch_flips_detected > 0 {
            ui.colored_label(
                tk.accent_warning,
                RichText::new(format!(
                    "[!] Zweig-Umkehrung ({})",
                    report.branch_flips_detected.max(1)
                ))
                .small()
                .strong(),
            );
        } else if let Some(ref warn_msg) = state.last_branch_flip_warning {
            ui.colored_label(tk.accent_warning, RichText::new(warn_msg).small().strong());
        }
        ui.separator();
        if draw_icon_button(ui, CadIcon::Undo, "Rueckg.", false, false, state.can_undo())
            .on_hover_text("Letzte Skizzenaktion rueckgaengig machen (Ctrl+Z)")
            .clicked()
            && state.undo(sk)
        {
            changed = true;
        }
        if draw_icon_button(
            ui,
            CadIcon::Redo,
            "Wiederh.",
            false,
            false,
            state.can_redo(),
        )
        .on_hover_text("Skizzenaktion wiederholen (Ctrl+Y)")
        .clicked()
            && state.redo(sk)
        {
            changed = true;
        }
        ui.separator();

        for t_tool in [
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
        ] {
            if draw_icon_button(
                ui,
                cad_icon_for_sketch_tool(t_tool),
                t_tool.label_de(),
                state.tool == t_tool,
                false,
                true,
            )
            .on_hover_text(t_tool.tooltip_de())
            .clicked()
            {
                state.set_tool(t_tool);
            }
        }
        if state.tool == SketchTool::Polygon {
            ui.add(
                egui::DragValue::new(&mut state.poly_sides)
                    .prefix("Ecken: ")
                    .range(3..=24),
            );
        }
        if state.tool == SketchTool::Spline && !state.draft_pts.is_empty() {
            let n_pts = state.draft_pts.len();
            ui.separator();
            ui.label(
                RichText::new(format!("Spline: {n_pts} Pkt."))
                    .small()
                    .color(tk.accent_info),
            );
            if ui
                .add_enabled(n_pts >= 3, egui::Button::new("Spline schliessen").small())
                .on_hover_text("Geschlossene B-Spline aus den gesetzten Punkten erzeugen")
                .clicked()
                && state.commit_spline(sk, true)
            {
                changed = true;
            }
            if ui
                .add_enabled(n_pts >= 2, egui::Button::new("Offen beenden").small())
                .on_hover_text("Offene B-Spline abschliessen (auch Enter / Rechtsklick)")
                .clicked()
                && state.commit_spline(sk, false)
            {
                changed = true;
            }
        }
        ui.separator();
        ui.checkbox(&mut state.grid_snap_enabled, "Rasterfang");
        ui.checkbox(&mut state.auto_relations, "Auto-Rel.");
        ui.add(
            egui::DragValue::new(&mut state.dim_decimals_mm)
                .prefix("Nachk.: ")
                .range(1..=6),
        )
        .on_hover_text(t(
            "Anzeige-Nachkommastellen in mm (Standard 3 = 0.001 mm, in Inch +1; Eingaben behalten volle f64-Praezision)",
            "Display decimal places in mm (default 3 = 0.001 mm, +1 in inch; typed entries keep full f64 precision)",
        ));
    });

    // Row 2: Mouse-Selection Constraints & Quick Sketch Modifications
    ui.horizontal_wrapped(|ui| {
        ui.label(
            RichText::new(format!("Auswahl ({}):", state.selected_entities.len()))
                .small()
                .strong(),
        );
        let sel = state.selected_entities.clone();

        if ui
            .add_enabled(!sel.is_empty(), egui::Button::new("Fix").small())
            .on_hover_text("Ausgewaehlten Punkt oder Linien-Startpunkt fixieren")
            .clicked()
        {
            changed |= record_sketch_mutation(state, sk, |sk| {
                let mut did = false;
                for &eid in &sel {
                    if let Some((a, _)) = sk.line_endpoints(eid) {
                        sk.set_point_fixed(a, true);
                        did = true;
                    } else if sk.set_point_fixed(eid, true) {
                        did = true;
                    }
                }
                did
            });
        }
        if ui
            .add_enabled(!sel.is_empty(), egui::Button::new("H").small())
            .on_hover_text("Horizontal (Linie oder 2 Punkte)")
            .clicked()
        {
            if let Some((a, b)) = resolve_point_pair(sk, &sel) {
                changed |= state.apply_transactional_constraint(
                    sk,
                    SketchConstraint::Horizontal { id: 0, a, b },
                );
            }
        }
        if ui
            .add_enabled(!sel.is_empty(), egui::Button::new("V").small())
            .on_hover_text("Vertikal (Linie oder 2 Punkte)")
            .clicked()
        {
            if let Some((a, b)) = resolve_point_pair(sk, &sel) {
                changed |= state.apply_transactional_constraint(
                    sk,
                    SketchConstraint::Vertical { id: 0, a, b },
                );
            }
        }
        if ui
            .add_enabled(sel.len() >= 2, egui::Button::new("Koinzident").small())
            .clicked()
        {
            changed |= state.apply_transactional_constraint(
                sk,
                SketchConstraint::Coincident {
                    id: 0,
                    a: sel[0],
                    b: sel[1],
                },
            );
        }
        if ui
            .add_enabled(sel.len() >= 2, egui::Button::new("Parallel").small())
            .clicked()
        {
            changed |= state.apply_transactional_constraint(
                sk,
                SketchConstraint::Parallel {
                    id: 0,
                    line_a: sel[0],
                    line_b: sel[1],
                },
            );
        }
        if ui
            .add_enabled(sel.len() >= 2, egui::Button::new("Senkrecht").small())
            .clicked()
        {
            changed |= state.apply_transactional_constraint(
                sk,
                SketchConstraint::Perpendicular {
                    id: 0,
                    line_a: sel[0],
                    line_b: sel[1],
                },
            );
        }
        if ui
            .add_enabled(sel.len() >= 2, egui::Button::new("Gleich").small())
            .clicked()
        {
            let a_is_circle = matches!(
                sk.entities.iter().find(|e| e.id() == sel[0]),
                Some(SketchEntity::Circle { .. })
            );
            let cand = if a_is_circle {
                SketchConstraint::EqualRadius {
                    id: 0,
                    circle_a: sel[0],
                    circle_b: sel[1],
                }
            } else {
                SketchConstraint::EqualLength {
                    id: 0,
                    line_a: sel[0],
                    line_b: sel[1],
                }
            };
            changed |= state.apply_transactional_constraint(sk, cand);
        }
        if ui
            .add_enabled(sel.len() >= 2, egui::Button::new("Konzentrisch").small())
            .clicked()
        {
            changed |= state.apply_transactional_constraint(
                sk,
                SketchConstraint::Concentric {
                    id: 0,
                    circle_a: sel[0],
                    circle_b: sel[1],
                },
            );
        }
        if ui
            .add_enabled(sel.len() >= 2, egui::Button::new("Tangential").small())
            .clicked()
        {
            if let Some((line_id, circle_id)) = resolve_tangent_line_circle_pair(sk, &sel) {
                changed |= state.apply_transactional_constraint(
                    sk,
                    SketchConstraint::TangentLineCircle {
                        id: 0,
                        line: line_id,
                        circle: circle_id,
                    },
                );
            }
        }
        ui.separator();
        let any_sel_const = sel.iter().any(|&eid| {
            sk.entities
                .iter()
                .any(|e| e.id() == eid && e.is_construction())
        });
        if draw_icon_button(
            ui,
            CadIcon::ToggleConstruction,
            "Hilfslinie <-> Linie",
            any_sel_const,
            !sel.is_empty(),
            !sel.is_empty(),
        )
        .on_hover_text(
            "Gewaehlte Elemente zwischen Hilfslinie (Konstruktionsgeometrie) und Profilgeometrie umschalten",
        )
        .clicked()
        {
            changed |= record_sketch_mutation(state, sk, |sk| {
                toggle_construction_for_entities(sk, &sel) > 0
            });
        }
        if let Some(s) = solid {
            let can_convert = !selected_edges.is_empty() || convert_face_id.is_some();
            if draw_icon_button(
                ui,
                CadIcon::ConvertEntities,
                "Elemente uebernehmen",
                false,
                can_convert,
                can_convert,
            )
            .on_hover_text(
                "Projiziert 3D-Flaechenkontur oder gewaehlte 3D-Kanten exakt in die aktive Skizze (Convert Entities)",
            )
            .clicked()
            {
                changed |= record_sketch_mutation(state, sk, |sk| {
                    convert_entities_into_sketch(
                        sk,
                        s,
                        convert_frame,
                        convert_face_id,
                        selected_edges,
                    ) > 0
                });
            }
        }
        if draw_icon_button(ui, CadIcon::SketchMirror, "Spiegeln", false, false, true)
            .on_hover_text("Skizzengeometrie an der Y-Achse spiegeln")
            .clicked()
        {
            changed |= record_sketch_mutation(state, sk, |sk| sk.mirror_all(true) > 0);
        }
        if draw_icon_button(ui, CadIcon::Offset, "Versatz", false, false, true)
            .on_hover_text("Parallelen Versatz (+2 mm) fuer Profil erzeugen")
            .clicked()
        {
            let off = state.offset_mm;
            changed |= record_sketch_mutation(state, sk, |sk| sk.offset_all(off) > 0);
        }
        if draw_icon_button(
            ui,
            CadIcon::SketchFillet,
            "Verrunden",
            false,
            false,
            sel.len() >= 2,
        )
        .on_hover_text("Ecke zwischen 2 gewaehlten Linien verrunden")
        .clicked()
        {
            let r_mm = state.fillet_r_mm;
            changed |= record_sketch_mutation(state, sk, |sk| {
                sk.fillet_corner(sel[0], sel[1], r_mm).is_some()
            });
        }
        if draw_icon_button(
            ui,
            CadIcon::SketchChamfer,
            "Fase",
            false,
            false,
            sel.len() >= 2,
        )
        .on_hover_text("Ecke zwischen 2 gewaehlten Linien fasen")
        .clicked()
        {
            let d_mm = state.chamfer_d_mm;
            changed |= record_sketch_mutation(state, sk, |sk| {
                sk.chamfer_corner(sel[0], sel[1], d_mm).is_some()
            });
        }
        if draw_icon_button(
            ui,
            CadIcon::AutoConstrain,
            "Auto-Relationen",
            false,
            false,
            true,
        )
        .on_hover_text("Geometrische Relationen (H/V/Koinzident) automatisch erkennen")
        .clicked()
        {
            changed |= record_sketch_mutation(state, sk, |sk| sk.infer_relations(1.0, 3.0) > 0);
        }
        if draw_icon_button(ui, CadIcon::Polygon, "+ Sechskant", false, false, true)
            .on_hover_text("Regelmaessiges Polygon im Ursprung einfuegen")
            .clicked()
        {
            let pr = state.poly_radius_mm;
            let ps = state.poly_sides;
            changed |= record_sketch_mutation(state, sk, |sk| {
                sk.add_polygon(0.0, 0.0, pr, ps, false);
                true
            });
        }
        if ui
            .add_enabled(!sel.is_empty(), egui::Button::new("Entfernen").small())
            .clicked()
        {
            let did_rm = record_sketch_mutation(state, sk, |sk| {
                let mut rm = false;
                for &eid in &sel {
                    rm |= sk.trim_entity(eid);
                }
                rm
            });
            if did_rm {
                changed = true;
            }
            state.selected_entities.clear();
        }
    });

    // Transaction / Validation Feedback Banner (validation rejection, conflict rollback with IDs, or redundancy notice)
    if let Some(fb) = state.last_feedback.clone() {
        let (bg, accent) = match fb.kind {
            SketchFeedbackKind::Error => (tk.error_bg, tk.accent_primary),
            SketchFeedbackKind::Warning => (tk.warning_bg, tk.accent_warning),
            SketchFeedbackKind::Notice => (tk.info_bg, tk.accent_info),
        };
        let mut dismiss_fb = false;
        egui::Frame::group(ui.style())
            .fill(bg)
            .stroke(Stroke::new(1.0_f32, accent))
            .show(ui, |ui| {
                ui.horizontal_wrapped(|ui| {
                    ui.label(RichText::new(&fb.message).small().strong().color(accent));
                    if ui.small_button("×").clicked() {
                        dismiss_fb = true;
                    }
                });
            });
        if dismiss_fb {
            state.last_feedback = None;
        }
    }

    // SketchXpert Auto-Repair Banner whenever sketch is OverDefined, Inconsistent, or NotConverged.
    // Uses cached ConflictAnalysis & SketchRepairSuggestions so idle frames perform ZERO solves!
    let report = state.cached_or_solve(sk).clone();
    if matches!(
        report.status,
        SolveStatus::OverDefined | SolveStatus::Inconsistent | SolveStatus::NotConverged
    ) {
        let is_conflict = matches!(
            report.status,
            SolveStatus::Inconsistent | SolveStatus::NotConverged
        );
        let bg = if is_conflict {
            tk.error_bg
        } else {
            tk.warning_bg
        };
        let accent = if is_conflict {
            tk.accent_primary
        } else {
            tk.accent_warning
        };
        let conflict_analysis = state.cached_conflict_analysis().cloned();
        let suggestions = state.cached_repair_suggestions().to_vec();
        let redundant_dim_ids: Vec<ConstraintId> = if !is_conflict {
            report
                .redundant_constraints
                .iter()
                .copied()
                .filter(|&cid| {
                    !sk.is_constraint_driven(cid)
                        && sk
                            .constraints
                            .iter()
                            .find(|c| c.id() == cid)
                            .is_some_and(Sketch2D::is_dimensional_constraint)
                })
                .collect()
        } else {
            Vec::new()
        };
        let mut apply_auto = false;
        let mut apply_cids: Option<Vec<u32>> = None;
        let mut make_ref_cid: Option<ConstraintId> = None;

        egui::Frame::group(ui.style())
            .fill(bg)
            .stroke(Stroke::new(1.0_f32, accent))
            .show(ui, |ui| {
                ui.horizontal_wrapped(|ui| {
                    let hdr = match report.status {
                        SolveStatus::Inconsistent => tr(
                            active_lang,
                            "Skizzen-Diagnose: Widerspruechliche Bedingungen erkannt!",
                            "Sketch Diagnostics: Contradictory constraints detected!",
                        ),
                        SolveStatus::NotConverged => tr(
                            active_lang,
                            "Skizzen-Diagnose: Solver nicht konvergiert (numerische Pruefung)!",
                            "Sketch Diagnostics: Solver did not converge (numerical check)!",
                        ),
                        _ => tr(
                            active_lang,
                            "Skizzen-Diagnose: Konsistent ueberbestimmt (redundant, kein Widerspruch) - Referenzmass moeglich!",
                            "Sketch Diagnostics: Consistently over-defined (redundant, no conflict) - can convert to Reference!",
                        ),
                    };
                    ui.label(RichText::new(hdr).strong().color(accent));
                    if ui
                        .button(
                            RichText::new("[Automatisch reparieren]")
                                .strong()
                                .color(tk.accent_success),
                        )
                        .clicked()
                    {
                        apply_auto = true;
                    }
                });
                if !redundant_dim_ids.is_empty() {
                    ui.horizontal_wrapped(|ui| {
                        ui.label(
                            RichText::new(tr(
                                active_lang,
                                "Redundante Masse als nicht-treibendes Referenzmass markieren:",
                                "Convert redundant dimension to non-driving reference:",
                            ))
                            .small()
                            .color(tk.text_primary),
                        );
                        for &rcid in &redundant_dim_ids {
                            if ui
                                .small_button(format!("#{rcid} -> Referenzmass"))
                                .clicked()
                            {
                                make_ref_cid = Some(rcid);
                            }
                        }
                    });
                }
                if let Some(ref ca) = conflict_analysis {
                    let msg = match ca {
                        ConflictAnalysis::VerifiedMinimalCore(ids) => format!(
                            "Bewiesener minimaler Konfliktkern (MUS): Constraints {:?} (nicht gemeinsam erfuellbar)",
                            ids
                        ),
                        ConflictAnalysis::BudgetExceeded(ids) => format!(
                            "Konflikt-Kandidatensatz (Probe-Limit erreicht): {:?}",
                            ids
                        ),
                        ConflictAnalysis::SuspectedConflict(ids) => format!(
                            "Numerische Nicht-Konvergenz (kein bewiesener Widerspruch, verdaechtige Constraints: {:?})",
                            ids
                        ),
                        ConflictAnalysis::NumericalFailure => {
                            "Numerischer Solver-Fehler (nicht-endliche Residuen).".into()
                        }
                        ConflictAnalysis::Consistent => {
                            "System bei erneuter Analyse konsistent.".into()
                        }
                    };
                    ui.label(RichText::new(msg).small().color(tk.text_primary));
                }
                for (idx, s) in suggestions.iter().enumerate() {
                    let clean_reason = s.reason_de.replace('\u{2192}', "->");
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new(format!("{}. {}", idx + 1, clean_reason))
                                .small()
                                .color(tk.text_primary),
                        );
                        if ui.small_button("Anwenden").clicked() {
                            apply_cids = Some(s.remove_constraint_ids.clone());
                        }
                    });
                }
            });

        if let Some(rcid) = make_ref_cid {
            changed |= state.set_constraint_driven_transactional(sk, rcid, true);
        } else if apply_auto {
            changed |= record_sketch_mutation(state, sk, |sk| sk.auto_repair().is_some());
        } else if let Some(cids) = apply_cids {
            changed |= record_sketch_mutation(state, sk, |sk| {
                let mut rm = false;
                for cid in cids {
                    rm |= sk.remove_constraint(cid);
                }
                rm
            });
        }
    }

    // Smart Dimension inline edit prompt bar (strict unclamped f64 text input + Reference option)
    if state.dim_prompt.is_some() {
        let mut commit_dim = false;
        let mut cancel_dim = false;
        let dec_mm = state.dim_decimals_mm;
        egui::Frame::group(ui.style())
            .fill(tk.info_bg)
            .stroke(Stroke::new(1.0_f32, tk.border))
            .show(ui, |ui| {
                ui.horizontal_wrapped(|ui| {
                    if let Some(ref mut p) = state.dim_prompt {
                        if !p.input_text_dirty && p.formatted_unit != active_unit {
                            p.input_text = active_unit.format_sketch_edit_value(p.value_mm, dec_mm);
                            p.formatted_unit = active_unit;
                        }
                        ui.strong(&p.title);
                        let te_out = egui::TextEdit::singleline(&mut p.input_text)
                            .id_salt("smart_dim_prompt_input")
                            .desired_width(110.0)
                            .hint_text(active_unit.length_suffix())
                            .show(ui);
                        if p.just_opened {
                            te_out.response.request_focus();
                            let char_len = p.input_text.chars().count();
                            let mut te_state = te_out.state;
                            te_state
                                .cursor
                                .set_char_range(Some(egui::text::CCursorRange::two(
                                    egui::text::CCursor::new(0),
                                    egui::text::CCursor::new(char_len),
                                )));
                            te_state.store(ui.ctx(), te_out.response.id);
                            p.just_opened = false;
                        }
                        if te_out.response.changed() {
                            p.input_text_dirty = true;
                            p.error_msg = None;
                        }
                        ui.label(
                            RichText::new(active_unit.length_suffix())
                                .small()
                                .color(tk.text_muted),
                        );
                        ui.checkbox(&mut p.as_reference, t("Referenzmass", "Reference"))
                            .on_hover_text(t(
                                "Als nicht-treibendes Referenzmass (geklammert) einfuegen",
                                "Insert as non-driving reference dimension (in parentheses)",
                            ));
                    }
                    if ui
                        .button(
                            RichText::new(t("[OK] Uebernehmen", "[OK] Apply"))
                                .color(tk.accent_success),
                        )
                        .clicked()
                        || ui.input(|i| i.key_pressed(egui::Key::Enter))
                    {
                        commit_dim = true;
                    }
                    if ui.button(t("Abbrechen", "Cancel")).clicked()
                        || ui.input(|i| i.key_pressed(egui::Key::Escape))
                    {
                        cancel_dim = true;
                    }
                });
                if let Some(ref p) = state.dim_prompt {
                    if let Some(ref err_msg) = p.error_msg {
                        ui.label(
                            RichText::new(err_msg)
                                .small()
                                .strong()
                                .color(tk.accent_primary),
                        );
                    }
                }
            });
        if commit_dim {
            changed |= state.apply_dim_prompt(sk);
        } else if cancel_dim {
            state.dim_prompt = None;
            state.last_feedback = None;
        }
    }

    // Active constraints compact bar:
    // - True 1-Transaction = 1-Undo coalesced editing (click-to-type TextEdit OR smooth drag)
    // - Zero silent clamping, full f64 precision, Escape rollback (0 Undo), No-op (0 Undo)
    // - Driven/Reference dimension toggle + pagination (>24 dims) for 1000-entity responsiveness
    if !sk.constraints.is_empty() {
        let mut rm_cid: Option<ConstraintId> = None;
        let mut toggle_driven_req: Option<(ConstraintId, bool)> = None;
        let mut start_edit_req: Option<ActiveDimEdit> = None;
        let mut commit_text_edit: Option<(bool, bool)> = None; // (is_enter, is_escape)
        let mut drag_step_req: Option<(ConstraintId, f64)> = None;
        let mut drag_finish_req = false;
        let mut drag_cancel_req = false;

        let dim_constraints: Vec<(ConstraintId, &'static str, f64, bool, bool)> = sk
            .constraints
            .iter()
            .filter_map(|c| match *c {
                SketchConstraint::Distance { id, value, .. } => {
                    Some((id, "D", value, false, false))
                }
                SketchConstraint::HorizontalDistance { id, value, .. } => {
                    Some((id, "D", value, false, true))
                }
                SketchConstraint::VerticalDistance { id, value, .. } => {
                    Some((id, "D", value, false, true))
                }
                SketchConstraint::Radius { id, value, .. } => {
                    Some((id, "Ø", value * 2.0, true, false))
                }
                _ => None,
            })
            .collect();

        if !dim_constraints.is_empty() {
            const COMPACT_DIM_LIMIT: usize = 24;
            let total_dims = dim_constraints.len();
            let active_edit_cid = state.active_dim_edit.as_ref().map(|e| e.constraint_id);
            let visible_dims: Vec<(ConstraintId, &'static str, f64, bool, bool)> =
                if total_dims <= COMPACT_DIM_LIMIT || state.show_all_dimensions {
                    dim_constraints
                } else {
                    let mut picked: Vec<(ConstraintId, &'static str, f64, bool, bool)> =
                        Vec::with_capacity(COMPACT_DIM_LIMIT);
                    let mut picked_ids: HashSet<ConstraintId> = HashSet::new();
                    for item in &dim_constraints {
                        let cid = item.0;
                        let is_priority = active_edit_cid == Some(cid)
                            || report.conflicting_constraints.contains(&cid)
                            || report.redundant_constraints.contains(&cid);
                        if is_priority && picked.len() < COMPACT_DIM_LIMIT && picked_ids.insert(cid)
                        {
                            picked.push(*item);
                        }
                    }
                    for item in &dim_constraints {
                        if picked.len() >= COMPACT_DIM_LIMIT {
                            break;
                        }
                        if picked_ids.insert(item.0) {
                            picked.push(*item);
                        }
                    }
                    picked
                };

            let dec_mm = state.dim_decimals_mm;
            ui.horizontal_wrapped(|ui| {
                ui.label(RichText::new("Masse/Rel.:").small().color(tk.text_muted));
                for (cid, sym, disp_mm, is_dia, is_signed) in visible_dims {
                    let is_driven = sk.is_constraint_driven(cid);
                    let is_conflicting = report.conflicting_constraints.contains(&cid);
                    let is_redundant = report.redundant_constraints.contains(&cid);

                    ui.push_id(("sketch_dim_item", cid), |ui| {
                        if is_driven {
                            let lbl = format!(
                                "({sym}#{cid}={}) [REF]",
                                active_unit.format_sketch_length_with_decimals(disp_mm, dec_mm)
                            );
                            ui.label(RichText::new(lbl).small().color(tk.text_muted));
                            if ui
                                .push_id("dim_drive_btn", |ui| {
                                    ui.small_button(t("Treibend", "Drive")).on_hover_text(t(
                                        "Referenzmass wieder in treibendes Mass umwandeln",
                                        "Convert reference dimension back to driving dimension",
                                    ))
                                })
                                .inner
                                .clicked()
                            {
                                toggle_driven_req = Some((cid, false));
                            }
                            if ui
                                .push_id("dim_del_btn", |ui| {
                                    ui.small_button("×").on_hover_text("Constraint entfernen")
                                })
                                .inner
                                .clicked()
                            {
                                rm_cid = Some(cid);
                            }
                            return;
                        }

                        let is_text_editing_this = state.active_dim_edit.as_ref().is_some_and(|e| {
                            e.constraint_id == cid && e.mode == DimEditMode::Text
                        });

                        if is_text_editing_this {
                            ui.label(RichText::new(format!("{sym}#{cid}=")).small().strong());
                            if let Some(ref mut edit) = state.active_dim_edit {
                                let te_out = egui::TextEdit::singleline(&mut edit.draft_text)
                                    .id_salt(("dim_text_edit", cid))
                                    .desired_width(86.0)
                                    .show(ui);
                                if edit.just_opened {
                                    te_out.response.request_focus();
                                    let char_len = edit.draft_text.chars().count();
                                    let mut te_state = te_out.state;
                                    te_state.cursor.set_char_range(Some(
                                        egui::text::CCursorRange::two(
                                            egui::text::CCursor::new(0),
                                            egui::text::CCursor::new(char_len),
                                        ),
                                    ));
                                    te_state.store(ui.ctx(), te_out.response.id);
                                    edit.just_opened = false;
                                }
                                let esc = ui.input(|i| i.key_pressed(egui::Key::Escape));
                                let enter = ui.input(|i| i.key_pressed(egui::Key::Enter));
                                if esc {
                                    commit_text_edit = Some((false, true));
                                } else if enter {
                                    commit_text_edit = Some((true, false));
                                } else if te_out.response.lost_focus() {
                                    commit_text_edit = Some((false, false));
                                }
                            }
                            ui.label(
                                RichText::new(active_unit.length_suffix())
                                    .small()
                                    .color(tk.text_muted),
                            );
                        } else {
                            let chip_txt = format!(
                                "{sym}#{cid}={}",
                                active_unit.format_sketch_length_with_decimals(disp_mm, dec_mm)
                            );
                            let chip_col = if is_conflicting {
                                tk.accent_primary
                            } else if is_redundant {
                                tk.accent_warning
                            } else {
                                tk.text_primary
                            };
                            let chip_resp = ui
                                .push_id("dim_chip_btn", |ui| {
                                    ui.add(
                                        egui::Button::new(
                                            RichText::new(chip_txt).small().color(chip_col),
                                        )
                                        .sense(Sense::click_and_drag()),
                                    )
                                    .on_hover_text(t(
                                        "Klicken zum praezisen Eingeben (Enter/Esc) oder horizontal ziehen (1 Undo-Transaktion)",
                                        "Click for exact text entry (Enter/Esc) or drag horizontally (1 coalesced Undo)",
                                    ))
                                })
                                .inner;

                            if chip_resp.clicked() {
                                let initial_text =
                                    active_unit.format_sketch_edit_value(disp_mm, dec_mm);
                                start_edit_req = Some(ActiveDimEdit {
                                    constraint_id: cid,
                                    is_diameter: is_dia,
                                    pre_snapshot: sk.clone(),
                                    original_value_mm: disp_mm,
                                    initial_text: initial_text.clone(),
                                    draft_text: initial_text,
                                    mode: DimEditMode::Text,
                                    just_opened: true,
                                    has_mutated: false,
                                    drag_accum_px: 0.0,
                                });
                            } else if chip_resp.drag_started() {
                                let initial_text =
                                    active_unit.format_sketch_edit_value(disp_mm, dec_mm);
                                start_edit_req = Some(ActiveDimEdit {
                                    constraint_id: cid,
                                    is_diameter: is_dia,
                                    pre_snapshot: sk.clone(),
                                    original_value_mm: disp_mm,
                                    initial_text: initial_text.clone(),
                                    draft_text: initial_text,
                                    mode: DimEditMode::Drag,
                                    just_opened: false,
                                    has_mutated: false,
                                    drag_accum_px: 0.0,
                                });
                            } else if chip_resp.dragged() {
                                if ui.input(|i| i.key_pressed(egui::Key::Escape)) {
                                    drag_cancel_req = true;
                                } else if let Some(ref mut edit) = state.active_dim_edit {
                                    if edit.constraint_id == cid && edit.mode == DimEditMode::Drag {
                                        let dx_px = chip_resp.drag_delta().x;
                                        if dx_px.abs() > 1e-4 {
                                            edit.drag_accum_px += dx_px;
                                            let step_mm = (edit.original_value_mm.abs() * 0.005)
                                                .clamp(0.001, 0.5);
                                            let raw_cand = edit.original_value_mm
                                                + (edit.drag_accum_px as f64) * step_mm;
                                            let cand_mm =
                                                if is_signed && edit.original_value_mm < 0.0 {
                                                    raw_cand
                                                        .clamp(-MAX_SKETCH_DIM_MM, MAX_SKETCH_DIM_MM)
                                                } else {
                                                    raw_cand
                                                        .clamp(MIN_SKETCH_DIM_MM, MAX_SKETCH_DIM_MM)
                                                };
                                            let target_val =
                                                if is_dia { cand_mm * 0.5 } else { cand_mm };
                                            drag_step_req = Some((cid, target_val));
                                        }
                                    }
                                }
                            } else if chip_resp.drag_stopped() {
                                drag_finish_req = true;
                            }

                            if is_redundant
                                && ui
                                    .push_id("dim_ref_btn", |ui| {
                                        ui.small_button("Ref").on_hover_text(t(
                                            "Als nicht-treibendes Referenzmass markieren",
                                            "Mark as non-driving reference dimension",
                                        ))
                                    })
                                    .inner
                                    .clicked()
                            {
                                toggle_driven_req = Some((cid, true));
                            }
                            if ui
                                .push_id("dim_del_btn", |ui| {
                                    ui.small_button("×").on_hover_text("Constraint entfernen")
                                })
                                .inner
                                .clicked()
                            {
                                rm_cid = Some(cid);
                            }
                        }
                    });
                }

                if total_dims > COMPACT_DIM_LIMIT {
                    let toggle_lbl = if state.show_all_dimensions {
                        t("Weniger anzeigen", "Show fewer").to_string()
                    } else {
                        format!("+ {} weitere", total_dims - COMPACT_DIM_LIMIT)
                    };
                    if ui.small_button(toggle_lbl).clicked() {
                        state.show_all_dimensions = !state.show_all_dimensions;
                    }
                }
            });
        }

        if let Some(new_edit) = start_edit_req {
            // If an earlier unsaved drag/edit existed, cancel it cleanly before starting a new one.
            state.cancel_pending_edits(sk);
            state.active_dim_edit = Some(new_edit);
            ui.ctx().request_repaint();
        }

        if drag_cancel_req {
            if state.cancel_pending_edits(sk) {
                changed = false;
            }
        } else if let Some((cid, target_val)) = drag_step_req {
            if state.apply_dimension_edit_transactional(sk, cid, target_val, None) {
                if let Some(ref mut edit) = state.active_dim_edit {
                    if edit.constraint_id == cid && edit.mode == DimEditMode::Drag {
                        edit.has_mutated = true;
                    }
                }
                changed = true;
            }
        } else if drag_finish_req {
            if let Some(edit) = state.active_dim_edit.take() {
                if edit.mode == DimEditMode::Drag
                    && edit.has_mutated
                    && sk.state_fingerprint() != edit.pre_snapshot.state_fingerprint()
                {
                    state.push_undo_snapshot(edit.pre_snapshot);
                    changed = true;
                }
            }
        }

        if let Some((is_enter, is_escape)) = commit_text_edit {
            ui.ctx().request_repaint();
            if let Some(edit) = state.active_dim_edit.take() {
                if is_escape {
                    if edit.has_mutated {
                        *sk = edit.pre_snapshot;
                        state.invalidate_solve_cache();
                    }
                    state.last_feedback = None;
                } else if edit.draft_text.trim() == edit.initial_text.trim() {
                    // Exact no-op: 0 mutations, 0 Undo snapshots, 0 solver calls!
                } else {
                    let allow_signed_negative = edit.original_value_mm < 0.0 && !edit.is_diameter;
                    let parsed_res = if allow_signed_negative {
                        match parse_length_to_mm(&edit.draft_text, active_unit) {
                            Some(v) if v.is_finite() && v.abs() <= MAX_SKETCH_DIM_MM => Ok(v),
                            Some(v) if !v.is_finite() => {
                                Err(crate::ui::i18n::LengthParseError::NonFinite
                                    .message(active_lang, active_unit))
                            }
                            Some(v) => Err(crate::ui::i18n::LengthParseError::AboveMaximum {
                                value_mm: v.abs(),
                                max_mm: MAX_SKETCH_DIM_MM,
                            }
                            .message(active_lang, active_unit)),
                            None => Err(crate::ui::i18n::LengthParseError::InvalidSyntax
                                .message(active_lang, active_unit)),
                        }
                    } else {
                        parse_positive_length_strict_mm(
                            &edit.draft_text,
                            active_unit,
                            MIN_SKETCH_DIM_MM,
                            MAX_SKETCH_DIM_MM,
                        )
                        .map_err(|e| e.message(active_lang, active_unit))
                    };

                    match parsed_res {
                        Ok(parsed_mm) => {
                            if (parsed_mm - edit.original_value_mm).abs() <= 1e-12 {
                                // Numeric no-op (e.g. typed "40" for "40.000"): 0 Undo, 0 mutation!
                            } else {
                                let target_val = if edit.is_diameter {
                                    parsed_mm * 0.5
                                } else {
                                    parsed_mm
                                };
                                let ok = state.apply_dimension_edit_transactional(
                                    sk,
                                    edit.constraint_id,
                                    target_val,
                                    Some(edit.pre_snapshot.clone()),
                                );
                                if ok {
                                    changed = true;
                                } else if is_enter {
                                    // Keep edit open on Enter so the user can fix or press Escape
                                    state.active_dim_edit = Some(edit);
                                }
                            }
                        }
                        Err(msg) => {
                            state.last_feedback = Some(SketchFeedback {
                                kind: SketchFeedbackKind::Error,
                                message: msg,
                                conflicting_constraints: Vec::new(),
                            });
                            if is_enter {
                                state.active_dim_edit = Some(edit);
                            }
                        }
                    }
                }
            }
        }

        if let Some((cid, driven)) = toggle_driven_req {
            state.cancel_pending_edits(sk);
            changed |= state.set_constraint_driven_transactional(sk, cid, driven);
        }
        if let Some(cid) = rm_cid {
            state.cancel_pending_edits(sk);
            changed |= record_sketch_mutation(state, sk, |sk| sk.remove_constraint(cid));
        }
    }

    // Interactive 2D Canvas
    let avail = ui.available_size();
    let canvas_h = (avail.y - 6.0).max(260.0);
    let (rect, resp) =
        ui.allocate_exact_size(Vec2::new(avail.x, canvas_h), Sense::click_and_drag());

    // Middle or Right drag = Pan; Scroll = Zoom
    if resp.dragged_by(egui::PointerButton::Middle)
        || resp.dragged_by(egui::PointerButton::Secondary)
    {
        state.pan += resp.drag_delta();
    }
    if resp.clicked_by(egui::PointerButton::Secondary) {
        if state.tool == SketchTool::Spline && state.draft_pts.len() >= 2 {
            if state.commit_spline(sk, false) {
                changed = true;
            }
        } else {
            state.cancel_draft();
        }
    }
    if state.dim_prompt.is_none()
        && state.active_dim_edit.is_none()
        && state.tool == SketchTool::Spline
        && state.draft_pts.len() >= 2
        && ui.input(|i| i.key_pressed(egui::Key::Enter))
        && state.commit_spline(sk, false)
    {
        changed = true;
    }
    if ui.input(|i| i.key_pressed(egui::Key::Escape)) {
        state.cancel_pending_edits(sk);
    }
    if state.dim_prompt.is_none()
        && state.active_dim_edit.is_none()
        && !ui.ctx().wants_keyboard_input()
        && !state.selected_entities.is_empty()
        && ui.input(|i| i.key_pressed(egui::Key::Delete) || i.key_pressed(egui::Key::Backspace))
    {
        let ids_to_del = state.selected_entities.clone();
        if record_sketch_mutation(state, sk, |sk| {
            let mut any_del = false;
            for eid in &ids_to_del {
                any_del |= sk.trim_entity(*eid);
            }
            any_del
        }) {
            state.selected_entities.clear();
            changed = true;
        }
    }
    let scroll = ui.input(|i| i.smooth_scroll_delta.y);
    if resp.hovered() && scroll.abs() > 0.1 {
        state.zoom = (state.zoom * (1.0 + scroll * 0.002)).clamp(0.05, 5000.0);
    }

    let origin = rect.center() + state.pan;
    let z = state.zoom;
    let to_scr =
        |x: f64, y: f64| -> Pos2 { Pos2::new(origin.x + x as f32 * z, origin.y - y as f32 * z) };
    let to_mm = |p: Pos2| -> (f64, f64) {
        (
            (p.x - origin.x) as f64 / z as f64,
            (origin.y - p.y) as f64 / z as f64,
        )
    };
    let hit_tol_mm = (10.0 / z).clamp(0.4, 8.0) as f64;

    // Hover & Snap calculation
    let hover_mm = resp.hover_pos().map(to_mm);
    let snap = hover_mm.map(|(x, y)| state.find_snap(sk, x, y, hit_tol_mm));
    state.hover_entity = hover_mm.and_then(|(x, y)| state.hit_test_entity(sk, x, y, hit_tol_mm));

    // Primary mouse interactions on canvas (coalesced 1-Transaction = 1-Undo + Escape rollback)
    if state.tool == SketchTool::SelectDrag {
        if resp.drag_started_by(egui::PointerButton::Primary) {
            if let Some((mx, my)) = resp.interact_pointer_pos().map(to_mm) {
                state.dragging_entity = state.hit_test_entity(sk, mx, my, hit_tol_mm);
                state.drag_last_mm = Some([mx, my]);
                state.drag_has_moved = false;
                if let Some(eid) = state.dragging_entity {
                    state.selected_entities = vec![eid];
                    state.drag_pre_snapshot = Some(sk.clone());
                } else {
                    state.drag_pre_snapshot = None;
                }
            }
        }
        if resp.dragged_by(egui::PointerButton::Primary) {
            if let (Some(eid), Some(last), Some((mx, my))) = (
                state.dragging_entity,
                state.drag_last_mm,
                resp.interact_pointer_pos().map(to_mm),
            ) {
                let dx = mx - last[0];
                let dy = my - last[1];
                if dx.hypot(dy) > 1e-4 {
                    let mut trial = sk.clone();
                    if trial.move_entity_delta(eid, dx, dy) {
                        match trial.solve_with_policy(state.branch_policy) {
                            Ok(rep) => {
                                *sk = trial;
                                state.update_solve_cache(sk, rep, true);
                                state.drag_has_moved = true;
                                changed = true;
                            }
                            Err(_) => {
                                // Fail-closed during drag: preserve last valid state without flipping/corrupting.
                            }
                        }
                    }
                    state.drag_last_mm = Some([mx, my]);
                }
            }
        }
        if resp.drag_stopped_by(egui::PointerButton::Primary) {
            if let Some(pre) = state.drag_pre_snapshot.take() {
                if state.drag_has_moved && sk.state_fingerprint() != pre.state_fingerprint() {
                    state.push_undo_snapshot(pre);
                    changed = true;
                }
            }
            state.dragging_entity = None;
            state.drag_last_mm = None;
            state.drag_has_moved = false;
        }
    }

    if resp.clicked_by(egui::PointerButton::Primary) {
        if let Some((mx, my)) = resp.interact_pointer_pos().map(to_mm) {
            let additive =
                ui.input(|i| i.modifiers.shift || i.modifiers.ctrl || i.modifiers.command);
            if state.handle_click(sk, mx, my, hit_tol_mm, additive) {
                let _ = state.cached_or_solve(sk);
                changed = true;
            }
        }
    }

    // Paint 2D Canvas
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, 2.0, Color32::from_rgb(250, 251, 253));

    // Adaptive Grid
    let major_step = 10.0_f64;
    let minor_step = if z > 4.0 { 2.0_f64 } else { 5.0_f64 };
    let grid_extent = 300.0_f64;
    let minor_col = Color32::from_rgb(236, 240, 246);
    let major_col = Color32::from_rgb(218, 224, 234);
    let mut g = -grid_extent;
    while g <= grid_extent {
        let is_major = (g / major_step).round() * major_step == g;
        let col = if is_major { major_col } else { minor_col };
        let w = if is_major { 0.9_f32 } else { 0.5_f32 };
        painter.line_segment(
            [to_scr(g, -grid_extent), to_scr(g, grid_extent)],
            Stroke::new(w, col),
        );
        painter.line_segment(
            [to_scr(-grid_extent, g), to_scr(grid_extent, g)],
            Stroke::new(w, col),
        );
        g += minor_step;
    }

    // Origin axes & origin triad mark
    painter.line_segment(
        [to_scr(-grid_extent, 0.0), to_scr(grid_extent, 0.0)],
        Stroke::new(1.1_f32, Color32::from_rgba_unmultiplied(209, 18, 26, 140)),
    );
    painter.line_segment(
        [to_scr(0.0, -grid_extent), to_scr(0.0, grid_extent)],
        Stroke::new(1.1_f32, Color32::from_rgba_unmultiplied(24, 136, 72, 140)),
    );
    painter.circle_stroke(
        to_scr(0.0, 0.0),
        4.5_f32,
        Stroke::new(1.3_f32, HAINBUCH_RED),
    );

    // Reuse cached solver status (0 solves on idle frames, 0 duplicate solves after mutations/drags!)
    let live_rep = state.cached_or_solve(sk).clone();
    let dec_mm = state.dim_decimals_mm;

    // Pre-index entity coordinates & endpoints once per frame in O(N) instead of O(N²) linear scans.
    let mut pt_map: HashMap<EntityId, [f64; 2]> = HashMap::with_capacity(sk.entities.len());
    let mut line_map: HashMap<EntityId, (EntityId, EntityId)> = HashMap::new();
    let mut circle_map: HashMap<EntityId, (EntityId, f64)> = HashMap::new();
    let mut ellipse_center_map: HashMap<EntityId, EntityId> = HashMap::new();
    for ent in &sk.entities {
        match *ent {
            SketchEntity::Point { id, x, y, .. } => {
                pt_map.insert(id, [x, y]);
            }
            SketchEntity::Line { id, start, end, .. } => {
                line_map.insert(id, (start, end));
            }
            SketchEntity::Circle {
                id, center, radius, ..
            } => {
                circle_map.insert(id, (center, radius));
            }
            SketchEntity::Ellipse { id, center, .. } => {
                ellipse_center_map.insert(id, center);
            }
            _ => {}
        }
    }
    let selected_set: HashSet<EntityId> = state.selected_entities.iter().copied().collect();

    // Draw all Sketch Entities with Hainbuch CAD Status Color Coding
    for ent in &sk.entities {
        let eid = ent.id();
        let is_sel = selected_set.contains(&eid);
        let is_hov = state.hover_entity == Some(eid);
        let ent_col = if is_sel {
            CAD_GREEN
        } else if is_hov {
            Color32::from_rgb(238, 128, 16)
        } else if ent.is_construction() {
            // Crisp CAD-Blue/Slate tint so Hilfslinien stand out cleanly from solid profile lines
            Color32::from_rgb(76, 118, 168)
        } else {
            match live_rep
                .entity_status
                .get(&eid)
                .copied()
                .unwrap_or(live_rep.status)
            {
                SolveStatus::FullyDefined => Color32::from_rgb(16, 22, 32), // Crisp Black
                SolveStatus::UnderDefined => CAD_BLUE,                      // CAD Blue
                SolveStatus::OverDefined => CAD_AMBER, // Consistent OverDefined (amber, distinct from Red conflict)
                SolveStatus::Inconsistent | SolveStatus::NotConverged => HAINBUCH_RED, // Alert Red
            }
        };
        let stroke_w: f32 = if is_sel || is_hov {
            2.6
        } else if ent.is_construction() {
            1.5
        } else {
            2.0
        };
        let stroke = Stroke::new(stroke_w, ent_col);

        match ent {
            SketchEntity::Point {
                x,
                y,
                fixed,
                construction,
                ..
            } => {
                let p = to_scr(*x, *y);
                let pt_col = if is_sel {
                    CAD_GREEN
                } else if *construction {
                    Color32::from_rgb(76, 118, 168)
                } else if *fixed {
                    Color32::from_rgb(16, 22, 32)
                } else {
                    HAINBUCH_RED
                };
                if *construction {
                    painter.circle_stroke(
                        p,
                        if is_hov || is_sel { 4.5 } else { 3.5 },
                        Stroke::new(1.3_f32, pt_col),
                    );
                    painter.line_segment(
                        [p - Vec2::new(5.0, 0.0), p + Vec2::new(5.0, 0.0)],
                        Stroke::new(1.0_f32, pt_col),
                    );
                    painter.line_segment(
                        [p - Vec2::new(0.0, 5.0), p + Vec2::new(0.0, 5.0)],
                        Stroke::new(1.0_f32, pt_col),
                    );
                } else {
                    painter.circle_filled(p, if is_hov || is_sel { 4.2 } else { 3.0 }, pt_col);
                }
                if *fixed {
                    painter.rect_stroke(
                        Rect::from_center_size(p, Vec2::splat(8.0)),
                        0.0_f32,
                        Stroke::new(1.0_f32, Color32::from_rgb(16, 22, 32)),
                        egui::StrokeKind::Middle,
                    );
                }
            }
            SketchEntity::Line {
                start,
                end,
                construction,
                ..
            } => {
                if let (Some(&a), Some(&b)) = (pt_map.get(start), pt_map.get(end)) {
                    let pa = to_scr(a[0], a[1]);
                    let pb = to_scr(b[0], b[1]);
                    if *construction {
                        draw_dash_dot_line(&painter, pa, pb, stroke, 12.0, 4.0, 2.5);
                    } else {
                        painter.line_segment([pa, pb], stroke);
                    }
                }
            }
            SketchEntity::Circle {
                center,
                radius,
                construction,
                ..
            } => {
                if let Some(&c) = pt_map.get(center) {
                    if *construction {
                        let segs = 48usize;
                        let mut pts = Vec::with_capacity(segs + 1);
                        for i in 0..=segs {
                            let ang = (i as f64) * std::f64::consts::TAU / (segs as f64);
                            pts.push(to_scr(
                                c[0] + *radius * ang.cos(),
                                c[1] + *radius * ang.sin(),
                            ));
                        }
                        draw_dash_dot_polyline(&painter, &pts, stroke, 10.0, 4.0, 2.5);
                    } else {
                        painter.circle_stroke(to_scr(c[0], c[1]), *radius as f32 * z, stroke);
                    }
                }
            }
            SketchEntity::Rectangle {
                cx,
                cy,
                width,
                height,
                construction,
                ..
            } => {
                let p0 = to_scr(*cx - *width * 0.5, *cy + *height * 0.5);
                let p1 = to_scr(*cx + *width * 0.5, *cy - *height * 0.5);
                if *construction {
                    let r = Rect::from_min_max(p0, p1);
                    let tl = r.left_top();
                    let tr = r.right_top();
                    let br = r.right_bottom();
                    let bl = r.left_bottom();
                    for [a, b] in [[tl, tr], [tr, br], [br, bl], [bl, tl]] {
                        draw_dash_dot_line(&painter, a, b, stroke, 10.0, 4.0, 2.5);
                    }
                } else {
                    painter.rect_stroke(
                        Rect::from_min_max(p0, p1),
                        0.0,
                        stroke,
                        egui::StrokeKind::Middle,
                    );
                }
            }
            SketchEntity::Slot {
                x1,
                y1,
                x2,
                y2,
                width,
                construction,
                ..
            } => {
                let pa = to_scr(*x1, *y1);
                let pb = to_scr(*x2, *y2);
                draw_dash_dot_line(
                    &painter,
                    pa,
                    pb,
                    Stroke::new(1.1_f32, Color32::from_rgb(76, 118, 168)),
                    10.0,
                    4.0,
                    2.5,
                );
                let stadium_mm = sample_slot_stadium_points(*x1, *y1, *x2, *y2, *width, 20);
                if stadium_mm.len() >= 3 {
                    let mut scr_pts: Vec<Pos2> =
                        stadium_mm.iter().map(|p| to_scr(p[0], p[1])).collect();
                    if *construction {
                        if let Some(&first) = scr_pts.first() {
                            scr_pts.push(first);
                        }
                        draw_dash_dot_polyline(&painter, &scr_pts, stroke, 10.0, 4.0, 2.5);
                    } else {
                        painter.add(egui::Shape::closed_line(scr_pts, stroke));
                    }
                }
            }
            SketchEntity::Arc {
                center,
                start,
                end,
                ccw,
                construction,
                ..
            } => {
                if let (Some(&c), Some(&a), Some(&b)) =
                    (pt_map.get(center), pt_map.get(start), pt_map.get(end))
                {
                    let r = (a[0] - c[0]).hypot(a[1] - c[1]);
                    let a0 = (a[1] - c[1]).atan2(a[0] - c[0]);
                    let mut a1 = (b[1] - c[1]).atan2(b[0] - c[0]);
                    if *ccw {
                        while a1 <= a0 {
                            a1 += std::f64::consts::TAU;
                        }
                    } else {
                        while a1 >= a0 {
                            a1 -= std::f64::consts::TAU;
                        }
                    }
                    let segs = 32usize;
                    let mut pts = Vec::with_capacity(segs + 1);
                    for i in 0..=segs {
                        let t = i as f64 / segs as f64;
                        let ang = a0 + (a1 - a0) * t;
                        pts.push(to_scr(c[0] + r * ang.cos(), c[1] + r * ang.sin()));
                    }
                    if *construction {
                        draw_dash_dot_polyline(&painter, &pts, stroke, 10.0, 4.0, 2.5);
                    } else {
                        painter.add(egui::Shape::line(pts, stroke));
                    }
                }
            }
            SketchEntity::Ellipse {
                center,
                rx,
                ry,
                rotation_rad,
                construction,
                ..
            } => {
                if let Some(&c) = pt_map.get(center) {
                    let sampled = sample_ellipse_points(c[0], c[1], *rx, *ry, *rotation_rad, 64);
                    if sampled.len() >= 3 {
                        let mut scr_pts: Vec<Pos2> =
                            sampled.iter().map(|p| to_scr(p[0], p[1])).collect();
                        if *construction {
                            if let Some(&first) = scr_pts.first() {
                                scr_pts.push(first);
                            }
                            draw_dash_dot_polyline(&painter, &scr_pts, stroke, 10.0, 4.0, 2.5);
                        } else {
                            painter.add(egui::Shape::closed_line(scr_pts, stroke));
                        }
                        if is_sel || is_hov {
                            // Subtle major/minor axis guides when selected or hovered
                            let (sr, cr) = rotation_rad.sin_cos();
                            let maj_a = to_scr(c[0] - *rx * cr, c[1] - *rx * sr);
                            let maj_b = to_scr(c[0] + *rx * cr, c[1] + *rx * sr);
                            let min_a = to_scr(c[0] + *ry * sr, c[1] - *ry * cr);
                            let min_b = to_scr(c[0] - *ry * sr, c[1] + *ry * cr);
                            let axis_stroke = Stroke::new(1.0_f32, CAD_MUTED);
                            draw_dashed_line(&painter, maj_a, maj_b, axis_stroke, 5.0, 3.0);
                            draw_dashed_line(&painter, min_a, min_b, axis_stroke, 5.0, 3.0);
                        }
                    }
                }
            }
            SketchEntity::Spline {
                control_points,
                closed,
                construction,
                ..
            } => {
                let ctrl: Vec<[f64; 2]> = control_points
                    .iter()
                    .filter_map(|pid| pt_map.get(pid).copied())
                    .collect();
                let sampled = evaluate_spline_2d(&ctrl, *closed, 14);
                if sampled.len() >= 2 {
                    let mut scr_pts: Vec<Pos2> =
                        sampled.iter().map(|p| to_scr(p[0], p[1])).collect();
                    if *construction {
                        if *closed && scr_pts.len() >= 3 {
                            if let Some(&first) = scr_pts.first() {
                                scr_pts.push(first);
                            }
                        }
                        draw_dash_dot_polyline(&painter, &scr_pts, stroke, 10.0, 4.0, 2.5);
                    } else if *closed && scr_pts.len() >= 3 {
                        painter.add(egui::Shape::closed_line(scr_pts, stroke));
                    } else {
                        painter.add(egui::Shape::line(scr_pts, stroke));
                    }
                }
                if (is_sel || is_hov) && ctrl.len() >= 2 {
                    let poly_stroke =
                        Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(110, 128, 152, 180));
                    let scr_ctrl: Vec<Pos2> = ctrl.iter().map(|p| to_scr(p[0], p[1])).collect();
                    for seg in scr_ctrl.windows(2) {
                        draw_dashed_line(&painter, seg[0], seg[1], poly_stroke, 4.0, 3.0);
                    }
                    if *closed && scr_ctrl.len() >= 3 {
                        if let Some(&last_scr) = scr_ctrl.last() {
                            draw_dashed_line(
                                &painter,
                                last_scr,
                                scr_ctrl[0],
                                poly_stroke,
                                4.0,
                                3.0,
                            );
                        }
                    }
                    for &cp in &scr_ctrl {
                        painter.rect_filled(
                            Rect::from_center_size(cp, Vec2::splat(6.5)),
                            1.0,
                            Color32::WHITE,
                        );
                        painter.rect_stroke(
                            Rect::from_center_size(cp, Vec2::splat(6.5)),
                            1.0,
                            Stroke::new(1.2_f32, ent_col),
                            egui::StrokeKind::Middle,
                        );
                    }
                }
            }
        }
    }

    // Draw Constraint Relation Badges for ALL constraint variants (O(1) map lookups!)
    let line_mid_mm = |lid: EntityId| -> Option<[f64; 2]> {
        let &(s, e) = line_map.get(&lid)?;
        let &pa = pt_map.get(&s)?;
        let &pb = pt_map.get(&e)?;
        Some([0.5 * (pa[0] + pb[0]), 0.5 * (pa[1] + pb[1])])
    };
    let circle_center_rad = |cid: EntityId| -> Option<([f64; 2], f64)> {
        let &(center, radius) = circle_map.get(&cid)?;
        let &c_xy = pt_map.get(&center)?;
        Some((c_xy, radius))
    };

    let conflicting_set: HashSet<ConstraintId> =
        live_rep.conflicting_constraints.iter().copied().collect();
    let redundant_set: HashSet<ConstraintId> =
        live_rep.redundant_constraints.iter().copied().collect();
    let driven_set: HashSet<ConstraintId> = sk.driven_constraint_ids().iter().copied().collect();

    for c in &sk.constraints {
        let cid = c.id();
        let is_conflict = conflicting_set.contains(&cid);
        let is_redundant = redundant_set.contains(&cid);
        let is_driven = driven_set.contains(&cid);
        let badge_col = |default_col: Color32| -> Color32 {
            if is_conflict {
                HAINBUCH_RED
            } else if is_redundant {
                CAD_AMBER
            } else if is_driven {
                CAD_MUTED
            } else {
                default_col
            }
        };

        match *c {
            SketchConstraint::Fixed { point, .. } => {
                if let Some(&p) = pt_map.get(&point) {
                    draw_rel_badge(
                        &painter,
                        to_scr(p[0], p[1]) + Vec2::new(14.0, -10.0),
                        "FIX",
                        badge_col(CAD_NAVY),
                    );
                }
            }
            SketchConstraint::Coincident { a, .. } => {
                if let Some(&pa) = pt_map.get(&a) {
                    draw_rel_badge(
                        &painter,
                        to_scr(pa[0], pa[1]) + Vec2::new(-14.0, -10.0),
                        "COI",
                        badge_col(CAD_GREEN),
                    );
                }
            }
            SketchConstraint::Horizontal { a, b, .. } => {
                if let (Some(&pa), Some(&pb)) = (pt_map.get(&a), pt_map.get(&b)) {
                    let mid = to_scr(0.5 * (pa[0] + pb[0]), 0.5 * (pa[1] + pb[1]));
                    draw_rel_badge(
                        &painter,
                        mid + Vec2::new(0.0, -10.0),
                        "H",
                        badge_col(CAD_GREEN),
                    );
                }
            }
            SketchConstraint::Vertical { a, b, .. } => {
                if let (Some(&pa), Some(&pb)) = (pt_map.get(&a), pt_map.get(&b)) {
                    let mid = to_scr(0.5 * (pa[0] + pb[0]), 0.5 * (pa[1] + pb[1]));
                    draw_rel_badge(
                        &painter,
                        mid + Vec2::new(11.0, 0.0),
                        "V",
                        badge_col(CAD_GREEN),
                    );
                }
            }
            SketchConstraint::Distance { a, b, value, .. }
            | SketchConstraint::HorizontalDistance { a, b, value, .. }
            | SketchConstraint::VerticalDistance { a, b, value, .. } => {
                if let (Some(&pa), Some(&pb)) = (pt_map.get(&a), pt_map.get(&b)) {
                    let mid = to_scr(0.5 * (pa[0] + pb[0]), 0.5 * (pa[1] + pb[1]));
                    draw_rel_badge(
                        &painter,
                        mid + Vec2::new(-24.0, -14.0),
                        if is_driven { "REF" } else { "D" },
                        badge_col(CAD_BLUE),
                    );
                    let formatted = active_unit.format_sketch_length_with_decimals(value, dec_mm);
                    let label = if is_driven {
                        format!("({formatted})")
                    } else {
                        formatted
                    };
                    painter.text(
                        mid + Vec2::new(10.0, -14.0),
                        egui::Align2::CENTER_CENTER,
                        label,
                        FontId::proportional(11.0),
                        badge_col(CAD_NAVY),
                    );
                }
            }
            SketchConstraint::Radius { circle, value, .. } => {
                if let Some((center, _)) = circle_center_rad(circle) {
                    let p = to_scr(center[0] + value * 0.72, center[1] + value * 0.72);
                    draw_rel_badge(
                        &painter,
                        p + Vec2::new(0.0, -8.0),
                        if is_driven { "REF" } else { "R" },
                        badge_col(CAD_BLUE),
                    );
                    let formatted =
                        active_unit.format_sketch_length_with_decimals(value * 2.0, dec_mm);
                    let label = if is_driven {
                        format!("(Ø {formatted})")
                    } else {
                        format!("Ø {formatted}")
                    };
                    painter.text(
                        p + Vec2::new(16.0, -8.0),
                        egui::Align2::LEFT_CENTER,
                        label,
                        FontId::proportional(11.0),
                        badge_col(CAD_NAVY),
                    );
                }
            }
            SketchConstraint::Parallel { line_a, line_b, .. } => {
                for lid in [line_a, line_b] {
                    if let Some(m) = line_mid_mm(lid) {
                        draw_rel_badge(
                            &painter,
                            to_scr(m[0], m[1]) + Vec2::new(0.0, 12.0),
                            "||",
                            badge_col(CAD_BLUE),
                        );
                    }
                }
            }
            SketchConstraint::Perpendicular { line_a, .. } => {
                if let Some(m) = line_mid_mm(line_a) {
                    draw_rel_badge(
                        &painter,
                        to_scr(m[0], m[1]) + Vec2::new(16.0, 12.0),
                        "_|_",
                        badge_col(CAD_BLUE),
                    );
                }
            }
            SketchConstraint::EqualLength { line_a, line_b, .. } => {
                for lid in [line_a, line_b] {
                    if let Some(m) = line_mid_mm(lid) {
                        draw_rel_badge(
                            &painter,
                            to_scr(m[0], m[1]) + Vec2::new(-14.0, 12.0),
                            "=",
                            badge_col(CAD_AMBER),
                        );
                    }
                }
            }
            SketchConstraint::EqualRadius {
                circle_a, circle_b, ..
            } => {
                for cid_e in [circle_a, circle_b] {
                    if let Some((c_xy, r)) = circle_center_rad(cid_e) {
                        draw_rel_badge(
                            &painter,
                            to_scr(c_xy[0] - r * 0.7, c_xy[1] + r * 0.7),
                            "=",
                            badge_col(CAD_AMBER),
                        );
                    }
                }
            }
            SketchConstraint::Concentric { circle_a, .. } => {
                if let Some((c_xy, _)) = circle_center_rad(circle_a) {
                    draw_rel_badge(
                        &painter,
                        to_scr(c_xy[0], c_xy[1]) + Vec2::new(12.0, 10.0),
                        "O",
                        badge_col(CAD_BLUE),
                    );
                }
            }
            SketchConstraint::TangentLineCircle { line, circle, .. } => {
                if let Some(m) = line_mid_mm(line) {
                    draw_rel_badge(
                        &painter,
                        to_scr(m[0], m[1]) + Vec2::new(0.0, -12.0),
                        "T",
                        badge_col(CAD_GREEN),
                    );
                } else if let Some((c_xy, r)) = circle_center_rad(circle) {
                    draw_rel_badge(
                        &painter,
                        to_scr(c_xy[0], c_xy[1] + r),
                        "T",
                        badge_col(CAD_GREEN),
                    );
                }
            }
            SketchConstraint::Symmetric { a, b, .. } => {
                if let (Some(&pa), Some(&pb)) = (pt_map.get(&a), pt_map.get(&b)) {
                    let mid = to_scr(0.5 * (pa[0] + pb[0]), 0.5 * (pa[1] + pb[1]));
                    draw_rel_badge(
                        &painter,
                        mid + Vec2::new(0.0, 12.0),
                        "SYM",
                        badge_col(CAD_BLUE),
                    );
                }
            }
            SketchConstraint::Angle {
                line_a,
                line_b,
                angle_deg,
                ..
            } => {
                if let (Some(ma), Some(mb)) = (line_mid_mm(line_a), line_mid_mm(line_b)) {
                    let mid = to_scr(0.5 * (ma[0] + mb[0]), 0.5 * (ma[1] + mb[1]));
                    draw_rel_badge(
                        &painter,
                        mid + Vec2::new(-16.0, 0.0),
                        if is_driven { "REF" } else { "<" },
                        badge_col(CAD_AMBER),
                    );
                    let lbl = if is_driven {
                        format!("({angle_deg:.2}°)")
                    } else {
                        format!("{angle_deg:.2}°")
                    };
                    painter.text(
                        mid + Vec2::new(12.0, 0.0),
                        egui::Align2::LEFT_CENTER,
                        lbl,
                        FontId::proportional(11.0),
                        badge_col(CAD_NAVY),
                    );
                }
            }
            SketchConstraint::EllipseRadii {
                ellipse, rx, ry, ..
            } => {
                if let Some(&center) = ellipse_center_map.get(&ellipse) {
                    if let Some(&pc) = pt_map.get(&center) {
                        let p = to_scr(pc[0], pc[1]);
                        draw_rel_badge(
                            &painter,
                            p + Vec2::new(0.0, -14.0),
                            &format!(
                                "Rx{}/Ry{}",
                                active_unit.format_sketch_length_with_decimals(rx, dec_mm),
                                active_unit.format_sketch_length_with_decimals(ry, dec_mm)
                            ),
                            badge_col(CAD_BLUE),
                        );
                    }
                }
            }
        }
    }

    // Live Rubberband Preview & Snap Visuals while drawing with Mouse!
    if let Some(sn) = snap {
        let sp = to_scr(sn.x, sn.y);
        let preview_stroke = Stroke::new(1.6_f32, HAINBUCH_RED);

        match state.tool {
            SketchTool::Line | SketchTool::Centerline => {
                if let Some(&(p0, _)) = state.draft_pts.last() {
                    let a = to_scr(p0[0], p0[1]);
                    if state.tool == SketchTool::Centerline {
                        draw_dash_dot_line(&painter, a, sp, preview_stroke, 12.0, 4.0, 2.5);
                    } else {
                        painter.line_segment([a, sp], preview_stroke);
                    }
                    let len = (sn.x - p0[0]).hypot(sn.y - p0[1]);
                    let ang = (sn.y - p0[1]).atan2(sn.x - p0[0]).to_degrees();
                    painter.text(
                        sp + Vec2::new(12.0, -12.0),
                        egui::Align2::LEFT_BOTTOM,
                        format!("L={}  {ang:.1}°", active_unit.format_length(len)),
                        FontId::proportional(11.0),
                        HAINBUCH_RED,
                    );
                }
            }
            SketchTool::Rectangle2Pt => {
                if let Some(&(p0, _)) = state.draft_pts.first() {
                    let a = to_scr(p0[0], p0[1]);
                    let r = Rect::from_two_pos(a, sp);
                    painter.rect_stroke(r, 0.0, preview_stroke, egui::StrokeKind::Middle);
                    let w = (sn.x - p0[0]).abs();
                    let h = (sn.y - p0[1]).abs();
                    painter.text(
                        sp + Vec2::new(10.0, -10.0),
                        egui::Align2::LEFT_BOTTOM,
                        format!(
                            "{} × {}",
                            active_unit.format_length(w),
                            active_unit.format_length(h)
                        ),
                        FontId::proportional(11.0),
                        HAINBUCH_RED,
                    );
                }
            }
            SketchTool::CircleCenterRadius => {
                if let Some(&(c0, _)) = state.draft_pts.first() {
                    let c = to_scr(c0[0], c0[1]);
                    let rad = (sn.x - c0[0]).hypot(sn.y - c0[1]);
                    painter.circle_stroke(c, rad as f32 * z, preview_stroke);
                    painter.line_segment([c, sp], Stroke::new(1.0_f32, CAD_MUTED));
                    painter.text(
                        sp + Vec2::new(10.0, -10.0),
                        egui::Align2::LEFT_BOTTOM,
                        format!(
                            "Ø {} (R {})",
                            active_unit.format_length(rad * 2.0),
                            active_unit.format_length(rad)
                        ),
                        FontId::proportional(11.0),
                        HAINBUCH_RED,
                    );
                }
            }
            SketchTool::Arc3Pt => {
                if state.draft_pts.len() == 1 {
                    let a = to_scr(state.draft_pts[0].0[0], state.draft_pts[0].0[1]);
                    draw_dashed_line(&painter, a, sp, preview_stroke, 5.0, 4.0);
                } else if state.draft_pts.len() == 2 {
                    let p1 = to_scr(state.draft_pts[0].0[0], state.draft_pts[0].0[1]);
                    let p2 = to_scr(state.draft_pts[1].0[0], state.draft_pts[1].0[1]);
                    painter.line_segment([p1, sp], preview_stroke);
                    painter.line_segment([sp, p2], preview_stroke);
                }
            }
            SketchTool::Ellipse => {
                if state.draft_pts.len() == 1 {
                    let c = state.draft_pts[0].0;
                    let dx = sn.x - c[0];
                    let dy = sn.y - c[1];
                    let rx = dx.hypot(dy);
                    let rot = dy.atan2(dx);
                    let cs = to_scr(c[0], c[1]);
                    draw_dashed_line(&painter, cs, sp, preview_stroke, 5.0, 3.0);
                    if rx > 0.25 {
                        let ry = (rx * 0.55).max(0.5);
                        let epts: Vec<Pos2> = sample_ellipse_points(c[0], c[1], rx, ry, rot, 48)
                            .into_iter()
                            .map(|p| to_scr(p[0], p[1]))
                            .collect();
                        if epts.len() >= 3 {
                            painter.add(egui::Shape::closed_line(
                                epts,
                                Stroke::new(
                                    1.1_f32,
                                    Color32::from_rgba_unmultiplied(209, 18, 26, 130),
                                ),
                            ));
                        }
                        painter.text(
                            sp + Vec2::new(10.0, -10.0),
                            egui::Align2::LEFT_BOTTOM,
                            format!(
                                "a={}  {:.1}°",
                                active_unit.format_length(rx),
                                rot.to_degrees()
                            ),
                            FontId::proportional(11.0),
                            HAINBUCH_RED,
                        );
                    }
                } else if state.draft_pts.len() >= 2 {
                    let c = state.draft_pts[0].0;
                    let maj = state.draft_pts[1].0;
                    let dx = maj[0] - c[0];
                    let dy = maj[1] - c[1];
                    let rx = dx.hypot(dy);
                    let rot = dy.atan2(dx);
                    let perp = ((sn.x - c[0]) * (-rot.sin()) + (sn.y - c[1]) * rot.cos()).abs();
                    let ry = if perp > 0.25 {
                        perp
                    } else {
                        (sn.x - c[0]).hypot(sn.y - c[1])
                    };
                    let cs = to_scr(c[0], c[1]);
                    let ms = to_scr(maj[0], maj[1]);
                    draw_dashed_line(&painter, cs, ms, Stroke::new(1.0_f32, CAD_MUTED), 4.0, 3.0);
                    draw_dashed_line(&painter, cs, sp, Stroke::new(1.0_f32, CAD_MUTED), 4.0, 3.0);
                    if rx > 0.25 && ry > 0.25 {
                        let epts: Vec<Pos2> = sample_ellipse_points(c[0], c[1], rx, ry, rot, 64)
                            .into_iter()
                            .map(|p| to_scr(p[0], p[1]))
                            .collect();
                        if epts.len() >= 3 {
                            painter.add(egui::Shape::closed_line(epts, preview_stroke));
                        }
                        painter.text(
                            sp + Vec2::new(10.0, -10.0),
                            egui::Align2::LEFT_BOTTOM,
                            format!(
                                "a={}  b={}",
                                active_unit.format_length(rx),
                                active_unit.format_length(ry)
                            ),
                            FontId::proportional(11.0),
                            HAINBUCH_RED,
                        );
                    }
                }
            }
            SketchTool::Spline => {
                if !state.draft_pts.is_empty() {
                    let first = state.draft_pts[0].0;
                    let can_close = state.draft_pts.len() >= 3
                        && (sn.x - first[0]).hypot(sn.y - first[1]) <= hit_tol_mm;
                    let mut preview_ctrl: Vec<[f64; 2]> =
                        state.draft_pts.iter().map(|(xy, _)| *xy).collect();
                    if !can_close {
                        preview_ctrl.push([sn.x, sn.y]);
                    }
                    // Faint dashed control polygon
                    let ctrl_scr: Vec<Pos2> =
                        preview_ctrl.iter().map(|p| to_scr(p[0], p[1])).collect();
                    let poly_stroke =
                        Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(120, 130, 146, 170));
                    for seg in ctrl_scr.windows(2) {
                        draw_dashed_line(&painter, seg[0], seg[1], poly_stroke, 4.0, 3.0);
                    }
                    if can_close && ctrl_scr.len() >= 3 {
                        if let Some(&last_scr) = ctrl_scr.last() {
                            draw_dashed_line(
                                &painter,
                                last_scr,
                                ctrl_scr[0],
                                poly_stroke,
                                4.0,
                                3.0,
                            );
                        }
                    }
                    // Smooth evaluated spline preview
                    let sampled = evaluate_spline_2d(&preview_ctrl, can_close, 12);
                    if sampled.len() >= 2 {
                        let curve_scr: Vec<Pos2> =
                            sampled.iter().map(|p| to_scr(p[0], p[1])).collect();
                        if can_close && curve_scr.len() >= 3 {
                            painter.add(egui::Shape::closed_line(
                                curve_scr,
                                Stroke::new(1.8_f32, CAD_GREEN),
                            ));
                        } else {
                            painter.add(egui::Shape::line(curve_scr, preview_stroke));
                        }
                    }
                    for &(xy, _) in &state.draft_pts {
                        painter.circle_filled(to_scr(xy[0], xy[1]), 3.5_f32, HAINBUCH_RED);
                    }
                    if can_close {
                        let fp = to_scr(first[0], first[1]);
                        painter.circle_stroke(fp, 7.5_f32, Stroke::new(2.0_f32, CAD_GREEN));
                        draw_rel_badge(
                            &painter,
                            fp + Vec2::new(28.0, -14.0),
                            "Schliessen",
                            CAD_GREEN,
                        );
                    } else {
                        painter.text(
                            sp + Vec2::new(10.0, -10.0),
                            egui::Align2::LEFT_BOTTOM,
                            format!(
                                "B-Spline ({} Pkt.) | Rechtsklick/Enter: Beenden",
                                state.draft_pts.len() + 1
                            ),
                            FontId::proportional(11.0),
                            HAINBUCH_RED,
                        );
                    }
                }
            }
            SketchTool::Slot => {
                if let Some(&(p0, _)) = state.draft_pts.first() {
                    let a = to_scr(p0[0], p0[1]);
                    draw_dash_dot_line(
                        &painter,
                        a,
                        sp,
                        Stroke::new(1.1_f32, CAD_MUTED),
                        10.0,
                        4.0,
                        2.5,
                    );
                    let stadium_mm = sample_slot_stadium_points(p0[0], p0[1], sn.x, sn.y, 10.0, 18);
                    if stadium_mm.len() >= 3 {
                        let scr_pts: Vec<Pos2> =
                            stadium_mm.iter().map(|p| to_scr(p[0], p[1])).collect();
                        painter.add(egui::Shape::closed_line(scr_pts, preview_stroke));
                    }
                    let axis_len = (sn.x - p0[0]).hypot(sn.y - p0[1]);
                    painter.text(
                        sp + Vec2::new(10.0, -10.0),
                        egui::Align2::LEFT_BOTTOM,
                        format!(
                            "L={}  B={}",
                            active_unit.format_length(axis_len),
                            active_unit.format_length(10.0)
                        ),
                        FontId::proportional(11.0),
                        HAINBUCH_RED,
                    );
                }
            }
            SketchTool::Polygon => {
                if let Some(&(c0, _)) = state.draft_pts.first() {
                    let dx = sn.x - c0[0];
                    let dy = sn.y - c0[1];
                    let rad = dx.hypot(dy);
                    let sides = state.poly_sides.clamp(3, 24);
                    let base_angle = dy.atan2(dx);
                    let mut pts = Vec::with_capacity(sides);
                    for i in 0..sides {
                        let ang = base_angle + (i as f64) * std::f64::consts::TAU / (sides as f64);
                        pts.push(to_scr(c0[0] + rad * ang.cos(), c0[1] + rad * ang.sin()));
                    }
                    painter.add(egui::Shape::closed_line(pts, preview_stroke));
                    painter
                        .line_segment([to_scr(c0[0], c0[1]), sp], Stroke::new(1.0_f32, CAD_MUTED));
                    painter.text(
                        sp + Vec2::new(10.0, -10.0),
                        egui::Align2::LEFT_BOTTOM,
                        format!("R={} ({sides}-Eck)", active_unit.format_length(rad)),
                        FontId::proportional(11.0),
                        HAINBUCH_RED,
                    );
                }
            }
            SketchTool::Point => {
                painter.circle_filled(sp, 3.5_f32, HAINBUCH_RED);
                painter.line_segment(
                    [sp - Vec2::new(6.0, 0.0), sp + Vec2::new(6.0, 0.0)],
                    preview_stroke,
                );
                painter.line_segment(
                    [sp - Vec2::new(0.0, 6.0), sp + Vec2::new(0.0, 6.0)],
                    preview_stroke,
                );
            }
            _ => {}
        }

        // Snap indicator badge
        match sn.kind {
            SnapKind::Origin => {
                painter.circle_stroke(sp, 6.5_f32, Stroke::new(1.8_f32, HAINBUCH_RED));
                draw_rel_badge(&painter, sp + Vec2::new(14.0, 12.0), "0,0", HAINBUCH_RED);
            }
            SnapKind::Point => {
                painter.circle_stroke(sp, 6.0_f32, Stroke::new(1.8_f32, CAD_AMBER));
            }
            SnapKind::Midpoint => {
                painter.rect_stroke(
                    Rect::from_center_size(sp, Vec2::splat(9.0)),
                    0.0_f32,
                    Stroke::new(1.6_f32, CAD_BLUE),
                    egui::StrokeKind::Middle,
                );
            }
            SnapKind::HorizontalInfer => {
                draw_rel_badge(&painter, sp + Vec2::new(14.0, 12.0), "H", CAD_AMBER);
            }
            SnapKind::VerticalInfer => {
                draw_rel_badge(&painter, sp + Vec2::new(14.0, 12.0), "V", CAD_AMBER);
            }
            SnapKind::Grid => {
                painter.circle_filled(sp, 2.5, CAD_MUTED);
            }
            SnapKind::None => {}
        }

        // Live cursor coordinates HUD (bottom-left of sketch canvas)
        painter.text(
            rect.left_bottom() + Vec2::new(10.0, -8.0),
            egui::Align2::LEFT_BOTTOM,
            format!(
                "X: {}   Y: {}  |  Werkzeug: {}  |  Rechtsklick/Esc: Kette beenden",
                active_unit.format_length(sn.x),
                active_unit.format_length(sn.y),
                state.tool.label_de()
            ),
            FontId::proportional(11.0),
            CAD_NAVY,
        );
    }

    changed
}

fn record_sketch_mutation(
    state: &mut SketchEditorState,
    sk: &mut Sketch2D,
    f: impl FnOnce(&mut Sketch2D) -> bool,
) -> bool {
    let before = sk.clone();
    if f(sk) {
        state.push_undo_snapshot(before);
        let _ = state.cached_or_solve(sk);
        true
    } else {
        false
    }
}

/// Resolves `(line_id, circle_or_arc_id)` in either selection order `(Line, Circle/Arc)` or `(Circle/Arc, Line)`.
pub fn resolve_tangent_line_circle_pair(
    sk: &Sketch2D,
    sel: &[EntityId],
) -> Option<(EntityId, EntityId)> {
    if sel.len() < 2 {
        return None;
    }
    let e0 = sk.entities.iter().find(|e| e.id() == sel[0])?;
    let e1 = sk.entities.iter().find(|e| e.id() == sel[1])?;
    let is_line = |e: &SketchEntity| matches!(e, SketchEntity::Line { .. });
    let is_circular =
        |e: &SketchEntity| matches!(e, SketchEntity::Circle { .. } | SketchEntity::Arc { .. });
    if is_line(e0) && is_circular(e1) {
        Some((sel[0], sel[1]))
    } else if is_circular(e0) && is_line(e1) {
        Some((sel[1], sel[0]))
    } else {
        None
    }
}

/// Samples a true closed Stadium / Obround slot contour (two outer 180-deg semicircular end arcs
/// connected by two parallel straight tangent side walls) in sketch mm coordinates.
pub fn sample_slot_stadium_points(
    x1: f64,
    y1: f64,
    x2: f64,
    y2: f64,
    width_mm: f64,
    arc_segs: usize,
) -> Vec<[f64; 2]> {
    let r = (width_mm * 0.5).abs();
    if r < 1e-9 {
        return vec![[x1, y1], [x2, y2]];
    }
    let segs = arc_segs.max(6);
    let dx = x2 - x1;
    let dy = y2 - y1;
    let len = dx.hypot(dy);
    let theta = if len > 1e-9 { dy.atan2(dx) } else { 0.0 };
    let half_pi = std::f64::consts::FRAC_PI_2;

    let mut pts = Vec::with_capacity((segs + 1) * 2);
    // Outer 180-deg semicircle around (x2, y2) from (theta - 90 deg) through theta to (theta + 90 deg)
    for i in 0..=segs {
        let t = i as f64 / segs as f64;
        let ang = (theta - half_pi) + std::f64::consts::PI * t;
        pts.push([x2 + r * ang.cos(), y2 + r * ang.sin()]);
    }
    // Straight tangent wall connects last point at (x2, y2) + r*n directly to first point below at (x1, y1) + r*n.
    // Outer 180-deg semicircle around (x1, y1) from (theta + 90 deg) through (theta + 180 deg) to (theta + 270 deg)
    for i in 0..=segs {
        let t = i as f64 / segs as f64;
        let ang = (theta + half_pi) + std::f64::consts::PI * t;
        pts.push([x1 + r * ang.cos(), y1 + r * ang.sin()]);
    }
    // Closing the polyline connects last point at (x1, y1) - r*n directly back to pts[0] at (x2, y2) - r*n.
    pts
}

fn resolve_point_pair(sk: &Sketch2D, sel: &[EntityId]) -> Option<(EntityId, EntityId)> {
    if sel.len() == 1 {
        return sk.line_endpoints(sel[0]);
    }
    if sel.len() >= 2 {
        return Some((sel[0], sel[1]));
    }
    None
}

fn draw_rel_badge(painter: &egui::Painter, center: Pos2, txt: &str, col: Color32) {
    let w = ((txt.len() as f32) * 6.5 + 8.0).max(18.0);
    let r = Rect::from_center_size(center, Vec2::new(w, 13.5));
    painter.rect_filled(r, 2.0, Color32::from_rgba_unmultiplied(255, 255, 255, 235));
    painter.rect_stroke(
        r,
        2.0_f32,
        Stroke::new(1.0_f32, col),
        egui::StrokeKind::Inside,
    );
    painter.text(
        center,
        egui::Align2::CENTER_CENTER,
        txt,
        FontId::proportional(9.5),
        col,
    );
}

fn draw_dashed_line(
    painter: &egui::Painter,
    a: Pos2,
    b: Pos2,
    stroke: Stroke,
    dash: f32,
    gap: f32,
) {
    let d = b - a;
    let len = d.length();
    if len < 1e-3 {
        return;
    }
    let dir = d / len;
    let mut t = 0.0_f32;
    while t < len {
        let t_end = (t + dash).min(len);
        painter.line_segment([a + dir * t, a + dir * t_end], stroke);
        t += dash + gap;
    }
}

/// Renders a crisp DIN ISO 128 centerline dash-dot pattern (long dash, gap, short dot, gap)
/// for Hilfslinien / construction geometry.
fn draw_dash_dot_line(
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
    let dash = dash.max(2.0);
    let gap = gap.max(1.5);
    let dot = dot.max(1.5);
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

/// Renders an open or closed polyline with a continuous dash-dot centerline pattern.
fn draw_dash_dot_polyline(
    painter: &egui::Painter,
    pts: &[Pos2],
    stroke: Stroke,
    dash: f32,
    gap: f32,
    dot: f32,
) {
    if pts.len() < 2 {
        return;
    }
    let dash = dash.max(2.0);
    let gap = gap.max(1.5);
    let dot = dot.max(1.5);
    let cycle = dash + gap + dot + gap;
    let mut phase = 0.0_f32;

    for seg in pts.windows(2) {
        let a = seg[0];
        let b = seg[1];
        let d = b - a;
        let seg_len = d.length();
        if seg_len < 1e-3 {
            continue;
        }
        let dir = d / seg_len;
        let mut cursor = 0.0_f32;
        while cursor < seg_len {
            let p_mod = phase % cycle;
            let (is_ink, rem_in_part) = if p_mod < dash {
                (true, dash - p_mod)
            } else if p_mod < dash + gap {
                (false, dash + gap - p_mod)
            } else if p_mod < dash + gap + dot {
                (true, dash + gap + dot - p_mod)
            } else {
                (false, cycle - p_mod)
            };
            let step = rem_in_part.min(seg_len - cursor).max(1e-3);
            if is_ink {
                painter.line_segment([a + dir * cursor, a + dir * (cursor + step)], stroke);
            }
            cursor += step;
            phase += step;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hainbuch_core::{BasePlane, PlaneRef};

    #[test]
    fn convert_entities_projects_box_top_face_into_closed_sketch_loop() {
        let bx = BrepSolid::make_box([40.0, 20.0, 30.0], [0.0, 0.0, 0.0]).expect("box");
        let mesh = bx.tessellate(0.25, 0.25);
        let top_face = mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] > 0.9)
            .expect("top planar face");
        let frame = bx.planar_face_frame(top_face.id).expect("planar frame");

        let mut sk = Sketch2D::new();
        let added = convert_entities_into_sketch(&mut sk, &bx, frame, Some(top_face.id), &[]);
        assert_eq!(added, 4, "projected box top face should produce 4 lines");
        let profiles = sk.extract_profiles();
        assert_eq!(
            profiles.len(),
            1,
            "converted 3D face boundary must immediately form 1 closed loop"
        );
    }

    #[test]
    fn headless_sketch_canvas_renders_icon_toolbar_and_dash_dot_hilfslinie() {
        let mut doc = PartDocument::empty("SketchTest");
        let mut sk = Sketch2D::new();
        let p0 = sk.add_point(0.0, 0.0, true);
        let p1 = sk.add_point(40.0, 0.0, false);
        let _const_line = sk.add_line(p0, p1, true);
        let _const_circle = sk.add_circle(10.0, 10.0, 8.0, true);
        let _solid_rect = sk.add_rectangle(-10.0, -10.0, 14.0, 10.0, false);
        let _solid_ellipse = sk.add_ellipse(15.0, -5.0, 12.0, 6.0, 0.3, false).unwrap();
        let _const_ellipse = sk.add_ellipse(-15.0, 15.0, 8.0, 4.0, 0.0, true).unwrap();
        let spl_id = sk
            .add_spline(
                &[[0.0, 0.0], [10.0, 12.0], [22.0, 4.0], [12.0, -8.0]],
                true,
                false,
            )
            .unwrap();
        let fid = doc.push_feature(
            "Skizze 1",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );

        let mut state = SketchEditorState {
            tool: SketchTool::Spline,
            selected_entities: vec![spl_id],
            draft_pts: vec![([0.0, 0.0], None), ([10.0, 5.0], None), ([20.0, 0.0], None)],
            ..Default::default()
        };
        let mesh = RenderMesh::default();
        let ctx = egui::Context::default();
        let _ = ctx.run(egui::RawInput::default(), |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                let _ = ui_sketch_canvas(
                    &mut state,
                    ui,
                    &mut doc,
                    Some(fid),
                    None,
                    &[],
                    &mesh,
                    &[],
                    &[],
                );
            });
        });
    }

    #[test]
    fn slot_stadium_contour_and_order_independent_tangent_pair_work() {
        // 1. Slot Stadium/Obround contour: horizontal slot from (0,0) to (40,0) with width=20 (R=10)
        // Rendered via `Shape::closed_line`, so `pts[0] = (40, -10)` and `pts.last() = (0, -10)` form the bottom tangent wall!
        let pts = sample_slot_stadium_points(0.0, 0.0, 40.0, 0.0, 20.0, 16);
        assert_eq!(pts.len(), 34);
        assert!((pts[0][0] - 40.0).abs() < 1e-6 && (pts[0][1] + 10.0).abs() < 1e-6);
        assert!(
            (pts.last().unwrap()[0] - 0.0).abs() < 1e-6
                && (pts.last().unwrap()[1] + 10.0).abs() < 1e-6
        );
        // Leftmost point (-10, 0) and rightmost point (50, 0) must appear on the outer caps
        assert!(pts
            .iter()
            .any(|p| (p[0] + 10.0).abs() < 1e-4 && p[1].abs() < 1e-4));
        assert!(pts
            .iter()
            .any(|p| (p[0] - 50.0).abs() < 1e-4 && p[1].abs() < 1e-4));
        // Interior centerline points (10, 0) and (30, 0) from disconnected inner half-circles MUST NOT exist!
        assert!(
            !pts.iter()
                .any(|p| (p[0] - 10.0).abs() < 0.5 && p[1].abs() < 0.5),
            "stadium slot must not draw interior circle half at x = x1 + r"
        );
        assert!(
            !pts.iter()
                .any(|p| (p[0] - 30.0).abs() < 0.5 && p[1].abs() < 0.5),
            "stadium slot must not draw interior circle half at x = x2 - r"
        );

        // 2. Order-independent Tangential constraint pair resolution
        let mut sk = Sketch2D::new();
        let p0 = sk.add_point(0.0, 10.0, false);
        let p1 = sk.add_point(30.0, 10.0, false);
        let line_id = sk.add_line(p0, p1, false);
        let circ_id = sk.add_circle(15.0, 0.0, 10.0, false);
        let arc_id = sk
            .add_arc_3pt(0.0, 0.0, 5.0, 5.0, 10.0, 0.0, false)
            .unwrap();

        assert_eq!(
            resolve_tangent_line_circle_pair(&sk, &[line_id, circ_id]),
            Some((line_id, circ_id))
        );
        assert_eq!(
            resolve_tangent_line_circle_pair(&sk, &[circ_id, line_id]),
            Some((line_id, circ_id)),
            "(Circle, Line) selection order must resolve identically to (Line, Circle)"
        );
        assert_eq!(
            resolve_tangent_line_circle_pair(&sk, &[arc_id, line_id]),
            Some((line_id, arc_id)),
            "(Arc, Line) selection order must resolve identically to (Line, Arc)"
        );
        assert_eq!(
            resolve_tangent_line_circle_pair(&sk, &[circ_id, arc_id]),
            None
        );
    }

    fn build_bench_sketch(target_entities: usize) -> (Sketch2D, EntityId) {
        let mut sk = Sketch2D::new();
        // 7 entities: draggable 1-DOF articulated mechanism
        let p0 = sk.add_point(0.0, 0.0, true);
        let p1 = sk.add_point(40.0, 0.0, false);
        let p2 = sk.add_point(40.0, 20.0, false);
        let p3 = sk.add_point(75.0, 20.0, false);
        let _l0 = sk.add_line(p0, p1, false);
        let _l1 = sk.add_line(p1, p2, false);
        let _l2 = sk.add_line(p2, p3, false);
        sk.add_constraint(SketchConstraint::Horizontal {
            id: 0,
            a: p0,
            b: p1,
        });
        sk.add_constraint(SketchConstraint::Distance {
            id: 0,
            a: p0,
            b: p1,
            value: 40.0,
        });
        sk.add_constraint(SketchConstraint::Vertical {
            id: 0,
            a: p1,
            b: p2,
        });
        sk.add_constraint(SketchConstraint::Distance {
            id: 0,
            a: p1,
            b: p2,
            value: 20.0,
        });
        sk.add_constraint(SketchConstraint::Distance {
            id: 0,
            a: p2,
            b: p3,
            value: 35.0,
        });

        let add_chain = |sk: &mut Sketch2D, y_off: f64, segs: usize| {
            let mut prev = sk.add_point(-100.0, y_off, true);
            for s in 1..=segs {
                let cur = sk.add_point(-100.0 + (s as f64) * 5.0, y_off, false);
                sk.add_line(prev, cur, false);
                sk.add_constraint(SketchConstraint::Horizontal {
                    id: 0,
                    a: prev,
                    b: cur,
                });
                sk.add_constraint(SketchConstraint::Distance {
                    id: 0,
                    a: prev,
                    b: cur,
                    value: 5.0,
                });
                prev = cur;
            }
        };

        if target_entities >= 500 {
            for c in 0..3 {
                add_chain(&mut sk, -60.0 - (c as f64) * 8.0, 50);
            }
            for c in 0..20 {
                add_chain(&mut sk, 40.0 + (c as f64) * 6.0, 10);
            }
        } else {
            for c in 0..3 {
                add_chain(&mut sk, -40.0 - (c as f64) * 8.0, 10);
            }
        }

        let mut circ_idx = 0usize;
        while sk.entities.len() + 2 <= target_entities {
            let cx = -80.0 + ((circ_idx % 20) as f64) * 12.0;
            let cy = -100.0 - ((circ_idx / 20) as f64) * 12.0;
            let cid = sk.add_circle(cx, cy, 4.0, false);
            if let Some(SketchEntity::Circle { center, .. }) =
                sk.entities.iter().find(|e| e.id() == cid).cloned()
            {
                sk.set_point_fixed(center, true);
            }
            sk.add_constraint(SketchConstraint::Radius {
                id: 0,
                circle: cid,
                value: 4.0,
            });
            circ_idx += 1;
        }
        while sk.entities.len() < target_entities {
            sk.add_point(-150.0, 0.0, true);
        }
        assert_eq!(sk.entities.len(), target_entities);
        let rep = sk.solve();
        assert_eq!(rep.status, SolveStatus::UnderDefined);
        assert_eq!(rep.degrees_of_freedom, 1);
        (sk, p3)
    }

    fn percentile_ms(samples: &[f64], p: f64) -> f64 {
        let mut s = samples.to_vec();
        s.sort_by(|a, b| a.total_cmp(b));
        let idx = ((s.len() as f64 - 1.0) * p)
            .round()
            .clamp(0.0, (s.len() - 1) as f64) as usize;
        s[idx]
    }

    #[test]
    fn cycle14_perf_idle_zero_solve_and_drag_100_1000_entities() {
        use std::time::Instant;

        for &n_ent in &[100usize, 1000usize] {
            let (sk_bench, drag_pt) = build_bench_sketch(n_ent);
            let n_constraints = sk_bench.constraints.len();
            let mut doc = PartDocument::empty("Bench");
            let fid = doc.push_feature(
                "BenchSketch",
                FeatureKind::Sketch {
                    plane: PlaneRef::new(BasePlane::Top, 0.0),
                    plane_feature_id: None,
                    sketch: sk_bench,
                },
            );
            let mut state = SketchEditorState {
                tool: SketchTool::SelectDrag,
                ..Default::default()
            };
            let mesh = RenderMesh::default();
            let ctx = egui::Context::default();
            let screen = egui::Rect::from_min_size(Pos2::ZERO, Vec2::new(1280.0, 800.0));

            // Warmup 5 frames (frame 1 populates cache with 1 solve; frames 2..5 hit cache with 0 solves)
            for _ in 0..5 {
                let raw = egui::RawInput {
                    screen_rect: Some(screen),
                    ..Default::default()
                };
                let _ = ctx.run(raw, |ctx| {
                    egui::CentralPanel::default().show(ctx, |ui| {
                        let _ = ui_sketch_canvas(
                            &mut state,
                            ui,
                            &mut doc,
                            Some(fid),
                            None,
                            &[],
                            &mesh,
                            &[],
                            &[],
                        );
                    });
                });
            }
            assert_eq!(state.solve_calls_total(), 1, "only 1 warmup solve expected");

            // 120 idle frames -> MUST perform ZERO solves!
            let solves_before_idle = state.solve_calls_total();
            let hits_before_idle = state.cache_hits_total();
            let mut idle_ms = Vec::with_capacity(120);
            for _ in 0..120 {
                let raw = egui::RawInput {
                    screen_rect: Some(screen),
                    ..Default::default()
                };
                let t0 = Instant::now();
                let _ = ctx.run(raw, |ctx| {
                    egui::CentralPanel::default().show(ctx, |ui| {
                        let _ = ui_sketch_canvas(
                            &mut state,
                            ui,
                            &mut doc,
                            Some(fid),
                            None,
                            &[],
                            &mesh,
                            &[],
                            &[],
                        );
                    });
                });
                idle_ms.push(t0.elapsed().as_secs_f64() * 1000.0);
                assert_eq!(
                    state.last_frame_solve_calls(),
                    0,
                    "idle frame must execute 0 sk.solve() calls"
                );
            }
            let idle_solves = state.solve_calls_total() - solves_before_idle;
            let idle_hits = state.cache_hits_total() - hits_before_idle;
            assert_eq!(idle_solves, 0, "120 idle frames must run 0 solves");
            assert!(
                idle_hits >= 120,
                "cache hits must cover all 120 idle frames"
            );

            // 30 interactive drag frames -> MUST perform EXACTLY 1 solve per frame (30 total)!
            let solves_before_drag = state.solve_calls_total();
            let mut drag_ms = Vec::with_capacity(30);
            for step in 0..30 {
                let angle = (step as f64 + 1.0) * 0.05;
                if let Some(node) = doc.feature_mut(fid) {
                    if let FeatureKind::Sketch { sketch, .. } = &mut node.kind {
                        let nx = 40.0 + 35.0 * angle.cos();
                        let ny = 20.0 + 35.0 * angle.sin();
                        sketch.set_point_coords(drag_pt, nx, ny);
                    }
                }
                let raw = egui::RawInput {
                    screen_rect: Some(screen),
                    ..Default::default()
                };
                let t0 = Instant::now();
                let _ = ctx.run(raw, |ctx| {
                    egui::CentralPanel::default().show(ctx, |ui| {
                        let _ = ui_sketch_canvas(
                            &mut state,
                            ui,
                            &mut doc,
                            Some(fid),
                            None,
                            &[],
                            &mesh,
                            &[],
                            &[],
                        );
                    });
                });
                drag_ms.push(t0.elapsed().as_secs_f64() * 1000.0);
                assert_eq!(
                    state.last_frame_solve_calls(),
                    1,
                    "mutated drag frame must execute exactly 1 sk.solve() call"
                );
            }
            let drag_solves = state.solve_calls_total() - solves_before_drag;
            assert_eq!(
                drag_solves, 30,
                "30 drag frames must execute exactly 30 solves"
            );

            println!(
                "CYCLE14_AFTER entities={n_ent} constraints={n_constraints} | idle120 p50={:.3}ms p95={:.3}ms ({idle_solves} solves / 120 frames = 0/frame) | drag30 p50={:.3}ms p95={:.3}ms ({drag_solves} solves / 30 frames = 1/frame)",
                percentile_ms(&idle_ms, 0.50),
                percentile_ms(&idle_ms, 0.95),
                percentile_ms(&drag_ms, 0.50),
                percentile_ms(&drag_ms, 0.95),
            );
        }
    }

    fn collect_painted_texts(out: &egui::FullOutput) -> Vec<(String, Rect)> {
        fn walk(s: &egui::Shape, acc: &mut Vec<(String, Rect)>) {
            match s {
                egui::Shape::Text(t) => {
                    acc.push((t.galley.text().to_string(), t.visual_bounding_rect()))
                }
                egui::Shape::Vec(v) => {
                    for c in v {
                        walk(c, acc);
                    }
                }
                _ => {}
            }
        }
        let mut acc = Vec::new();
        for c in &out.shapes {
            walk(&c.shape, &mut acc);
        }
        acc
    }

    fn run_sketch_frame(
        ctx: &egui::Context,
        raw: egui::RawInput,
        state: &mut SketchEditorState,
        doc: &mut PartDocument,
        fid: FeatureId,
        mesh: &RenderMesh,
    ) -> (bool, egui::FullOutput) {
        let mut changed = false;
        let out = ctx.run(raw, |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                changed = ui_sketch_canvas(state, ui, doc, Some(fid), None, &[], mesh, &[], &[]);
            });
        });
        (changed, out)
    }

    fn screen_raw(screen: Rect) -> egui::RawInput {
        egui::RawInput {
            screen_rect: Some(screen),
            ..Default::default()
        }
    }

    fn click_raw(screen: Rect, pos: Pos2) -> egui::RawInput {
        let mut raw = screen_raw(screen);
        raw.events.push(egui::Event::PointerMoved(pos));
        raw.events.push(egui::Event::PointerButton {
            pos,
            button: egui::PointerButton::Primary,
            pressed: true,
            modifiers: egui::Modifiers::NONE,
        });
        raw.events.push(egui::Event::PointerButton {
            pos,
            button: egui::PointerButton::Primary,
            pressed: false,
            modifiers: egui::Modifiers::NONE,
        });
        raw
    }

    fn key_raw(screen: Rect, key: egui::Key) -> egui::RawInput {
        let mut raw = screen_raw(screen);
        raw.events.push(egui::Event::Key {
            key,
            physical_key: None,
            pressed: true,
            repeat: false,
            modifiers: egui::Modifiers::NONE,
        });
        raw
    }

    fn rect_width_from_doc(doc: &PartDocument, fid: FeatureId) -> f64 {
        let node = doc.feature(fid).expect("sketch feature");
        let FeatureKind::Sketch { sketch, .. } = &node.kind else {
            panic!("expected sketch");
        };
        let p0 = sketch.point_coords(sketch.entities[0].id()).expect("p0");
        let p1 = sketch.point_coords(sketch.entities[1].id()).expect("p1");
        (p1[0] - p0[0]).hypot(p1[1] - p0[1])
    }

    #[test]
    fn cycle14_ui_multiframe_dim_text_edit_drag_escape_and_noop_single_undo() {
        crate::ui::i18n::set_active_unit_system(crate::ui::i18n::UnitSystem::Mm);
        crate::ui::i18n::set_active_language(crate::ui::i18n::UiLanguage::De);

        let mut doc = PartDocument::empty("TxRect");
        let mut sk = Sketch2D::new();
        let _ = sk.add_constrained_rect(0.0, 0.0, 40.0, 20.0);
        sk.solve();
        let fid = doc.push_feature(
            "Skizze 1",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        let mut state = SketchEditorState::default();
        let mesh = RenderMesh::default();
        let ctx = egui::Context::default();
        let screen = Rect::from_min_size(Pos2::ZERO, Vec2::new(1280.0, 800.0));

        // Frame 0: render to find D#5=40.000 mm chip
        let (_, out0) =
            run_sketch_frame(&ctx, screen_raw(screen), &mut state, &mut doc, fid, &mesh);
        let texts0 = collect_painted_texts(&out0);
        let chip_pos = texts0
            .iter()
            .find(|(t, _)| t.starts_with("D#5="))
            .expect("D#5= chip must be rendered")
            .1
            .center();

        // 1. Multi-frame typing 40 -> "5" -> "0" -> Enter = EXACTLY 1 Undo snapshot!
        let _ = run_sketch_frame(
            &ctx,
            click_raw(screen, chip_pos),
            &mut state,
            &mut doc,
            fid,
            &mesh,
        );
        assert!(state.active_dim_edit.is_some());
        // Focus frame (select-all)
        let _ = run_sketch_frame(&ctx, screen_raw(screen), &mut state, &mut doc, fid, &mesh);
        for ch in ["5", "0"] {
            let mut raw = screen_raw(screen);
            raw.events.push(egui::Event::Text(ch.to_string()));
            let _ = run_sketch_frame(&ctx, raw, &mut state, &mut doc, fid, &mesh);
            // Mid-typing: live sketch MUST stay untouched at 40 mm with 0 Undo entries!
            assert!((rect_width_from_doc(&doc, fid) - 40.0).abs() < 1e-9);
            assert_eq!(state.sketch_undo_stack.len(), 0);
        }
        let (committed, _) = run_sketch_frame(
            &ctx,
            key_raw(screen, egui::Key::Enter),
            &mut state,
            &mut doc,
            fid,
            &mesh,
        );
        assert!(committed);
        assert!((rect_width_from_doc(&doc, fid) - 50.0).abs() < 1e-9);
        assert_eq!(state.sketch_undo_stack.len(), 1, "1 text edit = 1 Undo");

        // Undo -> 40.0 mm, Redo -> 50.0 mm
        {
            let FeatureKind::Sketch { sketch, .. } = &mut doc.feature_mut(fid).unwrap().kind else {
                panic!("sketch");
            };
            assert!(state.undo(sketch));
        }
        assert!((rect_width_from_doc(&doc, fid) - 40.0).abs() < 1e-9);
        {
            let FeatureKind::Sketch { sketch, .. } = &mut doc.feature_mut(fid).unwrap().kind else {
                panic!("sketch");
            };
            assert!(state.redo(sketch));
        }
        assert!((rect_width_from_doc(&doc, fid) - 50.0).abs() < 1e-9);
        // Return to 40.0 mm for next checks
        {
            let FeatureKind::Sketch { sketch, .. } = &mut doc.feature_mut(fid).unwrap().kind else {
                panic!("sketch");
            };
            assert!(state.undo(sketch));
        }
        assert_eq!(state.sketch_undo_stack.len(), 0);

        // 2. Escape during typing -> 0 Undo, exact 40.0 mm preserved
        let (_, out_esc) =
            run_sketch_frame(&ctx, screen_raw(screen), &mut state, &mut doc, fid, &mesh);
        let pos_esc = collect_painted_texts(&out_esc)
            .iter()
            .find(|(t, _)| t.starts_with("D#5="))
            .unwrap()
            .1
            .center();
        let _ = run_sketch_frame(
            &ctx,
            click_raw(screen, pos_esc),
            &mut state,
            &mut doc,
            fid,
            &mesh,
        );
        let _ = run_sketch_frame(&ctx, screen_raw(screen), &mut state, &mut doc, fid, &mesh);
        let mut raw_99 = screen_raw(screen);
        raw_99.events.push(egui::Event::Text("99".into()));
        let _ = run_sketch_frame(&ctx, raw_99, &mut state, &mut doc, fid, &mesh);
        let _ = run_sketch_frame(
            &ctx,
            key_raw(screen, egui::Key::Escape),
            &mut state,
            &mut doc,
            fid,
            &mesh,
        );
        assert!(state.active_dim_edit.is_none());
        assert!((rect_width_from_doc(&doc, fid) - 40.0).abs() < 1e-9);
        assert_eq!(state.sketch_undo_stack.len(), 0, "Escape must push 0 Undo");

        // 3. No-op Enter & No-op Blur -> 0 Undo
        let _ = run_sketch_frame(&ctx, screen_raw(screen), &mut state, &mut doc, fid, &mesh);
        let (c1, _) = run_sketch_frame(
            &ctx,
            click_raw(screen, pos_esc),
            &mut state,
            &mut doc,
            fid,
            &mesh,
        );
        let opened_noop = state.active_dim_edit.is_some();
        let _ = run_sketch_frame(&ctx, screen_raw(screen), &mut state, &mut doc, fid, &mesh);
        let (c2, _) = run_sketch_frame(
            &ctx,
            key_raw(screen, egui::Key::Enter),
            &mut state,
            &mut doc,
            fid,
            &mesh,
        );
        assert!(opened_noop, "clicking D#5= should open text edit");
        assert_eq!(
            state.sketch_undo_stack.len(),
            0,
            "No-op Enter must push 0 Undo (c1={c1}, c2={c2}, w={}, fb={:?})",
            rect_width_from_doc(&doc, fid),
            state.last_feedback
        );

        let _ = run_sketch_frame(&ctx, screen_raw(screen), &mut state, &mut doc, fid, &mesh);
        let _ = run_sketch_frame(
            &ctx,
            click_raw(screen, pos_esc),
            &mut state,
            &mut doc,
            fid,
            &mesh,
        );
        let _ = run_sketch_frame(&ctx, screen_raw(screen), &mut state, &mut doc, fid, &mesh);
        // Click outside to blur
        let _ = run_sketch_frame(
            &ctx,
            click_raw(screen, Pos2::new(900.0, 500.0)),
            &mut state,
            &mut doc,
            fid,
            &mesh,
        );
        assert_eq!(
            state.sketch_undo_stack.len(),
            0,
            "No-op Blur must push 0 Undo"
        );

        // 4. Multi-frame drag on D#5= across 5 frames -> EXACTLY 1 coalesced Undo snapshot!
        let (_, out_drag) =
            run_sketch_frame(&ctx, screen_raw(screen), &mut state, &mut doc, fid, &mesh);
        let drag_start = collect_painted_texts(&out_drag)
            .iter()
            .find(|(t, _)| t.starts_with("D#5="))
            .unwrap()
            .1
            .center();
        let mut raw_down = screen_raw(screen);
        raw_down.events.push(egui::Event::PointerMoved(drag_start));
        raw_down.events.push(egui::Event::PointerButton {
            pos: drag_start,
            button: egui::PointerButton::Primary,
            pressed: true,
            modifiers: egui::Modifiers::NONE,
        });
        let _ = run_sketch_frame(&ctx, raw_down, &mut state, &mut doc, fid, &mesh);
        for step in 1..=5 {
            let mut raw_mv = screen_raw(screen);
            raw_mv.events.push(egui::Event::PointerMoved(
                drag_start + Vec2::new(step as f32 * 8.0, 0.0),
            ));
            let _ = run_sketch_frame(&ctx, raw_mv, &mut state, &mut doc, fid, &mesh);
            assert_eq!(
                state.sketch_undo_stack.len(),
                0,
                "mid-drag must NOT push Undo yet"
            );
        }
        let mut raw_up = screen_raw(screen);
        raw_up.events.push(egui::Event::PointerButton {
            pos: drag_start + Vec2::new(40.0, 0.0),
            button: egui::PointerButton::Primary,
            pressed: false,
            modifiers: egui::Modifiers::NONE,
        });
        let _ = run_sketch_frame(&ctx, raw_up, &mut state, &mut doc, fid, &mesh);
        assert!(rect_width_from_doc(&doc, fid) > 40.5);
        assert_eq!(
            state.sketch_undo_stack.len(),
            1,
            "5-frame dimension drag must coalesce into EXACTLY 1 Undo snapshot"
        );
    }

    #[test]
    fn cycle14_ui_real_text_input_precision_unit_roundtrip_and_invalid_rejections() {
        crate::ui::i18n::set_active_unit_system(crate::ui::i18n::UnitSystem::Mm);
        crate::ui::i18n::set_active_language(crate::ui::i18n::UiLanguage::De);

        let mut doc = PartDocument::empty("MicroUI");
        let mut sk = Sketch2D::new();
        let _ = sk.add_constrained_rect(0.0, 0.0, 40.0, 20.0);
        let circ = sk.add_circle(80.0, 10.0, 5.0, false);
        if let Some(SketchEntity::Circle { center, .. }) =
            sk.entities.iter().find(|e| e.id() == circ).cloned()
        {
            sk.set_point_fixed(center, true);
        }
        sk.add_constraint(SketchConstraint::Radius {
            id: 0,
            circle: circ,
            value: 5.0,
        });
        sk.solve();
        let fid = doc.push_feature(
            "MicroSkizze",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        let mut state = SketchEditorState::default();
        let mesh = RenderMesh::default();
        let ctx = egui::Context::default();
        let screen = Rect::from_min_size(Pos2::ZERO, Vec2::new(1280.0, 800.0));

        // Helper to click a dimension chip by prefix, type text, press Enter, and return output
        let type_into_chip = |ctx: &egui::Context,
                              state: &mut SketchEditorState,
                              doc: &mut PartDocument,
                              prefix: &str,
                              text: &str|
         -> (bool, egui::FullOutput) {
            let (_, out_find) = run_sketch_frame(ctx, screen_raw(screen), state, doc, fid, &mesh);
            let pos = collect_painted_texts(&out_find)
                .iter()
                .find(|(t, _)| t.starts_with(prefix))
                .unwrap_or_else(|| panic!("chip '{prefix}' not found"))
                .1
                .center();
            let _ = run_sketch_frame(ctx, click_raw(screen, pos), state, doc, fid, &mesh);
            let _ = run_sketch_frame(ctx, screen_raw(screen), state, doc, fid, &mesh);
            let mut raw_txt = screen_raw(screen);
            raw_txt.events.push(egui::Event::Text(text.to_string()));
            let _ = run_sketch_frame(ctx, raw_txt, state, doc, fid, &mesh);
            let (changed, _) = run_sketch_frame(
                ctx,
                key_raw(screen, egui::Key::Enter),
                state,
                doc,
                fid,
                &mesh,
            );
            // Settle frame to paint feedback banner
            let (_, out_post) = run_sketch_frame(ctx, screen_raw(screen), state, doc, fid, &mesh);
            (changed, out_post)
        };

        // 1. Real UI text entry of 0.02 mm width and 0.025 mm (+5 um = 0.005 mm step!)
        let (ok_002, _) = type_into_chip(&ctx, &mut state, &mut doc, "D#5=", "0.02");
        assert!(
            ok_002,
            "0.02 mm must be accepted without clamping to 0.1 mm"
        );
        assert!((rect_width_from_doc(&doc, fid) - 0.020).abs() < 1e-9);

        let (ok_0025, _) = type_into_chip(&ctx, &mut state, &mut doc, "D#5=", "0.025");
        assert!(ok_0025, "0.025 mm (+5 um step) must be accepted precisely");
        assert!((rect_width_from_doc(&doc, fid) - 0.025).abs() < 1e-9);

        // 2. Real UI text entry of Ø0.02 mm circle diameter (NOT clamped to 0.2 mm!)
        let (ok_dia, _) = type_into_chip(&ctx, &mut state, &mut doc, "Ø#7=", "0.02");
        assert!(
            ok_dia,
            "Ø0.02 mm must be accepted without clamping to 0.2 mm"
        );
        {
            let FeatureKind::Sketch { sketch, .. } = &doc.feature(fid).unwrap().kind else {
                panic!("sketch");
            };
            let r = sketch
                .entities
                .iter()
                .find_map(|e| match *e {
                    SketchEntity::Circle { id, radius, .. } if id == circ => Some(radius),
                    _ => None,
                })
                .unwrap();
            assert!((r - 0.01).abs() < 1e-9, "Ø0.02 mm must store r=0.01 mm");
        }

        // 3. Inch unit system round-trip via real UI text input ("1.5" in -> 38.1 mm)
        crate::ui::i18n::set_active_unit_system(crate::ui::i18n::UnitSystem::Inch);
        let (ok_in, _) = type_into_chip(&ctx, &mut state, &mut doc, "D#5=", "1.5");
        assert!(ok_in);
        assert!((rect_width_from_doc(&doc, fid) - 38.1).abs() < 1e-9);
        crate::ui::i18n::set_active_unit_system(crate::ui::i18n::UnitSystem::Mm);

        // 4. Reject NaN, Inf, -5, 0, 0.0001 (< 1 um), 2000000 (> 1 km) via real UI text input!
        let undo_before = state.sketch_undo_stack.len();
        for bad_txt in ["NaN", "Inf", "-5", "0", "0.0001", "2000000"] {
            let (changed, out_err) = type_into_chip(&ctx, &mut state, &mut doc, "D#5=", bad_txt);
            assert!(!changed, "invalid text '{bad_txt}' must be rejected");
            assert!((rect_width_from_doc(&doc, fid) - 38.1).abs() < 1e-9);
            assert_eq!(state.sketch_undo_stack.len(), undo_before);
            assert_eq!(
                state.last_feedback.as_ref().map(|f| f.kind),
                Some(SketchFeedbackKind::Error),
                "rejection of '{bad_txt}' must surface explicit Error feedback"
            );
            let painted = collect_painted_texts(&out_err);
            let fb_msg = &state.last_feedback.as_ref().unwrap().message;
            assert!(
                painted
                    .iter()
                    .any(|(t, _)| t.contains(&fb_msg[..fb_msg.len().min(18)])),
                "error feedback for '{bad_txt}' must be painted in UI"
            );
            // Dismiss edit with Escape before next bad input
            let _ = run_sketch_frame(
                &ctx,
                key_raw(screen, egui::Key::Escape),
                &mut state,
                &mut doc,
                fid,
                &mesh,
            );
        }
    }

    #[test]
    fn cycle14_ui_contradictory_vs_redundant_reference_and_loaded_invalid_sketch() {
        crate::ui::i18n::set_active_unit_system(crate::ui::i18n::UnitSystem::Mm);
        crate::ui::i18n::set_active_language(crate::ui::i18n::UiLanguage::De);

        let mut doc = PartDocument::empty("ConflictUI");
        let mut sk = Sketch2D::new();
        let _ = sk.add_constrained_rect(0.0, 0.0, 40.0, 20.0);
        sk.solve();
        let p0 = sk.entities[0].id();
        let p1 = sk.entities[1].id();
        let fid = doc.push_feature(
            "Skizze 1",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        let mut state = SketchEditorState::default();
        let mesh = RenderMesh::default();
        let ctx = egui::Context::default();
        let screen = Rect::from_min_size(Pos2::ZERO, Vec2::new(1280.0, 800.0));

        // 1. Contradictory 60 mm Smart Dimension via real UI TextEdit + Enter -> rejected, conflict IDs shown!
        state.dim_prompt = Some(crate::commands::sketch_cmd::SmartDimPrompt::new(
            "Laenge Linie #5 (mm)".into(),
            p0,
            Some(p1),
            false,
            40.0,
            3,
        ));
        let _ = run_sketch_frame(&ctx, screen_raw(screen), &mut state, &mut doc, fid, &mesh);
        let mut raw_60 = screen_raw(screen);
        raw_60.events.push(egui::Event::Text("60".into()));
        let _ = run_sketch_frame(&ctx, raw_60, &mut state, &mut doc, fid, &mesh);
        let (changed_60, _) = run_sketch_frame(
            &ctx,
            key_raw(screen, egui::Key::Enter),
            &mut state,
            &mut doc,
            fid,
            &mesh,
        );
        assert!(
            !changed_60,
            "contradictory 60 mm must roll back fail-closed"
        );
        assert_eq!(state.sketch_undo_stack.len(), 0);
        assert!((rect_width_from_doc(&doc, fid) - 40.0).abs() < 1e-9);
        assert!(!state
            .last_feedback
            .as_ref()
            .expect("conflict feedback")
            .conflicting_constraints
            .is_empty());

        // Cancel prompt via Escape
        let _ = run_sketch_frame(
            &ctx,
            key_raw(screen, egui::Key::Escape),
            &mut state,
            &mut doc,
            fid,
            &mesh,
        );
        assert!(state.dim_prompt.is_none());

        // 2. Consistent redundant 40 mm Smart Dimension -> OverDefined (NOT Inconsistent!), then click "#7 -> Referenzmass"!
        state.dim_prompt = Some(crate::commands::sketch_cmd::SmartDimPrompt::new(
            "Laenge Linie #5 (mm)".into(),
            p0,
            Some(p1),
            false,
            40.0,
            3,
        ));
        let _ = run_sketch_frame(&ctx, screen_raw(screen), &mut state, &mut doc, fid, &mesh);
        let (changed_40, _) = run_sketch_frame(
            &ctx,
            key_raw(screen, egui::Key::Enter),
            &mut state,
            &mut doc,
            fid,
            &mesh,
        );
        assert!(
            changed_40,
            "consistent redundant 40 mm must commit as OverDefined"
        );
        let (_, out_over) =
            run_sketch_frame(&ctx, screen_raw(screen), &mut state, &mut doc, fid, &mesh);
        let texts_over = collect_painted_texts(&out_over);
        let ref_btn = texts_over
            .iter()
            .find(|(t, _)| t.contains("-> Referenzmass"))
            .expect("OverDefined banner must offer 1-click Reference conversion button")
            .1
            .center();
        let (converted, _) = run_sketch_frame(
            &ctx,
            click_raw(screen, ref_btn),
            &mut state,
            &mut doc,
            fid,
            &mesh,
        );
        assert!(converted);
        let (_, out_ref) =
            run_sketch_frame(&ctx, screen_raw(screen), &mut state, &mut doc, fid, &mesh);
        let texts_ref = collect_painted_texts(&out_ref);
        assert!(
            texts_ref.iter().any(|(t, _)| t.contains("Voll bestimmt")),
            "converting redundant dimension to reference must restore FullyDefined"
        );
        assert!(
            texts_ref.iter().any(|(t, _)| t.contains("[REF]")),
            "reference dimension must be visibly badged [REF]"
        );

        // 3. Loaded invalid sketch displays conflict IDs without silently deleting any constraint
        let mut bad_sk = Sketch2D::new();
        let _ = bad_sk.add_constrained_rect(0.0, 0.0, 40.0, 20.0);
        let bp0 = bad_sk.entities[0].id();
        let bp1 = bad_sk.entities[1].id();
        bad_sk.add_constraint(SketchConstraint::Distance {
            id: 0,
            a: bp0,
            b: bp1,
            value: 60.0,
        });
        let orig_c_len = bad_sk.constraints.len();
        let bad_fid = doc.push_feature(
            "InvalidLoaded",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: bad_sk,
            },
        );
        let mut bad_state = SketchEditorState::default();
        let (_, out_bad) = run_sketch_frame(
            &ctx,
            screen_raw(screen),
            &mut bad_state,
            &mut doc,
            bad_fid,
            &mesh,
        );
        let bad_texts = collect_painted_texts(&out_bad);
        assert!(
            bad_texts
                .iter()
                .any(|(t, _)| t.contains("Widerspruechlich")),
            "loaded invalid sketch must display Widerspruechlich status"
        );
        assert!(
            bad_texts.iter().any(|(t, _)| t.contains("MUS")),
            "loaded invalid sketch must display MUS conflict IDs"
        );
        if let FeatureKind::Sketch { sketch, .. } = &doc.feature(bad_fid).unwrap().kind {
            assert_eq!(
                sketch.constraints.len(),
                orig_c_len,
                "rendering an invalid sketch must NEVER silently delete constraints"
            );
        }
    }

    #[test]
    fn cycle14_ui_canvas_drag_coalescing_escape_delete_undo_and_branch_flip_rollback() {
        crate::ui::i18n::set_active_unit_system(crate::ui::i18n::UnitSystem::Mm);
        crate::ui::i18n::set_active_language(crate::ui::i18n::UiLanguage::De);

        // 1. Canvas drag coalescing on under-defined point + Escape rollback + FullyDefined drag No-op
        let mut doc = PartDocument::empty("CanvasDrag");
        let mut sk = Sketch2D::new();
        let p0 = sk.add_point(0.0, 0.0, true);
        let p1 = sk.add_point(40.0, 0.0, false);
        let _l0 = sk.add_line(p0, p1, false);
        sk.add_constraint(SketchConstraint::Distance {
            id: 0,
            a: p0,
            b: p1,
            value: 40.0,
        });
        sk.solve();
        let fid = doc.push_feature(
            "DragSk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        let mut state = SketchEditorState {
            tool: SketchTool::SelectDrag,
            zoom: 3.4,
            ..Default::default()
        };
        let mesh = RenderMesh::default();
        let ctx = egui::Context::default();
        let screen = Rect::from_min_size(Pos2::ZERO, Vec2::new(1280.0, 800.0));

        // Render once to compute exact canvas center/origin
        let _ = run_sketch_frame(&ctx, screen_raw(screen), &mut state, &mut doc, fid, &mesh);
        // Query painted canvas rect indirectly via origin: test pointer drag on p1=(40,0)
        // Find canvas center by rendering and checking where (0,0) circle is painted:
        let (_, out0) =
            run_sketch_frame(&ctx, screen_raw(screen), &mut state, &mut doc, fid, &mesh);
        let origin_scr = out0
            .shapes
            .iter()
            .find_map(|cs| {
                fn find_origin_circle(s: &egui::Shape) -> Option<Pos2> {
                    match s {
                        egui::Shape::Circle(c)
                            if (c.radius - 4.5).abs() < 0.2 && c.stroke.color == HAINBUCH_RED =>
                        {
                            Some(c.center)
                        }
                        egui::Shape::Vec(v) => v.iter().find_map(find_origin_circle),
                        _ => None,
                    }
                }
                find_origin_circle(&cs.shape)
            })
            .expect("origin marker circle");
        let p1_scr = Pos2::new(origin_scr.x + 40.0 * state.zoom, origin_scr.y);

        // 1a. Multi-frame canvas drag across 5 frames -> EXACTLY 1 Undo snapshot!
        let mut r_dn = screen_raw(screen);
        r_dn.events.push(egui::Event::PointerMoved(p1_scr));
        r_dn.events.push(egui::Event::PointerButton {
            pos: p1_scr,
            button: egui::PointerButton::Primary,
            pressed: true,
            modifiers: egui::Modifiers::NONE,
        });
        let _ = run_sketch_frame(&ctx, r_dn, &mut state, &mut doc, fid, &mesh);
        for step in 1..=5 {
            let mut r_mv = screen_raw(screen);
            r_mv.events.push(egui::Event::PointerMoved(
                p1_scr + Vec2::new(0.0, -(step as f32) * 8.0),
            ));
            let _ = run_sketch_frame(&ctx, r_mv, &mut state, &mut doc, fid, &mesh);
            assert_eq!(
                state.sketch_undo_stack.len(),
                0,
                "mid canvas drag must not push Undo yet"
            );
        }
        let mut r_up = screen_raw(screen);
        r_up.events.push(egui::Event::PointerButton {
            pos: p1_scr + Vec2::new(0.0, -40.0),
            button: egui::PointerButton::Primary,
            pressed: false,
            modifiers: egui::Modifiers::NONE,
        });
        let _ = run_sketch_frame(&ctx, r_up, &mut state, &mut doc, fid, &mesh);
        assert_eq!(
            state.sketch_undo_stack.len(),
            1,
            "5-frame canvas drag = 1 Undo"
        );
        let moved_y = match &doc.feature(fid).unwrap().kind {
            FeatureKind::Sketch { sketch, .. } => sketch.point_coords(p1).unwrap()[1],
            _ => 0.0,
        };
        assert!(
            moved_y > 1.0,
            "dragged point should have moved upward along arc (y={moved_y})"
        );

        // Undo restores y == 0.0
        if let FeatureKind::Sketch { sketch, .. } = &mut doc.feature_mut(fid).unwrap().kind {
            assert!(state.undo(sketch));
            assert!(sketch.point_coords(p1).unwrap()[1].abs() < 1e-6);
        }

        // 1b. Escape mid-drag restores exact pre-drag state with 0 Undo!
        let mut r_dn2 = screen_raw(screen);
        r_dn2.events.push(egui::Event::PointerMoved(p1_scr));
        r_dn2.events.push(egui::Event::PointerButton {
            pos: p1_scr,
            button: egui::PointerButton::Primary,
            pressed: true,
            modifiers: egui::Modifiers::NONE,
        });
        let _ = run_sketch_frame(&ctx, r_dn2, &mut state, &mut doc, fid, &mesh);
        let mut r_mv2 = screen_raw(screen);
        r_mv2
            .events
            .push(egui::Event::PointerMoved(p1_scr + Vec2::new(0.0, -30.0)));
        let _ = run_sketch_frame(&ctx, r_mv2, &mut state, &mut doc, fid, &mesh);
        let _ = run_sketch_frame(
            &ctx,
            key_raw(screen, egui::Key::Escape),
            &mut state,
            &mut doc,
            fid,
            &mesh,
        );
        let mut r_up2 = screen_raw(screen);
        r_up2.events.push(egui::Event::PointerButton {
            pos: p1_scr + Vec2::new(0.0, -30.0),
            button: egui::PointerButton::Primary,
            pressed: false,
            modifiers: egui::Modifiers::NONE,
        });
        let _ = run_sketch_frame(&ctx, r_up2, &mut state, &mut doc, fid, &mesh);
        assert_eq!(
            state.sketch_undo_stack.len(),
            0,
            "Escape mid-drag must push 0 Undo"
        );
        if let FeatureKind::Sketch { sketch, .. } = &doc.feature(fid).unwrap().kind {
            assert!(sketch.point_coords(p1).unwrap()[1].abs() < 1e-6);
        }

        // 2. Constraint delete via UI '×' button + Undo restore
        let (_, out_del) =
            run_sketch_frame(&ctx, screen_raw(screen), &mut state, &mut doc, fid, &mesh);
        let del_pos = collect_painted_texts(&out_del)
            .iter()
            .find(|(t, _)| t == "×")
            .expect("constraint delete button")
            .1
            .center();
        let (deleted, _) = run_sketch_frame(
            &ctx,
            click_raw(screen, del_pos),
            &mut state,
            &mut doc,
            fid,
            &mesh,
        );
        assert!(deleted);
        if let FeatureKind::Sketch { sketch, .. } = &doc.feature(fid).unwrap().kind {
            assert!(sketch.constraints.is_empty());
        }
        assert_eq!(state.sketch_undo_stack.len(), 1);
        if let FeatureKind::Sketch { sketch, .. } = &mut doc.feature_mut(fid).unwrap().kind {
            assert!(state.undo(sketch));
            assert_eq!(
                sketch.constraints.len(),
                1,
                "Undo must restore deleted constraint"
            );
        }

        // 3. Branch-flip rollback under BranchPolicy::Preserve (triangle apex forced across base)
        let mut sk_tri = Sketch2D::new();
        let ta = sk_tri.add_point(0.0, 0.0, true);
        let tb = sk_tri.add_point(20.0, 0.0, true);
        let tc = sk_tri.add_point(10.0, 12.0, false);
        let _ = sk_tri.add_line(ta, tb, false);
        let _ = sk_tri.add_line(ta, tc, false);
        let _ = sk_tri.add_line(tb, tc, false);
        let _ = sk_tri.add_constraint(SketchConstraint::Distance {
            id: 0,
            a: ta,
            b: tc,
            value: (10.0_f64).hypot(12.0),
        });
        let _ = sk_tri.add_constraint(SketchConstraint::Distance {
            id: 0,
            a: tb,
            b: tc,
            value: (10.0_f64).hypot(12.0),
        });
        let vdist_cid = sk_tri.add_constraint(SketchConstraint::VerticalDistance {
            id: 0,
            a: ta,
            b: tc,
            value: 12.0,
        });
        sk_tri.solve();
        let orig_tri_fp = sk_tri.state_fingerprint();
        let mut tri_ed = SketchEditorState {
            branch_policy: hainbuch_sketch::BranchPolicy::Preserve,
            ..Default::default()
        };
        // Attempt flipping apex from y=+12 to y=-12 under BranchPolicy::Preserve -> MUST roll back!
        let tri_snap = sk_tri.clone();
        let flipped = tri_ed.apply_dimension_edit_transactional(
            &mut sk_tri,
            vdist_cid,
            -12.0,
            Some(tri_snap),
        );
        assert!(
            !flipped,
            "forced mirror flip under BranchPolicy::Preserve must roll back fail-closed"
        );
        assert_eq!(sk_tri.state_fingerprint(), orig_tri_fp);
        assert_eq!(tri_ed.sketch_undo_stack.len(), 0);
        assert!(tri_ed.last_branch_flip_warning.is_some());
    }
}
