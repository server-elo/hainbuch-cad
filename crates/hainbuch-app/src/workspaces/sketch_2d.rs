//! Full Interactive Mouse-Driven 2D CAD Sketcher:
//! - Mouse-click drawing: Line (chain), Centerline, 2-Click Rect, Center+Radius Circle, 3-Point Arc, Slot
//! - Intelligent Snap Engine (Origin, Endpoint/Center, Midpoint, H/V Inference, Grid)
//! - Direct mouse dragging of points/entities with real-time constraint solving
//! - Power Trim, Extend, Split, Fillet, Chamfer, Offset, Mirror, Smart Dimension & Click Constraints
//! - Hainbuch CAD Color Coding: Black=Fully Defined, Blue=Under-Defined, Red=Over/Conflict, Dashed=Construction

use crate::commands::sketch_cmd::toggle_construction_for_entities;
use crate::commands::{SketchEditorState, SketchTool, SnapKind};
use crate::ui::icons::{cad_icon_for_sketch_tool, draw_icon_button, CadIcon};
use crate::ui::theme::{CAD_AMBER, CAD_BLUE, CAD_GREEN, CAD_MUTED, CAD_NAVY, HAINBUCH_RED};
use egui::{Color32, FontId, Pos2, Rect, RichText, Sense, Stroke, Vec2};
use hainbuch_core::{FeatureId, FeatureKind, PartDocument, ResolvedRefPlane};
use hainbuch_kernel::{BrepSolid, PlaneFrame, ProjectedCurve2D, RenderMesh};
use hainbuch_sketch::{
    evaluate_spline_2d, sample_ellipse_points, ConflictAnalysis, EntityId, ProjectedInput2D,
    Sketch2D, SketchConstraint, SketchEntity, SolveStatus,
};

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

    let report = sk.solve();

    // Row 1: Status & Interactive Tool Bar
    ui.horizontal_wrapped(|ui| {
        ui.strong(RichText::new(format!("2D-Skizze: {sketch_name}")).color(CAD_NAVY));
        if !plane_badge.is_empty() {
            ui.label(
                RichText::new(format!("[{plane_badge}]"))
                    .small()
                    .color(CAD_MUTED),
            );
        }
        let (st_lbl, st_col) = match report.status {
            SolveStatus::FullyDefined => ("Voll bestimmt (0 DOF)", CAD_GREEN),
            SolveStatus::UnderDefined => ("Unterbestimmt", CAD_BLUE),
            SolveStatus::OverDefined => ("Ueberbestimmt", CAD_AMBER),
            SolveStatus::Inconsistent => ("Widerspruechlich!", HAINBUCH_RED),
            SolveStatus::NotConverged => ("Nicht konvergiert", HAINBUCH_RED),
        };
        ui.colored_label(
            st_col,
            RichText::new(format!("{st_lbl} | DOF: {}", report.degrees_of_freedom)).strong(),
        );
        ui.separator();
        let preserve_on = state.branch_policy == hainbuch_sketch::BranchPolicy::Preserve;
        let pol_lbl = if preserve_on {
            "Zweig erhalten"
        } else {
            "Spiegeln erlauben"
        };
        let pol_btn = egui::Button::new(
            RichText::new(pol_lbl)
                .small()
                .color(if preserve_on { CAD_GREEN } else { CAD_AMBER }),
        );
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
                CAD_AMBER,
                RichText::new(format!(
                    "[!] Zweig-Umkehrung ({})",
                    report.branch_flips_detected.max(1)
                ))
                .small()
                .strong(),
            );
        } else if let Some(ref warn_msg) = state.last_branch_flip_warning {
            ui.colored_label(CAD_AMBER, RichText::new(warn_msg).small().strong());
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

        for t in [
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
                cad_icon_for_sketch_tool(t),
                t.label_de(),
                state.tool == t,
                false,
                true,
            )
            .on_hover_text(t.tooltip_de())
            .clicked()
            {
                state.set_tool(t);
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
                    .color(CAD_BLUE),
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
                changed |= record_sketch_mutation(state, sk, |sk| {
                    sk.add_constraint(SketchConstraint::Horizontal { id: 0, a, b });
                    true
                });
            }
        }
        if ui
            .add_enabled(!sel.is_empty(), egui::Button::new("V").small())
            .on_hover_text("Vertikal (Linie oder 2 Punkte)")
            .clicked()
        {
            if let Some((a, b)) = resolve_point_pair(sk, &sel) {
                changed |= record_sketch_mutation(state, sk, |sk| {
                    sk.add_constraint(SketchConstraint::Vertical { id: 0, a, b });
                    true
                });
            }
        }
        if ui
            .add_enabled(sel.len() >= 2, egui::Button::new("Koinzident").small())
            .clicked()
        {
            changed |= record_sketch_mutation(state, sk, |sk| {
                sk.add_constraint(SketchConstraint::Coincident {
                    id: 0,
                    a: sel[0],
                    b: sel[1],
                });
                true
            });
        }
        if ui
            .add_enabled(sel.len() >= 2, egui::Button::new("Parallel").small())
            .clicked()
        {
            changed |= record_sketch_mutation(state, sk, |sk| {
                sk.add_constraint(SketchConstraint::Parallel {
                    id: 0,
                    line_a: sel[0],
                    line_b: sel[1],
                });
                true
            });
        }
        if ui
            .add_enabled(sel.len() >= 2, egui::Button::new("Senkrecht").small())
            .clicked()
        {
            changed |= record_sketch_mutation(state, sk, |sk| {
                sk.add_constraint(SketchConstraint::Perpendicular {
                    id: 0,
                    line_a: sel[0],
                    line_b: sel[1],
                });
                true
            });
        }
        if ui
            .add_enabled(sel.len() >= 2, egui::Button::new("Gleich").small())
            .clicked()
        {
            changed |= record_sketch_mutation(state, sk, |sk| {
                let a_is_circle = matches!(
                    sk.entities.iter().find(|e| e.id() == sel[0]),
                    Some(SketchEntity::Circle { .. })
                );
                if a_is_circle {
                    sk.add_constraint(SketchConstraint::EqualRadius {
                        id: 0,
                        circle_a: sel[0],
                        circle_b: sel[1],
                    });
                } else {
                    sk.add_constraint(SketchConstraint::EqualLength {
                        id: 0,
                        line_a: sel[0],
                        line_b: sel[1],
                    });
                }
                true
            });
        }
        if ui
            .add_enabled(sel.len() >= 2, egui::Button::new("Konzentrisch").small())
            .clicked()
        {
            changed |= record_sketch_mutation(state, sk, |sk| {
                sk.add_constraint(SketchConstraint::Concentric {
                    id: 0,
                    circle_a: sel[0],
                    circle_b: sel[1],
                });
                true
            });
        }
        if ui
            .add_enabled(sel.len() >= 2, egui::Button::new("Tangential").small())
            .clicked()
        {
            if let Some((line_id, circle_id)) = resolve_tangent_line_circle_pair(sk, &sel) {
                changed |= record_sketch_mutation(state, sk, |sk| {
                    sk.add_constraint(SketchConstraint::TangentLineCircle {
                        id: 0,
                        line: line_id,
                        circle: circle_id,
                    });
                    true
                });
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
                    if convert_entities_into_sketch(
                        sk,
                        s,
                        convert_frame,
                        convert_face_id,
                        selected_edges,
                    ) > 0
                    {
                        sk.solve();
                        true
                    } else {
                        false
                    }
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

    // SketchXpert Auto-Repair Banner whenever sketch is OverDefined, Inconsistent, or NotConverged
    if matches!(
        report.status,
        SolveStatus::OverDefined | SolveStatus::Inconsistent | SolveStatus::NotConverged
    ) {
        let is_conflict = matches!(
            report.status,
            SolveStatus::Inconsistent | SolveStatus::NotConverged
        );
        let bg = if is_conflict {
            Color32::from_rgb(254, 242, 242)
        } else {
            Color32::from_rgb(255, 251, 235)
        };
        let accent = if is_conflict { HAINBUCH_RED } else { CAD_AMBER };
        let conflict_analysis = if is_conflict {
            Some(sk.analyze_conflicts())
        } else {
            None
        };
        let suggestions = sk.suggest_repairs(3);
        let mut apply_auto = false;
        let mut apply_cids: Option<Vec<u32>> = None;

        egui::Frame::group(ui.style())
            .fill(bg)
            .stroke(Stroke::new(1.0_f32, accent))
            .show(ui, |ui| {
                ui.horizontal_wrapped(|ui| {
                    let hdr = match report.status {
                        SolveStatus::Inconsistent => {
                            "Skizzen-Diagnose: Widerspruechliche Bedingungen erkannt!"
                        }
                        SolveStatus::NotConverged => {
                            "Skizzen-Diagnose: Solver nicht konvergiert (numerische Pruefung)!"
                        }
                        _ => "Skizzen-Diagnose: Ueberbestimmte (redundante) Skizze erkannt!",
                    };
                    ui.label(RichText::new(hdr).strong().color(accent));
                    if ui
                        .button(
                            RichText::new("[Automatisch reparieren]")
                                .strong()
                                .color(CAD_GREEN),
                        )
                        .clicked()
                    {
                        apply_auto = true;
                    }
                });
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
                    ui.label(RichText::new(msg).small().color(CAD_NAVY));
                }
                for (idx, s) in suggestions.iter().enumerate() {
                    let clean_reason = s.reason_de.replace('\u{2192}', "->");
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new(format!("{}. {}", idx + 1, clean_reason))
                                .small()
                                .color(CAD_NAVY),
                        );
                        if ui.small_button("Anwenden").clicked() {
                            apply_cids = Some(s.remove_constraint_ids.clone());
                        }
                    });
                }
            });

        if apply_auto {
            changed |= record_sketch_mutation(state, sk, |sk| sk.auto_repair().is_some());
        } else if let Some(cids) = apply_cids {
            changed |= record_sketch_mutation(state, sk, |sk| {
                let mut rm = false;
                for cid in cids {
                    rm |= sk.remove_constraint(cid);
                }
                if rm {
                    sk.solve();
                }
                rm
            });
        }
    }

    // Smart Dimension inline edit prompt bar (when user clicked an entity with SmartDimension)
    if state.dim_prompt.is_some() {
        let mut commit_dim = false;
        let mut cancel_dim = false;
        egui::Frame::group(ui.style())
            .fill(Color32::from_rgb(240, 247, 255))
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    if let Some(ref mut p) = state.dim_prompt {
                        ui.strong(&p.title);
                        crate::ui::i18n::drag_length_mm(ui, &mut p.value_mm, 0.5, 0.1..=2000.0);
                    }
                    if ui
                        .button(
                            RichText::new(crate::ui::i18n::t("[OK] Uebernehmen", "[OK] Apply"))
                                .color(CAD_GREEN),
                        )
                        .clicked()
                        || ui.input(|i| i.key_pressed(egui::Key::Enter))
                    {
                        commit_dim = true;
                    }
                    if ui
                        .button(crate::ui::i18n::t("Abbrechen", "Cancel"))
                        .clicked()
                        || ui.input(|i| i.key_pressed(egui::Key::Escape))
                    {
                        cancel_dim = true;
                    }
                });
            });
        if commit_dim {
            changed |= state.apply_dim_prompt(sk);
        } else if cancel_dim {
            state.dim_prompt = None;
        }
    }

    // Active constraints compact bar (allows live editing & deleting existing dimensions)
    if !sk.constraints.is_empty() {
        let mut rm_cid = None;
        let mut upd_dim: Option<(u32, f64)> = None;
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new("Masse/Rel.:").small().color(CAD_MUTED));
            for c in &sk.constraints {
                match *c {
                    SketchConstraint::Distance { id, value, .. }
                    | SketchConstraint::HorizontalDistance { id, value, .. }
                    | SketchConstraint::VerticalDistance { id, value, .. } => {
                        let mut v = value;
                        let prefix = format!("D#{id}=");
                        let r = crate::ui::i18n::drag_length_mm_prefixed(
                            ui,
                            &mut v,
                            &prefix,
                            0.5,
                            0.1..=2000.0,
                        );
                        if r.changed() {
                            upd_dim = Some((id, v));
                        }
                        if ui
                            .small_button("×")
                            .on_hover_text("Constraint entfernen")
                            .clicked()
                        {
                            rm_cid = Some(id);
                        }
                    }
                    SketchConstraint::Radius { id, value, .. } => {
                        let mut dia = value * 2.0;
                        let prefix = format!("Ø#{id}=");
                        let r = crate::ui::i18n::drag_length_mm_prefixed(
                            ui,
                            &mut dia,
                            &prefix,
                            0.5,
                            0.2..=2000.0,
                        );
                        if r.changed() {
                            upd_dim = Some((id, dia * 0.5));
                        }
                        if ui.small_button("×").clicked() {
                            rm_cid = Some(id);
                        }
                    }
                    _ => {}
                }
            }
        });
        if let Some((cid, nv)) = upd_dim {
            let policy = state.branch_policy;
            let mut flip_warn: Option<String> = None;
            changed |= record_sketch_mutation(state, sk, |sk| {
                let saved = sk.clone();
                if sk.update_dimension_value(cid, nv) {
                    match sk.solve_with_policy(policy) {
                        Ok(_) => true,
                        Err(err_rep) if !err_rep.branch_preserved => {
                            *sk = saved;
                            flip_warn = Some(format!(
                                "[!] Mass-Aenderung wegen Zweig-Umkehrung ({}) zurueckgerollt",
                                err_rep.branch_flips_detected.max(1)
                            ));
                            false
                        }
                        Err(_) => {
                            sk.solve();
                            true
                        }
                    }
                } else {
                    false
                }
            });
            state.last_branch_flip_warning = flip_warn;
        }
        if let Some(cid) = rm_cid {
            changed |= record_sketch_mutation(state, sk, |sk| {
                if sk.remove_constraint(cid) {
                    sk.solve();
                    true
                } else {
                    false
                }
            });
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
        && state.tool == SketchTool::Spline
        && state.draft_pts.len() >= 2
        && ui.input(|i| i.key_pressed(egui::Key::Enter))
        && state.commit_spline(sk, false)
    {
        changed = true;
    }
    if ui.input(|i| i.key_pressed(egui::Key::Escape)) {
        state.cancel_draft();
    }
    if state.dim_prompt.is_none()
        && !ui.ctx().egui_wants_keyboard_input()
        && !state.selected_entities.is_empty()
        && ui.input(|i| i.key_pressed(egui::Key::Delete) || i.key_pressed(egui::Key::Backspace))
    {
        let ids_to_del = state.selected_entities.clone();
        if record_sketch_mutation(state, sk, |sk| {
            let mut any_del = false;
            for eid in &ids_to_del {
                any_del |= sk.trim_entity(*eid);
            }
            if any_del {
                sk.solve();
            }
            any_del
        }) {
            state.selected_entities.clear();
            changed = true;
        }
    }
    let scroll = ui.input(|i| i.smooth_scroll_delta.y);
    if resp.hovered() && scroll.abs() > 0.1 {
        state.zoom = (state.zoom * (1.0 + scroll * 0.002)).clamp(0.4, 30.0);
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

    // Primary mouse interactions on canvas
    if state.tool == SketchTool::SelectDrag {
        if resp.drag_started_by(egui::PointerButton::Primary) {
            if let Some((mx, my)) = resp.interact_pointer_pos().map(to_mm) {
                state.dragging_entity = state.hit_test_entity(sk, mx, my, hit_tol_mm);
                state.drag_last_mm = Some([mx, my]);
                state.drag_undo_committed = false;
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
                    if !state.drag_undo_committed {
                        let pre = state.drag_pre_snapshot.take().unwrap_or_else(|| sk.clone());
                        if sk.move_entity_delta(eid, dx, dy) {
                            state.push_undo_snapshot(pre);
                            state.drag_undo_committed = true;
                            sk.solve();
                            changed = true;
                        } else {
                            state.drag_pre_snapshot = Some(pre);
                        }
                    } else if sk.move_entity_delta(eid, dx, dy) {
                        sk.solve();
                        changed = true;
                    }
                    state.drag_last_mm = Some([mx, my]);
                }
            }
        }
        if resp.drag_stopped_by(egui::PointerButton::Primary) {
            state.dragging_entity = None;
            state.drag_last_mm = None;
            state.drag_pre_snapshot = None;
            state.drag_undo_committed = false;
        }
    }

    if resp.clicked_by(egui::PointerButton::Primary) {
        if let Some((mx, my)) = resp.interact_pointer_pos().map(to_mm) {
            let additive =
                ui.input(|i| i.modifiers.shift || i.modifiers.ctrl || i.modifiers.command);
            if state.handle_click(sk, mx, my, hit_tol_mm, additive) {
                sk.solve();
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

    // Recompute solver status after any interactive drag/click for accurate Hainbuch CAD coloring
    let live_rep = sk.solve();

    // Draw all Sketch Entities with Hainbuch CAD Status Color Coding
    for ent in &sk.entities {
        let eid = ent.id();
        let is_sel = state.selected_entities.contains(&eid);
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
                SolveStatus::OverDefined
                | SolveStatus::Inconsistent
                | SolveStatus::NotConverged => HAINBUCH_RED, // Alert Red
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
                if let (Some(a), Some(b)) = (sk.point_coords(*start), sk.point_coords(*end)) {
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
                if let Some(c) = sk.point_coords(*center) {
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
                if let (Some(c), Some(a), Some(b)) = (
                    sk.point_coords(*center),
                    sk.point_coords(*start),
                    sk.point_coords(*end),
                ) {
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
                if let Some(c) = sk.point_coords(*center) {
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
                    .filter_map(|&pid| sk.point_coords(pid))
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

    // Draw Constraint Relation Badges for ALL constraint variants (H, V, =, ||, _|_, T, O, SYM, FIX, COI, R, D, <)
    let line_mid_mm = |lid: EntityId| -> Option<[f64; 2]> {
        let (s, e) = sk.line_endpoints(lid)?;
        let pa = sk.point_coords(s)?;
        let pb = sk.point_coords(e)?;
        Some([0.5 * (pa[0] + pb[0]), 0.5 * (pa[1] + pb[1])])
    };
    let circle_center_rad = |cid: EntityId| -> Option<([f64; 2], f64)> {
        sk.entities.iter().find_map(|e| match *e {
            SketchEntity::Circle {
                id, center, radius, ..
            } if id == cid => Some((sk.point_coords(center)?, radius)),
            _ => None,
        })
    };

    let active_unit = crate::ui::i18n::active_unit_system();
    for c in &sk.constraints {
        let cid = c.id();
        let is_bad = live_rep.conflicting_constraints.contains(&cid)
            || live_rep.redundant_constraints.contains(&cid);
        let badge_col = |default_col: Color32| -> Color32 {
            if is_bad {
                HAINBUCH_RED
            } else {
                default_col
            }
        };

        match *c {
            SketchConstraint::Fixed { point, .. } => {
                if let Some(p) = sk.point_coords(point) {
                    draw_rel_badge(
                        &painter,
                        to_scr(p[0], p[1]) + Vec2::new(14.0, -10.0),
                        "FIX",
                        badge_col(CAD_NAVY),
                    );
                }
            }
            SketchConstraint::Coincident { a, .. } => {
                if let Some(pa) = sk.point_coords(a) {
                    draw_rel_badge(
                        &painter,
                        to_scr(pa[0], pa[1]) + Vec2::new(-14.0, -10.0),
                        "COI",
                        badge_col(CAD_GREEN),
                    );
                }
            }
            SketchConstraint::Horizontal { a, b, .. } => {
                if let (Some(pa), Some(pb)) = (sk.point_coords(a), sk.point_coords(b)) {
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
                if let (Some(pa), Some(pb)) = (sk.point_coords(a), sk.point_coords(b)) {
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
                if let (Some(pa), Some(pb)) = (sk.point_coords(a), sk.point_coords(b)) {
                    let mid = to_scr(0.5 * (pa[0] + pb[0]), 0.5 * (pa[1] + pb[1]));
                    draw_rel_badge(
                        &painter,
                        mid + Vec2::new(-24.0, -14.0),
                        "D",
                        badge_col(CAD_BLUE),
                    );
                    painter.text(
                        mid + Vec2::new(6.0, -14.0),
                        egui::Align2::CENTER_CENTER,
                        active_unit.format_length(value),
                        FontId::proportional(11.0),
                        badge_col(CAD_NAVY),
                    );
                }
            }
            SketchConstraint::Radius { circle, value, .. } => {
                if let Some((center, _)) = circle_center_rad(circle) {
                    let p = to_scr(center[0] + value * 0.72, center[1] + value * 0.72);
                    draw_rel_badge(&painter, p + Vec2::new(0.0, -8.0), "R", badge_col(CAD_BLUE));
                    painter.text(
                        p + Vec2::new(14.0, -8.0),
                        egui::Align2::LEFT_CENTER,
                        format!("Ø {}", active_unit.format_length(value * 2.0)),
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
                if let (Some(pa), Some(pb)) = (sk.point_coords(a), sk.point_coords(b)) {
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
                        "<",
                        badge_col(CAD_AMBER),
                    );
                    painter.text(
                        mid + Vec2::new(10.0, 0.0),
                        egui::Align2::LEFT_CENTER,
                        format!("{angle_deg:.1}°"),
                        FontId::proportional(11.0),
                        badge_col(CAD_NAVY),
                    );
                }
            }
            SketchConstraint::EllipseRadii {
                ellipse, rx, ry, ..
            } => {
                if let Some(center) = sk.entities.iter().find_map(|e| match *e {
                    SketchEntity::Ellipse { id, center, .. } if id == ellipse => Some(center),
                    _ => None,
                }) {
                    if let Some(pc) = sk.point_coords(center) {
                        let p = to_scr(pc[0], pc[1]);
                        draw_rel_badge(
                            &painter,
                            p + Vec2::new(0.0, -14.0),
                            &format!(
                                "Rx{}/Ry{}",
                                active_unit.format_length(rx),
                                active_unit.format_length(ry)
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
        let mut full_out = ctx.run_ui(egui::RawInput::default(), |ui| {
            egui::CentralPanel::default().show(ui, |ui| {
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
        full_out.textures_delta.clear();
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
}
