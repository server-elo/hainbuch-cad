//! Live 3D Model-Based Definition (MBD / PMI) Viewport Overlay.
//! Projects ISO-GPS Datum tags (`[A]`, `[B]`) and GD&T Feature Control Frames
//! (`[SYM | 0.020 | A]`) directly onto their target 3D B-Rep faces in the active viewport,
//! matching the native OCCT `XCAFDoc_DimTolTool` STEP AP242 semantic PMI face binding.

use crate::ui::theme::{CAD_BLUE, CAD_NAVY, HAINBUCH_RED};
use crate::viewport::{project_world_to_viewport, OrbitCamera};
use egui::{Color32, FontId, Pos2, Rect, Stroke, Vec2};
use glam::Vec3;
use hainbuch_core::drawing::{DrawingDocument, GdtSymbol};
use hainbuch_kernel::RenderMesh;

#[derive(Debug, Clone)]
pub enum Pmi3DKind {
    Datum {
        letter: String,
    },
    Gdt {
        symbol_code: String,
        tolerance_mm: f64,
        datum: String,
        note: String,
    },
}

/// A 3D-anchored ISO-GPS PMI annotation projected onto the live 3D viewport.
#[derive(Debug, Clone)]
pub struct Pmi3DCallout {
    pub face_id: u32,
    pub anchor_world: [f32; 3],
    pub leader_tip_world: [f32; 3],
    pub kind: Pmi3DKind,
}

/// Extracts an optional `F#<face_id>` tag from a GD&T callout note (e.g. `"F#12"` or `"[F#12] Stirn"`).
pub fn parse_face_id_from_pmi_note(note: &str) -> Option<u32> {
    let idx = note.find("F#")?;
    let digits: String = note[idx + 2..]
        .chars()
        .take_while(|c| c.is_ascii_digit())
        .collect();
    if digits.is_empty() {
        None
    } else {
        digits.parse::<u32>().ok().filter(|&id| id > 0)
    }
}

/// Maps all active Datum tags and GD&T callouts onto deterministic 3D B-Rep faces of `mesh`
/// using the exact same planar/cylindrical face assignment rule as native STEP AP242 PMI export.
#[cfg(test)]
pub fn build_3d_pmi_anchors(mesh: &RenderMesh, drw_cfg: &DrawingDocument) -> Vec<Pmi3DCallout> {
    build_3d_pmi_anchors_with_hints(mesh, drw_cfg, &[])
}

fn overlay_gdt_surface_compatible(sym: GdtSymbol, f: &hainbuch_kernel::FaceInfo) -> bool {
    match sym {
        GdtSymbol::Flatness => f.is_planar,
        GdtSymbol::Circularity
        | GdtSymbol::Cylindricity
        | GdtSymbol::Concentricity
        | GdtSymbol::Runout => !f.is_planar,
        GdtSymbol::Straightness
        | GdtSymbol::Parallelism
        | GdtSymbol::Perpendicularity
        | GdtSymbol::Angularity
        | GdtSymbol::Position
        | GdtSymbol::ProfileLine
        | GdtSymbol::ProfileSurface => true,
    }
}

/// Maps all active Datum tags and GD&T callouts onto verified 3D B-Rep faces of `mesh`, matching
/// `export_step_ap242_with_pmi_verified`: honors explicit `target_face_id` (validated against any
/// stored `target_face_signature` and surface compatibility), `datum_face_hints`, and deterministic
/// semantic feature matching — NEVER using arbitrary round-robin `idx % len` placement.
pub fn build_3d_pmi_anchors_with_hints(
    mesh: &RenderMesh,
    drw_cfg: &DrawingDocument,
    datum_face_hints: &[(String, u32)],
) -> Vec<Pmi3DCallout> {
    if mesh.faces.is_empty() {
        return Vec::new();
    }

    // Estimate characteristic part size for clean leader offset distance and signature check
    let mut bmin = Vec3::splat(f32::INFINITY);
    let mut bmax = Vec3::splat(f32::NEG_INFINITY);
    for p in &mesh.positions {
        let v = Vec3::from(*p);
        bmin = bmin.min(v);
        bmax = bmax.max(v);
    }
    let diag = if bmin.x.is_finite() {
        (bmax - bmin).length().max(10.0)
    } else {
        50.0
    };
    let char_len_mm = f64::from(diag);
    let lift = diag * 0.16;

    let largest_planar_idx = || -> Option<usize> {
        mesh.faces
            .iter()
            .enumerate()
            .filter(|(_, f)| f.is_planar)
            .max_by(|(_, a), (_, b)| a.area_mm2.total_cmp(&b.area_mm2))
            .map(|(i, _)| i)
    };

    let mut out = Vec::new();
    let mut seen_datums = std::collections::BTreeSet::new();
    let mut bound_datum_normals: Vec<[f32; 3]> = Vec::new();

    // 1. Datum features (no round-robin fallback!)
    for (idx, dt) in drw_cfg.datum_tags.iter().enumerate() {
        let letter = dt.letter.trim().to_uppercase();
        if letter.is_empty() || !seen_datums.insert(letter.clone()) {
            continue;
        }
        let resolved_fi = if let Some(fid) = dt.target_face_id {
            mesh.faces.iter().position(|f| f.id == fid).filter(|&i| {
                dt.target_face_signature
                    .as_ref()
                    .is_none_or(|sig| sig.matches_live_face(&mesh.faces[i], char_len_mm))
            })
        } else if let Some(fi) = datum_face_hints
            .iter()
            .find(|(lbl, _)| lbl.eq_ignore_ascii_case(&letter))
            .and_then(|(_, fid)| mesh.faces.iter().position(|f| f.id == *fid))
        {
            Some(fi)
        } else if letter == "A" {
            largest_planar_idx()
        } else if !bound_datum_normals.is_empty() {
            mesh.faces
                .iter()
                .enumerate()
                .filter(|(_, f)| {
                    f.is_planar
                        && bound_datum_normals.iter().all(|bn| {
                            let dot =
                                f.normal[0] * bn[0] + f.normal[1] * bn[1] + f.normal[2] * bn[2];
                            dot.abs() < 0.08
                        })
                })
                .max_by(|(_, a), (_, b)| a.area_mm2.total_cmp(&b.area_mm2))
                .map(|(i, _)| i)
        } else {
            None
        };

        let Some(fi) = resolved_fi else {
            continue;
        };
        let f = &mesh.faces[fi];
        if f.is_planar {
            bound_datum_normals.push(f.normal);
        }
        let c = Vec3::from(f.centroid);
        let n = Vec3::from(f.normal).normalize_or_zero();
        let dir = if n.length_squared() > 0.1 { n } else { Vec3::Y };
        let tip = c + dir * (lift * (0.85 + 0.15 * (idx as f32)));
        out.push(Pmi3DCallout {
            face_id: f.id,
            anchor_world: c.to_array(),
            leader_tip_world: tip.to_array(),
            kind: Pmi3DKind::Datum { letter },
        });
    }

    // 2. GD&T Feature Control Frames (strict surface compatibility, zero round-robin!)
    for (idx, g) in drw_cfg.gdt_callouts.iter().enumerate() {
        if !g.tolerance_mm.is_finite() || g.tolerance_mm <= 0.0 {
            continue;
        }
        let explicit_fid = g
            .target_face_id
            .or_else(|| parse_face_id_from_pmi_note(&g.note));
        let resolved_fi = if let Some(fid) = explicit_fid {
            mesh.faces.iter().position(|f| f.id == fid).filter(|&i| {
                let f = &mesh.faces[i];
                overlay_gdt_surface_compatible(g.symbol, f)
                    && g.target_face_signature
                        .as_ref()
                        .is_none_or(|sig| sig.matches_live_face(f, char_len_mm))
            })
        } else {
            let note_low = g.note.to_ascii_lowercase();
            let want_internal = note_low.contains("bohrung")
                || note_low.contains("loch")
                || note_low.contains("innen")
                || note_low.contains("bore")
                || note_low.contains("hole");
            let want_external = note_low.contains("zapfen")
                || note_low.contains("welle")
                || note_low.contains("mantel")
                || note_low.contains("aussen")
                || note_low.contains("außen")
                || note_low.contains("shaft")
                || note_low.contains("od");
            let want_planar = matches!(g.symbol, GdtSymbol::Flatness)
                || note_low.contains("stirn")
                || note_low.contains("auflage")
                || note_low.contains("boden")
                || note_low.contains("plan")
                || note_low.contains("flaeche")
                || note_low.contains("fläche");
            let want_cyl = matches!(
                g.symbol,
                GdtSymbol::Circularity
                    | GdtSymbol::Cylindricity
                    | GdtSymbol::Concentricity
                    | GdtSymbol::Runout
            ) || (matches!(g.symbol, GdtSymbol::Position)
                && (want_internal || want_external));

            if want_cyl {
                mesh.faces
                    .iter()
                    .enumerate()
                    .filter(|(_, f)| {
                        f.is_cylindrical
                            && overlay_gdt_surface_compatible(g.symbol, f)
                            && (!want_internal || f.is_internal)
                            && (!want_external || !f.is_internal)
                    })
                    .max_by(|(_, a), (_, b)| a.area_mm2.total_cmp(&b.area_mm2))
                    .map(|(i, _)| i)
            } else if want_planar {
                mesh.faces
                    .iter()
                    .enumerate()
                    .filter(|(_, f)| f.is_planar && overlay_gdt_surface_compatible(g.symbol, f))
                    .max_by(|(_, a), (_, b)| a.area_mm2.total_cmp(&b.area_mm2))
                    .map(|(i, _)| i)
            } else {
                None
            }
        };

        let Some(fi) = resolved_fi else {
            continue;
        };
        let f = &mesh.faces[fi];
        let c = Vec3::from(f.centroid);
        let n = Vec3::from(f.normal).normalize_or_zero();
        let base_dir = if n.length_squared() > 0.1 { n } else { Vec3::Y };
        let spread = Vec3::new(
            ((idx as f32) * 1.1).sin() * 0.25,
            0.2 + (idx as f32) * 0.12,
            ((idx as f32) * 1.1).cos() * 0.25,
        );
        let dir = (base_dir + spread).normalize_or_zero();
        let tip = c + dir * (lift * 1.15);
        out.push(Pmi3DCallout {
            face_id: f.id,
            anchor_world: c.to_array(),
            leader_tip_world: tip.to_array(),
            kind: Pmi3DKind::Gdt {
                symbol_code: g.symbol.ascii_code().to_string(),
                tolerance_mm: g.tolerance_mm,
                datum: g.datum.trim().to_uppercase(),
                note: g.note.trim().to_string(),
            },
        });
    }

    out
}

/// Renders live 3D MBD PMI Datum flags and GD&T Feature Control Frames onto `painter`.
pub fn draw_3d_pmi_overlay(
    painter: &egui::Painter,
    viewport_rect: Rect,
    camera: &OrbitCamera,
    callouts: &[Pmi3DCallout],
) {
    let inner = viewport_rect.shrink(8.0);
    let w = viewport_rect.width().max(1.0);
    let h = viewport_rect.height().max(1.0);
    let vp = camera.view_proj(w / h);
    let to_screen = |world: [f32; 3]| -> Option<Pos2> {
        let local = project_world_to_viewport(vp, Vec3::from(world), w, h)?;
        Some(Pos2::new(
            viewport_rect.min.x + local.x,
            viewport_rect.min.y + local.y,
        ))
    };
    for c in callouts {
        let Some(p_anchor) = to_screen(c.anchor_world) else {
            continue;
        };
        let Some(p_tip) = to_screen(c.leader_tip_world) else {
            continue;
        };
        if !inner.contains(p_tip) && !inner.contains(p_anchor) {
            continue;
        }
        match &c.kind {
            Pmi3DKind::Datum { letter } => {
                painter.circle_filled(p_anchor, 3.2_f32, HAINBUCH_RED);
                painter.line_segment([p_anchor, p_tip], Stroke::new(1.3_f32, CAD_NAVY));
                let r = Rect::from_center_size(p_tip, Vec2::splat(20.0));
                painter.rect_filled(
                    r,
                    2.0_f32,
                    Color32::from_rgba_unmultiplied(255, 255, 255, 238),
                );
                painter.rect_stroke(
                    r,
                    2.0_f32,
                    Stroke::new(1.4_f32, HAINBUCH_RED),
                    egui::StrokeKind::Inside,
                );
                painter.text(
                    p_tip,
                    egui::Align2::CENTER_CENTER,
                    letter,
                    FontId::proportional(11.5),
                    HAINBUCH_RED,
                );
            }
            Pmi3DKind::Gdt {
                symbol_code,
                tolerance_mm,
                datum,
                note,
            } => {
                painter.circle_filled(p_anchor, 3.0_f32, CAD_BLUE);
                painter.line_segment([p_anchor, p_tip], Stroke::new(1.2_f32, CAD_BLUE));
                let unit = crate::ui::i18n::active_unit_system();
                let tol_txt = match unit {
                    crate::ui::i18n::UnitSystem::Mm => format!("{tolerance_mm:.3}"),
                    crate::ui::i18n::UnitSystem::Inch => {
                        format!("{:.4} in", unit.display_from_mm(*tolerance_mm))
                    }
                };
                let txt = if datum.is_empty() {
                    format!(" {symbol_code} | {tol_txt} [F{}] ", c.face_id)
                } else {
                    format!(" {symbol_code} | {tol_txt} | {datum} [F{}] ", c.face_id)
                };
                let galley = painter.layout_no_wrap(txt, FontId::proportional(10.5), CAD_NAVY);
                let box_sz = galley.size() + Vec2::new(8.0, 5.0);
                let frame =
                    Rect::from_min_size(Pos2::new(p_tip.x, p_tip.y - box_sz.y * 0.5), box_sz);
                painter.rect_filled(
                    frame,
                    2.0_f32,
                    Color32::from_rgba_unmultiplied(250, 252, 255, 240),
                );
                painter.rect_stroke(
                    frame,
                    2.0_f32,
                    Stroke::new(1.2_f32, CAD_BLUE),
                    egui::StrokeKind::Inside,
                );
                painter.galley(frame.min + Vec2::new(4.0, 2.5), galley, CAD_NAVY);
                if !note.is_empty() {
                    painter.text(
                        Pos2::new(frame.min.x, frame.max.y + 2.0),
                        egui::Align2::LEFT_TOP,
                        note,
                        FontId::proportional(9.0),
                        CAD_NAVY,
                    );
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hainbuch_core::drawing::{DatumTag, GdtCallout};
    use hainbuch_kernel::BrepSolid;

    #[test]
    fn pmi_3d_anchors_map_datums_and_gdt_to_planar_and_cylindrical_faces() {
        let cyl = BrepSolid::make_cylinder(20.0, 40.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        let mesh = cyl.tessellate(0.3, 0.25);
        let mut cfg = DrawingDocument::default();
        cfg.datum_tags.push(DatumTag {
            letter: "A".into(),
            x_mm: 50.0,
            y_mm: 50.0,
            ..Default::default()
        });
        cfg.gdt_callouts.push(GdtCallout {
            symbol: GdtSymbol::Flatness,
            tolerance_mm: 0.02,
            datum: String::new(),
            note: "Stirnflaeche".into(),
            ..Default::default()
        });
        cfg.gdt_callouts.push(GdtCallout {
            symbol: GdtSymbol::Cylindricity,
            tolerance_mm: 0.015,
            datum: "A".into(),
            note: "Mantel".into(),
            ..Default::default()
        });

        let anchors = build_3d_pmi_anchors(&mesh, &cfg);
        assert_eq!(anchors.len(), 3);
        // Cylindricity callout must bind to a cylindrical face!
        let cyl_anchor = &anchors[2];
        let target_face = mesh
            .faces
            .iter()
            .find(|f| f.id == cyl_anchor.face_id)
            .unwrap();
        assert!(
            target_face.is_cylindrical,
            "Cylindricity PMI must anchor to cylindrical face"
        );

        // Unbindable Cylindricity on a pure planar box must NEVER fall back via round-robin to Face #1!
        let pure_box = BrepSolid::make_box([30.0, 20.0, 20.0], [0.0; 3]).unwrap();
        let box_mesh = pure_box.tessellate(0.3, 0.25);
        let mut bad_cfg = DrawingDocument::default();
        bad_cfg.gdt_callouts.push(GdtCallout {
            symbol: GdtSymbol::Cylindricity,
            tolerance_mm: 0.01,
            datum: String::new(),
            note: "Nicht vorhandener Zylinder".into(),
            ..Default::default()
        });
        assert!(
            build_3d_pmi_anchors(&box_mesh, &bad_cfg).is_empty(),
            "Unbindable Cylindricity on pure planar box must be omitted rather than round-robin bound"
        );
    }
}
