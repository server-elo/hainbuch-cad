//! Authentic SOLIDWORKS Bottom Status Bar displaying:
//! - Units (`MMGS (mm)`)
//! - Live 3D cursor world coordinates (`X: ... Y: ... Z: ... mm`)
//! - Selection summary (`Flaeche #4`, `Kante #2`, `Ebene: Vorne`)
//! - Status message / active mode & background job indicator
//! - Compact mass/volume/topology, BVH stats, GPU backend & MCP sync status.

use crate::commands::PendingFeatureCmd;
use crate::document::DocumentController;
use crate::ui::theme::{
    CAD_BLUE, CAD_GREEN, CAD_MUTED, CAD_NAVY, HAINBUCH_RED, SW_BORDER, SW_STATUS_BG,
};
use crate::ui::ViewportTool;
use crate::viewport::{MeshBvh, PlaneTarget, SelectionEngine};
use egui::{Frame, Margin, RichText, Stroke};
use hainbuch_core::threads::{DetectedThread, ThreadDetectionSource};

/// Formats the concise SOLIDWORKS-style selection summary string (strictly ASCII/Latin-1).
pub fn format_selection_summary(
    selection: &SelectionEngine,
    selected_plane: Option<PlaneTarget>,
    plane_label: Option<&str>,
) -> String {
    if let Some(pt) = selected_plane {
        return match pt {
            PlaneTarget::Standard(bp) => format!("Ebene: {}", bp.short_label()),
            PlaneTarget::Feature(fid) => {
                if let Some(lbl) = plane_label {
                    format!("Ebene: {lbl}")
                } else {
                    format!("Ref-Ebene #{fid}")
                }
            }
        };
    }
    if selection.body_selected {
        return "Volumenkoerper (1)".to_string();
    }
    let nf = selection.selected_faces.len();
    let ne = selection.selected_edges.len();
    match (nf, ne) {
        (0, 0) => "Keine".to_string(),
        (1, 0) => format!("Flaeche #{}", selection.selected_faces[0]),
        (0, 1) => format!("Kante #{}", selection.selected_edges[0]),
        (f, 0) => format!("{f} Flaechen"),
        (0, e) => format!("{e} Kanten"),
        (f, e) => format!("{f}F / {e}E"),
    }
}

/// Formats matched thread info for the status bar when a recognized thread face is selected or hovered.
pub fn format_detected_thread_banner(
    threads: &[DetectedThread],
    selection: &SelectionEngine,
) -> Option<String> {
    let active_fid = if selection.primary_face() != 0 {
        selection.primary_face()
    } else if selection.hover_face != 0 {
        selection.hover_face
    } else {
        return None;
    };
    let t = threads.iter().find(|t| t.face_id == active_fid)?;
    let io_tag = if t.is_internal { "Innen" } else { "Aussen" };
    let src_tag = match t.source {
        ThreadDetectionSource::ExplicitFeature => "Feature",
        ThreadDetectionSource::IsoCoreDrillMatch => "Kernloch",
        ThreadDetectionSource::IsoExternalNominalMatch => "Aussen-ISO",
        ThreadDetectionSource::Modeled3DHelix => "3D-Helix",
    };
    let pitch_s = format!("{:.2}", t.pitch_mm)
        .trim_end_matches('0')
        .trim_end_matches('.')
        .replace('.', ",");
    Some(format!(
        "Gewinde erkannt: {} x {} ({io_tag}, {src_tag})",
        t.designation, pitch_s
    ))
}

/// Formats live 3D cursor world coordinates for the status bar.
pub fn format_cursor_coords(cursor_world_pos: Option<[f32; 3]>) -> String {
    if let Some([x, y, z]) = cursor_world_pos {
        format!("X: {x:>6.1}  Y: {y:>6.1}  Z: {z:>6.1} mm")
    } else {
        "X:    --  Y:    --  Z:    -- mm".to_string()
    }
}

#[allow(clippy::too_many_arguments)]
pub fn draw_status_bar(
    ctx: &egui::Context,
    ctrl: &DocumentController,
    pending_cmd: Option<&PendingFeatureCmd>,
    awaiting_sketch_plane: bool,
    worker_busy_label: Option<&str>,
    tool: ViewportTool,
    selection: &SelectionEngine,
    selected_plane: Option<PlaneTarget>,
    selected_plane_label: Option<&str>,
    cursor_world_pos: Option<[f32; 3]>,
    bvh: &MeshBvh,
    status_toast: &str,
    gpu_backend_name: &str,
    mcp_sync_count: u64,
) {
    let status_frame = Frame::NONE
        .fill(SW_STATUS_BG)
        .stroke(Stroke::new(1.0_f32, SW_BORDER))
        .inner_margin(Margin::symmetric(8, 3));

    egui::TopBottomPanel::bottom("status_bar_v4")
        .exact_height(26.0)
        .frame(status_frame)
        .show(ctx, |ui| {
            ui.horizontal(|ui| {
                // 1. Background job indicator OR active mode/command
                if let Some(job_lbl) = worker_busy_label {
                    ui.colored_label(
                        CAD_BLUE,
                        RichText::new(format!("RECHNET: {job_lbl}..."))
                            .strong()
                            .small(),
                    );
                    ui.separator();
                }
                if awaiting_sketch_plane {
                    ui.colored_label(
                        HAINBUCH_RED,
                        RichText::new("SKIZZE: Ebene oder Planflaeche waehlen (Esc)")
                            .strong()
                            .small(),
                    );
                } else if let Some(cmd) = pending_cmd {
                    ui.colored_label(
                        HAINBUCH_RED,
                        RichText::new(format!("BEFEHL: {}", cmd.cmd_type.title_de()))
                            .strong()
                            .small(),
                    );
                } else {
                    let mode = match tool {
                        ViewportTool::Select => "Teile-Modus",
                        ViewportTool::Measure => "MESSMODUS (2 Elemente klicken)",
                    };
                    ui.label(RichText::new(mode).strong().small().color(CAD_NAVY));
                }
                ui.separator();

                // 2. Always-visible Selection Summary
                let sel_txt = format_selection_summary(
                    selection,
                    selected_plane,
                    selected_plane_label,
                );
                let has_sel = selection.total_count() > 0 || selected_plane.is_some();
                ui.label(
                    RichText::new(format!("Auswahl: {sel_txt}"))
                        .small()
                        .strong()
                        .color(if has_sel { HAINBUCH_RED } else { CAD_MUTED }),
                );
                ui.separator();

                if let Some(thread_banner) =
                    format_detected_thread_banner(&ctrl.detected_threads, selection)
                {
                    ui.label(
                        RichText::new(thread_banner)
                            .small()
                            .strong()
                            .color(CAD_BLUE),
                    );
                    ui.separator();
                }

                // 3. Status message / toast
                ui.label(RichText::new(status_toast).small().color(CAD_NAVY));

                // Right-aligned SOLIDWORKS telemetry strip:
                // Units (MMGS (mm)) | Live 3D Cursor XYZ | Mass/Vol | BVH | GPU | MCP
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    // Always-visible Units readout at far right (classic SOLIDWORKS position!)
                    ui.label(
                        RichText::new("MMGS (mm)")
                            .strong()
                            .small()
                            .color(CAD_NAVY),
                    );
                    ui.separator();

                    // Always-visible Live 3D Cursor World Coordinates
                    let coord_txt = format_cursor_coords(cursor_world_pos);
                    ui.label(
                        RichText::new(coord_txt)
                            .monospace()
                            .small()
                            .color(if cursor_world_pos.is_some() {
                                CAD_BLUE
                            } else {
                                CAD_MUTED
                            }),
                    );
                    ui.separator();

                    let mcp_lbl = if mcp_sync_count > 0 {
                        format!("MCP ({mcp_sync_count})")
                    } else {
                        "MCP".to_string()
                    };
                    ui.label(
                        RichText::new(mcp_lbl)
                            .small()
                            .strong()
                            .color(CAD_GREEN),
                    );
                    ui.separator();

                    ui.label(
                        RichText::new(format!("GPU: {gpu_backend_name}"))
                            .small()
                            .color(CAD_MUTED),
                    );
                    ui.separator();

                    ui.label(
                        RichText::new(format!(
                            "BVH: {}Tri/{}N",
                            bvh.triangle_count,
                            bvh.node_count()
                        ))
                        .small()
                        .color(CAD_GREEN),
                    );
                    ui.separator();

                    ui.label(
                        RichText::new(format!(
                            "{:.3} kg | {:.1} cm³ | {}F/{}E | {:.1} ms",
                            ctrl.mass_grams / 1000.0,
                            ctrl.mass_props.volume_mm3 / 1000.0,
                            ctrl.mass_props.num_faces,
                            ctrl.mass_props.num_edges,
                            ctrl.rebuild_ms,
                        ))
                        .small()
                        .color(CAD_NAVY),
                    );
                });
            });
        });
}

#[cfg(test)]
mod tests {
    use super::*;
    use hainbuch_core::BasePlane;

    #[test]
    fn selection_summary_formats_face_edge_plane_and_body_cleanly() {
        let mut sel = SelectionEngine::default();
        assert_eq!(format_selection_summary(&sel, None, None), "Keine");

        sel.selected_faces = vec![4];
        assert_eq!(format_selection_summary(&sel, None, None), "Flaeche #4");

        sel.selected_faces.clear();
        sel.selected_edges = vec![2];
        assert_eq!(format_selection_summary(&sel, None, None), "Kante #2");

        assert_eq!(
            format_selection_summary(&sel, Some(PlaneTarget::Standard(BasePlane::Front)), None),
            "Ebene: Vorne"
        );

        sel.selected_edges.clear();
        sel.body_selected = true;
        assert_eq!(format_selection_summary(&sel, None, None), "Volumenkoerper (1)");
    }

    #[test]
    fn cursor_coords_formatter_handles_some_and_none() {
        let s = format_cursor_coords(Some([12.5, -3.2, 40.0]));
        assert!(s.contains("12.5") && s.contains("-3.2") && s.contains("40.0") && s.ends_with("mm"));
        let empty = format_cursor_coords(None);
        assert!(empty.contains("X:") && empty.contains("Y:") && empty.contains("Z:") && empty.ends_with("mm"));
    }

    #[test]
    fn detected_thread_banner_formats_recognized_internal_m8() {
        let mut t = DetectedThread::explicit(
            9,
            "M8",
            8.0,
            1.25,
            6.8,
            15.0,
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 1.0],
            true,
            false,
            false,
        );
        t.source = ThreadDetectionSource::IsoCoreDrillMatch;
        let mut sel = SelectionEngine::default();
        assert!(format_detected_thread_banner(&[t.clone()], &sel).is_none());

        sel.selected_faces = vec![9];
        assert_eq!(
            format_detected_thread_banner(&[t], &sel).as_deref(),
            Some("Gewinde erkannt: M8 x 1,25 (Innen, Kernloch)")
        );
    }
}
