//! Industrial Bottom Status Bar displaying active command/mode, selection counts,
//! BVH acceleration stats, mass/volume/topology, rebuild time, units, and GPU backend.

use crate::commands::PendingFeatureCmd;
use crate::document::DocumentController;
use crate::ui::theme::{CAD_BLUE, CAD_GREEN, HAINBUCH_RED};
use crate::ui::ViewportTool;
use crate::viewport::{MeshBvh, SelectionEngine};
use egui::RichText;

#[allow(clippy::too_many_arguments)]
pub fn draw_status_bar(
    ctx: &egui::Context,
    ctrl: &DocumentController,
    pending_cmd: Option<&PendingFeatureCmd>,
    awaiting_sketch_plane: bool,
    worker_busy_label: Option<&str>,
    tool: ViewportTool,
    selection: &SelectionEngine,
    bvh: &MeshBvh,
    status_toast: &str,
    gpu_backend_name: &str,
) {
    egui::TopBottomPanel::bottom("status_bar_v3")
        .exact_height(26.0)
        .show(ctx, |ui| {
            ui.horizontal(|ui| {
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
                        RichText::new("SKIZZE: Ebene oder Planflaeche waehlen (Esc = Abbrechen)")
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
                    ui.label(RichText::new(mode).strong().small());
                }
                ui.separator();

                if selection.total_count() > 0 {
                    ui.colored_label(
                        CAD_BLUE,
                        RichText::new(format!(
                            "Auswahl: {}F / {}E [{}]",
                            selection.selected_faces.len(),
                            selection.selected_edges.len(),
                            selection.filter.label_de()
                        ))
                        .small()
                        .strong(),
                    );
                    ui.separator();
                }

                ui.label(RichText::new(status_toast).small());

                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.label(
                        RichText::new(format!("GPU: {gpu_backend_name}"))
                            .small()
                            .color(CAD_BLUE),
                    );
                    ui.separator();
                    ui.label(RichText::new("MMGS").strong().small());
                    ui.separator();
                    ui.label(
                        RichText::new(format!(
                            "BVH: {}Δ/{}N",
                            bvh.triangle_count,
                            bvh.node_count()
                        ))
                        .small()
                        .color(CAD_GREEN),
                    );
                    ui.separator();
                    ui.label(
                        RichText::new(format!(
                            "Masse: {:.3} kg | Vol: {:.1} cm³ | {}F / {}E | {:.1} ms",
                            ctrl.mass_grams / 1000.0,
                            ctrl.mass_props.volume_mm3 / 1000.0,
                            ctrl.mass_props.num_faces,
                            ctrl.mass_props.num_edges,
                            ctrl.rebuild_ms,
                        ))
                        .small(),
                    );
                });
            });
        });
}
