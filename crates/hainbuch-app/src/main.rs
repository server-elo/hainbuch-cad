#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

mod app;
mod commands;
mod document;
mod ui;
mod viewport;
mod workspaces;

use app::HainbuchCadApp;
use eframe::egui;
use egui_wgpu::WgpuConfiguration;

fn main() -> eframe::Result<()> {
    env_logger::init();

    let native_options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title(format!(
                "Hainbuch CAD {} - Parametric 3D Mechanical CAD",
                env!("CARGO_PKG_VERSION")
            ))
            .with_inner_size([1480.0, 920.0])
            .with_min_inner_size([1024.0, 640.0]),
        renderer: eframe::Renderer::Wgpu,
        depth_buffer: 32,
        wgpu_options: WgpuConfiguration::default(),
        ..Default::default()
    };

    eframe::run_native(
        "Hainbuch CAD",
        native_options,
        Box::new(|cc| Ok(Box::new(HainbuchCadApp::new(cc)))),
    )
}
