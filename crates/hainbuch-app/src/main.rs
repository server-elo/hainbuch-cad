#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]

mod app;
mod autosave;
mod camera;
mod picking;
mod renderer;
mod workspaces;

use app::HainbuchCadApp;
use eframe::egui;
use egui_wgpu::WgpuConfiguration;

fn main() -> eframe::Result<()> {
    env_logger::init();

    let native_options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title("Hainbuch CAD 2.3 - Parametric 3D Mechanical CAD")
            .with_inner_size([1440.0, 900.0])
            .with_min_inner_size([960.0, 620.0]),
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
