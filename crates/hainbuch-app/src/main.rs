#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]
#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]

mod app;
mod commands;
mod document;
mod ui;
mod viewport;
mod workspaces;

use app::HainbuchCadApp;
use eframe::egui;
use egui_wgpu::WgpuConfiguration;
use std::path::PathBuf;

/// Extracts an optional startup CAD file path from CLI arguments (`argv[1]`),
/// ignoring platform launcher flags such as macOS `-psn_*`.
fn parse_startup_file_arg(args: impl IntoIterator<Item = String>) -> Option<PathBuf> {
    let candidate = args.into_iter().nth(1)?;
    if candidate.is_empty() || candidate.starts_with('-') {
        return None;
    }
    Some(PathBuf::from(candidate))
}

fn main() -> eframe::Result<()> {
    env_logger::init();

    let startup_file = parse_startup_file_arg(std::env::args());

    let native_options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title(format!(
                "Hainbuch CAD {} - Parametric 3D Mechanical CAD",
                env!("CARGO_PKG_VERSION")
            ))
            .with_icon(ui::icons::app_window_icon())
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
        Box::new(move |cc| Ok(Box::new(HainbuchCadApp::new_with_file(cc, startup_file)))),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_startup_file_arg_accepts_paths_and_ignores_flags() {
        assert_eq!(parse_startup_file_arg(["HainbuchCAD".into()]), None);
        assert_eq!(
            parse_startup_file_arg(["HainbuchCAD".into(), "-psn_0_12345".into()]),
            None
        );
        assert_eq!(
            parse_startup_file_arg(["HainbuchCAD".into(), "/tmp/part.hcad".into()]),
            Some(PathBuf::from("/tmp/part.hcad"))
        );
    }
}
