#![cfg_attr(not(debug_assertions), windows_subsystem = "windows")]
#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]

mod app;
mod commands;
mod document;
mod startup;
mod ui;
mod viewport;
mod workspaces;

use app::HainbuchCadApp;
use eframe::egui;
use std::process::ExitCode;

fn main() -> ExitCode {
    let (startup_file, allow_multiple_instances) = match startup::parse_cli_args(std::env::args()) {
        Ok(startup::CliAction::Help) => {
            println!("{}", startup::format_help_text());
            return ExitCode::SUCCESS;
        }
        Ok(startup::CliAction::Version) => {
            println!("Hainbuch CAD {}", startup::display_version_long());
            return ExitCode::SUCCESS;
        }
        Ok(startup::CliAction::RunGui {
            startup_file,
            allow_multiple_instances,
        }) => (startup_file, allow_multiple_instances),
        Err(err_msg) => {
            eprintln!("Fehler: {err_msg}");
            return ExitCode::from(2);
        }
    };

    env_logger::init();

    // Keep OS-enforced single-instance lock alive for the full lifetime of `main()`.
    let _instance_guard = startup::SingleInstanceGuard::acquire_default();
    let instance_status = _instance_guard.status().clone();
    if !allow_multiple_instances {
        match &instance_status {
            startup::SingleInstanceStatus::SecondaryRunning {
                existing_pid,
                lock_path,
            } => {
                let pid_note = existing_pid
                    .map(|pid| format!(" (PID {pid})"))
                    .unwrap_or_default();
                eprintln!(
                    "Warnung: Eine weitere Instanz von Hainbuch CAD läuft bereits{pid_note} (Sperrdatei: {}). \
                     Starten Sie mit '--allow-multiple-instances', um mehrere Instanzen bewusst ohne Hinweis zuzulassen.",
                    lock_path.display()
                );
            }
            startup::SingleInstanceStatus::LockUnavailable { reason } => {
                log::warn!("Einzelinstanz-Prüfung nicht verfügbar: {reason}");
            }
            startup::SingleInstanceStatus::Primary => {}
        }
    }

    let native_options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title(startup::window_title_for_doc(None, false))
            .with_icon(ui::icons::app_window_icon())
            .with_inner_size([1480.0, 920.0])
            .with_min_inner_size([1024.0, 640.0]),
        renderer: eframe::Renderer::Wgpu,
        depth_buffer: 32,
        wgpu_options: startup::build_wgpu_configuration(),
        ..Default::default()
    };

    let last_panic = startup::install_graceful_panic_hook();

    let run_outcome = std::panic::catch_unwind(std::panic::AssertUnwindSafe(move || {
        eframe::run_native(
            "Hainbuch CAD",
            native_options,
            Box::new(move |cc| {
                Ok(Box::new(HainbuchCadApp::new_with_startup_options(
                    cc,
                    startup_file,
                    instance_status,
                    allow_multiple_instances,
                )))
            }),
        )
    }));

    match run_outcome {
        Ok(Ok(())) => ExitCode::SUCCESS,
        Ok(Err(err)) => {
            eprintln!("{}", startup::format_startup_error_de(&err.to_string()));
            ExitCode::FAILURE
        }
        Err(panic_payload) => {
            let captured = match last_panic.lock() {
                Ok(guard) => guard.clone(),
                Err(poisoned) => poisoned.into_inner().clone(),
            };
            let raw = captured.unwrap_or_else(|| startup::extract_panic_message(&*panic_payload));
            eprintln!("{}", startup::format_startup_error_de(&raw));
            ExitCode::FAILURE
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    #[test]
    fn cli_entry_delegates_strict_parsing_to_startup_module() {
        assert_eq!(
            startup::parse_cli_args(["hainbuch-cad".into(), "--help".into()]),
            Ok(startup::CliAction::Help)
        );
        assert_eq!(
            startup::parse_cli_args(["hainbuch-cad".into(), "-psn_0_12345".into()]),
            Ok(startup::CliAction::RunGui {
                startup_file: None,
                allow_multiple_instances: false,
            })
        );
        assert_eq!(
            startup::parse_cli_args(["hainbuch-cad".into(), "/tmp/part.hcad".into()]),
            Ok(startup::CliAction::RunGui {
                startup_file: Some(PathBuf::from("/tmp/part.hcad")),
                allow_multiple_instances: false,
            })
        );
    }
}
