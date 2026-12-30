//! Desktop startup, authoritative version metadata, strict CLI argument parsing,
//! OS-enforced single-instance guard, safe `wgpu` configuration, and localized German
//! startup/panic diagnostics (Cycle 19C3 / `v19.25.7-Kandidat`).

use egui_wgpu::{WgpuConfiguration, WgpuSetup, WgpuSetupCreateNew};
use std::any::Any;
use std::fs::{File, OpenOptions, TryLockError};
use std::io::{Read, Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};

/// Authoritative engineering cycle tag for this desktop build.
pub const APP_CYCLE_TAG: &str = "19C3";

/// Authoritative pre-release candidate identifier (kept distinct from `Cargo.toml` `19.4.0`).
pub const APP_CANDIDATE_VERSION: &str = "v19.25.7-Kandidat";

/// Short display version string: `"19.4.0 (19C3)"`.
pub fn display_version_short() -> String {
    format!("{} ({})", env!("CARGO_PKG_VERSION"), APP_CYCLE_TAG)
}

/// Full display version string: `"19.4.0 (Zyklus 19C3 / v19.25.7-Kandidat)"`.
pub fn display_version_long() -> String {
    format!(
        "{} (Zyklus {} / {})",
        env!("CARGO_PKG_VERSION"),
        APP_CYCLE_TAG,
        APP_CANDIDATE_VERSION
    )
}

/// Formats a clean German desktop window title including `Hainbuch CAD 19.4.0 (19C3)`,
/// optional active document name, and `" *"` when unsaved changes exist.
pub fn window_title_for_doc(doc_name: Option<&str>, dirty: bool) -> String {
    let base = format!("Hainbuch CAD {}", display_version_short());
    let dirty_suffix = if dirty { " *" } else { "" };
    match doc_name.map(str::trim).filter(|name| !name.is_empty()) {
        Some(name) => format!("{base} — {name}{dirty_suffix}"),
        None => format!("{base}{dirty_suffix} — Parametrisches 3D-CAD"),
    }
}

/// Parsed top-level CLI action for `hainbuch-cad`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CliAction {
    Help,
    Version,
    RunGui {
        startup_file: Option<PathBuf>,
        allow_multiple_instances: bool,
    },
}

/// Matches the exact macOS Finder / LaunchServices process-serial-number argument `-psn_<digits_and_underscores>`.
fn is_macos_psn_flag(arg: &str) -> bool {
    arg.strip_prefix("-psn_").is_some_and(|rest| {
        !rest.is_empty() && rest.bytes().all(|b| b.is_ascii_digit() || b == b'_')
    })
}

/// Strictly parses desktop CLI arguments (`argv[0]` is skipped as program name).
///
/// - `-h` / `--help` -> `Ok(CliAction::Help)`
/// - `-V` / `--version` -> `Ok(CliAction::Version)`
/// - `--allow-multiple-instances` -> permits starting a second desktop instance without warning
/// - `-psn_*` -> ignored cleanly (macOS Finder launcher argument)
/// - `--` -> treats all following arguments as literal file paths (allows leading `-`)
/// - Any other flag starting with `-` -> `Err` with clear German message naming the exact flag
/// - More than one positional file argument -> `Err` with clear German message
pub fn parse_cli_args(args: impl IntoIterator<Item = String>) -> Result<CliAction, String> {
    let mut iter = args.into_iter();
    let _program = iter.next();

    let mut after_double_dash = false;
    let mut startup_file: Option<PathBuf> = None;
    let mut allow_multiple_instances = false;

    for arg in iter {
        if !after_double_dash {
            match arg.as_str() {
                "-h" | "--help" => return Ok(CliAction::Help),
                "-V" | "--version" => return Ok(CliAction::Version),
                "--allow-multiple-instances" => {
                    allow_multiple_instances = true;
                    continue;
                }
                "--" => {
                    after_double_dash = true;
                    continue;
                }
                other if is_macos_psn_flag(other) => {
                    continue;
                }
                other if other.starts_with('-') => {
                    return Err(format!(
                        "Unbekannte Option '{other}'. Verwenden Sie '--help' für alle gültigen Optionen."
                    ));
                }
                _ => {}
            }
        }

        if arg.is_empty() {
            return Err(
                "Leerer Dateipfad als Argument übergeben. Verwenden Sie '--help' für die korrekte Verwendung."
                    .to_string(),
            );
        }

        if startup_file.is_some() {
            return Err(format!(
                "Zu viele Eingabedateien angegeben ('{arg}'). Es kann nur eine Datei beim Start geöffnet werden. Verwenden Sie '--help' für weitere Hinweise."
            ));
        }

        startup_file = Some(PathBuf::from(arg));
    }

    Ok(CliAction::RunGui {
        startup_file,
        allow_multiple_instances,
    })
}

/// Formats the localized German CLI usage text for `-h` / `--help`.
pub fn format_help_text() -> String {
    format!(
        "Hainbuch CAD {version}\n\
Parametrisches 3D-CAD- und Engineering-System\n\
\n\
VERWENDUNG:\n\
\x20\x20\x20\x20hainbuch-cad [OPTIONEN] [--] [DATEI]\n\
\n\
OPTIONEN:\n\
\x20\x20\x20\x20-h, --help                    Diese Hilfe anzeigen und beenden\n\
\x20\x20\x20\x20-V, --version                 Versions- und Zyklusinformationen anzeigen und beenden\n\
\x20\x20\x20\x20--allow-multiple-instances    Mehrere Instanzen ohne Warnhinweis erlauben\n\
\x20\x20\x20\x20--                            Alle nachfolgenden Argumente als literalen Dateipfad behandeln\n\
\n\
UNTERSTÜTZTE DATEIFORMATE:\n\
\x20\x20\x20\x20.hcad, .hcpart                Hainbuch Bauteil-Dokument\n\
\x20\x20\x20\x20.hcproj                       Portables Hainbuch Projektpaket (ZIP, SHA-256-geprüft)\n\
\x20\x20\x20\x20.hcasm                        Hainbuch Baugruppen-Dokument\n\
\x20\x20\x20\x20.hcdrw                        Technische Zeichnung (2D-Zeichnungsableitung)\n\
\x20\x20\x20\x20.step, .stp                   ISO 10303 STEP (AP214 / AP242)\n\
\x20\x20\x20\x20.iges, .igs                   IGES CAD-Austauschformat\n\
\x20\x20\x20\x20.brep, .brp                   OpenCASCADE B-Rep-Format\n\
\x20\x20\x20\x20.stl                          Wasserdichtes STL-Dreiecksnetz\n",
        version = display_version_long()
    )
}

/// Checks whether a lowercase diagnostic string references a shared library extension
/// (`.so`, `.so.1`, `.dylib`, `.dll`) without false positives on ordinary words.
fn contains_shared_lib_extension(lower: &str) -> bool {
    let bytes = lower.as_bytes();
    for ext in [".so", ".dylib", ".dll"] {
        let ext_len = ext.len();
        let mut search_start = 0usize;
        while let Some(rel_idx) = lower[search_start..].find(ext) {
            let idx = search_start + rel_idx;
            let after = idx + ext_len;
            let boundary_ok = after >= bytes.len()
                || matches!(
                    bytes[after],
                    b'.' | b':' | b' ' | b'\'' | b'"' | b')' | b']' | b',' | b';' | b'\n' | b'\r'
                );
            if boundary_ok {
                return true;
            }
            search_start = after;
        }
    }
    false
}

/// Converts a raw `eframe`/`wgpu`/`winit`/driver/panic startup error into a clear, actionable,
/// purely German diagnostic message (avoiding raw unformatted panic crashes).
pub fn format_startup_error_de(raw: &str) -> String {
    let trimmed = raw.trim();
    let concise_raw = if trimmed.is_empty() {
        "Unbekannter Initialisierungsfehler".to_string()
    } else {
        trimmed
            .lines()
            .map(str::trim)
            .filter(|line| !line.is_empty())
            .take(4)
            .collect::<Vec<_>>()
            .join(" | ")
    };
    let lower = concise_raw.to_ascii_lowercase();

    let is_missing_library = lower.contains("cannot open shared object")
        || lower.contains("error while loading shared libraries")
        || lower.contains("library not loaded")
        || lower.contains("dlopen")
        || lower.contains("libgtk")
        || lower.contains("libgl")
        || lower.contains("libegl")
        || lower.contains("libxkbcommon")
        || contains_shared_lib_extension(&lower);

    if is_missing_library {
        return format!(
            "Hainbuch CAD konnte nicht gestartet werden (erforderliche Systembibliothek fehlt).\n\
             Ursache: Eine benötigte Grafik- oder Desktop-Laufzeitbibliothek konnte nicht geladen werden.\n\
             Abhilfe:\n\
             - Installieren Sie die fehlenden Systembibliotheken (z. B. unter Linux: libgtk-3-0, libxkbcommon0, libegl1, libgl1, libvulkan1).\n\
             - Prüfen Sie die Bibliotheks-Suchpfade (LD_LIBRARY_PATH / DYLD_LIBRARY_PATH).\n\
             Technische Details: {concise_raw}"
        );
    }

    let is_missing_display = lower.contains("wayland_display")
        || lower.contains("open display")
        || lower.contains("no display")
        || lower.contains("display environment")
        || lower.contains("display is not set")
        || lower.contains("display not set")
        || lower.contains("wayland")
        || lower.contains("x11")
        || lower.contains("event loop")
        || lower.contains("eventloop")
        || lower.contains("xcb")
        || lower.contains("no monitors")
        || raw.contains("DISPLAY");

    if is_missing_display {
        return format!(
            "Hainbuch CAD konnte nicht gestartet werden (keine grafische Sitzung gefunden).\n\
             Ursache: Es wurde kein aktiver Grafik- bzw. Display-Server (X11/Wayland) erkannt.\n\
             Abhilfe:\n\
             - Starten Sie Hainbuch CAD innerhalb einer aktiven Desktop-Sitzung und prüfen Sie DISPLAY bzw. WAYLAND_DISPLAY.\n\
             - In einer Headless-/Server-Umgebung können Sie testweise 'xvfb-run hainbuch-cad' verwenden.\n\
             Technische Details: {concise_raw}"
        );
    }

    let is_gpu_or_vulkan = lower.contains("nosuitableadapter")
        || lower.contains("no suitable adapter")
        || lower.contains("request_adapter")
        || lower.contains("vulkan")
        || lower.contains("wgpu")
        || lower.contains("adapter")
        || lower.contains("surface")
        || lower.contains("swapchain")
        || lower.contains("metal")
        || lower.contains("dx12")
        || lower.contains("opengl")
        || lower.contains("gpu");

    if is_gpu_or_vulkan {
        return format!(
            "Hainbuch CAD konnte nicht gestartet werden (keine geeignete GPU-/Vulkan-Grafik gefunden).\n\
             Ursache: Der Grafiktreiber oder ein kompatibler Vulkan-/OpenGL-/Metal-Adapter konnte nicht initialisiert werden.\n\
             Abhilfe:\n\
             - Aktualisieren oder installieren Sie den GPU-/Vulkan-Treiber (unter Linux z. B. 'libvulkan1' und 'mesa-vulkan-drivers').\n\
             - Falls keine Hardware-GPU verfügbar ist, starten Sie mit 'WGPU_BACKEND=gl' oder dem Software-Renderer 'lavapipe'.\n\
             Technische Details: {concise_raw}"
        );
    }

    format!(
        "Hainbuch CAD konnte nicht gestartet werden.\n\
         Ursache: Während der Initialisierung der grafischen Oberfläche ist ein unerwarteter Fehler aufgetreten.\n\
         Abhilfe:\n\
         - Starten Sie das Programm mit gesetztem 'RUST_LOG=info' für detaillierte Startprotokolle.\n\
         - Prüfen Sie Grafiktreiber, Display-Sitzung und Benutzerrechte.\n\
         Technische Details: {concise_raw}"
    )
}

/// Extracts a human-readable string from a `std::panic::catch_unwind` payload without panicking.
pub fn extract_panic_message(payload: &(dyn Any + Send)) -> String {
    if let Some(msg) = payload.downcast_ref::<&str>() {
        (*msg).to_string()
    } else if let Some(msg) = payload.downcast_ref::<String>() {
        msg.clone()
    } else {
        "Unbekannter Absturz während des Programmstarts".to_string()
    }
}

/// Installs a graceful panic hook before `eframe::run_native` that captures panic details cleanly
/// for localized startup reporting instead of dumping raw Rust backtrace jargon to the user.
pub fn install_graceful_panic_hook() -> Arc<Mutex<Option<String>>> {
    let last_panic: Arc<Mutex<Option<String>>> = Arc::new(Mutex::new(None));
    let capture_slot = Arc::clone(&last_panic);
    std::panic::set_hook(Box::new(move |info| {
        let payload_msg = if let Some(s) = info.payload().downcast_ref::<&str>() {
            (*s).to_string()
        } else if let Some(s) = info.payload().downcast_ref::<String>() {
            s.clone()
        } else {
            "Interner Laufzeitfehler".to_string()
        };
        let detail = match info.location() {
            Some(loc) => format!("{payload_msg} ({}:{})", loc.file(), loc.line()),
            None => payload_msg,
        };
        log::error!("Abgefangener Start-/Laufzeitfehler: {detail}");
        match capture_slot.lock() {
            Ok(mut guard) => *guard = Some(detail),
            Err(poisoned) => *poisoned.into_inner() = Some(detail),
        }
    }));
    last_panic
}

/// Builds a resilient `WgpuConfiguration` that prefers hardware GPUs (`DiscreteGpu` > `IntegratedGpu`)
/// while gracefully falling back to virtual or software adapters (e.g. `lavapipe` / WARP) when no
/// dedicated hardware GPU is available, and clamps requested texture limits to the adapter's capabilities.
pub fn build_wgpu_configuration() -> WgpuConfiguration {
    let create_new = WgpuSetupCreateNew {
        native_adapter_selector: Some(Arc::new(|adapters, surface| {
            let mut compatible: Vec<(u8, u8, &wgpu::Adapter)> = adapters
                .iter()
                .filter(|adapter| surface.is_none_or(|surf| adapter.is_surface_supported(surf)))
                .map(|adapter| {
                    let info = adapter.get_info();
                    let device_rank = match info.device_type {
                        wgpu::DeviceType::DiscreteGpu => 0,
                        wgpu::DeviceType::IntegratedGpu => 1,
                        wgpu::DeviceType::VirtualGpu => 2,
                        wgpu::DeviceType::Other => 3,
                        wgpu::DeviceType::Cpu => 4,
                    };
                    let backend_rank = match info.backend {
                        wgpu::Backend::Metal | wgpu::Backend::Vulkan | wgpu::Backend::Dx12 => 0,
                        wgpu::Backend::Gl => 1,
                        _ => 2,
                    };
                    (device_rank, backend_rank, adapter)
                })
                .collect();

            compatible.sort_by_key(|(dev_rank, backend_rank, _)| (*dev_rank, *backend_rank));

            if let Some((_, _, best)) = compatible.first() {
                let info = best.get_info();
                log::info!(
                    "Gewählter Grafikadapter: '{}' ({:?}, {:?})",
                    info.name,
                    info.device_type,
                    info.backend
                );
                Ok((*best).clone())
            } else {
                Err(
                    "NoSuitableAdapter: Kein kompatibler GPU-, Vulkan- oder Software-Grafikadapter gefunden."
                        .to_string(),
                )
            }
        })),
        device_descriptor: Arc::new(|adapter| {
            let adapter_limits = adapter.limits();
            let base_limits = if adapter.get_info().backend == wgpu::Backend::Gl {
                wgpu::Limits::downlevel_webgl2_defaults()
            } else {
                wgpu::Limits::default()
            };
            let max_tex_2d = adapter_limits
                .max_texture_dimension_2d
                .clamp(base_limits.max_texture_dimension_2d.min(2048), 8192);

            wgpu::DeviceDescriptor {
                label: Some("Hainbuch CAD wgpu device"),
                required_features: wgpu::Features::default(),
                required_limits: wgpu::Limits {
                    max_texture_dimension_2d: max_tex_2d,
                    ..base_limits
                },
                memory_hints: wgpu::MemoryHints::default(),
            }
        }),
        ..WgpuSetupCreateNew::default()
    };

    WgpuConfiguration {
        wgpu_setup: WgpuSetup::CreateNew(create_new),
        ..WgpuConfiguration::default()
    }
}

/// Outcome of acquiring the OS-enforced desktop single-instance lock.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SingleInstanceStatus {
    /// This process holds the exclusive OS lock as the primary desktop instance.
    Primary,
    /// Another live desktop instance currently holds the OS lock.
    SecondaryRunning {
        existing_pid: Option<u32>,
        lock_path: PathBuf,
    },
    /// The lockfile could not be opened or locked due to an OS/filesystem error.
    LockUnavailable { reason: String },
}

/// Race-free OS-enforced single-instance guard backed by `std::fs::File::try_lock()`.
///
/// The lock is automatically released by the operating system kernel on normal exit OR `SIGKILL`
/// (zero stale lockfiles). The lockfile itself is intentionally never unlinked on drop to prevent
/// Unix inode-replacement races between concurrent startups.
pub struct SingleInstanceGuard {
    status: SingleInstanceStatus,
    lock_file: Option<File>,
}

impl SingleInstanceGuard {
    /// Default process lockfile path inside the system temporary directory.
    pub fn default_lock_path() -> PathBuf {
        std::env::temp_dir().join("hainbuch-cad-instance.lock")
    }

    /// Acquires the single-instance lock at [`Self::default_lock_path`].
    pub fn acquire_default() -> Self {
        Self::acquire_at(&Self::default_lock_path())
    }

    /// Acquires the single-instance lock at an explicit `path` (supports isolated testing).
    pub fn acquire_at(path: &Path) -> Self {
        if let Some(parent) = path.parent() {
            if !parent.as_os_str().is_empty() {
                if let Err(err) = std::fs::create_dir_all(parent) {
                    return Self {
                        status: SingleInstanceStatus::LockUnavailable {
                            reason: format!(
                                "Sperrverzeichnis '{}' konnte nicht erstellt werden: {err}",
                                parent.display()
                            ),
                        },
                        lock_file: None,
                    };
                }
            }
        }

        // Open WITHOUT truncating so a secondary instance never erases the primary PID before locking.
        let mut file = match OpenOptions::new()
            .read(true)
            .write(true)
            .create(true)
            .truncate(false)
            .open(path)
        {
            Ok(f) => f,
            Err(err) => {
                return Self {
                    status: SingleInstanceStatus::LockUnavailable {
                        reason: format!(
                            "Sperrdatei '{}' konnte nicht geöffnet werden: {err}",
                            path.display()
                        ),
                    },
                    lock_file: None,
                };
            }
        };

        match file.try_lock() {
            Ok(()) => {
                let _ = file.set_len(0);
                let _ = file.seek(SeekFrom::Start(0));
                let _ = writeln!(file, "{}", std::process::id());
                let _ = file.flush();
                Self {
                    status: SingleInstanceStatus::Primary,
                    lock_file: Some(file),
                }
            }
            Err(TryLockError::WouldBlock) => {
                let existing_pid = read_pid_from_file(&mut file);
                Self {
                    status: SingleInstanceStatus::SecondaryRunning {
                        existing_pid,
                        lock_path: path.to_path_buf(),
                    },
                    lock_file: None,
                }
            }
            Err(TryLockError::Error(err)) => Self {
                status: SingleInstanceStatus::LockUnavailable {
                    reason: format!("Dateisperre für '{}' fehlgeschlagen: {err}", path.display()),
                },
                lock_file: None,
            },
        }
    }

    /// Returns the observed single-instance acquisition status.
    pub fn status(&self) -> &SingleInstanceStatus {
        &self.status
    }

    /// Returns `true` iff this process holds the primary instance lock.
    #[allow(dead_code)]
    pub fn is_primary(&self) -> bool {
        matches!(self.status, SingleInstanceStatus::Primary)
    }
}

impl Drop for SingleInstanceGuard {
    fn drop(&mut self) {
        if let Some(file) = self.lock_file.take() {
            let _ = file.unlock();
        }
    }
}

fn read_pid_from_file(file: &mut File) -> Option<u32> {
    if file.seek(SeekFrom::Start(0)).is_err() {
        return None;
    }
    let mut buf = String::new();
    if file.read_to_string(&mut buf).is_err() {
        return None;
    }
    buf.trim().parse::<u32>().ok()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn argv(items: &[&str]) -> Vec<String> {
        items.iter().map(|s| (*s).to_string()).collect()
    }

    #[test]
    fn version_constants_and_window_title_match_cycle_19c3() {
        assert_eq!(APP_CYCLE_TAG, "19C3");
        assert_eq!(APP_CANDIDATE_VERSION, "v19.25.7-Kandidat");
        assert_eq!(display_version_short(), "19.4.0 (19C3)");
        assert_eq!(
            display_version_long(),
            "19.4.0 (Zyklus 19C3 / v19.25.7-Kandidat)"
        );

        let default_title = window_title_for_doc(None, false);
        assert!(default_title.contains("Hainbuch CAD 19.4.0 (19C3)"));
        assert!(!default_title.contains(" *"));

        let clean_doc = window_title_for_doc(Some("Spannflansch_DN110"), false);
        assert!(clean_doc.contains("Hainbuch CAD 19.4.0 (19C3)"));
        assert!(clean_doc.contains("Spannflansch_DN110"));
        assert!(!clean_doc.contains(" *"));

        let dirty_doc = window_title_for_doc(Some("Spannflansch_DN110"), true);
        assert!(dirty_doc.contains("Hainbuch CAD 19.4.0 (19C3)"));
        assert!(dirty_doc.contains("Spannflansch_DN110 *"));
    }

    #[test]
    fn parse_cli_args_handles_help_version_flags_umlauts_and_errors() {
        assert_eq!(
            parse_cli_args(argv(&["hainbuch-cad", "--help"])),
            Ok(CliAction::Help)
        );
        assert_eq!(
            parse_cli_args(argv(&["hainbuch-cad", "-h"])),
            Ok(CliAction::Help)
        );
        assert_eq!(
            parse_cli_args(argv(&["hainbuch-cad", "--version"])),
            Ok(CliAction::Version)
        );
        assert_eq!(
            parse_cli_args(argv(&["hainbuch-cad", "-V"])),
            Ok(CliAction::Version)
        );

        assert_eq!(
            parse_cli_args(argv(&["hainbuch-cad"])),
            Ok(CliAction::RunGui {
                startup_file: None,
                allow_multiple_instances: false,
            })
        );
        assert_eq!(
            parse_cli_args(argv(&["hainbuch-cad", "-psn_0_999"])),
            Ok(CliAction::RunGui {
                startup_file: None,
                allow_multiple_instances: false,
            })
        );
        assert_eq!(
            parse_cli_args(argv(&[
                "hainbuch-cad",
                "-psn_0_999",
                "--allow-multiple-instances",
                "/tmp/Spannfutter Größe/Spannfutter_Größe_ÄÖÜ.hcad"
            ])),
            Ok(CliAction::RunGui {
                startup_file: Some(PathBuf::from(
                    "/tmp/Spannfutter Größe/Spannfutter_Größe_ÄÖÜ.hcad"
                )),
                allow_multiple_instances: true,
            })
        );
        assert_eq!(
            parse_cli_args(argv(&["hainbuch-cad", "--", "-dash.hcad"])),
            Ok(CliAction::RunGui {
                startup_file: Some(PathBuf::from("-dash.hcad")),
                allow_multiple_instances: false,
            })
        );

        // Unknown flags MUST fail with exact flag name + --help hint and NEVER swallow files!
        let err_bogus = parse_cli_args(argv(&["hainbuch-cad", "--bogus"]))
            .expect_err("--bogus must be rejected");
        assert!(err_bogus.contains("--bogus"));
        assert!(err_bogus.contains("--help"));

        let err_bogus_with_file = parse_cli_args(argv(&["hainbuch-cad", "--bogus", "part.hcad"]))
            .expect_err("--bogus part.hcad must NOT swallow file");
        assert!(err_bogus_with_file.contains("--bogus"));
        assert!(err_bogus_with_file.contains("--help"));

        let err_short =
            parse_cli_args(argv(&["hainbuch-cad", "-x"])).expect_err("-x must be rejected");
        assert!(err_short.contains("-x"));
        assert!(err_short.contains("--help"));

        let err_multi = parse_cli_args(argv(&["hainbuch-cad", "a.hcad", "b.hcad"]))
            .expect_err("two positional files must be rejected");
        assert!(err_multi.contains("b.hcad"));
        assert!(err_multi.contains("--help"));

        let help = format_help_text();
        for token in [
            "19.4.0",
            "19C3",
            "-h, --help",
            "-V, --version",
            "--allow-multiple-instances",
            ".hcad",
            ".hcproj",
            ".hcasm",
            ".hcdrw",
            ".step",
            ".stp",
            ".iges",
            ".igs",
            ".brep",
            ".stl",
        ] {
            assert!(
                help.contains(token),
                "help text missing expected token '{token}'"
            );
        }
    }

    #[test]
    fn single_instance_guard_enforces_primary_secondary_and_drop_release() {
        let lock_path = std::env::temp_dir().join(format!(
            "hainbuch_test_single_instance_{}_{}.lock",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .map(|d| d.as_nanos())
                .unwrap_or(0)
        ));

        let primary = SingleInstanceGuard::acquire_at(&lock_path);
        assert_eq!(primary.status(), &SingleInstanceStatus::Primary);
        assert!(primary.is_primary());

        // Second acquisition while primary is alive must observe SecondaryRunning with current PID!
        let secondary = SingleInstanceGuard::acquire_at(&lock_path);
        assert!(!secondary.is_primary());
        match secondary.status() {
            SingleInstanceStatus::SecondaryRunning {
                existing_pid,
                lock_path: reported_path,
            } => {
                assert_eq!(*existing_pid, Some(std::process::id()));
                assert_eq!(reported_path, &lock_path);
            }
            other => panic!("expected SecondaryRunning, got {other:?}"),
        }
        drop(secondary);

        // Dropping primary releases the OS lock immediately -> next acquisition becomes Primary!
        drop(primary);
        let reacquired = SingleInstanceGuard::acquire_at(&lock_path);
        assert_eq!(reacquired.status(), &SingleInstanceStatus::Primary);
        assert!(reacquired.is_primary());
        drop(reacquired);

        let _ = std::fs::remove_file(&lock_path);
    }

    #[test]
    fn format_startup_error_de_classifies_gpu_display_shared_lib_and_panic() {
        let gpu_msg = format_startup_error_de(
            "WgpuError::NoSuitableAdapterFound: vulkan surface init failed",
        );
        assert!(gpu_msg.contains("Hainbuch CAD konnte nicht gestartet werden"));
        assert!(gpu_msg.contains("libvulkan1"));
        assert!(gpu_msg.contains("mesa-vulkan-drivers"));
        assert!(gpu_msg.contains("WGPU_BACKEND=gl"));
        assert!(gpu_msg.contains("lavapipe"));

        let display_msg = format_startup_error_de(
            "EventLoopError: Failed to open display (DISPLAY / WAYLAND_DISPLAY not set)",
        );
        assert!(display_msg.contains("grafische Sitzung"));
        assert!(display_msg.contains("DISPLAY"));
        assert!(display_msg.contains("WAYLAND_DISPLAY"));
        assert!(display_msg.contains("xvfb-run"));

        let lib_msg = format_startup_error_de(
            "libgtk-3.so.0: cannot open shared object file: No such file or directory",
        );
        assert!(lib_msg.contains("Systembibliothek"));
        assert!(lib_msg.contains("libgtk-3-0"));

        let panic_msg = format_startup_error_de("unexpected internal state failure");
        assert!(panic_msg.contains("Hainbuch CAD konnte nicht gestartet werden"));
        assert!(panic_msg.contains("unexpected internal state failure"));

        assert_eq!(extract_panic_message(&"static panic"), "static panic");
        assert_eq!(
            extract_panic_message(&"owned panic".to_string()),
            "owned panic"
        );
        assert!(extract_panic_message(&42u32).contains("Unbekannter Absturz"));

        let wgpu_cfg = build_wgpu_configuration();
        match wgpu_cfg.wgpu_setup {
            WgpuSetup::CreateNew(setup) => {
                assert!(
                    setup.native_adapter_selector.is_some(),
                    "safe fallback adapter selector must be installed"
                );
            }
            WgpuSetup::Existing(_) => panic!("expected WgpuSetup::CreateNew"),
        }

        // Acquiring lock on a directory path must return LockUnavailable without panicking
        let dir_guard = SingleInstanceGuard::acquire_at(&std::env::temp_dir());
        assert!(
            matches!(
                dir_guard.status(),
                SingleInstanceStatus::LockUnavailable { .. }
            ),
            "expected LockUnavailable on directory, got {:?}",
            dir_guard.status()
        );
    }
}
