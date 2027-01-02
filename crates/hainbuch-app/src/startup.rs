//! Desktop startup, single-source version re-exports from `hainbuch_core::version`, strict CLI
//! argument parsing, OS-enforced single-instance guard, safe `wgpu` configuration, and localized
//! German startup/panic diagnostics.

use egui_wgpu::{WgpuConfiguration, WgpuSetup, WgpuSetupCreateNew};
use std::any::Any;
use std::fs::{File, OpenOptions, TryLockError};
use std::io::{Read, Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};

pub use hainbuch_core::version::{
    default_startup_ready_toast, display_version_about_subtitle, display_version_about_title,
    display_version_badge, display_version_badge_compact, display_version_long,
    display_version_short, window_title_for_doc, CANDIDATE_VERSION as APP_CANDIDATE_VERSION,
    CARGO_VERSION as APP_CARGO_VERSION, CYCLE_TAG as APP_CYCLE_TAG,
};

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
pub(crate) mod version_ssot_test_support {
    use std::path::PathBuf;

    #[derive(Debug, Clone, PartialEq, Eq)]
    pub(crate) struct DeclaredCandidateMetadata {
        pub latest_github_release: String,
        pub cargo_version: String,
        pub cycle_tag: String,
        pub candidate_version: String,
    }

    impl DeclaredCandidateMetadata {
        pub(crate) fn expected_short(&self) -> String {
            format!("{} ({})", self.cargo_version, self.cycle_tag)
        }

        pub(crate) fn expected_long(&self) -> String {
            format!(
                "{} (Zyklus {} / {})",
                self.cargo_version, self.cycle_tag, self.candidate_version
            )
        }

        pub(crate) fn expected_cli_version_line(&self) -> String {
            format!("Hainbuch CAD {}", self.expected_long())
        }

        pub(crate) fn expected_window_title_prefix(&self) -> String {
            format!("Hainbuch CAD {}", self.expected_short())
        }

        pub(crate) fn expected_ribbon_badge_full(&self) -> String {
            format!("HAINBUCH CAD {} ({})", self.cargo_version, self.cycle_tag)
        }

        pub(crate) fn expected_ribbon_badge_compact(&self) -> String {
            format!("HAINBUCH {}", self.cycle_tag)
        }

        pub(crate) fn expected_about_title(&self) -> String {
            format!(
                "HAINBUCH CAD v{} (Zyklus {} / {})",
                self.cargo_version, self.cycle_tag, self.candidate_version
            )
        }

        pub(crate) fn expected_about_subtitle(&self) -> String {
            format!(
                "Cargo-Basis: {} | Entwicklungsstand: Zyklus {} (nicht veröffentlicht)",
                self.cargo_version, self.cycle_tag
            )
        }
    }

    #[derive(Debug, Clone)]
    pub(crate) struct VersionSurfaceSnapshot<'a> {
        pub cli_version_line: &'a str,
        pub cli_help_text: &'a str,
        pub window_title_clean: &'a str,
        pub window_title_dirty: &'a str,
        pub ribbon_badge_full: &'a str,
        pub ribbon_badge_compact: &'a str,
        pub about_title: &'a str,
        pub about_subtitle: &'a str,
    }

    pub(crate) fn repo_root() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .parent()
            .and_then(|p| p.parent())
            .expect("workspace root")
            .to_path_buf()
    }

    fn extract_first_backtick_token(s: &str) -> Option<&str> {
        let start = s.find('`')? + 1;
        let rest = &s[start..];
        let end = rest.find('`')?;
        Some(&rest[..end])
    }

    fn extract_alnum_token_after<'a>(s: &'a str, prefix: &str) -> Option<&'a str> {
        let start = s.find(prefix)? + prefix.len();
        let rest = &s[start..];
        let len = rest
            .bytes()
            .take_while(|b| b.is_ascii_alphanumeric())
            .count();
        if len == 0 {
            None
        } else {
            Some(&rest[..len])
        }
    }

    pub(crate) fn parse_declared_current_candidate_from_docs(
        readme_text: &str,
        changelog_text: &str,
    ) -> Result<DeclaredCandidateMetadata, String> {
        let readme_head_lines: Vec<&str> = readme_text
            .lines()
            .take_while(|line| line.trim() != "---")
            .collect();
        if readme_head_lines.len() == readme_text.lines().count() {
            return Err("README.md missing top '---' section divider".to_string());
        }

        let status_idx = readme_head_lines
            .iter()
            .position(|line| {
                line.trim_start()
                    .starts_with("> **Development Status & Release Distinction:**")
            })
            .ok_or_else(|| {
                "README.md head missing '> **Development Status & Release Distinction:**' block"
                    .to_string()
            })?;

        let status_block: Vec<&str> = readme_head_lines[status_idx..]
            .iter()
            .copied()
            .take_while(|line| line.trim_start().starts_with('>'))
            .collect();

        let release_line = status_block
            .iter()
            .copied()
            .find(|line| line.contains("Latest Published GitHub Release"))
            .ok_or_else(|| {
                "README.md status block missing Latest Published GitHub Release line".to_string()
            })?;
        let release_after_colon = release_line
            .split_once(":**")
            .map(|(_, rhs)| rhs)
            .ok_or_else(|| {
                "README.md Latest Published GitHub Release line malformed".to_string()
            })?;
        let latest_github_release = extract_first_backtick_token(release_after_colon)
            .filter(|tok| tok.starts_with('v') && tok.len() > 1)
            .ok_or_else(|| "README.md missing backtick-quoted latest GitHub release".to_string())?
            .to_string();

        let cargo_line = status_block
            .iter()
            .copied()
            .find(|line| line.contains("Cargo package version"))
            .ok_or_else(|| {
                "README.md status block missing Cargo package version line".to_string()
            })?;
        let (_, after_cargo_label) = cargo_line
            .split_once("Cargo package version")
            .ok_or_else(|| "README.md Cargo package version line malformed".to_string())?;
        let cargo_version = extract_first_backtick_token(after_cargo_label)
            .filter(|tok| !tok.is_empty() && tok.bytes().all(|b| b.is_ascii_digit() || b == b'.'))
            .ok_or_else(|| "README.md missing backtick-quoted Cargo package version".to_string())?
            .to_string();

        let current_state_line = status_block
            .iter()
            .copied()
            .find(|line| line.contains("Current Development State"))
            .ok_or_else(|| {
                "README.md status block missing Current Development State line".to_string()
            })?;
        let (_, state_rhs) = current_state_line
            .split_once(":**")
            .ok_or_else(|| "README.md Current Development State line malformed".to_string())?;
        let readme_cycle_tag = extract_alnum_token_after(state_rhs, "Cycle ")
            .ok_or_else(|| {
                format!("README.md Current Development State missing 'Cycle <TAG>': {state_rhs}")
            })?
            .to_string();
        if let Some(zyklus_tag) = extract_alnum_token_after(state_rhs, "Entwicklungsstand Zyklus ")
        {
            if zyklus_tag != readme_cycle_tag {
                return Err(format!(
                    "README.md Current Development State inconsistent: Cycle '{readme_cycle_tag}' != Entwicklungsstand Zyklus '{zyklus_tag}'"
                ));
            }
        }
        let after_cycle = state_rhs
            .split_once(&format!("Cycle {readme_cycle_tag}"))
            .map(|(_, tail)| tail)
            .unwrap_or(state_rhs);
        let readme_candidate_raw = extract_first_backtick_token(after_cycle)
            .filter(|tok| tok.starts_with('v') && tok.len() > 1)
            .ok_or_else(|| {
                format!(
                    "README.md Current Development State missing candidate version after Cycle {readme_cycle_tag}: {state_rhs}"
                )
            })?;
        let readme_candidate_version = if readme_candidate_raw.ends_with("-Kandidat") {
            readme_candidate_raw.to_string()
        } else {
            format!("{readme_candidate_raw}-Kandidat")
        };

        let first_heading = changelog_text
            .lines()
            .map(str::trim)
            .find(|line| line.starts_with("## ["))
            .ok_or_else(|| "CHANGELOG.md missing top '## [' heading".to_string())?;
        let inner = first_heading
            .strip_prefix("## [Unreleased — Entwicklungsstand Zyklus ")
            .and_then(|s| s.strip_suffix(']'))
            .ok_or_else(|| {
                format!(
                    "CHANGELOG.md top heading must match '## [Unreleased — Entwicklungsstand Zyklus <CYCLE> / <CANDIDATE>]', got: '{first_heading}'"
                )
            })?;
        let (cl_cycle, cl_candidate) = inner.split_once(" / ").ok_or_else(|| {
            format!("CHANGELOG.md top heading missing ' / ' separator: '{first_heading}'")
        })?;
        let cl_cycle = cl_cycle.trim();
        let cl_candidate = cl_candidate.trim();
        if cl_cycle.is_empty() || !cl_cycle.bytes().all(|b| b.is_ascii_alphanumeric()) {
            return Err(format!("CHANGELOG.md invalid cycle tag: '{cl_cycle}'"));
        }
        if !cl_candidate.starts_with('v') || !cl_candidate.ends_with("-Kandidat") {
            return Err(format!(
                "CHANGELOG.md invalid candidate label (expected v...-Kandidat): '{cl_candidate}'"
            ));
        }

        if readme_cycle_tag != cl_cycle {
            return Err(format!(
                "README.md/CHANGELOG.md cycle drift: README declares '{readme_cycle_tag}', CHANGELOG top heading declares '{cl_cycle}'"
            ));
        }
        if readme_candidate_version != cl_candidate {
            return Err(format!(
                "README.md/CHANGELOG.md candidate drift: README declares '{readme_candidate_version}', CHANGELOG top heading declares '{cl_candidate}'"
            ));
        }

        Ok(DeclaredCandidateMetadata {
            latest_github_release,
            cargo_version,
            cycle_tag: readme_cycle_tag,
            candidate_version: readme_candidate_version,
        })
    }

    pub(crate) fn load_live_declared_candidate_from_repo_docs() -> DeclaredCandidateMetadata {
        let root = repo_root();
        let readme = std::fs::read_to_string(root.join("README.md"))
            .expect("failed to read repository README.md");
        let changelog = std::fs::read_to_string(root.join("CHANGELOG.md"))
            .expect("failed to read repository CHANGELOG.md");
        parse_declared_current_candidate_from_docs(&readme, &changelog)
            .expect("README.md and CHANGELOG.md top candidate headers must parse cleanly and agree")
    }

    pub(crate) fn validate_version_surfaces_against_declared(
        surfaces: &VersionSurfaceSnapshot<'_>,
        declared: &DeclaredCandidateMetadata,
    ) -> Result<(), Vec<String>> {
        let mut errs = Vec::new();

        let expected_cli = declared.expected_cli_version_line();
        if surfaces.cli_version_line.trim() != expected_cli {
            errs.push(format!(
                "CLI --version drift: docs declare '{} / {}' (expected '{}'), got '{}'",
                declared.cycle_tag,
                declared.candidate_version,
                expected_cli,
                surfaces.cli_version_line.trim()
            ));
        }

        let help_first = surfaces.cli_help_text.lines().next().unwrap_or("").trim();
        if help_first != expected_cli {
            errs.push(format!(
                "CLI --help drift: docs declare '{} / {}' (expected '{}'), got '{}'",
                declared.cycle_tag, declared.candidate_version, expected_cli, help_first
            ));
        }

        let expected_title_prefix = declared.expected_window_title_prefix();
        if !surfaces
            .window_title_clean
            .starts_with(&expected_title_prefix)
            || surfaces.window_title_clean.contains(" *")
        {
            errs.push(format!(
                "Window title (clean) drift: docs declare prefix '{}', got '{}'",
                expected_title_prefix, surfaces.window_title_clean
            ));
        }
        if !surfaces
            .window_title_dirty
            .starts_with(&expected_title_prefix)
            || !surfaces.window_title_dirty.ends_with(" *")
        {
            errs.push(format!(
                "Window title (dirty) drift: docs declare prefix '{}' with ' *', got '{}'",
                expected_title_prefix, surfaces.window_title_dirty
            ));
        }

        let expected_badge_full = declared.expected_ribbon_badge_full();
        if surfaces.ribbon_badge_full != expected_badge_full {
            errs.push(format!(
                "Ribbon full badge drift: docs declare '{}', got '{}'",
                expected_badge_full, surfaces.ribbon_badge_full
            ));
        }

        let expected_badge_compact = declared.expected_ribbon_badge_compact();
        if surfaces.ribbon_badge_compact != expected_badge_compact {
            errs.push(format!(
                "Ribbon compact badge drift: docs declare '{}', got '{}'",
                expected_badge_compact, surfaces.ribbon_badge_compact
            ));
        }

        let expected_about_title = declared.expected_about_title();
        if surfaces.about_title != expected_about_title {
            errs.push(format!(
                "About title drift: docs declare '{}', got '{}'",
                expected_about_title, surfaces.about_title
            ));
        }

        let expected_about_subtitle = declared.expected_about_subtitle();
        if surfaces.about_subtitle != expected_about_subtitle {
            errs.push(format!(
                "About subtitle drift: docs declare '{}', got '{}'",
                expected_about_subtitle, surfaces.about_subtitle
            ));
        }

        if errs.is_empty() {
            Ok(())
        } else {
            Err(errs)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use version_ssot_test_support::{
        load_live_declared_candidate_from_repo_docs, validate_version_surfaces_against_declared,
        VersionSurfaceSnapshot,
    };

    fn argv(items: &[&str]) -> Vec<String> {
        items.iter().map(|s| (*s).to_string()).collect()
    }

    #[test]
    fn version_surfaces_match_declared_docs_non_circular() {
        let declared = load_live_declared_candidate_from_repo_docs();
        assert_eq!(declared.latest_github_release, "v19.2.1");
        assert_eq!(declared.cargo_version, env!("CARGO_PKG_VERSION"));

        let cli_ver = format!("Hainbuch CAD {}", display_version_long());
        let cli_help = format_help_text();
        let title_clean = window_title_for_doc(Some("Spannflansch_DN110"), false);
        let title_dirty = window_title_for_doc(Some("Spannflansch_DN110"), true);
        let badge_full = crate::ui::display_version_badge();
        let badge_compact = crate::ui::display_version_badge_compact();
        let about_title = crate::ui::display_version_about_title();
        let about_subtitle = crate::ui::display_version_about_subtitle();

        let res = validate_version_surfaces_against_declared(
            &VersionSurfaceSnapshot {
                cli_version_line: &cli_ver,
                cli_help_text: &cli_help,
                window_title_clean: &title_clean,
                window_title_dirty: &title_dirty,
                ribbon_badge_full: &badge_full,
                ribbon_badge_compact: &badge_compact,
                about_title: &about_title,
                about_subtitle: &about_subtitle,
            },
            &declared,
        );
        assert!(
            res.is_ok(),
            "All version surfaces MUST match declared README.md + CHANGELOG.md metadata; drifts: {:?}",
            res.unwrap_err()
        );

        // Explicit negative check: deliberately stale 19C3..19C10 metadata MUST fail ALL 8 surfaces!
        for (stale_cycle, stale_candidate) in [
            ("19C3", "v19.25.7-Kandidat"),
            ("19C6", "v19.25.11-Kandidat"),
            ("19C7", "v19.25.12-Kandidat"),
            ("19C8", "v19.25.13-Kandidat"),
            ("19C9", "v19.25.14-Kandidat"),
            ("19C10", "v19.25.15-Kandidat"),
        ] {
            let cli_ver = format!("Hainbuch CAD 19.4.0 (Zyklus {stale_cycle} / {stale_candidate})");
            let cli_help = format!("{cli_ver}\n");
            let title_clean = format!("Hainbuch CAD 19.4.0 ({stale_cycle}) — Spannflansch_DN110");
            let title_dirty = format!("Hainbuch CAD 19.4.0 ({stale_cycle}) — Spannflansch_DN110 *");
            let badge_full = format!("HAINBUCH CAD 19.4.0 ({stale_cycle})");
            let badge_compact = format!("HAINBUCH {stale_cycle}");
            let about_title =
                format!("HAINBUCH CAD v19.4.0 (Zyklus {stale_cycle} / {stale_candidate})");
            let about_subtitle = format!(
                "Cargo-Basis: 19.4.0 | Entwicklungsstand: Zyklus {stale_cycle} (nicht veröffentlicht)"
            );
            let stale_errs = validate_version_surfaces_against_declared(
                &VersionSurfaceSnapshot {
                    cli_version_line: &cli_ver,
                    cli_help_text: &cli_help,
                    window_title_clean: &title_clean,
                    window_title_dirty: &title_dirty,
                    ribbon_badge_full: &badge_full,
                    ribbon_badge_compact: &badge_compact,
                    about_title: &about_title,
                    about_subtitle: &about_subtitle,
                },
                &declared,
            )
            .expect_err("Deliberately stale metadata MUST fail validation across all surfaces");
            assert_eq!(
                stale_errs.len(),
                8,
                "All 8 stale {stale_cycle} surface checks must fail: {stale_errs:?}"
            );
        }
    }

    #[test]
    fn version_constants_and_window_title_match_declared_docs() {
        let declared = load_live_declared_candidate_from_repo_docs();
        assert_eq!(declared.latest_github_release, "v19.2.1");
        assert_eq!(declared.cargo_version, env!("CARGO_PKG_VERSION"));
        assert_eq!(declared.cycle_tag, "19C11");
        assert_eq!(declared.candidate_version, "v19.25.16-Kandidat");
        assert_eq!(APP_CARGO_VERSION, declared.cargo_version);
        assert_eq!(APP_CYCLE_TAG, declared.cycle_tag);
        assert_eq!(APP_CANDIDATE_VERSION, declared.candidate_version);
        assert_eq!(display_version_short(), declared.expected_short());
        assert_eq!(display_version_long(), declared.expected_long());
        assert_eq!(
            display_version_badge(),
            declared.expected_ribbon_badge_full()
        );
        assert_eq!(
            display_version_badge_compact(),
            declared.expected_ribbon_badge_compact()
        );
        assert_eq!(
            display_version_about_title(),
            declared.expected_about_title()
        );
        assert_eq!(
            display_version_about_subtitle(),
            declared.expected_about_subtitle()
        );
        let ready_toast = default_startup_ready_toast();
        assert!(
            ready_toast.contains(&declared.expected_window_title_prefix()),
            "Ready toast must carry declared short version: {ready_toast}"
        );

        let prefix = declared.expected_window_title_prefix();
        let default_title = window_title_for_doc(None, false);
        assert!(default_title.contains(&prefix));
        assert!(!default_title.contains(" *"));

        let clean_doc = window_title_for_doc(Some("Spannflansch_DN110"), false);
        assert!(clean_doc.contains(&prefix));
        assert!(clean_doc.contains("Spannflansch_DN110"));
        assert!(!clean_doc.contains(" *"));

        let dirty_doc = window_title_for_doc(Some("Spannflansch_DN110"), true);
        assert!(dirty_doc.contains(&prefix));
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

        let declared = load_live_declared_candidate_from_repo_docs();
        let help = format_help_text();
        assert_eq!(
            help.lines().next().unwrap_or("").trim(),
            declared.expected_cli_version_line(),
            "help header must match declared README/CHANGELOG metadata"
        );
        for token in [
            declared.cargo_version.as_str(),
            declared.cycle_tag.as_str(),
            declared.candidate_version.as_str(),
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

    #[test]
    fn c19c7_bug20_startup_version_reexports_hainbuch_core_ssot_zero_local_literals() {
        assert_eq!(
            APP_CYCLE_TAG,
            hainbuch_core::version::CYCLE_TAG,
            "startup::APP_CYCLE_TAG MUST match hainbuch_core::version::CYCLE_TAG"
        );
        assert_eq!(
            APP_CANDIDATE_VERSION,
            hainbuch_core::version::CANDIDATE_VERSION,
            "startup::APP_CANDIDATE_VERSION MUST match hainbuch_core::version::CANDIDATE_VERSION"
        );
        assert_eq!(
            display_version_long(),
            hainbuch_core::version::display_version_long()
        );
        let src = std::fs::read_to_string(
            version_ssot_test_support::repo_root().join("crates/hainbuch-app/src/startup.rs"),
        )
        .expect("read startup.rs");
        let prod = src
            .split("#[cfg(test)]")
            .next()
            .expect("startup.rs non-test section");
        assert!(
            prod.contains("pub use hainbuch_core::version::"),
            "startup.rs must re-export directly from hainbuch_core::version"
        );
        for forbidden in [
            "\"19C3\"",
            "\"19C6\"",
            "\"19C7\"",
            "\"19C8\"",
            "\"19C9\"",
            "\"19C10\"",
            "\"19C11\"",
            "\"v19.25.",
        ] {
            assert!(
                !prod.contains(forbidden),
                "startup.rs non-test code must contain ZERO hardcoded {forbidden} literals"
            );
        }
        // Scan ALL non-test files under crates/hainbuch-app/src/ to guarantee single-source purity
        let app_src_dir = version_ssot_test_support::repo_root().join("crates/hainbuch-app/src");
        let mut stack = vec![app_src_dir];
        while let Some(dir) = stack.pop() {
            for entry in std::fs::read_dir(&dir).expect("read crates/hainbuch-app/src") {
                let path = entry.expect("dir entry").path();
                if path.is_dir() {
                    stack.push(path);
                } else if path.extension().and_then(|e| e.to_str()) == Some("rs") {
                    let content = std::fs::read_to_string(&path).expect("read rs file");
                    let prod_part = content.split("#[cfg(test)]").next().unwrap_or(&content);
                    for forbidden in [
                        "\"19C3\"",
                        "\"19C6\"",
                        "\"19C7\"",
                        "\"19C8\"",
                        "\"19C9\"",
                        "\"19C10\"",
                        "\"19C11\"",
                        "\"v19.25.",
                    ] {
                        assert!(
                            !prod_part.contains(forbidden),
                            "Non-test code in {} must NOT hardcode {forbidden}",
                            path.display()
                        );
                    }
                }
            }
        }
    }
}
