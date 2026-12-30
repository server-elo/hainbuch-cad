//! Non-blocking asynchronous desktop file loader and fail-closed external CAD import validator.
//!
//! Keeps the `egui`/`wgpu` UI thread responsive during heavy `.hcad`, `.hcproj`, `.hcasm`, `.hcdrw`,
//! and `.step`/`.stp`/`.iges`/`.igs`/`.brep`/`.stl` loading & OCCT geometry evaluation, while
//! guaranteeing that corrupt/empty external CAD files NEVER mutate or wipe the active document.

use hainbuch_core::eval::{RebuildOutput, Severity};
use hainbuch_core::job::CancellationToken;
use hainbuch_core::{FeatureId, FeatureKind, PartDocument, RebuildCache};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::{self, Receiver, Sender, TryRecvError};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::Instant;

/// Maximum `.hcdrw` drawing JSON file size accepted when opening (matches `MAX_DOCUMENT_JSON_BYTES`).
const MAX_DRAWING_JSON_BYTES: u64 = 128 * 1024 * 1024;

/// High-level request kind submitted to [`BackgroundFileLoader`].
#[allow(dead_code, clippy::large_enum_variant)]
#[derive(Debug, Clone)]
pub enum FileLoadRequestKind {
    /// Opens a standalone document (`.hcad`, `.hcproj`, `.hcasm`, `.hcdrw`, or external CAD replace).
    OpenPath(PathBuf),
    /// Imports an external CAD file into a cloned snapshot of `base_doc` without mutating the live doc.
    ImportCadIntoCurrent {
        path: PathBuf,
        base_doc: PartDocument,
        deflection_mm: f64,
    },
}

/// Live progress snapshot polled by the desktop UI overlay for the active background load.
#[allow(dead_code)]
#[derive(Debug, Clone)]
pub struct FileLoadProgress {
    pub generation: u64,
    pub file_name: String,
    pub phase_de: String,
    /// Honest staged progress fraction in `0.0..=1.0` (initialized at `0.05`, strictly `< 1.0`
    /// while work is in flight — NEVER `1.0` until completion!).
    pub progress_pct: f32,
    /// 1-based current stage index within [`Self::stage_total`].
    pub stage_index: u8,
    /// Total number of stages for the active file load workflow.
    pub stage_total: u8,
    pub started_at: Instant,
    pub cancel_requested: bool,
}

/// Localized German error returned by asynchronous file loading or synchronous CAD import validation.
#[allow(dead_code)]
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FileLoadError {
    pub title_de: String,
    pub detail_de: String,
    pub cancelled: bool,
}

impl FileLoadError {
    /// Constructs a localized cancellation error.
    pub fn cancelled_for(path: &Path) -> Self {
        let name = display_file_name(path);
        Self {
            title_de: "Ladevorgang abgebrochen".to_string(),
            detail_de: format!("Das Laden von '{name}' wurde abgebrochen."),
            cancelled: true,
        }
    }
}

/// Pre-validated, pre-built document payload produced on the background loader thread.
#[allow(dead_code, clippy::large_enum_variant)]
pub enum FileLoadPayload {
    Part {
        path: PathBuf,
        doc: PartDocument,
        out: RebuildOutput,
        evidence_env: Option<hainbuch_core::evidence::PersistedEvidenceEnvelope>,
    },
    Project {
        path: PathBuf,
        package: Box<hainbuch_core::project::ProjectPackage>,
        report: hainbuch_core::project::ProjectRecoveryReport,
        extract_dir: PathBuf,
        out: RebuildOutput,
    },
    Assembly {
        path: PathBuf,
        assembly: hainbuch_core::assembly::AssemblyDocument,
    },
    Drawing {
        path: PathBuf,
        drawing: hainbuch_core::drawing::DrawingDocument,
    },
    ExternalCadReplace {
        path: PathBuf,
        doc: PartDocument,
        out: RebuildOutput,
    },
    ExternalCadAppend {
        path: PathBuf,
        doc: PartDocument,
        out: RebuildOutput,
        added_feature_id: FeatureId,
    },
}

/// Completed asynchronous file load result delivered to the UI thread via [`BackgroundFileLoader::poll`].
#[allow(dead_code)]
pub struct FileLoadCompleted {
    pub generation: u64,
    pub path: PathBuf,
    pub elapsed_ms: f64,
    pub result: Result<FileLoadPayload, FileLoadError>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum OpenFileKind {
    Part,
    Project,
    Assembly,
    Drawing,
    ExternalCad,
    Unsupported,
}

impl OpenFileKind {
    fn from_path(path: &Path) -> Self {
        let ext = path
            .extension()
            .and_then(|e| e.to_str())
            .map(str::to_ascii_lowercase);
        match ext.as_deref() {
            Some("hcad" | "hcpart" | "json") => Self::Part,
            Some("hcproj") => Self::Project,
            Some("hcasm") => Self::Assembly,
            Some("hcdrw") => Self::Drawing,
            Some("step" | "stp" | "iges" | "igs" | "brep" | "brp" | "stl") => Self::ExternalCad,
            _ => Self::Unsupported,
        }
    }
}

fn display_file_name(path: &Path) -> String {
    path.file_name()
        .map(|n| n.to_string_lossy().to_string())
        .filter(|n| !n.is_empty())
        .unwrap_or_else(|| path.display().to_string())
}

fn is_supported_external_cad_ext(path: &Path) -> bool {
    path.extension()
        .and_then(|e| e.to_str())
        .map(str::to_ascii_lowercase)
        .is_some_and(|ext| {
            matches!(
                ext.as_str(),
                "step" | "stp" | "iges" | "igs" | "brep" | "brp" | "stl"
            )
        })
}

fn create_unique_project_extract_dir() -> PathBuf {
    static COUNTER: AtomicU64 = AtomicU64::new(1);
    let nanos = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_nanos())
        .unwrap_or(0);
    let seq = COUNTER.fetch_add(1, Ordering::Relaxed);
    let dir = std::env::temp_dir().join(format!(
        "hainbuch_proj_{}_{}_{}",
        std::process::id(),
        nanos,
        seq
    ));
    let _ = std::fs::create_dir_all(&dir);
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        let _ = std::fs::set_permissions(&dir, std::fs::Permissions::from_mode(0o700));
    }
    dir
}

fn cleanup_dropped_payload(result: &Result<FileLoadPayload, FileLoadError>) {
    if let Ok(FileLoadPayload::Project { extract_dir, .. }) = result {
        let _ = std::fs::remove_dir_all(extract_dir);
    }
}

/// Cleans up temporary resources (such as unpacked `.hcproj` extract directories) held by a
/// discarded or superseded [`FileLoadPayload`] result.
pub fn cleanup_payload_result(result: &Result<FileLoadPayload, FileLoadError>) {
    cleanup_dropped_payload(result);
}

/// Translates common English Rust/OCCT/ZIP/JSON error phrases into clean idiomatic German
/// while preserving filenames, paths, numbers, and error codes.
fn localize_file_error_de(raw: &str) -> String {
    let mut msg = raw.trim().to_string();
    let replacements: &[(&str, &str)] = &[
        (
            "No such file or directory",
            "Datei oder Verzeichnis nicht gefunden",
        ),
        (
            "The system cannot find the file specified",
            "Datei nicht gefunden",
        ),
        ("Permission denied", "Zugriff verweigert"),
        ("Is a directory", "Pfad ist ein Verzeichnis"),
        ("EOF while parsing", "Unerwartetes Dateiende beim Lesen"),
        ("unexpected end of file", "Unerwartetes Dateiende"),
        ("invalid zip archive", "Ungültiges ZIP-/Projektarchiv"),
        ("Invalid zip archive", "Ungültiges ZIP-/Projektarchiv"),
        ("Failed to import STEP", "STEP-Import fehlgeschlagen"),
        ("STEP import failed", "STEP-Import fehlgeschlagen"),
        ("OCCT STEP read failed", "OCCT STEP-Lesefehler"),
        ("OCCT STEP import error", "OCCT STEP-Importfehler"),
        ("Failed to import STL", "STL-Import fehlgeschlagen"),
        ("STL import failed", "STL-Import fehlgeschlagen"),
        ("OCCT STL read failed", "OCCT STL-Lesefehler"),
        ("OCCT STL import error", "OCCT STL-Importfehler"),
        ("OCCT IGES read failed", "OCCT IGES-Lesefehler"),
        ("OCCT BREP read failed", "OCCT BREP-Lesefehler"),
        ("Empty solid", "Keine gültige 3D-Geometrie enthalten"),
        ("no valid geometry", "Keine gültige 3D-Geometrie enthalten"),
        ("Invalid input", "Ungültige Eingabe"),
        (
            "stream did not contain valid UTF-8",
            "Datei enthält kein gültiges UTF-8",
        ),
        ("timed out", "Zeitüberschreitung"),
    ];
    for &(en, de) in replacements {
        if msg.contains(en) {
            msg = msg.replace(en, de);
        }
    }
    msg
}

fn check_regular_non_empty_cad_file(path: &Path) -> Result<(), FileLoadError> {
    let meta = std::fs::metadata(path).map_err(|err| {
        let (title_de, detail_de) = match err.kind() {
            std::io::ErrorKind::NotFound => (
                "CAD-Datei nicht gefunden".to_string(),
                format!("Die Datei '{}' existiert nicht.", path.display()),
            ),
            std::io::ErrorKind::PermissionDenied => (
                "Zugriff verweigert".to_string(),
                format!(
                    "Auf die Datei '{}' konnte nicht zugegriffen werden (keine Leserechte).",
                    path.display()
                ),
            ),
            _ => (
                "CAD-Datei nicht lesbar".to_string(),
                format!(
                    "Die Datei '{}' konnte nicht geöffnet werden: {}",
                    path.display(),
                    localize_file_error_de(&err.to_string())
                ),
            ),
        };
        FileLoadError {
            title_de,
            detail_de,
            cancelled: false,
        }
    })?;

    if !meta.is_file() {
        return Err(FileLoadError {
            title_de: "Ungültiger Dateipfad".to_string(),
            detail_de: format!("Der Pfad '{}' ist keine reguläre Datei.", path.display()),
            cancelled: false,
        });
    }

    if meta.len() == 0 {
        return Err(FileLoadError {
            title_de: "Leere CAD-Datei abgelehnt".to_string(),
            detail_de: format!(
                "Die Datei '{}' ist leer (0 Bytes) und enthält keine 3D-Geometrie.",
                path.display()
            ),
            cancelled: false,
        });
    }

    if !is_supported_external_cad_ext(path) {
        return Err(FileLoadError {
            title_de: "Nicht unterstütztes CAD-Format".to_string(),
            detail_de: format!(
                "Die Datei '{}' besitzt kein unterstütztes CAD-Importformat (unterstützt: .step, .stp, .iges, .igs, .brep, .brp, .stl).",
                path.display()
            ),
            cancelled: false,
        });
    }

    Ok(())
}

/// Validates a pre-constructed candidate `PartDocument` containing `import_feature_id`
/// (`FeatureKind::ImportedStep { path }`) in complete isolation (FAIL-CLOSED).
///
/// Shared by both asynchronous background loading and synchronous `DocumentController` import paths.
#[allow(dead_code)]
pub fn validate_cad_import_document_sync(
    candidate_doc: PartDocument,
    import_feature_id: FeatureId,
    path: &Path,
    deflection_mm: f64,
    cancel: Option<&CancellationToken>,
) -> Result<(PartDocument, RebuildOutput), FileLoadError> {
    validate_cad_import_document_inner(
        candidate_doc,
        import_feature_id,
        path,
        deflection_mm,
        cancel,
        false,
        None,
    )
}

fn validate_cad_import_document_inner(
    mut candidate_doc: PartDocument,
    import_feature_id: FeatureId,
    path: &Path,
    deflection_mm: f64,
    cancel: Option<&CancellationToken>,
    already_checked_regular_file: bool,
    progress: Option<&Arc<Mutex<FileLoadProgress>>>,
) -> Result<(PartDocument, RebuildOutput), FileLoadError> {
    if cancel.is_some_and(CancellationToken::is_cancelled) {
        return Err(FileLoadError::cancelled_for(path));
    }

    if !already_checked_regular_file {
        if let Some(prog) = progress {
            update_progress_stage(prog, "CAD-Datei wird validiert...", 0.20, 2, 5);
        }
        check_regular_non_empty_cad_file(path)?;
    }

    if let Some(prog) = progress {
        update_progress_stage(
            prog,
            "Geometrie wird importiert / aufgebaut (OCCT)...",
            0.40,
            3,
            5,
        );
    }

    // For a standalone 1-feature external CAD import (`.step`/`.stl`/`.iges`/`.brep`), avoid
    // passing a throwaway `RebuildCache` that would redundantly SHA-256 hash the external CAD
    // file AND deep-clone the entire multi-thousand-face OCCT B-Rep solid (`st.try_clone()`)
    // only to discard the cache immediately. Cooperative OCCT cancellation stays bound via
    // `ScopedOcctCancelGuard`. Multi-feature append imports retain `rebuild_incremental_cancellable`
    // for inter-feature cancellation checks.
    let mut out = if candidate_doc.features.len() == 1 {
        let _occt_cancel_guard =
            cancel.map(|tok| hainbuch_kernel::ScopedOcctCancelGuard::bind(tok.kernel_flag()));
        candidate_doc.rebuild(deflection_mm)
    } else {
        let mut cache = RebuildCache::default();
        candidate_doc.rebuild_incremental_cancellable(&mut cache, deflection_mm, cancel)
    };

    if out.cancelled || cancel.is_some_and(CancellationToken::is_cancelled) {
        return Err(FileLoadError::cancelled_for(path));
    }

    let import_errors: Vec<String> = out
        .diagnostics
        .iter()
        .filter(|d| d.feature_id == import_feature_id && d.severity == Severity::Error)
        .map(|d| localize_file_error_de(&d.message))
        .collect();
    if !import_errors.is_empty() {
        return Err(FileLoadError {
            title_de: "CAD-Import fehlgeschlagen".to_string(),
            detail_de: format!(
                "Die Datei '{}' konnte nicht als gültige 3D-Geometrie importiert werden: {}",
                path.display(),
                import_errors.join("; ")
            ),
            cancelled: false,
        });
    }

    let has_valid_geometry = out.solid.is_some()
        && !out.mesh.positions.is_empty()
        && !out.mesh.indices.is_empty()
        && (out.mass_props.num_faces > 0 || out.mesh.indices.len() >= 3);

    if !has_valid_geometry {
        return Err(FileLoadError {
            title_de: "Keine gültige 3D-Geometrie importiert".to_string(),
            detail_de: format!(
                "Die Datei '{}' enthält keinen gültigen 3D-Körper bzw. kein verwertbares Netz (0 Flächen / 0 Dreiecke). Das aktuelle Dokument bleibt unverändert.",
                path.display()
            ),
            cancelled: false,
        });
    }

    if let Some(prog) = progress {
        update_progress_stage(
            prog,
            "Provenienz, PMI & Masse werden geprüft...",
            0.85,
            4,
            5,
        );
    }
    candidate_doc.apply_cad_import_provenance(path, &out);
    out.mass_grams = candidate_doc
        .verified_mass_kg(&out)
        .map(|kg| kg * 1000.0)
        .unwrap_or(0.0);

    Ok((candidate_doc, out))
}

/// Validates and builds an external CAD import (`.step`/`.stp`/`.iges`/`.igs`/`.brep`/`.brp`/`.stl`)
/// synchronously in complete isolation — either as a fresh standalone document (`base_doc == None`)
/// or appended into a cloned copy of `base_doc` (`base_doc == Some(...)`).
///
/// Guarantees fail-closed rejection of missing, 0-byte, corrupt, empty-STL, or diagnostic-failing
/// CAD files BEFORE returning `Ok`, leaving caller state 100% untouched on error.
#[allow(dead_code)]
pub fn validate_external_cad_import_sync(
    path: &Path,
    base_doc: Option<&PartDocument>,
    deflection_mm: f64,
    cancel: Option<&CancellationToken>,
) -> Result<(PartDocument, RebuildOutput, FeatureId), FileLoadError> {
    validate_external_cad_import_with_progress(path, base_doc, deflection_mm, cancel, None)
}

fn validate_external_cad_import_with_progress(
    path: &Path,
    base_doc: Option<&PartDocument>,
    deflection_mm: f64,
    cancel: Option<&CancellationToken>,
    progress: Option<&Arc<Mutex<FileLoadProgress>>>,
) -> Result<(PartDocument, RebuildOutput, FeatureId), FileLoadError> {
    if cancel.is_some_and(CancellationToken::is_cancelled) {
        return Err(FileLoadError::cancelled_for(path));
    }

    if let Some(prog) = progress {
        update_progress_stage(prog, "CAD-Datei wird validiert...", 0.20, 2, 5);
    }
    check_regular_non_empty_cad_file(path)?;

    let fname = path
        .file_name()
        .map(|s| s.to_string_lossy().to_string())
        .filter(|s| !s.is_empty())
        .unwrap_or_else(|| "Import.step".to_string());

    let (candidate_doc, added_feature_id) = match base_doc {
        Some(existing) => {
            let mut cloned = existing.clone();
            let fid = cloned.push_feature(
                fname,
                FeatureKind::ImportedStep {
                    path: path.to_path_buf(),
                },
            );
            (cloned, fid)
        }
        None => {
            let stem = path
                .file_stem()
                .and_then(|s| s.to_str())
                .filter(|s| !s.is_empty())
                .unwrap_or("Import")
                .to_string();
            let mut doc = PartDocument::empty(&stem);
            let fid = doc.push_feature(
                fname,
                FeatureKind::ImportedStep {
                    path: path.to_path_buf(),
                },
            );
            (doc, fid)
        }
    };

    let (validated_doc, validated_out) = validate_cad_import_document_inner(
        candidate_doc,
        added_feature_id,
        path,
        deflection_mm,
        cancel,
        true,
        progress,
    )?;

    Ok((validated_doc, validated_out, added_feature_id))
}

fn update_progress_stage(
    progress: &Arc<Mutex<FileLoadProgress>>,
    phase_de: &str,
    progress_pct: f32,
    stage_index: u8,
    stage_total: u8,
) {
    let clamped_pct = progress_pct.clamp(0.0, 0.99);
    let apply = |guard: &mut FileLoadProgress| {
        if !guard.cancel_requested {
            guard.phase_de = phase_de.to_string();
            guard.progress_pct = clamped_pct;
            guard.stage_index = stage_index;
            guard.stage_total = stage_total;
        }
    };
    match progress.lock() {
        Ok(mut guard) => apply(&mut guard),
        Err(poisoned) => apply(&mut poisoned.into_inner()),
    }
}

fn is_job_cancelled(cancel_flag: &AtomicBool, cancel_token: &CancellationToken) -> bool {
    cancel_flag.load(Ordering::Acquire) || cancel_token.is_cancelled()
}

/// Internal worker completion envelope carrying an optional pre-solved assembly output
/// alongside [`FileLoadCompleted`] so Phase 1A keeps [`FileLoadPayload::Assembly`] &
/// [`FileLoadCompleted`] 100% source-compatible while running the full OCCT assembly solve off
/// the UI thread with cooperative cancellation and per-component progress.
struct WorkerLoadEnvelope {
    completed: FileLoadCompleted,
    solved_assembly: Option<Box<hainbuch_core::assembly::AssemblyBuildOutput>>,
}

fn execute_open_path(
    path: PathBuf,
    deflection_mm: f64,
    cancel_flag: &AtomicBool,
    cancel_token: &CancellationToken,
    progress: &Arc<Mutex<FileLoadProgress>>,
) -> (
    Result<FileLoadPayload, FileLoadError>,
    Option<Box<hainbuch_core::assembly::AssemblyBuildOutput>>,
) {
    let mut solved_assembly_out: Option<Box<hainbuch_core::assembly::AssemblyBuildOutput>> = None;
    let res = execute_open_path_inner(
        path,
        deflection_mm,
        cancel_flag,
        cancel_token,
        progress,
        &mut solved_assembly_out,
    );
    if res.is_err() {
        solved_assembly_out = None;
    }
    (res, solved_assembly_out)
}

fn execute_open_path_inner(
    path: PathBuf,
    deflection_mm: f64,
    cancel_flag: &AtomicBool,
    cancel_token: &CancellationToken,
    progress: &Arc<Mutex<FileLoadProgress>>,
    solved_assembly_out: &mut Option<Box<hainbuch_core::assembly::AssemblyBuildOutput>>,
) -> Result<FileLoadPayload, FileLoadError> {
    update_progress_stage(progress, "Datei wird geprüft...", 0.05, 1, 5);
    if is_job_cancelled(cancel_flag, cancel_token) {
        return Err(FileLoadError::cancelled_for(&path));
    }

    match OpenFileKind::from_path(&path) {
        OpenFileKind::Part => {
            update_progress_stage(progress, "Bauteil-Datei wird eingelesen...", 0.20, 2, 5);
            let (mut doc, evidence_env) =
                PartDocument::load_from_file_with_evidence(&path).map_err(|err| FileLoadError {
                    title_de: "Bauteil-Datei abgelehnt (Integritäts-/Dateifehler)".to_string(),
                    detail_de: format!(
                        "'{}' konnte nicht geladen werden (aktuelles Dokument bleibt unverändert): {}",
                        path.display(),
                        localize_file_error_de(&err.to_string())
                    ),
                    cancelled: false,
                })?;

            if is_job_cancelled(cancel_flag, cancel_token) {
                return Err(FileLoadError::cancelled_for(&path));
            }

            update_progress_stage(
                progress,
                "Geometrie wird importiert / aufgebaut (OCCT)...",
                0.40,
                3,
                5,
            );
            let mut cache = RebuildCache::default();
            let mut out = doc.rebuild_incremental_cancellable(
                &mut cache,
                deflection_mm,
                Some(cancel_token),
            );
            if out.cancelled || is_job_cancelled(cancel_flag, cancel_token) {
                return Err(FileLoadError::cancelled_for(&path));
            }

            update_progress_stage(
                progress,
                "Provenienz, PMI & Verknüpfungen werden geprüft...",
                0.85,
                4,
                5,
            );
            if doc.has_external_linked_cad_sources() {
                let audit = doc.reconcile_linked_cad_sources(Some(&out));
                if !audit.effective_material_verified {
                    out.mass_grams = 0.0;
                }
            }

            update_progress_stage(progress, "Fertigstellung...", 0.96, 5, 5);
            Ok(FileLoadPayload::Part {
                path,
                doc,
                out,
                evidence_env,
            })
        }
        OpenFileKind::Project => {
            update_progress_stage(progress, "Projektpaket wird entpackt...", 0.20, 2, 5);
            let extract_dir = create_unique_project_extract_dir();
            let (mut package, report) =
                match hainbuch_core::project::ProjectPackage::recover_and_open_hcproj(
                    &path,
                    &extract_dir,
                ) {
                    Ok(pair) => pair,
                    Err(err) => {
                        let _ = std::fs::remove_dir_all(&extract_dir);
                        return Err(FileLoadError {
                            title_de: "Projektpaket abgelehnt (Integritäts-/Dateifehler)"
                                .to_string(),
                            detail_de: format!(
                                "'{}' wurde aus Sicherheits-/Integritätsgründen nicht geladen: {}",
                                path.display(),
                                localize_file_error_de(&err.to_string())
                            ),
                            cancelled: false,
                        });
                    }
                };

            if is_job_cancelled(cancel_flag, cancel_token) {
                let _ = std::fs::remove_dir_all(&extract_dir);
                return Err(FileLoadError::cancelled_for(&path));
            }

            update_progress_stage(
                progress,
                "Geometrie wird importiert / aufgebaut (OCCT)...",
                0.40,
                3,
                5,
            );
            let mut cache = RebuildCache::default();
            let mut out = package.part.rebuild_incremental_cancellable(
                &mut cache,
                deflection_mm,
                Some(cancel_token),
            );
            if out.cancelled || is_job_cancelled(cancel_flag, cancel_token) {
                let _ = std::fs::remove_dir_all(&extract_dir);
                return Err(FileLoadError::cancelled_for(&path));
            }

            update_progress_stage(
                progress,
                "Provenienz, PMI & Verknüpfungen werden geprüft...",
                0.85,
                4,
                5,
            );
            if package.part.has_external_linked_cad_sources() {
                let audit = package.part.reconcile_linked_cad_sources(Some(&out));
                if !audit.effective_material_verified {
                    out.mass_grams = 0.0;
                }
            }

            update_progress_stage(progress, "Fertigstellung...", 0.96, 5, 5);
            Ok(FileLoadPayload::Project {
                path,
                package: Box::new(package),
                report,
                extract_dir,
                out,
            })
        }
        OpenFileKind::Assembly => {
            // Bind cooperative OCCT C++ cancellation so Esc / "Abbrechen" aborts immediately
            // even mid-feature inside OpenCASCADE without waiting for the entire assembly!
            let _occt_cancel_guard =
                hainbuch_kernel::ScopedOcctCancelGuard::bind(cancel_token.kernel_flag());
            update_progress_stage(progress, "Baugruppe wird eingelesen...", 0.16, 2, 5);
            let assembly = hainbuch_core::assembly::AssemblyDocument::load_from_file(&path)
                .map_err(|err| FileLoadError {
                    title_de: "Baugruppe abgelehnt (Integritäts-/Dateifehler)".to_string(),
                    detail_de: format!(
                        "'{}' konnte nicht geladen werden (aktuelles Dokument bleibt unverändert): {}",
                        path.display(),
                        localize_file_error_de(&err.to_string())
                    ),
                    cancelled: false,
                })?;

            if is_job_cancelled(cancel_flag, cancel_token) {
                return Err(FileLoadError::cancelled_for(&path));
            }

            // Use assembly workspace default deflection floor (0.35 mm) + lightweight persistent
            // SHA-256 disk mesh cache so each component builds AT MOST ONCE, updates live
            // per-component progress ("Komponente i/N"), honors cooperative OCCT cancellation,
            // and hits 100% cache on the final kinematic solve + future opens!
            let asm_defl = deflection_mm.max(0.35);
            let active_indices: Vec<usize> = assembly
                .components
                .iter()
                .enumerate()
                .filter_map(|(idx, c)| (!c.suppressed).then_some(idx))
                .collect();
            let total_active = active_indices.len();
            for (step, comp_idx) in active_indices.iter().enumerate() {
                if is_job_cancelled(cancel_flag, cancel_token) {
                    return Err(FileLoadError::cancelled_for(&path));
                }
                let comp = &assembly.components[*comp_idx];
                let pct = 0.22 + 0.58 * (step as f32 / (total_active.max(1) as f32));
                update_progress_stage(
                    progress,
                    &format!(
                        "Baugruppe wird gelöst (Komponente {}/{total_active}: {})...",
                        step + 1,
                        comp.name
                    ),
                    pct,
                    3,
                    5,
                );
                let mut single_doc =
                    hainbuch_core::assembly::AssemblyDocument::empty(assembly.name.clone());
                single_doc.components.push(comp.clone());
                let _ = single_doc.solve_and_build_lightweight(asm_defl, None);
                if is_job_cancelled(cancel_flag, cancel_token) {
                    return Err(FileLoadError::cancelled_for(&path));
                }
            }

            update_progress_stage(
                progress,
                "Baugruppe wird gelöst (Kinematik & Verknüpfungen)...",
                0.86,
                4,
                5,
            );
            let mut solved = assembly.solve_and_build_lightweight(asm_defl, None);
            if is_job_cancelled(cancel_flag, cancel_token) {
                return Err(FileLoadError::cancelled_for(&path));
            }
            crate::workspaces::assembly::ensure_component_world_meshes(&mut solved);

            *solved_assembly_out = Some(Box::new(solved));
            update_progress_stage(progress, "Fertigstellung...", 0.96, 5, 5);
            Ok(FileLoadPayload::Assembly { path, assembly })
        }
        OpenFileKind::Drawing => {
            update_progress_stage(progress, "Zeichnung wird eingelesen...", 0.25, 2, 4);
            let meta = std::fs::metadata(&path).map_err(|err| FileLoadError {
                title_de: "Zeichnung konnte nicht gelesen werden".to_string(),
                detail_de: format!(
                    "'{}': {}",
                    path.display(),
                    localize_file_error_de(&err.to_string())
                ),
                cancelled: false,
            })?;
            if !meta.is_file() {
                return Err(FileLoadError {
                    title_de: "Ungültiger Dateipfad".to_string(),
                    detail_de: format!("'{}' ist keine reguläre Datei.", path.display()),
                    cancelled: false,
                });
            }
            if meta.len() > MAX_DRAWING_JSON_BYTES {
                return Err(FileLoadError {
                    title_de: "Zeichnungsdatei zu groß".to_string(),
                    detail_de: format!(
                        "'{}' überschreitet das zulässige Limit von 128 MiB.",
                        path.display()
                    ),
                    cancelled: false,
                });
            }
            let raw = std::fs::read_to_string(&path).map_err(|err| FileLoadError {
                title_de: "Zeichnung konnte nicht gelesen werden".to_string(),
                detail_de: format!(
                    "'{}': {}",
                    path.display(),
                    localize_file_error_de(&err.to_string())
                ),
                cancelled: false,
            })?;
            if is_job_cancelled(cancel_flag, cancel_token) {
                return Err(FileLoadError::cancelled_for(&path));
            }
            update_progress_stage(progress, "Zeichnung wird verarbeitet...", 0.65, 3, 4);
            let drawing = hainbuch_core::drawing::DrawingDocument::from_json_str(&raw).map_err(
                |err| FileLoadError {
                    title_de: "Zeichnung abgelehnt (Format-/Integritätsfehler)".to_string(),
                    detail_de: format!(
                        "'{}': {}",
                        path.display(),
                        localize_file_error_de(&err.to_string())
                    ),
                    cancelled: false,
                },
            )?;
            update_progress_stage(progress, "Fertigstellung...", 0.96, 4, 4);
            Ok(FileLoadPayload::Drawing { path, drawing })
        }
        OpenFileKind::ExternalCad => {
            let (doc, out, _fid) = validate_external_cad_import_with_progress(
                &path,
                None,
                deflection_mm,
                Some(cancel_token),
                Some(progress),
            )?;
            if is_job_cancelled(cancel_flag, cancel_token) {
                return Err(FileLoadError::cancelled_for(&path));
            }
            update_progress_stage(progress, "Fertigstellung...", 0.96, 5, 5);
            Ok(FileLoadPayload::ExternalCadReplace { path, doc, out })
        }
        OpenFileKind::Unsupported => Err(FileLoadError {
            title_de: "Nicht unterstütztes Dateiformat".to_string(),
            detail_de: format!(
                "Das Dateiformat von '{}' wird nicht unterstützt (unterstützt: .hcad, .hcproj, .hcasm, .hcdrw, .step/.stp, .iges/.igs, .brep, .stl).",
                path.display()
            ),
            cancelled: false,
        }),
    }
}

fn execute_import_into_doc(
    path: PathBuf,
    base_doc: PartDocument,
    deflection_mm: f64,
    cancel_flag: &AtomicBool,
    cancel_token: &CancellationToken,
    progress: &Arc<Mutex<FileLoadProgress>>,
) -> Result<FileLoadPayload, FileLoadError> {
    update_progress_stage(progress, "Datei wird geprüft...", 0.05, 1, 5);
    if is_job_cancelled(cancel_flag, cancel_token) {
        return Err(FileLoadError::cancelled_for(&path));
    }

    let (doc, out, added_feature_id) = validate_external_cad_import_with_progress(
        &path,
        Some(&base_doc),
        deflection_mm,
        Some(cancel_token),
        Some(progress),
    )?;
    if is_job_cancelled(cancel_flag, cancel_token) {
        return Err(FileLoadError::cancelled_for(&path));
    }

    update_progress_stage(progress, "Fertigstellung...", 0.96, 5, 5);
    Ok(FileLoadPayload::ExternalCadAppend {
        path,
        doc,
        out,
        added_feature_id,
    })
}

struct ActiveLoadState {
    generation: u64,
    cancel_flag: Arc<AtomicBool>,
    cancel_token: CancellationToken,
    progress: Arc<Mutex<FileLoadProgress>>,
}

/// Non-blocking desktop background file loader supporting generation-based superseding,
/// cooperative OCCT cancellation, live German phase progress, and automatic temp-dir cleanup.
#[allow(dead_code)]
pub struct BackgroundFileLoader {
    next_gen: u64,
    active: Option<ActiveLoadState>,
    tx: Sender<WorkerLoadEnvelope>,
    rx: Receiver<WorkerLoadEnvelope>,
    handles: Vec<JoinHandle<()>>,
    last_solved_assembly: Option<(u64, Box<hainbuch_core::assembly::AssemblyBuildOutput>)>,
}

impl Default for BackgroundFileLoader {
    fn default() -> Self {
        Self::new()
    }
}

#[allow(dead_code)]
impl BackgroundFileLoader {
    /// Creates an idle [`BackgroundFileLoader`].
    pub fn new() -> Self {
        let (tx, rx) = mpsc::channel();
        Self {
            next_gen: 0,
            active: None,
            tx,
            rx,
            handles: Vec::new(),
            last_solved_assembly: None,
        }
    }

    fn reap_finished_handles(&mut self) {
        self.handles.retain(|handle| !handle.is_finished());
    }

    fn cancel_previous_silently(&mut self) {
        if let Some(prev) = self.active.take() {
            prev.cancel_flag.store(true, Ordering::Release);
            prev.cancel_token.cancel();
            match prev.progress.lock() {
                Ok(mut guard) => guard.cancel_requested = true,
                Err(poisoned) => poisoned.into_inner().cancel_requested = true,
            }
        }
    }

    /// Dispatches a typed [`FileLoadRequestKind`] asynchronously.
    pub fn start_request(
        &mut self,
        request: FileLoadRequestKind,
        default_deflection_mm: f64,
    ) -> u64 {
        match request {
            FileLoadRequestKind::OpenPath(path) => self.start_open(path, default_deflection_mm),
            FileLoadRequestKind::ImportCadIntoCurrent {
                path,
                base_doc,
                deflection_mm,
            } => self.start_import_into_doc(path, base_doc, deflection_mm),
        }
    }

    /// Starts opening `path` on a dedicated `hainbuch-file-loader` worker thread.
    /// Immediately supersedes and cancels any previously active in-flight load.
    pub fn start_open(&mut self, path: PathBuf, deflection_mm: f64) -> u64 {
        self.spawn_load(path.clone(), move |cancel_flag, cancel_token, progress| {
            execute_open_path(path, deflection_mm, cancel_flag, cancel_token, progress)
        })
    }

    /// Starts validating & importing external CAD `path` into a cloned snapshot of `base_doc`
    /// on a dedicated `hainbuch-file-loader` worker thread without touching the live document.
    pub fn start_import_into_doc(
        &mut self,
        path: PathBuf,
        base_doc: PartDocument,
        deflection_mm: f64,
    ) -> u64 {
        self.spawn_load(path.clone(), move |cancel_flag, cancel_token, progress| {
            (
                execute_import_into_doc(
                    path,
                    base_doc,
                    deflection_mm,
                    cancel_flag,
                    cancel_token,
                    progress,
                ),
                None,
            )
        })
    }

    /// Takes the pre-solved [`hainbuch_core::assembly::AssemblyBuildOutput`] produced on the
    /// background worker thread for `generation` (immediately available after [`Self::poll`]
    /// returns `Ok(FileLoadPayload::Assembly { .. })`, avoiding any synchronous UI-thread solve).
    pub fn take_solved_assembly(
        &mut self,
        generation: u64,
    ) -> Option<Box<hainbuch_core::assembly::AssemblyBuildOutput>> {
        if self
            .last_solved_assembly
            .as_ref()
            .is_some_and(|(g, _)| *g == generation)
        {
            self.last_solved_assembly.take().map(|(_, out)| out)
        } else {
            None
        }
    }

    fn spawn_load<F>(&mut self, path: PathBuf, work: F) -> u64
    where
        F: FnOnce(
                &AtomicBool,
                &CancellationToken,
                &Arc<Mutex<FileLoadProgress>>,
            ) -> (
                Result<FileLoadPayload, FileLoadError>,
                Option<Box<hainbuch_core::assembly::AssemblyBuildOutput>>,
            ) + Send
            + 'static,
    {
        self.reap_finished_handles();
        self.cancel_previous_silently();
        self.last_solved_assembly = None;

        self.next_gen = self.next_gen.saturating_add(1);
        let generation = self.next_gen;
        let cancel_flag = Arc::new(AtomicBool::new(false));
        let cancel_token = CancellationToken::new();
        let started_at = Instant::now();
        let progress = Arc::new(Mutex::new(FileLoadProgress {
            generation,
            file_name: display_file_name(&path),
            phase_de: "Datei wird geprüft...".to_string(),
            progress_pct: 0.05,
            stage_index: 1,
            stage_total: 5,
            started_at,
            cancel_requested: false,
        }));

        self.active = Some(ActiveLoadState {
            generation,
            cancel_flag: Arc::clone(&cancel_flag),
            cancel_token: cancel_token.clone(),
            progress: Arc::clone(&progress),
        });

        let tx = self.tx.clone();
        let worker_path = path.clone();
        let worker_cancel_flag = Arc::clone(&cancel_flag);
        let worker_cancel_token = cancel_token.clone();
        let worker_progress = Arc::clone(&progress);

        match std::thread::Builder::new()
            .name("hainbuch-file-loader".to_string())
            .spawn(move || {
                let _occt_cancel_guard = hainbuch_kernel::ScopedOcctCancelGuard::bind(
                    worker_cancel_token.kernel_flag(),
                );
                let (result, solved_assembly) =
                    match std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                        work(&worker_cancel_flag, &worker_cancel_token, &worker_progress)
                    })) {
                        Ok(pair) => pair,
                        Err(_) => (
                            Err(FileLoadError {
                                title_de: "Interner Fehler beim Laden".to_string(),
                                detail_de: format!(
                                    "Beim Laden von '{}' ist ein unerwarteter interner Fehler aufgetreten. Das aktuelle Dokument bleibt unverändert.",
                                    worker_path.display()
                                ),
                                cancelled: false,
                            }),
                            None,
                        ),
                    };

                let completed = FileLoadCompleted {
                    generation,
                    path: worker_path,
                    elapsed_ms: started_at.elapsed().as_secs_f64() * 1000.0,
                    result,
                };

                if let Err(mpsc::SendError(undelivered)) = tx.send(WorkerLoadEnvelope {
                    completed,
                    solved_assembly,
                }) {
                    cleanup_dropped_payload(&undelivered.completed.result);
                }
            }) {
            Ok(handle) => {
                self.handles.push(handle);
            }
            Err(err) => {
                let completed = FileLoadCompleted {
                    generation,
                    path,
                    elapsed_ms: started_at.elapsed().as_secs_f64() * 1000.0,
                    result: Err(FileLoadError {
                        title_de: "Lade-Thread konnte nicht gestartet werden".to_string(),
                        detail_de: localize_file_error_de(&err.to_string()),
                        cancelled: false,
                    }),
                };
                let _ = self.tx.send(WorkerLoadEnvelope {
                    completed,
                    solved_assembly: None,
                });
            }
        }

        generation
    }

    /// Requests cooperative cancellation of the currently active load (non-blocking).
    pub fn cancel_active(&mut self) {
        if let Some(ref active) = self.active {
            active.cancel_flag.store(true, Ordering::Release);
            active.cancel_token.cancel();
            match active.progress.lock() {
                Ok(mut guard) => {
                    guard.cancel_requested = true;
                    guard.phase_de = "Wird abgebrochen...".to_string();
                }
                Err(poisoned) => {
                    let mut guard = poisoned.into_inner();
                    guard.cancel_requested = true;
                    guard.phase_de = "Wird abgebrochen...".to_string();
                }
            }
        }
    }

    /// Silently cancels and detaches any currently active background load without emitting a
    /// cancellation toast or error.
    ///
    /// Immediately clears `is_busy()` and `progress()` so the loading overlay vanishes on the
    /// same frame. Any late `FileLoadCompleted` (whether `Ok` or `Err`) from superseded worker
    /// generations is drained and cleaned up (including `.hcproj` temp dirs) without delivery.
    pub fn invalidate_active_silently(&mut self) {
        self.cancel_previous_silently();
        self.last_solved_assembly = None;
        self.reap_finished_handles();
        while let Ok(stale) = self.rx.try_recv() {
            cleanup_dropped_payload(&stale.completed.result);
        }
    }

    #[cfg(test)]
    pub fn has_running_worker_threads(&mut self) -> bool {
        self.reap_finished_handles();
        !self.handles.is_empty()
    }

    /// Returns `true` while an asynchronous file load is currently in flight.
    pub fn is_busy(&self) -> bool {
        self.active.is_some()
    }

    /// Returns a snapshot of the active file load's progress, or `None` when idle.
    pub fn progress(&self) -> Option<FileLoadProgress> {
        let active = self.active.as_ref()?;
        Some(match active.progress.lock() {
            Ok(guard) => guard.clone(),
            Err(poisoned) => poisoned.into_inner().clone(),
        })
    }

    /// Non-blocking poll for completion of the currently active load.
    ///
    /// Silently discards any stale generation arrivals and cleans up any temporary `.hcproj`
    /// extraction directory carried by a superseded or cancelled load.
    pub fn poll(&mut self) -> Option<FileLoadCompleted> {
        self.reap_finished_handles();
        loop {
            match self.rx.try_recv() {
                Ok(envelope) => {
                    let mut completed = envelope.completed;
                    let is_current = self
                        .active
                        .as_ref()
                        .is_some_and(|a| a.generation == completed.generation);
                    if !is_current {
                        cleanup_dropped_payload(&completed.result);
                        continue;
                    }

                    let was_cancelled = self.active.as_ref().is_some_and(|a| {
                        a.cancel_flag.load(Ordering::Acquire) || a.cancel_token.is_cancelled()
                    });
                    self.active = None;

                    if was_cancelled && completed.result.is_ok() {
                        cleanup_dropped_payload(&completed.result);
                        completed.result = Err(FileLoadError::cancelled_for(&completed.path));
                        self.last_solved_assembly = None;
                    } else if let Some(solved) = envelope.solved_assembly {
                        self.last_solved_assembly = Some((completed.generation, solved));
                    } else {
                        self.last_solved_assembly = None;
                    }

                    return Some(completed);
                }
                Err(TryRecvError::Empty) => return None,
                Err(TryRecvError::Disconnected) => {
                    self.active = None;
                    return None;
                }
            }
        }
    }
}

impl Drop for BackgroundFileLoader {
    fn drop(&mut self) {
        self.cancel_active();
        self.active = None;
        self.last_solved_assembly = None;
        while let Ok(envelope) = self.rx.try_recv() {
            cleanup_dropped_payload(&envelope.completed.result);
        }
        // Detach or join already-finished handles cleanly without leaking temp directories.
        // Remaining running worker threads will observe `SendError` on `tx.send()` and clean up
        // their own `extract_dir` when they unwind.
        self.reap_finished_handles();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hainbuch_kernel::BrepSolid;
    use std::time::Duration;

    fn unique_test_dir(tag: &str) -> PathBuf {
        static TEST_COUNTER: AtomicU64 = AtomicU64::new(1);
        let dir = std::env::temp_dir().join(format!(
            "hainbuch_file_loader_test_{tag}_{}_{}",
            std::process::id(),
            TEST_COUNTER.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::create_dir_all(&dir);
        dir
    }

    fn examples_dir() -> PathBuf {
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples")
    }

    fn wait_for_loader(loader: &mut BackgroundFileLoader, timeout: Duration) -> FileLoadCompleted {
        let deadline = Instant::now() + timeout;
        loop {
            if let Some(done) = loader.poll() {
                return done;
            }
            assert!(
                Instant::now() < deadline,
                "BackgroundFileLoader timed out waiting for completion"
            );
            std::thread::sleep(Duration::from_millis(5));
        }
    }

    #[test]
    fn async_open_real_dn110_hcad_and_hcasm_non_blocking() {
        let hcad_path = examples_dir().join("spannflansch_dn110.hcad");
        assert!(
            hcad_path.is_file(),
            "expected DN110 example at {hcad_path:?}"
        );

        let mut loader = BackgroundFileLoader::new();
        assert!(!loader.is_busy());
        assert!(loader.progress().is_none());

        let t0 = Instant::now();
        let gen1 = loader.start_open(hcad_path.clone(), 0.15);
        assert!(
            t0.elapsed() < Duration::from_millis(250),
            "start_open must return immediately without blocking UI thread"
        );
        assert!(loader.is_busy());
        let prog = loader.progress().expect("progress available while busy");
        assert_eq!(prog.generation, gen1);
        assert_eq!(prog.file_name, "spannflansch_dn110.hcad");
        assert!(!prog.cancel_requested);

        let done1 = wait_for_loader(&mut loader, Duration::from_secs(30));
        assert_eq!(done1.generation, gen1);
        assert!(!loader.is_busy());
        match done1.result {
            Ok(FileLoadPayload::Part { path, doc, out, .. }) => {
                assert_eq!(path, hcad_path);
                assert!(!doc.features.is_empty());
                assert!(out.solid.is_some(), "DN110 solid must be built");
                assert!(!out.mesh.positions.is_empty());
                assert!(!out.mesh.indices.is_empty());
            }
            Ok(_) => panic!("expected FileLoadPayload::Part"),
            Err(err) => panic!("unexpected load error: {err:?}"),
        }

        // Real assembly (.hcasm)
        let hcasm_path = examples_dir().join("hainbuch_toplus_mini_65_ap140_10000747.hcasm");
        assert!(
            hcasm_path.is_file(),
            "expected assembly example at {hcasm_path:?}"
        );
        let gen2 = loader.start_open(hcasm_path.clone(), 0.25);
        assert_ne!(gen2, gen1);
        let done2 = wait_for_loader(&mut loader, Duration::from_secs(60));
        assert_eq!(done2.generation, gen2);
        match done2.result {
            Ok(FileLoadPayload::Assembly { path, assembly }) => {
                assert_eq!(path, hcasm_path);
                assert!(!assembly.components.is_empty());
                let solved = loader
                    .take_solved_assembly(gen2)
                    .expect("async assembly open must deliver pre-solved AssemblyBuildOutput");
                assert!(!solved.components.is_empty());
            }
            Ok(_) => panic!("expected FileLoadPayload::Assembly"),
            Err(err) => panic!("unexpected assembly load error: {err:?}"),
        }
    }

    #[test]
    fn async_loader_cancel_mid_load_returns_cancelled_and_cleans_up_project_extract_dir() {
        let dir = unique_test_dir("cancel");
        let hcproj_path = dir.join("cancel_probe.hcproj");
        let pkg = hainbuch_core::project::ProjectPackage::from_part(
            PartDocument::sample_hainbuch_flange(),
            None,
            None,
        );
        pkg.save_hcproj(&hcproj_path).expect("save sample hcproj");

        let mut loader = BackgroundFileLoader::new();
        let gen = loader.start_open(hcproj_path, 0.06);
        loader.cancel_active();

        let prog = loader
            .progress()
            .expect("progress reflects cancel_requested while unwinding");
        assert_eq!(prog.generation, gen);
        assert!(prog.cancel_requested);

        let done = wait_for_loader(&mut loader, Duration::from_secs(20));
        assert_eq!(done.generation, gen);
        assert!(!loader.is_busy());
        let err = match done.result {
            Ok(_) => panic!("cancelled load must NEVER yield Ok"),
            Err(e) => e,
        };
        assert!(err.cancelled, "expected cancelled == true, got {err:?}");

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn fail_closed_rejects_corrupt_empty_step_and_stl_and_accepts_valid_with_umlauts() {
        let dir = unique_test_dir("cad_validation");

        // 1. 0-byte STEP
        let zero_step = dir.join("leer.step");
        std::fs::write(&zero_step, b"").expect("write 0-byte step");
        let err_zero = validate_external_cad_import_sync(&zero_step, None, 0.15, None)
            .err()
            .expect("0-byte STEP must fail closed");
        assert!(!err_zero.cancelled);
        assert!(err_zero.detail_de.contains("0 Bytes"));

        // 2. Corrupt STEP (garbage bytes)
        let corrupt_step = dir.join("kaputt.step");
        std::fs::write(&corrupt_step, b"NOT A VALID ISO-10303 STEP PAYLOAD $$$")
            .expect("write corrupt step");
        let err_corrupt_step = validate_external_cad_import_sync(&corrupt_step, None, 0.15, None)
            .err()
            .expect("corrupt STEP must fail closed");
        assert!(!err_corrupt_step.cancelled);

        // 3. Corrupt STL (garbage bytes)
        let corrupt_stl = dir.join("kaputt.stl");
        std::fs::write(&corrupt_stl, b"not an stl binary or ascii stream")
            .expect("write corrupt stl");
        let err_corrupt_stl = validate_external_cad_import_sync(&corrupt_stl, None, 0.15, None)
            .err()
            .expect("corrupt STL must fail closed");
        assert!(!err_corrupt_stl.cancelled);

        // 4. Empty ASCII STL (`solid empty\nendsolid empty`)
        let empty_ascii_stl = dir.join("leer_ascii.stl");
        std::fs::write(&empty_ascii_stl, b"solid empty\nendsolid empty\n")
            .expect("write empty ascii stl");
        let err_empty_stl = validate_external_cad_import_sync(&empty_ascii_stl, None, 0.15, None)
            .err()
            .expect("empty ASCII STL must fail closed");
        assert!(!err_empty_stl.cancelled);

        // 5. Corrupt STEP imported INTO an existing valid PartDocument must STILL fail closed!
        let existing_doc = PartDocument::sample_hainbuch_flange();
        let err_append_corrupt =
            validate_external_cad_import_sync(&corrupt_step, Some(&existing_doc), 0.15, None)
                .err()
                .expect("corrupt STEP append into existing doc must fail closed");
        assert!(!err_append_corrupt.cancelled);

        // 6. Positive controls: valid STEP & valid STL with German umlauts in filename!
        let sample_box =
            BrepSolid::make_box([30.0, 20.0, 15.0], [0.0, 0.0, 0.0]).expect("valid sample box");

        let valid_step = dir.join("Spannfutter_Größe_ÄÖÜ.step");
        sample_box
            .export_step(&valid_step)
            .expect("export valid STEP with umlauts");
        let (step_doc, step_out, _fid) =
            validate_external_cad_import_sync(&valid_step, None, 0.15, None)
                .expect("valid STEP with umlauts must succeed");
        assert!(step_out.solid.is_some());
        assert!(!step_out.mesh.positions.is_empty());
        assert!(step_out.mesh.indices.len() >= 3);
        assert!(step_out.mass_props.num_faces > 0);
        assert_eq!(step_doc.name, "Spannfutter_Größe_ÄÖÜ");

        let valid_stl = dir.join("Spannfutter_Größe_ÄÖÜ.stl");
        sample_box
            .export_stl(&valid_stl, 0.1)
            .expect("export valid STL with umlauts");
        let (stl_doc, stl_out, _fid2) =
            validate_external_cad_import_sync(&valid_stl, None, 0.15, None)
                .expect("valid STL with umlauts must succeed");
        assert!(stl_out.solid.is_some());
        assert!(!stl_out.mesh.positions.is_empty());
        assert!(stl_out.mesh.indices.len() >= 3);
        assert!(stl_out.mass_props.num_faces > 0);
        assert_eq!(stl_doc.name, "Spannfutter_Größe_ÄÖÜ");

        // 7. Async import into existing doc via BackgroundFileLoader
        let mut loader = BackgroundFileLoader::new();
        let gen = loader.start_request(
            FileLoadRequestKind::ImportCadIntoCurrent {
                path: valid_step.clone(),
                base_doc: existing_doc.clone(),
                deflection_mm: 0.15,
            },
            0.15,
        );
        let done = wait_for_loader(&mut loader, Duration::from_secs(20));
        assert_eq!(done.generation, gen);
        match done.result {
            Ok(FileLoadPayload::ExternalCadAppend {
                path,
                doc,
                out,
                added_feature_id,
            }) => {
                assert_eq!(path, valid_step);
                assert!(doc.feature(added_feature_id).is_some());
                assert!(out.solid.is_some());
                assert!(!out.mesh.indices.is_empty());
            }
            Ok(_) => panic!("expected ExternalCadAppend"),
            Err(err) => panic!("expected valid async append, got {err:?}"),
        }

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn async_open_hcproj_hcdrw_corrupt_hcad_and_superseding_generation_drop() {
        let dir = unique_test_dir("formats_and_supersede");
        let hcproj_path = dir.join("flansch_paket.hcproj");
        let pkg = hainbuch_core::project::ProjectPackage::from_part(
            PartDocument::sample_hainbuch_flange(),
            None,
            None,
        );
        pkg.save_hcproj(&hcproj_path).expect("save hcproj");

        let mut loader = BackgroundFileLoader::new();
        let gen_proj = loader.start_open(hcproj_path.clone(), 0.15);
        let done_proj = wait_for_loader(&mut loader, Duration::from_secs(20));
        assert_eq!(done_proj.generation, gen_proj);
        match done_proj.result {
            Ok(FileLoadPayload::Project {
                path,
                package,
                extract_dir,
                out,
                ..
            }) => {
                assert_eq!(path, hcproj_path);
                assert!(!package.part.features.is_empty());
                assert!(out.solid.is_some());
                assert!(extract_dir.is_dir());
                let _ = std::fs::remove_dir_all(&extract_dir);
            }
            Ok(_) => panic!("expected FileLoadPayload::Project"),
            Err(err) => panic!("expected valid .hcproj load, got {err:?}"),
        }

        // Valid .hcdrw drawing load
        let drw_path = dir.join("zeichnung.hcdrw");
        let drw = hainbuch_core::drawing::DrawingDocument::default();
        std::fs::write(
            &drw_path,
            serde_json::to_string_pretty(&drw).expect("serialize drawing"),
        )
        .expect("write hcdrw");
        let gen_drw = loader.start_open(drw_path.clone(), 0.15);
        let done_drw = wait_for_loader(&mut loader, Duration::from_secs(10));
        assert_eq!(done_drw.generation, gen_drw);
        assert!(matches!(
            done_drw.result,
            Ok(FileLoadPayload::Drawing { .. })
        ));

        // Unsupported file format -> localized German error
        let txt_path = dir.join("notiz.txt");
        std::fs::write(&txt_path, b"hello").expect("write txt");
        let gen_txt = loader.start_open(txt_path, 0.15);
        let done_txt = wait_for_loader(&mut loader, Duration::from_secs(10));
        assert_eq!(done_txt.generation, gen_txt);
        match done_txt.result {
            Err(err) => {
                assert!(!err.cancelled);
                assert!(err.title_de.contains("Nicht unterstütztes Dateiformat"));
            }
            Ok(_) => panic!("unsupported extension must fail closed"),
        }

        // Superseding generation: start .hcproj load then immediately start .hcdrw load ->
        // poll() MUST silently drop the stale .hcproj generation and deliver ONLY the newer .hcdrw!
        let _stale_gen = loader.start_open(hcproj_path, 0.15);
        let fresh_gen = loader.start_open(drw_path.clone(), 0.15);
        let done_fresh = wait_for_loader(&mut loader, Duration::from_secs(20));
        assert_eq!(done_fresh.generation, fresh_gen);
        assert!(matches!(
            done_fresh.result,
            Ok(FileLoadPayload::Drawing { .. })
        ));

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn invalidate_active_silently_drops_late_ok_err_and_cleans_hcproj_extract_dir() {
        let dir = unique_test_dir("silent_invalidate");
        let hcproj_path = dir.join("silent_drop.hcproj");
        let pkg = hainbuch_core::project::ProjectPackage::from_part(
            PartDocument::sample_hainbuch_flange(),
            None,
            None,
        );
        pkg.save_hcproj(&hcproj_path).expect("save hcproj");

        // 1. Silent invalidation of in-flight .hcproj load clears busy/progress immediately
        //    and drains any late worker result without delivery.
        let mut loader = BackgroundFileLoader::new();
        let _gen_ok = loader.start_open(hcproj_path, 0.08);
        assert!(loader.is_busy());
        assert!(loader.progress().is_some());

        loader.invalidate_active_silently();
        assert!(
            !loader.is_busy(),
            "invalidate_active_silently must clear is_busy immediately"
        );
        assert!(
            loader.progress().is_none(),
            "invalidate_active_silently must clear progress immediately"
        );

        let deadline = Instant::now() + Duration::from_secs(30);
        while loader.has_running_worker_threads() {
            assert!(
                Instant::now() < deadline,
                "worker thread did not exit after invalidate_active_silently"
            );
            assert!(
                loader.poll().is_none(),
                "silently invalidated Ok/Cancelled completion must NEVER be delivered"
            );
            std::thread::sleep(Duration::from_millis(5));
        }
        assert!(
            loader.poll().is_none(),
            "post-exit poll must silently drain stale completion and return None"
        );

        // 2. Silent invalidation of in-flight failing (corrupt/missing) load also drops late Err!
        let missing_step = dir.join("nicht_vorhanden.step");
        let _gen_err = loader.start_open(missing_step, 0.15);
        loader.invalidate_active_silently();
        assert!(!loader.is_busy());
        let deadline_err = Instant::now() + Duration::from_secs(10);
        while loader.has_running_worker_threads() {
            assert!(Instant::now() < deadline_err);
            assert!(
                loader.poll().is_none(),
                "silently invalidated Err completion must NEVER be delivered"
            );
            std::thread::sleep(Duration::from_millis(5));
        }
        assert!(loader.poll().is_none());

        // 3. cleanup_payload_result deletes unpacked .hcproj extract_dir from disk
        let extract_dir = dir.join("stale_extract_dir");
        std::fs::create_dir_all(&extract_dir).expect("create fake extract_dir");
        std::fs::write(extract_dir.join("part.hcad"), b"{}").expect("write marker");
        assert!(extract_dir.exists());
        let stale_project_res: Result<FileLoadPayload, FileLoadError> =
            Ok(FileLoadPayload::Project {
                path: dir.join("stale.hcproj"),
                package: Box::new(pkg),
                report: hainbuch_core::project::ProjectRecoveryReport {
                    source: hainbuch_core::project::ProjectRecoverySource::Primary,
                    recovered_from: None,
                    cleaned_temp_files: Vec::new(),
                    removed_stale_backup: false,
                },
                extract_dir: extract_dir.clone(),
                out: PartDocument::empty("Stale").rebuild(0.35),
            });
        cleanup_payload_result(&stale_project_res);
        assert!(
            !extract_dir.exists(),
            "cleanup_payload_result must remove stale .hcproj extract_dir from disk"
        );

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn staged_progress_percentage_starts_at_5_pct_never_100_pct_in_flight_and_advances() {
        let dir = unique_test_dir("staged_progress");
        let dn110 = examples_dir().join("spannflansch_dn110.hcad");
        assert!(dn110.is_file());

        // Export DN110 to STEP and STL so we verify staged progress across .hcad, .step, and .stl
        let doc = PartDocument::load_from_file(&dn110).expect("load DN110");
        let build = doc.rebuild(0.15);
        let solid = build.solid.as_ref().expect("DN110 solid");

        let step_path = dir.join("dn110_staged.step");
        solid.export_step(&step_path).expect("export DN110 STEP");
        let stl_path = dir.join("dn110_staged.stl");
        solid.export_stl(&stl_path, 0.25).expect("export DN110 STL");

        let mut loader = BackgroundFileLoader::new();
        for probe_path in [dn110, step_path, stl_path] {
            let gen = loader.start_open(probe_path.clone(), 0.15);
            let mut max_seen: f32 = 0.0;
            let mut saw_progress = false;
            if let Some(p0) = loader.progress() {
                saw_progress = true;
                assert_eq!(p0.generation, gen);
                assert!(
                    (0.05..1.0).contains(&p0.progress_pct),
                    "initial progress_pct for {} must be in [0.05, 1.0), got {}",
                    probe_path.display(),
                    p0.progress_pct
                );
                assert!(p0.stage_index >= 1 && p0.stage_index <= p0.stage_total);
                max_seen = p0.progress_pct;
            }
            let deadline = Instant::now() + Duration::from_secs(60);
            let done = loop {
                if let Some(p) = loader.progress() {
                    saw_progress = true;
                    assert!(
                        p.progress_pct >= max_seen - 1e-6 && p.progress_pct < 1.0,
                        "progress_pct for {} must be monotonic and strictly < 1.0 while in flight (prev={max_seen}, cur={})",
                        probe_path.display(),
                        p.progress_pct
                    );
                    assert!(
                        p.stage_index >= 1 && p.stage_index <= p.stage_total,
                        "invalid stage {}/{} for {}",
                        p.stage_index,
                        p.stage_total,
                        probe_path.display()
                    );
                    max_seen = p.progress_pct;
                }
                if let Some(c) = loader.poll() {
                    break c;
                }
                assert!(
                    Instant::now() < deadline,
                    "timeout loading {}",
                    probe_path.display()
                );
                std::thread::sleep(Duration::from_millis(2));
            };
            assert!(saw_progress, "expected at least one progress snapshot");
            assert!(
                done.result.is_ok(),
                "expected clean load for {}, got {:?}",
                probe_path.display(),
                done.result.err()
            );
        }

        let _ = std::fs::remove_dir_all(&dir);
    }

    /// Generates a guaranteed closed, watertight binary STL cylinder with exact triangle count
    /// `4 * radial_segments` (`2 * radial_segments` side tris + `2 * radial_segments` cap tris)
    /// for reproducible OCCT STL load-scaling telemetry.
    fn write_watertight_cylinder_binary_stl(path: &Path, radial_segments: usize) -> usize {
        use std::io::Write;
        let n = radial_segments.max(8);
        let r = 50.0f32;
        let h = 40.0f32;
        let mut tris: Vec<([f32; 3], [f32; 3], [f32; 3])> = Vec::with_capacity(n * 4);
        let mut ring_bot = Vec::with_capacity(n);
        let mut ring_top = Vec::with_capacity(n);
        for i in 0..n {
            let ang = 2.0 * std::f64::consts::PI * (i as f64) / (n as f64);
            let x = (r as f64 * ang.cos()) as f32;
            let z = (r as f64 * ang.sin()) as f32;
            ring_bot.push([x, 0.0, z]);
            ring_top.push([x, h, z]);
        }
        let center_bot = [0.0f32, 0.0, 0.0];
        let center_top = [0.0f32, h, 0.0];
        for i in 0..n {
            let j = (i + 1) % n;
            // Side quad split into 2 outward-facing CCW triangles
            tris.push((ring_bot[i], ring_top[i], ring_top[j]));
            tris.push((ring_bot[i], ring_top[j], ring_bot[j]));
            // Top cap (normal +Y)
            tris.push((center_top, ring_top[j], ring_top[i]));
            // Bottom cap (normal -Y)
            tris.push((center_bot, ring_bot[i], ring_bot[j]));
        }
        let mut f = std::fs::File::create(path).expect("create binary stl");
        let mut header = [0u8; 80];
        let label = b"Hainbuch CAD Watertight STL Scaling Probe";
        header[..label.len()].copy_from_slice(label);
        f.write_all(&header).expect("write stl header");
        f.write_all(&(tris.len() as u32).to_le_bytes())
            .expect("write tri count");
        for (a, b, c) in &tris {
            let ux = b[0] - a[0];
            let uy = b[1] - a[1];
            let uz = b[2] - a[2];
            let vx = c[0] - a[0];
            let vy = c[1] - a[1];
            let vz = c[2] - a[2];
            let nx = uy * vz - uz * vy;
            let ny = uz * vx - ux * vz;
            let nz = ux * vy - uy * vx;
            let len = (nx * nx + ny * ny + nz * nz).sqrt().max(1e-12);
            for val in [
                nx / len,
                ny / len,
                nz / len,
                a[0],
                a[1],
                a[2],
                b[0],
                b[1],
                b[2],
                c[0],
                c[1],
                c[2],
            ] {
                f.write_all(&val.to_le_bytes()).expect("write float");
            }
            f.write_all(&0u16.to_le_bytes()).expect("write attr");
        }
        tris.len()
    }

    #[test]
    fn heavy_step_hcad_and_stl_load_profile_telemetry() {
        let dir = unique_test_dir("load_profile");
        let dn110_hcad = examples_dir().join("spannflansch_dn110.hcad");
        let futter_hcad = examples_dir().join("futterkoerper_toplus_mini_65_ap140_10000747.hcad");
        assert!(dn110_hcad.is_file());
        assert!(futter_hcad.is_file());

        let mut loader = BackgroundFileLoader::new();

        // 1. DN110 .hcad
        let _ = loader.start_open(dn110_hcad.clone(), 0.15);
        let done_dn110 = wait_for_loader(&mut loader, Duration::from_secs(60));
        let dn110_ms = done_dn110.elapsed_ms;
        let dn110_solid = match done_dn110.result {
            Ok(FileLoadPayload::Part { out, .. }) => out.solid.expect("DN110 solid"),
            other => panic!("expected DN110 Part payload, got {:?}", other.err()),
        };

        // 2. Export DN110.step and measure BackgroundFileLoader load
        let dn110_step = dir.join("DN110.step");
        dn110_solid
            .export_step(&dn110_step)
            .expect("export DN110.step");
        let _ = loader.start_open(dn110_step.clone(), 0.15);
        let done_step = wait_for_loader(&mut loader, Duration::from_secs(60));
        let step_ms = done_step.elapsed_ms;
        assert!(done_step.result.is_ok(), "DN110.step load must succeed");

        // 3. Futterkoerper .hcad
        let _ = loader.start_open(futter_hcad.clone(), 0.15);
        let done_futter = wait_for_loader(&mut loader, Duration::from_secs(120));
        let futter_ms = done_futter.elapsed_ms;
        assert!(
            done_futter.result.is_ok(),
            "Futterkoerper .hcad load must succeed: {:?}",
            done_futter.result.err()
        );

        // 4. Watertight ~2,000-triangle binary STL (500 radial segments = 2,000 triangles)
        let stl_2k = dir.join("probe_2k.stl");
        let n_2k = write_watertight_cylinder_binary_stl(&stl_2k, 500);
        assert_eq!(n_2k, 2_000);
        let _ = loader.start_open(stl_2k.clone(), 0.15);
        let done_2k = wait_for_loader(&mut loader, Duration::from_secs(120));
        let stl_2k_ms = done_2k.elapsed_ms;
        assert!(
            done_2k.result.is_ok(),
            "2,000-tri STL load must succeed: {:?}",
            done_2k.result.err()
        );

        // 5. Watertight ~10,000-triangle binary STL (2,500 radial segments = 10,000 triangles)
        let stl_10k = dir.join("probe_10k.stl");
        let n_10k = write_watertight_cylinder_binary_stl(&stl_10k, 2_500);
        assert_eq!(n_10k, 10_000);
        let _ = loader.start_open(stl_10k.clone(), 0.15);
        let done_10k = wait_for_loader(&mut loader, Duration::from_secs(300));
        let stl_10k_ms = done_10k.elapsed_ms;
        assert!(
            done_10k.result.is_ok(),
            "10,000-tri STL load must succeed: {:?}",
            done_10k.result.err()
        );

        eprintln!(
            "[FILE_LOADER_PROFILE] DN110.hcad={dn110_ms:.1}ms | DN110.step={step_ms:.1}ms | Futterkoerper.hcad={futter_ms:.1}ms | STL_2000tri={stl_2k_ms:.1}ms | STL_10000tri={stl_10k_ms:.1}ms"
        );

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn c19c7_bug4_async_assembly_open_solves_in_background_with_progress_and_cancel() {
        let hcasm_path = examples_dir().join("hainbuch_toplus_mini_65_ap140_10000747.hcasm");
        assert!(hcasm_path.is_file());

        let mut loader = BackgroundFileLoader::new();
        let gen = loader.start_open(hcasm_path.clone(), 0.25);
        let mut saw_phases: Vec<String> = Vec::new();
        let mut max_stage_total: u8 = 0;

        let deadline = Instant::now() + Duration::from_secs(180);
        let done = loop {
            if let Some(p) = loader.progress() {
                max_stage_total = max_stage_total.max(p.stage_total);
                if saw_phases.last().map(String::as_str) != Some(p.phase_de.as_str()) {
                    saw_phases.push(p.phase_de.clone());
                }
            }
            if let Some(done) = loader.poll() {
                break done;
            }
            assert!(
                Instant::now() < deadline,
                "timeout loading assembly; saw_phases={saw_phases:?}"
            );
            std::thread::sleep(Duration::from_millis(5));
        };
        assert_eq!(done.generation, gen);
        assert!(
            done.result.is_ok(),
            "assembly open failed: {:?}",
            done.result.err()
        );
        assert!(
            max_stage_total >= 4
                && saw_phases
                    .iter()
                    .any(|ph| ph.contains("gelöst") || ph.contains("Komponente")),
            "Async .hcasm load must solve assembly off UI thread with per-component progress (stage_total={max_stage_total}, phases={saw_phases:?})"
        );
        let solved = loader
            .take_solved_assembly(gen)
            .expect("solved AssemblyBuildOutput must be ready immediately after async open");
        assert!(
            !solved.components.is_empty(),
            "Solved assembly must contain built components"
        );
        assert!(
            solved
                .components
                .iter()
                .any(|c| !c.mesh.positions.is_empty()),
            "Solved assembly components must have world meshes ready for 3D rendering"
        );

        // Also verify cooperative cancellation mid-assembly-solve returns cancelled without hanging!
        let cancel_gen = loader.start_open(hcasm_path, 0.25);
        loader.cancel_active();
        let cancel_done = wait_for_loader(&mut loader, Duration::from_secs(30));
        assert_eq!(cancel_done.generation, cancel_gen);
        match cancel_done.result {
            Err(err) => assert!(err.cancelled, "expected cancelled error, got {err:?}"),
            Ok(_) => panic!("cancelled assembly load must NEVER return Ok"),
        }
        assert!(
            loader.take_solved_assembly(cancel_gen).is_none(),
            "cancelled assembly load must NOT expose solved output"
        );
    }
}
