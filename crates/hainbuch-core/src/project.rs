//! Portable `.hcproj` CAD Project Package (standard PKWARE ZIP container with SHA-256 integrity).
//!
//! Layout inside `<name>.hcproj`:
//! - `manifest.json`         – project metadata, format version, embedded STEP mapping & SHA-256 inventory
//! - `parts/<name>.hcad`     – parametric PartDocument with portable relative `imports/...` paths
//! - `imports/<step_file>`   – embedded copy of EVERY external STEP file referenced by `ImportedStep`
//! - `drawings/drawing.hcdrw`– technical drawing configuration, manual dimensions & audit history
//! - `assembly/assembly.hcasm` – optional 6-DOF assembly document
//! - `history/revisions.json`– consolidated revision audit trail

use crate::assembly::{AssemblyDocument, ComponentSource};
use crate::drawing::{sha256_hex, DrawingDocument, DrawingRevisionEntry};
use crate::{CoreError, FeatureKind, PartDocument};
use flate2::read::DeflateDecoder;
use flate2::write::DeflateEncoder;
use flate2::Compression;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::io::{Read, Write as _};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

pub const PROJECT_PACKAGE_VERSION: u32 = 1;
/// Maximum JSON document size accepted when loading `.hcad` or `.hcasm` files (128 MiB).
pub const MAX_DOCUMENT_JSON_BYTES: usize = 128 * 1024 * 1024;
/// Maximum total uncompressed payload allowed across all entries in a `.hcproj` ZIP archive (128 MiB).
pub const MAX_TOTAL_UNCOMPRESSED_BYTES: usize = 128 * 1024 * 1024;
/// Maximum uncompressed size allowed for a single entry in a `.hcproj` ZIP archive (128 MiB).
pub const MAX_ENTRY_BYTES: usize = 128 * 1024 * 1024;
/// Maximum on-disk `.hcproj` archive file size accepted when opening (144 MiB).
const MAX_ARCHIVE_FILE_BYTES: usize = MAX_TOTAL_UNCOMPRESSED_BYTES + 16 * 1024 * 1024;
/// Maximum number of entries allowed inside a `.hcproj` ZIP archive.
const MAX_ZIP_ENTRIES: usize = 16_384;
/// Maximum recursion depth for nested subassemblies inside `.hcproj`.
const MAX_SUBASSEMBLY_DEPTH: usize = 64;
/// Maximum byte length of a single archive path segment.
const MAX_PATH_SEGMENT_BYTES: usize = 255;
/// Maximum byte length of a full archive path.
const MAX_ARCHIVE_PATH_BYTES: usize = 1024;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ProjectManifest {
    pub schema_version: u32,
    pub project_name: String,
    pub created_utc_epoch_s: u64,
    pub active_part_entry: String,
    pub drawing_entry: Option<String>,
    pub assembly_entry: Option<String>,
    /// Map of archive path (e.g. `"imports/flansch.step"`) -> SHA-256 hex digest.
    pub sha256_inventory: BTreeMap<String, String>,
}

/// Indicates how [`ProjectPackage::recover_and_open_hcproj`] obtained the opened archive.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ProjectRecoverySource {
    /// Opened directly from the primary `.hcproj` file.
    Primary,
    /// Primary `.hcproj` was missing, empty, or physically truncated mid-write and was atomically
    /// restored from its verified sibling backup archive.
    RestoredFromBackup,
}

/// Audit summary produced by [`ProjectPackage::recover_and_open_hcproj`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ProjectRecoveryReport {
    pub source: ProjectRecoverySource,
    pub recovered_from: Option<PathBuf>,
    pub cleaned_temp_files: Vec<PathBuf>,
    pub removed_stale_backup: bool,
}

#[derive(Debug, Clone)]
pub struct ProjectPackage {
    pub project_name: String,
    pub part: PartDocument,
    pub drawing: Option<DrawingDocument>,
    pub assembly: Option<AssemblyDocument>,
    pub revisions: Vec<DrawingRevisionEntry>,
    /// Optional cryptographically sealed Engineering Evidence Graph & bounded structural FEM
    /// revision ledger archived as `"evidence.json"` (covered by `manifest.json`'s `sha256_inventory`).
    pub evidence_envelope: Option<crate::evidence::PersistedEvidenceEnvelope>,
    /// Workspace directory where embedded external imports were extracted (if opened from `.hcproj`).
    pub extracted_dir: Option<PathBuf>,
}

struct ValidatedProjectArchive {
    project_name: String,
    part: PartDocument,
    drawing: Option<DrawingDocument>,
    assembly: Option<AssemblyDocument>,
    revisions: Vec<DrawingRevisionEntry>,
    evidence_envelope: Option<crate::evidence::PersistedEvidenceEnvelope>,
    imports_to_extract: Vec<(String, Vec<u8>)>,
}

impl ProjectPackage {
    pub fn from_part(
        part: PartDocument,
        drawing: Option<DrawingDocument>,
        assembly: Option<AssemblyDocument>,
    ) -> Self {
        Self::from_part_with_evidence(part, drawing, assembly, None)
    }

    pub fn from_part_with_evidence(
        part: PartDocument,
        drawing: Option<DrawingDocument>,
        assembly: Option<AssemblyDocument>,
        evidence_envelope: Option<crate::evidence::PersistedEvidenceEnvelope>,
    ) -> Self {
        let revisions = drawing
            .as_ref()
            .map(|d| d.revision_history.clone())
            .unwrap_or_default();
        Self {
            project_name: part.name.clone(),
            part,
            drawing,
            assembly,
            revisions,
            evidence_envelope,
            extracted_dir: None,
        }
    }

    pub fn with_evidence_envelope(
        mut self,
        evidence_envelope: Option<crate::evidence::PersistedEvidenceEnvelope>,
    ) -> Self {
        self.evidence_envelope = evidence_envelope;
        self
    }

    /// Returns the deterministic sibling backup path used during crash-safe replacement of `path`.
    pub fn backup_path_for(path: &Path) -> PathBuf {
        backup_path_for_file(path)
    }

    /// Saves a self-contained portable `.hcproj` ZIP archive, embedding raw bytes of every
    /// referenced `ImportedStep` file under `imports/` so moving/deleting source files or opening
    /// on another Windows/macOS/Linux PC never breaks external geometry references.
    ///
    /// Uses exclusive `create_new` sibling staging (`openat(..., O_CREAT | O_EXCL | O_NOFOLLOW |
    /// O_CLOEXEC)` on Unix), full `fsync` durability barriers, durable pre-replacement backup
    /// preservation, and pinned parent-directory operations (`renameat`/`unlinkat`/`fstatat`/`fsync`
    /// on Unix) so pre-planted `.tmp` symlinks cannot redirect writes and mid-write failures never
    /// corrupt an existing `.hcproj` archive.
    pub fn save_hcproj(&self, path: &Path) -> Result<ProjectManifest, CoreError> {
        let stem = validate_target_stem(path, ".hcproj")?;
        preflight_check_save_target_not_symlink_labeled(path, stem, ".hcproj")?;
        let (manifest, zip_bytes) = self.build_hcproj_zip_bytes()?;
        atomic_write_file_with_backup_impl(
            path,
            stem,
            &zip_bytes,
            ".hcproj",
            Some("wiederherstellbar mit ProjectPackage::recover_and_open_hcproj"),
            None,
        )?;
        Ok(manifest)
    }

    /// Fault-injection seam for deterministic testing of `.hcproj` save, backup, rollback, and
    /// recovery under simulated metadata (`stat`/`fstat`), `fsync`, `rename`, and read I/O errors.
    /// Production callers MUST use [`Self::save_hcproj`].
    #[doc(hidden)]
    pub fn save_hcproj_with_fault_plan(
        &self,
        path: &Path,
        faults: &SaveIoFaultPlan,
    ) -> Result<ProjectManifest, CoreError> {
        let stem = validate_target_stem(path, ".hcproj")?;
        preflight_check_save_target_not_symlink_labeled(path, stem, ".hcproj")?;
        let (manifest, zip_bytes) = self.build_hcproj_zip_bytes()?;
        atomic_write_file_with_backup_impl(
            path,
            stem,
            &zip_bytes,
            ".hcproj",
            Some("wiederherstellbar mit ProjectPackage::recover_and_open_hcproj"),
            Some(faults),
        )?;
        Ok(manifest)
    }

    fn build_hcproj_zip_bytes(&self) -> Result<(ProjectManifest, Vec<u8>), CoreError> {
        let mut entries: Vec<(String, Vec<u8>)> = Vec::new();
        let mut inventory: BTreeMap<String, String> = BTreeMap::new();

        let mut portable_part = self.part.clone();
        portable_part.schema_version = crate::CURRENT_SCHEMA_VERSION;
        validate_finite_floats(&portable_part, ".hcproj Bauteil")?;
        let mut used_import_names: BTreeMap<String, usize> = BTreeMap::new();

        embed_part_steps(
            &mut portable_part,
            &mut used_import_names,
            &mut inventory,
            &mut entries,
        )?;

        let safe_part_name = sanitize_part_entry_stem(&self.project_name);
        let part_entry = format!("parts/{safe_part_name}.hcad");
        let part_bytes = serde_json::to_vec_pretty(&portable_part)?;
        inventory.insert(part_entry.clone(), sha256_hex(&part_bytes));
        entries.push((part_entry.clone(), part_bytes));

        let drawing_entry = if let Some(ref drw) = self.drawing {
            let e = "drawings/drawing.hcdrw".to_string();
            let bytes = serde_json::to_vec_pretty(drw)?;
            inventory.insert(e.clone(), sha256_hex(&bytes));
            entries.push((e.clone(), bytes));
            Some(e)
        } else {
            None
        };

        let assembly_entry = if let Some(ref asm) = self.assembly {
            let mut portable_asm = asm.clone();
            portable_asm.validate()?;
            embed_assembly_steps(
                &mut portable_asm,
                &mut used_import_names,
                &mut inventory,
                &mut entries,
                0,
            )?;
            let e = "assembly/assembly.hcasm".to_string();
            let bytes = serde_json::to_vec_pretty(&portable_asm)?;
            inventory.insert(e.clone(), sha256_hex(&bytes));
            entries.push((e.clone(), bytes));
            Some(e)
        } else {
            None
        };

        let rev_entry = "history/revisions.json".to_string();
        let rev_bytes = serde_json::to_vec_pretty(&self.revisions)?;
        inventory.insert(rev_entry.clone(), sha256_hex(&rev_bytes));
        entries.push((rev_entry, rev_bytes));

        if let Some(ref env) = self.evidence_envelope {
            let ev_bytes = env.to_json_vec().map_err(|e| {
                CoreError::InvalidDocument(format!(
                    "Ungueltiger oder unversiegelter Evidenz-Umschlag fuer .hcproj abgelehnt: {e}"
                ))
            })?;
            let ev_entry = crate::evidence::HCPROJ_EVIDENCE_ENTRY_PATH.to_string();
            inventory.insert(ev_entry.clone(), sha256_hex(&ev_bytes));
            entries.push((ev_entry, ev_bytes));
        }

        let now_s = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_secs())
            .unwrap_or(0);
        let manifest = ProjectManifest {
            schema_version: PROJECT_PACKAGE_VERSION,
            project_name: self.project_name.clone(),
            created_utc_epoch_s: now_s,
            active_part_entry: part_entry,
            drawing_entry,
            assembly_entry,
            sha256_inventory: inventory,
        };
        let manifest_bytes = serde_json::to_vec_pretty(&manifest)?;

        let mut all_entries = Vec::with_capacity(entries.len() + 1);
        all_entries.push(("manifest.json".to_string(), manifest_bytes));
        all_entries.extend(entries);

        let mut total_uncompressed: usize = 0;
        for (ename, edata) in &all_entries {
            if edata.len() > MAX_ENTRY_BYTES {
                return Err(CoreError::InvalidDocument(format!(
                    ".hcproj Eintrag '{ename}' ueberschreitet maximale Groesse ({} > {MAX_ENTRY_BYTES} Bytes)",
                    edata.len()
                )));
            }
            total_uncompressed = total_uncompressed
                .checked_add(edata.len())
                .filter(|&tot| tot <= MAX_TOTAL_UNCOMPRESSED_BYTES)
                .ok_or_else(|| {
                    CoreError::InvalidDocument(format!(
                        ".hcproj Gesamtdatenmenge ueberschreitet Limit ({MAX_TOTAL_UNCOMPRESSED_BYTES} Bytes)"
                    ))
                })?;
        }

        let zip_bytes = write_zip_deflate(&all_entries)?;
        Ok((manifest, zip_bytes))
    }

    /// Opens a `.hcproj` archive strictly fail-closed:
    /// 1. Reads the archive through a bounded regular-file reader (`openat(..., O_NOFOLLOW |
    ///    O_NONBLOCK | O_CLOEXEC)` through a pinned parent `dirfd` on Unix; rejecting symlinks,
    ///    FIFOs, non-regular files, and size races).
    /// 2. Validates the entire ZIP structure, entry modes, cross-platform case/Unicode canonical
    ///    uniqueness, Windows/POSIX path safety, `manifest.json`, complete SHA-256 inventory, AND
    ///    all JSON payloads (`part.hcad`, `drawing.hcdrw`, `assembly.hcasm`, `revisions.json`)
    ///    strictly in memory BEFORE creating any directory or writing a single byte to `extract_dir`.
    /// 3. On Unix, walks and pins `extract_dir` and every relative subdirectory via POSIX `dirfd`
    ///    (`openat(O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC)` + `mkdirat` + `openat(O_EXCL |
    ///    O_NOFOLLOW)` + `fsync` + `renameat` + `unlinkat`) so concurrent/adversarial directory-to-
    ///    symlink swaps cannot redirect writes outside the pinned directory inodes. On non-Unix
    ///    (Windows), uses top-down `symlink_metadata` preflight and exclusive sibling staging.
    pub fn open_hcproj(path: &Path, extract_dir: &Path) -> Result<Self, CoreError> {
        let raw = read_regular_file_bounded(path, MAX_ARCHIVE_FILE_BYTES, ".hcproj Archiv")?;
        let validated = validate_hcproj_bytes_in_memory(&raw, extract_dir)?;
        extract_hcproj_archive_safe(extract_dir, &validated.imports_to_extract)?;
        Ok(Self {
            project_name: validated.project_name,
            part: validated.part,
            drawing: validated.drawing,
            assembly: validated.assembly,
            revisions: validated.revisions,
            evidence_envelope: validated.evidence_envelope,
            extracted_dir: Some(extract_dir.to_path_buf()),
        })
    }

    /// Deterministic step-hook entry point for adversarial directory-swap fault-injection tests
    /// running the full `.hcproj` open + extraction pipeline. Production callers MUST use
    /// [`Self::open_hcproj`].
    #[doc(hidden)]
    pub fn open_hcproj_with_step_hook<F>(
        path: &Path,
        extract_dir: &Path,
        hook: F,
    ) -> Result<Self, CoreError>
    where
        F: FnMut(ExtractStepEvent<'_>),
    {
        let raw = read_regular_file_bounded(path, MAX_ARCHIVE_FILE_BYTES, ".hcproj Archiv")?;
        let validated = validate_hcproj_bytes_in_memory(&raw, extract_dir)?;
        extract_hcproj_archive_safe_with_hook(extract_dir, &validated.imports_to_extract, hook)?;
        Ok(Self {
            project_name: validated.project_name,
            part: validated.part,
            drawing: validated.drawing,
            assembly: validated.assembly,
            revisions: validated.revisions,
            evidence_envelope: validated.evidence_envelope,
            extracted_dir: Some(extract_dir.to_path_buf()),
        })
    }

    /// Crash-recovery aware `.hcproj` opener.
    ///
    /// - If the primary archive at `path` is valid, opens it cleanly, removes orphaned incomplete
    ///   staging `.tmp` files and any leftover `.bak` file, and reports
    ///   [`ProjectRecoverySource::Primary`].
    /// - If the primary archive is missing, empty (0 bytes), or physically truncated mid-write
    ///   (`PK\x03\x04` prefix without complete ZIP structure) AND a valid, non-symlink sibling
    ///   backup exists at [`Self::backup_path_for`], validates the backup strictly in memory,
    ///   extracts safely, atomically restores the backup to `path`, cleans up stale artifacts, and
    ///   reports [`ProjectRecoverySource::RestoredFromBackup`].
    /// - If the primary archive is a complete ZIP that fails integrity/security checks (e.g.
    ///   SHA-256 mismatch, bad CRC, hostile path/symlink/collision, invalid manifest/JSON) or is
    ///   a symlink/non-regular file, **fails closed** without ever masking tampering via `.bak`.
    pub fn recover_and_open_hcproj(
        path: &Path,
        extract_dir: &Path,
    ) -> Result<(Self, ProjectRecoveryReport), CoreError> {
        let primary_err = match inspect_existing_regular_target(path, ".hcproj Archiv")? {
            TargetPresence::Missing => Some(CoreError::Io(std::io::Error::new(
                std::io::ErrorKind::NotFound,
                format!("Primaeres .hcproj Archiv fehlt: '{}'", path.display()),
            ))),
            TargetPresence::RegularFile => {
                let raw =
                    read_regular_file_bounded(path, MAX_ARCHIVE_FILE_BYTES, ".hcproj Archiv")?;
                if raw.is_empty() {
                    Some(CoreError::InvalidDocument(
                        "Datei ist leer (0 Bytes, moeglicher Schreibabbruch)".into(),
                    ))
                } else {
                    match validate_hcproj_bytes_in_memory(&raw, extract_dir) {
                        Ok(validated) => {
                            extract_hcproj_archive_safe(
                                extract_dir,
                                &validated.imports_to_extract,
                            )?;
                            let cleaned_temp_files = cleanup_stale_sibling_temps(path);
                            let removed_stale_backup = remove_stale_backup_if_regular(path);
                            let pkg = Self {
                                project_name: validated.project_name,
                                part: validated.part,
                                drawing: validated.drawing,
                                assembly: validated.assembly,
                                revisions: validated.revisions,
                                evidence_envelope: validated.evidence_envelope,
                                extracted_dir: Some(extract_dir.to_path_buf()),
                            };
                            return Ok((
                                pkg,
                                ProjectRecoveryReport {
                                    source: ProjectRecoverySource::Primary,
                                    recovered_from: None,
                                    cleaned_temp_files,
                                    removed_stale_backup,
                                },
                            ));
                        }
                        Err(err) => {
                            // Only treat physically truncated ZIP writes as crash-recoverable;
                            // never silently mask tampered/hostile archives via `.bak`.
                            if is_physically_truncated_zip(&raw) {
                                Some(err)
                            } else {
                                return Err(err);
                            }
                        }
                    }
                }
            }
        };

        let original_err = primary_err.unwrap_or_else(|| {
            CoreError::InvalidDocument("Unbekannter Fehler beim Oeffnen von .hcproj".into())
        });
        let backup_path = Self::backup_path_for(path);
        match inspect_existing_regular_target(&backup_path, ".hcproj Backup")? {
            TargetPresence::Missing => return Err(original_err),
            TargetPresence::RegularFile => {}
        }

        let backup_raw = read_regular_file_bounded(
            &backup_path,
            MAX_ARCHIVE_FILE_BYTES,
            ".hcproj Backup-Archiv",
        )?;
        let validated = validate_hcproj_bytes_in_memory(&backup_raw, extract_dir)?;
        // Validate and extract into extract_dir before mutating primary path on disk.
        extract_hcproj_archive_safe(extract_dir, &validated.imports_to_extract)?;

        let stem = validate_target_stem(path, ".hcproj")?;
        atomic_write_file_durable(path, stem, &backup_raw)?;
        let removed_stale_backup = remove_stale_backup_if_regular(path);
        let cleaned_temp_files = cleanup_stale_sibling_temps(path);

        let pkg = Self {
            project_name: validated.project_name,
            part: validated.part,
            drawing: validated.drawing,
            assembly: validated.assembly,
            revisions: validated.revisions,
            evidence_envelope: validated.evidence_envelope,
            extracted_dir: Some(extract_dir.to_path_buf()),
        };
        Ok((
            pkg,
            ProjectRecoveryReport {
                source: ProjectRecoverySource::RestoredFromBackup,
                recovered_from: Some(backup_path),
                cleaned_temp_files,
                removed_stale_backup,
            },
        ))
    }
}

/// Deterministic step-point events emitted by [`extract_hcproj_with_step_hook`] and
/// [`ProjectPackage::open_hcproj_with_step_hook`] solely for adversarial directory-swap
/// fault-injection tests. Production calls pass a zero-sized no-op closure with zero overhead.
#[doc(hidden)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ExtractStepEvent<'a> {
    /// Fired immediately after the extraction root directory is opened/created and pinned as a
    /// Unix `dirfd` (`OwnedFd`), right BEFORE entering or creating any relative subdirectory.
    AfterPinRoot,
    /// Fired immediately before entering or creating relative subdirectory `relative_dir`
    /// (e.g. `"assets"`, `"assets/sub"`, or `"imports"`) via `mkdirat` + `openat(O_DIRECTORY | O_NOFOLLOW)`.
    BeforeEnterSubdir { relative_dir: &'a str },
    /// Fired immediately after relative subdirectory `relative_dir` has been opened and pinned as
    /// an `OwnedFd`, right BEFORE staging exclusive temporary files inside it.
    AfterPinSubdir { relative_dir: &'a str },
    /// Fired immediately after all temp files are written & fsynced inside their pinned `dirfd`s
    /// and pre-commit chain verification succeeded, right BEFORE `renameat` commits `relative_path`.
    BeforeCommitFile { relative_path: &'a str },
}

/// Deterministic I/O fault-injection plan for [`ProjectPackage::save_hcproj_with_fault_plan`],
/// covering simulated metadata (`stat`/`fstat`), `fsync`, `rename`, and read I/O failures.
///
/// Note on platform verification scope: `simulate_windows_delete_before_rename` exercises the
/// Windows delete-before-rename and rollback state machine deterministically on macOS/Linux;
/// native Windows runtime execution awaits a hosted Windows CI runner.
#[doc(hidden)]
#[derive(Debug, Clone, Default)]
pub struct SaveIoFaultPlan {
    pub simulate_windows_delete_before_rename: bool,
    pub fail_backup_read: Option<std::io::ErrorKind>,
    pub fail_stage_fstat: Option<std::io::ErrorKind>,
    pub fail_stage_fsync: Option<std::io::ErrorKind>,
    pub rename_failures: Vec<Option<std::io::ErrorKind>>,
    pub fail_remove_dest: Option<std::io::ErrorKind>,
    pub stat_probe_failures: Vec<Option<std::io::ErrorKind>>,
    pub fail_dir_fsync: Option<std::io::ErrorKind>,
    pub suppress_real_rename_on_ok_index: Option<usize>,
}

/// Private, strictly encapsulated Unix `dirfd`-pinned syscall layer using `libc` and
/// `std::os::fd::OwnedFd` RAII (all `unsafe` in `project.rs` lives exclusively in this module).
///
/// # OS/Kernel Guarantees & Honest Residual Boundaries
/// - **Uniform POSIX.1-2008 strategy (macOS & Linux):** Uses component-wise
///   `openat(..., O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC)` rather than Linux-only
///   `openat2(RESOLVE_NO_SYMLINKS | RESOLVE_BENEATH)` so behavior is identical on macOS and Linux
///   (including Linux kernels < 5.6 and seccomp-filtered containers).
/// - **macOS system prefix exception:** On macOS ONLY, top-level `/tmp`, `/var`, and `/etc`
///   symlinks are accepted iff `readlinkat("/", seg)` literally equals `"private/<seg>"` (or
///   `"/private/<seg>"`), after which traversal still steps through `"private"` and `<seg>` with
///   `O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC`. No other symlink is ever followed.
/// - **Zero FD leaks & strict hygiene:** Every descriptor is opened with `O_CLOEXEC` and wrapped
///   in `OwnedFd`; every interruptible syscall retries strictly on `EINTR`; every single-segment
///   name is checked for NUL bytes, empty strings, `"."`, `".."`, and `'/'`.
/// - **Residual boundaries:**
///   1. If an adversary moves/replaces the caller-supplied root directory path *before*
///      `open_dir_pinned_root` opens that component, the walk opens whatever real non-symlink
///      directory exists at open time (still rejecting any symlink with `ELOOP`).
///   2. Once a directory FD is pinned, child `mkdirat`/`openat`/`renameat`/`unlinkat`/`fstatat`/
///      `fsync` operations target that pinned inode even if an external pathname is swapped;
///      pre-commit and post-commit re-walks detect external swaps and fail closed.
///   3. Non-Unix targets (Windows) do not compile this module and use `std` path checks plus the
///      `FileReplaceOps` fault-injection state machine (native Windows CI remains pending).
#[cfg(unix)]
mod unix_dirfd {
    use std::ffi::{CString, OsStr, OsString};
    use std::fs::File;
    use std::io;
    use std::mem::MaybeUninit;
    use std::os::fd::{AsFd, AsRawFd, BorrowedFd, FromRawFd, OwnedFd};
    use std::os::unix::ffi::OsStrExt;
    use std::path::{Component, Path};

    const DIR_MODE: libc::mode_t = 0o700;
    const FILE_MODE: libc::c_uint = 0o600;

    pub(super) fn is_eloop(err: &io::Error) -> bool {
        #[cfg(any(target_os = "freebsd", target_os = "dragonfly"))]
        {
            matches!(err.raw_os_error(), Some(libc::ELOOP | libc::EMLINK))
        }
        #[cfg(not(any(target_os = "freebsd", target_os = "dragonfly")))]
        {
            err.raw_os_error() == Some(libc::ELOOP)
        }
    }

    pub(super) fn is_enotdir(err: &io::Error) -> bool {
        err.raw_os_error() == Some(libc::ENOTDIR)
    }

    #[allow(clippy::unnecessary_cast)]
    pub(super) fn mode_is_dir(mode: u32) -> bool {
        (mode & (libc::S_IFMT as u32)) == (libc::S_IFDIR as u32)
    }

    #[allow(clippy::unnecessary_cast)]
    pub(super) fn mode_is_reg(mode: u32) -> bool {
        (mode & (libc::S_IFMT as u32)) == (libc::S_IFREG as u32)
    }

    #[allow(clippy::unnecessary_cast)]
    pub(super) fn mode_is_symlink(mode: u32) -> bool {
        (mode & (libc::S_IFMT as u32)) == (libc::S_IFLNK as u32)
    }

    fn retry_eintr_fd(mut op: impl FnMut() -> libc::c_int) -> io::Result<OwnedFd> {
        loop {
            let fd = op();
            if fd >= 0 {
                // SAFETY: `fd` is a newly created, valid, exclusively owned file descriptor
                // returned by a POSIX open/openat syscall.
                return Ok(unsafe { OwnedFd::from_raw_fd(fd) });
            }
            let err = io::Error::last_os_error();
            if err.kind() != io::ErrorKind::Interrupted {
                return Err(err);
            }
        }
    }

    fn retry_eintr_unit(mut op: impl FnMut() -> libc::c_int) -> io::Result<()> {
        loop {
            if op() == 0 {
                return Ok(());
            }
            let err = io::Error::last_os_error();
            if err.kind() != io::ErrorKind::Interrupted {
                return Err(err);
            }
        }
    }

    fn cstr_single_segment_os(seg: &OsStr) -> io::Result<CString> {
        let bytes = seg.as_bytes();
        if bytes.is_empty() || bytes == b"." || bytes == b".." || bytes.contains(&b'/') {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "invalid single path segment for dirfd operation",
            ));
        }
        CString::new(bytes).map_err(|_| {
            io::Error::new(
                io::ErrorKind::InvalidInput,
                "interior NUL byte rejected in path segment",
            )
        })
    }

    fn cstr_single_segment(seg: &str) -> io::Result<CString> {
        cstr_single_segment_os(OsStr::new(seg))
    }

    fn open_fs_root() -> io::Result<OwnedFd> {
        let root_c = CString::new("/")
            .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "invalid root path"))?;
        let flags = libc::O_RDONLY | libc::O_DIRECTORY | libc::O_CLOEXEC;
        retry_eintr_fd(|| {
            // SAFETY: `root_c` is a valid NUL-terminated path and `O_CREAT` is unset.
            unsafe { libc::open(root_c.as_ptr(), flags) }
        })
    }

    fn normalize_dir_open_err(
        parent_fd: BorrowedFd<'_>,
        segment: &OsStr,
        err: io::Error,
    ) -> io::Error {
        // On macOS/XNU, `openat(..., O_DIRECTORY | O_NOFOLLOW)` returns `ENOTDIR` rather than
        // `ELOOP` when `segment` is a symlink. Access was already denied atomically by the kernel;
        // classify via `fstatat(AT_SYMLINK_NOFOLLOW)` purely for uniform `ELOOP` reporting across
        // macOS and Linux.
        if is_enotdir(&err) {
            if let Ok((_, _, mode, _)) = fstatat_nofollow_in_dir_os(parent_fd, segment) {
                if mode_is_symlink(mode) {
                    return io::Error::from_raw_os_error(libc::ELOOP);
                }
            }
        }
        err
    }

    pub(super) fn open_subdir_nofollow_os(
        parent_fd: BorrowedFd<'_>,
        segment: &OsStr,
    ) -> io::Result<OwnedFd> {
        let c_seg = cstr_single_segment_os(segment)?;
        let flags = libc::O_RDONLY | libc::O_DIRECTORY | libc::O_NOFOLLOW | libc::O_CLOEXEC;
        retry_eintr_fd(|| {
            // SAFETY: `parent_fd` is a valid borrowed directory FD, `c_seg` is a valid
            // NUL-terminated single segment, and `O_CREAT` is unset.
            unsafe { libc::openat(parent_fd.as_raw_fd(), c_seg.as_ptr(), flags) }
        })
        .map_err(|e| normalize_dir_open_err(parent_fd, segment, e))
    }

    #[cfg(target_os = "macos")]
    fn readlink_in_dir_os(dir_fd: BorrowedFd<'_>, segment: &OsStr) -> io::Result<Vec<u8>> {
        let c_seg = cstr_single_segment_os(segment)?;
        let mut buf = [0u8; 256];
        loop {
            // SAFETY: `dir_fd` is valid, `c_seg` is NUL-terminated, and `buf` is writable for
            // `buf.len()` bytes.
            let n = unsafe {
                libc::readlinkat(
                    dir_fd.as_raw_fd(),
                    c_seg.as_ptr(),
                    buf.as_mut_ptr().cast::<libc::c_char>(),
                    buf.len(),
                )
            };
            if n >= 0 {
                let len = n as usize;
                if len >= buf.len() {
                    return Err(io::Error::new(
                        io::ErrorKind::InvalidData,
                        "macOS system prefix symlink target unexpectedly long",
                    ));
                }
                return Ok(buf[..len].to_vec());
            }
            let err = io::Error::last_os_error();
            if err.kind() != io::ErrorKind::Interrupted {
                return Err(err);
            }
        }
    }

    #[cfg(target_os = "macos")]
    fn try_open_macos_root_system_prefix(
        root_fd: BorrowedFd<'_>,
        seg: &OsStr,
    ) -> io::Result<Option<(OwnedFd, OwnedFd)>> {
        let (expected_rel, expected_abs): (&[u8], &[u8]) = match seg.as_bytes() {
            b"tmp" => (b"private/tmp", b"/private/tmp"),
            b"var" => (b"private/var", b"/private/var"),
            b"etc" => (b"private/etc", b"/private/etc"),
            _ => return Ok(None),
        };
        let target = readlink_in_dir_os(root_fd, seg)?;
        if target.as_slice() != expected_rel && target.as_slice() != expected_abs {
            return Ok(None);
        }
        // Step through `private` and `<seg>` strictly with O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC.
        let private_fd = open_subdir_nofollow_os(root_fd, OsStr::new("private"))?;
        let sub_fd = open_subdir_nofollow_os(private_fd.as_fd(), seg)?;
        Ok(Some((private_fd, sub_fd)))
    }

    enum WalkComp {
        Normal(OsString),
        ParentDir,
    }

    fn collect_absolute_walk_components(
        path: &Path,
        allow_parent_dir: bool,
    ) -> io::Result<Vec<WalkComp>> {
        let abs = if path.is_absolute() {
            path.to_path_buf()
        } else {
            std::env::current_dir()?.join(path)
        };
        let mut comps = Vec::new();
        for comp in abs.components() {
            match comp {
                Component::RootDir | Component::CurDir => {}
                Component::Normal(seg) => {
                    let _ = cstr_single_segment_os(seg)?;
                    comps.push(WalkComp::Normal(seg.to_os_string()));
                }
                Component::ParentDir if allow_parent_dir => comps.push(WalkComp::ParentDir),
                Component::ParentDir | Component::Prefix(_) => {
                    return Err(io::Error::new(
                        io::ErrorKind::InvalidInput,
                        format!(
                            "parent '..' traversal rejected in pinned dirfd root walk: '{}'",
                            path.display()
                        ),
                    ));
                }
            }
        }
        Ok(comps)
    }

    fn step_existing_dir_stack(stack: &mut Vec<OwnedFd>, seg: &OsStr) -> io::Result<()> {
        let depth = stack.len().saturating_sub(1);
        let top_res = match stack.last() {
            Some(fd) => open_subdir_nofollow_os(fd.as_fd(), seg),
            None => {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidInput,
                    "empty dirfd stack",
                ));
            }
        };
        match top_res {
            Ok(next_fd) => {
                stack.push(next_fd);
                Ok(())
            }
            Err(err) => {
                #[cfg(target_os = "macos")]
                if depth == 0 && is_eloop(&err) {
                    let macos_res = match stack.last() {
                        Some(fd) => try_open_macos_root_system_prefix(fd.as_fd(), seg)?,
                        None => None,
                    };
                    if let Some((private_fd, sub_fd)) = macos_res {
                        stack.push(private_fd);
                        stack.push(sub_fd);
                        return Ok(());
                    }
                }
                #[cfg(not(target_os = "macos"))]
                let _ = depth;
                Err(err)
            }
        }
    }

    /// Walks `path` component-by-component from `/` using
    /// `openat(cur_fd, comp, O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC)`.
    /// Respects only exact verified macOS `/tmp -> private/tmp`, `/var -> private/var`,
    /// `/etc -> private/etc` top-level symlinks, NEVER follows symlinks anywhere else, and
    /// strictly rejects `..` (`ParentDir`) components.
    pub(super) fn open_dir_pinned_root(path: &Path) -> io::Result<OwnedFd> {
        open_dir_pinned_root_impl(path, false)
    }

    /// Variant of [`open_dir_pinned_root`] for caller-supplied document file paths (e.g.
    /// `<crate>/../../examples/file.hcad`): still opens EVERY directory component before `..` with
    /// `O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC` (so `symlink/../x` fails closed with
    /// `ELOOP`) and pops `..` strictly from the verified non-symlink `dirfd` stack.
    pub(super) fn open_dir_pinned_root_allow_parent(path: &Path) -> io::Result<OwnedFd> {
        open_dir_pinned_root_impl(path, true)
    }

    fn open_dir_pinned_root_impl(path: &Path, allow_parent_dir: bool) -> io::Result<OwnedFd> {
        let comps = collect_absolute_walk_components(path, allow_parent_dir)?;
        let mut stack = vec![open_fs_root()?];
        for comp in &comps {
            match comp {
                WalkComp::Normal(seg) => step_existing_dir_stack(&mut stack, seg.as_os_str())?,
                WalkComp::ParentDir => {
                    if stack.len() > 1 {
                        let _ = stack.pop();
                    }
                }
            }
        }
        stack.pop().ok_or_else(|| {
            io::Error::new(
                io::ErrorKind::InvalidInput,
                "empty dirfd stack after root walk",
            )
        })
    }

    /// Walks `path` component-by-component from `/` until either all segments are opened or the
    /// first `NotFound` component is reached, returning `(deepest_existing_fd, missing_segments)`.
    /// Strictly rejects symlinks (`ELOOP`), non-directories (`ENOTDIR`), and `..` components.
    pub(super) fn walk_existing_prefix_pinned(path: &Path) -> io::Result<(OwnedFd, Vec<OsString>)> {
        walk_existing_prefix_pinned_impl(path, false)
    }

    /// Caller-supplied document path variant of [`walk_existing_prefix_pinned`] allowing `..`
    /// strictly over already-verified non-symlink directories (rejecting `symlink/../x` with
    /// `ELOOP` and `nonexistent/../x` with `InvalidInput`).
    pub(super) fn walk_existing_prefix_pinned_allow_parent(
        path: &Path,
    ) -> io::Result<(OwnedFd, Vec<OsString>)> {
        walk_existing_prefix_pinned_impl(path, true)
    }

    fn walk_existing_prefix_pinned_impl(
        path: &Path,
        allow_parent_dir: bool,
    ) -> io::Result<(OwnedFd, Vec<OsString>)> {
        let comps = collect_absolute_walk_components(path, allow_parent_dir)?;
        let mut stack = vec![open_fs_root()?];
        for (idx, comp) in comps.iter().enumerate() {
            match comp {
                WalkComp::Normal(seg) => match step_existing_dir_stack(&mut stack, seg.as_os_str())
                {
                    Ok(()) => {}
                    Err(e) if e.kind() == io::ErrorKind::NotFound => {
                        let mut missing = Vec::with_capacity(comps.len().saturating_sub(idx));
                        for rem in &comps[idx..] {
                            match rem {
                                WalkComp::Normal(s) => missing.push(s.clone()),
                                WalkComp::ParentDir => {
                                    return Err(io::Error::new(
                                        io::ErrorKind::InvalidInput,
                                        format!(
                                            "parent '..' traversal over non-existent directory rejected: '{}'",
                                            path.display()
                                        ),
                                    ));
                                }
                            }
                        }
                        let cur_fd = stack.pop().ok_or_else(|| {
                            io::Error::new(
                                io::ErrorKind::InvalidInput,
                                "empty dirfd stack after prefix walk",
                            )
                        })?;
                        return Ok((cur_fd, missing));
                    }
                    Err(e) => return Err(e),
                },
                WalkComp::ParentDir => {
                    if stack.len() > 1 {
                        let _ = stack.pop();
                    }
                }
            }
        }
        let cur_fd = stack.pop().ok_or_else(|| {
            io::Error::new(
                io::ErrorKind::InvalidInput,
                "empty dirfd stack after prefix walk",
            )
        })?;
        Ok((cur_fd, Vec::new()))
    }

    /// Creates missing directory `segment` via `mkdirat(parent_fd, segment, 0o700)` (ignoring
    /// `EEXIST`) and immediately opens it with `openat(..., O_RDONLY | O_DIRECTORY | O_NOFOLLOW |
    /// O_CLOEXEC)` — immune to a concurrent or pre-existing symlink swap at `segment`.
    pub(super) fn open_or_create_subdir_pinned_os(
        parent_fd: BorrowedFd<'_>,
        segment: &OsStr,
    ) -> io::Result<OwnedFd> {
        let c_seg = cstr_single_segment_os(segment)?;
        let mkdir_res = retry_eintr_unit(|| {
            // SAFETY: `parent_fd` is a valid directory FD and `c_seg` is a NUL-terminated single
            // segment name.
            unsafe { libc::mkdirat(parent_fd.as_raw_fd(), c_seg.as_ptr(), DIR_MODE) }
        });
        match mkdir_res {
            Ok(()) => {}
            Err(e) if e.raw_os_error() == Some(libc::EEXIST) => {}
            Err(e) => return Err(e),
        }
        let flags = libc::O_RDONLY | libc::O_DIRECTORY | libc::O_NOFOLLOW | libc::O_CLOEXEC;
        retry_eintr_fd(|| {
            // SAFETY: `parent_fd` is valid, `c_seg` is a NUL-terminated single segment, and
            // `O_CREAT` is unset.
            unsafe { libc::openat(parent_fd.as_raw_fd(), c_seg.as_ptr(), flags) }
        })
        .map_err(|e| normalize_dir_open_err(parent_fd, segment, e))
    }

    pub(super) fn open_or_create_subdir_pinned(
        parent_fd: BorrowedFd<'_>,
        segment: &str,
    ) -> io::Result<OwnedFd> {
        open_or_create_subdir_pinned_os(parent_fd, OsStr::new(segment))
    }

    /// Creates a new regular file exclusively inside `dir_fd` via
    /// `openat(dir_fd, filename, O_WRONLY | O_CREAT | O_EXCL | O_NOFOLLOW | O_CLOEXEC, 0o600)`.
    pub(super) fn create_exclusive_file_in_dir(
        dir_fd: BorrowedFd<'_>,
        filename: &str,
    ) -> io::Result<File> {
        let c_name = cstr_single_segment(filename)?;
        let flags =
            libc::O_WRONLY | libc::O_CREAT | libc::O_EXCL | libc::O_NOFOLLOW | libc::O_CLOEXEC;
        let fd = retry_eintr_fd(|| {
            // SAFETY: `dir_fd` is valid, `c_name` is a NUL-terminated single filename, and
            // `FILE_MODE` has type `libc::c_uint` matching C default variadic argument promotion
            // on all Unix ABIs (including macOS arm64 where `mode_t` is `u16`).
            unsafe { libc::openat(dir_fd.as_raw_fd(), c_name.as_ptr(), flags, FILE_MODE) }
        })?;
        Ok(File::from(fd))
    }

    /// Opens an existing non-symlink file inside `dir_fd` via
    /// `openat(dir_fd, filename, O_RDONLY | O_NOFOLLOW | O_NONBLOCK | O_CLOEXEC)` and verifies via
    /// `fstat` that the opened descriptor is a regular file (`S_IFREG`).
    pub(super) fn open_regular_file_in_dir_os(
        dir_fd: BorrowedFd<'_>,
        filename: &OsStr,
    ) -> io::Result<(File, u64, u64)> {
        let c_name = cstr_single_segment_os(filename)?;
        let flags = libc::O_RDONLY | libc::O_NOFOLLOW | libc::O_NONBLOCK | libc::O_CLOEXEC;
        let fd = retry_eintr_fd(|| {
            // SAFETY: `dir_fd` is valid, `c_name` is a NUL-terminated single filename, and
            // `O_CREAT` is unset.
            unsafe { libc::openat(dir_fd.as_raw_fd(), c_name.as_ptr(), flags) }
        })?;
        let (dev, ino, mode) = fstat_fd(fd.as_fd())?;
        if !mode_is_reg(mode) {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "opened file descriptor is not a regular file",
            ));
        }
        Ok((File::from(fd), dev, ino))
    }

    /// Atomically renames `old_name` to `new_name` strictly inside `dir_fd` via `renameat`.
    pub(super) fn rename_in_dir(
        dir_fd: BorrowedFd<'_>,
        old_name: &str,
        new_name: &str,
    ) -> io::Result<()> {
        let c_old = cstr_single_segment(old_name)?;
        let c_new = cstr_single_segment(new_name)?;
        retry_eintr_unit(|| {
            // SAFETY: `dir_fd` is valid; `c_old` and `c_new` are valid NUL-terminated single
            // filenames within `dir_fd`.
            unsafe {
                libc::renameat(
                    dir_fd.as_raw_fd(),
                    c_old.as_ptr(),
                    dir_fd.as_raw_fd(),
                    c_new.as_ptr(),
                )
            }
        })
    }

    /// Unlinks `name` strictly inside `dir_fd` via `unlinkat(dir_fd, name, 0)`.
    pub(super) fn unlink_in_dir(dir_fd: BorrowedFd<'_>, name: &str) -> io::Result<()> {
        let c_name = cstr_single_segment(name)?;
        retry_eintr_unit(|| {
            // SAFETY: `dir_fd` is valid and `c_name` is a valid NUL-terminated single filename.
            unsafe { libc::unlinkat(dir_fd.as_raw_fd(), c_name.as_ptr(), 0) }
        })
    }

    /// Returns `(st_dev, st_ino, st_mode)` for an open file descriptor via `fstat`.
    #[allow(clippy::unnecessary_cast)]
    pub(super) fn fstat_fd(fd: BorrowedFd<'_>) -> io::Result<(u64, u64, u32)> {
        let mut st = MaybeUninit::<libc::stat>::zeroed();
        retry_eintr_unit(|| {
            // SAFETY: `fd` is valid and `st.as_mut_ptr()` points to writable `libc::stat` storage.
            unsafe { libc::fstat(fd.as_raw_fd(), st.as_mut_ptr()) }
        })?;
        // SAFETY: `libc::fstat` succeeded, initializing all fields of `st`.
        let st = unsafe { st.assume_init() };
        Ok((st.st_dev as u64, st.st_ino as u64, st.st_mode as u32))
    }

    /// Returns `(st_dev, st_ino, st_mode, st_size)` for `name` inside `dir_fd` without following
    /// symlinks (`fstatat(..., AT_SYMLINK_NOFOLLOW)`).
    #[allow(clippy::unnecessary_cast)]
    pub(super) fn fstatat_nofollow_in_dir_os(
        dir_fd: BorrowedFd<'_>,
        name: &OsStr,
    ) -> io::Result<(u64, u64, u32, u64)> {
        let c_name = cstr_single_segment_os(name)?;
        let mut st = MaybeUninit::<libc::stat>::zeroed();
        retry_eintr_unit(|| {
            // SAFETY: `dir_fd` is valid, `c_name` is a NUL-terminated single filename, and
            // `st.as_mut_ptr()` points to writable `libc::stat` storage.
            unsafe {
                libc::fstatat(
                    dir_fd.as_raw_fd(),
                    c_name.as_ptr(),
                    st.as_mut_ptr(),
                    libc::AT_SYMLINK_NOFOLLOW,
                )
            }
        })?;
        // SAFETY: `libc::fstatat` succeeded, initializing all fields of `st`.
        let st = unsafe { st.assume_init() };
        let size = u64::try_from(st.st_size).unwrap_or(0);
        Ok((st.st_dev as u64, st.st_ino as u64, st.st_mode as u32, size))
    }

    pub(super) fn fstatat_nofollow_in_dir(
        dir_fd: BorrowedFd<'_>,
        name: &str,
    ) -> io::Result<(u64, u64, u32, u64)> {
        fstatat_nofollow_in_dir_os(dir_fd, OsStr::new(name))
    }

    /// Flushes data/metadata for `fd` via `fsync` with exact `EINTR` handling.
    pub(super) fn fsync_fd(fd: BorrowedFd<'_>) -> io::Result<()> {
        retry_eintr_unit(|| {
            // SAFETY: `fd` is a valid borrowed file descriptor.
            unsafe { libc::fsync(fd.as_raw_fd()) }
        })
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum TargetPresence {
    Missing,
    RegularFile,
}

/// Returns the deterministic sibling backup path (`.<filename>.bak`) used during crash-safe
/// replacement of `path` (`.hcproj`, `.hcad`, `.hcasm`).
pub fn backup_path_for_file(path: &Path) -> PathBuf {
    let stem = path
        .file_name()
        .and_then(|n| n.to_str())
        .filter(|s| !s.is_empty())
        .unwrap_or("document");
    path.with_file_name(format!(".{stem}.bak"))
}

/// Inspects whether a verified regular, non-symlink sibling recovery backup exists at
/// [`backup_path_for_file(path)`] (for crash-recovery checks after an interrupted save).
/// Rejects symlinks or non-regular files at the backup path fail-closed.
pub fn inspect_preserved_backup_file(
    path: &Path,
    context_label: &str,
) -> Result<Option<PathBuf>, CoreError> {
    let bak = backup_path_for_file(path);
    match inspect_existing_regular_target(&bak, &format!("{context_label} Sicherung"))? {
        TargetPresence::Missing => Ok(None),
        TargetPresence::RegularFile => Ok(Some(bak)),
    }
}

fn validate_target_stem<'a>(path: &'a Path, context_label: &str) -> Result<&'a str, CoreError> {
    path.file_name()
        .and_then(|n| n.to_str())
        .filter(|s| !s.is_empty() && *s != "." && *s != "..")
        .ok_or_else(|| {
            CoreError::InvalidDocument(format!(
                "Ungueltiger {context_label} Zielpfad ohne Dateinamen: '{}'",
                path.display()
            ))
        })
}

#[cfg(unix)]
fn map_dirfd_err(err: std::io::Error, label: &str, target: &str) -> CoreError {
    if unix_dirfd::is_eloop(&err) {
        CoreError::InvalidDocument(format!(
            "{label} ist ein Symlink (O_NOFOLLOW ELOOP) und wird abgelehnt: '{target}'"
        ))
    } else if unix_dirfd::is_enotdir(&err) {
        CoreError::InvalidDocument(format!(
            "{label} ist kein Verzeichnis (O_DIRECTORY ENOTDIR): '{target}'"
        ))
    } else {
        CoreError::Io(err)
    }
}

#[cfg(unix)]
fn sync_dir_fd_strict_io(dir_fd: std::os::fd::BorrowedFd<'_>) -> std::io::Result<()> {
    match unix_dirfd::fsync_fd(dir_fd) {
        Ok(()) => Ok(()),
        Err(e)
            if matches!(
                e.raw_os_error(),
                Some(libc::EINVAL | libc::ENOTSUP | libc::EROFS)
            ) =>
        {
            Ok(())
        }
        Err(e) => Err(e),
    }
}

#[cfg(unix)]
fn ensure_dir_pinned_root(path: &Path, label: &str) -> Result<std::os::fd::OwnedFd, CoreError> {
    use std::os::fd::AsFd;
    let display = path.display().to_string();
    let (mut cur_fd, missing) = unix_dirfd::walk_existing_prefix_pinned_allow_parent(path)
        .map_err(|e| map_dirfd_err(e, label, &display))?;
    for seg in &missing {
        let seg_str = seg.to_string_lossy();
        cur_fd = unix_dirfd::open_or_create_subdir_pinned_os(cur_fd.as_fd(), seg.as_os_str())
            .map_err(|e| map_dirfd_err(e, label, &seg_str))?;
    }
    Ok(cur_fd)
}

#[cfg(unix)]
fn verify_target_not_symlink_in_dir(
    dir_fd: std::os::fd::BorrowedFd<'_>,
    name: &str,
    label: &str,
) -> Result<(), CoreError> {
    match unix_dirfd::fstatat_nofollow_in_dir(dir_fd, name) {
        Ok((_, _, mode, _)) => {
            if unix_dirfd::mode_is_symlink(mode) {
                return Err(CoreError::InvalidDocument(format!(
                    "{label} ist ein Symlink und wird nicht ueberschrieben: '{name}'"
                )));
            }
            if !unix_dirfd::mode_is_reg(mode) {
                return Err(CoreError::InvalidDocument(format!(
                    "{label} ist keine regulaere Datei: '{name}'"
                )));
            }
            Ok(())
        }
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(()),
        Err(e) => Err(e.into()),
    }
}

fn preflight_check_save_target_not_symlink_labeled(
    path: &Path,
    stem: &str,
    context_label: &str,
) -> Result<(), CoreError> {
    #[cfg(unix)]
    {
        use std::os::fd::AsFd;
        let parent = parent_dir_for(path);
        let parent_display = parent.display().to_string();
        let dir_label = format!("{context_label} Zielverzeichnis");
        let (parent_fd, missing) = unix_dirfd::walk_existing_prefix_pinned_allow_parent(parent)
            .map_err(|e| map_dirfd_err(e, &dir_label, &parent_display))?;
        if !missing.is_empty() {
            return Ok(());
        }
        match unix_dirfd::fstatat_nofollow_in_dir(parent_fd.as_fd(), stem) {
            Ok((_, _, mode, _)) => {
                if unix_dirfd::mode_is_symlink(mode) {
                    return Err(CoreError::InvalidDocument(format!(
                        "{context_label} Speicherziel ist ein Symlink und wird abgelehnt: '{}'",
                        path.display()
                    )));
                }
                if !unix_dirfd::mode_is_reg(mode) {
                    return Err(CoreError::InvalidDocument(format!(
                        "{context_label} Speicherziel ist keine regulaere Datei: '{}'",
                        path.display()
                    )));
                }
                Ok(())
            }
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(()),
            Err(e) => Err(e.into()),
        }
    }
    #[cfg(not(unix))]
    {
        let _ = stem;
        match std::fs::symlink_metadata(path) {
            Ok(meta) => {
                if meta.file_type().is_symlink() {
                    return Err(CoreError::InvalidDocument(format!(
                        "{context_label} Speicherziel ist ein Symlink und wird abgelehnt: '{}'",
                        path.display()
                    )));
                }
                if !meta.file_type().is_file() {
                    return Err(CoreError::InvalidDocument(format!(
                        "{context_label} Speicherziel ist keine regulaere Datei: '{}'",
                        path.display()
                    )));
                }
                Ok(())
            }
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(()),
            Err(e) => Err(e.into()),
        }
    }
}

fn inspect_existing_regular_target(path: &Path, label: &str) -> Result<TargetPresence, CoreError> {
    #[cfg(unix)]
    {
        use std::os::fd::AsFd;
        let Some(fname) = path.file_name() else {
            return Err(CoreError::InvalidDocument(format!(
                "{label}: Keine regulaere Datei ('{}')",
                path.display()
            )));
        };
        let parent = parent_dir_for(path);
        let parent_fd = match unix_dirfd::open_dir_pinned_root_allow_parent(parent) {
            Ok(fd) => fd,
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
                return Ok(TargetPresence::Missing)
            }
            Err(e) => return Err(map_dirfd_err(e, label, &parent.display().to_string())),
        };
        match unix_dirfd::fstatat_nofollow_in_dir_os(parent_fd.as_fd(), fname) {
            Ok((_, _, mode, _)) => {
                if unix_dirfd::mode_is_symlink(mode) {
                    return Err(CoreError::InvalidDocument(format!(
                        "{label}: Symlink abgelehnt ('{}')",
                        path.display()
                    )));
                }
                if !unix_dirfd::mode_is_reg(mode) {
                    return Err(CoreError::InvalidDocument(format!(
                        "{label}: Keine regulaere Datei ('{}')",
                        path.display()
                    )));
                }
                Ok(TargetPresence::RegularFile)
            }
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(TargetPresence::Missing),
            Err(e) => Err(e.into()),
        }
    }
    #[cfg(not(unix))]
    {
        match std::fs::symlink_metadata(path) {
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(TargetPresence::Missing),
            Err(e) => Err(e.into()),
            Ok(meta) => {
                if meta.file_type().is_symlink() {
                    return Err(CoreError::InvalidDocument(format!(
                        "{label}: Symlink abgelehnt ('{}')",
                        path.display()
                    )));
                }
                if !meta.file_type().is_file() {
                    return Err(CoreError::InvalidDocument(format!(
                        "{label}: Keine regulaere Datei ('{}')",
                        path.display()
                    )));
                }
                Ok(TargetPresence::RegularFile)
            }
        }
    }
}

fn next_unique_nonce() -> u64 {
    static TMP_COUNTER: AtomicU64 = AtomicU64::new(0);
    let seq = TMP_COUNTER.fetch_add(1, Ordering::Relaxed);
    let nanos = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_nanos() as u64)
        .unwrap_or(0);
    // SplitMix64 mix of pid, timestamp nanos, and monotonic counter for unpredictable sibling names.
    let mut z = nanos
        .wrapping_add(seq.wrapping_mul(0x9E37_79B9_7F4A_7C15))
        .wrapping_add((std::process::id() as u64).rotate_left(17));
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}

fn parent_dir_for(path: &Path) -> &Path {
    match path.parent() {
        Some(p) if !p.as_os_str().is_empty() => p,
        _ => Path::new("."),
    }
}

#[cfg(any(test, not(unix)))]
fn sync_dir_best_effort(dir: &Path) -> std::io::Result<()> {
    #[cfg(unix)]
    {
        use std::os::fd::AsFd;
        let dir_fd = unix_dirfd::open_dir_pinned_root(dir)?;
        sync_dir_fd_strict_io(dir_fd.as_fd())
    }
    #[cfg(not(unix))]
    {
        let _ = dir;
        Ok(())
    }
}

#[cfg(unix)]
fn create_exclusive_sibling_in_dir(
    dir_fd: std::os::fd::BorrowedFd<'_>,
    stem: &str,
    suffix: &str,
) -> Result<(String, std::fs::File), CoreError> {
    let pid = std::process::id();
    for _ in 0..64 {
        let nonce = next_unique_nonce();
        let candidate = format!(".{stem}.{pid}.{nonce:016x}.{suffix}");
        match unix_dirfd::create_exclusive_file_in_dir(dir_fd, &candidate) {
            Ok(file) => return Ok((candidate, file)),
            Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => continue,
            Err(e) => return Err(e.into()),
        }
    }
    Err(CoreError::Io(std::io::Error::new(
        std::io::ErrorKind::AlreadyExists,
        format!("Konnte keine exklusive temporaere Datei fuer '{stem}' anlegen"),
    )))
}

#[cfg(unix)]
fn write_and_sync_exclusive_in_dir(
    dir_fd: std::os::fd::BorrowedFd<'_>,
    stem: &str,
    suffix: &str,
    bytes: &[u8],
    faults: Option<&SaveIoFaultPlan>,
) -> Result<String, CoreError> {
    use std::os::fd::AsFd;
    let (tmp_name, mut tmp_file) = create_exclusive_sibling_in_dir(dir_fd, stem, suffix)?;
    let write_res: Result<(), CoreError> = (|| {
        tmp_file.write_all(bytes)?;
        tmp_file.flush()?;
        if let Some(kind) = faults.and_then(|f| f.fail_stage_fsync) {
            return Err(CoreError::Io(std::io::Error::new(
                kind,
                "injected stage fsync I/O error",
            )));
        }
        unix_dirfd::fsync_fd(tmp_file.as_fd())?;
        if let Some(kind) = faults.and_then(|f| f.fail_stage_fstat) {
            return Err(CoreError::Io(std::io::Error::new(
                kind,
                "injected stage fstat metadata I/O error",
            )));
        }
        let (_dev, _ino, mode) = unix_dirfd::fstat_fd(tmp_file.as_fd())?;
        if !unix_dirfd::mode_is_reg(mode) {
            return Err(CoreError::InvalidDocument(format!(
                "Temporaere Datei '{tmp_name}' ist keine regulaere Datei"
            )));
        }
        let written = tmp_file.metadata()?.len();
        if written != bytes.len() as u64 {
            return Err(CoreError::Io(std::io::Error::other(format!(
                "Unvollstaendiger Schreibvorgang ({written} != {} Bytes)",
                bytes.len()
            ))));
        }
        Ok(())
    })();
    drop(tmp_file);
    if let Err(err) = write_res {
        let _ = unix_dirfd::unlink_in_dir(dir_fd, &tmp_name);
        return Err(err);
    }
    Ok(tmp_name)
}

#[cfg(not(unix))]
fn create_exclusive_sibling_file(
    parent: &Path,
    stem: &str,
    suffix: &str,
) -> Result<(PathBuf, std::fs::File), CoreError> {
    let pid = std::process::id();
    for _ in 0..64 {
        let nonce = next_unique_nonce();
        let candidate = parent.join(format!(".{stem}.{pid}.{nonce:016x}.{suffix}"));
        let mut opts = std::fs::OpenOptions::new();
        opts.write(true).create_new(true);
        match opts.open(&candidate) {
            Ok(file) => return Ok((candidate, file)),
            Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => continue,
            Err(e) => return Err(e.into()),
        }
    }
    Err(CoreError::Io(std::io::Error::new(
        std::io::ErrorKind::AlreadyExists,
        format!("Konnte keine exklusive temporaere Datei fuer '{stem}' anlegen"),
    )))
}

#[cfg(not(unix))]
fn write_and_sync_exclusive_file(
    parent: &Path,
    stem: &str,
    suffix: &str,
    bytes: &[u8],
    faults: Option<&SaveIoFaultPlan>,
) -> Result<PathBuf, CoreError> {
    let (tmp_path, mut tmp_file) = create_exclusive_sibling_file(parent, stem, suffix)?;
    let write_res: Result<(), CoreError> = (|| {
        tmp_file.write_all(bytes)?;
        tmp_file.flush()?;
        if let Some(kind) = faults.and_then(|f| f.fail_stage_fsync) {
            return Err(CoreError::Io(std::io::Error::new(
                kind,
                "injected stage fsync I/O error",
            )));
        }
        tmp_file.sync_all()?;
        if let Some(kind) = faults.and_then(|f| f.fail_stage_fstat) {
            return Err(CoreError::Io(std::io::Error::new(
                kind,
                "injected stage fstat metadata I/O error",
            )));
        }
        let written = tmp_file.metadata()?.len();
        if written != bytes.len() as u64 {
            return Err(CoreError::Io(std::io::Error::other(format!(
                "Unvollstaendiger Schreibvorgang ({written} != {} Bytes)",
                bytes.len()
            ))));
        }
        Ok(())
    })();
    drop(tmp_file);
    if let Err(err) = write_res {
        let _ = std::fs::remove_file(&tmp_path);
        return Err(err);
    }
    Ok(tmp_path)
}

/// Platform-parametric filesystem primitive interface for crash-safe file replacement and
/// rollback, enabling deterministic cross-platform fault-injection of the Windows
/// delete-before-rename and rollback-failure state machine on any host OS.
trait FileReplaceOps {
    fn win_fallback_delete_before_rename(&self) -> bool;
    fn rename(&mut self, from: &Path, to: &Path) -> std::io::Result<()>;
    fn remove_file(&mut self, path: &Path) -> std::io::Result<()>;
    /// Returns `Ok(true)` iff `path` currently exists as a regular non-symlink file (via
    /// `fstatat(AT_SYMLINK_NOFOLLOW)` on Unix / `symlink_metadata` on non-Unix), `Ok(false)` if
    /// missing or non-regular, and `Err` on any other metadata I/O error (so uncertain filesystem
    /// state is treated conservatively).
    fn path_exists(&mut self, path: &Path) -> std::io::Result<bool>;
    fn sync_dir(&mut self, dir: &Path) -> std::io::Result<()>;
}

#[cfg(any(test, not(unix)))]
struct StdFileReplaceOps;

#[cfg(any(test, not(unix)))]
impl FileReplaceOps for StdFileReplaceOps {
    fn win_fallback_delete_before_rename(&self) -> bool {
        cfg!(windows)
    }

    fn rename(&mut self, from: &Path, to: &Path) -> std::io::Result<()> {
        std::fs::rename(from, to)
    }

    fn remove_file(&mut self, path: &Path) -> std::io::Result<()> {
        std::fs::remove_file(path)
    }

    fn path_exists(&mut self, path: &Path) -> std::io::Result<bool> {
        match std::fs::symlink_metadata(path) {
            Ok(meta) => Ok(!meta.file_type().is_symlink() && meta.file_type().is_file()),
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(false),
            Err(e) => Err(e),
        }
    }

    fn sync_dir(&mut self, dir: &Path) -> std::io::Result<()> {
        sync_dir_best_effort(dir)
    }
}

#[cfg(unix)]
struct UnixDirFdReplaceOps<'a> {
    dir_fd: std::os::fd::BorrowedFd<'a>,
}

#[cfg(unix)]
impl UnixDirFdReplaceOps<'_> {
    fn file_name_str(path: &Path) -> std::io::Result<&str> {
        path.file_name()
            .and_then(|n| n.to_str())
            .filter(|s| !s.is_empty() && *s != "." && *s != "..")
            .ok_or_else(|| {
                std::io::Error::new(
                    std::io::ErrorKind::InvalidInput,
                    format!("invalid single filename for dirfd op: '{}'", path.display()),
                )
            })
    }
}

#[cfg(unix)]
impl FileReplaceOps for UnixDirFdReplaceOps<'_> {
    fn win_fallback_delete_before_rename(&self) -> bool {
        false
    }

    fn rename(&mut self, from: &Path, to: &Path) -> std::io::Result<()> {
        let old_name = Self::file_name_str(from)?;
        let new_name = Self::file_name_str(to)?;
        unix_dirfd::rename_in_dir(self.dir_fd, old_name, new_name)
    }

    fn remove_file(&mut self, path: &Path) -> std::io::Result<()> {
        let name = Self::file_name_str(path)?;
        unix_dirfd::unlink_in_dir(self.dir_fd, name)
    }

    fn path_exists(&mut self, path: &Path) -> std::io::Result<bool> {
        let name = Self::file_name_str(path)?;
        match unix_dirfd::fstatat_nofollow_in_dir(self.dir_fd, name) {
            Ok((_, _, mode, _)) => {
                Ok(!unix_dirfd::mode_is_symlink(mode) && unix_dirfd::mode_is_reg(mode))
            }
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(false),
            Err(e) => Err(e),
        }
    }

    fn sync_dir(&mut self, _dir: &Path) -> std::io::Result<()> {
        sync_dir_fd_strict_io(self.dir_fd)
    }
}

struct FaultInjectedReplaceOps<'a, I: FileReplaceOps> {
    inner: I,
    dest_path: &'a Path,
    faults: &'a SaveIoFaultPlan,
    rename_calls: usize,
    stat_calls: usize,
}

impl<'a, I: FileReplaceOps> FaultInjectedReplaceOps<'a, I> {
    fn new(inner: I, dest_path: &'a Path, faults: &'a SaveIoFaultPlan) -> Self {
        Self {
            inner,
            dest_path,
            faults,
            rename_calls: 0,
            stat_calls: 0,
        }
    }
}

impl<I: FileReplaceOps> FileReplaceOps for FaultInjectedReplaceOps<'_, I> {
    fn win_fallback_delete_before_rename(&self) -> bool {
        self.faults.simulate_windows_delete_before_rename
            || self.inner.win_fallback_delete_before_rename()
    }

    fn rename(&mut self, from: &Path, to: &Path) -> std::io::Result<()> {
        let idx = self.rename_calls;
        self.rename_calls += 1;
        if let Some(Some(kind)) = self.faults.rename_failures.get(idx).copied() {
            return Err(std::io::Error::new(
                kind,
                format!("injected rename I/O error #{idx}"),
            ));
        }
        if self.faults.suppress_real_rename_on_ok_index == Some(idx) {
            return Ok(());
        }
        self.inner.rename(from, to)
    }

    fn remove_file(&mut self, path: &Path) -> std::io::Result<()> {
        if path == self.dest_path {
            if let Some(kind) = self.faults.fail_remove_dest {
                return Err(std::io::Error::new(
                    kind,
                    "injected remove_file(dest) I/O error",
                ));
            }
        }
        self.inner.remove_file(path)
    }

    fn path_exists(&mut self, path: &Path) -> std::io::Result<bool> {
        let idx = self.stat_calls;
        self.stat_calls += 1;
        if let Some(Some(kind)) = self.faults.stat_probe_failures.get(idx).copied() {
            return Err(std::io::Error::new(
                kind,
                format!("injected stat/fstatat metadata I/O error #{idx}"),
            ));
        }
        self.inner.path_exists(path)
    }

    fn sync_dir(&mut self, dir: &Path) -> std::io::Result<()> {
        if let Some(kind) = self.faults.fail_dir_fsync {
            return Err(std::io::Error::new(
                kind,
                "injected parent directory fsync I/O error",
            ));
        }
        self.inner.sync_dir(dir)
    }
}

/// Typed outcome of [`replace_file_with_ops`] enforcing the **Guaranteed Backup Preservation
/// Invariant**: callers may ONLY delete a transient `.bak` file when the new primary was durably
/// committed (`Committed`) OR when the previous primary is independently verified intact as a
/// regular file (`FailedPrimaryIntact`). Whenever the primary was removed or its filesystem or
/// durability (`fsync`) state is uncertain (`FailedBackupPreserved`), the backup MUST remain
/// untouched on disk and its exact path MUST be surfaced to the caller so
/// [`ProjectPackage::recover_and_open_hcproj`] can restore the byte-identical last-good archive.
#[derive(Debug)]
enum ReplaceOutcome {
    /// New primary `dest` was durably renamed into place and parent directory was synced.
    Committed,
    /// Replacement failed, AND `dest` is verified intact as a regular non-symlink file on disk
    /// (either never removed, or restored from `backup_path` and verified).
    FailedPrimaryIntact {
        err: std::io::Error,
        restored_from_backup: bool,
    },
    /// Replacement failed OR parent-dir `fsync` failed AND `dest` was removed or its state/
    /// durability is uncertain while rollback failed or could not be verified. Callers MUST NOT
    /// delete `backup_path`.
    FailedBackupPreserved {
        backup_path: Option<PathBuf>,
        primary_err: std::io::Error,
        restore_err: Option<std::io::Error>,
    },
}

/// Platform-parametric atomic file replacement with guaranteed rollback backup preservation.
///
/// On Unix, production saves execute through [`UnixDirFdReplaceOps`] (`renameat`/`unlinkat`/
/// `fstatat(AT_SYMLINK_NOFOLLOW)`/`fsync` on the pinned parent `dirfd`).
/// On Windows, `std::fs::rename` first attempts atomic replacement (`FileRenameInfo` /
/// `MoveFileExW` with `ReplaceIfExists`). If that fails and `win_fallback_delete_before_rename()`
/// is true, we fall back to deleting the verified regular destination file and retrying `rename`.
/// If the second rename fails, we attempt `rename(bak, dest)` and verify `dest` is intact; if
/// rollback fails, `sync_dir` (`fsync`) fails, or state is uncertain, we NEVER delete `bak` and
/// return [`ReplaceOutcome::FailedBackupPreserved`].
///
/// Note on verification scope: the Windows delete-before-rename and rollback-failure state machine
/// is verified deterministically via `FileReplaceOps` fault-injection on macOS/Linux; native
/// Windows runtime execution awaits a hosted Windows CI runner.
fn replace_file_with_ops<O: FileReplaceOps>(
    src_tmp: &Path,
    dest: &Path,
    parent: &Path,
    rollback_backup: Option<&Path>,
    ops: &mut O,
) -> ReplaceOutcome {
    match ops.rename(src_tmp, dest) {
        Ok(()) => {
            if let Err(sync_err) = ops.sync_dir(parent) {
                // Durability of the directory entry rename is uncertain on fsync I/O failure:
                // preserve `.bak` rather than deleting it.
                ReplaceOutcome::FailedBackupPreserved {
                    backup_path: rollback_backup.map(Path::to_path_buf),
                    primary_err: sync_err,
                    restore_err: None,
                }
            } else {
                ReplaceOutcome::Committed
            }
        }
        Err(first_err) => {
            if !ops.win_fallback_delete_before_rename() {
                let _ = ops.remove_file(src_tmp);
                if let Some(bak) = rollback_backup {
                    match ops.path_exists(dest) {
                        Ok(true) => ReplaceOutcome::FailedPrimaryIntact {
                            err: first_err,
                            restored_from_backup: false,
                        },
                        Ok(false) => {
                            let _ = ops.sync_dir(parent);
                            ReplaceOutcome::FailedBackupPreserved {
                                backup_path: Some(bak.to_path_buf()),
                                primary_err: first_err,
                                restore_err: None,
                            }
                        }
                        Err(probe_err) => {
                            let _ = ops.sync_dir(parent);
                            ReplaceOutcome::FailedBackupPreserved {
                                backup_path: Some(bak.to_path_buf()),
                                primary_err: first_err,
                                restore_err: Some(probe_err),
                            }
                        }
                    }
                } else {
                    ReplaceOutcome::FailedPrimaryIntact {
                        err: first_err,
                        restored_from_backup: false,
                    }
                }
            } else {
                // Windows fallback path: inspect `dest` conservatively before attempting removal.
                match ops.path_exists(dest) {
                    Err(probe_err) => {
                        let _ = ops.remove_file(src_tmp);
                        let _ = ops.sync_dir(parent);
                        return ReplaceOutcome::FailedBackupPreserved {
                            backup_path: rollback_backup.map(Path::to_path_buf),
                            primary_err: first_err,
                            restore_err: Some(probe_err),
                        };
                    }
                    Ok(false) => {
                        let _ = ops.remove_file(src_tmp);
                        if let Some(bak) = rollback_backup {
                            let _ = ops.sync_dir(parent);
                            return ReplaceOutcome::FailedBackupPreserved {
                                backup_path: Some(bak.to_path_buf()),
                                primary_err: first_err,
                                restore_err: None,
                            };
                        }
                        return ReplaceOutcome::FailedPrimaryIntact {
                            err: first_err,
                            restored_from_backup: false,
                        };
                    }
                    Ok(true) => {}
                }

                if let Err(rm_err) = ops.remove_file(dest) {
                    let _ = ops.remove_file(src_tmp);
                    if let Some(bak) = rollback_backup {
                        return match ops.path_exists(dest) {
                            Ok(true) => ReplaceOutcome::FailedPrimaryIntact {
                                err: rm_err,
                                restored_from_backup: false,
                            },
                            Ok(false) => {
                                let _ = ops.sync_dir(parent);
                                ReplaceOutcome::FailedBackupPreserved {
                                    backup_path: Some(bak.to_path_buf()),
                                    primary_err: rm_err,
                                    restore_err: None,
                                }
                            }
                            Err(probe_err) => {
                                let _ = ops.sync_dir(parent);
                                ReplaceOutcome::FailedBackupPreserved {
                                    backup_path: Some(bak.to_path_buf()),
                                    primary_err: rm_err,
                                    restore_err: Some(probe_err),
                                }
                            }
                        };
                    }
                    return ReplaceOutcome::FailedPrimaryIntact {
                        err: rm_err,
                        restored_from_backup: false,
                    };
                }

                // `dest` has been removed; retry atomic rename of `src_tmp` -> `dest`.
                match ops.rename(src_tmp, dest) {
                    Ok(()) => {
                        if let Err(sync_err) = ops.sync_dir(parent) {
                            ReplaceOutcome::FailedBackupPreserved {
                                backup_path: rollback_backup.map(Path::to_path_buf),
                                primary_err: sync_err,
                                restore_err: None,
                            }
                        } else {
                            ReplaceOutcome::Committed
                        }
                    }
                    Err(second_err) => {
                        let _ = ops.remove_file(src_tmp);
                        let Some(bak) = rollback_backup else {
                            let _ = ops.sync_dir(parent);
                            return ReplaceOutcome::FailedBackupPreserved {
                                backup_path: None,
                                primary_err: second_err,
                                restore_err: None,
                            };
                        };
                        match ops.rename(bak, dest) {
                            Ok(()) => {
                                if let Err(sync_err) = ops.sync_dir(parent) {
                                    return ReplaceOutcome::FailedBackupPreserved {
                                        backup_path: Some(bak.to_path_buf()),
                                        primary_err: second_err,
                                        restore_err: Some(sync_err),
                                    };
                                }
                                match ops.path_exists(dest) {
                                    Ok(true) => ReplaceOutcome::FailedPrimaryIntact {
                                        err: second_err,
                                        restored_from_backup: true,
                                    },
                                    Ok(false) => ReplaceOutcome::FailedBackupPreserved {
                                        backup_path: Some(bak.to_path_buf()),
                                        primary_err: second_err,
                                        restore_err: Some(std::io::Error::new(
                                            std::io::ErrorKind::NotFound,
                                            "Wiederhergestellte Zieldatei nach Rueckrollung nicht verifizierbar",
                                        )),
                                    },
                                    Err(verify_err) => ReplaceOutcome::FailedBackupPreserved {
                                        backup_path: Some(bak.to_path_buf()),
                                        primary_err: second_err,
                                        restore_err: Some(verify_err),
                                    },
                                }
                            }
                            Err(restore_err) => {
                                // CRITICAL INVARIANT: NEVER delete `bak` when rollback fails!
                                let _ = ops.sync_dir(parent);
                                ReplaceOutcome::FailedBackupPreserved {
                                    backup_path: Some(bak.to_path_buf()),
                                    primary_err: second_err,
                                    restore_err: Some(restore_err),
                                }
                            }
                        }
                    }
                }
            }
        }
    }
}

#[cfg(not(unix))]
fn replace_file_no_backup(src_tmp: &Path, dest: &Path, parent: &Path) -> Result<(), CoreError> {
    let mut ops = StdFileReplaceOps;
    match replace_file_with_ops(src_tmp, dest, parent, None, &mut ops) {
        ReplaceOutcome::Committed => Ok(()),
        ReplaceOutcome::FailedPrimaryIntact { err, .. } => Err(CoreError::Io(err)),
        ReplaceOutcome::FailedBackupPreserved { primary_err, .. } => {
            Err(CoreError::Io(primary_err))
        }
    }
}

/// Commits `tmp_path` onto `dest` with optional pre-staged durable `backup_path`, enforcing the
/// guaranteed preservation invariant: `backup_path` is removed ONLY after `dest` is either
/// durably committed (`Committed`) or independently verified intact (`FailedPrimaryIntact`).
fn finalize_file_replace_with_ops<O: FileReplaceOps>(
    tmp_path: &Path,
    dest: &Path,
    parent: &Path,
    backup_path: Option<&Path>,
    context_label: &str,
    recovery_hint: Option<&str>,
    ops: &mut O,
) -> Result<(), CoreError> {
    let hint_suffix = recovery_hint.map_or_else(String::new, |h| format!(" ({h})"));
    match replace_file_with_ops(tmp_path, dest, parent, backup_path, ops) {
        ReplaceOutcome::Committed => {
            if let Some(bak) = backup_path {
                let _ = ops.remove_file(bak);
                let _ = ops.sync_dir(parent);
            }
            Ok(())
        }
        ReplaceOutcome::FailedPrimaryIntact {
            err,
            restored_from_backup,
        } => {
            if let Some(bak) = backup_path {
                if !restored_from_backup {
                    // Defense-in-depth: independently re-verify primary is intact as a regular
                    // file before deleting the transient backup; preserve `.bak` on any doubt.
                    match ops.path_exists(dest) {
                        Ok(true) => {
                            let _ = ops.remove_file(bak);
                            let _ = ops.sync_dir(parent);
                        }
                        Ok(false) => {
                            let _ = ops.sync_dir(parent);
                            return Err(CoreError::InvalidDocument(format!(
                                "{context_label} Ersetzung fehlgeschlagen ({err}); Zielzustand '{}' unverifiziert. Unveraenderte Sicherung erhalten unter '{}'{hint_suffix}",
                                dest.display(),
                                bak.display()
                            )));
                        }
                        Err(probe_err) => {
                            let _ = ops.sync_dir(parent);
                            return Err(CoreError::InvalidDocument(format!(
                                "{context_label} Ersetzung fehlgeschlagen ({err}); Zielpruefung fuer '{}' fehlgeschlagen ({probe_err}). Unveraenderte Sicherung erhalten unter '{}'{hint_suffix}",
                                dest.display(),
                                bak.display()
                            )));
                        }
                    }
                }
            }
            Err(CoreError::Io(err))
        }
        ReplaceOutcome::FailedBackupPreserved {
            backup_path: preserved_bak,
            primary_err,
            restore_err,
        } => {
            // GUARANTEED PRESERVATION INVARIANT: NEVER remove `backup_path`!
            let _ = ops.sync_dir(parent);
            match (preserved_bak, restore_err) {
                (Some(bak), Some(r_err)) => Err(CoreError::InvalidDocument(format!(
                    "{context_label} Ersetzung fehlgeschlagen ({primary_err}); Rueckrollung auf '{}' fehlgeschlagen ({r_err}). Unveraenderte Sicherung erhalten unter '{}'{hint_suffix}",
                    dest.display(),
                    bak.display()
                ))),
                (Some(bak), None) => Err(CoreError::InvalidDocument(format!(
                    "{context_label} Ersetzung fehlgeschlagen ({primary_err}); Zielzustand '{}' unsicher/unverifiziert. Unveraenderte Sicherung erhalten unter '{}'{hint_suffix}",
                    dest.display(),
                    bak.display()
                ))),
                (None, _) => Err(CoreError::Io(primary_err)),
            }
        }
    }
}

#[cfg(test)]
fn finalize_hcproj_replace_with_ops<O: FileReplaceOps>(
    tmp_path: &Path,
    dest: &Path,
    parent: &Path,
    backup_path: Option<&Path>,
    ops: &mut O,
) -> Result<(), CoreError> {
    finalize_file_replace_with_ops(
        tmp_path,
        dest,
        parent,
        backup_path,
        ".hcproj",
        Some("wiederherstellbar mit ProjectPackage::recover_and_open_hcproj"),
        ops,
    )
}

#[cfg(unix)]
type TargetSaveLockKey = (u64, u64, String);
#[cfg(not(unix))]
type TargetSaveLockKey = (PathBuf, String);

/// Weak-referenced per-target commit mutex so concurrent parallel in-process saves to the same
/// target file still stage exclusive `.tmp` files in parallel without racing on `.bak` creation,
/// verification, or cleanup. Entries self-prune automatically once no save holds a strong ref.
fn acquire_target_save_lock(key: TargetSaveLockKey) -> std::sync::Arc<std::sync::Mutex<()>> {
    use std::collections::HashMap;
    use std::sync::{Arc, Mutex, OnceLock, Weak};
    static LOCKS: OnceLock<Mutex<HashMap<TargetSaveLockKey, Weak<Mutex<()>>>>> = OnceLock::new();
    let table = LOCKS.get_or_init(|| Mutex::new(HashMap::new()));
    let mut guard = table.lock().unwrap_or_else(|e| e.into_inner());
    if let Some(existing) = guard.get(&key).and_then(Weak::upgrade) {
        return existing;
    }
    if guard.len() >= 128 {
        guard.retain(|_, w| w.strong_count() > 0);
    }
    let lock = Arc::new(Mutex::new(()));
    guard.insert(key, Arc::downgrade(&lock));
    lock
}

fn atomic_write_file_durable(path: &Path, stem: &str, bytes: &[u8]) -> Result<(), CoreError> {
    let parent = parent_dir_for(path);
    #[cfg(unix)]
    {
        use std::os::fd::AsFd;
        let parent_fd = ensure_dir_pinned_root(parent, ".hcproj Zielverzeichnis")?;
        let tmp_name =
            write_and_sync_exclusive_in_dir(parent_fd.as_fd(), stem, "tmp", bytes, None)?;
        if let Err(err) = verify_target_not_symlink_in_dir(
            parent_fd.as_fd(),
            stem,
            ".hcproj Wiederherstellungsziel",
        ) {
            let _ = unix_dirfd::unlink_in_dir(parent_fd.as_fd(), &tmp_name);
            return Err(err);
        }
        if let Err(err) = unix_dirfd::rename_in_dir(parent_fd.as_fd(), &tmp_name, stem) {
            let _ = unix_dirfd::unlink_in_dir(parent_fd.as_fd(), &tmp_name);
            return Err(err.into());
        }
        sync_dir_fd_strict_io(parent_fd.as_fd())?;
        Ok(())
    }
    #[cfg(not(unix))]
    {
        if !parent.exists() {
            std::fs::create_dir_all(parent)?;
        }
        let tmp_path = write_and_sync_exclusive_file(parent, stem, "tmp", bytes, None)?;
        replace_file_no_backup(&tmp_path, path, parent)?;
        Ok(())
    }
}

#[cfg(unix)]
fn create_durable_backup_copy_in_dir(
    parent_fd: std::os::fd::BorrowedFd<'_>,
    stem: &str,
    bak_name: &str,
    context_label: &str,
    faults: Option<&SaveIoFaultPlan>,
) -> Result<(), CoreError> {
    use std::os::fd::AsFd;
    let bak_path_label = format!("{context_label} Backup-Pfad");
    let existing_label = format!("{context_label} Bestandsdatei");
    let bak_archive_label = format!("{context_label} Backup-Datei");
    verify_target_not_symlink_in_dir(parent_fd, bak_name, &bak_path_label)?;

    let mut src_file =
        open_verified_regular_in_dir_os(parent_fd, std::ffi::OsStr::new(stem), &existing_label)?;
    let expected_len = src_file.metadata()?.len();
    let (bak_tmp, mut bak_file) = create_exclusive_sibling_in_dir(parent_fd, stem, "bak.tmp")?;
    let copy_res: Result<(), CoreError> = (|| {
        if let Some(kind) = faults.and_then(|f| f.fail_backup_read) {
            return Err(CoreError::Io(std::io::Error::new(
                kind,
                "injected read I/O error while copying primary to backup",
            )));
        }
        let copied = std::io::copy(&mut src_file, &mut bak_file)?;
        bak_file.flush()?;
        unix_dirfd::fsync_fd(bak_file.as_fd())?;
        if copied != expected_len {
            return Err(CoreError::Io(std::io::Error::other(format!(
                "Unvollstaendige Backup-Kopie ({copied} != {expected_len} Bytes)"
            ))));
        }
        Ok(())
    })();
    drop(bak_file);
    if let Err(err) = copy_res {
        let _ = unix_dirfd::unlink_in_dir(parent_fd, &bak_tmp);
        return Err(err);
    }
    if let Err(err) = verify_target_not_symlink_in_dir(parent_fd, bak_name, &bak_path_label) {
        let _ = unix_dirfd::unlink_in_dir(parent_fd, &bak_tmp);
        return Err(err);
    }
    if let Err(err) = unix_dirfd::rename_in_dir(parent_fd, &bak_tmp, bak_name) {
        let _ = unix_dirfd::unlink_in_dir(parent_fd, &bak_tmp);
        return Err(err.into());
    }
    sync_dir_fd_strict_io(parent_fd)?;
    // Re-open the committed backup strictly inside `parent_fd` via `openat(O_NOFOLLOW | O_NONBLOCK)`
    // + `fstat` to confirm a real regular backup of exact byte length is durable on disk BEFORE
    // the primary target is ever touched.
    let verified_bak = open_verified_regular_in_dir_os(
        parent_fd,
        std::ffi::OsStr::new(bak_name),
        &bak_archive_label,
    )?;
    let verified_len = verified_bak.metadata()?.len();
    if verified_len != expected_len {
        return Err(CoreError::Io(std::io::Error::other(format!(
            "Verifizierte Backup-Laenge weicht ab ({verified_len} != {expected_len} Bytes)"
        ))));
    }
    Ok(())
}

#[cfg(not(unix))]
fn create_durable_backup_copy(
    existing_primary: &Path,
    backup_path: &Path,
    parent: &Path,
    stem: &str,
    context_label: &str,
    faults: Option<&SaveIoFaultPlan>,
) -> Result<(), CoreError> {
    let bak_path_label = format!("{context_label} Backup-Pfad");
    let existing_label = format!("{context_label} Bestandsdatei");
    let bak_archive_label = format!("{context_label} Backup-Datei");
    verify_target_not_symlink_file(backup_path, &bak_path_label)?;

    let mut src_file = open_verified_regular_file(existing_primary, &existing_label)?;
    let expected_len = src_file.metadata()?.len();
    let (bak_tmp, mut bak_file) = create_exclusive_sibling_file(parent, stem, "bak.tmp")?;
    let copy_res: Result<(), CoreError> = (|| {
        if let Some(kind) = faults.and_then(|f| f.fail_backup_read) {
            return Err(CoreError::Io(std::io::Error::new(
                kind,
                "injected read I/O error while copying primary to backup",
            )));
        }
        let copied = std::io::copy(&mut src_file, &mut bak_file)?;
        bak_file.flush()?;
        bak_file.sync_all()?;
        if copied != expected_len {
            return Err(CoreError::Io(std::io::Error::other(format!(
                "Unvollstaendige Backup-Kopie ({copied} != {expected_len} Bytes)"
            ))));
        }
        Ok(())
    })();
    drop(bak_file);
    if let Err(err) = copy_res {
        let _ = std::fs::remove_file(&bak_tmp);
        return Err(err);
    }
    if let Err(err) = verify_target_not_symlink_file(backup_path, &bak_path_label) {
        let _ = std::fs::remove_file(&bak_tmp);
        return Err(err);
    }
    replace_file_no_backup(&bak_tmp, backup_path, parent)?;
    let verified_bak = open_verified_regular_file(backup_path, &bak_archive_label)?;
    let verified_len = verified_bak.metadata()?.len();
    if verified_len != expected_len {
        return Err(CoreError::Io(std::io::Error::other(format!(
            "Verifizierte Backup-Laenge weicht ab ({verified_len} != {expected_len} Bytes)"
        ))));
    }
    Ok(())
}

/// Durably and atomically writes `bytes` to `path` for `.hcad`, `.hcasm`, or general CAD documents:
/// - Rejects symlinks, directories, FIFOs, and non-regular targets fail-closed before staging.
/// - Uses Unix `dirfd`-pinned `openat(O_CREAT | O_EXCL | O_NOFOLLOW | O_CLOEXEC)` exclusive sibling
///   staging with SplitMix64 nonces (immune to pre-planted `.tmp` collisions/symlinks).
/// - Flushes and `fsync`s the staged file before touching the target.
/// - Stages a verified durable sibling backup (`.<name>.bak`) whenever `path` already exists,
///   replaces atomically via `renameat` + parent directory `fsync`, cleans up `.bak` ONLY after
///   commit or independent primary verification, and preserves `.bak` on unrecoverable double
///   failure or uncertain durability.
pub fn save_file_atomic_durable(
    path: &Path,
    bytes: &[u8],
    context_label: &str,
) -> Result<(), CoreError> {
    save_file_atomic_durable_with_faults(path, bytes, context_label, None)
}

/// Fault-injection seam for deterministic testing of [`save_file_atomic_durable`] on `.hcad` and
/// `.hcasm` documents (including simulated Windows delete-before-rename rollback on macOS/Linux).
/// Production callers MUST use [`save_file_atomic_durable`].
#[doc(hidden)]
pub fn save_file_atomic_durable_with_faults(
    path: &Path,
    bytes: &[u8],
    context_label: &str,
    faults: Option<&SaveIoFaultPlan>,
) -> Result<(), CoreError> {
    let stem = validate_target_stem(path, context_label)?;
    preflight_check_save_target_not_symlink_labeled(path, stem, context_label)?;
    atomic_write_file_with_backup_impl(
        path,
        stem,
        bytes,
        context_label,
        Some("Sicherung zur manuellen Wiederherstellung erhalten"),
        faults,
    )
}

fn atomic_write_file_with_backup_impl(
    path: &Path,
    stem: &str,
    payload_bytes: &[u8],
    context_label: &str,
    recovery_hint: Option<&str>,
    faults: Option<&SaveIoFaultPlan>,
) -> Result<(), CoreError> {
    let parent = parent_dir_for(path);
    let backup_path = backup_path_for_file(path);
    let dir_label = format!("{context_label} Zielverzeichnis");

    #[cfg(unix)]
    {
        use std::os::fd::AsFd;
        // Pin parent directory as a real OwnedFd on Unix so EVERY staging, backup, rename,
        // unlink, metadata check, and fsync syscall operates strictly on this directory inode.
        let parent_fd = ensure_dir_pinned_root(parent, &dir_label)?;
        let (parent_dev, parent_ino, parent_mode) = unix_dirfd::fstat_fd(parent_fd.as_fd())?;
        if !unix_dirfd::mode_is_dir(parent_mode) {
            return Err(CoreError::InvalidDocument(format!(
                "{context_label} Zielverzeichnis ist kein Verzeichnis: '{}'",
                parent.display()
            )));
        }

        // 1. Write and durably fsync the new file into an exclusive sibling temp file via dirfd
        //    (runs outside the commit lock so parallel saves exercise concurrent O_EXCL staging).
        let tmp_name =
            write_and_sync_exclusive_in_dir(parent_fd.as_fd(), stem, "tmp", payload_bytes, faults)?;
        let tmp_path = parent.join(&tmp_name);
        let bak_name = format!(".{stem}.bak");

        // Serialize backup + atomic replace per `(parent_dev, parent_ino, stem)` in-process so
        // concurrent parallel saves to the same file never race on `.bak` verification/cleanup.
        let target_lock = acquire_target_save_lock((parent_dev, parent_ino, stem.to_string()));
        let _commit_guard = target_lock.lock().unwrap_or_else(|e| e.into_inner());

        // 2. If a primary file already exists in `parent_fd`, stage a durable verified backup.
        let created_backup = match unix_dirfd::fstatat_nofollow_in_dir(parent_fd.as_fd(), stem) {
            Ok((_, _, mode, _)) => {
                if unix_dirfd::mode_is_symlink(mode) || !unix_dirfd::mode_is_reg(mode) {
                    let _ = unix_dirfd::unlink_in_dir(parent_fd.as_fd(), &tmp_name);
                    return Err(CoreError::InvalidDocument(format!(
                        "{context_label} Speicherziel ist ein Symlink oder keine regulaere Datei: '{}'",
                        path.display()
                    )));
                }
                if let Err(err) = create_durable_backup_copy_in_dir(
                    parent_fd.as_fd(),
                    stem,
                    &bak_name,
                    context_label,
                    faults,
                ) {
                    let _ = unix_dirfd::unlink_in_dir(parent_fd.as_fd(), &tmp_name);
                    return Err(err);
                }
                true
            }
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => false,
            Err(e) => {
                let _ = unix_dirfd::unlink_in_dir(parent_fd.as_fd(), &tmp_name);
                return Err(e.into());
            }
        };

        // Re-verify parent directory path still resolves to the pinned `(dev, ino)` before commit.
        let cur_parent_fd = unix_dirfd::open_dir_pinned_root_allow_parent(parent).map_err(|e| {
            let _ = unix_dirfd::unlink_in_dir(parent_fd.as_fd(), &tmp_name);
            map_dirfd_err(e, &dir_label, &parent.display().to_string())
        })?;
        let (cur_dev, cur_ino, cur_mode) =
            unix_dirfd::fstat_fd(cur_parent_fd.as_fd()).map_err(|e| {
                let _ = unix_dirfd::unlink_in_dir(parent_fd.as_fd(), &tmp_name);
                CoreError::Io(e)
            })?;
        if !unix_dirfd::mode_is_dir(cur_mode) || (cur_dev, cur_ino) != (parent_dev, parent_ino) {
            let _ = unix_dirfd::unlink_in_dir(parent_fd.as_fd(), &tmp_name);
            return Err(CoreError::InvalidDocument(format!(
                "{context_label} Zielverzeichnis wurde waehrend des Speicherns ausgetauscht: '{}'",
                parent.display()
            )));
        }
        drop(cur_parent_fd);

        // 3. Atomically replace target via the guaranteed-backup-preservation state machine over dirfd.
        let backup_ref = created_backup.then_some(backup_path.as_path());
        let dirfd_ops = UnixDirFdReplaceOps {
            dir_fd: parent_fd.as_fd(),
        };
        if let Some(plan) = faults {
            let mut fault_ops = FaultInjectedReplaceOps::new(dirfd_ops, path, plan);
            finalize_file_replace_with_ops(
                &tmp_path,
                path,
                parent,
                backup_ref,
                context_label,
                recovery_hint,
                &mut fault_ops,
            )
        } else {
            let mut ops = dirfd_ops;
            finalize_file_replace_with_ops(
                &tmp_path,
                path,
                parent,
                backup_ref,
                context_label,
                recovery_hint,
                &mut ops,
            )
        }
    }

    #[cfg(not(unix))]
    {
        let _ = &dir_label;
        if !parent.exists() {
            std::fs::create_dir_all(parent)?;
        }
        let tmp_path = write_and_sync_exclusive_file(parent, stem, "tmp", payload_bytes, faults)?;
        let lock_parent = std::fs::canonicalize(parent).unwrap_or_else(|_| parent.to_path_buf());
        let target_lock = acquire_target_save_lock((lock_parent, stem.to_string()));
        let _commit_guard = target_lock.lock().unwrap_or_else(|e| e.into_inner());
        let created_backup = match std::fs::symlink_metadata(path) {
            Ok(meta) => {
                if meta.file_type().is_symlink() || !meta.file_type().is_file() {
                    let _ = std::fs::remove_file(&tmp_path);
                    return Err(CoreError::InvalidDocument(format!(
                        "{context_label} Speicherziel ist ein Symlink oder keine regulaere Datei: '{}'",
                        path.display()
                    )));
                }
                if let Err(err) = create_durable_backup_copy(
                    path,
                    &backup_path,
                    parent,
                    stem,
                    context_label,
                    faults,
                ) {
                    let _ = std::fs::remove_file(&tmp_path);
                    return Err(err);
                }
                true
            }
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => false,
            Err(e) => {
                let _ = std::fs::remove_file(&tmp_path);
                return Err(e.into());
            }
        };
        let backup_ref = created_backup.then_some(backup_path.as_path());
        if let Some(plan) = faults {
            let mut fault_ops = FaultInjectedReplaceOps::new(StdFileReplaceOps, path, plan);
            finalize_file_replace_with_ops(
                &tmp_path,
                path,
                parent,
                backup_ref,
                context_label,
                recovery_hint,
                &mut fault_ops,
            )
        } else {
            let mut ops = StdFileReplaceOps;
            finalize_file_replace_with_ops(
                &tmp_path,
                path,
                parent,
                backup_ref,
                context_label,
                recovery_hint,
                &mut ops,
            )
        }
    }
}

#[cfg(unix)]
fn open_verified_regular_in_dir_os(
    dir_fd: std::os::fd::BorrowedFd<'_>,
    filename: &std::ffi::OsStr,
    context_label: &str,
) -> Result<std::fs::File, CoreError> {
    let name_disp = filename.to_string_lossy();
    let (l_dev, l_ino, l_mode, _) = unix_dirfd::fstatat_nofollow_in_dir_os(dir_fd, filename)?;
    if unix_dirfd::mode_is_symlink(l_mode) {
        return Err(CoreError::InvalidDocument(format!(
            "{context_label}: Symlink abgelehnt ('{name_disp}')"
        )));
    }
    if !unix_dirfd::mode_is_reg(l_mode) {
        return Err(CoreError::InvalidDocument(format!(
            "{context_label}: Keine regulaere Datei (FIFO/Verzeichnis/Geraet abgelehnt): '{name_disp}'"
        )));
    }
    let (file, f_dev, f_ino) =
        unix_dirfd::open_regular_file_in_dir_os(dir_fd, filename).map_err(|e| {
            if unix_dirfd::is_eloop(&e) {
                CoreError::InvalidDocument(format!(
                    "{context_label}: Symlink-Austausch (O_NOFOLLOW TOCTOU) beim Oeffnen abgelehnt: '{name_disp}'"
                ))
            } else if e.kind() == std::io::ErrorKind::InvalidInput {
                CoreError::InvalidDocument(format!(
                    "{context_label}: Geoeffnete Datei ist keine regulaere Datei: '{name_disp}'"
                ))
            } else {
                CoreError::Io(e)
            }
        })?;
    if l_dev != f_dev || l_ino != f_ino {
        return Err(CoreError::InvalidDocument(format!(
            "{context_label}: Dateiaustausch (TOCTOU) beim Oeffnen erkannt: '{name_disp}'"
        )));
    }
    Ok(file)
}

/// Opens an existing regular non-symlink file strictly fail-closed:
/// - On Unix: walks `parent` component-by-component via [`unix_dirfd::open_dir_pinned_root`]
///   (`openat(..., O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC)`), inspects the leaf via
///   `fstatat(..., AT_SYMLINK_NOFOLLOW)`, opens with `openat(..., O_RDONLY | O_NOFOLLOW |
///   O_NONBLOCK | O_CLOEXEC)`, and confirms `fstat` `S_IFREG` + `(st_dev, st_ino)` match.
/// - On non-Unix (Windows): uses `symlink_metadata`, `File::open`, and post-open metadata checks.
pub fn open_verified_regular_file(
    path: &Path,
    context_label: &str,
) -> Result<std::fs::File, CoreError> {
    #[cfg(unix)]
    {
        use std::os::fd::AsFd;
        let Some(fname) = path.file_name() else {
            return Err(CoreError::InvalidDocument(format!(
                "{context_label}: Keine regulaere Datei: '{}'",
                path.display()
            )));
        };
        let parent = parent_dir_for(path);
        let parent_fd = unix_dirfd::open_dir_pinned_root_allow_parent(parent)
            .map_err(|e| map_dirfd_err(e, context_label, &parent.display().to_string()))?;
        open_verified_regular_in_dir_os(parent_fd.as_fd(), fname, context_label)
    }
    #[cfg(not(unix))]
    {
        let lmeta = std::fs::symlink_metadata(path)?;
        if lmeta.file_type().is_symlink() {
            return Err(CoreError::InvalidDocument(format!(
                "{context_label}: Symlink abgelehnt ('{}')",
                path.display()
            )));
        }
        if !lmeta.file_type().is_file() {
            return Err(CoreError::InvalidDocument(format!(
                "{context_label}: Keine regulaere Datei (FIFO/Verzeichnis/Geraet abgelehnt): '{}'",
                path.display()
            )));
        }
        let file = std::fs::File::open(path)?;
        let fmeta = file.metadata()?;
        if !fmeta.file_type().is_file() {
            return Err(CoreError::InvalidDocument(format!(
                "{context_label}: Geoeffnete Datei ist keine regulaere Datei: '{}'",
                path.display()
            )));
        }
        Ok(file)
    }
}

/// Reads an existing regular non-symlink file up to `max_bytes` strictly fail-closed.
/// Rejects symlinks, Unix FIFOs (without blocking), directories, devices, and files exceeding
/// `max_bytes` (checked both before allocation and during streaming read).
pub fn read_regular_file_bounded_checked(
    path: &Path,
    max_bytes: usize,
    context_label: &str,
) -> Result<Vec<u8>, CoreError> {
    read_regular_file_bounded(path, max_bytes, context_label)
}

/// Reads an existing regular non-symlink UTF-8 text file up to `max_bytes` strictly fail-closed.
/// Rejects symlinks, Unix FIFOs (without blocking), directories, devices, oversized files, and
/// invalid UTF-8 sequences with actionable error messages.
pub fn read_regular_text_bounded(
    path: &Path,
    max_bytes: usize,
    context_label: &str,
) -> Result<String, CoreError> {
    let bytes = read_regular_file_bounded(path, max_bytes, context_label)?;
    String::from_utf8(bytes).map_err(|e| {
        CoreError::InvalidDocument(format!(
            "{context_label} enthaelt ungueltiges UTF-8 ('{}'): {e}",
            path.display()
        ))
    })
}

fn read_regular_file_bounded(
    path: &Path,
    max_bytes: usize,
    context_label: &str,
) -> Result<Vec<u8>, CoreError> {
    let file = open_verified_regular_file(path, context_label)?;
    let fmeta = file.metadata()?;
    if fmeta.len() > max_bytes as u64 {
        return Err(CoreError::InvalidDocument(format!(
            "{context_label} ueberschreitet die zulaessige Dateigroesse ({} > {max_bytes} Bytes)",
            fmeta.len()
        )));
    }
    let prealloc = usize::try_from(fmeta.len())
        .unwrap_or(0)
        .min(max_bytes)
        .min(1024 * 1024);
    let mut buf = Vec::with_capacity(prealloc);
    let limit = (max_bytes as u64).saturating_add(1);
    file.take(limit).read_to_end(&mut buf)?;
    if buf.len() > max_bytes {
        return Err(CoreError::InvalidDocument(format!(
            "{context_label} ueberschreitet die zulaessige Dateigroesse ({max_bytes} Bytes)"
        )));
    }
    Ok(buf)
}

/// Exhaustively verifies that every reachable `f32` and `f64` field inside a serializable CAD
/// document (`PartDocument`, `AssemblyDocument`, embedded sub-structures, sketches, PMI, camera
/// views, signatures, mates, patterns, configurations) is strictly finite (`!NaN`, `!±Infinity`),
/// catching `f32` overflows (such as `3.5e38`) as well as in-memory non-finite mutations with zero
/// heap allocations on the valid path.
pub(crate) fn validate_finite_floats<T: Serialize>(
    value: &T,
    context_label: &str,
) -> Result<(), CoreError> {
    crate::evidence::validate_all_floats_finite(value).map_err(|err| {
        CoreError::InvalidDocument(format!(
            "{context_label} enthaelt einen nicht-finiten Gleitkommawert ({err})"
        ))
    })
}

/// Removes orphaned regular sibling `.tmp` staging files matching `.<filename>.*.tmp` in `path`'s
/// parent directory without ever following or removing symlinks.
pub fn cleanup_stale_sibling_temps(path: &Path) -> Vec<PathBuf> {
    let mut cleaned = Vec::new();
    let Some(stem) = path
        .file_name()
        .and_then(|n| n.to_str())
        .filter(|s| !s.is_empty())
    else {
        return cleaned;
    };
    let parent = parent_dir_for(path);
    let prefix = format!(".{stem}.");

    #[cfg(unix)]
    let parent_fd = match unix_dirfd::open_dir_pinned_root_allow_parent(parent) {
        Ok(fd) => fd,
        Err(_) => return cleaned,
    };

    let Ok(rd) = std::fs::read_dir(parent) else {
        return cleaned;
    };
    for ent in rd.flatten() {
        let fname = ent.file_name();
        let Some(name_str) = fname.to_str() else {
            continue;
        };
        if name_str.starts_with(&prefix) && name_str.ends_with(".tmp") {
            #[cfg(unix)]
            {
                use std::os::fd::AsFd;
                if let Ok((_, _, mode, _)) =
                    unix_dirfd::fstatat_nofollow_in_dir(parent_fd.as_fd(), name_str)
                {
                    if !unix_dirfd::mode_is_symlink(mode)
                        && unix_dirfd::mode_is_reg(mode)
                        && unix_dirfd::unlink_in_dir(parent_fd.as_fd(), name_str).is_ok()
                    {
                        cleaned.push(parent.join(name_str));
                    }
                }
            }
            #[cfg(not(unix))]
            {
                let p = ent.path();
                if let Ok(meta) = std::fs::symlink_metadata(&p) {
                    if !meta.file_type().is_symlink()
                        && meta.file_type().is_file()
                        && std::fs::remove_file(&p).is_ok()
                    {
                        cleaned.push(p);
                    }
                }
            }
        }
    }
    cleaned.sort();
    cleaned
}

fn remove_stale_backup_if_regular(path: &Path) -> bool {
    let backup_path = ProjectPackage::backup_path_for(path);
    #[cfg(unix)]
    {
        use std::os::fd::AsFd;
        let Some(bak_name) = backup_path.file_name().and_then(|n| n.to_str()) else {
            return false;
        };
        let Ok(parent_fd) =
            unix_dirfd::open_dir_pinned_root_allow_parent(parent_dir_for(&backup_path))
        else {
            return false;
        };
        if let Ok((_, _, mode, _)) =
            unix_dirfd::fstatat_nofollow_in_dir(parent_fd.as_fd(), bak_name)
        {
            if !unix_dirfd::mode_is_symlink(mode) && unix_dirfd::mode_is_reg(mode) {
                return unix_dirfd::unlink_in_dir(parent_fd.as_fd(), bak_name).is_ok();
            }
        }
        false
    }
    #[cfg(not(unix))]
    {
        if let Ok(meta) = std::fs::symlink_metadata(&backup_path) {
            if !meta.file_type().is_symlink() && meta.file_type().is_file() {
                return std::fs::remove_file(&backup_path).is_ok();
            }
        }
        false
    }
}

/// Returns `true` ONLY when `raw` looks like a physically truncated/incomplete ZIP stream
/// (empty, or starts with a PKWARE Local File Header `PK\x03\x04` and lacks a structurally
/// complete EOCD + Central Directory). Complete ZIP archives that fail CRC, SHA-256, JSON,
/// manifest, symlink, or path-security validation return `false` so recovery never masks tampering.
fn is_physically_truncated_zip(raw: &[u8]) -> bool {
    if raw.is_empty() {
        return true;
    }
    // Any interrupted write of a PKWARE ZIP begins with local file header signature PK\x03\x04.
    if raw.len() < 4 || raw.get(0..4) != Some(&[0x50, 0x4B, 0x03, 0x04]) {
        return false;
    }
    if raw.len() < 22 {
        return true;
    }
    let Some(eocd) = find_valid_eocd(raw) else {
        return true;
    };
    let (Ok(cd_size), Ok(cd_offset)) = (read_u32_le(raw, eocd + 12), read_u32_le(raw, eocd + 16))
    else {
        return true;
    };
    let Some(cd_end) = (cd_offset as usize).checked_add(cd_size as usize) else {
        return true;
    };
    cd_end > eocd
}

fn is_valid_sha256_hex(s: &str) -> bool {
    s.len() == 64 && s.bytes().all(|b| matches!(b, b'0'..=b'9' | b'a'..=b'f'))
}

fn validate_hcproj_bytes_in_memory(
    raw: &[u8],
    extract_dir: &Path,
) -> Result<ValidatedProjectArchive, CoreError> {
    let files = read_zip_archive(raw).map_err(CoreError::InvalidDocument)?;

    let manifest_bytes = files
        .get("manifest.json")
        .ok_or_else(|| CoreError::InvalidDocument("manifest.json fehlt im .hcproj Paket".into()))?;
    let manifest_str = std::str::from_utf8(manifest_bytes).map_err(|e| {
        CoreError::InvalidDocument(format!("Ungueltiges UTF-8 in manifest.json: {e}"))
    })?;
    crate::evidence::validate_strict_json_str(
        manifest_str,
        MAX_ENTRY_BYTES,
        crate::evidence::MAX_STRICT_JSON_DEPTH,
    )
    .map_err(|e| {
        CoreError::InvalidDocument(format!(
            "Ungueltiges manifest.json (RFC 8259 / Duplikatpruefung): {e}"
        ))
    })?;
    let manifest: ProjectManifest = serde_json::from_str(manifest_str)?;
    if manifest.schema_version == 0 {
        return Err(CoreError::InvalidDocument(
            "Ungueltige .hcproj schema_version 0 (erwartet >= 1)".into(),
        ));
    }
    if manifest.schema_version > PROJECT_PACKAGE_VERSION {
        return Err(CoreError::UnsupportedVersion {
            found: manifest.schema_version,
            supported: PROJECT_PACKAGE_VERSION,
        });
    }

    if manifest.sha256_inventory.contains_key("manifest.json") {
        return Err(CoreError::InvalidDocument(
            "manifest.json darf nicht im eigenen SHA-256-Inventar stehen".into(),
        ));
    }

    // Require primary manifest entries to be covered by the SHA-256 inventory.
    if !manifest
        .sha256_inventory
        .contains_key(&manifest.active_part_entry)
    {
        return Err(CoreError::InvalidDocument(format!(
            "Aktives Teil '{}' fehlt im SHA-256-Inventar",
            manifest.active_part_entry
        )));
    }
    if let Some(ref d_entry) = manifest.drawing_entry {
        if !manifest.sha256_inventory.contains_key(d_entry) {
            return Err(CoreError::InvalidDocument(format!(
                "Zeichnung '{d_entry}' fehlt im SHA-256-Inventar"
            )));
        }
    }
    if let Some(ref a_entry) = manifest.assembly_entry {
        if !manifest.sha256_inventory.contains_key(a_entry) {
            return Err(CoreError::InvalidDocument(format!(
                "Baugruppe '{a_entry}' fehlt im SHA-256-Inventar"
            )));
        }
    }

    // Enforce exact 1:1 coverage between non-manifest ZIP entries and manifest.sha256_inventory.
    for entry_name in files.keys() {
        if entry_name != "manifest.json" && !manifest.sha256_inventory.contains_key(entry_name) {
            return Err(CoreError::InvalidDocument(format!(
                "Unverifizierter Paket-Eintrag fehlt im SHA-256-Inventar: '{entry_name}'"
            )));
        }
    }

    // Verify SHA-256 integrity of every archived asset in memory.
    for (entry_name, expected_sha) in &manifest.sha256_inventory {
        if !is_valid_sha256_hex(expected_sha) {
            return Err(CoreError::InvalidDocument(format!(
                "Ungueltiges SHA-256-Format im Inventar fuer '{entry_name}'"
            )));
        }
        let bytes = files.get(entry_name).ok_or_else(|| {
            CoreError::InvalidDocument(format!("Fehlender Paket-Eintrag: {entry_name}"))
        })?;
        let actual_sha = sha256_hex(bytes);
        if actual_sha != *expected_sha {
            return Err(CoreError::InvalidDocument(format!(
                "SHA-256 Pruefsummenfehler fuer '{entry_name}' (erwartet {expected_sha}, erhalten {actual_sha})"
            )));
        }
    }

    // Validate all embedded import filenames strictly in memory before touching disk.
    let mut imports_to_extract: Vec<(String, Vec<u8>)> = Vec::new();
    for (entry_name, bytes) in &files {
        if let Some(fname) = entry_name.strip_prefix("imports/") {
            if !is_safe_import_filename(fname) {
                return Err(CoreError::InvalidDocument(format!(
                    "Ungueltiger Import-Pfad im Paket: {entry_name}"
                )));
            }
            imports_to_extract.push((entry_name.clone(), bytes.clone()));
        }
    }

    // Validate and parse PartDocument strictly in memory.
    let part_bytes = files.get(&manifest.active_part_entry).ok_or_else(|| {
        CoreError::InvalidDocument(format!(
            "Aktives Teil '{}' fehlt im Paket",
            manifest.active_part_entry
        ))
    })?;
    let mut part = PartDocument::from_json_str(
        std::str::from_utf8(part_bytes)
            .map_err(|e| CoreError::InvalidDocument(format!("Ungueltiges UTF-8: {e}")))?,
    )?;
    remap_part_steps(&mut part, extract_dir, &manifest.sha256_inventory)?;

    // Validate and parse optional DrawingDocument strictly in memory.
    let drawing = if let Some(ref d_entry) = manifest.drawing_entry {
        let b = files.get(d_entry).ok_or_else(|| {
            CoreError::InvalidDocument(format!("Zeichnung '{d_entry}' fehlt im Paket"))
        })?;
        let s = std::str::from_utf8(b)
            .map_err(|e| CoreError::InvalidDocument(format!("Drawing UTF-8: {e}")))?;
        crate::evidence::validate_strict_json_str(
            s,
            MAX_ENTRY_BYTES,
            crate::evidence::MAX_STRICT_JSON_DEPTH,
        )
        .map_err(|e| {
            CoreError::InvalidDocument(format!(
                "Ungueltiges Drawing JSON '{d_entry}' (RFC 8259 / Duplikatpruefung): {e}"
            ))
        })?;
        let drw = DrawingDocument::from_json_str(s)?;
        if drw.schema_version == 0 {
            return Err(CoreError::InvalidDocument(
                "Ungueltige Drawing schema_version 0 im .hcproj Paket".into(),
            ));
        }
        Some(drw)
    } else {
        None
    };

    // Validate and parse optional AssemblyDocument strictly in memory.
    let assembly = if let Some(ref a_entry) = manifest.assembly_entry {
        let b = files.get(a_entry).ok_or_else(|| {
            CoreError::InvalidDocument(format!("Baugruppe '{a_entry}' fehlt im Paket"))
        })?;
        let s = std::str::from_utf8(b)
            .map_err(|e| CoreError::InvalidDocument(format!("Assembly UTF-8: {e}")))?;
        let mut asm = AssemblyDocument::from_json_str(s)?;
        if asm.schema_version == 0 {
            return Err(CoreError::InvalidDocument(
                "Ungueltige Assembly schema_version 0 im .hcproj Paket".into(),
            ));
        }
        remap_assembly_steps(&mut asm, extract_dir, &manifest.sha256_inventory, 0)?;
        Some(asm)
    } else {
        None
    };

    // Validate and parse optional revisions log strictly in memory.
    let revisions = if let Some(b) = files.get("history/revisions.json") {
        let s = std::str::from_utf8(b).map_err(|e| {
            CoreError::InvalidDocument(format!(
                "Ungueltiges UTF-8 in 'history/revisions.json': {e}"
            ))
        })?;
        crate::evidence::validate_strict_json_str(
            s,
            MAX_ENTRY_BYTES,
            crate::evidence::MAX_STRICT_JSON_DEPTH,
        )
        .map_err(|e| {
            CoreError::InvalidDocument(format!(
                "Ungueltiger Revisionsverlauf 'history/revisions.json' (RFC 8259 / Duplikatpruefung): {e}"
            ))
        })?;
        serde_json::from_str::<Vec<DrawingRevisionEntry>>(s).map_err(|e| {
            CoreError::InvalidDocument(format!(
                "Ungueltiger Revisionsverlauf 'history/revisions.json': {e}"
            ))
        })?
    } else {
        Vec::new()
    };

    // Validate and parse optional sealed engineering evidence envelope strictly in memory
    // (already SHA-256-verified via `manifest.sha256_inventory` above; parsed with 0-ULP exact floats).
    let evidence_envelope = if let Some(b) = files.get(crate::evidence::HCPROJ_EVIDENCE_ENTRY_PATH)
    {
        let env = crate::evidence::PersistedEvidenceEnvelope::from_json_slice(b).map_err(|e| {
            CoreError::InvalidDocument(format!(
                "Evidenz-Umschlag '{}' fehlgeschlagen bei Integritaetspruefung (fail-closed): {e}",
                crate::evidence::HCPROJ_EVIDENCE_ENTRY_PATH
            ))
        })?;
        Some(env)
    } else {
        None
    };

    Ok(ValidatedProjectArchive {
        project_name: manifest.project_name,
        part,
        drawing,
        assembly,
        revisions,
        evidence_envelope,
        imports_to_extract,
    })
}

#[cfg(not(unix))]
fn verify_path_not_symlink_dir(path: &Path, label: &str) -> Result<bool, CoreError> {
    match std::fs::symlink_metadata(path) {
        Ok(meta) => {
            if meta.file_type().is_symlink() {
                return Err(CoreError::InvalidDocument(format!(
                    "{label} ist ein Symlink und wird abgelehnt: '{}'",
                    path.display()
                )));
            }
            if !meta.file_type().is_dir() {
                return Err(CoreError::InvalidDocument(format!(
                    "{label} ist kein Verzeichnis: '{}'",
                    path.display()
                )));
            }
            Ok(true)
        }
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(false),
        Err(e) => Err(e.into()),
    }
}

#[cfg(not(unix))]
fn verify_target_not_symlink_file(path: &Path, label: &str) -> Result<(), CoreError> {
    match std::fs::symlink_metadata(path) {
        Ok(meta) => {
            if meta.file_type().is_symlink() {
                return Err(CoreError::InvalidDocument(format!(
                    "{label} ist ein Symlink und wird nicht ueberschrieben: '{}'",
                    path.display()
                )));
            }
            if !meta.file_type().is_file() {
                return Err(CoreError::InvalidDocument(format!(
                    "{label} ist keine regulaere Datei: '{}'",
                    path.display()
                )));
            }
            Ok(())
        }
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(()),
        Err(e) => Err(e.into()),
    }
}

#[cfg(not(unix))]
struct ExtractPreflightPlan {
    extract_existed: bool,
    missing_components: Vec<PathBuf>,
}

#[cfg(not(unix))]
fn preflight_verify_extract_ancestors(
    extract_dir: &Path,
) -> Result<ExtractPreflightPlan, CoreError> {
    use std::path::Component;
    let mut cur = PathBuf::new();
    let mut saw_missing = false;
    let mut missing_components: Vec<PathBuf> = Vec::new();
    let mut checked_any = false;

    for comp in extract_dir.components() {
        cur.push(comp.as_os_str());
        if matches!(
            comp,
            Component::RootDir | Component::Prefix(_) | Component::CurDir
        ) {
            continue;
        }
        checked_any = true;
        if !saw_missing {
            let label = if cur == extract_dir {
                "Extraktionsverzeichnis"
            } else {
                "Uebergeordnetes Extraktionsverzeichnis"
            };
            match std::fs::symlink_metadata(&cur) {
                Ok(meta) => {
                    if meta.file_type().is_symlink() {
                        return Err(CoreError::InvalidDocument(format!(
                            "{label} ist ein Symlink und wird abgelehnt: '{}'",
                            cur.display()
                        )));
                    }
                    if !meta.file_type().is_dir() {
                        return Err(CoreError::InvalidDocument(format!(
                            "{label} ist kein Verzeichnis: '{}'",
                            cur.display()
                        )));
                    }
                }
                Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
                    if matches!(comp, Component::ParentDir) {
                        return Err(CoreError::InvalidDocument(format!(
                            "Ungueltiges '..'-Segment ueber nicht existierendes Verzeichnis in '{}'",
                            extract_dir.display()
                        )));
                    }
                    saw_missing = true;
                    missing_components.push(cur.clone());
                }
                Err(e) => return Err(e.into()),
            }
        } else {
            if matches!(comp, Component::ParentDir) {
                return Err(CoreError::InvalidDocument(format!(
                    "Ungueltiges '..'-Segment nach nicht existierendem Verzeichnis in '{}'",
                    extract_dir.display()
                )));
            }
            missing_components.push(cur.clone());
        }
    }

    if !checked_any {
        let existed = verify_path_not_symlink_dir(extract_dir, "Extraktionsverzeichnis")?;
        return Ok(ExtractPreflightPlan {
            extract_existed: existed,
            missing_components,
        });
    }

    Ok(ExtractPreflightPlan {
        extract_existed: !saw_missing,
        missing_components,
    })
}

struct ParsedExtractEntry<'a> {
    dir_segments: Vec<String>,
    filename: String,
    rel_path: &'a str,
    bytes: &'a [u8],
}

fn parse_and_validate_extract_entries<'a>(
    entries: &'a [(String, Vec<u8>)],
) -> Result<(Vec<ParsedExtractEntry<'a>>, Vec<Vec<String>>), CoreError> {
    let mut seen_files: BTreeMap<String, &str> = BTreeMap::new();
    let mut seen_parent_dirs: BTreeMap<String, &str> = BTreeMap::new();
    let mut unique_dirs: std::collections::BTreeSet<(usize, Vec<String>)> =
        std::collections::BTreeSet::new();
    let mut parsed = Vec::with_capacity(entries.len());

    for (rel_path, bytes) in entries {
        validate_archive_entry_path(rel_path, false).map_err(CoreError::InvalidDocument)?;
        let canonical_key = canonical_collision_key(rel_path);
        if let Some(existing) = seen_files.get(&canonical_key) {
            return Err(CoreError::InvalidDocument(format!(
                "Plattformuebergreifende Kollision bei Extraktion abgelehnt: '{existing}' vs '{rel_path}'"
            )));
        }
        if let Some(child) = seen_parent_dirs.get(&canonical_key) {
            return Err(CoreError::InvalidDocument(format!(
                "Pfad-Kollision zwischen Datei '{rel_path}' und Elternverzeichnis von '{child}' abgelehnt"
            )));
        }

        let parts: Vec<&str> = rel_path.split('/').collect();
        let Some((&filename, dir_parts)) = parts.split_last() else {
            return Err(CoreError::InvalidDocument(format!(
                "Ungueltiger Extraktionspfad ohne Dateinamen: '{rel_path}'"
            )));
        };

        let mut prefix_segs: Vec<String> = Vec::with_capacity(dir_parts.len());
        let mut prefix_str = String::new();
        for &seg in dir_parts {
            if !prefix_str.is_empty() {
                prefix_str.push('/');
            }
            prefix_str.push_str(seg);
            let pkey = canonical_collision_key(&prefix_str);
            if let Some(existing_file) = seen_files.get(&pkey) {
                return Err(CoreError::InvalidDocument(format!(
                    "Pfad-Kollision zwischen Verzeichnis '{prefix_str}' und Datei '{existing_file}' abgelehnt"
                )));
            }
            seen_parent_dirs.entry(pkey).or_insert(rel_path.as_str());
            prefix_segs.push(seg.to_string());
            unique_dirs.insert((prefix_segs.len(), prefix_segs.clone()));
        }
        seen_files.insert(canonical_key, rel_path.as_str());

        parsed.push(ParsedExtractEntry {
            dir_segments: prefix_segs,
            filename: filename.to_string(),
            rel_path: rel_path.as_str(),
            bytes: bytes.as_slice(),
        });
    }

    let ordered_dirs = unique_dirs.into_iter().map(|(_, segs)| segs).collect();
    Ok((parsed, ordered_dirs))
}

#[cfg(unix)]
fn verify_pinned_dir_fd_identity(
    path: &Path,
    expected_id: (u64, u64),
    label: &str,
) -> Result<(), CoreError> {
    use std::os::fd::AsFd;
    let display = path.display().to_string();
    let cur_fd =
        unix_dirfd::open_dir_pinned_root(path).map_err(|e| map_dirfd_err(e, label, &display))?;
    let (dev, ino, mode) = unix_dirfd::fstat_fd(cur_fd.as_fd())?;
    if !unix_dirfd::mode_is_dir(mode) || (dev, ino) != expected_id {
        return Err(CoreError::InvalidDocument(format!(
            "{label} wurde waehrend der Extraktion ausgetauscht: '{display}'"
        )));
    }
    Ok(())
}

#[cfg(unix)]
fn verify_pinned_extract_tree(
    extract_dir: &Path,
    root_id: (u64, u64),
    root_fd: std::os::fd::BorrowedFd<'_>,
    pinned_subdirs: &BTreeMap<Vec<String>, (std::os::fd::OwnedFd, (u64, u64))>,
) -> Result<(), CoreError> {
    use std::os::fd::AsFd;
    verify_pinned_dir_fd_identity(extract_dir, root_id, "Extraktionsverzeichnis")?;
    for (dir_segs, (_, expected_id)) in pinned_subdirs {
        let mut cur_opt: Option<std::os::fd::OwnedFd> = None;
        let mut walked = String::new();
        for seg in dir_segs {
            if !walked.is_empty() {
                walked.push('/');
            }
            walked.push_str(seg);
            let parent_fd = cur_opt.as_ref().map_or(root_fd, AsFd::as_fd);
            let next_fd = unix_dirfd::open_subdir_nofollow_os(parent_fd, std::ffi::OsStr::new(seg))
                .map_err(|e| {
                    map_dirfd_err(
                        e,
                        "Extraktions-Unterverzeichnis (Mid-Extract Swap)",
                        &walked,
                    )
                })?;
            cur_opt = Some(next_fd);
        }
        if let Some(leaf_fd) = cur_opt {
            let (dev, ino, mode) = unix_dirfd::fstat_fd(leaf_fd.as_fd())?;
            if !unix_dirfd::mode_is_dir(mode) || (dev, ino) != *expected_id {
                return Err(CoreError::InvalidDocument(format!(
                    "Extraktions-Unterverzeichnis wurde waehrend der Extraktion ausgetauscht: '{}'",
                    dir_segs.join("/")
                )));
            }
        }
    }
    Ok(())
}

/// Extracts pre-validated relative archive entries into `extract_dir` using POSIX `dirfd`-pinned
/// operations on Unix and top-down `symlink_metadata` preflight on non-Unix (Windows).
///
/// # Unix Kernel-Level Hardening (`#[cfg(unix)] mod unix_dirfd`)
/// - Walks every ancestor of `extract_dir` from `/` with `openat(..., O_RDONLY | O_DIRECTORY |
///   O_NOFOLLOW | O_CLOEXEC)` (respecting only exact verified macOS `/tmp -> private/tmp`,
///   `/var -> private/var`, `/etc -> private/etc` top-level symlinks).
/// - Executes every relative subdirectory creation/traversal (`mkdirat` + `openat(O_DIRECTORY |
///   O_NOFOLLOW | O_CLOEXEC)`), exclusive temp file creation (`openat(O_WRONLY | O_CREAT | O_EXCL
///   | O_NOFOLLOW | O_CLOEXEC)`), `fsync`, target verification (`fstatat(AT_SYMLINK_NOFOLLOW)`),
///   atomic `renameat`, and cleanup (`unlinkat`) strictly through pinned `OwnedFd` descriptors.
/// - Re-verifies the entire pinned `(dev, ino)` directory chain from `/` and `root_fd` both
///   pre-commit and post-commit so even a concurrent external pathname swap is detected fail-closed
///   while zero bytes escape the pinned directory inodes.
///
/// # Honest Residual Boundaries
/// - Uses portable POSIX component-wise `openat(..., O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC)` across
///   both macOS and Linux (without requiring Linux 5.6+ `openat2(RESOLVE_NO_SYMLINKS | RESOLVE_BENEATH)`).
/// - If the caller-supplied root directory itself was moved/replaced to another real non-symlink
///   directory *before* `open_dir_pinned_root` opened that component, the walk opens that directory.
/// - On Windows (`#[cfg(not(unix))]`), `dirfd` syscalls are unavailable; extraction falls back to
///   top-down `symlink_metadata` preflight and exclusive `create_new` staging.
fn extract_hcproj_archive_safe(
    extract_dir: &Path,
    entries: &[(String, Vec<u8>)],
) -> Result<(), CoreError> {
    extract_hcproj_archive_safe_with_hook(extract_dir, entries, |_| {})
}

/// Deterministic fault-injection seam for [`extract_hcproj_archive_safe`] allowing integration
/// tests to inject adversarial directory-to-symlink swaps at exact `dirfd` step boundaries.
/// Production callers MUST use [`ProjectPackage::open_hcproj`].
#[doc(hidden)]
pub fn extract_hcproj_with_step_hook<F>(
    extract_dir: &Path,
    entries: &[(String, Vec<u8>)],
    hook: F,
) -> Result<(), CoreError>
where
    F: FnMut(ExtractStepEvent<'_>),
{
    extract_hcproj_archive_safe_with_hook(extract_dir, entries, hook)
}

fn extract_hcproj_archive_safe_with_hook<F>(
    extract_dir: &Path,
    entries: &[(String, Vec<u8>)],
    mut hook: F,
) -> Result<(), CoreError>
where
    F: FnMut(ExtractStepEvent<'_>),
{
    // 1. Validate EVERY relative archive path & canonical cross-platform collision in memory
    //    BEFORE touching disk.
    let (parsed_entries, ordered_dirs) = parse_and_validate_extract_entries(entries)?;

    #[cfg(unix)]
    {
        use std::os::fd::{AsFd, BorrowedFd, OwnedFd};

        struct StagedMember {
            dir_segments: Vec<String>,
            tmp_name: String,
            dest_name: String,
            rel_path: String,
        }

        fn dir_fd_for<'a>(
            dir_segs: &[String],
            root_fd: BorrowedFd<'a>,
            subdirs: &'a BTreeMap<Vec<String>, (OwnedFd, (u64, u64))>,
        ) -> Result<BorrowedFd<'a>, CoreError> {
            if dir_segs.is_empty() {
                Ok(root_fd)
            } else {
                subdirs
                    .get(dir_segs)
                    .map(|(fd, _)| fd.as_fd())
                    .ok_or_else(|| {
                        CoreError::InvalidDocument(format!(
                            "Internes gepinntes Extraktionsverzeichnis fehlt: '{}'",
                            dir_segs.join("/")
                        ))
                    })
            }
        }

        let cleanup_staged =
            |items: &[StagedMember],
             root_fd: BorrowedFd<'_>,
             subdirs: &BTreeMap<Vec<String>, (OwnedFd, (u64, u64))>| {
                for item in items {
                    if let Ok(fd) = dir_fd_for(&item.dir_segments, root_fd, subdirs) {
                        let _ = unix_dirfd::unlink_in_dir(fd, &item.tmp_name);
                    }
                }
            };

        // 2. Top-down preflight audit from `/` via `openat(O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC)`
        //    BEFORE creating any directory or writing a single byte.
        let extract_disp = extract_dir.display().to_string();
        let (mut cur_fd, missing_root_segs) = unix_dirfd::walk_existing_prefix_pinned(extract_dir)
            .map_err(|e| map_dirfd_err(e, "Extraktionsverzeichnis", &extract_disp))?;

        if missing_root_segs.is_empty() && !parsed_entries.is_empty() {
            // `extract_dir` already exists: audit any pre-existing relative subdirs & target files
            // strictly via `cur_fd` without creating anything yet.
            let mut preflight_dirs: BTreeMap<Vec<String>, OwnedFd> = BTreeMap::new();
            for dir_segs in &ordered_dirs {
                let parent_opt = if dir_segs.len() == 1 {
                    Some(cur_fd.as_fd())
                } else {
                    preflight_dirs
                        .get(&dir_segs[..dir_segs.len() - 1])
                        .map(AsFd::as_fd)
                };
                let Some(parent_fd) = parent_opt else {
                    continue;
                };
                let Some(seg) = dir_segs.last() else {
                    continue;
                };
                match unix_dirfd::open_subdir_nofollow_os(parent_fd, std::ffi::OsStr::new(seg)) {
                    Ok(sub_fd) => {
                        preflight_dirs.insert(dir_segs.clone(), sub_fd);
                    }
                    Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
                    Err(e) => {
                        return Err(map_dirfd_err(
                            e,
                            "Import-Extraktionsverzeichnis",
                            &dir_segs.join("/"),
                        ));
                    }
                }
            }
            for item in &parsed_entries {
                let target_parent = if item.dir_segments.is_empty() {
                    Some(cur_fd.as_fd())
                } else {
                    preflight_dirs.get(&item.dir_segments).map(AsFd::as_fd)
                };
                if let Some(pfd) = target_parent {
                    verify_target_not_symlink_in_dir(pfd, &item.filename, "Import-Zieldatei")?;
                }
            }
        }

        // 3. Create missing components of `extract_dir` one-by-one strictly from the pinned
        //    deepest existing ancestor via `mkdirat` + `openat(O_DIRECTORY | O_NOFOLLOW)`.
        for seg in &missing_root_segs {
            let seg_disp = seg.to_string_lossy();
            cur_fd = unix_dirfd::open_or_create_subdir_pinned_os(cur_fd.as_fd(), seg.as_os_str())
                .map_err(|e| map_dirfd_err(e, "Extraktionsverzeichnis", &seg_disp))?;
        }
        let root_fd = cur_fd;
        let (root_dev, root_ino, root_mode) = unix_dirfd::fstat_fd(root_fd.as_fd())?;
        if !unix_dirfd::mode_is_dir(root_mode) {
            return Err(CoreError::InvalidDocument(format!(
                "Extraktionsverzeichnis ist kein Verzeichnis: '{extract_disp}'"
            )));
        }
        hook(ExtractStepEvent::AfterPinRoot);

        if parsed_entries.is_empty() {
            return Ok(());
        }

        // 4. Create/open and pin EVERY relative archive subdirectory strictly through `root_fd`.
        let mut pinned_subdirs: BTreeMap<Vec<String>, (OwnedFd, (u64, u64))> = BTreeMap::new();
        for dir_segs in &ordered_dirs {
            let rel_dir = dir_segs.join("/");
            let parent_fd = if dir_segs.len() == 1 {
                root_fd.as_fd()
            } else {
                pinned_subdirs
                    .get(&dir_segs[..dir_segs.len() - 1])
                    .map(|(fd, _)| fd.as_fd())
                    .ok_or_else(|| {
                        CoreError::InvalidDocument(format!(
                            "Uebergeordnetes Extraktionsverzeichnis fehlt: '{rel_dir}'"
                        ))
                    })?
            };
            let seg = dir_segs.last().ok_or_else(|| {
                CoreError::InvalidDocument(format!("Leeres Verzeichnissegment in '{rel_dir}'"))
            })?;
            hook(ExtractStepEvent::BeforeEnterSubdir {
                relative_dir: &rel_dir,
            });
            let sub_fd = unix_dirfd::open_or_create_subdir_pinned(parent_fd, seg)
                .map_err(|e| map_dirfd_err(e, "Import-Extraktionsverzeichnis", &rel_dir))?;
            let (dev, ino, mode) = unix_dirfd::fstat_fd(sub_fd.as_fd())?;
            if !unix_dirfd::mode_is_dir(mode) {
                return Err(CoreError::InvalidDocument(format!(
                    "Import-Extraktionsverzeichnis ist kein Verzeichnis: '{rel_dir}'"
                )));
            }
            pinned_subdirs.insert(dir_segs.clone(), (sub_fd, (dev, ino)));
            hook(ExtractStepEvent::AfterPinSubdir {
                relative_dir: &rel_dir,
            });
        }

        // 5. Stage EVERY archive member into an exclusive `O_CREAT | O_EXCL | O_NOFOLLOW | O_CLOEXEC`
        //    temp file strictly inside its pinned `dirfd`, flushing & fsyncing each file.
        let mut staged: Vec<StagedMember> = Vec::with_capacity(parsed_entries.len());
        for item in &parsed_entries {
            let target_dir_fd = dir_fd_for(&item.dir_segments, root_fd.as_fd(), &pinned_subdirs)?;
            if let Err(err) =
                verify_target_not_symlink_in_dir(target_dir_fd, &item.filename, "Import-Zieldatei")
            {
                cleanup_staged(&staged, root_fd.as_fd(), &pinned_subdirs);
                return Err(err);
            }
            match write_and_sync_exclusive_in_dir(
                target_dir_fd,
                "hcproj_extract",
                "tmp",
                item.bytes,
                None,
            ) {
                Ok(tmp_name) => staged.push(StagedMember {
                    dir_segments: item.dir_segments.clone(),
                    tmp_name,
                    dest_name: item.filename.clone(),
                    rel_path: item.rel_path.to_string(),
                }),
                Err(err) => {
                    cleanup_staged(&staged, root_fd.as_fd(), &pinned_subdirs);
                    return Err(err);
                }
            }
        }

        // 6. Pre-commit invariant check: re-walk `extract_dir` from `/` and every relative subdir
        //    from `root_fd` via `openat(O_DIRECTORY | O_NOFOLLOW)` to detect any mid-staging swap
        //    and clean up ALL staged temp files via `unlinkat` on failure.
        if let Err(err) = verify_pinned_extract_tree(
            extract_dir,
            (root_dev, root_ino),
            root_fd.as_fd(),
            &pinned_subdirs,
        ) {
            cleanup_staged(&staged, root_fd.as_fd(), &pinned_subdirs);
            return Err(err);
        }

        // 7. Commit each staged file strictly via `renameat` on its pinned `dirfd`.
        for (idx, item) in staged.iter().enumerate() {
            hook(ExtractStepEvent::BeforeCommitFile {
                relative_path: &item.rel_path,
            });
            let target_dir_fd = dir_fd_for(&item.dir_segments, root_fd.as_fd(), &pinned_subdirs)?;
            let commit_res = verify_target_not_symlink_in_dir(
                target_dir_fd,
                &item.dest_name,
                "Import-Zieldatei",
            )
            .and_then(|()| {
                unix_dirfd::rename_in_dir(target_dir_fd, &item.tmp_name, &item.dest_name)
                    .map_err(CoreError::Io)
            });
            if let Err(err) = commit_res {
                cleanup_staged(&staged[idx..], root_fd.as_fd(), &pinned_subdirs);
                return Err(err);
            }
        }

        // 8. Sync every touched directory FD + root FD.
        for (sub_fd, _) in pinned_subdirs.values() {
            sync_dir_fd_strict_io(sub_fd.as_fd())?;
        }
        sync_dir_fd_strict_io(root_fd.as_fd())?;

        // 9. Post-commit invariant verification: if an adversary swapped an external pathname right
        //    before `renameat`, the write stayed confined strictly to the pinned inode (zero escape
        //    to any symlink target), and this verification fails closed so callers never trust a
        //    tampered directory tree.
        verify_pinned_extract_tree(
            extract_dir,
            (root_dev, root_ino),
            root_fd.as_fd(),
            &pinned_subdirs,
        )?;
        Ok(())
    }

    #[cfg(not(unix))]
    {
        // Non-Unix (Windows) fallback: top-down `symlink_metadata` preflight + exclusive staging.
        let plan = preflight_verify_extract_ancestors(extract_dir)?;
        if plan.extract_existed && !parsed_entries.is_empty() {
            for dir_segs in &ordered_dirs {
                let mut cur = extract_dir.to_path_buf();
                for seg in dir_segs {
                    cur.push(seg);
                }
                let _ = verify_path_not_symlink_dir(&cur, "Import-Extraktionsverzeichnis")?;
            }
            for item in &parsed_entries {
                let mut dest = extract_dir.to_path_buf();
                for seg in &item.dir_segments {
                    dest.push(seg);
                }
                dest.push(&item.filename);
                verify_target_not_symlink_file(&dest, "Import-Zieldatei")?;
            }
        }

        for dir_comp in &plan.missing_components {
            match std::fs::create_dir(dir_comp) {
                Ok(()) => {}
                Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => {}
                Err(e) => return Err(e.into()),
            }
            let _ = verify_path_not_symlink_dir(dir_comp, "Extraktionsverzeichnis")?;
        }
        let _ = verify_path_not_symlink_dir(extract_dir, "Extraktionsverzeichnis")?;
        hook(ExtractStepEvent::AfterPinRoot);

        if parsed_entries.is_empty() {
            return Ok(());
        }

        for dir_segs in &ordered_dirs {
            let rel_dir = dir_segs.join("/");
            let mut cur = extract_dir.to_path_buf();
            for seg in dir_segs {
                cur.push(seg);
            }
            hook(ExtractStepEvent::BeforeEnterSubdir {
                relative_dir: &rel_dir,
            });
            match std::fs::create_dir(&cur) {
                Ok(()) => {}
                Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => {}
                Err(e) => return Err(e.into()),
            }
            let _ = verify_path_not_symlink_dir(&cur, "Import-Extraktionsverzeichnis")?;
            hook(ExtractStepEvent::AfterPinSubdir {
                relative_dir: &rel_dir,
            });
        }

        let mut staged: Vec<(PathBuf, PathBuf, PathBuf, String)> =
            Vec::with_capacity(parsed_entries.len());
        for item in &parsed_entries {
            let mut target_dir = extract_dir.to_path_buf();
            for seg in &item.dir_segments {
                target_dir.push(seg);
            }
            let dest = target_dir.join(&item.filename);
            if let Err(err) = verify_target_not_symlink_file(&dest, "Import-Zieldatei") {
                for (tmp, _, _, _) in &staged {
                    let _ = std::fs::remove_file(tmp);
                }
                return Err(err);
            }
            match write_and_sync_exclusive_file(
                &target_dir,
                "hcproj_extract",
                "tmp",
                item.bytes,
                None,
            ) {
                Ok(tmp_path) => {
                    staged.push((tmp_path, dest, target_dir, item.rel_path.to_string()))
                }
                Err(err) => {
                    for (tmp, _, _, _) in &staged {
                        let _ = std::fs::remove_file(tmp);
                    }
                    return Err(err);
                }
            }
        }

        for idx in 0..staged.len() {
            let (ref tmp_path, ref dest_path, ref target_dir, ref rel_path) = staged[idx];
            hook(ExtractStepEvent::BeforeCommitFile {
                relative_path: rel_path,
            });
            let commit_res = verify_target_not_symlink_file(dest_path, "Import-Zieldatei")
                .and_then(|()| replace_file_no_backup(tmp_path, dest_path, target_dir));
            if let Err(err) = commit_res {
                for (rem_tmp, _, _, _) in staged.iter().skip(idx) {
                    let _ = std::fs::remove_file(rem_tmp);
                }
                return Err(err);
            }
        }
        Ok(())
    }
}

fn sanitize_part_entry_stem(raw: &str) -> String {
    let safe: String = raw
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '_' || c == '-' {
                c
            } else {
                '_'
            }
        })
        .collect();
    let trimmed = safe.trim_matches(|c| c == '.' || c == ' ');
    if trimmed.is_empty() {
        "Part1".to_string()
    } else if is_windows_reserved_name(trimmed) {
        format!("Part_{trimmed}")
    } else {
        trimmed.to_string()
    }
}

fn sanitize_import_filename(raw: &str, fallback: &str) -> String {
    let mut s: String = raw
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || matches!(c, '_' | '-' | '.') {
                c
            } else {
                '_'
            }
        })
        .collect();
    while s.contains("..") {
        s = s.replace("..", "_");
    }
    let trimmed = s.trim_matches(|c| c == '.' || c == '_' || c == ' ');
    if !trimmed.is_empty() && is_safe_import_filename(trimmed) {
        trimmed.to_string()
    } else if !trimmed.is_empty() && is_windows_reserved_name(trimmed) {
        let prefixed = format!("imp_{trimmed}");
        if is_safe_import_filename(&prefixed) {
            prefixed
        } else {
            fallback.to_string()
        }
    } else {
        fallback.to_string()
    }
}

fn embed_step_file(
    src_path: &mut PathBuf,
    fallback_name: String,
    used_import_names: &mut BTreeMap<String, usize>,
    inventory: &mut BTreeMap<String, String>,
    entries: &mut Vec<(String, Vec<u8>)>,
) -> Result<(), CoreError> {
    let raw_bytes = read_regular_file_bounded(
        src_path,
        MAX_ENTRY_BYTES,
        &format!("Externes STEP '{}'", src_path.display()),
    )
    .map_err(|e| match e {
        CoreError::Io(io_err) => CoreError::InvalidDocument(format!(
            "Externes STEP '{}' konnte fuer Projektpaket nicht gelesen werden: {io_err}",
            src_path.display()
        )),
        other => other,
    })?;
    let raw_base = src_path
        .file_name()
        .map(|s| s.to_string_lossy().to_string())
        .unwrap_or_default();
    let safe_fallback = sanitize_import_filename(&fallback_name, "import.step");
    let base_name = sanitize_import_filename(&raw_base, &safe_fallback);

    let key_canonical = canonical_collision_key(&base_name);
    let mut idx = *used_import_names.get(&key_canonical).unwrap_or(&0);
    let unique_name = loop {
        let candidate = if idx == 0 {
            base_name.clone()
        } else {
            format!("{idx}_{base_name}")
        };
        let rel_candidate_key = canonical_collision_key(&format!("imports/{candidate}"));
        let collides = inventory
            .keys()
            .any(|k| canonical_collision_key(k) == rel_candidate_key)
            || entries
                .iter()
                .any(|(k, _)| canonical_collision_key(k) == rel_candidate_key);
        idx += 1;
        if !collides && is_safe_import_filename(&candidate) {
            break candidate;
        }
    };
    used_import_names.insert(key_canonical, idx);

    let rel_entry = format!("imports/{unique_name}");
    inventory.insert(rel_entry.clone(), sha256_hex(&raw_bytes));
    entries.push((rel_entry.clone(), raw_bytes));
    *src_path = PathBuf::from(rel_entry);
    Ok(())
}

fn embed_part_steps(
    part: &mut PartDocument,
    used_import_names: &mut BTreeMap<String, usize>,
    inventory: &mut BTreeMap<String, String>,
    entries: &mut Vec<(String, Vec<u8>)>,
) -> Result<(), CoreError> {
    for feat in &mut part.features {
        if let FeatureKind::ImportedStep { path: src_path } = &mut feat.kind {
            embed_step_file(
                src_path,
                format!("import_{}.step", feat.id),
                used_import_names,
                inventory,
                entries,
            )?;
        }
    }
    Ok(())
}

fn embed_assembly_steps(
    asm: &mut AssemblyDocument,
    used_import_names: &mut BTreeMap<String, usize>,
    inventory: &mut BTreeMap<String, String>,
    entries: &mut Vec<(String, Vec<u8>)>,
    depth: usize,
) -> Result<(), CoreError> {
    if depth > MAX_SUBASSEMBLY_DEPTH {
        return Err(CoreError::InvalidDocument(format!(
            "Unterbaugruppen-Verschachtelungstiefe ueberschreitet Limit ({MAX_SUBASSEMBLY_DEPTH})"
        )));
    }
    for comp in &mut asm.components {
        match &mut comp.source {
            ComponentSource::StepFile { path: src_path } => {
                embed_step_file(
                    src_path,
                    format!("asm_comp_{}.step", comp.id),
                    used_import_names,
                    inventory,
                    entries,
                )?;
            }
            ComponentSource::EmbeddedPart(part) => {
                embed_part_steps(part, used_import_names, inventory, entries)?;
            }
            ComponentSource::SubAssembly(sub) => {
                embed_assembly_steps(sub, used_import_names, inventory, entries, depth + 1)?;
            }
        }
    }
    Ok(())
}

fn is_forbidden_control_or_bidi_char(c: char) -> bool {
    matches!(
        c,
        '\u{0000}'..='\u{001F}'
            | '\u{007F}'..='\u{009F}'
            | '\u{00AD}'
            | '\u{061C}'
            | '\u{180E}'
            | '\u{200B}'..='\u{200F}'
            | '\u{2028}'..='\u{202E}'
            | '\u{2060}'..='\u{206F}'
            | '\u{FEFF}'
            | '\u{FFF9}'..='\u{FFFB}'
            | '\u{E0000}'..='\u{E007F}'
    )
}

fn is_windows_reserved_name(seg: &str) -> bool {
    let stem = seg.split('.').next().unwrap_or("").trim_end_matches(' ');
    if stem.is_empty() {
        return false;
    }
    let upper = stem.to_ascii_uppercase();
    if matches!(
        upper.as_str(),
        "CON"
            | "PRN"
            | "AUX"
            | "NUL"
            | "CONIN$"
            | "CONOUT$"
            | "COM1"
            | "COM2"
            | "COM3"
            | "COM4"
            | "COM5"
            | "COM6"
            | "COM7"
            | "COM8"
            | "COM9"
            | "LPT1"
            | "LPT2"
            | "LPT3"
            | "LPT4"
            | "LPT5"
            | "LPT6"
            | "LPT7"
            | "LPT8"
            | "LPT9"
    ) {
        return true;
    }
    // Windows NT also reserves COM/LPT followed by superscript 1/2/3 (¹, ², ³).
    if let Some(prefix) = stem.get(..3) {
        if (prefix.eq_ignore_ascii_case("COM") || prefix.eq_ignore_ascii_case("LPT"))
            && matches!(stem.get(3..), Some("\u{00B9}" | "\u{00B2}" | "\u{00B3}"))
        {
            return true;
        }
    }
    false
}

/// Returns `true` ONLY for Unicode scalar values inside the exact UCD-16-verified blocks over
/// which [`canonical_collision_key`] provides provably complete `NFD(CaseFold_CF(NFD(s)))` and
/// UAX #15 Canonical Combining Class (`CCC`) equivalence (0 diffs across all 34,157 scalars in
/// these blocks against Unicode 16.0.0 UCD).
///
/// Any scalar outside these verified blocks — including polytonic Greek Extended
/// (`U+1F00..=U+1FFF`), Hebrew/Arabic/Indic/Tibetan scripts, CJK Compatibility Ideographs
/// (`U+F900..=U+FAFF`, `U+2F800..=U+2FA1F`), combining marks outside `U+0300..=U+036F` /
/// `U+0483..=U+0487` / `U+3099..=U+309A` (e.g. `U+1AB0..=U+1AFF`, `U+1DC0..=U+1DFF`,
/// `U+FE20..=U+FE2F`), and compatibility presentation forms (`U+FB00..=U+FFEF`) — is rejected
/// fail-closed in `.hcproj` archive entry paths so cross-platform collision freedom is
/// mathematically complete over 100% of accepted archives without external UCD crates.
fn is_allowed_archive_unicode_char(c: char) -> bool {
    matches!(
        c,
        '\u{0020}'..='\u{007E}' // Basic Latin printable (Windows-unsafe chars filtered separately)
            | '\u{00A0}'..='\u{00FF}' // Latin-1 Supplement (U+00AD soft hyphen filtered separately)
            | '\u{0100}'..='\u{017F}' // Latin Extended-A
            | '\u{0180}'..='\u{024F}' // Latin Extended-B
            | '\u{0250}'..='\u{02AF}' // IPA Extensions (0 NFD/CCC/casefold specials in UCD 16.0)
            | '\u{02B0}'..='\u{02FF}' // Spacing Modifier Letters (0 NFD/CCC/casefold specials in UCD 16.0)
            | '\u{0300}'..='\u{036F}' // Combining Diacritical Marks (full NFD + CCC + post-CCC U+0345 fold)
            | '\u{0370}'..='\u{03FF}' // Greek and Coptic (full NFD + casefold)
            | '\u{0400}'..='\u{04FF}' // Cyrillic (full NFD + casefold + U+0483..=U+0487 CCC=230)
            | '\u{1100}'..='\u{11FF}' // Hangul Jamo (0 specials; algorithmic Hangul NFD target)
            | '\u{1E00}'..='\u{1EFF}' // Latin Extended Additional (full NFD + casefold)
            | '\u{2010}'..='\u{2027}' // Common Typography Punctuation (en/em-dash, quotes; 0 specials)
            | '\u{20A0}'..='\u{20CF}' // Currency Symbols (e.g. Euro; 0 specials)
            | '\u{2126}' // OHM SIGN -> U+03C9
            | '\u{212A}' // KELVIN SIGN -> 'k'
            | '\u{212B}' // ANGSTROM SIGN -> "a\u{030A}"
            | '\u{3040}'..='\u{30FF}' // Japanese Hiragana & Katakana (full voiced NFD + CCC=8)
            | '\u{4E00}'..='\u{9FFF}' // CJK Unified Ideographs (0 specials; excludes CJK Compat U+F900..)
            | '\u{AC00}'..='\u{D7A3}' // Hangul Syllables (algorithmic Unicode §3.12 NFD)
    )
}

fn validate_archive_segment(seg: &str) -> Result<(), String> {
    if seg.is_empty() {
        return Err("Leeres Pfadsegment im ZIP-Archiv abgelehnt".into());
    }
    if seg.len() > MAX_PATH_SEGMENT_BYTES {
        return Err(format!(
            "Pfadsegment ueberschreitet maximale Laenge ({} > {MAX_PATH_SEGMENT_BYTES} Bytes)",
            seg.len()
        ));
    }
    if seg == "." || seg == ".." || seg.contains("..") {
        return Err(format!("Path-Traversal-Segment '{seg}' abgelehnt"));
    }
    if seg.ends_with('.') || seg.ends_with(' ') {
        return Err(format!(
            "Nachgestellter Punkt oder Leerzeichen in Segment '{seg}' abgelehnt"
        ));
    }
    if is_windows_reserved_name(seg) {
        return Err(format!(
            "Reservierter Windows-Geraetename in Segment '{seg}' abgelehnt"
        ));
    }
    for c in seg.chars() {
        if is_forbidden_control_or_bidi_char(c)
            || matches!(c, '\\' | ':' | '<' | '>' | '"' | '|' | '?' | '*')
        {
            return Err(format!(
                "Unzulaessiges Zeichen U+{:04X} im Archiv-Pfadsegment abgelehnt",
                c as u32
            ));
        }
        if !is_allowed_archive_unicode_char(c) {
            return Err(format!(
                "Nicht verifiziertes Unicode-Zeichen U+{:04X} ausserhalb der unterstuetzten Archiv-Bloecke abgelehnt",
                c as u32
            ));
        }
    }
    Ok(())
}

fn validate_archive_entry_path(raw_name: &str, is_dir_entry: bool) -> Result<(), String> {
    if raw_name.is_empty() {
        return Err("Leerer ZIP-Eintragsname abgelehnt".into());
    }
    if raw_name.len() > MAX_ARCHIVE_PATH_BYTES {
        return Err(format!(
            "ZIP-Pfad ueberschreitet maximale Laenge ({} > {MAX_ARCHIVE_PATH_BYTES} Bytes)",
            raw_name.len()
        ));
    }
    if raw_name.starts_with('/') || raw_name.starts_with('\\') {
        return Err(format!("Absoluter ZIP-Pfad '{raw_name}' abgelehnt"));
    }
    if raw_name.contains('\\') || raw_name.contains('\0') || raw_name.contains(':') {
        return Err(format!(
            "Unsicherer Backslash/NUL/Laufwerk-Pfad im ZIP-Archiv abgelehnt: '{raw_name}'"
        ));
    }
    let normalized = if is_dir_entry {
        raw_name.strip_suffix('/').unwrap_or(raw_name)
    } else {
        if raw_name.ends_with('/') {
            return Err(format!(
                "Datei-Eintrag mit abschliessendem '/' abgelehnt: '{raw_name}'"
            ));
        }
        raw_name
    };
    if normalized.is_empty() {
        return Err(format!("Ungueltiger Wurzel-Pfad '{raw_name}' abgelehnt"));
    }
    if Path::new(normalized).is_absolute() {
        return Err(format!("Absoluter ZIP-Pfad '{raw_name}' abgelehnt"));
    }
    for seg in normalized.split('/') {
        validate_archive_segment(seg)?;
    }
    Ok(())
}

fn is_safe_import_filename(fname: &str) -> bool {
    !fname.is_empty() && !fname.contains('/') && validate_archive_entry_path(fname, false).is_ok()
}

/// Sorted lookup table of canonical NFD and case-fold expansions applied AFTER `char::to_lowercase()`.
///
/// # Covered Unicode Blocks (exact)
/// - **Latin-1 Supplement** (`U+0080..=U+00FF`, including `µ` `U+00B5` and `ß` `U+00DF`)
/// - **Latin Extended-A** (`U+0100..=U+017F`, including `ŉ` `U+0149` and `ſ` `U+017F`)
/// - **Latin Extended-B** (`U+0180..=U+024F`)
/// - **Latin Extended Additional** (`U+1E00..=U+1EFF`)
/// - **Combining Diacritical Marks** canonical NFD decompositions (`U+0340`, `U+0341`, `U+0343`, `U+0344`)
/// - **Greek and Coptic** (`U+0370..=U+03FF`; `U+0345` COMBINING GREEK YPOGEGRAMMENI is folded to `U+03B9`
///   *after* UAX #15 canonical combining class ordering so CCC=240 sorting stays exact)
/// - **Cyrillic** (`U+0400..=U+04FF`)
/// - **Japanese Hiragana & Katakana** (`U+3040..=U+30FF` dakuten/handakuten voiced/semi-voiced kana)
/// - Combined with `char::to_lowercase()`, Letterlike canonical/case equivalents (`U+2126` Ohm,
///   `U+212A` Kelvin, `U+212B` Angstrom), `U+1E9E` Capital Sharp S, and `U+0130` (`İ`) are also covered,
///   and [`push_hangul_or_canonical_nfd`] covers algorithmic Hangul syllables (`U+AC00..=U+D7A3`).
///
/// # Explicit Uncovered Boundaries (honest zero-dependency scope)
/// Rust `std` does not provide Unicode NFD/NFC/NFKD normalization, and `unicode-normalization` is not
/// in `Cargo.toml`/`Cargo.lock`. Accordingly, this table does **NOT** cover:
/// - Polytonic **Greek Extended** (`U+1F00..=U+1FFF`, ~229 precomposed entries)
/// - Non-European / rare scripts with canonical decompositions (Hebrew, Arabic, Devanagari and other
///   Indic scripts, Tibetan, Myanmar, Balinese, musical symbols)
/// - **CJK Compatibility Ideographs** (`U+F900..=U+FAFF`, `U+2F800..=U+2FA1F`) and negated
///   mathematical/arrow operators (`U+219A..=U+22AF`)
/// - Compatibility decompositions (NFKD/NFKC: typographic ligatures `U+FB00..=U+FB06`, fullwidth ASCII
///   `U+FF00..=U+FFEF`, superscripts/subscripts) — intentionally not folded (neither APFS nor NTFS
///   applies NFKD).
///
/// Full Unicode 15.1+ UCD NFD + `CaseFolding.txt` coverage across all scripts requires adding an
/// external UCD crate such as `unicode-normalization`.
///
/// **Invariant:** Entries MUST remain strictly sorted by key (`char`) for `binary_search_by_key`.
const CANONICAL_NFD_FOLD_TABLE: &[(char, &str)] = &[
    ('\u{00B5}', "\u{03BC}"),
    ('\u{00DF}', "ss"),
    ('\u{00E0}', "a\u{0300}"),
    ('\u{00E1}', "a\u{0301}"),
    ('\u{00E2}', "a\u{0302}"),
    ('\u{00E3}', "a\u{0303}"),
    ('\u{00E4}', "a\u{0308}"),
    ('\u{00E5}', "a\u{030A}"),
    ('\u{00E7}', "c\u{0327}"),
    ('\u{00E8}', "e\u{0300}"),
    ('\u{00E9}', "e\u{0301}"),
    ('\u{00EA}', "e\u{0302}"),
    ('\u{00EB}', "e\u{0308}"),
    ('\u{00EC}', "i\u{0300}"),
    ('\u{00ED}', "i\u{0301}"),
    ('\u{00EE}', "i\u{0302}"),
    ('\u{00EF}', "i\u{0308}"),
    ('\u{00F1}', "n\u{0303}"),
    ('\u{00F2}', "o\u{0300}"),
    ('\u{00F3}', "o\u{0301}"),
    ('\u{00F4}', "o\u{0302}"),
    ('\u{00F5}', "o\u{0303}"),
    ('\u{00F6}', "o\u{0308}"),
    ('\u{00F9}', "u\u{0300}"),
    ('\u{00FA}', "u\u{0301}"),
    ('\u{00FB}', "u\u{0302}"),
    ('\u{00FC}', "u\u{0308}"),
    ('\u{00FD}', "y\u{0301}"),
    ('\u{00FF}', "y\u{0308}"),
    ('\u{0101}', "a\u{0304}"),
    ('\u{0103}', "a\u{0306}"),
    ('\u{0105}', "a\u{0328}"),
    ('\u{0107}', "c\u{0301}"),
    ('\u{0109}', "c\u{0302}"),
    ('\u{010B}', "c\u{0307}"),
    ('\u{010D}', "c\u{030C}"),
    ('\u{010F}', "d\u{030C}"),
    ('\u{0113}', "e\u{0304}"),
    ('\u{0115}', "e\u{0306}"),
    ('\u{0117}', "e\u{0307}"),
    ('\u{0119}', "e\u{0328}"),
    ('\u{011B}', "e\u{030C}"),
    ('\u{011D}', "g\u{0302}"),
    ('\u{011F}', "g\u{0306}"),
    ('\u{0121}', "g\u{0307}"),
    ('\u{0123}', "g\u{0327}"),
    ('\u{0125}', "h\u{0302}"),
    ('\u{0129}', "i\u{0303}"),
    ('\u{012B}', "i\u{0304}"),
    ('\u{012D}', "i\u{0306}"),
    ('\u{012F}', "i\u{0328}"),
    ('\u{0135}', "j\u{0302}"),
    ('\u{0137}', "k\u{0327}"),
    ('\u{013A}', "l\u{0301}"),
    ('\u{013C}', "l\u{0327}"),
    ('\u{013E}', "l\u{030C}"),
    ('\u{0144}', "n\u{0301}"),
    ('\u{0146}', "n\u{0327}"),
    ('\u{0148}', "n\u{030C}"),
    ('\u{0149}', "\u{02BC}n"),
    ('\u{014D}', "o\u{0304}"),
    ('\u{014F}', "o\u{0306}"),
    ('\u{0151}', "o\u{030B}"),
    ('\u{0155}', "r\u{0301}"),
    ('\u{0157}', "r\u{0327}"),
    ('\u{0159}', "r\u{030C}"),
    ('\u{015B}', "s\u{0301}"),
    ('\u{015D}', "s\u{0302}"),
    ('\u{015F}', "s\u{0327}"),
    ('\u{0161}', "s\u{030C}"),
    ('\u{0163}', "t\u{0327}"),
    ('\u{0165}', "t\u{030C}"),
    ('\u{0169}', "u\u{0303}"),
    ('\u{016B}', "u\u{0304}"),
    ('\u{016D}', "u\u{0306}"),
    ('\u{016F}', "u\u{030A}"),
    ('\u{0171}', "u\u{030B}"),
    ('\u{0173}', "u\u{0328}"),
    ('\u{0175}', "w\u{0302}"),
    ('\u{0177}', "y\u{0302}"),
    ('\u{017A}', "z\u{0301}"),
    ('\u{017C}', "z\u{0307}"),
    ('\u{017E}', "z\u{030C}"),
    ('\u{017F}', "s"),
    ('\u{01A1}', "o\u{031B}"),
    ('\u{01B0}', "u\u{031B}"),
    ('\u{01CE}', "a\u{030C}"),
    ('\u{01D0}', "i\u{030C}"),
    ('\u{01D2}', "o\u{030C}"),
    ('\u{01D4}', "u\u{030C}"),
    ('\u{01D6}', "u\u{0308}\u{0304}"),
    ('\u{01D8}', "u\u{0308}\u{0301}"),
    ('\u{01DA}', "u\u{0308}\u{030C}"),
    ('\u{01DC}', "u\u{0308}\u{0300}"),
    ('\u{01DF}', "a\u{0308}\u{0304}"),
    ('\u{01E1}', "a\u{0307}\u{0304}"),
    ('\u{01E3}', "\u{00E6}\u{0304}"),
    ('\u{01E7}', "g\u{030C}"),
    ('\u{01E9}', "k\u{030C}"),
    ('\u{01EB}', "o\u{0328}"),
    ('\u{01ED}', "o\u{0328}\u{0304}"),
    ('\u{01EF}', "\u{0292}\u{030C}"),
    ('\u{01F0}', "j\u{030C}"),
    ('\u{01F5}', "g\u{0301}"),
    ('\u{01F9}', "n\u{0300}"),
    ('\u{01FB}', "a\u{030A}\u{0301}"),
    ('\u{01FD}', "\u{00E6}\u{0301}"),
    ('\u{01FF}', "\u{00F8}\u{0301}"),
    ('\u{0201}', "a\u{030F}"),
    ('\u{0203}', "a\u{0311}"),
    ('\u{0205}', "e\u{030F}"),
    ('\u{0207}', "e\u{0311}"),
    ('\u{0209}', "i\u{030F}"),
    ('\u{020B}', "i\u{0311}"),
    ('\u{020D}', "o\u{030F}"),
    ('\u{020F}', "o\u{0311}"),
    ('\u{0211}', "r\u{030F}"),
    ('\u{0213}', "r\u{0311}"),
    ('\u{0215}', "u\u{030F}"),
    ('\u{0217}', "u\u{0311}"),
    ('\u{0219}', "s\u{0326}"),
    ('\u{021B}', "t\u{0326}"),
    ('\u{021F}', "h\u{030C}"),
    ('\u{0227}', "a\u{0307}"),
    ('\u{0229}', "e\u{0327}"),
    ('\u{022B}', "o\u{0308}\u{0304}"),
    ('\u{022D}', "o\u{0303}\u{0304}"),
    ('\u{022F}', "o\u{0307}"),
    ('\u{0231}', "o\u{0307}\u{0304}"),
    ('\u{0233}', "y\u{0304}"),
    ('\u{0340}', "\u{0300}"),
    ('\u{0341}', "\u{0301}"),
    ('\u{0343}', "\u{0313}"),
    ('\u{0344}', "\u{0308}\u{0301}"),
    ('\u{0374}', "\u{02B9}"),
    ('\u{037E}', ";"),
    ('\u{0385}', "\u{00A8}\u{0301}"),
    ('\u{0387}', "\u{00B7}"),
    ('\u{0390}', "\u{03B9}\u{0308}\u{0301}"),
    ('\u{03AC}', "\u{03B1}\u{0301}"),
    ('\u{03AD}', "\u{03B5}\u{0301}"),
    ('\u{03AE}', "\u{03B7}\u{0301}"),
    ('\u{03AF}', "\u{03B9}\u{0301}"),
    ('\u{03B0}', "\u{03C5}\u{0308}\u{0301}"),
    ('\u{03C2}', "\u{03C3}"),
    ('\u{03CA}', "\u{03B9}\u{0308}"),
    ('\u{03CB}', "\u{03C5}\u{0308}"),
    ('\u{03CC}', "\u{03BF}\u{0301}"),
    ('\u{03CD}', "\u{03C5}\u{0301}"),
    ('\u{03CE}', "\u{03C9}\u{0301}"),
    ('\u{03D0}', "\u{03B2}"),
    ('\u{03D1}', "\u{03B8}"),
    ('\u{03D3}', "\u{03D2}\u{0301}"),
    ('\u{03D4}', "\u{03D2}\u{0308}"),
    ('\u{03D5}', "\u{03C6}"),
    ('\u{03D6}', "\u{03C0}"),
    ('\u{03F0}', "\u{03BA}"),
    ('\u{03F1}', "\u{03C1}"),
    ('\u{03F5}', "\u{03B5}"),
    ('\u{0439}', "\u{0438}\u{0306}"),
    ('\u{0450}', "\u{0435}\u{0300}"),
    ('\u{0451}', "\u{0435}\u{0308}"),
    ('\u{0453}', "\u{0433}\u{0301}"),
    ('\u{0457}', "\u{0456}\u{0308}"),
    ('\u{045C}', "\u{043A}\u{0301}"),
    ('\u{045D}', "\u{0438}\u{0300}"),
    ('\u{045E}', "\u{0443}\u{0306}"),
    ('\u{0477}', "\u{0475}\u{030F}"),
    ('\u{04C2}', "\u{0436}\u{0306}"),
    ('\u{04D1}', "\u{0430}\u{0306}"),
    ('\u{04D3}', "\u{0430}\u{0308}"),
    ('\u{04D7}', "\u{0435}\u{0306}"),
    ('\u{04DB}', "\u{04D9}\u{0308}"),
    ('\u{04DD}', "\u{0436}\u{0308}"),
    ('\u{04DF}', "\u{0437}\u{0308}"),
    ('\u{04E3}', "\u{0438}\u{0304}"),
    ('\u{04E5}', "\u{0438}\u{0308}"),
    ('\u{04E7}', "\u{043E}\u{0308}"),
    ('\u{04EB}', "\u{04E9}\u{0308}"),
    ('\u{04ED}', "\u{044D}\u{0308}"),
    ('\u{04EF}', "\u{0443}\u{0304}"),
    ('\u{04F1}', "\u{0443}\u{0308}"),
    ('\u{04F3}', "\u{0443}\u{030B}"),
    ('\u{04F5}', "\u{0447}\u{0308}"),
    ('\u{04F9}', "\u{044B}\u{0308}"),
    ('\u{1E01}', "a\u{0325}"),
    ('\u{1E03}', "b\u{0307}"),
    ('\u{1E05}', "b\u{0323}"),
    ('\u{1E07}', "b\u{0331}"),
    ('\u{1E09}', "c\u{0327}\u{0301}"),
    ('\u{1E0B}', "d\u{0307}"),
    ('\u{1E0D}', "d\u{0323}"),
    ('\u{1E0F}', "d\u{0331}"),
    ('\u{1E11}', "d\u{0327}"),
    ('\u{1E13}', "d\u{032D}"),
    ('\u{1E15}', "e\u{0304}\u{0300}"),
    ('\u{1E17}', "e\u{0304}\u{0301}"),
    ('\u{1E19}', "e\u{032D}"),
    ('\u{1E1B}', "e\u{0330}"),
    ('\u{1E1D}', "e\u{0327}\u{0306}"),
    ('\u{1E1F}', "f\u{0307}"),
    ('\u{1E21}', "g\u{0304}"),
    ('\u{1E23}', "h\u{0307}"),
    ('\u{1E25}', "h\u{0323}"),
    ('\u{1E27}', "h\u{0308}"),
    ('\u{1E29}', "h\u{0327}"),
    ('\u{1E2B}', "h\u{032E}"),
    ('\u{1E2D}', "i\u{0330}"),
    ('\u{1E2F}', "i\u{0308}\u{0301}"),
    ('\u{1E31}', "k\u{0301}"),
    ('\u{1E33}', "k\u{0323}"),
    ('\u{1E35}', "k\u{0331}"),
    ('\u{1E37}', "l\u{0323}"),
    ('\u{1E39}', "l\u{0323}\u{0304}"),
    ('\u{1E3B}', "l\u{0331}"),
    ('\u{1E3D}', "l\u{032D}"),
    ('\u{1E3F}', "m\u{0301}"),
    ('\u{1E41}', "m\u{0307}"),
    ('\u{1E43}', "m\u{0323}"),
    ('\u{1E45}', "n\u{0307}"),
    ('\u{1E47}', "n\u{0323}"),
    ('\u{1E49}', "n\u{0331}"),
    ('\u{1E4B}', "n\u{032D}"),
    ('\u{1E4D}', "o\u{0303}\u{0301}"),
    ('\u{1E4F}', "o\u{0303}\u{0308}"),
    ('\u{1E51}', "o\u{0304}\u{0300}"),
    ('\u{1E53}', "o\u{0304}\u{0301}"),
    ('\u{1E55}', "p\u{0301}"),
    ('\u{1E57}', "p\u{0307}"),
    ('\u{1E59}', "r\u{0307}"),
    ('\u{1E5B}', "r\u{0323}"),
    ('\u{1E5D}', "r\u{0323}\u{0304}"),
    ('\u{1E5F}', "r\u{0331}"),
    ('\u{1E61}', "s\u{0307}"),
    ('\u{1E63}', "s\u{0323}"),
    ('\u{1E65}', "s\u{0301}\u{0307}"),
    ('\u{1E67}', "s\u{030C}\u{0307}"),
    ('\u{1E69}', "s\u{0323}\u{0307}"),
    ('\u{1E6B}', "t\u{0307}"),
    ('\u{1E6D}', "t\u{0323}"),
    ('\u{1E6F}', "t\u{0331}"),
    ('\u{1E71}', "t\u{032D}"),
    ('\u{1E73}', "u\u{0324}"),
    ('\u{1E75}', "u\u{0330}"),
    ('\u{1E77}', "u\u{032D}"),
    ('\u{1E79}', "u\u{0303}\u{0301}"),
    ('\u{1E7B}', "u\u{0304}\u{0308}"),
    ('\u{1E7D}', "v\u{0303}"),
    ('\u{1E7F}', "v\u{0323}"),
    ('\u{1E81}', "w\u{0300}"),
    ('\u{1E83}', "w\u{0301}"),
    ('\u{1E85}', "w\u{0308}"),
    ('\u{1E87}', "w\u{0307}"),
    ('\u{1E89}', "w\u{0323}"),
    ('\u{1E8B}', "x\u{0307}"),
    ('\u{1E8D}', "x\u{0308}"),
    ('\u{1E8F}', "y\u{0307}"),
    ('\u{1E91}', "z\u{0302}"),
    ('\u{1E93}', "z\u{0323}"),
    ('\u{1E95}', "z\u{0331}"),
    ('\u{1E96}', "h\u{0331}"),
    ('\u{1E97}', "t\u{0308}"),
    ('\u{1E98}', "w\u{030A}"),
    ('\u{1E99}', "y\u{030A}"),
    ('\u{1E9A}', "a\u{02BE}"),
    ('\u{1E9B}', "s\u{0307}"),
    ('\u{1EA1}', "a\u{0323}"),
    ('\u{1EA3}', "a\u{0309}"),
    ('\u{1EA5}', "a\u{0302}\u{0301}"),
    ('\u{1EA7}', "a\u{0302}\u{0300}"),
    ('\u{1EA9}', "a\u{0302}\u{0309}"),
    ('\u{1EAB}', "a\u{0302}\u{0303}"),
    ('\u{1EAD}', "a\u{0323}\u{0302}"),
    ('\u{1EAF}', "a\u{0306}\u{0301}"),
    ('\u{1EB1}', "a\u{0306}\u{0300}"),
    ('\u{1EB3}', "a\u{0306}\u{0309}"),
    ('\u{1EB5}', "a\u{0306}\u{0303}"),
    ('\u{1EB7}', "a\u{0323}\u{0306}"),
    ('\u{1EB9}', "e\u{0323}"),
    ('\u{1EBB}', "e\u{0309}"),
    ('\u{1EBD}', "e\u{0303}"),
    ('\u{1EBF}', "e\u{0302}\u{0301}"),
    ('\u{1EC1}', "e\u{0302}\u{0300}"),
    ('\u{1EC3}', "e\u{0302}\u{0309}"),
    ('\u{1EC5}', "e\u{0302}\u{0303}"),
    ('\u{1EC7}', "e\u{0323}\u{0302}"),
    ('\u{1EC9}', "i\u{0309}"),
    ('\u{1ECB}', "i\u{0323}"),
    ('\u{1ECD}', "o\u{0323}"),
    ('\u{1ECF}', "o\u{0309}"),
    ('\u{1ED1}', "o\u{0302}\u{0301}"),
    ('\u{1ED3}', "o\u{0302}\u{0300}"),
    ('\u{1ED5}', "o\u{0302}\u{0309}"),
    ('\u{1ED7}', "o\u{0302}\u{0303}"),
    ('\u{1ED9}', "o\u{0323}\u{0302}"),
    ('\u{1EDB}', "o\u{031B}\u{0301}"),
    ('\u{1EDD}', "o\u{031B}\u{0300}"),
    ('\u{1EDF}', "o\u{031B}\u{0309}"),
    ('\u{1EE1}', "o\u{031B}\u{0303}"),
    ('\u{1EE3}', "o\u{031B}\u{0323}"),
    ('\u{1EE5}', "u\u{0323}"),
    ('\u{1EE7}', "u\u{0309}"),
    ('\u{1EE9}', "u\u{031B}\u{0301}"),
    ('\u{1EEB}', "u\u{031B}\u{0300}"),
    ('\u{1EED}', "u\u{031B}\u{0309}"),
    ('\u{1EEF}', "u\u{031B}\u{0303}"),
    ('\u{1EF1}', "u\u{031B}\u{0323}"),
    ('\u{1EF3}', "y\u{0300}"),
    ('\u{1EF5}', "y\u{0323}"),
    ('\u{1EF7}', "y\u{0309}"),
    ('\u{1EF9}', "y\u{0303}"),
    ('\u{304C}', "\u{304B}\u{3099}"),
    ('\u{304E}', "\u{304D}\u{3099}"),
    ('\u{3050}', "\u{304F}\u{3099}"),
    ('\u{3052}', "\u{3051}\u{3099}"),
    ('\u{3054}', "\u{3053}\u{3099}"),
    ('\u{3056}', "\u{3055}\u{3099}"),
    ('\u{3058}', "\u{3057}\u{3099}"),
    ('\u{305A}', "\u{3059}\u{3099}"),
    ('\u{305C}', "\u{305B}\u{3099}"),
    ('\u{305E}', "\u{305D}\u{3099}"),
    ('\u{3060}', "\u{305F}\u{3099}"),
    ('\u{3062}', "\u{3061}\u{3099}"),
    ('\u{3065}', "\u{3064}\u{3099}"),
    ('\u{3067}', "\u{3066}\u{3099}"),
    ('\u{3069}', "\u{3068}\u{3099}"),
    ('\u{3070}', "\u{306F}\u{3099}"),
    ('\u{3071}', "\u{306F}\u{309A}"),
    ('\u{3073}', "\u{3072}\u{3099}"),
    ('\u{3074}', "\u{3072}\u{309A}"),
    ('\u{3076}', "\u{3075}\u{3099}"),
    ('\u{3077}', "\u{3075}\u{309A}"),
    ('\u{3079}', "\u{3078}\u{3099}"),
    ('\u{307A}', "\u{3078}\u{309A}"),
    ('\u{307C}', "\u{307B}\u{3099}"),
    ('\u{307D}', "\u{307B}\u{309A}"),
    ('\u{3094}', "\u{3046}\u{3099}"),
    ('\u{309E}', "\u{309D}\u{3099}"),
    ('\u{30AC}', "\u{30AB}\u{3099}"),
    ('\u{30AE}', "\u{30AD}\u{3099}"),
    ('\u{30B0}', "\u{30AF}\u{3099}"),
    ('\u{30B2}', "\u{30B1}\u{3099}"),
    ('\u{30B4}', "\u{30B3}\u{3099}"),
    ('\u{30B6}', "\u{30B5}\u{3099}"),
    ('\u{30B8}', "\u{30B7}\u{3099}"),
    ('\u{30BA}', "\u{30B9}\u{3099}"),
    ('\u{30BC}', "\u{30BB}\u{3099}"),
    ('\u{30BE}', "\u{30BD}\u{3099}"),
    ('\u{30C0}', "\u{30BF}\u{3099}"),
    ('\u{30C2}', "\u{30C1}\u{3099}"),
    ('\u{30C5}', "\u{30C4}\u{3099}"),
    ('\u{30C7}', "\u{30C6}\u{3099}"),
    ('\u{30C9}', "\u{30C8}\u{3099}"),
    ('\u{30D0}', "\u{30CF}\u{3099}"),
    ('\u{30D1}', "\u{30CF}\u{309A}"),
    ('\u{30D3}', "\u{30D2}\u{3099}"),
    ('\u{30D4}', "\u{30D2}\u{309A}"),
    ('\u{30D6}', "\u{30D5}\u{3099}"),
    ('\u{30D7}', "\u{30D5}\u{309A}"),
    ('\u{30D9}', "\u{30D8}\u{3099}"),
    ('\u{30DA}', "\u{30D8}\u{309A}"),
    ('\u{30DC}', "\u{30DB}\u{3099}"),
    ('\u{30DD}', "\u{30DB}\u{309A}"),
    ('\u{30F4}', "\u{30A6}\u{3099}"),
    ('\u{30F7}', "\u{30EF}\u{3099}"),
    ('\u{30F8}', "\u{30F0}\u{3099}"),
    ('\u{30F9}', "\u{30F1}\u{3099}"),
    ('\u{30FA}', "\u{30F2}\u{3099}"),
    ('\u{30FE}', "\u{30FD}\u{3099}"),
];

/// Returns the UAX #15 Canonical Combining Class (CCC) for ALL combining marks within the
/// accepted `.hcproj` archive Unicode domain ([`is_allowed_archive_unicode_char`]):
/// - **Combining Diacritical Marks** (`U+0300..=U+036F`, including `U+0345` = 240)
/// - **Cyrillic Combining Marks** (`U+0483..=U+0487` = 230)
/// - **Kana Voicing Marks** (`U+3099` dakuten, `U+309A` handakuten = 8)
///
/// Combining marks outside these verified blocks (e.g., Hebrew/Arabic/Indic combining marks,
/// `U+1AB0..=U+1AFF`, `U+1DC0..=U+1DFF`, `U+FE20..=U+FE2F`) are rejected fail-closed by
/// [`validate_archive_segment`] before collision checking, making CCC ordering 100% exact across
/// every accepted `.hcproj` entry path.
fn canonical_combining_class(c: char) -> u8 {
    match c {
        '\u{0334}'..='\u{0338}' => 1,
        '\u{3099}' | '\u{309A}' => 8,
        '\u{0321}' | '\u{0322}' | '\u{0327}' | '\u{0328}' => 202,
        '\u{031B}' => 216,
        '\u{0316}'..='\u{0319}'
        | '\u{031C}'..='\u{0320}'
        | '\u{0323}'..='\u{0326}'
        | '\u{0329}'..='\u{0333}'
        | '\u{0339}'..='\u{033C}'
        | '\u{0347}'..='\u{0349}'
        | '\u{034D}'
        | '\u{034E}'
        | '\u{0353}'..='\u{0356}'
        | '\u{0359}'
        | '\u{035A}' => 220,
        '\u{0300}'..='\u{0314}'
        | '\u{033D}'..='\u{0344}'
        | '\u{0346}'
        | '\u{034A}'..='\u{034C}'
        | '\u{0350}'..='\u{0352}'
        | '\u{0357}'
        | '\u{035B}'
        | '\u{0363}'..='\u{036F}'
        | '\u{0483}'..='\u{0487}' => 230,
        '\u{0315}' | '\u{031A}' | '\u{0358}' => 232,
        '\u{035C}' | '\u{035F}' | '\u{0362}' => 233,
        '\u{035D}' | '\u{035E}' | '\u{0360}' | '\u{0361}' => 234,
        '\u{0345}' => 240,
        _ => 0,
    }
}

/// Expands a single lowercased scalar value via algorithmic Hangul syllable NFD (`U+AC00..=U+D7A3`,
/// Unicode Standard §3.12) or [`CANONICAL_NFD_FOLD_TABLE`] lookup.
///
/// Code points outside Hangul syllables and [`CANONICAL_NFD_FOLD_TABLE`] are emitted verbatim.
fn push_hangul_or_canonical_nfd(ch: char, out: &mut Vec<char>) {
    let cp = ch as u32;
    // Standard Unicode algorithmic Hangul syllable NFD decomposition (U+AC00..=U+D7A3).
    if (0xAC00..=0xD7A3).contains(&cp) {
        let s_idx = cp - 0xAC00;
        let l = 0x1100 + s_idx / 588;
        let v = 0x1161 + (s_idx % 588) / 28;
        let t = s_idx % 28;
        if let Some(lc) = char::from_u32(l) {
            out.push(lc);
        }
        if let Some(vc) = char::from_u32(v) {
            out.push(vc);
        }
        if t > 0 {
            if let Some(tc) = char::from_u32(0x11A7 + t) {
                out.push(tc);
            }
        }
        return;
    }
    if let Ok(idx) = CANONICAL_NFD_FOLD_TABLE.binary_search_by_key(&ch, |&(k, _)| k) {
        out.extend(CANONICAL_NFD_FOLD_TABLE[idx].1.chars());
    } else {
        out.push(ch);
    }
}

/// Computes a provably complete cross-platform archive-path collision detection key over the
/// accepted `.hcproj` character domain ([`is_allowed_archive_unicode_char`]):
/// 1. Rust `std` per-scalar Unicode lowercase mapping (`char::to_lowercase()`),
/// 2. Canonical NFD + case-fold expansion for [`CANONICAL_NFD_FOLD_TABLE`]
///    (Latin-1, Latin Extended-A/B/Additional, `U+0340`/`U+0341`/`U+0343`/`U+0344`, Greek & Coptic,
///    Cyrillic, Japanese Hiragana/Katakana) plus algorithmic Hangul syllable NFD (`U+AC00..=U+D7A3`),
/// 3. UAX #15 Canonical Ordering (stable sort of contiguous combining-mark runs by CCC) over
///    `U+0300..=U+036F`, `U+0483..=U+0487`, and `U+3099..=U+309A`,
/// 4. Post-ordering Unicode case fold of `U+0345` (COMBINING GREEK YPOGEGRAMMENI, CCC=240) to
///    `U+03B9` (`ι`) so combining-mark order invariance is preserved before folding to a starter.
///
/// # Provable Domain Completeness & Explicit Rejected Boundaries
/// Because [`validate_archive_segment`] enforces [`is_allowed_archive_unicode_char`] on every
/// `.hcproj` archive path segment BEFORE collision checking, every accepted scalar falls inside
/// the UCD-16-verified 34,157-scalar domain where this function matches full
/// `NFD(CaseFold_CF(NFD(s)))` and exact CCC with zero gaps. Scripts and combining blocks outside
/// that verified domain (polytonic Greek Extended `U+1F00..=U+1FFF`, Hebrew/Arabic/Indic/Tibetan,
/// CJK Compatibility Ideographs `U+F900..=U+FAFF`, non-verified combining marks `U+1AB0..`,
/// `U+1DC0..`, `U+FE20..`, and NFKD compatibility presentation forms `U+FB00..=U+FFEF`) are
/// rejected fail-closed rather than silently bypassing canonical collision protection. Supporting
/// those additional scripts safely would require adding `unicode-normalization` + full UCD
/// `CaseFolding.txt`.
fn canonical_collision_key(path: &str) -> String {
    let mut chars: Vec<char> = Vec::with_capacity(path.len());
    for c in path.chars() {
        for lc in c.to_lowercase() {
            push_hangul_or_canonical_nfd(lc, &mut chars);
        }
    }
    // UAX #15 Canonical Ordering Algorithm: stably sort contiguous combining mark runs by CCC.
    let mut i = 0;
    while i < chars.len() {
        if canonical_combining_class(chars[i]) == 0 {
            i += 1;
            continue;
        }
        let start = i;
        while i < chars.len() && canonical_combining_class(chars[i]) > 0 {
            i += 1;
        }
        chars[start..i].sort_by_key(|&ch| canonical_combining_class(ch));
    }
    // Fold U+0345 (CCC=240) -> U+03B9 AFTER canonical ordering so sequences like
    // `α + U+0345 + U+0301` and `α + U+0301 + U+0345` reorder identically first.
    for ch in &mut chars {
        if *ch == '\u{0345}' {
            *ch = '\u{03B9}';
        }
    }
    chars.into_iter().collect()
}

fn remap_step_path(
    step_path: &mut PathBuf,
    extract_dir: &Path,
    inventory: &BTreeMap<String, String>,
) -> Result<(), CoreError> {
    let raw = step_path.to_string_lossy();
    if step_path.is_absolute() || raw.contains('\\') || raw.contains('\0') {
        return Err(CoreError::InvalidDocument(format!(
            "Unsicherer STEP-Pfad im .hcproj Paket abgelehnt: '{}'",
            step_path.display()
        )));
    }
    let Some(fname) = raw.strip_prefix("imports/") else {
        return Err(CoreError::InvalidDocument(format!(
            "Externer STEP-Pfad ausserhalb von imports/ im .hcproj Paket abgelehnt: '{}'",
            step_path.display()
        )));
    };
    if !is_safe_import_filename(fname) {
        return Err(CoreError::InvalidDocument(format!(
            "Path-Traversal im STEP-Pfad abgelehnt: '{}'",
            step_path.display()
        )));
    }
    let canonical_key = format!("imports/{fname}");
    if !inventory.contains_key(&canonical_key) {
        return Err(CoreError::InvalidDocument(format!(
            "Referenzierter STEP-Import '{canonical_key}' fehlt im SHA-256-Inventar"
        )));
    }
    *step_path = extract_dir.join("imports").join(fname);
    Ok(())
}

fn remap_part_steps(
    part: &mut PartDocument,
    extract_dir: &Path,
    inventory: &BTreeMap<String, String>,
) -> Result<(), CoreError> {
    for feat in &mut part.features {
        if let FeatureKind::ImportedStep { path: step_path } = &mut feat.kind {
            remap_step_path(step_path, extract_dir, inventory)?;
        }
    }
    Ok(())
}

fn remap_assembly_steps(
    asm: &mut AssemblyDocument,
    extract_dir: &Path,
    inventory: &BTreeMap<String, String>,
    depth: usize,
) -> Result<(), CoreError> {
    if depth > MAX_SUBASSEMBLY_DEPTH {
        return Err(CoreError::InvalidDocument(format!(
            "Unterbaugruppen-Verschachtelungstiefe ueberschreitet Limit ({MAX_SUBASSEMBLY_DEPTH})"
        )));
    }
    for comp in &mut asm.components {
        match &mut comp.source {
            ComponentSource::StepFile { path: step_path } => {
                remap_step_path(step_path, extract_dir, inventory)?;
            }
            ComponentSource::EmbeddedPart(part) => {
                remap_part_steps(part, extract_dir, inventory)?;
            }
            ComponentSource::SubAssembly(sub) => {
                remap_assembly_steps(sub, extract_dir, inventory, depth + 1)?;
            }
        }
    }
    Ok(())
}

/// Standard IEEE 802.3 CRC-32 for PKWARE ZIP archive compatibility.
fn crc32_ieee(data: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for &b in data {
        crc ^= b as u32;
        for _ in 0..8 {
            if (crc & 1) != 0 {
                crc = (crc >> 1) ^ 0xEDB8_8320;
            } else {
                crc >>= 1;
            }
        }
    }
    !crc
}

/// Writes a standard PKWARE ZIP archive compressing compressible entries via DEFLATE (method 8)
/// and storing incompressible/tiny entries via STORE (method 0), while enforcing `MAX_ENTRY_BYTES`
/// and `MAX_TOTAL_UNCOMPRESSED_BYTES`.
fn write_zip_deflate(entries: &[(String, Vec<u8>)]) -> Result<Vec<u8>, CoreError> {
    let count = u16::try_from(entries.len()).map_err(|_| {
        CoreError::InvalidDocument("Zu viele Eintraege fuer Standard-ZIP (max 65535)".into())
    })?;
    let mut total_uncompressed: usize = 0;
    let mut out = Vec::new();
    let mut central = Vec::new();

    for (name, data) in entries {
        if data.len() > MAX_ENTRY_BYTES {
            return Err(CoreError::InvalidDocument(format!(
                ".hcproj Eintrag '{name}' ueberschreitet maximale Groesse ({} > {MAX_ENTRY_BYTES} Bytes)",
                data.len()
            )));
        }
        total_uncompressed = total_uncompressed
            .checked_add(data.len())
            .filter(|&tot| tot <= MAX_TOTAL_UNCOMPRESSED_BYTES)
            .ok_or_else(|| {
                CoreError::InvalidDocument(format!(
                    ".hcproj Gesamtdatenmenge ueberschreitet Limit ({MAX_TOTAL_UNCOMPRESSED_BYTES} Bytes)"
                ))
            })?;

        let name_b = name.as_bytes();
        let name_len = u16::try_from(name_b.len())
            .map_err(|_| CoreError::InvalidDocument(format!("ZIP-Dateiname zu lang: '{name}'")))?;
        let uncomp_size = u32::try_from(data.len()).map_err(|_| {
            CoreError::InvalidDocument(format!("ZIP-Eintrag '{name}' ueberschreitet 4 GiB"))
        })?;
        let local_offset = u32::try_from(out.len())
            .map_err(|_| CoreError::InvalidDocument("ZIP-Archiv ueberschreitet 4 GiB".into()))?;
        let crc = crc32_ieee(data);

        let deflated_opt = if data.len() >= 128 {
            let mut enc = DeflateEncoder::new(Vec::new(), Compression::default());
            if enc.write_all(data).is_ok() {
                enc.finish().ok().filter(|comp| comp.len() < data.len())
            } else {
                None
            }
        } else {
            None
        };
        let (method, payload): (u16, &[u8]) = match &deflated_opt {
            Some(comp) => (8u16, comp.as_slice()),
            None => (0u16, data.as_slice()),
        };
        let comp_size = u32::try_from(payload.len()).map_err(|_| {
            CoreError::InvalidDocument(format!("ZIP-Eintrag '{name}' ueberschreitet 4 GiB"))
        })?;

        // Local file header (PK\x03\x04)
        out.extend_from_slice(&0x0403_4B50u32.to_le_bytes());
        out.extend_from_slice(&20u16.to_le_bytes()); // version needed (2.0 supports DEFLATE)
        out.extend_from_slice(&0x0800u16.to_le_bytes()); // UTF-8 filename flag
        out.extend_from_slice(&method.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes()); // mod time
        out.extend_from_slice(&0x5421u16.to_le_bytes()); // mod date
        out.extend_from_slice(&crc.to_le_bytes());
        out.extend_from_slice(&comp_size.to_le_bytes());
        out.extend_from_slice(&uncomp_size.to_le_bytes());
        out.extend_from_slice(&name_len.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes()); // extra len
        out.extend_from_slice(name_b);
        out.extend_from_slice(payload);

        // Central directory header (PK\x01\x02)
        central.extend_from_slice(&0x0201_4B50u32.to_le_bytes());
        central.extend_from_slice(&20u16.to_le_bytes());
        central.extend_from_slice(&20u16.to_le_bytes());
        central.extend_from_slice(&0x0800u16.to_le_bytes());
        central.extend_from_slice(&method.to_le_bytes());
        central.extend_from_slice(&0u16.to_le_bytes());
        central.extend_from_slice(&0x5421u16.to_le_bytes());
        central.extend_from_slice(&crc.to_le_bytes());
        central.extend_from_slice(&comp_size.to_le_bytes());
        central.extend_from_slice(&uncomp_size.to_le_bytes());
        central.extend_from_slice(&name_len.to_le_bytes());
        central.extend_from_slice(&0u16.to_le_bytes());
        central.extend_from_slice(&0u16.to_le_bytes());
        central.extend_from_slice(&0u16.to_le_bytes());
        central.extend_from_slice(&0u16.to_le_bytes());
        central.extend_from_slice(&0u32.to_le_bytes());
        central.extend_from_slice(&local_offset.to_le_bytes());
        central.extend_from_slice(name_b);
    }

    let cd_offset = u32::try_from(out.len()).map_err(|_| {
        CoreError::InvalidDocument("ZIP Central-Directory Offset ueberschreitet 4 GiB".into())
    })?;
    let cd_size = u32::try_from(central.len()).map_err(|_| {
        CoreError::InvalidDocument("ZIP Central-Directory Groesse ueberschreitet 4 GiB".into())
    })?;
    out.extend_from_slice(&central);

    out.extend_from_slice(&0x0605_4B50u32.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&count.to_le_bytes());
    out.extend_from_slice(&count.to_le_bytes());
    out.extend_from_slice(&cd_size.to_le_bytes());
    out.extend_from_slice(&cd_offset.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    Ok(out)
}

/// Writes a valid standard PKWARE ZIP (STORE, version 2.0) archive readable by OS tools & ZIP libraries.
#[cfg_attr(not(test), allow(dead_code))]
fn write_zip_store(entries: &[(String, Vec<u8>)]) -> Result<Vec<u8>, CoreError> {
    let count = u16::try_from(entries.len()).map_err(|_| {
        CoreError::InvalidDocument("Zu viele Eintraege fuer Standard-ZIP (max 65535)".into())
    })?;
    let mut out = Vec::new();
    let mut central = Vec::new();

    for (name, data) in entries {
        let name_b = name.as_bytes();
        let name_len = u16::try_from(name_b.len())
            .map_err(|_| CoreError::InvalidDocument(format!("ZIP-Dateiname zu lang: '{name}'")))?;
        let size = u32::try_from(data.len()).map_err(|_| {
            CoreError::InvalidDocument(format!("ZIP-Eintrag '{name}' ueberschreitet 4 GiB"))
        })?;
        let local_offset = u32::try_from(out.len())
            .map_err(|_| CoreError::InvalidDocument("ZIP-Archiv ueberschreitet 4 GiB".into()))?;
        let crc = crc32_ieee(data);

        // Local file header (PK\x03\x04)
        out.extend_from_slice(&0x0403_4B50u32.to_le_bytes());
        out.extend_from_slice(&20u16.to_le_bytes()); // version needed
        out.extend_from_slice(&0x0800u16.to_le_bytes()); // UTF-8 filename flag
        out.extend_from_slice(&0u16.to_le_bytes()); // method: STORE
        out.extend_from_slice(&0u16.to_le_bytes()); // mod time
        out.extend_from_slice(&0x5421u16.to_le_bytes()); // mod date
        out.extend_from_slice(&crc.to_le_bytes());
        out.extend_from_slice(&size.to_le_bytes());
        out.extend_from_slice(&size.to_le_bytes());
        out.extend_from_slice(&name_len.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes()); // extra len
        out.extend_from_slice(name_b);
        out.extend_from_slice(data);

        // Central directory header (PK\x01\x02)
        central.extend_from_slice(&0x0201_4B50u32.to_le_bytes());
        central.extend_from_slice(&20u16.to_le_bytes()); // version made by
        central.extend_from_slice(&20u16.to_le_bytes()); // version needed
        central.extend_from_slice(&0x0800u16.to_le_bytes()); // UTF-8 flag
        central.extend_from_slice(&0u16.to_le_bytes()); // method: STORE
        central.extend_from_slice(&0u16.to_le_bytes());
        central.extend_from_slice(&0x5421u16.to_le_bytes());
        central.extend_from_slice(&crc.to_le_bytes());
        central.extend_from_slice(&size.to_le_bytes());
        central.extend_from_slice(&size.to_le_bytes());
        central.extend_from_slice(&name_len.to_le_bytes());
        central.extend_from_slice(&0u16.to_le_bytes()); // extra len
        central.extend_from_slice(&0u16.to_le_bytes()); // comment len
        central.extend_from_slice(&0u16.to_le_bytes()); // disk start
        central.extend_from_slice(&0u16.to_le_bytes()); // internal attrs
        central.extend_from_slice(&0u32.to_le_bytes()); // external attrs
        central.extend_from_slice(&local_offset.to_le_bytes());
        central.extend_from_slice(name_b);
    }

    let cd_offset = u32::try_from(out.len()).map_err(|_| {
        CoreError::InvalidDocument("ZIP Central-Directory Offset ueberschreitet 4 GiB".into())
    })?;
    let cd_size = u32::try_from(central.len()).map_err(|_| {
        CoreError::InvalidDocument("ZIP Central-Directory Groesse ueberschreitet 4 GiB".into())
    })?;
    out.extend_from_slice(&central);

    // End of central directory record (PK\x05\x06)
    out.extend_from_slice(&0x0605_4B50u32.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&count.to_le_bytes());
    out.extend_from_slice(&count.to_le_bytes());
    out.extend_from_slice(&cd_size.to_le_bytes());
    out.extend_from_slice(&cd_offset.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    Ok(out)
}

fn read_u16_le(b: &[u8], off: usize) -> Result<u16, String> {
    let end = off
        .checked_add(2)
        .ok_or_else(|| "Offset-Ueberlauf im ZIP-Header".to_string())?;
    let slice = b
        .get(off..end)
        .ok_or_else(|| "Unerwartetes Dateiende im ZIP-Header".to_string())?;
    Ok(u16::from_le_bytes([slice[0], slice[1]]))
}

fn read_u32_le(b: &[u8], off: usize) -> Result<u32, String> {
    let end = off
        .checked_add(4)
        .ok_or_else(|| "Offset-Ueberlauf im ZIP-Header".to_string())?;
    let slice = b
        .get(off..end)
        .ok_or_else(|| "Unerwartetes Dateiende im ZIP-Header".to_string())?;
    Ok(u32::from_le_bytes([slice[0], slice[1], slice[2], slice[3]]))
}

fn find_valid_eocd(raw: &[u8]) -> Option<usize> {
    if raw.len() < 22 {
        return None;
    }
    let search_start = raw.len().saturating_sub(65_557);
    for i in (search_start..=raw.len() - 22).rev() {
        if read_u32_le(raw, i).ok() == Some(0x0605_4B50) {
            if let Ok(comment_len) = read_u16_le(raw, i + 20) {
                if i.checked_add(22)
                    .and_then(|v| v.checked_add(comment_len as usize))
                    == Some(raw.len())
                {
                    return Some(i);
                }
            }
        }
    }
    None
}

fn validate_zip_entry_attributes(
    name: &str,
    is_dir_entry: bool,
    version_made_by: u16,
    external_attr: u32,
) -> Result<(), String> {
    const S_IFMT: u16 = 0o17_0000;
    const S_IFIFO: u16 = 0o01_0000;
    const S_IFCHR: u16 = 0o02_0000;
    const S_IFDIR: u16 = 0o04_0000;
    const S_IFBLK: u16 = 0o06_0000;
    const S_IFREG: u16 = 0o10_0000;
    const S_IFLNK: u16 = 0o12_0000;
    const S_IFSOCK: u16 = 0o14_0000;
    const WIN_FILE_ATTR_REPARSE_POINT: u32 = 0x0400;

    let host_os = (version_made_by >> 8) as u8;
    let unix_mode = (external_attr >> 16) as u16;
    let unix_ftype = unix_mode & S_IFMT;

    // Always reject Unix symlink mode regardless of declared host OS.
    if unix_ftype == S_IFLNK {
        return Err(format!("ZIP-Symlink-Eintrag (S_IFLNK) abgelehnt: '{name}'"));
    }

    // Host OS 3 = Unix, 19 = macOS/Darwin: enforce full POSIX file-type validation.
    if host_os == 3 || host_os == 19 {
        match unix_ftype {
            0 => {}
            S_IFREG => {
                if is_dir_entry {
                    return Err(format!(
                        "Widerspruechlicher ZIP-Eintrag (S_IFREG mit abschliessendem '/'): '{name}'"
                    ));
                }
            }
            S_IFDIR => {
                if !is_dir_entry {
                    return Err(format!(
                        "Widerspruechlicher ZIP-Verzeichniseintrag (S_IFDIR ohne '/'): '{name}'"
                    ));
                }
            }
            S_IFIFO | S_IFCHR | S_IFBLK | S_IFSOCK => {
                return Err(format!(
                    "ZIP-Spezialdatei-Eintrag (Unix-Modus 0o{unix_mode:o}) abgelehnt: '{name}'"
                ));
            }
            _ => {
                return Err(format!(
                    "Unbekannter Unix-Dateityp (0o{unix_mode:o}) im ZIP-Archiv abgelehnt: '{name}'"
                ));
            }
        }
    } else {
        // Reject Unix special file modes smuggled under non-Unix host OS headers.
        if matches!(unix_ftype, S_IFIFO | S_IFCHR | S_IFBLK | S_IFSOCK) {
            return Err(format!(
                "ZIP-Spezialdatei-Eintrag (Modus 0o{unix_mode:o}) abgelehnt: '{name}'"
            ));
        }
        // Host OS 0 (FAT/DOS), 10 (NTFS), 11 (NTFS/VFAT), 14 (VFAT): reject NTFS reparse points.
        if matches!(host_os, 0 | 10 | 11 | 14) && (external_attr & WIN_FILE_ATTR_REPARSE_POINT) != 0
        {
            return Err(format!(
                "Windows-Reparse-Point/Symlink-Eintrag im ZIP-Archiv abgelehnt: '{name}'"
            ));
        }
    }
    Ok(())
}

/// Reads a PKWARE ZIP archive supporting both STORE (method 0) and DEFLATE (method 8),
/// enforcing strict ZIP-bomb total/per-entry uncompressed byte limits, entry-count caps,
/// POSIX/Windows special-file & symlink rejection, Windows/POSIX path safety, cross-platform
/// case-folding & Unicode canonical collision detection, header consistency, and CRC-32 checks.
fn read_zip_archive(raw: &[u8]) -> Result<BTreeMap<String, Vec<u8>>, String> {
    read_zip_archive_with_limits(raw, MAX_ENTRY_BYTES, MAX_TOTAL_UNCOMPRESSED_BYTES)
}

fn read_zip_archive_with_limits(
    raw: &[u8],
    max_entry_bytes: usize,
    max_total_bytes: usize,
) -> Result<BTreeMap<String, Vec<u8>>, String> {
    if raw.len() < 22 {
        return Err("Datei ist zu kurz fuer ein .hcproj ZIP-Archiv".into());
    }
    let eocd = find_valid_eocd(raw)
        .ok_or_else(|| "Kein gueltiger ZIP EOCD-Header in .hcproj gefunden".to_string())?;
    let disk_num = read_u16_le(raw, eocd + 4)?;
    let cd_disk = read_u16_le(raw, eocd + 6)?;
    let entries_on_disk = read_u16_le(raw, eocd + 8)?;
    let total_entries_u16 = read_u16_le(raw, eocd + 10)?;
    if disk_num != 0 || cd_disk != 0 || entries_on_disk != total_entries_u16 {
        return Err("Multi-Disk oder inkonsistenter ZIP EOCD-Header abgelehnt".into());
    }
    if total_entries_u16 == u16::MAX {
        return Err("Nicht unterstuetztes ZIP64-Format (Eintragszahl-Sentinel)".into());
    }
    let total_entries = total_entries_u16 as usize;
    if total_entries > MAX_ZIP_ENTRIES {
        return Err(format!(
            "Zu viele ZIP-Eintraege ({total_entries} > {MAX_ZIP_ENTRIES})"
        ));
    }
    let cd_size_u32 = read_u32_le(raw, eocd + 12)?;
    let cd_offset_u32 = read_u32_le(raw, eocd + 16)?;
    if cd_size_u32 == u32::MAX || cd_offset_u32 == u32::MAX {
        return Err("Nicht unterstuetztes ZIP64-Format (Central-Directory-Sentinel)".into());
    }
    let cd_size = cd_size_u32 as usize;
    let cd_offset = cd_offset_u32 as usize;
    let cd_end = cd_offset
        .checked_add(cd_size)
        .ok_or_else(|| "Central-Directory Offset-Ueberlauf".to_string())?;
    if cd_end > eocd {
        return Err("Central Directory ueberlappt oder ueberschreitet EOCD".into());
    }

    let mut out = BTreeMap::new();
    let mut seen_canonical_files: BTreeMap<String, String> = BTreeMap::new();
    let mut seen_canonical_dirs: BTreeMap<String, String> = BTreeMap::new();
    let mut seen_parent_dirs: BTreeMap<String, String> = BTreeMap::new();
    let mut total_uncompressed: usize = 0;
    let mut pos = cd_offset;

    for _ in 0..total_entries {
        if pos.checked_add(46).is_none_or(|hdr_end| hdr_end > cd_end) {
            return Err("Unerwartetes Ende des Central Directory".into());
        }
        if read_u32_le(raw, pos)? != 0x0201_4B50 {
            return Err("Ungueltige Central-Directory-Signatur".into());
        }
        let version_made_by = read_u16_le(raw, pos + 4)?;
        let gp_flags = read_u16_le(raw, pos + 8)?;
        if (gp_flags & 0x0001) != 0 {
            return Err("Verschluesselte ZIP-Eintraege werden nicht unterstuetzt".into());
        }
        let method = read_u16_le(raw, pos + 10)?;
        if method != 0 && method != 8 {
            return Err(format!(
                "Nicht unterstuetzte ZIP-Kompressionsmethode {method} (unterstuetzt: STORE=0, DEFLATE=8)"
            ));
        }
        let expected_crc = read_u32_le(raw, pos + 16)?;
        let comp_size_u32 = read_u32_le(raw, pos + 20)?;
        let uncomp_size_u32 = read_u32_le(raw, pos + 24)?;
        let external_attr = read_u32_le(raw, pos + 38)?;
        let local_off_u32 = read_u32_le(raw, pos + 42)?;
        if comp_size_u32 == u32::MAX || uncomp_size_u32 == u32::MAX || local_off_u32 == u32::MAX {
            return Err("Nicht unterstuetzter ZIP64-Eintrag abgelehnt".into());
        }
        let comp_size = comp_size_u32 as usize;
        let uncomp_size = uncomp_size_u32 as usize;
        let local_off = local_off_u32 as usize;

        if method == 0 && comp_size != uncomp_size {
            return Err(format!(
                "STORE ZIP-Eintrag hat abweichende Groessen (comp={comp_size}, uncomp={uncomp_size})"
            ));
        }
        if uncomp_size > max_entry_bytes {
            return Err(format!(
                "ZIP-Bomb-Schutz: Eintrag ueberschreitet maximale entpackte Groesse ({uncomp_size} > {max_entry_bytes} Bytes)"
            ));
        }
        let projected_total = total_uncompressed.checked_add(uncomp_size).ok_or_else(|| {
            "ZIP-Bomb-Schutz: Groessenueberlauf bei entpackter Gesamtgroesse".to_string()
        })?;
        if projected_total > max_total_bytes {
            return Err(format!(
                "ZIP-Bomb-Schutz: Entpackte Gesamtgroesse ueberschreitet Limit ({projected_total} > {max_total_bytes} Bytes)"
            ));
        }

        let name_len = read_u16_le(raw, pos + 28)? as usize;
        let extra_len = read_u16_le(raw, pos + 30)? as usize;
        let comment_len = read_u16_le(raw, pos + 32)? as usize;

        let name_start = pos + 46;
        let name_end = name_start
            .checked_add(name_len)
            .ok_or_else(|| "Offset-Ueberlauf".to_string())?;
        let next_pos = name_end
            .checked_add(extra_len)
            .and_then(|v| v.checked_add(comment_len))
            .ok_or_else(|| "Central-Directory Zeigerueberlauf".to_string())?;
        if next_pos > cd_end {
            return Err("Central-Directory Eintrag ueberschreitet CD-Grenze".into());
        }

        let name_bytes = raw
            .get(name_start..name_end)
            .ok_or_else(|| "Ungueltige Dateinamenlaenge".to_string())?;
        let name = std::str::from_utf8(name_bytes)
            .map_err(|e| format!("Ungueltiger UTF-8 Dateiname im Archiv: {e}"))?
            .to_string();

        let is_dir_entry = name.ends_with('/');
        if is_dir_entry && uncomp_size != 0 {
            return Err(format!(
                "Nicht-leerer ZIP-Verzeichniseintrag abgelehnt: '{name}'"
            ));
        }

        // Validate POSIX/Windows special-file and symlink mode bits BEFORE touching payload.
        validate_zip_entry_attributes(&name, is_dir_entry, version_made_by, external_attr)?;

        // Enforce cross-platform path safety (no traversal, control/bidi chars, Windows reserved names, trailing dots/spaces).
        validate_archive_entry_path(&name, is_dir_entry)?;

        // Enforce cross-platform case-folding + Unicode NFC/NFD canonical uniqueness across ALL entries.
        let canonical_key = canonical_collision_key(name.trim_end_matches('/'));
        if is_dir_entry {
            if let Some(existing_file) = seen_canonical_files.get(&canonical_key) {
                return Err(format!(
                    "Kollision zwischen Verzeichnis '{name}' und Datei '{existing_file}' im ZIP-Archiv abgelehnt"
                ));
            }
            if let Some(existing_dir) = seen_canonical_dirs.get(&canonical_key) {
                return Err(format!(
                    "Doppelter/kollidierender Verzeichniseintrag '{name}' vs '{existing_dir}' im ZIP-Archiv abgelehnt"
                ));
            }
            seen_canonical_dirs.insert(canonical_key, name.clone());
        } else {
            if out.contains_key(&name) {
                return Err(format!("Doppelter ZIP-Eintrag '{name}' abgelehnt"));
            }
            if let Some(existing) = seen_canonical_files.get(&canonical_key) {
                return Err(format!(
                    "Plattformuebergreifende Case-/Unicode-Kollision im ZIP-Archiv abgelehnt: '{existing}' vs '{name}'"
                ));
            }
            if let Some(existing_dir) = seen_canonical_dirs.get(&canonical_key) {
                return Err(format!(
                    "Kollision zwischen Datei '{name}' und Verzeichnis '{existing_dir}' im ZIP-Archiv abgelehnt"
                ));
            }
            if let Some(child) = seen_parent_dirs.get(&canonical_key) {
                return Err(format!(
                    "Pfad-Kollision zwischen Datei '{name}' und Elternverzeichnis von '{child}' abgelehnt"
                ));
            }
            // Register every parent directory prefix of this file and check against existing files.
            let mut prefix_buf = String::new();
            let mut segments = name.split('/').peekable();
            while let Some(seg) = segments.next() {
                if segments.peek().is_none() {
                    break;
                }
                if !prefix_buf.is_empty() {
                    prefix_buf.push('/');
                }
                prefix_buf.push_str(seg);
                let parent_key = canonical_collision_key(&prefix_buf);
                if let Some(existing_file) = seen_canonical_files.get(&parent_key) {
                    return Err(format!(
                        "Pfad-Kollision zwischen Elternverzeichnis '{prefix_buf}' von '{name}' und Datei '{existing_file}' abgelehnt"
                    ));
                }
                seen_parent_dirs
                    .entry(parent_key)
                    .or_insert_with(|| name.clone());
            }
            seen_canonical_files.insert(canonical_key, name.clone());
        }

        // Validate Local File Header consistency against Central Directory.
        if local_off.checked_add(30).is_none_or(|end| end > cd_offset) {
            return Err(format!("Ungueltiger Local-Header-Offset fuer '{name}'"));
        }
        if read_u32_le(raw, local_off)? != 0x0403_4B50 {
            return Err(format!("Ungueltiger Local-Header fuer '{name}'"));
        }
        let local_gp_flags = read_u16_le(raw, local_off + 6)?;
        if (local_gp_flags & 0x0001) != 0 {
            return Err(format!(
                "Verschluesselter Local-Header fuer '{name}' abgelehnt"
            ));
        }
        let local_method = read_u16_le(raw, local_off + 8)?;
        if local_method != method {
            return Err(format!(
                "Abweichende Kompressionsmethode im Local-Header fuer '{name}' ({local_method} != {method})"
            ));
        }
        let l_name_len = read_u16_le(raw, local_off + 26)? as usize;
        let l_extra_len = read_u16_le(raw, local_off + 28)? as usize;
        let l_name_start = local_off + 30;
        let l_name_end = l_name_start
            .checked_add(l_name_len)
            .ok_or_else(|| "Offset-Ueberlauf im Local-Header".to_string())?;
        let local_name_bytes = raw
            .get(l_name_start..l_name_end)
            .ok_or_else(|| format!("Abgeschnittener Local-Header-Name fuer '{name}'"))?;
        if local_name_bytes != name_bytes {
            return Err(format!(
                "Local-Header-Dateiname weicht vom Central Directory ab fuer '{name}'"
            ));
        }
        // When no data descriptor (bit 3) is present, local CRC and sizes must match CD exactly.
        if (gp_flags & 0x0008) == 0 && (local_gp_flags & 0x0008) == 0 {
            let local_crc = read_u32_le(raw, local_off + 14)?;
            let local_comp = read_u32_le(raw, local_off + 18)? as usize;
            let local_uncomp = read_u32_le(raw, local_off + 22)? as usize;
            if local_crc != expected_crc || local_comp != comp_size || local_uncomp != uncomp_size {
                return Err(format!(
                    "Abweichende Groessen/CRC zwischen Local-Header und Central Directory fuer '{name}'"
                ));
            }
        }

        let data_start = l_name_end
            .checked_add(l_extra_len)
            .ok_or_else(|| "Offset-Ueberlauf im Local-Header".to_string())?;
        let data_end = data_start
            .checked_add(comp_size)
            .ok_or_else(|| "Groessenueberlauf im ZIP-Archiv".to_string())?;
        if data_end > cd_offset {
            return Err(format!(
                "ZIP-Eintragsdaten fuer '{name}' ueberlappen Central Directory"
            ));
        }
        let data = raw
            .get(data_start..data_end)
            .ok_or_else(|| format!("Abgeschnittene Daten fuer '{name}'"))?;

        let remaining_budget = max_total_bytes.saturating_sub(total_uncompressed);
        let entry_budget = max_entry_bytes.min(remaining_budget);

        let uncompressed = match method {
            0 => {
                if data.len() > entry_budget {
                    return Err(format!(
                        "ZIP-Bomb-Schutz: STORE-Eintrag '{name}' ueberschreitet Limit ({} > {entry_budget} Bytes)",
                        data.len()
                    ));
                }
                data.to_vec()
            }
            8 => {
                let mut decoder =
                    DeflateDecoder::new(data).take((entry_budget as u64).saturating_add(1));
                let mut buf = Vec::with_capacity(uncomp_size.min(1024 * 1024));
                decoder.read_to_end(&mut buf).map_err(|e| {
                    format!("DEFLATE-Dekompression fehlgeschlagen fuer '{name}': {e}")
                })?;
                if buf.len() > entry_budget {
                    return Err(format!(
                        "ZIP-Bomb-Schutz: DEFLATE-Eintrag '{name}' ueberschreitet Limit ({entry_budget} Bytes)"
                    ));
                }
                if buf.len() != uncomp_size {
                    return Err(format!(
                        "DEFLATE-Eintrag '{name}' hat abweichende entpackte Groesse (erwartet {uncomp_size}, erhalten {})",
                        buf.len()
                    ));
                }
                buf
            }
            other => {
                return Err(format!(
                    "Nicht unterstuetzte ZIP-Kompressionsmethode {other}"
                ));
            }
        };

        total_uncompressed = total_uncompressed
            .checked_add(uncompressed.len())
            .ok_or_else(|| "ZIP-Bomb-Schutz: Ueberlauf bei entpackter Gesamtgroesse".to_string())?;
        if total_uncompressed > max_total_bytes {
            return Err(format!(
                "ZIP-Bomb-Schutz: Entpackte Gesamtgroesse ueberschreitet Limit ({total_uncompressed} > {max_total_bytes} Bytes)"
            ));
        }

        let actual_crc = crc32_ieee(&uncompressed);
        if actual_crc != expected_crc {
            return Err(format!("CRC-32 Fehler fuer '{name}'"));
        }

        // Skip verified empty directory records created by OS archive tools (e.g. "parts/", "imports/")
        if !is_dir_entry {
            out.insert(name, uncompressed);
        }

        pos = next_pos;
    }

    if pos != cd_end {
        return Err("Unerwartete Restdaten am Ende des Central Directory".into());
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use hainbuch_kernel::BrepSolid;

    #[test]
    fn hcproj_bundles_imported_step_and_rebuilds_after_source_deleted() {
        let tmp_root = std::env::temp_dir().join("hainbuch_hcproj_roundtrip_test");
        let _ = std::fs::remove_dir_all(&tmp_root);
        std::fs::create_dir_all(&tmp_root).unwrap();

        // 1. Create an external STEP file on disk
        let ext_step = tmp_root.join("lieferant_flansch.step");
        let solid = BrepSolid::make_box([60.0, 20.0, 40.0], [0.0, 0.0, 0.0]).unwrap();
        solid.export_step(&ext_step).unwrap();
        let orig_vol = solid.mass_properties().volume_mm3;

        // 2. Build a PartDocument referencing that external STEP file
        let mut doc = PartDocument::empty("Projekt_Spannflansch");
        doc.push_feature(
            "Lieferantenteil.step",
            FeatureKind::ImportedStep {
                path: ext_step.clone(),
            },
        );
        let drw = DrawingDocument::for_part(&doc);
        let pkg = ProjectPackage::from_part(doc, Some(drw), None);

        // 3. Save portable .hcproj archive
        let hcproj_path = tmp_root.join("Projekt_Spannflansch.hcproj");
        let manifest = pkg.save_hcproj(&hcproj_path).expect("save .hcproj");
        assert!(manifest
            .sha256_inventory
            .contains_key("imports/lieferant_flansch.step"));
        assert!(hcproj_path.exists());

        // 4. DELETE original external STEP file completely!
        std::fs::remove_file(&ext_step).unwrap();
        assert!(!ext_step.exists());

        // 5. Open .hcproj into a fresh directory and rebuild geometry -> must match 100%!
        let extract_dir = tmp_root.join("extracted_pc2");
        let loaded = ProjectPackage::open_hcproj(&hcproj_path, &extract_dir).expect("open .hcproj");
        assert_eq!(loaded.project_name, "Projekt_Spannflansch");
        assert!(loaded.drawing.is_some());

        let out = loaded.part.rebuild(0.2);
        assert!(out.diagnostics.is_empty(), "diags: {:?}", out.diagnostics);
        assert!(
            (out.mass_props.volume_mm3 - orig_vol).abs() < 1.0,
            "volume mismatch after opening portable .hcproj without original STEP: {} vs {}",
            out.mass_props.volume_mm3,
            orig_vol
        );

        let _ = std::fs::remove_dir_all(&tmp_root);
    }

    #[test]
    fn hcproj_embeds_assembly_step_files_and_rebuilds_after_source_deleted() {
        let tmp_root = std::env::temp_dir().join("hainbuch_hcproj_asm_step_test");
        let _ = std::fs::remove_dir_all(&tmp_root);
        std::fs::create_dir_all(&tmp_root).unwrap();

        let asm_step = tmp_root.join("normteil_bolzen.step");
        let bolt = BrepSolid::make_box([12.0, 30.0, 12.0], [0.0, 0.0, 0.0]).unwrap();
        bolt.export_step(&asm_step).unwrap();
        let bolt_vol = bolt.mass_properties().volume_mm3;

        let part = PartDocument::empty("EmptyPart");
        let mut asm = AssemblyDocument::empty("BoltAsm");
        asm.add_step_component(
            "Bolzen",
            "DIN-912",
            asm_step.clone(),
            [0.0; 3],
            [0.0; 3],
            true,
            [0.6, 0.6, 0.65],
        );

        let pkg = ProjectPackage::from_part(part, None, Some(asm));
        let hcproj_path = tmp_root.join("BoltAsm.hcproj");
        let manifest = pkg.save_hcproj(&hcproj_path).expect("save .hcproj");
        assert!(manifest
            .sha256_inventory
            .contains_key("imports/normteil_bolzen.step"));

        // Delete original external STEP file
        std::fs::remove_file(&asm_step).unwrap();
        assert!(!asm_step.exists());

        let extract_dir = tmp_root.join("extracted");
        let loaded = ProjectPackage::open_hcproj(&hcproj_path, &extract_dir).expect("open .hcproj");
        let loaded_asm = loaded.assembly.expect("assembly present");
        let out = loaded_asm.solve_and_build(0.3);
        assert_eq!(out.components.len(), 1);
        assert!((out.components[0].volume_mm3 - bolt_vol).abs() < 2.0);

        let _ = std::fs::remove_dir_all(&tmp_root);
    }

    #[test]
    fn hcproj_rejects_zip_slip_external_host_paths_and_unverified_imports() {
        let tmp_root = std::env::temp_dir().join("hainbuch_hcproj_zipslip_security_test");
        let _ = std::fs::remove_dir_all(&tmp_root);
        std::fs::create_dir_all(&tmp_root).unwrap();

        // Helper to pack a crafted .hcproj with valid manifest SHA-256 for the part JSON
        let write_crafted =
            |name: &str, part: &PartDocument, extra_entries: Vec<(String, Vec<u8>)>| -> PathBuf {
                let part_entry = "parts/Evil.hcad".to_string();
                let part_bytes = serde_json::to_vec_pretty(part).unwrap();
                let mut inv = BTreeMap::new();
                inv.insert(part_entry.clone(), sha256_hex(&part_bytes));
                let manifest = ProjectManifest {
                    schema_version: PROJECT_PACKAGE_VERSION,
                    project_name: "Evil".into(),
                    created_utc_epoch_s: 0,
                    active_part_entry: part_entry.clone(),
                    drawing_entry: None,
                    assembly_entry: None,
                    sha256_inventory: inv,
                };
                let manifest_bytes = serde_json::to_vec_pretty(&manifest).unwrap();
                let mut entries = vec![
                    ("manifest.json".to_string(), manifest_bytes),
                    (part_entry, part_bytes),
                ];
                entries.extend(extra_entries);
                let zip = write_zip_store(&entries).unwrap();
                let p = tmp_root.join(name);
                std::fs::write(&p, zip).unwrap();
                p
            };

        // Case 1: Zip-Slip traversal in PartDocument ImportedStep ("imports/../../etc/passwd")
        let mut p_trav = PartDocument::empty("EvilTrav");
        p_trav.push_feature(
            "Traversal",
            FeatureKind::ImportedStep {
                path: PathBuf::from("imports/../../etc/passwd"),
            },
        );
        let z1 = write_crafted("trav.hcproj", &p_trav, vec![]);
        assert!(
            ProjectPackage::open_hcproj(&z1, &tmp_root.join("out1")).is_err(),
            "must reject imports/.. traversal path"
        );

        // Case 2: Absolute host path in PartDocument ImportedStep ("/etc/passwd")
        let mut p_abs = PartDocument::empty("EvilAbs");
        p_abs.push_feature(
            "AbsHost",
            FeatureKind::ImportedStep {
                path: PathBuf::from("/etc/passwd"),
            },
        );
        let z2 = write_crafted("abs.hcproj", &p_abs, vec![]);
        assert!(
            ProjectPackage::open_hcproj(&z2, &tmp_root.join("out2")).is_err(),
            "must reject absolute host path in .hcproj"
        );

        // Case 3: Unverified extra imports/* file not present in manifest.sha256_inventory
        let p_clean = PartDocument::empty("Clean");
        let z3 = write_crafted(
            "unverified.hcproj",
            &p_clean,
            vec![("imports/sneaky.step".to_string(), b"FAKE".to_vec())],
        );
        assert!(
            ProjectPackage::open_hcproj(&z3, &tmp_root.join("out3")).is_err(),
            "must reject unverified imports/* entry absent from sha256_inventory"
        );

        // Case 4: Mismatched comp_size vs uncomp_size in STORE ZIP header
        let mut zip_bad = write_zip_store(&[("a.txt".to_string(), b"hello".to_vec())]).unwrap();
        // Find central directory header PK\x01\x02 and corrupt uncomp_size at +24
        let cd_pos = zip_bad
            .windows(4)
            .position(|w| w == [0x50, 0x4B, 0x01, 0x02])
            .unwrap();
        zip_bad[cd_pos + 24..cd_pos + 28].copy_from_slice(&999u32.to_le_bytes());
        assert!(
            read_zip_archive(&zip_bad).is_err(),
            "must reject STORE entry with comp_size != uncomp_size"
        );

        let _ = std::fs::remove_dir_all(&tmp_root);
    }

    /// Helper to build a real DEFLATE-compressed (method 8) PKWARE ZIP archive for testing.
    fn write_zip_deflate(
        entries: &[(String, Vec<u8>)],
        spoofed_uncomp_size: Option<u32>,
    ) -> Vec<u8> {
        use flate2::write::DeflateEncoder;
        use flate2::Compression;
        use std::io::Write;

        let count = entries.len() as u16;
        let mut out = Vec::new();
        let mut central = Vec::new();

        for (name, data) in entries {
            let mut encoder = DeflateEncoder::new(Vec::new(), Compression::fast());
            encoder.write_all(data).unwrap();
            let compressed = encoder.finish().unwrap();

            let name_b = name.as_bytes();
            let name_len = name_b.len() as u16;
            let comp_size = compressed.len() as u32;
            let uncomp_size = spoofed_uncomp_size.unwrap_or(data.len() as u32);
            let local_offset = out.len() as u32;
            let crc = crc32_ieee(data);

            // Local file header (PK\x03\x04) with method 8 (DEFLATE)
            out.extend_from_slice(&0x0403_4B50u32.to_le_bytes());
            out.extend_from_slice(&20u16.to_le_bytes());
            out.extend_from_slice(&0x0800u16.to_le_bytes());
            out.extend_from_slice(&8u16.to_le_bytes());
            out.extend_from_slice(&0u16.to_le_bytes());
            out.extend_from_slice(&0x5421u16.to_le_bytes());
            out.extend_from_slice(&crc.to_le_bytes());
            out.extend_from_slice(&comp_size.to_le_bytes());
            out.extend_from_slice(&uncomp_size.to_le_bytes());
            out.extend_from_slice(&name_len.to_le_bytes());
            out.extend_from_slice(&0u16.to_le_bytes());
            out.extend_from_slice(name_b);
            out.extend_from_slice(&compressed);

            // Central directory header (PK\x01\x02) with method 8 (DEFLATE)
            central.extend_from_slice(&0x0201_4B50u32.to_le_bytes());
            central.extend_from_slice(&20u16.to_le_bytes());
            central.extend_from_slice(&20u16.to_le_bytes());
            central.extend_from_slice(&0x0800u16.to_le_bytes());
            central.extend_from_slice(&8u16.to_le_bytes());
            central.extend_from_slice(&0u16.to_le_bytes());
            central.extend_from_slice(&0x5421u16.to_le_bytes());
            central.extend_from_slice(&crc.to_le_bytes());
            central.extend_from_slice(&comp_size.to_le_bytes());
            central.extend_from_slice(&uncomp_size.to_le_bytes());
            central.extend_from_slice(&name_len.to_le_bytes());
            central.extend_from_slice(&0u16.to_le_bytes());
            central.extend_from_slice(&0u16.to_le_bytes());
            central.extend_from_slice(&0u16.to_le_bytes());
            central.extend_from_slice(&0u16.to_le_bytes());
            central.extend_from_slice(&0u32.to_le_bytes());
            central.extend_from_slice(&local_offset.to_le_bytes());
            central.extend_from_slice(name_b);
        }

        let cd_offset = out.len() as u32;
        let cd_size = central.len() as u32;
        out.extend_from_slice(&central);

        // End of central directory record (PK\x05\x06)
        out.extend_from_slice(&0x0605_4B50u32.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
        out.extend_from_slice(&count.to_le_bytes());
        out.extend_from_slice(&count.to_le_bytes());
        out.extend_from_slice(&cd_size.to_le_bytes());
        out.extend_from_slice(&cd_offset.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
        out
    }

    #[test]
    fn hcproj_roundtrips_deflate_compressed_archive() {
        let tmp_root = std::env::temp_dir().join("hainbuch_hcproj_deflate_roundtrip_test");
        let _ = std::fs::remove_dir_all(&tmp_root);
        std::fs::create_dir_all(&tmp_root).unwrap();

        let ext_step = tmp_root.join("repacked_flansch.step");
        let solid = BrepSolid::make_box([40.0, 25.0, 30.0], [0.0, 0.0, 0.0]).unwrap();
        solid.export_step(&ext_step).unwrap();
        let orig_vol = solid.mass_properties().volume_mm3;

        let mut doc = PartDocument::empty("Deflate_Flansch");
        doc.push_feature(
            "RepackedStep",
            FeatureKind::ImportedStep {
                path: ext_step.clone(),
            },
        );
        let drw = DrawingDocument::for_part(&doc);
        let pkg = ProjectPackage::from_part(doc, Some(drw), None);

        // Save STORE .hcproj first, then re-pack every entry using real DEFLATE (method 8)
        // plus OS-style directory entries ("parts/", "imports/") as 7-Zip/macOS Archive Utility do.
        let store_path = tmp_root.join("orig_store.hcproj");
        pkg.save_hcproj(&store_path).expect("save store .hcproj");
        let orig_entries = read_zip_archive(&std::fs::read(&store_path).unwrap()).unwrap();
        let mut deflate_entries: Vec<(String, Vec<u8>)> = vec![
            ("parts/".to_string(), Vec::new()),
            ("imports/".to_string(), Vec::new()),
        ];
        deflate_entries.extend(orig_entries);

        let deflate_zip = write_zip_deflate(&deflate_entries, None);
        let deflate_path = tmp_root.join("repacked_deflate.hcproj");
        std::fs::write(&deflate_path, &deflate_zip).unwrap();

        // Remove original STEP so rebuild proves DEFLATE extraction succeeded
        std::fs::remove_file(&ext_step).unwrap();

        let extract_dir = tmp_root.join("extracted_deflate");
        let loaded =
            ProjectPackage::open_hcproj(&deflate_path, &extract_dir).expect("open DEFLATE .hcproj");
        assert_eq!(loaded.project_name, "Deflate_Flansch");
        assert!(loaded.drawing.is_some());
        let out = loaded.part.rebuild(0.2);
        assert!(out.diagnostics.is_empty(), "diags: {:?}", out.diagnostics);
        assert!(
            (out.mass_props.volume_mm3 - orig_vol).abs() < 1.0,
            "volume mismatch after DEFLATE roundtrip: {} vs {}",
            out.mass_props.volume_mm3,
            orig_vol
        );

        let _ = std::fs::remove_dir_all(&tmp_root);
    }

    #[test]
    fn hcproj_rejects_oversized_uncompressed_zip_bomb_entries() {
        // 1. Spoofed small header with DEFLATE payload expanding past per-entry limit (bounded `take()`)
        let bomb_payload = vec![0u8; 512 * 1024]; // 512 KiB of zeros -> compresses to ~500 bytes
        let spoofed_bomb = write_zip_deflate(
            &[("bomb.txt".to_string(), bomb_payload)],
            Some(1024), // lies in header claiming 1 KiB
        );
        let err = read_zip_archive_with_limits(&spoofed_bomb, 64 * 1024, 128 * 1024)
            .expect_err("must reject spoofed DEFLATE zip bomb exceeding per-entry limit");
        assert!(
            err.contains("ZIP-Bomb-Schutz"),
            "expected zip-bomb error, got: {err}"
        );

        // 2. Declared uncompressed size exceeding default 128 MiB limit is rejected before allocating
        let declared_oversize = write_zip_deflate(
            &[("huge.bin".to_string(), b"tiny".to_vec())],
            Some((MAX_TOTAL_UNCOMPRESSED_BYTES + 1) as u32),
        );
        let err_declared = read_zip_archive(&declared_oversize)
            .expect_err("must reject entry claiming > 128 MiB uncompressed");
        assert!(
            err_declared.contains("ZIP-Bomb-Schutz"),
            "expected zip-bomb error, got: {err_declared}"
        );

        // 3. Multiple smaller entries whose aggregate exceeds total archive budget
        let chunk = vec![b'A'; 40 * 1024];
        let multi = write_zip_deflate(
            &[
                ("a.bin".to_string(), chunk.clone()),
                ("b.bin".to_string(), chunk.clone()),
                ("c.bin".to_string(), chunk),
            ],
            None,
        );
        let err_total = read_zip_archive_with_limits(&multi, 64 * 1024, 100 * 1024)
            .expect_err("must reject archive whose total uncompressed bytes exceed limit");
        assert!(
            err_total.contains("ZIP-Bomb-Schutz"),
            "expected zip-bomb total error, got: {err_total}"
        );
    }

    #[test]
    fn wave4_hcproj_verifies_history_revisions_integrity() {
        let tmp_root = std::env::temp_dir().join(format!(
            "hainbuch_hcproj_rev_integrity_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&tmp_root);
        std::fs::create_dir_all(&tmp_root).unwrap();

        let part = PartDocument::empty("RevCheckPart");
        let part_entry = "parts/RevCheckPart.hcad".to_string();
        let part_bytes = serde_json::to_vec_pretty(&part).unwrap();

        // Case 1: history/revisions.json present in ZIP but omitted from sha256_inventory -> rejected!
        let mut inv1 = BTreeMap::new();
        inv1.insert(part_entry.clone(), sha256_hex(&part_bytes));
        let m1 = ProjectManifest {
            schema_version: PROJECT_PACKAGE_VERSION,
            project_name: "RevCheck".into(),
            created_utc_epoch_s: 0,
            active_part_entry: part_entry.clone(),
            drawing_entry: None,
            assembly_entry: None,
            sha256_inventory: inv1,
        };
        let z1 = write_zip_store(&[
            (
                "manifest.json".to_string(),
                serde_json::to_vec_pretty(&m1).unwrap(),
            ),
            (part_entry.clone(), part_bytes.clone()),
            ("history/revisions.json".to_string(), b"[]".to_vec()),
        ])
        .unwrap();
        let p1 = tmp_root.join("unverified_rev.hcproj");
        std::fs::write(&p1, z1).unwrap();
        assert!(
            ProjectPackage::open_hcproj(&p1, &tmp_root.join("out1")).is_err(),
            "must reject history/revisions.json absent from sha256_inventory"
        );

        // Case 2: history/revisions.json in sha256_inventory but malformed JSON -> rejected!
        let bad_rev = b"{not valid json".to_vec();
        let mut inv2 = BTreeMap::new();
        inv2.insert(part_entry.clone(), sha256_hex(&part_bytes));
        inv2.insert("history/revisions.json".to_string(), sha256_hex(&bad_rev));
        let m2 = ProjectManifest {
            schema_version: PROJECT_PACKAGE_VERSION,
            project_name: "RevCheckBadJson".into(),
            created_utc_epoch_s: 0,
            active_part_entry: part_entry.clone(),
            drawing_entry: None,
            assembly_entry: None,
            sha256_inventory: inv2,
        };
        let z2 = write_zip_store(&[
            (
                "manifest.json".to_string(),
                serde_json::to_vec_pretty(&m2).unwrap(),
            ),
            (part_entry, part_bytes),
            ("history/revisions.json".to_string(), bad_rev),
        ])
        .unwrap();
        let p2 = tmp_root.join("corrupt_rev.hcproj");
        std::fs::write(&p2, z2).unwrap();
        assert!(
            ProjectPackage::open_hcproj(&p2, &tmp_root.join("out2")).is_err(),
            "must reject malformed history/revisions.json instead of silently defaulting"
        );

        let _ = std::fs::remove_dir_all(&tmp_root);
    }

    #[test]
    fn v481_embed_step_file_sanitizes_and_deduplicates_colliding_basenames() {
        let tmp_root =
            std::env::temp_dir().join(format!("hainbuch_step_dedup_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp_root);
        let dir_a = tmp_root.join("dir_a");
        let dir_b = tmp_root.join("dir_b");
        let dir_c = tmp_root.join("dir_c");
        std::fs::create_dir_all(&dir_a).unwrap();
        std::fs::create_dir_all(&dir_b).unwrap();
        std::fs::create_dir_all(&dir_c).unwrap();

        let f1 = dir_a.join("1_part.step");
        let f2 = dir_b.join("part.step");
        let f3 = dir_c.join("part.step");
        let f4 = dir_c.join("bad..name with spaces.step");
        std::fs::write(&f1, b"STEP_A").unwrap();
        std::fs::write(&f2, b"STEP_B").unwrap();
        std::fs::write(&f3, b"STEP_C").unwrap();
        std::fs::write(&f4, b"STEP_D").unwrap();

        let mut used = BTreeMap::new();
        let mut inv = BTreeMap::new();
        let mut entries = Vec::new();
        let mut p1 = f1;
        let mut p2 = f2;
        let mut p3 = f3;
        let mut p4 = f4;
        embed_step_file(&mut p1, "f1.step".into(), &mut used, &mut inv, &mut entries).unwrap();
        embed_step_file(&mut p2, "f2.step".into(), &mut used, &mut inv, &mut entries).unwrap();
        embed_step_file(&mut p3, "f3.step".into(), &mut used, &mut inv, &mut entries).unwrap();
        embed_step_file(&mut p4, "f4.step".into(), &mut used, &mut inv, &mut entries).unwrap();

        assert_eq!(entries.len(), 4);
        assert_eq!(
            inv.len(),
            4,
            "all 4 embedded STEP entries must have unique ZIP paths (no collision on 1_part.step): {inv:?}"
        );
        for (entry_name, _) in &entries {
            let fname = entry_name
                .strip_prefix("imports/")
                .expect("imports/ prefix");
            assert!(
                is_safe_import_filename(fname),
                "sanitized ZIP entry must pass is_safe_import_filename: {entry_name}"
            );
        }

        let _ = std::fs::remove_dir_all(&tmp_root);
    }

    #[test]
    fn unicode_canonical_collision_key_covers_combining_decompositions_and_ypogegrammeni_order() {
        // 1. Canonical NFD decompositions inside Combining Diacritical Marks (U+0300..=U+036F)
        assert_eq!(
            canonical_collision_key("e\u{0340}"),
            canonical_collision_key("\u{00E8}"),
            "U+0340 COMBINING GRAVE TONE MARK must canonically decompose to U+0300"
        );
        assert_eq!(
            canonical_collision_key("e\u{0341}"),
            canonical_collision_key("\u{00E9}"),
            "U+0341 COMBINING ACUTE TONE MARK must canonically decompose to U+0301"
        );
        assert_eq!(
            canonical_collision_key("\u{03B1}\u{0343}"),
            canonical_collision_key("\u{03B1}\u{0313}"),
            "U+0343 COMBINING GREEK KORONIS must canonically decompose to U+0313"
        );
        assert_eq!(
            canonical_collision_key("\u{03B9}\u{0344}"),
            canonical_collision_key("\u{0390}"),
            "U+0344 COMBINING GREEK DIALYTIKA TONOS must canonically decompose to U+0308 + U+0301"
        );

        // 2. UAX #15 canonical combining class ordering MUST run BEFORE U+0345 -> U+03B9 fold
        //    (CCC(U+0345)=240 > CCC(U+0301)=230, so both inputs are canonically equivalent).
        assert_eq!(
            canonical_collision_key("\u{03B1}\u{0345}\u{0301}"),
            canonical_collision_key("\u{03B1}\u{0301}\u{0345}"),
            "U+0345 (CCC=240) and U+0301 (CCC=230) must canonically reorder before U+0345->U+03B9 case folding"
        );
        assert_eq!(
            canonical_collision_key("\u{03B1}\u{0345}\u{0341}"),
            canonical_collision_key("\u{03AC}\u{0345}"),
            "combined U+0341 decomposition + U+0345 CCC=240 ordering must match precomposed Greek alpha-tonos + ypogegrammeni"
        );

        // 3. Common cross-script / engineering symbols (Angstrom, Kelvin, Ohm, sharp S, Turkish I-dot)
        assert_eq!(
            canonical_collision_key("\u{212B}"),
            canonical_collision_key("a\u{030A}"),
            "U+212B ANGSTROM SIGN must fold identically to decomposed a + ring"
        );
        assert_eq!(
            canonical_collision_key("\u{212A}"),
            canonical_collision_key("k"),
            "U+212A KELVIN SIGN must fold identically to ASCII k"
        );
        assert_eq!(
            canonical_collision_key("\u{2126}"),
            canonical_collision_key("\u{03C9}"),
            "U+2126 OHM SIGN must fold identically to Greek omega"
        );
        assert_eq!(
            canonical_collision_key("\u{1E9E}"),
            canonical_collision_key("ss"),
            "U+1E9E CAPITAL SHARP S must fold identically to ss"
        );
        assert_eq!(
            canonical_collision_key("\u{0130}\u{0323}"),
            canonical_collision_key("I\u{0323}\u{0307}"),
            "U+0130 LATIN CAPITAL LETTER I WITH DOT ABOVE + combining dot below must reorder canonically"
        );

        // 4. Verify CANONICAL_NFD_FOLD_TABLE invariant: strictly sorted ascending for binary_search_by_key
        for win in CANONICAL_NFD_FOLD_TABLE.windows(2) {
            assert!(
                win[0].0 < win[1].0,
                "CANONICAL_NFD_FOLD_TABLE must remain strictly sorted: U+{:04X} >= U+{:04X}",
                win[0].0 as u32,
                win[1].0 as u32
            );
        }

        // 5. Verify algorithmic Hangul NFD (U+AC00..=U+D7A3) and Kana dakuten/handakuten
        assert_eq!(
            canonical_collision_key("\u{AC00}"),
            canonical_collision_key("\u{1100}\u{1161}"),
            "Hangul syllable U+AC00 must decompose algorithmically to U+1100 + U+1161"
        );
        assert_eq!(
            canonical_collision_key("\u{304C}"),
            canonical_collision_key("\u{304B}\u{3099}"),
            "Hiragana voiced GA must decompose to KA + dakuten"
        );
    }

    #[cfg(unix)]
    #[test]
    fn v19_12_hcproj_rejects_symlinked_parent_extract_dir_and_uses_nofollow_open() {
        use std::os::unix::fs::symlink;

        let root = std::env::temp_dir().join(format!(
            "hainbuch_hcproj_parent_symlink_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&root);
        let victim = root.join("victim");
        let existing_sub_in_victim = victim.join("already_there");
        std::fs::create_dir_all(&existing_sub_in_victim).unwrap();

        let step_src = root.join("part.step");
        std::fs::write(&step_src, b"ISO-10303-21;\nEND-ISO-10303-21;\n").unwrap();
        let mut part = PartDocument::empty("ParentSymlinkTest");
        part.push_feature(
            "Imported",
            FeatureKind::ImportedStep {
                path: step_src.clone(),
            },
        );
        let archive = root.join("test.hcproj");
        ProjectPackage::from_part(part, None, None)
            .save_hcproj(&archive)
            .expect("save valid .hcproj");

        // Plant a symlinked parent directory pointing to `victim`
        let link_parent = root.join("link_parent");
        symlink(&victim, &link_parent).unwrap();

        // Case 1: Non-existent nested extract_dir under symlinked parent (`link_parent/nested/out`)
        let nested_out = link_parent.join("nested").join("out");
        let err1 = ProjectPackage::open_hcproj(&archive, &nested_out)
            .expect_err("extracting under symlinked ancestor MUST fail closed");
        assert!(
            format!("{err1}").contains("Symlink"),
            "expected symlink error, got: {err1}"
        );
        assert!(
            !victim.join("nested").exists(),
            "victim directory MUST remain 100% untouched on rejected symlinked ancestor"
        );

        // Case 2: Existing real subdirectory inside symlinked parent (`link_parent/already_there`)
        let existing_via_link = link_parent.join("already_there");
        let err2 = ProjectPackage::open_hcproj(&archive, &existing_via_link)
            .expect_err("extracting into real dir inside symlinked parent MUST fail closed");
        assert!(
            format!("{err2}").contains("Symlink"),
            "expected symlink error, got: {err2}"
        );
        assert!(
            !existing_sub_in_victim.join("imports").exists(),
            "victim/already_there MUST remain 100% untouched"
        );

        // Case 3: Direct O_NOFOLLOW verification on symlink archive path
        let link_archive = root.join("link.hcproj");
        symlink(&archive, &link_archive).unwrap();
        assert!(
            open_verified_regular_file(&link_archive, "test").is_err(),
            "open_verified_regular_file MUST reject symlink atomically"
        );

        let _ = std::fs::remove_dir_all(&root);
    }

    /// Faithful `FileReplaceOps` encoding of the Baseline `c216464` replace + caller cleanup
    /// state machine (`project.rs:505-538, 632-648`) used solely to reproduce and prove the
    /// Windows double-rename + restore-failure total data-loss bug deterministically on macOS/Linux.
    fn baseline_c216464_replace_and_cleanup_with_ops<O: FileReplaceOps>(
        src_tmp: &Path,
        dest: &Path,
        parent: &Path,
        rollback_backup: Option<&Path>,
        ops: &mut O,
    ) -> Result<(), CoreError> {
        let replace_res: Result<(), CoreError> = match ops.rename(src_tmp, dest) {
            Ok(()) => Ok(()),
            Err(first_err) => {
                if ops.win_fallback_delete_before_rename() {
                    if matches!(ops.path_exists(dest), Ok(true)) {
                        ops.remove_file(dest)?;
                        if let Err(second_err) = ops.rename(src_tmp, dest) {
                            if let Some(bak) = rollback_backup {
                                // BUG in c216464: silently ignores restore failure!
                                let _ = ops.rename(bak, dest);
                            }
                            let _ = ops.remove_file(src_tmp);
                            Err(CoreError::Io(second_err))
                        } else {
                            Ok(())
                        }
                    } else {
                        let _ = ops.remove_file(src_tmp);
                        Err(CoreError::Io(first_err))
                    }
                } else {
                    let _ = ops.remove_file(src_tmp);
                    Err(CoreError::Io(first_err))
                }
            }
        };
        if let Err(err) = replace_res {
            if let Some(bak) = rollback_backup {
                // BUG in c216464: unconditionally deletes backup even if restore failed!
                let _ = ops.remove_file(bak);
            }
            return Err(err);
        }
        let _ = ops.sync_dir(parent);
        if let Some(bak) = rollback_backup {
            let _ = ops.remove_file(bak);
            let _ = ops.sync_dir(parent);
        }
        Ok(())
    }

    #[test]
    fn repro_baseline_c216464_windows_rollback_failure_destroys_both_primary_and_backup() {
        struct BaselineFaultOps {
            rename_attempt: usize,
        }
        impl FileReplaceOps for BaselineFaultOps {
            fn win_fallback_delete_before_rename(&self) -> bool {
                true
            }
            fn rename(&mut self, _from: &Path, _to: &Path) -> std::io::Result<()> {
                self.rename_attempt += 1;
                match self.rename_attempt {
                    1 => Err(std::io::Error::new(
                        std::io::ErrorKind::AlreadyExists,
                        "injected Windows first rename failure (dest exists)",
                    )),
                    2 => Err(std::io::Error::new(
                        std::io::ErrorKind::PermissionDenied,
                        "injected Windows second rename failure after dest deletion",
                    )),
                    3 => Err(std::io::Error::new(
                        std::io::ErrorKind::PermissionDenied,
                        "injected Windows rollback rename(bak, dest) failure",
                    )),
                    _ => unreachable!("unexpected rename call"),
                }
            }
            fn remove_file(&mut self, path: &Path) -> std::io::Result<()> {
                std::fs::remove_file(path)
            }
            fn path_exists(&mut self, path: &Path) -> std::io::Result<bool> {
                StdFileReplaceOps.path_exists(path)
            }
            fn sync_dir(&mut self, dir: &Path) -> std::io::Result<()> {
                StdFileReplaceOps.sync_dir(dir)
            }
        }

        let root = std::env::temp_dir().join(format!(
            "hainbuch_hcproj_baseline_repro_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&root);
        std::fs::create_dir_all(&root).unwrap();

        let dest = root.join("Hainbuch_Spannflansch_DN110.hcproj");
        let v1_pkg = ProjectPackage::from_part(PartDocument::sample_hainbuch_flange(), None, None);
        v1_pkg.save_hcproj(&dest).expect("save baseline v1 archive");
        let v1_bytes = std::fs::read(&dest).unwrap();

        let backup_path = ProjectPackage::backup_path_for(&dest);
        std::fs::write(&backup_path, &v1_bytes).unwrap();
        let tmp_path = root.join(".Hainbuch_Spannflansch_DN110.hcproj.staged.tmp");
        std::fs::write(&tmp_path, b"NEW_V2_UNCOMMITTED_BYTES").unwrap();

        let mut ops = BaselineFaultOps { rename_attempt: 0 };
        let res = baseline_c216464_replace_and_cleanup_with_ops(
            &tmp_path,
            &dest,
            &root,
            Some(&backup_path),
            &mut ops,
        );
        assert!(res.is_err(), "baseline injected failure returns Err");
        assert_eq!(
            ops.rename_attempt, 3,
            "all 3 Windows rename attempts executed"
        );

        // PROOF OF BASELINE c216464 DATA-LOSS BUG:
        // Primary was deleted, restore failed silently, and caller deleted the backup!
        assert!(
            !dest.exists(),
            "baseline bug: primary dest was deleted before second rename"
        );
        assert!(
            !backup_path.exists(),
            "baseline bug: backup_path was ALSO destroyed by caller after ignored restore failure!"
        );
        assert!(
            !tmp_path.exists(),
            "baseline bug: staged tmp_path was also deleted"
        );
        assert!(
            ProjectPackage::recover_and_open_hcproj(&dest, &root.join("ext_lost")).is_err(),
            "baseline bug: total unrecoverable data loss (neither primary nor backup survives)"
        );

        let _ = std::fs::remove_dir_all(&root);
    }

    #[test]
    fn candidate_windows_fault_injection_preserves_primary_or_backup_across_all_scenarios() {
        // NOTE: This test deterministically verifies the exact Windows double-rename and
        // rollback-failure state machine on macOS/Linux via `FileReplaceOps` fault injection;
        // native Windows runtime execution awaits a hosted Windows CI runner.
        struct ScriptedReplaceOps {
            win_mode: bool,
            rename_results: Vec<Option<std::io::ErrorKind>>,
            fail_remove_dest: Option<std::io::ErrorKind>,
            path_exists_overrides: Vec<Option<std::io::Result<bool>>>,
            dest_path: PathBuf,
            backup_path: PathBuf,
            rename_calls: usize,
            backup_remove_calls: usize,
            sync_dir_calls: usize,
            /// If true, an `Ok(())` scripted rename skips the real OS rename (used to simulate
            /// uncertain post-restore states without moving the on-disk backup).
            suppress_real_rename_on_ok_index: Option<usize>,
        }

        impl ScriptedReplaceOps {
            fn new(win_mode: bool, dest_path: PathBuf, backup_path: PathBuf) -> Self {
                Self {
                    win_mode,
                    rename_results: Vec::new(),
                    fail_remove_dest: None,
                    path_exists_overrides: Vec::new(),
                    dest_path,
                    backup_path,
                    rename_calls: 0,
                    backup_remove_calls: 0,
                    sync_dir_calls: 0,
                    suppress_real_rename_on_ok_index: None,
                }
            }
        }

        impl FileReplaceOps for ScriptedReplaceOps {
            fn win_fallback_delete_before_rename(&self) -> bool {
                self.win_mode
            }

            fn rename(&mut self, from: &Path, to: &Path) -> std::io::Result<()> {
                let idx = self.rename_calls;
                self.rename_calls += 1;
                if let Some(Some(kind)) = self.rename_results.get(idx).copied() {
                    return Err(std::io::Error::new(
                        kind,
                        format!("injected rename failure #{idx}"),
                    ));
                }
                if self.suppress_real_rename_on_ok_index == Some(idx) {
                    return Ok(());
                }
                std::fs::rename(from, to)
            }

            fn remove_file(&mut self, path: &Path) -> std::io::Result<()> {
                if path == self.backup_path {
                    self.backup_remove_calls += 1;
                }
                if path == self.dest_path {
                    if let Some(kind) = self.fail_remove_dest {
                        return Err(std::io::Error::new(
                            kind,
                            "injected remove_file(dest) failure",
                        ));
                    }
                }
                std::fs::remove_file(path)
            }

            fn path_exists(&mut self, path: &Path) -> std::io::Result<bool> {
                if !self.path_exists_overrides.is_empty() {
                    if let Some(res) = self.path_exists_overrides.remove(0) {
                        return res;
                    }
                }
                StdFileReplaceOps.path_exists(path)
            }

            fn sync_dir(&mut self, dir: &Path) -> std::io::Result<()> {
                self.sync_dir_calls += 1;
                StdFileReplaceOps.sync_dir(dir)
            }
        }

        let root = std::env::temp_dir().join(format!(
            "hainbuch_hcproj_candidate_fault_inject_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&root);
        std::fs::create_dir_all(&root).unwrap();

        // Build a real Hainbuch flange + embedded STEP archive as v1 last-good baseline.
        let step_src = root.join("Spannhuelse_FaultLab.step");
        let box_solid = BrepSolid::make_box([24.0, 18.0, 24.0], [0.0, 0.0, 0.0]).unwrap();
        box_solid.export_step(&step_src).unwrap();
        let mut flange = PartDocument::sample_hainbuch_flange();
        let expected_flange_vol = flange.rebuild(0.5).mass_props.volume_mm3;
        flange.push_feature(
            "Spannhuelse",
            FeatureKind::ImportedStep {
                path: step_src.clone(),
            },
        );
        let drw = DrawingDocument::for_part(&flange);
        let v1_pkg = ProjectPackage::from_part(flange, Some(drw), None);
        let master_v1 = root.join("master_v1.hcproj");
        v1_pkg.save_hcproj(&master_v1).expect("save master v1");
        let v1_bytes = std::fs::read(&master_v1).unwrap();
        std::fs::remove_file(&step_src).unwrap();

        let setup_case = |sub: &str| -> (PathBuf, PathBuf, PathBuf, PathBuf) {
            let dir = root.join(sub);
            std::fs::create_dir_all(&dir).unwrap();
            let dest = dir.join("Hainbuch_Spannflansch_DN110.hcproj");
            let bak = ProjectPackage::backup_path_for(&dest);
            let tmp = dir.join(".Hainbuch_Spannflansch_DN110.hcproj.staged.tmp");
            std::fs::write(&dest, &v1_bytes).unwrap();
            std::fs::write(&bak, &v1_bytes).unwrap();
            std::fs::write(&tmp, b"UNCOMMITTED_V2_PAYLOAD").unwrap();
            (dir, dest, bak, tmp)
        };

        // --- Scenario 1a: Unix first rename fails, dest untouched -> dest byte-identical & re-openable ---
        {
            let (dir, dest, bak, tmp) = setup_case("s1a_unix_rename_fail");
            let mut ops = ScriptedReplaceOps::new(false, dest.clone(), bak.clone());
            ops.rename_results = vec![Some(std::io::ErrorKind::PermissionDenied)];

            let res = finalize_hcproj_replace_with_ops(&tmp, &dest, &dir, Some(&bak), &mut ops);
            assert!(res.is_err());
            assert_eq!(std::fs::read(&dest).unwrap(), v1_bytes);
            assert!(!tmp.exists(), "staged tmp cleaned up");
            assert!(
                !bak.exists(),
                "transient bak cleaned after primary verified intact"
            );
            let reopened = ProjectPackage::open_hcproj(&dest, &dir.join("ext")).expect("reopen v1");
            assert_eq!(reopened.project_name, "Hainbuch_Spannflansch_DN110");
        }

        // --- Scenario 1b: Windows first rename fails, remove_file(dest) fails, dest untouched ---
        {
            let (dir, dest, bak, tmp) = setup_case("s1b_win_remove_fail");
            let mut ops = ScriptedReplaceOps::new(true, dest.clone(), bak.clone());
            ops.rename_results = vec![Some(std::io::ErrorKind::AlreadyExists)];
            ops.fail_remove_dest = Some(std::io::ErrorKind::PermissionDenied);

            let res = finalize_hcproj_replace_with_ops(&tmp, &dest, &dir, Some(&bak), &mut ops);
            assert!(res.is_err());
            assert_eq!(std::fs::read(&dest).unwrap(), v1_bytes);
            assert!(!tmp.exists(), "staged tmp cleaned up");
            assert!(
                !bak.exists(),
                "transient bak cleaned after primary verified intact"
            );
            let reopened = ProjectPackage::open_hcproj(&dest, &dir.join("ext")).expect("reopen v1");
            assert_eq!(reopened.project_name, "Hainbuch_Spannflansch_DN110");
        }

        // --- Scenario 2: Windows first rename fails -> dest deleted -> second rename fails -> restore SUCCEEDS ---
        {
            let (dir, dest, bak, tmp) = setup_case("s2_win_restore_succeeds");
            let mut ops = ScriptedReplaceOps::new(true, dest.clone(), bak.clone());
            ops.rename_results = vec![
                Some(std::io::ErrorKind::AlreadyExists), // 1st rename(tmp, dest) fails
                Some(std::io::ErrorKind::PermissionDenied), // 2nd rename(tmp, dest) fails
                None,                                    // 3rd rename(bak, dest) SUCCEEDS!
            ];

            let res = finalize_hcproj_replace_with_ops(&tmp, &dest, &dir, Some(&bak), &mut ops);
            assert!(res.is_err(), "failed save still reports Err after rollback");
            assert_eq!(ops.rename_calls, 3);
            assert_eq!(
                ops.backup_remove_calls, 0,
                "backup was moved onto dest by restore; caller must not remove backup path"
            );
            assert!(!tmp.exists(), "staged tmp cleaned up");
            assert_eq!(
                std::fs::read(&dest).unwrap(),
                v1_bytes,
                "primary dest restored byte-identical from .bak"
            );
            let reopened = ProjectPackage::open_hcproj(&dest, &dir.join("ext"))
                .expect("reopen restored primary");
            assert_eq!(reopened.project_name, "Hainbuch_Spannflansch_DN110");
            assert!(reopened.drawing.is_some());
        }

        // --- Scenario 3: Windows first rename fails -> dest deleted -> second rename fails -> restore FAILS ---
        // MUST PRESERVE backup_path byte-identical, name backup_path in error, and recover cleanly!
        {
            let (dir, dest, bak, tmp) = setup_case("s3_win_restore_fails_backup_preserved");
            let mut ops = ScriptedReplaceOps::new(true, dest.clone(), bak.clone());
            ops.rename_results = vec![
                Some(std::io::ErrorKind::AlreadyExists), // 1st rename(tmp, dest) fails
                Some(std::io::ErrorKind::PermissionDenied), // 2nd rename(tmp, dest) fails
                Some(std::io::ErrorKind::PermissionDenied), // 3rd rename(bak, dest) FAILS!
            ];

            let err = finalize_hcproj_replace_with_ops(&tmp, &dest, &dir, Some(&bak), &mut ops)
                .expect_err("must return explicit recovery error when restore fails");
            let err_msg = format!("{err}");
            assert_eq!(ops.rename_calls, 3);
            assert_eq!(
                ops.backup_remove_calls, 0,
                "GUARANTEED PRESERVATION INVARIANT: backup_path MUST NEVER be removed on restore failure!"
            );
            assert!(ops.sync_dir_calls >= 1, "parent dir must be synced");
            assert!(!dest.exists(), "primary was deleted before second rename");
            assert!(!tmp.exists(), "uncommitted tmp was cleaned up");
            assert!(
                bak.exists(),
                "backup_path MUST remain preserved on disk when restore fails"
            );
            assert_eq!(
                std::fs::read(&bak).unwrap(),
                v1_bytes,
                "preserved backup_path MUST be byte-identical to last-good v1 archive"
            );
            assert!(
                err_msg.contains(&bak.display().to_string()),
                "error message MUST explicitly name persistent backup_path '{}', got: {err_msg}",
                bak.display()
            );
            assert!(
                err_msg.contains("recover_and_open_hcproj"),
                "error message MUST direct recovery via recover_and_open_hcproj, got: {err_msg}"
            );

            // End-to-end recovery via ProjectPackage::recover_and_open_hcproj MUST restore & rebuild!
            let ext_rec = dir.join("ext_recovered");
            let (recovered, report) = ProjectPackage::recover_and_open_hcproj(&dest, &ext_rec)
                .expect("recover_and_open_hcproj must recover preserved backup");
            assert_eq!(report.source, ProjectRecoverySource::RestoredFromBackup);
            assert_eq!(report.recovered_from.as_deref(), Some(bak.as_path()));
            assert_eq!(
                std::fs::read(&dest).unwrap(),
                v1_bytes,
                "recovered primary archive must be byte-identical to last-good v1"
            );
            assert_eq!(recovered.project_name, "Hainbuch_Spannflansch_DN110");
            assert!(recovered.drawing.is_some());
            assert!(ext_rec
                .join("imports")
                .join("Spannhuelse_FaultLab.step")
                .exists());
            let reb = recovered.part.rebuild(0.5);
            assert!(reb.diagnostics.is_empty(), "diags: {:?}", reb.diagnostics);
            assert!(reb.mass_props.volume_mm3 >= expected_flange_vol);
        }

        // --- Scenario 4a: Windows uncertain path_exists(dest) -> Err(Io) BEFORE delete -> backup NEVER deleted ---
        {
            let (dir, dest, bak, tmp) = setup_case("s4a_win_uncertain_initial_probe");
            let mut ops = ScriptedReplaceOps::new(true, dest.clone(), bak.clone());
            ops.rename_results = vec![Some(std::io::ErrorKind::AlreadyExists)];
            ops.path_exists_overrides = vec![Some(Err(std::io::Error::new(
                std::io::ErrorKind::PermissionDenied,
                "injected uncertain metadata I/O error",
            )))];

            let err = finalize_hcproj_replace_with_ops(&tmp, &dest, &dir, Some(&bak), &mut ops)
                .expect_err("must fail closed and preserve backup on uncertain probe");
            assert_eq!(ops.backup_remove_calls, 0);
            assert_eq!(std::fs::read(&bak).unwrap(), v1_bytes);
            assert_eq!(std::fs::read(&dest).unwrap(), v1_bytes);
            assert!(format!("{err}").contains(&bak.display().to_string()));
        }

        // --- Scenario 4b: Windows restore rename returned Ok(()) but post-restore verify returned Err(Io) ---
        {
            let (dir, dest, bak, tmp) = setup_case("s4b_win_uncertain_post_restore_verify");
            let mut ops = ScriptedReplaceOps::new(true, dest.clone(), bak.clone());
            ops.rename_results = vec![
                Some(std::io::ErrorKind::AlreadyExists),
                Some(std::io::ErrorKind::PermissionDenied),
                None, // restore returns Ok(()) without moving bak (suppressed)
            ];
            ops.suppress_real_rename_on_ok_index = Some(2);
            ops.path_exists_overrides = vec![
                None, // initial probe uses real fs -> Ok(true)
                Some(Err(std::io::Error::other(
                    "injected post-restore verification I/O error",
                ))),
            ];

            let err = finalize_hcproj_replace_with_ops(&tmp, &dest, &dir, Some(&bak), &mut ops)
                .expect_err("must preserve backup when post-restore verification fails");
            assert_eq!(ops.backup_remove_calls, 0);
            assert_eq!(std::fs::read(&bak).unwrap(), v1_bytes);
            assert!(format!("{err}").contains(&bak.display().to_string()));
        }

        // --- Scenario 4c: Unix first rename fails AND path_exists(dest) returns Err(Io) -> backup NEVER deleted ---
        {
            let (dir, dest, bak, tmp) = setup_case("s4c_unix_uncertain_probe");
            let mut ops = ScriptedReplaceOps::new(false, dest.clone(), bak.clone());
            ops.rename_results = vec![Some(std::io::ErrorKind::PermissionDenied)];
            ops.path_exists_overrides = vec![Some(Err(std::io::Error::other(
                "injected Unix metadata probe I/O error",
            )))];

            let err = finalize_hcproj_replace_with_ops(&tmp, &dest, &dir, Some(&bak), &mut ops)
                .expect_err("must preserve backup on uncertain Unix state");
            assert_eq!(ops.backup_remove_calls, 0);
            assert_eq!(std::fs::read(&bak).unwrap(), v1_bytes);
            assert!(format!("{err}").contains(&bak.display().to_string()));
        }

        // --- Scenario 4d: Windows remove_file(dest) returns Err(Io) AND path_exists(dest) returns Err(Io) ---
        {
            let (dir, dest, bak, tmp) = setup_case("s4d_win_uncertain_after_remove_err");
            let mut ops = ScriptedReplaceOps::new(true, dest.clone(), bak.clone());
            ops.rename_results = vec![Some(std::io::ErrorKind::AlreadyExists)];
            ops.fail_remove_dest = Some(std::io::ErrorKind::Other);
            ops.path_exists_overrides = vec![
                None, // initial probe -> Ok(true)
                Some(Err(std::io::Error::other(
                    "injected uncertain probe after remove_file error",
                ))),
            ];

            let err = finalize_hcproj_replace_with_ops(&tmp, &dest, &dir, Some(&bak), &mut ops)
                .expect_err("must preserve backup when post-remove state is uncertain");
            assert_eq!(ops.backup_remove_calls, 0);
            assert_eq!(std::fs::read(&bak).unwrap(), v1_bytes);
            assert!(format!("{err}").contains(&bak.display().to_string()));
        }

        // --- Scenario 4e: Windows first rename fails AND dest unexpectedly missing (Ok(false)) ---
        {
            let (dir, dest, bak, tmp) = setup_case("s4e_win_unexpected_missing_dest");
            let mut ops = ScriptedReplaceOps::new(true, dest.clone(), bak.clone());
            ops.rename_results = vec![Some(std::io::ErrorKind::PermissionDenied)];
            ops.path_exists_overrides = vec![Some(Ok(false))];

            let err = finalize_hcproj_replace_with_ops(&tmp, &dest, &dir, Some(&bak), &mut ops)
                .expect_err("must preserve backup if primary is not verified present");
            assert_eq!(ops.backup_remove_calls, 0);
            assert_eq!(std::fs::read(&bak).unwrap(), v1_bytes);
            assert!(format!("{err}").contains(&bak.display().to_string()));
        }

        let _ = std::fs::remove_dir_all(&root);
    }

    #[test]
    fn unicode_allowed_domain_cyrillic_ccc_and_idempotence_audit() {
        // 1. Cyrillic combining marks U+0483..=U+0487 have CCC=230 in UCD 16.0 and must reorder
        //    canonically against CCC=220 (e.g. U+0323 COMBINING DOT BELOW).
        for cp in 0x0483u32..=0x0487u32 {
            let mark = char::from_u32(cp).unwrap();
            assert_eq!(
                canonical_combining_class(mark),
                230,
                "Cyrillic combining mark U+{cp:04X} must have CCC=230"
            );
            let a = format!("\u{0430}{mark}\u{0323}");
            let b = format!("\u{0430}\u{0323}{mark}");
            assert_eq!(
                canonical_collision_key(&a),
                canonical_collision_key(&b),
                "Cyrillic U+{cp:04X} (CCC=230) and U+0323 (CCC=220) must reorder identically"
            );
        }

        // 2. Legitimate international archive segment names inside verified UCD-16 domain pass.
        let valid_segments = [
            "Spannh\u{00FC}lse_Ma\u{00DF}.step", // German Latin-1
            "Pi\u{00E8}ce_\u{00E9}talon.step",   // French Latin-1
            "\u{0141}\u{00F3}d\u{017A}_cz\u{0119}\u{015B}\u{0107}.step", // Polish Latin Ext-A
            "Ti\u{1EBF}ng_Vi\u{1EC7}t.step",     // Vietnamese Latin Ext Additional
            "\u{03A6}\u{03BB}\u{03AC}\u{03BD}\u{03C4}\u{03B6}\u{03B1}.step", // Greek
            "\u{0412}\u{0442}\u{0443}\u{043B}\u{043A}\u{0430}_65.step", // Cyrillic
            "\u{30AF}\u{30E9}\u{30F3}\u{30D7}_\u{30AC}.step", // Japanese Katakana
            "\u{CC99}_\u{AC00}\u{ACF5}.step",    // Korean Hangul
            "\u{5939}\u{5177}_65.step",          // CJK Unified Ideographs
            "Resistor_10\u{2126}_300\u{212A}_5\u{212B}.step", // Engineering symbols
        ];
        for seg in valid_segments {
            assert!(
                validate_archive_segment(seg).is_ok(),
                "verified international filename '{seg}' must remain accepted"
            );
        }

        // 3. Out-of-domain Unicode scalars (where zero-dep table lacks full UCD NFD/CCC/casefold)
        //    MUST be rejected fail-closed by validate_archive_segment.
        let rejected_out_of_domain = [
            ("greek_ext_1f00", "\u{1F00}lpha.step"),
            ("greek_ext_1f80", "\u{1F80}lpha.step"),
            ("hebrew_letter", "\u{05D0}.step"),
            ("hebrew_combining", "a\u{05B0}.step"),
            ("arabic_letter", "\u{0627}.step"),
            ("arabic_combining", "a\u{0653}.step"),
            ("devanagari", "\u{0915}.step"),
            ("cjk_compat_f900", "\u{F900}.step"),
            ("cjk_compat_supp", "\u{2F800}.step"),
            ("comb_ext_1ab0", "a\u{1AB0}.step"),
            ("comb_supp_1dc0", "a\u{1DC0}.step"),
            ("comb_half_fe20", "a\u{FE20}.step"),
            ("ligature_fb01", "\u{FB01}lange.step"),
            ("fullwidth_ff21", "\u{FF21}.step"),
        ];
        for (label, seg) in rejected_out_of_domain {
            let err = validate_archive_segment(seg).expect_err(&format!(
                "case '{label}' must reject out-of-domain scalar '{seg}'"
            ));
            assert!(
                err.contains("Nicht verifiziertes Unicode-Zeichen"),
                "expected explicit out-of-domain Unicode diagnostic for '{label}', got: {err}"
            );
        }

        // 4. Exhaustive idempotence check over ALL 34,157 allowed Unicode scalars in Rust directly:
        //    canonical_collision_key(canonical_collision_key(c)) == canonical_collision_key(c)
        let mut allowed_count = 0usize;
        for cp in 0u32..=0x10_FFFFu32 {
            let Some(c) = char::from_u32(cp) else {
                continue;
            };
            if !is_allowed_archive_unicode_char(c) || is_forbidden_control_or_bidi_char(c) {
                continue;
            }
            allowed_count += 1;
            let s = c.to_string();
            let once = canonical_collision_key(&s);
            let twice = canonical_collision_key(&once);
            assert_eq!(
                once, twice,
                "canonical_collision_key must be idempotent on U+{cp:04X}: once={once:?}, twice={twice:?}"
            );
        }
        assert_eq!(
            allowed_count, 34_157,
            "verified UCD-16 allowed archive scalar domain count must match audited 34,157"
        );
    }

    #[cfg(unix)]
    #[test]
    fn v19_13_hcproj_rejects_grandparent_and_nondir_ancestors_and_verifies_pinned_chain() {
        use std::os::unix::fs::symlink;

        let root = std::env::temp_dir().join(format!(
            "hainbuch_hcproj_deep_ancestor_toctou_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&root);
        let victim = root.join("victim");
        let victim_child = victim.join("real_child");
        std::fs::create_dir_all(&victim_child).unwrap();

        let step_src = root.join("deep.step");
        std::fs::write(&step_src, b"ISO-10303-21;\nEND-ISO-10303-21;\n").unwrap();
        let mut part = PartDocument::empty("DeepAncestorTest");
        part.push_feature(
            "Imported",
            FeatureKind::ImportedStep {
                path: step_src.clone(),
            },
        );
        let archive = root.join("deep.hcproj");
        ProjectPackage::from_part(part, None, None)
            .save_hcproj(&archive)
            .expect("save archive");

        let link_gp = root.join("link_gp");
        symlink(&victim, &link_gp).unwrap();

        // Case 1: Grandparent symlink where immediate parent `real_child` EXISTS inside symlink target
        let gp_extract = link_gp.join("real_child").join("extract_out");
        let err1 = ProjectPackage::open_hcproj(&archive, &gp_extract)
            .expect_err("grandparent symlink MUST be rejected even when immediate parent exists");
        assert!(format!("{err1}").contains("Symlink"), "got: {err1}");
        assert!(
            !victim_child.join("extract_out").exists(),
            "victim_child MUST remain untouched"
        );

        // Case 2: Great-grandparent symlink with existing child + missing intermediate parent
        let ggp_extract = link_gp
            .join("real_child")
            .join("missing_mid")
            .join("extract_out");
        let err2 = ProjectPackage::open_hcproj(&archive, &ggp_extract)
            .expect_err("great-grandparent symlink MUST be rejected before creating missing_mid");
        assert!(format!("{err2}").contains("Symlink"), "got: {err2}");
        assert!(
            !victim_child.join("missing_mid").exists(),
            "victim_child/missing_mid MUST NOT be created"
        );

        // Case 3: Regular file used as ancestor component
        let reg_file = root.join("not_a_dir");
        std::fs::write(&reg_file, b"REGULAR_FILE").unwrap();
        let err3 = ProjectPackage::open_hcproj(&archive, &reg_file.join("mid").join("out"))
            .expect_err("regular-file ancestor MUST be rejected");
        assert!(
            format!("{err3}").contains("kein Verzeichnis"),
            "got: {err3}"
        );

        // Case 4: Pinned dirfd identity check detects post-pin swap of a directory component
        use std::os::fd::AsFd;
        let pinned_target = root.join("swappable_dir");
        std::fs::create_dir_all(&pinned_target).unwrap();
        let pinned_fd = unix_dirfd::open_dir_pinned_root(&pinned_target).unwrap();
        let (p_dev, p_ino, p_mode) = unix_dirfd::fstat_fd(pinned_fd.as_fd()).unwrap();
        assert!(unix_dirfd::mode_is_dir(p_mode));
        assert!(verify_pinned_dir_fd_identity(
            &pinned_target,
            (p_dev, p_ino),
            "Extraktionsverzeichnis"
        )
        .is_ok());

        // Swap pinned_target with a brand-new directory (different inode) -> MUST fail!
        let moved_aside = root.join("swappable_dir_old");
        std::fs::rename(&pinned_target, &moved_aside).unwrap();
        std::fs::create_dir(&pinned_target).unwrap();
        let err_swap =
            verify_pinned_dir_fd_identity(&pinned_target, (p_dev, p_ino), "Extraktionsverzeichnis")
                .expect_err("verify_pinned_dir_fd_identity MUST detect directory inode swap");
        assert!(
            format!("{err_swap}").contains("ausgetauscht"),
            "got: {err_swap}"
        );

        // Swap pinned_target with a symlink -> MUST fail with ELOOP / Symlink!
        std::fs::remove_dir(&pinned_target).unwrap();
        symlink(&victim, &pinned_target).unwrap();
        let err_symlink =
            verify_pinned_dir_fd_identity(&pinned_target, (p_dev, p_ino), "Extraktionsverzeichnis")
                .expect_err(
                    "verify_pinned_dir_fd_identity MUST reject directory swapped to symlink",
                );
        assert!(
            format!("{err_symlink}").contains("Symlink"),
            "got: {err_symlink}"
        );

        let _ = std::fs::remove_dir_all(&root);
    }

    #[cfg(unix)]
    #[test]
    fn unix_dirfd_primitives_enforce_nofollow_cloexec_eintr_and_reject_invalid_segments() {
        use std::os::fd::AsFd;
        use std::os::unix::fs::symlink;

        let root = std::env::temp_dir().join(format!(
            "hainbuch_unix_dirfd_primitives_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&root);
        std::fs::create_dir_all(&root).unwrap();

        // 1. open_dir_pinned_root succeeds through temp_dir (/var/folders/... on macOS) and pins FD
        let root_fd = unix_dirfd::open_dir_pinned_root(&root).expect("pin root dir");
        let (r_dev, r_ino, r_mode) = unix_dirfd::fstat_fd(root_fd.as_fd()).expect("fstat root_fd");
        assert!(unix_dirfd::mode_is_dir(r_mode));
        assert!(r_ino != 0 || r_dev != 0);
        unix_dirfd::fsync_fd(root_fd.as_fd()).expect("fsync root_fd");

        // 2. Nested symlink literally named "tmp" MUST be rejected (only exact top-level /tmp on macOS)
        let victim = root.join("victim");
        std::fs::create_dir(&victim).unwrap();
        let nested_tmp_link = root.join("tmp");
        symlink(&victim, &nested_tmp_link).unwrap();
        let nested_err = unix_dirfd::open_dir_pinned_root(&nested_tmp_link)
            .expect_err("nested 'tmp' symlink MUST fail with ELOOP");
        assert!(
            unix_dirfd::is_eloop(&nested_err),
            "expected ELOOP on nested tmp symlink, got: {nested_err:?}"
        );

        // 3. open_or_create_subdir_pinned creates missing subdir, re-opens existing, rejects symlink & file
        let sub_fd =
            unix_dirfd::open_or_create_subdir_pinned(root_fd.as_fd(), "assets").expect("mkdirat");
        let (s_dev, s_ino, s_mode) = unix_dirfd::fstat_fd(sub_fd.as_fd()).expect("fstat sub");
        assert!(unix_dirfd::mode_is_dir(s_mode));
        let sub_fd_again = unix_dirfd::open_or_create_subdir_pinned(root_fd.as_fd(), "assets")
            .expect("reopen existing subdir");
        let (s2_dev, s2_ino, _) = unix_dirfd::fstat_fd(sub_fd_again.as_fd()).unwrap();
        assert_eq!((s_dev, s_ino), (s2_dev, s2_ino));

        let sym_sub_err = unix_dirfd::open_or_create_subdir_pinned(root_fd.as_fd(), "tmp")
            .expect_err("open_or_create_subdir_pinned MUST reject symlink with ELOOP");
        assert!(
            unix_dirfd::is_eloop(&sym_sub_err),
            "expected ELOOP, got: {sym_sub_err:?}"
        );

        // 4. create_exclusive_file_in_dir, fsync_fd, rename_in_dir, unlink_in_dir
        let mut f = unix_dirfd::create_exclusive_file_in_dir(sub_fd.as_fd(), "part.tmp")
            .expect("create exclusive");
        f.write_all(b"CAD_PAYLOAD").unwrap();
        unix_dirfd::fsync_fd(f.as_fd()).expect("fsync file");
        drop(f);

        // Exclusive create rejects already-existing file
        let dup_err = unix_dirfd::create_exclusive_file_in_dir(sub_fd.as_fd(), "part.tmp")
            .expect_err("O_EXCL must reject existing file");
        assert_eq!(dup_err.kind(), std::io::ErrorKind::AlreadyExists);

        // Pre-existing regular file rejected by open_or_create_subdir_pinned with ENOTDIR
        let notdir_err = unix_dirfd::open_or_create_subdir_pinned(sub_fd.as_fd(), "part.tmp")
            .expect_err("regular file must fail O_DIRECTORY");
        assert!(
            unix_dirfd::is_enotdir(&notdir_err),
            "expected ENOTDIR, got: {notdir_err:?}"
        );

        // rename_in_dir & unlink_in_dir
        unix_dirfd::rename_in_dir(sub_fd.as_fd(), "part.tmp", "part.step").expect("renameat");
        let (_, _, f_mode, f_size) =
            unix_dirfd::fstatat_nofollow_in_dir(sub_fd.as_fd(), "part.step").expect("fstatat");
        assert!(unix_dirfd::mode_is_reg(f_mode));
        assert_eq!(f_size, 11);
        unix_dirfd::unlink_in_dir(sub_fd.as_fd(), "part.step").expect("unlinkat");
        assert_eq!(
            unix_dirfd::fstatat_nofollow_in_dir(sub_fd.as_fd(), "part.step")
                .unwrap_err()
                .kind(),
            std::io::ErrorKind::NotFound
        );

        // 5. Invalid single segments (empty, '.', '..', '/', interior NUL) rejected fail-closed
        for bad in ["", ".", "..", "a/b", "bad\0name"] {
            assert_eq!(
                unix_dirfd::open_or_create_subdir_pinned(root_fd.as_fd(), bad)
                    .unwrap_err()
                    .kind(),
                std::io::ErrorKind::InvalidInput,
                "open_or_create_subdir_pinned must reject '{bad:?}'"
            );
            assert_eq!(
                unix_dirfd::create_exclusive_file_in_dir(root_fd.as_fd(), bad)
                    .unwrap_err()
                    .kind(),
                std::io::ErrorKind::InvalidInput,
                "create_exclusive_file_in_dir must reject '{bad:?}'"
            );
            assert_eq!(
                unix_dirfd::unlink_in_dir(root_fd.as_fd(), bad)
                    .unwrap_err()
                    .kind(),
                std::io::ErrorKind::InvalidInput,
                "unlink_in_dir must reject '{bad:?}'"
            );
        }

        // 6. Parent '..' in open_dir_pinned_root rejected fail-closed
        assert_eq!(
            unix_dirfd::open_dir_pinned_root(&root.join("assets").join(".."))
                .unwrap_err()
                .kind(),
            std::io::ErrorKind::InvalidInput
        );

        let _ = std::fs::remove_dir_all(&root);
    }
}
