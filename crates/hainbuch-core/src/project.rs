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
    /// Workspace directory where embedded external imports were extracted (if opened from `.hcproj`).
    pub extracted_dir: Option<PathBuf>,
}

struct ValidatedProjectArchive {
    project_name: String,
    part: PartDocument,
    drawing: Option<DrawingDocument>,
    assembly: Option<AssemblyDocument>,
    revisions: Vec<DrawingRevisionEntry>,
    imports_to_extract: Vec<(String, Vec<u8>)>,
}

impl ProjectPackage {
    pub fn from_part(
        part: PartDocument,
        drawing: Option<DrawingDocument>,
        assembly: Option<AssemblyDocument>,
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
            extracted_dir: None,
        }
    }

    /// Returns the deterministic sibling backup path used during crash-safe replacement of `path`.
    pub fn backup_path_for(path: &Path) -> PathBuf {
        let stem = path
            .file_name()
            .and_then(|n| n.to_str())
            .filter(|s| !s.is_empty())
            .unwrap_or("project");
        path.with_file_name(format!(".{stem}.bak"))
    }

    /// Saves a self-contained portable `.hcproj` ZIP archive, embedding raw bytes of every
    /// referenced `ImportedStep` file under `imports/` so moving/deleting source files or opening
    /// on another Windows/macOS/Linux PC never breaks external geometry references.
    ///
    /// Uses exclusive `create_new` sibling staging, full `sync_all()` durability barriers,
    /// durable pre-replacement backup preservation, and parent directory sync so pre-planted
    /// `.tmp` symlinks cannot redirect writes and mid-write failures never corrupt an existing
    /// `.hcproj` archive.
    pub fn save_hcproj(&self, path: &Path) -> Result<ProjectManifest, CoreError> {
        let stem = path
            .file_name()
            .and_then(|n| n.to_str())
            .filter(|s| !s.is_empty() && *s != "." && *s != "..")
            .ok_or_else(|| {
                CoreError::InvalidDocument(format!(
                    "Ungueltiger .hcproj Zielpfad ohne Dateinamen: '{}'",
                    path.display()
                ))
            })?;

        // Refuse to write over a pre-existing symlink or non-regular target (directory/FIFO).
        match std::fs::symlink_metadata(path) {
            Ok(meta) => {
                if meta.file_type().is_symlink() {
                    return Err(CoreError::InvalidDocument(format!(
                        ".hcproj Speicherziel ist ein Symlink und wird abgelehnt: '{}'",
                        path.display()
                    )));
                }
                if !meta.file_type().is_file() {
                    return Err(CoreError::InvalidDocument(format!(
                        ".hcproj Speicherziel ist keine regulaere Datei: '{}'",
                        path.display()
                    )));
                }
            }
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
            Err(e) => return Err(e.into()),
        }

        let mut entries: Vec<(String, Vec<u8>)> = Vec::new();
        let mut inventory: BTreeMap<String, String> = BTreeMap::new();

        let mut portable_part = self.part.clone();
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
        atomic_write_hcproj_with_backup(path, stem, &zip_bytes)?;
        Ok(manifest)
    }

    /// Opens a `.hcproj` archive strictly fail-closed:
    /// 1. Reads the archive through a bounded regular-file reader (rejecting symlinks/FIFOs/size races).
    /// 2. Validates the entire ZIP structure, entry modes, cross-platform case/Unicode canonical
    ///    uniqueness, Windows/POSIX path safety, `manifest.json`, complete SHA-256 inventory, AND
    ///    all JSON payloads (`part.hcad`, `drawing.hcdrw`, `assembly.hcasm`, `revisions.json`)
    ///    strictly in memory BEFORE creating any directory or writing a single byte to `extract_dir`.
    /// 3. Verifies `extract_dir` and target subpaths via `symlink_metadata` (never following host
    ///    symlinks) and extracts embedded STEP imports atomically.
    pub fn open_hcproj(path: &Path, extract_dir: &Path) -> Result<Self, CoreError> {
        let raw = read_regular_file_bounded(path, MAX_ARCHIVE_FILE_BYTES, ".hcproj Archiv")?;
        let validated = validate_hcproj_bytes_in_memory(&raw, extract_dir)?;
        extract_verified_imports_safely(extract_dir, &validated.imports_to_extract)?;
        Ok(Self {
            project_name: validated.project_name,
            part: validated.part,
            drawing: validated.drawing,
            assembly: validated.assembly,
            revisions: validated.revisions,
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
        let primary_err = match std::fs::symlink_metadata(path) {
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => Some(CoreError::Io(e)),
            Err(e) => return Err(e.into()),
            Ok(meta) => {
                if meta.file_type().is_symlink() {
                    return Err(CoreError::InvalidDocument(format!(
                        ".hcproj Archiv: Symlink abgelehnt ('{}')",
                        path.display()
                    )));
                }
                if !meta.file_type().is_file() {
                    return Err(CoreError::InvalidDocument(format!(
                        ".hcproj Archiv: Keine regulaere Datei ('{}')",
                        path.display()
                    )));
                }
                let raw =
                    read_regular_file_bounded(path, MAX_ARCHIVE_FILE_BYTES, ".hcproj Archiv")?;
                if raw.is_empty() {
                    Some(CoreError::InvalidDocument(
                        "Datei ist leer (0 Bytes, moeglicher Schreibabbruch)".into(),
                    ))
                } else {
                    match validate_hcproj_bytes_in_memory(&raw, extract_dir) {
                        Ok(validated) => {
                            extract_verified_imports_safely(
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
        match std::fs::symlink_metadata(&backup_path) {
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Err(original_err),
            Err(e) => return Err(e.into()),
            Ok(meta) => {
                if meta.file_type().is_symlink() || !meta.file_type().is_file() {
                    return Err(CoreError::InvalidDocument(format!(
                        ".hcproj Backup ist keine regulaere Datei (Symlink/Spezialdatei abgelehnt): '{}'",
                        backup_path.display()
                    )));
                }
            }
        }

        let backup_raw = read_regular_file_bounded(
            &backup_path,
            MAX_ARCHIVE_FILE_BYTES,
            ".hcproj Backup-Archiv",
        )?;
        let validated = validate_hcproj_bytes_in_memory(&backup_raw, extract_dir)?;
        // Validate and extract into extract_dir before mutating primary path on disk.
        extract_verified_imports_safely(extract_dir, &validated.imports_to_extract)?;

        let stem = path
            .file_name()
            .and_then(|n| n.to_str())
            .filter(|s| !s.is_empty() && *s != "." && *s != "..")
            .ok_or_else(|| {
                CoreError::InvalidDocument(format!(
                    "Ungueltiger .hcproj Zielpfad fuer Wiederherstellung: '{}'",
                    path.display()
                ))
            })?;
        atomic_write_file_durable(path, stem, &backup_raw)?;
        let removed_stale_backup = remove_stale_backup_if_regular(path);
        let cleaned_temp_files = cleanup_stale_sibling_temps(path);

        let pkg = Self {
            project_name: validated.project_name,
            part: validated.part,
            drawing: validated.drawing,
            assembly: validated.assembly,
            revisions: validated.revisions,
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

fn sync_dir_best_effort(dir: &Path) {
    #[cfg(unix)]
    {
        if let Ok(d) = std::fs::File::open(dir) {
            let _ = d.sync_all();
        }
    }
    #[cfg(not(unix))]
    {
        let _ = dir;
    }
}

fn create_exclusive_sibling_file(
    parent: &Path,
    stem: &str,
    suffix: &str,
) -> Result<(PathBuf, std::fs::File), CoreError> {
    let pid = std::process::id();
    for _ in 0..64 {
        let nonce = next_unique_nonce();
        let candidate = parent.join(format!(".{stem}.{pid}.{nonce:016x}.{suffix}"));
        match std::fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&candidate)
        {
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

fn write_and_sync_exclusive_file(
    parent: &Path,
    stem: &str,
    suffix: &str,
    bytes: &[u8],
) -> Result<PathBuf, CoreError> {
    let (tmp_path, mut tmp_file) = create_exclusive_sibling_file(parent, stem, suffix)?;
    let write_res: Result<(), CoreError> = (|| {
        tmp_file.write_all(bytes)?;
        tmp_file.flush()?;
        tmp_file.sync_all()?;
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

fn replace_file_cross_platform(
    src_tmp: &Path,
    dest: &Path,
    rollback_backup: Option<&Path>,
) -> Result<(), CoreError> {
    match std::fs::rename(src_tmp, dest) {
        Ok(()) => Ok(()),
        Err(first_err) => {
            #[cfg(windows)]
            {
                if dest.exists() {
                    std::fs::remove_file(dest)?;
                    if let Err(second_err) = std::fs::rename(src_tmp, dest) {
                        if let Some(bak) = rollback_backup {
                            let _ = std::fs::rename(bak, dest);
                        }
                        let _ = std::fs::remove_file(src_tmp);
                        return Err(CoreError::Io(second_err));
                    }
                    return Ok(());
                }
                let _ = rollback_backup;
                let _ = std::fs::remove_file(src_tmp);
                Err(CoreError::Io(first_err))
            }
            #[cfg(not(windows))]
            {
                let _ = rollback_backup;
                let _ = std::fs::remove_file(src_tmp);
                Err(CoreError::Io(first_err))
            }
        }
    }
}

fn atomic_write_file_durable(path: &Path, stem: &str, bytes: &[u8]) -> Result<(), CoreError> {
    let parent = parent_dir_for(path);
    if !parent.exists() {
        std::fs::create_dir_all(parent)?;
    }
    let tmp_path = write_and_sync_exclusive_file(parent, stem, "tmp", bytes)?;
    replace_file_cross_platform(&tmp_path, path, None)?;
    sync_dir_best_effort(parent);
    Ok(())
}

fn create_durable_backup_copy(
    existing_primary: &Path,
    backup_path: &Path,
    parent: &Path,
    stem: &str,
) -> Result<(), CoreError> {
    // Reject a pre-planted symlink at the backup path.
    match std::fs::symlink_metadata(backup_path) {
        Ok(meta) => {
            if meta.file_type().is_symlink() || !meta.file_type().is_file() {
                return Err(CoreError::InvalidDocument(format!(
                    ".hcproj Backup-Pfad ist ein Symlink oder keine regulaere Datei: '{}'",
                    backup_path.display()
                )));
            }
        }
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
        Err(e) => return Err(e.into()),
    }

    let mut src_file = open_verified_regular_file(existing_primary, ".hcproj Bestandsdatei")?;
    let expected_len = src_file.metadata()?.len();
    let (bak_tmp, mut bak_file) = create_exclusive_sibling_file(parent, stem, "bak.tmp")?;
    let copy_res: Result<(), CoreError> = (|| {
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
    replace_file_cross_platform(&bak_tmp, backup_path, None)?;
    sync_dir_best_effort(parent);
    Ok(())
}

fn atomic_write_hcproj_with_backup(
    path: &Path,
    stem: &str,
    zip_bytes: &[u8],
) -> Result<(), CoreError> {
    let parent = parent_dir_for(path);
    if !parent.exists() {
        std::fs::create_dir_all(parent)?;
    }

    // 1. Write and durably fsync the new archive into an exclusive sibling temp file.
    let tmp_path = write_and_sync_exclusive_file(parent, stem, "tmp", zip_bytes)?;

    // 2. If a primary file already exists, stage a durable backup copy before replacement.
    let backup_path = ProjectPackage::backup_path_for(path);
    let created_backup = match std::fs::symlink_metadata(path) {
        Ok(meta) => {
            if meta.file_type().is_symlink() || !meta.file_type().is_file() {
                let _ = std::fs::remove_file(&tmp_path);
                return Err(CoreError::InvalidDocument(format!(
                    ".hcproj Speicherziel ist ein Symlink oder keine regulaere Datei: '{}'",
                    path.display()
                )));
            }
            if let Err(err) = create_durable_backup_copy(path, &backup_path, parent, stem) {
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

    // 3. Atomically replace the target (with Windows rollback onto backup_path if needed).
    let backup_ref = created_backup.then_some(backup_path.as_path());
    if let Err(err) = replace_file_cross_platform(&tmp_path, path, backup_ref) {
        if created_backup {
            // Primary remained untouched (or was rolled back on Windows); remove transient backup.
            let _ = std::fs::remove_file(&backup_path);
        }
        return Err(err);
    }
    sync_dir_best_effort(parent);

    // 4. Primary is durably committed; clean up the transient replacement backup.
    if created_backup {
        let _ = std::fs::remove_file(&backup_path);
        sync_dir_best_effort(parent);
    }
    Ok(())
}

#[cfg(unix)]
fn unix_nofollow_nonblock_flags() -> i32 {
    #[cfg(any(
        target_os = "macos",
        target_os = "ios",
        target_os = "freebsd",
        target_os = "openbsd",
        target_os = "netbsd",
        target_os = "dragonfly"
    ))]
    {
        // POSIX/BSD O_NONBLOCK (0x0004) | O_NOFOLLOW (0x0100)
        0x0004 | 0x0100
    }
    #[cfg(all(target_os = "linux", any(target_arch = "x86_64", target_arch = "x86")))]
    {
        // Linux x86/x86_64 O_NONBLOCK (0o4000) | O_NOFOLLOW (0o400000)
        0x0800 | 0x20000
    }
    #[cfg(all(target_os = "linux", any(target_arch = "aarch64", target_arch = "arm")))]
    {
        // Linux ARM/AArch64 O_NONBLOCK (0o4000) | O_NOFOLLOW (0o100000)
        0x0800 | 0x10000
    }
    #[cfg(not(any(
        target_os = "macos",
        target_os = "ios",
        target_os = "freebsd",
        target_os = "openbsd",
        target_os = "netbsd",
        target_os = "dragonfly",
        all(target_os = "linux", any(target_arch = "x86_64", target_arch = "x86")),
        all(target_os = "linux", any(target_arch = "aarch64", target_arch = "arm"))
    )))]
    {
        0
    }
}

fn open_verified_regular_file(
    path: &Path,
    context_label: &str,
) -> Result<std::fs::File, CoreError> {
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
    #[cfg(unix)]
    let file = {
        use std::os::unix::fs::OpenOptionsExt;
        let flags = unix_nofollow_nonblock_flags();
        let mut opts = std::fs::OpenOptions::new();
        opts.read(true);
        if flags != 0 {
            opts.custom_flags(flags);
        }
        opts.open(path).map_err(|e| {
            // ELOOP on O_NOFOLLOW signals a symlink swapped in between lstat and open(2).
            if e.raw_os_error() == Some(62) || e.raw_os_error() == Some(40) {
                CoreError::InvalidDocument(format!(
                    "{context_label}: Symlink-Austausch (O_NOFOLLOW TOCTOU) beim Oeffnen abgelehnt: '{}'",
                    path.display()
                ))
            } else {
                CoreError::Io(e)
            }
        })?
    };
    #[cfg(not(unix))]
    let file = std::fs::File::open(path)?;
    let fmeta = file.metadata()?;
    if !fmeta.file_type().is_file() {
        return Err(CoreError::InvalidDocument(format!(
            "{context_label}: Geoeffnete Datei ist keine regulaere Datei: '{}'",
            path.display()
        )));
    }
    #[cfg(unix)]
    {
        use std::os::unix::fs::MetadataExt;
        if lmeta.dev() != fmeta.dev() || lmeta.ino() != fmeta.ino() {
            return Err(CoreError::InvalidDocument(format!(
                "{context_label}: Dateiaustausch (TOCTOU) beim Oeffnen erkannt: '{}'",
                path.display()
            )));
        }
    }
    Ok(file)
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

fn cleanup_stale_sibling_temps(path: &Path) -> Vec<PathBuf> {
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
    let Ok(rd) = std::fs::read_dir(parent) else {
        return cleaned;
    };
    for ent in rd.flatten() {
        let fname = ent.file_name();
        let Some(name_str) = fname.to_str() else {
            continue;
        };
        if name_str.starts_with(&prefix) && name_str.ends_with(".tmp") {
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
    cleaned.sort();
    cleaned
}

fn remove_stale_backup_if_regular(path: &Path) -> bool {
    let backup_path = ProjectPackage::backup_path_for(path);
    if let Ok(meta) = std::fs::symlink_metadata(&backup_path) {
        if !meta.file_type().is_symlink() && meta.file_type().is_file() {
            return std::fs::remove_file(&backup_path).is_ok();
        }
    }
    false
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
    let manifest: ProjectManifest = serde_json::from_slice(manifest_bytes)?;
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
            imports_to_extract.push((fname.to_string(), bytes.clone()));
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
        serde_json::from_slice::<Vec<DrawingRevisionEntry>>(b).map_err(|e| {
            CoreError::InvalidDocument(format!(
                "Ungueltiger Revisionsverlauf 'history/revisions.json': {e}"
            ))
        })?
    } else {
        Vec::new()
    };

    Ok(ValidatedProjectArchive {
        project_name: manifest.project_name,
        part,
        drawing,
        assembly,
        revisions,
        imports_to_extract,
    })
}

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

fn is_os_root_system_symlink(p: &Path) -> bool {
    #[cfg(target_os = "macos")]
    {
        matches!(p.to_str(), Some("/tmp" | "/var" | "/etc"))
    }
    #[cfg(not(target_os = "macos"))]
    {
        let _ = p;
        false
    }
}

/// Checks that neither the immediate parent directory nor the deepest existing ancestor of
/// `extract_dir` (excluding macOS root system symlinks `/tmp`, `/var`, `/etc`) is a symlink,
/// preventing `create_dir_all` or nested extraction from escaping through a symlinked parent dir.
fn verify_extract_parent_not_symlink(extract_dir: &Path) -> Result<(), CoreError> {
    if let Some(parent) = extract_dir.parent().filter(|p| !p.as_os_str().is_empty()) {
        if !is_os_root_system_symlink(parent) {
            match std::fs::symlink_metadata(parent) {
                Ok(meta) => {
                    if meta.file_type().is_symlink() {
                        return Err(CoreError::InvalidDocument(format!(
                            "Uebergeordnetes Extraktionsverzeichnis ist ein Symlink und wird abgelehnt: '{}'",
                            parent.display()
                        )));
                    }
                    if !meta.file_type().is_dir() {
                        return Err(CoreError::InvalidDocument(format!(
                            "Uebergeordnetes Extraktionsverzeichnis ist kein Verzeichnis: '{}'",
                            parent.display()
                        )));
                    }
                }
                Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
                    // Walk upward to the deepest existing ancestor that `create_dir_all` would
                    // traverse, rejecting a symlinked parent component before creating any dir.
                    let mut cur = parent.parent();
                    while let Some(anc) = cur {
                        if anc.as_os_str().is_empty() {
                            break;
                        }
                        match std::fs::symlink_metadata(anc) {
                            Ok(meta) => {
                                if meta.file_type().is_symlink() && !is_os_root_system_symlink(anc)
                                {
                                    return Err(CoreError::InvalidDocument(format!(
                                        "Vorhandenes uebergeordnetes Extraktionsverzeichnis ist ein Symlink und wird abgelehnt: '{}'",
                                        anc.display()
                                    )));
                                }
                                break;
                            }
                            Err(err) if err.kind() == std::io::ErrorKind::NotFound => {
                                cur = anc.parent();
                            }
                            Err(err) => return Err(err.into()),
                        }
                    }
                }
                Err(e) => return Err(e.into()),
            }
        }
    }
    Ok(())
}

/// Extracts pre-validated embedded imports into `extract_dir/imports/` without ever following
/// symlinks at `extract_dir`, its immediate/deepest existing parent, `extract_dir/imports`, or
/// any target filename. Performs a full pre-flight check before creating any directory or writing
/// any byte, and stages writes via exclusive `create_new` temp files + `sync_all()` + atomic rename.
fn extract_verified_imports_safely(
    extract_dir: &Path,
    imports: &[(String, Vec<u8>)],
) -> Result<(), CoreError> {
    // 1. Pre-flight check on parent, extract_dir, extract_dir/imports, and EVERY target file BEFORE writing.
    verify_extract_parent_not_symlink(extract_dir)?;
    let extract_existed = verify_path_not_symlink_dir(extract_dir, "Extraktionsverzeichnis")?;
    let imp_dir = extract_dir.join("imports");
    let imp_dir_existed = if !imports.is_empty() && extract_existed {
        let exists = verify_path_not_symlink_dir(&imp_dir, "Import-Extraktionsverzeichnis")?;
        if exists {
            for (fname, _) in imports {
                verify_target_not_symlink_file(&imp_dir.join(fname), "Import-Zieldatei")?;
            }
        }
        exists
    } else {
        false
    };

    // 2. Create extract_dir (if needed) and pin its directory identity on Unix.
    if !extract_existed {
        std::fs::create_dir_all(extract_dir)?;
    }
    let _ = verify_path_not_symlink_dir(extract_dir, "Extraktionsverzeichnis")?;
    #[cfg(unix)]
    let extract_dir_id = {
        use std::os::unix::fs::MetadataExt;
        let m = std::fs::symlink_metadata(extract_dir)?;
        (m.dev(), m.ino())
    };

    if imports.is_empty() {
        return Ok(());
    }

    // 3. Create extract_dir/imports (if needed) and re-verify neither extract_dir nor imp_dir was swapped.
    if !imp_dir_existed {
        match std::fs::create_dir(&imp_dir) {
            Ok(()) => {}
            Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => {}
            Err(e) => return Err(e.into()),
        }
    }
    #[cfg(unix)]
    {
        use std::os::unix::fs::MetadataExt;
        let cur_ext = std::fs::symlink_metadata(extract_dir)?;
        if cur_ext.file_type().is_symlink()
            || !cur_ext.file_type().is_dir()
            || (cur_ext.dev(), cur_ext.ino()) != extract_dir_id
        {
            return Err(CoreError::InvalidDocument(format!(
                "Extraktionsverzeichnis wurde waehrend der Vorbereitung ausgetauscht: '{}'",
                extract_dir.display()
            )));
        }
    }
    let _ = verify_path_not_symlink_dir(&imp_dir, "Import-Extraktionsverzeichnis")?;
    #[cfg(unix)]
    let imp_dir_id = {
        use std::os::unix::fs::MetadataExt;
        let m = std::fs::symlink_metadata(&imp_dir)?;
        (m.dev(), m.ino())
    };

    // 4. Stage every import file into exclusive temp files first; clean up all on any failure.
    let mut staged: Vec<(PathBuf, PathBuf)> = Vec::with_capacity(imports.len());
    for (fname, bytes) in imports {
        let dest = imp_dir.join(fname);
        if let Err(err) = verify_target_not_symlink_file(&dest, "Import-Zieldatei") {
            for (tmp, _) in &staged {
                let _ = std::fs::remove_file(tmp);
            }
            return Err(err);
        }
        match write_and_sync_exclusive_file(&imp_dir, "hcproj_extract", "tmp", bytes) {
            Ok(tmp_path) => staged.push((tmp_path, dest)),
            Err(err) => {
                for (tmp, _) in &staged {
                    let _ = std::fs::remove_file(tmp);
                }
                return Err(err);
            }
        }
    }

    // 5. Re-verify BOTH extract_dir and imp_dir identities & targets, then commit staged files atomically.
    #[cfg(unix)]
    {
        use std::os::unix::fs::MetadataExt;
        let cur_ext = std::fs::symlink_metadata(extract_dir)?;
        let cur = std::fs::symlink_metadata(&imp_dir)?;
        if cur_ext.file_type().is_symlink()
            || !cur_ext.file_type().is_dir()
            || (cur_ext.dev(), cur_ext.ino()) != extract_dir_id
            || cur.file_type().is_symlink()
            || !cur.file_type().is_dir()
            || (cur.dev(), cur.ino()) != imp_dir_id
        {
            for (tmp, _) in &staged {
                let _ = std::fs::remove_file(tmp);
            }
            return Err(CoreError::InvalidDocument(format!(
                "Import-Extraktionsverzeichnis wurde waehrend der Extraktion ausgetauscht: '{}'",
                imp_dir.display()
            )));
        }
    }
    for idx in 0..staged.len() {
        let (ref tmp_path, ref dest_path) = staged[idx];
        let commit_res = verify_target_not_symlink_file(dest_path, "Import-Zieldatei")
            .and_then(|()| replace_file_cross_platform(tmp_path, dest_path, None));
        if let Err(err) = commit_res {
            for (rem_tmp, _) in staged.iter().skip(idx) {
                let _ = std::fs::remove_file(rem_tmp);
            }
            return Err(err);
        }
    }
    sync_dir_best_effort(&imp_dir);
    Ok(())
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

/// Returns the UAX #15 Canonical Combining Class (CCC) for the covered combining-mark ranges:
/// - **Combining Diacritical Marks** (`U+0300..=U+036F`, including `U+0345` = 240)
/// - **Kana Voicing Marks** (`U+3099` dakuten, `U+309A` handakuten = 8)
///
/// **Boundary:** Combining marks outside `U+0300..=U+036F` and `U+3099..=U+309A` (e.g., Hebrew/Arabic/
/// Indic combining marks, Combining Diacritical Marks Extended `U+1AB0..=U+1AFF`, Supplement
/// `U+1DC0..=U+1DFF`) return `0` and are not canonically reordered. Full UCD CCC coverage requires
/// `unicode-normalization` (or an embedded full UCD `DerivedCombiningClass.txt` table).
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
        | '\u{0363}'..='\u{036F}' => 230,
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

/// Computes a best-effort cross-platform archive-path collision detection key using:
/// 1. Rust `std` Unicode lowercase mapping (`char::to_lowercase()`),
/// 2. Canonical NFD + case-fold expansion for the blocks covered by [`CANONICAL_NFD_FOLD_TABLE`]
///    (Latin-1, Latin Extended-A/B/Additional, `U+0340`/`U+0341`/`U+0343`/`U+0344`, Greek & Coptic,
///    Cyrillic, Japanese Hiragana/Katakana) plus algorithmic Hangul syllable NFD (`U+AC00..=U+D7A3`),
/// 3. UAX #15 Canonical Ordering (stable sort of contiguous combining-mark runs by CCC) over
///    `U+0300..=U+036F` and `U+3099..=U+309A`,
/// 4. Post-ordering Unicode case fold of `U+0345` (COMBINING GREEK YPOGEGRAMMENI, CCC=240) to
///    `U+03B9` (`ι`) so combining-mark order invariance is preserved before folding to a starter.
///
/// # Honest Coverage & Limitations
/// Within the covered blocks above, archive paths that differ only by case, NFC/NFD composition,
/// or combining-mark order (typical Windows NTFS / macOS APFS / HFS+ collisions) map to the same
/// key and are rejected as duplicates. However, because `unicode-normalization` is not a workspace
/// dependency, rare scripts outside those blocks (e.g., polytonic Greek Extended `U+1F00..=U+1FFF`,
/// Hebrew/Arabic/Indic/Tibetan canonical decompositions, CJK Compatibility Ideographs
/// `U+F900..=U+FAFF`, and non-`U+0300..=U+036F` combining marks) as well as NFKD compatibility
/// equivalences are **NOT** normalized. Full Unicode 15.1+ UCD coverage would require adding
/// `unicode-normalization` (and full UCD `CaseFolding.txt`).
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
}
