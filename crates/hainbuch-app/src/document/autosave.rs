//! Crash-safe PID-isolated atomic autosave and recovery for Hainbuch CAD desktop documents.

use hainbuch_core::assembly::AssemblyDocument;
use hainbuch_core::drawing::DrawingDocument;
use hainbuch_core::PartDocument;
use serde::{Deserialize, Serialize};
use std::io::Write;
use std::path::{Path, PathBuf};

/// Unified crash-recovery session snapshot binding Part + optional Assembly + Drawing together.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AutosaveSession {
    pub part: PartDocument,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub assembly: Option<AssemblyDocument>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub drawing: Option<DrawingDocument>,
}

/// Companion rotating backup path (`<stem>.prev.<ext>`) kept before overwriting the primary snapshot.
pub fn rotating_backup_path(path: &Path) -> PathBuf {
    let stem = path
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("autosave");
    let ext = path
        .extension()
        .and_then(|s| s.to_str())
        .unwrap_or("hcpart");
    path.with_file_name(format!("{stem}.prev.{ext}"))
}

/// Companion temporary file path (`<filename>.tmp`) written before atomic rename.
fn temp_companion_path(path: &Path) -> PathBuf {
    let fname = path
        .file_name()
        .and_then(|s| s.to_str())
        .unwrap_or("autosave");
    path.with_file_name(format!("{fname}.tmp"))
}

/// Removes `path` together with its rotating `.prev` backup and any `.tmp` staging files.
fn remove_snapshot_and_companions(path: &Path) {
    let prev = rotating_backup_path(path);
    let _ = std::fs::remove_file(path);
    let _ = std::fs::remove_file(temp_companion_path(path));
    let _ = std::fs::remove_file(&prev);
    let _ = std::fs::remove_file(temp_companion_path(&prev));
}

/// Returns `true` iff `doc` holds actual user modeling features (empty startup docs are never
/// meaningful crash-recovery snapshots).
pub fn part_has_meaningful_content(doc: &PartDocument) -> bool {
    !doc.features.is_empty()
}

/// Returns `true` iff `session` holds actual user content (non-empty part features OR non-empty
/// assembly components).
pub fn session_has_meaningful_content(session: &AutosaveSession) -> bool {
    part_has_meaningful_content(&session.part)
        || session
            .assembly
            .as_ref()
            .is_some_and(|asm| !asm.components.is_empty())
}

/// Writes `bytes` durably to `path` via per-file temp file -> `sync_all()` (`fsync`) ->
/// atomic `.prev` backup rotation -> atomic `rename` -> parent directory `fsync` on Unix.
fn atomic_durable_write(path: &Path, bytes: &[u8]) -> Result<(), String> {
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            std::fs::create_dir_all(parent).map_err(|e| format!("Autosave-Verzeichnis: {e}"))?;
        }
    }
    // Use per-file `<filename>.tmp` so `.hcpart` and `.hcsess` never collide on the same temp file!
    let fname = path
        .file_name()
        .and_then(|s| s.to_str())
        .unwrap_or("autosave");
    let tmp = path.with_file_name(format!("{fname}.tmp"));
    {
        let mut f = std::fs::File::create(&tmp).map_err(|e| format!("Autosave-Datei: {e}"))?;
        f.write_all(bytes)
            .map_err(|e| format!("Autosave-Schreibfehler: {e}"))?;
        f.sync_all()
            .map_err(|e| format!("Autosave-Fsync fehlgeschlagen: {e}"))?;
    }
    // Atomically rotate previous file into `.prev` via temp+fsync+rename so `.prev` is never left half-written.
    if path.is_file() {
        if let Ok(old_bytes) = std::fs::read(path) {
            if !old_bytes.is_empty() {
                let prev = rotating_backup_path(path);
                let prev_fname = prev
                    .file_name()
                    .and_then(|s| s.to_str())
                    .unwrap_or("autosave.prev");
                let prev_tmp = prev.with_file_name(format!("{prev_fname}.tmp"));
                if let Ok(mut pf) = std::fs::File::create(&prev_tmp) {
                    if pf.write_all(&old_bytes).is_ok() && pf.sync_all().is_ok() {
                        drop(pf);
                        #[cfg(windows)]
                        {
                            let _ = std::fs::remove_file(&prev);
                        }
                        if std::fs::rename(&prev_tmp, &prev).is_err() {
                            let _ = std::fs::remove_file(&prev_tmp);
                        }
                    } else {
                        let _ = std::fs::remove_file(&prev_tmp);
                    }
                }
            }
        }
    }
    #[cfg(windows)]
    {
        if std::fs::rename(&tmp, path).is_err() {
            let _ = std::fs::remove_file(path);
            std::fs::rename(&tmp, path).map_err(|e| {
                let _ = std::fs::remove_file(&tmp);
                format!("Autosave-Rename fehlgeschlagen: {e}")
            })?;
        }
    }
    #[cfg(not(windows))]
    {
        std::fs::rename(&tmp, path).map_err(|e| {
            let _ = std::fs::remove_file(&tmp);
            format!("Autosave-Rename fehlgeschlagen: {e}")
        })?;
        if let Some(parent) = path.parent() {
            if !parent.as_os_str().is_empty() {
                if let Ok(dir_f) = std::fs::File::open(parent) {
                    let _ = dir_f.sync_all();
                }
            }
        }
    }
    Ok(())
}

pub fn autosave_dir() -> PathBuf {
    #[cfg(target_os = "windows")]
    let base = std::env::var_os("LOCALAPPDATA")
        .map(PathBuf::from)
        .unwrap_or_else(std::env::temp_dir);

    #[cfg(target_os = "macos")]
    let base = std::env::var_os("HOME")
        .map(|h| PathBuf::from(h).join("Library/Application Support"))
        .unwrap_or_else(std::env::temp_dir);

    #[cfg(not(any(target_os = "windows", target_os = "macos")))]
    let base = std::env::var_os("XDG_DATA_HOME")
        .map(PathBuf::from)
        .or_else(|| std::env::var_os("HOME").map(|h| PathBuf::from(h).join(".local/share")))
        .unwrap_or_else(std::env::temp_dir);

    base.join("HainbuchCAD")
}

/// PID-isolated autosave path (`autosave_<pid>.hcpart`) so parallel CAD instances never clobber
/// each other's crash recovery state.
pub fn autosave_path() -> PathBuf {
    autosave_dir().join(format!("autosave_{}.hcpart", std::process::id()))
}

/// Companion PID-isolated unified session snapshot path (`autosave_<pid>.hcsess`) binding
/// Part + Assembly + Drawing together.
pub fn autosave_session_path() -> PathBuf {
    autosave_dir().join(format!("autosave_{}.hcsess", std::process::id()))
}

/// Extracts `<pid>` from `"autosave_<pid>.hcpart"`.
pub fn extract_autosave_pid(fname: &str) -> Option<u32> {
    let pid_str = fname
        .strip_prefix("autosave_")
        .and_then(|rest| rest.strip_suffix(".hcpart"))?;
    if pid_str.is_empty() || !pid_str.chars().all(|c| c.is_ascii_digit()) {
        return None;
    }
    pid_str.parse::<u32>().ok()
}

/// Checks whether operating-system process `pid` is currently alive so parallel running
/// Hainbuch CAD instances are never treated as crashed sessions or wiped on `Verwerfen`.
pub fn process_is_alive(pid: u32) -> bool {
    if pid == 0 {
        return false;
    }
    if pid == std::process::id() {
        return true;
    }
    #[cfg(unix)]
    {
        // Force LC_ALL=C so stderr messages are locale-independent (never broken on de_DE.UTF-8!).
        match std::process::Command::new("kill")
            .env("LC_ALL", "C")
            .args(["-0", &pid.to_string()])
            .output()
        {
            Ok(out) => {
                if out.status.success() {
                    true
                } else {
                    let stderr = String::from_utf8_lossy(&out.stderr).to_ascii_lowercase();
                    stderr.contains("operation not permitted")
                        || stderr.contains("eperm")
                        || stderr.contains("not permitted")
                }
            }
            Err(_) => false,
        }
    }
    #[cfg(windows)]
    {
        let pid_s = pid.to_string();
        match std::process::Command::new("tasklist")
            .args(["/FI", &format!("PID eq {pid}"), "/FO", "CSV", "/NH"])
            .output()
        {
            Ok(out) => String::from_utf8_lossy(&out.stdout).lines().any(|line| {
                // CSV columns: "Image Name","PID","Session Name","Session#","Mem Usage"
                line.split(',')
                    .nth(1)
                    .map(|col| col.trim().trim_matches('"') == pid_s)
                    .unwrap_or(false)
            }),
            Err(_) => false,
        }
    }
    #[cfg(not(any(unix, windows)))]
    {
        false
    }
}

/// Ownership identity of an on-disk autosave artifact (either a specific PID or legacy un-PID'd).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
enum AutosaveOwner {
    Pid(u32),
    Legacy,
}

/// Parses an autosave filename (`.hcpart`, `.hcsess`, `.prev.hcpart`, `.prev.hcsess`, or any
/// companion `*.tmp` staging file) into its owning PID or legacy identity.
fn parse_autosave_artifact_owner(fname: &str) -> Option<AutosaveOwner> {
    let base = fname.strip_suffix(".tmp").unwrap_or(fname);
    let stem = base
        .strip_suffix(".prev.hcpart")
        .or_else(|| base.strip_suffix(".prev.hcsess"))
        .or_else(|| base.strip_suffix(".hcpart"))
        .or_else(|| base.strip_suffix(".hcsess"))?;
    if stem == "autosave" {
        return Some(AutosaveOwner::Legacy);
    }
    let pid_str = stem.strip_prefix("autosave_")?;
    if pid_str.is_empty() || !pid_str.chars().all(|c| c.is_ascii_digit()) {
        return None;
    }
    pid_str.parse::<u32>().ok().map(AutosaveOwner::Pid)
}

/// Parses a primary recovery snapshot filename (`autosave_<pid>.hcpart`, `autosave_<pid>.hcsess`,
/// `autosave.hcpart`, or `autosave.hcsess`), returning `(owner, is_session_file)`.
fn parse_primary_recovery_snapshot(fname: &str) -> Option<(AutosaveOwner, bool)> {
    if fname == "autosave.hcpart" {
        return Some((AutosaveOwner::Legacy, false));
    }
    if let Some(pid) = extract_autosave_pid(fname) {
        return Some((AutosaveOwner::Pid(pid), false));
    }
    if let Some(stem) = fname.strip_suffix(".hcsess") {
        if stem == "autosave" {
            return Some((AutosaveOwner::Legacy, true));
        }
        let pid_str = stem.strip_prefix("autosave_")?;
        if !pid_str.is_empty() && pid_str.chars().all(|c| c.is_ascii_digit()) {
            return pid_str
                .parse::<u32>()
                .ok()
                .map(|pid| (AutosaveOwner::Pid(pid), true));
        }
        return None;
    }
    None
}

/// Removes every autosave artifact in `dir` belonging to `owner` (`.hcpart`, `.hcsess`,
/// `.prev.*`, and `*.tmp` staging files).
fn remove_owner_artifacts_in(dir: &Path, owner: AutosaveOwner) -> usize {
    let Ok(entries) = std::fs::read_dir(dir) else {
        return 0;
    };
    let mut removed = 0usize;
    for entry in entries.flatten() {
        let path = entry.path();
        if !path.is_file() {
            continue;
        }
        let Some(fname) = path.file_name().and_then(|s| s.to_str()) else {
            continue;
        };
        if parse_autosave_artifact_owner(fname) == Some(owner)
            && std::fs::remove_file(&path).is_ok()
        {
            removed += 1;
        }
    }
    removed
}

/// Verifies whether `path` (including its `.prev` rotating backup and companion `.hcsess`/`.hcpart`
/// pair) is non-empty, parseable, and actually contains meaningful user content
/// (`!part.features.is_empty()` or non-empty assembly components).
pub fn is_meaningful_recovery_snapshot(path: &Path) -> bool {
    let ext = path
        .extension()
        .and_then(|s| s.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    if ext == "hcsess" {
        if let Some(sess) = load_autosave_session_from(path) {
            if session_has_meaningful_content(&sess) {
                return true;
            }
        }
        let part_p = path.with_extension("hcpart");
        if part_p.is_file() {
            if let Some(doc) = load_autosave_from(&part_p) {
                if part_has_meaningful_content(&doc) {
                    return true;
                }
            }
        }
        return false;
    }

    let sess_p = path.with_extension("hcsess");
    if sess_p.is_file() {
        if let Some(sess) = load_autosave_session_from(&sess_p) {
            if session_has_meaningful_content(&sess) {
                return true;
            }
        }
    }
    if let Some(doc) = load_autosave_from(path) {
        if part_has_meaningful_content(&doc) {
            return true;
        }
    }
    false
}

/// Scans `dir` for crashed/stale meaningful recovery autosave files (`autosave_<pid>.hcpart` /
/// `autosave_<pid>.hcsess` or legacy `autosave.hcpart` / `autosave.hcsess`), excluding
/// `exclude_pid` and any PID where `is_alive(pid) == true`, sorted newest-first.
///
/// Corrupted, 0-byte, or empty 0-feature dead-PID leftovers (and orphan `.prev`/`.tmp` files with
/// no primary snapshot) are automatically pruned so they NEVER trigger the Crash-Recovery modal
/// on startup.
pub fn scan_recovery_autosaves_with_liveness<F>(
    dir: &Path,
    exclude_pid: Option<u32>,
    is_alive: F,
) -> Vec<PathBuf>
where
    F: Fn(u32) -> bool,
{
    let Ok(entries) = std::fs::read_dir(dir) else {
        return Vec::new();
    };
    let mut grouped: std::collections::HashMap<
        AutosaveOwner,
        (std::time::SystemTime, Option<PathBuf>, Option<PathBuf>),
    > = std::collections::HashMap::new();
    let mut dead_artifact_owners: std::collections::HashSet<AutosaveOwner> =
        std::collections::HashSet::new();

    for entry in entries.flatten() {
        let path = entry.path();
        if !path.is_file() {
            continue;
        }
        let Some(fname) = path.file_name().and_then(|s| s.to_str()) else {
            continue;
        };
        let Some(owner) = parse_autosave_artifact_owner(fname) else {
            continue;
        };
        if let AutosaveOwner::Pid(pid) = owner {
            if exclude_pid == Some(pid) || is_alive(pid) {
                continue;
            }
        }
        dead_artifact_owners.insert(owner);

        if let Some((primary_owner, is_sess)) = parse_primary_recovery_snapshot(fname) {
            let mtime = entry
                .metadata()
                .and_then(|m| m.modified())
                .unwrap_or(std::time::UNIX_EPOCH);
            let slot = grouped.entry(primary_owner).or_insert((mtime, None, None));
            if mtime > slot.0 {
                slot.0 = mtime;
            }
            if is_sess {
                slot.2 = Some(path);
            } else {
                slot.1 = Some(path);
            }
        }
    }

    // Automatically prune orphan dead-PID `.prev.*` / `*.tmp` files that have no primary snapshot.
    for owner in dead_artifact_owners {
        if !grouped.contains_key(&owner) {
            let _ = remove_owner_artifacts_in(dir, owner);
        }
    }

    let mut found: Vec<(std::time::SystemTime, PathBuf)> = Vec::new();
    for (owner, (mtime, part_opt, sess_opt)) in grouped {
        let representative = match (part_opt, sess_opt) {
            (Some(p), _) => p,
            (None, Some(s)) => s,
            (None, None) => continue,
        };
        if is_meaningful_recovery_snapshot(&representative) {
            found.push((mtime, representative));
        } else {
            // Automatically prune corrupted, 0-byte, or empty 0-feature dead-PID leftovers.
            let _ = remove_owner_artifacts_in(dir, owner);
        }
    }
    found.sort_by_key(|a| std::cmp::Reverse(a.0));
    found.into_iter().map(|(_, p)| p).collect()
}

/// Scans `dir` for any meaningful recovery autosave files, excluding `exclude_pid` and any
/// currently alive PIDs, sorted newest-first by modification timestamp.
#[allow(dead_code)]
pub fn scan_recovery_autosaves_in(dir: &Path, exclude_pid: Option<u32>) -> Vec<PathBuf> {
    scan_recovery_autosaves_with_liveness(dir, exclude_pid, process_is_alive)
}

/// Returns `true` iff `dir` contains at least one meaningful crashed/dead-PID recovery snapshot.
pub fn has_recovery_autosave_in<F>(dir: &Path, exclude_pid: Option<u32>, is_alive: F) -> bool
where
    F: Fn(u32) -> bool,
{
    !scan_recovery_autosaves_with_liveness(dir, exclude_pid, is_alive).is_empty()
}

pub fn has_recovery_autosave() -> bool {
    has_recovery_autosave_in(&autosave_dir(), Some(std::process::id()), process_is_alive)
}

/// Removes the current PID's autosave files (`.hcpart`, `.hcsess`, `.prev.*`, and `*.tmp`).
pub fn clear_autosave() {
    remove_snapshot_and_companions(&autosave_path());
    remove_snapshot_and_companions(&autosave_session_path());
}

/// Removes ALL dead-PID and legacy recovery autosave artifacts in `dir` (`autosave_*.hcpart`,
/// `autosave_*.hcsess`, `*.prev.*`, and `*.tmp`) while preserving `exclude_pid` and any currently
/// alive PIDs.
pub fn clear_recovery_autosaves_in<F>(dir: &Path, exclude_pid: Option<u32>, is_alive: F) -> usize
where
    F: Fn(u32) -> bool,
{
    let Ok(entries) = std::fs::read_dir(dir) else {
        return 0;
    };
    let mut removed = 0usize;
    for entry in entries.flatten() {
        let path = entry.path();
        if !path.is_file() {
            continue;
        }
        let Some(fname) = path.file_name().and_then(|s| s.to_str()) else {
            continue;
        };
        let Some(owner) = parse_autosave_artifact_owner(fname) else {
            continue;
        };
        if let AutosaveOwner::Pid(pid) = owner {
            if exclude_pid == Some(pid) || is_alive(pid) {
                continue;
            }
        }
        if std::fs::remove_file(&path).is_ok() {
            removed += 1;
        }
    }
    removed
}

/// Discards ALL dead-PID and legacy recovery autosave artifacts (`.hcpart`, `.hcsess`, `.prev.*`,
/// and `*.tmp`) in the user's autosave directory while preserving active parallel instances.
pub fn discard_recovery_autosave() {
    let dir = autosave_dir();
    let _ = clear_recovery_autosaves_in(&dir, Some(std::process::id()), process_is_alive);
}

pub fn clear_all_recovery_autosaves() {
    discard_recovery_autosave();
}

#[allow(dead_code)]
pub fn load_autosave() -> Option<PartDocument> {
    let dir = autosave_dir();
    for p in scan_recovery_autosaves_in(&dir, Some(std::process::id())) {
        if let Some(doc) = load_autosave_from(&p) {
            if part_has_meaningful_content(&doc) {
                return Some(doc);
            }
        }
    }
    load_autosave_from(&autosave_path()).filter(part_has_meaningful_content)
}

/// Explicit outcome of an autosave write attempt so callers NEVER report `"Autosave OK"`
/// unless a meaningful, recovery-verifiable snapshot was actually durably written to disk.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SaveAutosaveOutcome {
    /// A non-empty, `is_meaningful_recovery_snapshot()`-verified file was durably written.
    Written,
    /// The document/session had no meaningful content; stale snapshots were removed instead.
    SkippedEmpty,
}

/// Durably writes `doc` to `path` and verifies `is_meaningful_recovery_snapshot(path)` before
/// reporting [`SaveAutosaveOutcome::Written`]. Empty documents clear stale snapshots and return
/// [`SaveAutosaveOutcome::SkippedEmpty`].
pub fn save_autosave_to_checked(
    doc: &PartDocument,
    path: &Path,
) -> Result<SaveAutosaveOutcome, String> {
    if !part_has_meaningful_content(doc) {
        remove_snapshot_and_companions(path);
        return Ok(SaveAutosaveOutcome::SkippedEmpty);
    }
    let json = serde_json::to_string_pretty(doc).map_err(|e| e.to_string())?;
    atomic_durable_write(path, json.as_bytes())?;
    if !is_meaningful_recovery_snapshot(path) {
        return Err(format!(
            "Autosave-Verifikation fehlgeschlagen: '{}' ist kein gültiger Wiederherstellungs-Snapshot",
            path.display()
        ));
    }
    Ok(SaveAutosaveOutcome::Written)
}

pub fn save_autosave_to(doc: &PartDocument, path: &Path) -> Result<(), String> {
    save_autosave_to_checked(doc, path).map(|_| ())
}

/// Loads `path`, automatically falling back to the rotating `.prev` backup if the primary file
/// was truncated or corrupted (e.g. sudden power loss mid-write).
pub fn load_autosave_from(path: &Path) -> Option<PartDocument> {
    if let Ok(content) = std::fs::read_to_string(path) {
        if !content.trim().is_empty() {
            if let Ok(doc) = PartDocument::from_json_str(&content) {
                return Some(doc);
            }
        }
    }
    let prev = rotating_backup_path(path);
    if let Ok(content) = std::fs::read_to_string(prev) {
        if !content.trim().is_empty() {
            if let Ok(doc) = PartDocument::from_json_str(&content) {
                return Some(doc);
            }
        }
    }
    None
}

/// Durably persists a unified Part + Assembly + Drawing recovery session with `fsync` + atomic
/// rename and post-write verification, returning [`SaveAutosaveOutcome::Written`] ONLY when a
/// recoverable snapshot actually exists on disk.
pub fn save_autosave_session_to_checked(
    session: &AutosaveSession,
    path: &Path,
) -> Result<SaveAutosaveOutcome, String> {
    if !session_has_meaningful_content(session) {
        remove_snapshot_and_companions(path);
        remove_snapshot_and_companions(&path.with_extension("hcpart"));
        return Ok(SaveAutosaveOutcome::SkippedEmpty);
    }
    let json = serde_json::to_string_pretty(session).map_err(|e| e.to_string())?;
    atomic_durable_write(path, json.as_bytes())?;
    if !is_meaningful_recovery_snapshot(path) {
        return Err(format!(
            "Autosave-Session-Verifikation fehlgeschlagen: '{}' ist kein gültiger Wiederherstellungs-Snapshot",
            path.display()
        ));
    }
    Ok(SaveAutosaveOutcome::Written)
}

/// Durably persists a unified Part + Assembly + Drawing recovery session with `fsync` + atomic rename.
/// Empty documents (`part.features.is_empty()` AND assembly components empty/none) are NEVER
/// written as crash-recovery files; any stale snapshot at `path` is cleared instead.
pub fn save_autosave_session_to(session: &AutosaveSession, path: &Path) -> Result<(), String> {
    save_autosave_session_to_checked(session, path).map(|_| ())
}

/// Saves the PID-isolated unified recovery session alongside the part autosave, returning the
/// explicit [`SaveAutosaveOutcome`] so callers never display false `"Autosave OK"`.
#[allow(dead_code)]
pub fn save_autosave_session_checked(
    session: &AutosaveSession,
) -> Result<(PathBuf, SaveAutosaveOutcome), String> {
    let path = autosave_session_path();
    if !session_has_meaningful_content(session) {
        clear_autosave();
        return Ok((path, SaveAutosaveOutcome::SkippedEmpty));
    }
    let outcome = save_autosave_session_to_checked(session, &path)?;
    Ok((path, outcome))
}

/// Saves the PID-isolated unified recovery session alongside the part autosave.
/// Empty documents clear the current PID's autosave instead of writing a recovery file.
#[allow(dead_code)]
pub fn save_autosave_session(session: &AutosaveSession) -> Result<PathBuf, String> {
    save_autosave_session_checked(session).map(|(path, _)| path)
}

/// Restores a unified recovery session (with automatic `.prev` fallback if the primary file is corrupted).
pub fn load_autosave_session_from(path: &Path) -> Option<AutosaveSession> {
    if let Ok(content) = std::fs::read_to_string(path) {
        if !content.trim().is_empty() {
            if let Ok(sess) = serde_json::from_str::<AutosaveSession>(&content) {
                return Some(sess);
            }
        }
    }
    let prev = rotating_backup_path(path);
    if let Ok(content) = std::fs::read_to_string(prev) {
        if !content.trim().is_empty() {
            if let Ok(sess) = serde_json::from_str::<AutosaveSession>(&content) {
                return Some(sess);
            }
        }
    }
    None
}

fn load_single_recovery_candidate(p: &Path) -> Option<AutosaveSession> {
    let ext = p
        .extension()
        .and_then(|s| s.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    if ext == "hcsess" {
        if let Some(sess) = load_autosave_session_from(p) {
            if session_has_meaningful_content(&sess) {
                return Some(sess);
            }
        }
        let part_p = p.with_extension("hcpart");
        if let Some(part) = load_autosave_from(&part_p) {
            if part_has_meaningful_content(&part) {
                return Some(AutosaveSession {
                    part,
                    assembly: None,
                    drawing: None,
                });
            }
        }
        return None;
    }

    let sess_p = p.with_extension("hcsess");
    // Prefer `.hcsess` ONLY if it is at least as recent as `.hcpart` (prevents stale `.hcsess`
    // from shadowing a newer `.hcpart` after PID reuse or partial session-write failure).
    let part_mtime = std::fs::metadata(p).and_then(|m| m.modified()).ok();
    let sess_mtime = std::fs::metadata(&sess_p).and_then(|m| m.modified()).ok();
    let sess_is_fresh = match (sess_mtime, part_mtime) {
        (Some(sm), Some(pm)) => sm + std::time::Duration::from_secs(2) >= pm,
        (Some(_), None) => true,
        _ => false,
    };
    if sess_is_fresh {
        if let Some(sess) = load_autosave_session_from(&sess_p) {
            if session_has_meaningful_content(&sess) {
                return Some(sess);
            }
        }
    }
    if let Some(part) = load_autosave_from(p) {
        if part_has_meaningful_content(&part) {
            return Some(AutosaveSession {
                part,
                assembly: None,
                drawing: None,
            });
        }
    }
    // Fallback if `.hcpart` had 0 features (or was corrupt) while companion `.hcsess` holds a valid assembly.
    if let Some(sess) = load_autosave_session_from(&sess_p) {
        if session_has_meaningful_content(&sess) {
            return Some(sess);
        }
    }
    None
}

/// Restores the newest recoverable unified Part + Assembly + Drawing session in `dir`, promoting
/// it atomically under `current_pid` and consuming the old dead-PID recovery artifacts so a clean
/// Save/Exit never leaves stale crashed-PID files behind to re-trigger the recovery dialog.
pub fn load_recovery_autosave_session_in<F>(
    dir: &Path,
    current_pid: u32,
    is_alive: F,
) -> Option<AutosaveSession>
where
    F: Fn(u32) -> bool,
{
    for p in scan_recovery_autosaves_with_liveness(dir, Some(current_pid), &is_alive) {
        if let Some(sess) = load_single_recovery_candidate(&p) {
            // Promote to current PID first so an immediate crash still preserves recovered work,
            // then remove consumed dead-PID artifacts so clean Save/Close leaves 0 recovery files!
            let own_part = dir.join(format!("autosave_{current_pid}.hcpart"));
            let own_sess = dir.join(format!("autosave_{current_pid}.hcsess"));
            if part_has_meaningful_content(&sess.part) {
                let _ = save_autosave_to(&sess.part, &own_part);
            }
            let _ = save_autosave_session_to(&sess, &own_sess);
            let _ = clear_recovery_autosaves_in(dir, Some(current_pid), &is_alive);
            return Some(sess);
        }
    }
    let own_sess = dir.join(format!("autosave_{current_pid}.hcsess"));
    if let Some(sess) = load_autosave_session_from(&own_sess) {
        if session_has_meaningful_content(&sess) {
            return Some(sess);
        }
    }
    let own_part = dir.join(format!("autosave_{current_pid}.hcpart"));
    load_autosave_from(&own_part)
        .filter(part_has_meaningful_content)
        .map(|part| AutosaveSession {
            part,
            assembly: None,
            drawing: None,
        })
}

/// Restores the newest recoverable unified Part + Assembly + Drawing session, falling back
/// seamlessly to standalone `.hcpart` recovery files when no `.hcsess` companion exists.
pub fn load_autosave_session() -> Option<AutosaveSession> {
    load_recovery_autosave_session_in(&autosave_dir(), std::process::id(), process_is_alive)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn autosave_atomic_write_and_recovery_roundtrip() {
        let dir =
            std::env::temp_dir().join(format!("hainbuch_autosave_test_{}", std::process::id()));
        let path = dir.join("autosave.hcpart");
        let doc = PartDocument::sample_hainbuch_flange();
        save_autosave_to(&doc, &path).expect("atomic autosave write");
        assert!(path.exists());
        assert!(
            !path.with_extension("hcpart.tmp").exists(),
            "temp file must be atomically renamed"
        );
        let recovered = load_autosave_from(&path).expect("recovery load");
        assert_eq!(recovered.name, doc.name);
        assert_eq!(recovered.features.len(), doc.features.len());
        let out = recovered.rebuild(0.3);
        assert!(
            !out.has_errors(),
            "recovered flange rebuild failed: {:?}",
            out.diagnostics
        );
        assert!(out.solid.is_some());

        // Verify PID-isolated recovery scanning excludes own PID and finds other crashed PIDs
        let p_other = dir.join("autosave_999991.hcpart");
        let p_own = dir.join(format!("autosave_{}.hcpart", std::process::id()));
        save_autosave_to(&doc, &p_other).expect("other pid write");
        save_autosave_to(&doc, &p_own).expect("own pid write");
        let found = scan_recovery_autosaves_in(&dir, Some(std::process::id()));
        assert!(found.contains(&p_other));
        assert!(found.contains(&path));
        assert!(
            !found.contains(&p_own),
            "own PID file must be excluded from crash recovery scan"
        );

        // Verify rotating backup recovery survives primary file corruption + session roundtrip
        let mut doc_v2 = doc.clone();
        doc_v2.name = "UpdatedPartV2".into();
        save_autosave_to(&doc_v2, &path).expect("second write creates rotating .prev backup");
        assert!(rotating_backup_path(&path).is_file());
        std::fs::write(&path, "{corrupted_truncated_json").unwrap();
        let recovered_from_prev =
            load_autosave_from(&path).expect("must fall back to valid rotating .prev backup");
        assert_eq!(recovered_from_prev.name, doc.name);

        // Verify unified Part+Assembly+Drawing session recovery
        let sess_path = dir.join("session_recovery.hcsess");
        let sess = AutosaveSession {
            part: doc_v2.clone(),
            assembly: Some(AssemblyDocument::sample_hainbuch_chuck_assembly()),
            drawing: Some(DrawingDocument::default()),
        };
        save_autosave_session_to(&sess, &sess_path).expect("durable session write");
        let sess_loaded = load_autosave_session_from(&sess_path).expect("session load");
        assert_eq!(sess_loaded.part.name, "UpdatedPartV2");
        assert!(sess_loaded.assembly.is_some());
        assert!(sess_loaded.drawing.is_some());

        // Verify write failure to an impossible path returns Err (never silently ignored)
        let bad_target = path.join("impossible_child_under_regular_file.hcpart");
        assert!(save_autosave_to(&doc, &bad_target).is_err());

        // Verify `Verwerfen` (`clear_recovery_autosaves_in`) preserves live PIDs of other running instances
        let p_alive = dir.join("autosave_777777.hcpart");
        let p_dead = dir.join("autosave_888888.hcpart");
        save_autosave_to(&doc, &p_alive).expect("alive pid write");
        save_autosave_to(&doc, &p_dead).expect("dead pid write");

        let removed = clear_recovery_autosaves_in(&dir, Some(std::process::id()), |pid| {
            pid == 777_777 || pid == std::process::id()
        });
        assert!(
            removed >= 2,
            "crashed PIDs and legacy autosave must be removed"
        );
        assert!(
            p_alive.exists(),
            "active running instance autosave_777777.hcpart MUST NOT be wiped"
        );
        assert!(
            p_own.exists(),
            "own PID autosave MUST NOT be wiped by recovery discard"
        );
        assert!(!p_dead.exists(), "dead PID autosave must be cleaned up");
        assert!(!p_other.exists(), "dead PID autosave must be cleaned up");

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn empty_docs_do_not_write_recovery_and_dead_empty_leftovers_are_auto_pruned() {
        let dir = std::env::temp_dir().join(format!(
            "hainbuch_autosave_empty_prune_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("create isolated autosave dir");

        // (a) Empty document & empty session MUST NOT write crash-recovery files (and clear stale files!)
        let empty_part = PartDocument::empty("Leer");
        let empty_part_path = dir.join("autosave_111111.hcpart");
        let empty_sess_path = dir.join("autosave_111111.hcsess");
        save_autosave_to(&empty_part, &empty_part_path).expect("empty part skip");
        assert!(
            !empty_part_path.exists(),
            "empty 0-feature PartDocument must NOT write an autosave file"
        );
        let empty_sess = AutosaveSession {
            part: empty_part.clone(),
            assembly: Some(AssemblyDocument::empty("LeerBaugruppe")),
            drawing: Some(DrawingDocument::default()),
        };
        save_autosave_session_to(&empty_sess, &empty_sess_path).expect("empty session skip");
        assert!(
            !empty_sess_path.exists(),
            "empty part + empty assembly session must NOT write an autosave file"
        );

        // Even if an earlier non-empty file existed, saving an empty doc clears it + its .prev backup
        let real_doc = PartDocument::sample_hainbuch_flange();
        save_autosave_to(&real_doc, &empty_part_path).expect("write real doc first");
        save_autosave_to(&real_doc, &empty_part_path).expect("second write creates .prev");
        assert!(empty_part_path.is_file());
        assert!(rotating_backup_path(&empty_part_path).is_file());
        save_autosave_to(&empty_part, &empty_part_path).expect("empty write clears stale snapshot");
        assert!(!empty_part_path.exists());
        assert!(!rotating_backup_path(&empty_part_path).exists());

        // (b) Dead-PID empty / 0-byte / corrupt recovery leftovers are automatically pruned & return has_recovery == false
        let dead_empty_json = serde_json::to_string_pretty(&empty_part).expect("serialize empty");
        let dead_empty_file = dir.join("autosave_222221.hcpart");
        let dead_empty_sess = dir.join("autosave_222221.hcsess");
        let dead_zero_file = dir.join("autosave_222222.hcpart");
        let dead_corrupt_file = dir.join("autosave_222223.hcpart");
        let dead_orphan_prev = dir.join("autosave_222224.prev.hcpart");
        let dead_orphan_tmp = dir.join("autosave_222225.hcpart.tmp");
        std::fs::write(&dead_empty_file, &dead_empty_json).unwrap();
        std::fs::write(
            &dead_empty_sess,
            serde_json::to_string_pretty(&empty_sess).unwrap(),
        )
        .unwrap();
        std::fs::write(&dead_zero_file, b"").unwrap();
        std::fs::write(&dead_corrupt_file, b"{broken json").unwrap();
        std::fs::write(&dead_orphan_prev, &dead_empty_json).unwrap();
        std::fs::write(&dead_orphan_tmp, b"partial").unwrap();

        assert!(!is_meaningful_recovery_snapshot(&dead_empty_file));
        assert!(!is_meaningful_recovery_snapshot(&dead_zero_file));
        assert!(!is_meaningful_recovery_snapshot(&dead_corrupt_file));

        assert!(
            !has_recovery_autosave_in(&dir, Some(999_999), |_| false),
            "empty/0-byte/corrupt dead-PID leftovers must NEVER trigger recovery prompt"
        );
        assert!(
            !dead_empty_file.exists(),
            "empty dead .hcpart must be pruned"
        );
        assert!(
            !dead_empty_sess.exists(),
            "empty dead .hcsess must be pruned"
        );
        assert!(
            !dead_zero_file.exists(),
            "0-byte dead .hcpart must be pruned"
        );
        assert!(
            !dead_corrupt_file.exists(),
            "corrupt dead .hcpart must be pruned"
        );
        assert!(
            !dead_orphan_prev.exists(),
            "orphan dead .prev must be pruned"
        );
        assert!(!dead_orphan_tmp.exists(), "orphan dead .tmp must be pruned");

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn dead_pid_meaningful_recovery_restore_and_discard_clean_all_artifacts() {
        let dir = std::env::temp_dir().join(format!(
            "hainbuch_autosave_recover_discard_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("create isolated autosave dir");

        let real_doc = PartDocument::sample_hainbuch_flange();
        let real_asm = AssemblyDocument::sample_hainbuch_chuck_assembly();

        // (c) Dead-PID non-empty recovery returns has_recovery == true, recovers cleanly, promotes to
        //     current PID, and consumes dead-PID files so subsequent clean close leaves has_recovery == false!
        let dead_part = dir.join("autosave_333331.hcpart");
        let dead_sess = dir.join("autosave_333331.hcsess");
        save_autosave_to(&real_doc, &dead_part).expect("dead part write 1");
        save_autosave_to(&real_doc, &dead_part).expect("dead part write 2 (.prev)");
        let sess = AutosaveSession {
            part: real_doc.clone(),
            assembly: Some(real_asm.clone()),
            drawing: Some(DrawingDocument::default()),
        };
        save_autosave_session_to(&sess, &dead_sess).expect("dead sess write 1");
        save_autosave_session_to(&sess, &dead_sess).expect("dead sess write 2 (.prev)");

        assert!(is_meaningful_recovery_snapshot(&dead_part));
        assert!(has_recovery_autosave_in(&dir, Some(444_444), |_| false));

        let restored = load_recovery_autosave_session_in(&dir, 444_444, |_| false)
            .expect("dead-PID non-empty session must recover cleanly");
        assert_eq!(restored.part.name, real_doc.name);
        assert_eq!(restored.part.features.len(), real_doc.features.len());
        assert!(restored.assembly.is_some());

        // Consumed dead-PID artifacts are gone; promoted current-PID snapshot protects against immediate re-crash!
        assert!(!dead_part.exists());
        assert!(!dead_sess.exists());
        assert!(!rotating_backup_path(&dead_part).exists());
        assert!(!rotating_backup_path(&dead_sess).exists());
        assert!(dir.join("autosave_444444.hcpart").is_file());
        assert!(dir.join("autosave_444444.hcsess").is_file());

        // Simulate clean Save/Close of PID 444444 -> removes current PID's files + companions ->
        // next startup (PID 555555) sees ZERO recovery prompts!
        remove_snapshot_and_companions(&dir.join("autosave_444444.hcpart"));
        remove_snapshot_and_companions(&dir.join("autosave_444444.hcsess"));
        assert!(
            !has_recovery_autosave_in(&dir, Some(555_555), |_| false),
            "after recovery + clean close, next start MUST NOT pop up Crash-Recovery again"
        );

        // Assembly-only session (empty Part + non-empty Assembly) MUST also be saved and recoverable!
        let asm_only_sess = AutosaveSession {
            part: PartDocument::empty("Leer"),
            assembly: Some(real_asm),
            drawing: None,
        };
        let asm_only_path = dir.join("autosave_666661.hcsess");
        save_autosave_session_to(&asm_only_sess, &asm_only_path)
            .expect("assembly-only session must persist");
        assert!(asm_only_path.is_file());
        assert!(is_meaningful_recovery_snapshot(&asm_only_path));
        assert!(has_recovery_autosave_in(&dir, Some(555_555), |_| false));

        // (d) Discard cleans ALL dead-PID .hcpart/.hcsess/.prev.*/.tmp files (while preserving live PIDs)
        let d_part = dir.join("autosave_666662.hcpart");
        let d_sess = dir.join("autosave_666662.hcsess");
        save_autosave_to(&real_doc, &d_part).unwrap();
        save_autosave_to(&real_doc, &d_part).unwrap();
        save_autosave_session_to(&sess, &d_sess).unwrap();
        save_autosave_session_to(&sess, &d_sess).unwrap();
        let d_tmp = dir.join("autosave_666662.hcpart.tmp");
        let d_orphan_prev_sess = dir.join("autosave_666663.prev.hcsess");
        std::fs::write(&d_tmp, b"tmp").unwrap();
        std::fs::write(&d_orphan_prev_sess, b"prev").unwrap();

        let live_part = dir.join("autosave_777771.hcpart");
        save_autosave_to(&real_doc, &live_part).unwrap();

        let removed = clear_recovery_autosaves_in(&dir, Some(555_555), |pid| pid == 777_771);
        assert!(
            removed >= 6,
            "expected >= 6 dead artifacts cleaned, got {removed}"
        );
        assert!(!asm_only_path.exists());
        assert!(!d_part.exists());
        assert!(!d_sess.exists());
        assert!(!rotating_backup_path(&d_part).exists());
        assert!(!rotating_backup_path(&d_sess).exists());
        assert!(!d_tmp.exists());
        assert!(!d_orphan_prev_sess.exists());
        assert!(
            live_part.is_file(),
            "live parallel PID snapshot must remain untouched"
        );
        assert!(
            !has_recovery_autosave_in(&dir, Some(555_555), |pid| pid == 777_771),
            "after discard, next start MUST return has_recovery == false"
        );

        let _ = std::fs::remove_dir_all(&dir);
    }
}
