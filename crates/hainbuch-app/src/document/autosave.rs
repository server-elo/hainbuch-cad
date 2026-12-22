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

/// Scans `dir` for crashed/stale recovery autosave files (`autosave_<pid>.hcpart` or legacy `autosave.hcpart`),
/// excluding `exclude_pid` and any PID where `is_alive(pid) == true`, sorted newest-first.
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
    let mut found: Vec<(std::time::SystemTime, PathBuf)> = Vec::new();
    for entry in entries.flatten() {
        let path = entry.path();
        if !path.is_file() {
            continue;
        }
        let Some(fname) = path.file_name().and_then(|s| s.to_str()) else {
            continue;
        };
        let is_legacy = fname == "autosave.hcpart";
        let pid_opt = extract_autosave_pid(fname);
        if let Some(pid) = pid_opt {
            if exclude_pid == Some(pid) || is_alive(pid) {
                continue;
            }
        }
        if is_legacy || pid_opt.is_some() {
            let mtime = entry
                .metadata()
                .and_then(|m| m.modified())
                .unwrap_or(std::time::UNIX_EPOCH);
            found.push((mtime, path));
        }
    }
    found.sort_by_key(|a| std::cmp::Reverse(a.0));
    found.into_iter().map(|(_, p)| p).collect()
}

/// Scans `dir` for any recovery autosave files (`autosave_<pid>.hcpart` or legacy `autosave.hcpart`),
/// excluding `exclude_pid` and any currently alive PIDs, sorted newest-first by modification timestamp.
pub fn scan_recovery_autosaves_in(dir: &Path, exclude_pid: Option<u32>) -> Vec<PathBuf> {
    scan_recovery_autosaves_with_liveness(dir, exclude_pid, process_is_alive)
}

pub fn has_recovery_autosave() -> bool {
    !scan_recovery_autosaves_in(&autosave_dir(), Some(std::process::id())).is_empty()
}

pub fn clear_autosave() {
    let p = autosave_path();
    let _ = std::fs::remove_file(&p);
    let _ = std::fs::remove_file(rotating_backup_path(&p));
    let s = autosave_session_path();
    let _ = std::fs::remove_file(&s);
    let _ = std::fs::remove_file(rotating_backup_path(&s));
}

/// Removes crashed/stale recovery autosave files (plus companion `.prev.hcpart`, `.hcsess`,
/// and `.prev.hcsess` files) in `dir` while preserving active running PIDs.
pub fn clear_recovery_autosaves_in<F>(dir: &Path, exclude_pid: Option<u32>, is_alive: F) -> usize
where
    F: Fn(u32) -> bool,
{
    let mut removed = 0usize;
    for p in scan_recovery_autosaves_with_liveness(dir, exclude_pid, is_alive) {
        let _ = std::fs::remove_file(rotating_backup_path(&p));
        let sess_p = p.with_extension("hcsess");
        let _ = std::fs::remove_file(rotating_backup_path(&sess_p));
        let _ = std::fs::remove_file(&sess_p);
        if std::fs::remove_file(p).is_ok() {
            removed += 1;
        }
    }
    removed
}

pub fn clear_all_recovery_autosaves() {
    let dir = autosave_dir();
    let _ = clear_recovery_autosaves_in(&dir, Some(std::process::id()), process_is_alive);
}

pub fn load_autosave() -> Option<PartDocument> {
    let dir = autosave_dir();
    for p in scan_recovery_autosaves_in(&dir, Some(std::process::id())) {
        if let Some(doc) = load_autosave_from(&p) {
            return Some(doc);
        }
    }
    load_autosave_from(&autosave_path())
}

pub fn save_autosave_to(doc: &PartDocument, path: &Path) -> Result<(), String> {
    let json = serde_json::to_string_pretty(doc).map_err(|e| e.to_string())?;
    atomic_durable_write(path, json.as_bytes())
}

/// Loads `path`, automatically falling back to the rotating `.prev` backup if the primary file
/// was truncated or corrupted (e.g. sudden power loss mid-write).
pub fn load_autosave_from(path: &Path) -> Option<PartDocument> {
    if let Ok(content) = std::fs::read_to_string(path) {
        if let Ok(doc) = PartDocument::from_json_str(&content) {
            return Some(doc);
        }
    }
    let prev = rotating_backup_path(path);
    if let Ok(content) = std::fs::read_to_string(prev) {
        if let Ok(doc) = PartDocument::from_json_str(&content) {
            return Some(doc);
        }
    }
    None
}

/// Durably persists a unified Part + Assembly + Drawing recovery session with `fsync` + atomic rename.
pub fn save_autosave_session_to(session: &AutosaveSession, path: &Path) -> Result<(), String> {
    let json = serde_json::to_string_pretty(session).map_err(|e| e.to_string())?;
    atomic_durable_write(path, json.as_bytes())
}

/// Saves the PID-isolated unified recovery session alongside the part autosave.
pub fn save_autosave_session(session: &AutosaveSession) -> Result<PathBuf, String> {
    let path = autosave_session_path();
    save_autosave_session_to(session, &path)?;
    Ok(path)
}

/// Restores a unified recovery session (with automatic `.prev` fallback if the primary file is corrupted).
pub fn load_autosave_session_from(path: &Path) -> Option<AutosaveSession> {
    if let Ok(content) = std::fs::read_to_string(path) {
        if let Ok(sess) = serde_json::from_str::<AutosaveSession>(&content) {
            return Some(sess);
        }
    }
    let prev = rotating_backup_path(path);
    if let Ok(content) = std::fs::read_to_string(prev) {
        if let Ok(sess) = serde_json::from_str::<AutosaveSession>(&content) {
            return Some(sess);
        }
    }
    None
}

/// Restores the newest recoverable unified Part + Assembly + Drawing session, falling back
/// seamlessly to standalone `.hcpart` recovery files when no `.hcsess` companion exists.
pub fn load_autosave_session() -> Option<AutosaveSession> {
    let dir = autosave_dir();
    for p in scan_recovery_autosaves_in(&dir, Some(std::process::id())) {
        let sess_p = p.with_extension("hcsess");
        // Prefer `.hcsess` ONLY if it is at least as recent as `.hcpart` (prevents stale `.hcsess`
        // from shadowing a newer `.hcpart` after PID reuse or partial session-write failure).
        let part_mtime = std::fs::metadata(&p).and_then(|m| m.modified()).ok();
        let sess_mtime = std::fs::metadata(&sess_p).and_then(|m| m.modified()).ok();
        let sess_is_fresh = match (sess_mtime, part_mtime) {
            (Some(sm), Some(pm)) => sm + std::time::Duration::from_secs(2) >= pm,
            (Some(_), None) => true,
            _ => false,
        };
        if sess_is_fresh {
            if let Some(sess) = load_autosave_session_from(&sess_p) {
                return Some(sess);
            }
        }
        if let Some(part) = load_autosave_from(&p) {
            return Some(AutosaveSession {
                part,
                assembly: None,
                drawing: None,
            });
        }
    }
    if let Some(sess) = load_autosave_session_from(&autosave_session_path()) {
        return Some(sess);
    }
    load_autosave().map(|part| AutosaveSession {
        part,
        assembly: None,
        drawing: None,
    })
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
}
