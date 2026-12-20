//! Crash-safe PID-isolated atomic autosave and recovery for Hainbuch CAD desktop documents.

use hainbuch_core::PartDocument;
use std::path::{Path, PathBuf};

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
        match std::process::Command::new("kill")
            .args(["-0", &pid.to_string()])
            .output()
        {
            Ok(out) => {
                if out.status.success() {
                    true
                } else {
                    let stderr = String::from_utf8_lossy(&out.stderr).to_ascii_lowercase();
                    stderr.contains("operation not permitted") || stderr.contains("eperm")
                }
            }
            Err(_) => false,
        }
    }
    #[cfg(windows)]
    {
        match std::process::Command::new("tasklist")
            .args(["/FI", &format!("PID eq {pid}"), "/NH"])
            .output()
        {
            Ok(out) => String::from_utf8_lossy(&out.stdout).contains(&pid.to_string()),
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
    let _ = std::fs::remove_file(autosave_path());
}

/// Removes crashed/stale recovery autosave files in `dir` while preserving active running PIDs.
pub fn clear_recovery_autosaves_in<F>(dir: &Path, exclude_pid: Option<u32>, is_alive: F) -> usize
where
    F: Fn(u32) -> bool,
{
    let mut removed = 0usize;
    for p in scan_recovery_autosaves_with_liveness(dir, exclude_pid, is_alive) {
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

pub fn save_autosave(doc: &PartDocument) -> Result<PathBuf, String> {
    let path = autosave_path();
    save_autosave_to(doc, &path)?;
    Ok(path)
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
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent).map_err(|e| e.to_string())?;
    }
    let tmp = path.with_extension("hcpart.tmp");
    doc.save_to_file(&tmp).map_err(|e| e.to_string())?;
    std::fs::rename(&tmp, path).map_err(|e| e.to_string())?;
    Ok(())
}

pub fn load_autosave_from(path: &Path) -> Option<PartDocument> {
    let content = std::fs::read_to_string(path).ok()?;
    PartDocument::from_json_str(&content).ok()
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
