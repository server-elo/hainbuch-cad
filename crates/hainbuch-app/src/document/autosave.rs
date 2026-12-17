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

/// Scans `dir` for any recovery autosave files (`autosave_<pid>.hcpart` or legacy `autosave.hcpart`),
/// excluding `exclude_pid` if supplied, sorted newest-first by modification timestamp.
pub fn scan_recovery_autosaves_in(dir: &Path, exclude_pid: Option<u32>) -> Vec<PathBuf> {
    let Ok(entries) = std::fs::read_dir(dir) else {
        return Vec::new();
    };
    let own_name = exclude_pid.map(|pid| format!("autosave_{pid}.hcpart"));
    let mut found: Vec<(std::time::SystemTime, PathBuf)> = Vec::new();
    for entry in entries.flatten() {
        let path = entry.path();
        if !path.is_file() {
            continue;
        }
        let Some(fname) = path.file_name().and_then(|s| s.to_str()) else {
            continue;
        };
        if own_name.as_deref() == Some(fname) {
            continue;
        }
        let is_legacy = fname == "autosave.hcpart";
        let is_pid_file = fname
            .strip_prefix("autosave_")
            .and_then(|rest| rest.strip_suffix(".hcpart"))
            .map(|pid_str| !pid_str.is_empty() && pid_str.chars().all(|c| c.is_ascii_digit()))
            .unwrap_or(false);
        if is_legacy || is_pid_file {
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

pub fn has_recovery_autosave() -> bool {
    !scan_recovery_autosaves_in(&autosave_dir(), Some(std::process::id())).is_empty()
}

pub fn clear_autosave() {
    let _ = std::fs::remove_file(autosave_path());
}

pub fn clear_all_recovery_autosaves() {
    let dir = autosave_dir();
    for p in scan_recovery_autosaves_in(&dir, None) {
        let _ = std::fs::remove_file(p);
    }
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

        let _ = std::fs::remove_dir_all(&dir);
    }
}
