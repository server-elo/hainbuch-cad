//! Bidirectional atomic live-sync bridge between `hainbuch-mcp` (AI agents) and `hainbuch-app`
//! (native desktop GUI).
//!
//! Uses an atomically replaced JSON envelope (`live_sync.json`) in the standard Hainbuch CAD
//! application-support directory (or `HAINBUCH_LIVE_SYNC_PATH` if set). Both endpoints track
//! monotonic sequence numbers (`seq`) and `source_pid` so edits propagate in <150 ms without
//! echo loops, port conflicts, or partial reads across macOS, Windows, and Linux.

use crate::PartDocument;
use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};
use std::time::{SystemTime, UNIX_EPOCH};

pub const LIVE_SYNC_SCHEMA_VERSION: u32 = 1;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum LiveSyncSource {
    Mcp,
    Gui,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LiveSyncEnvelope {
    pub schema_version: u32,
    pub seq: u64,
    pub timestamp_ms: u64,
    pub source: LiveSyncSource,
    pub source_pid: u32,
    pub event: String,
    #[serde(default)]
    pub fit_camera: bool,
    pub doc: PartDocument,
}

/// Platform-standard directory for Hainbuch CAD runtime files (matches `autosave_dir`).
pub fn live_sync_dir() -> PathBuf {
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

/// Default live-sync bridge path, overridable via `HAINBUCH_LIVE_SYNC_PATH`.
pub fn live_sync_path() -> PathBuf {
    if let Some(custom) = std::env::var_os("HAINBUCH_LIVE_SYNC_PATH") {
        let p = PathBuf::from(custom);
        if !p.as_os_str().is_empty() {
            return p;
        }
    }
    live_sync_dir().join("live_sync.json")
}

/// Returns current wall-clock timestamp in milliseconds since UNIX epoch.
pub fn now_unix_ms() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_millis() as u64)
        .unwrap_or(0)
}

/// Fast single-stat metadata probe `(modified_time, file_len)` so watchers avoid reading
/// or parsing JSON when nothing has changed on disk.
pub fn file_mtime_and_len(path: &Path) -> Option<(SystemTime, u64)> {
    let meta = std::fs::metadata(path).ok()?;
    let mtime = meta.modified().ok()?;
    Some((mtime, meta.len()))
}

/// Reads and parses the current live-sync envelope from `path`, returning `None` if absent
/// or unreadable.
pub fn read_from(path: &Path) -> Option<LiveSyncEnvelope> {
    let raw = std::fs::read_to_string(path).ok()?;
    serde_json::from_str::<LiveSyncEnvelope>(&raw).ok()
}

/// Atomically publishes `doc` to `path` with a strictly increasing sequence number
/// `max(on_disk_seq, min_seq) + 1` using temp-file + atomic rename.
pub fn publish_to(
    path: &Path,
    source: LiveSyncSource,
    event: impl Into<String>,
    fit_camera: bool,
    doc: &PartDocument,
    min_seq: u64,
) -> Result<u64, String> {
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            std::fs::create_dir_all(parent).map_err(|e| e.to_string())?;
        }
    }

    let existing_seq = read_from(path).map(|e| e.seq).unwrap_or(0);
    let next_seq = existing_seq.max(min_seq).saturating_add(1);
    let pid = std::process::id();

    let env = LiveSyncEnvelope {
        schema_version: LIVE_SYNC_SCHEMA_VERSION,
        seq: next_seq,
        timestamp_ms: now_unix_ms(),
        source,
        source_pid: pid,
        event: event.into(),
        fit_camera,
        doc: doc.clone(),
    };

    let bytes = serde_json::to_vec(&env).map_err(|e| e.to_string())?;
    let file_name = path
        .file_name()
        .and_then(|s| s.to_str())
        .unwrap_or("live_sync.json");
    let tmp_path = path.with_file_name(format!(".{file_name}.{pid}.{next_seq}.tmp"));

    std::fs::write(&tmp_path, &bytes).map_err(|e| e.to_string())?;
    if let Err(e) = std::fs::rename(&tmp_path, path) {
        let _ = std::fs::remove_file(&tmp_path);
        return Err(e.to_string());
    }
    Ok(next_seq)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn live_sync_publish_read_and_monotonic_sequence() {
        let dir = std::env::temp_dir().join(format!(
            "hainbuch_live_sync_test_{}_{}",
            std::process::id(),
            now_unix_ms()
        ));
        let path = dir.join("live_sync.json");

        let doc1 = PartDocument::empty("SyncPartA");
        let seq1 = publish_to(&path, LiveSyncSource::Mcp, "cad_new_part", true, &doc1, 0)
            .expect("publish 1");
        assert_eq!(seq1, 1);

        let env1 = read_from(&path).expect("read 1");
        assert_eq!(env1.schema_version, LIVE_SYNC_SCHEMA_VERSION);
        assert_eq!(env1.seq, 1);
        assert_eq!(env1.source, LiveSyncSource::Mcp);
        assert!(env1.fit_camera);
        assert_eq!(env1.doc.name, "SyncPartA");

        let doc2 = PartDocument::sample_hainbuch_flange();
        let seq2 = publish_to(&path, LiveSyncSource::Gui, "gui_edit", false, &doc2, seq1)
            .expect("publish 2");
        assert_eq!(seq2, 2);

        let env2 = read_from(&path).expect("read 2");
        assert_eq!(env2.seq, 2);
        assert_eq!(env2.source, LiveSyncSource::Gui);
        assert!(!env2.fit_camera);
        assert_eq!(env2.doc.name, doc2.name);
        assert_eq!(env2.doc.features.len(), doc2.features.len());

        // Verify no leftover temp files
        let entries: Vec<_> = std::fs::read_dir(&dir)
            .unwrap()
            .flatten()
            .map(|e| e.file_name().to_string_lossy().to_string())
            .collect();
        assert_eq!(entries, vec!["live_sync.json".to_string()]);

        let _ = std::fs::remove_dir_all(&dir);
    }
}
