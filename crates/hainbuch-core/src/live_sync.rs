//! Bidirectional atomic live-sync bridge between `hainbuch-mcp` (AI agents) and `hainbuch-app`
//! (native desktop GUI).
//!
//! Uses an atomically replaced JSON envelope (`live_sync.json`) in the standard Hainbuch CAD
//! application-support directory (or `HAINBUCH_LIVE_SYNC_PATH` if set). Both endpoints track
//! monotonic sequence numbers (`seq`) and `source_pid` so edits propagate in <150 ms without
//! echo loops, port conflicts, or partial reads across macOS, Windows, and Linux.

use crate::assembly::AssemblyDocument;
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
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub assembly: Option<AssemblyDocument>,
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
    let mut env = serde_json::from_str::<LiveSyncEnvelope>(&raw).ok()?;
    env.doc.repair_ids().ok()?;
    if let Some(ref mut asm) = env.assembly {
        asm.validate().ok()?;
        asm.repair_ids().ok()?;
    }
    Some(env)
}

/// Atomically publishes `doc` (with `assembly: None`) to `path` with a strictly increasing
/// sequence number `max(on_disk_seq, min_seq) + 1` using temp-file + atomic rename.
pub fn publish_to(
    path: &Path,
    source: LiveSyncSource,
    event: impl Into<String>,
    fit_camera: bool,
    doc: &PartDocument,
    min_seq: u64,
) -> Result<u64, String> {
    publish_envelope_to(path, source, event, fit_camera, doc, None, min_seq)
}

/// Atomically publishes an `AssemblyDocument` alongside `doc` to `path` with a strictly
/// increasing sequence number `max(on_disk_seq, min_sequence) + 1` using temp-file + atomic rename.
pub fn publish_assembly_to(
    path: &Path,
    source: LiveSyncSource,
    event: impl Into<String>,
    reset_camera: bool,
    doc: &PartDocument,
    assembly: &AssemblyDocument,
    min_sequence: u64,
) -> Result<u64, String> {
    publish_envelope_to(
        path,
        source,
        event,
        reset_camera,
        doc,
        Some(assembly),
        min_sequence,
    )
}

struct SyncLockGuard {
    lock_path: PathBuf,
    owner_token: String,
}

impl Drop for SyncLockGuard {
    fn drop(&mut self) {
        release_sync_lock(&self.lock_path, &self.owner_token);
    }
}

fn release_sync_lock(lock_path: &Path, owner_token: &str) {
    // Only unlink the lockfile if its current contents still match our unique owner token,
    // ensuring a slow holder never deletes another process's reclaimed lock!
    if let Ok(current) = std::fs::read_to_string(lock_path) {
        if current == owner_token {
            let _ = std::fs::remove_file(lock_path);
        }
    }
}

fn acquire_sync_lock(path: &Path) -> Result<SyncLockGuard, String> {
    use std::io::Write;
    static LOCK_TOKEN_COUNTER: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1);

    let file_name = path
        .file_name()
        .and_then(|s| s.to_str())
        .unwrap_or("live_sync.json");
    let lock_path = path.with_file_name(format!(".{file_name}.lock"));
    let seq = LOCK_TOKEN_COUNTER.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    let owner_token = format!(
        "pid={}:seq={}:ts={}\n",
        std::process::id(),
        seq,
        now_unix_ms()
    );

    for _ in 0..25 {
        match std::fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&lock_path)
        {
            Ok(mut f) => {
                if let Err(e) = f.write_all(owner_token.as_bytes()).and_then(|()| f.flush()) {
                    let _ = std::fs::remove_file(&lock_path);
                    return Err(format!(
                        "Live-Sync-Lock-Token '{}' konnte nicht geschrieben werden: {e}",
                        lock_path.display()
                    ));
                }
                return Ok(SyncLockGuard {
                    lock_path,
                    owner_token,
                });
            }
            Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => {
                // Reclaim stale lock older than 5 seconds (crashed writer)
                if let Ok(meta) = std::fs::metadata(&lock_path) {
                    if let Ok(mtime) = meta.modified() {
                        if mtime.elapsed().map(|d| d.as_secs() >= 5).unwrap_or(false) {
                            let _ = std::fs::remove_file(&lock_path);
                            continue;
                        }
                    }
                }
                std::thread::sleep(std::time::Duration::from_millis(4));
            }
            Err(e) => {
                return Err(format!(
                    "Live-Sync-Lock '{}' konnte nicht erstellt werden: {e}",
                    lock_path.display()
                ));
            }
        }
    }
    Err(format!(
        "Timeout beim Erwerb des Live-Sync-Locks '{}'",
        lock_path.display()
    ))
}

fn publish_envelope_to(
    path: &Path,
    source: LiveSyncSource,
    event: impl Into<String>,
    fit_camera: bool,
    doc: &PartDocument,
    assembly: Option<&AssemblyDocument>,
    min_seq: u64,
) -> Result<u64, String> {
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            std::fs::create_dir_all(parent).map_err(|e| e.to_string())?;
        }
    }

    let _lock_guard = acquire_sync_lock(path)?;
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
        assembly: assembly.cloned(),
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
        assert!(env1.assembly.is_none());
        assert!(env2.assembly.is_none());

        // Verify no leftover temp files
        let entries: Vec<_> = std::fs::read_dir(&dir)
            .unwrap()
            .flatten()
            .map(|e| e.file_name().to_string_lossy().to_string())
            .collect();
        assert_eq!(entries, vec!["live_sync.json".to_string()]);

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn live_sync_assembly_roundtrip_and_backward_compat() {
        let dir = std::env::temp_dir().join(format!(
            "hainbuch_live_sync_asm_test_{}_{}",
            std::process::id(),
            now_unix_ms()
        ));
        let path = dir.join("live_sync.json");

        let doc = PartDocument::empty("CarrierPart");
        let mut asm = AssemblyDocument::sample_hainbuch_chuck_assembly();
        asm.exploded_factor = 0.45;
        if let Some(first) = asm.components.first_mut() {
            first.color = [0.16, 0.24, 0.42];
        }

        // 1. Publish assembly envelope atomically
        let seq1 = publish_assembly_to(
            &path,
            LiveSyncSource::Mcp,
            "cad_assembly_run:sample_chuck",
            true,
            &doc,
            &asm,
            0,
        )
        .expect("publish assembly");
        assert_eq!(seq1, 1);

        let env1 = read_from(&path).expect("read assembly envelope");
        assert_eq!(env1.seq, 1);
        assert!(env1.fit_camera);
        let roundtrip = env1.assembly.expect("expected assembly payload");
        assert_eq!(roundtrip.name, asm.name);
        assert_eq!(roundtrip.components.len(), asm.components.len());
        assert_eq!(roundtrip.mates.len(), asm.mates.len());
        assert!((roundtrip.exploded_factor - 0.45).abs() < 1e-9);
        assert_eq!(roundtrip.components[0].color, [0.16, 0.24, 0.42]);

        // 2. Switching back to part-only publish omits `assembly` cleanly
        let seq2 = publish_to(&path, LiveSyncSource::Mcp, "cad_new_part", true, &doc, seq1)
            .expect("publish part");
        assert_eq!(seq2, 2);
        let raw_part_json = std::fs::read_to_string(&path).expect("read raw json");
        assert!(
            !raw_part_json.contains("\"assembly\""),
            "assembly field should be skipped when None for backward compatibility"
        );
        let env2 = read_from(&path).expect("read part envelope");
        assert!(env2.assembly.is_none());

        // 3. Legacy JSON without `assembly` key deserializes with assembly: None
        let legacy_val = serde_json::json!({
            "schema_version": 1,
            "seq": 7,
            "timestamp_ms": 123456,
            "source": "mcp",
            "source_pid": 999,
            "event": "legacy_event",
            "fit_camera": false,
            "doc": doc
        });
        let legacy_env: LiveSyncEnvelope =
            serde_json::from_value(legacy_val).expect("legacy envelope deserializes");
        assert_eq!(legacy_env.seq, 7);
        assert!(legacy_env.assembly.is_none());

        // Verify no leftover temp files
        let entries: Vec<_> = std::fs::read_dir(&dir)
            .unwrap()
            .flatten()
            .map(|e| e.file_name().to_string_lossy().to_string())
            .collect();
        assert_eq!(entries, vec!["live_sync.json".to_string()]);

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn live_sync_returns_error_on_lock_timeout_without_lockless_write() {
        let dir = std::env::temp_dir().join(format!(
            "hainbuch_live_sync_lock_timeout_test_{}_{}",
            std::process::id(),
            now_unix_ms()
        ));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("live_sync.json");
        let lock_path = dir.join(".live_sync.json.lock");
        std::fs::write(&lock_path, b"held").unwrap();

        let doc = PartDocument::empty("BlockedPart");
        let err = publish_to(&path, LiveSyncSource::Mcp, "blocked", false, &doc, 0)
            .expect_err("must fail with lock timeout error instead of lockless write");
        assert!(
            err.contains("Timeout"),
            "expected lock timeout error, got: {err}"
        );
        assert!(
            !path.exists(),
            "live_sync.json must NOT be written when lock acquisition times out"
        );

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn wave4_live_sync_lock_owner_token_prevents_deleting_another_holders_lock() {
        let dir = std::env::temp_dir().join(format!(
            "hainbuch_live_sync_owner_token_{}_{}",
            std::process::id(),
            now_unix_ms()
        ));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("live_sync.json");

        // 1. Holder A acquires lock and writes its unique owner token
        let guard_a = acquire_sync_lock(&path).expect("acquire lock A");
        let lock_path = guard_a.lock_path.clone();
        let on_disk_a = std::fs::read_to_string(&lock_path).expect("read lock token A");
        assert_eq!(on_disk_a, guard_a.owner_token);
        assert!(on_disk_a.starts_with("pid="));

        // 2. Simulate Holder B reclaiming stale lock and writing its own distinct token
        let other_token = "pid=999999:seq=42:ts=999999999\n";
        std::fs::write(&lock_path, other_token).unwrap();

        // 3. When slow Holder A drops its guard, it MUST NOT delete Holder B's lockfile!
        drop(guard_a);
        assert!(
            lock_path.exists(),
            "slow holder must NOT delete another process's lockfile"
        );
        assert_eq!(std::fs::read_to_string(&lock_path).unwrap(), other_token);

        // 4. Normal acquire + drop deletes the lockfile cleanly when owner token matches
        std::fs::remove_file(&lock_path).unwrap();
        {
            let _guard_b = acquire_sync_lock(&path).expect("acquire lock B");
            assert!(lock_path.exists());
        }
        assert!(
            !lock_path.exists(),
            "matching owner token must cleanly unlink lockfile on drop"
        );

        let _ = std::fs::remove_dir_all(&dir);
    }
}
