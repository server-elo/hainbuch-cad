//! Background non-blocking watcher + atomic publisher connecting `Hainbuch CAD.app`
//! to `hainbuch-mcp` in real time.

use hainbuch_core::assembly::AssemblyDocument;
use hainbuch_core::live_sync::{self, LiveSyncEnvelope, LiveSyncSource};
use hainbuch_core::PartDocument;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{mpsc, Arc};
use std::time::{Duration, SystemTime};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum WatchPollOutcome {
    Unchanged,
    TransientReadFailure,
    Ignored,
    Delivered,
    ChannelClosed,
}

fn poll_live_sync_once(
    watch_path: &Path,
    last_meta: &mut Option<(SystemTime, u64)>,
    watch_seq: &AtomicU64,
    tx: &mpsc::Sender<LiveSyncEnvelope>,
) -> WatchPollOutcome {
    let cur_meta = live_sync::file_mtime_and_len(watch_path);
    if cur_meta.is_none() || cur_meta == *last_meta {
        return WatchPollOutcome::Unchanged;
    }

    let Some(env) = live_sync::read_from(watch_path) else {
        // Transient read/parse failure (e.g., mid-write race): do NOT advance `last_meta`
        // or `watch_seq` so the update is retried on the next poll instead of silently dropped.
        return WatchPollOutcome::TransientReadFailure;
    };

    *last_meta = cur_meta;
    let known = watch_seq.load(Ordering::Acquire);
    // Only accept MCP-originated envelopes so two GUI windows never ping-pong
    let from_mcp = env.source == LiveSyncSource::Mcp;
    if from_mcp && env.seq > known {
        let new_seq = env.seq;
        if tx.send(env).is_ok() {
            watch_seq.fetch_max(new_seq, Ordering::AcqRel);
            WatchPollOutcome::Delivered
        } else {
            WatchPollOutcome::ChannelClosed
        }
    } else {
        WatchPollOutcome::Ignored
    }
}

pub struct LiveSyncBridge {
    path: PathBuf,
    rx: mpsc::Receiver<LiveSyncEnvelope>,
    last_seq: Arc<AtomicU64>,
    stop: Arc<AtomicBool>,
    pub sync_count: u64,
}

impl LiveSyncBridge {
    #[cfg(test)]
    pub fn noop_for_test() -> Self {
        let (_tx, rx) = mpsc::channel();
        Self {
            path: std::env::temp_dir().join("hainbuch_noop_live_sync.json"),
            rx,
            last_seq: Arc::new(AtomicU64::new(0)),
            stop: Arc::new(AtomicBool::new(true)),
            sync_count: 0,
        }
    }

    /// Starts the live-sync bridge and spawns a low-overhead watcher thread that wakes
    /// `egui_ctx` immediately whenever `hainbuch-mcp` commits an update.
    pub fn start(path: PathBuf, egui_ctx: egui::Context, initial_seq: u64) -> Self {
        let (tx, rx) = mpsc::channel();
        let last_seq = Arc::new(AtomicU64::new(initial_seq));
        let stop = Arc::new(AtomicBool::new(false));

        let watch_path = path.clone();
        let watch_seq = Arc::clone(&last_seq);
        let watch_stop = Arc::clone(&stop);

        let _ = std::thread::Builder::new()
            .name("hainbuch-live-sync-watcher".into())
            .spawn(move || {
                let mut last_meta: Option<(SystemTime, u64)> = None;
                while !watch_stop.load(Ordering::Relaxed) {
                    std::thread::sleep(Duration::from_millis(120));
                    if watch_stop.load(Ordering::Relaxed) {
                        break;
                    }
                    match poll_live_sync_once(&watch_path, &mut last_meta, &watch_seq, &tx) {
                        WatchPollOutcome::Delivered => egui_ctx.request_repaint(),
                        WatchPollOutcome::ChannelClosed => break,
                        WatchPollOutcome::Unchanged
                        | WatchPollOutcome::TransientReadFailure
                        | WatchPollOutcome::Ignored => {}
                    }
                }
            });

        Self {
            path,
            rx,
            last_seq,
            stop,
            sync_count: 0,
        }
    }

    /// Drains any pending MCP updates and returns the latest envelope (if any).
    pub fn poll_latest(&mut self) -> Option<LiveSyncEnvelope> {
        let mut latest = None;
        while let Ok(env) = self.rx.try_recv() {
            latest = Some(env);
        }
        if latest.is_some() {
            self.sync_count = self.sync_count.saturating_add(1);
        }
        latest
    }

    /// Publishes a committed GUI document update so `hainbuch-mcp` sees edits made in the Mac app.
    pub fn publish_gui(&self, event: &str, doc: &PartDocument) {
        let min_seq = self.last_seq.load(Ordering::Acquire);
        if let Ok(new_seq) =
            live_sync::publish_to(&self.path, LiveSyncSource::Gui, event, false, doc, min_seq)
        {
            self.last_seq.fetch_max(new_seq, Ordering::AcqRel);
        }
    }

    /// Publishes a committed GUI assembly update so `hainbuch-mcp` stays in sync with Assembly edits.
    pub fn publish_gui_assembly(
        &self,
        event: &str,
        doc: &PartDocument,
        assembly: &AssemblyDocument,
    ) {
        let min_seq = self.last_seq.load(Ordering::Acquire);
        if let Ok(new_seq) = live_sync::publish_assembly_to(
            &self.path,
            LiveSyncSource::Gui,
            event,
            false,
            doc,
            assembly,
            min_seq,
        ) {
            self.last_seq.fetch_max(new_seq, Ordering::AcqRel);
        }
    }
}

impl Drop for LiveSyncBridge {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn transient_read_failure_does_not_advance_seq_or_drop_update() {
        let tmp = std::env::temp_dir().join(format!(
            "hainbuch_live_sync_watcher_retry_{}.json",
            std::process::id()
        ));
        let _ = std::fs::remove_file(&tmp);

        let (tx, rx) = mpsc::channel();
        let watch_seq = AtomicU64::new(0);
        let mut last_meta: Option<(SystemTime, u64)> = None;

        // 1. Simulate a mid-write partial/corrupt JSON file
        std::fs::write(&tmp, "{\"seq\": 5, \"source\": \"Mcp\"").expect("write partial json");
        let outcome1 = poll_live_sync_once(&tmp, &mut last_meta, &watch_seq, &tx);
        assert_eq!(outcome1, WatchPollOutcome::TransientReadFailure);
        assert_eq!(
            watch_seq.load(Ordering::Acquire),
            0,
            "watch_seq must not advance on transient read/parse failure"
        );
        assert!(
            last_meta.is_none(),
            "last_meta must not advance on transient read/parse failure"
        );
        assert!(rx.try_recv().is_err());

        // 2. Complete the MCP publish to the same path; next poll MUST deliver it
        let doc = PartDocument::empty("LiveSyncRetryPart");
        let seq = live_sync::publish_to(&tmp, LiveSyncSource::Mcp, "mcp_edit", false, &doc, 0)
            .expect("publish mcp");
        let outcome2 = poll_live_sync_once(&tmp, &mut last_meta, &watch_seq, &tx);
        assert_eq!(outcome2, WatchPollOutcome::Delivered);
        assert_eq!(watch_seq.load(Ordering::Acquire), seq);
        assert!(last_meta.is_some());
        let env = rx.try_recv().expect("must receive retried MCP envelope");
        assert_eq!(env.doc.name, "LiveSyncRetryPart");
        assert_eq!(env.seq, seq);

        // 3. Subsequent poll with unchanged file does not re-deliver
        let outcome3 = poll_live_sync_once(&tmp, &mut last_meta, &watch_seq, &tx);
        assert_eq!(outcome3, WatchPollOutcome::Unchanged);

        let _ = std::fs::remove_file(&tmp);
    }
}
