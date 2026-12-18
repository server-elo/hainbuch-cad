//! Background non-blocking watcher + atomic publisher connecting `Hainbuch CAD.app`
//! to `hainbuch-mcp` in real time.

use hainbuch_core::assembly::AssemblyDocument;
use hainbuch_core::live_sync::{self, LiveSyncEnvelope, LiveSyncSource};
use hainbuch_core::PartDocument;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{mpsc, Arc};
use std::time::{Duration, SystemTime};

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
                let mut last_meta: Option<(SystemTime, u64)> =
                    live_sync::file_mtime_and_len(&watch_path);
                while !watch_stop.load(Ordering::Relaxed) {
                    std::thread::sleep(Duration::from_millis(120));
                    if watch_stop.load(Ordering::Relaxed) {
                        break;
                    }
                    let cur_meta = live_sync::file_mtime_and_len(&watch_path);
                    if cur_meta.is_none() || cur_meta == last_meta {
                        continue;
                    }
                    last_meta = cur_meta;

                    if let Some(env) = live_sync::read_from(&watch_path) {
                        let known = watch_seq.load(Ordering::Acquire);
                        // Only accept MCP-originated envelopes so two GUI windows never ping-pong
                        let from_mcp = env.source == LiveSyncSource::Mcp;
                        if from_mcp && env.seq > known {
                            watch_seq.store(env.seq, Ordering::Release);
                            if tx.send(env).is_ok() {
                                egui_ctx.request_repaint();
                            } else {
                                break;
                            }
                        }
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
            self.last_seq.store(new_seq, Ordering::Release);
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
            self.last_seq.store(new_seq, Ordering::Release);
        }
    }
}

impl Drop for LiveSyncBridge {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
    }
}
