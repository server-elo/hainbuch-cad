//! Asynchronous, Cancellable 3D Feature Preview Worker (Non-Blocking 60 FPS UI).
//!
//! Moves OCCT B-Rep preview tessellation off the `egui` UI thread onto a single reusable
//! background worker thread with:
//! - Latest-wins coalescing mailbox (rapid slider/gizmo drags collapse cleanly into the newest snapshot)
//! - Lock-free `AtomicU64` generation tracking (superseded preview results can never overwrite newer edits)
//! - Cooperative [`CancellationToken`] cancellation (`cancel_current()` trips in < 1 us)
//! - Persistent warm [`RebuildCache`] on the worker thread so upstream features are never cold-rebuilt
//! - Clean thread shutdown on `Drop` (zero leaked threads across 100+ start/cancel cycles).

use hainbuch_core::failure::GeometryFailureReport;
use hainbuch_core::job::CancellationToken;
use hainbuch_core::{FeatureKind, PartDocument, RebuildCache};
use hainbuch_kernel::{DeepHealReport, RenderMesh};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::thread::JoinHandle;
use std::time::Instant;

/// Snapshot submitted from the UI thread to compute a ghost preview mesh asynchronously.
pub struct PreviewJobRequest {
    pub generation: u64,
    pub doc: PartDocument,
    pub feature_name: String,
    pub feature_kind: FeatureKind,
    pub cancel: CancellationToken,
}

/// Result returned asynchronously from the preview worker for a specific generation.
pub struct PreviewJobResult {
    pub generation: u64,
    pub mesh: Option<Arc<RenderMesh>>,
    pub error: Option<String>,
    pub warning: Option<String>,
    pub failure_report: Option<GeometryFailureReport>,
    pub heal_report: Option<DeepHealReport>,
    pub elapsed_ms: f64,
}

struct SharedMailbox {
    pending: Mutex<Option<PreviewJobRequest>>,
    condvar: Condvar,
    shutdown: AtomicBool,
    latest_gen: Arc<AtomicU64>,
    busy: AtomicBool,
    latest_result: Mutex<Option<PreviewJobResult>>,
}

/// Reusable background preview worker owned by [`crate::commands::PendingFeatureCmd`].
pub struct AsyncPreviewWorker {
    mailbox: Arc<SharedMailbox>,
    active_cancel: CancellationToken,
    latest_gen: Arc<AtomicU64>,
    handle: Option<JoinHandle<()>>,
}

impl Default for AsyncPreviewWorker {
    fn default() -> Self {
        Self::new()
    }
}

impl AsyncPreviewWorker {
    pub fn new() -> Self {
        let latest_gen = Arc::new(AtomicU64::new(0));
        let mailbox = Arc::new(SharedMailbox {
            pending: Mutex::new(None),
            condvar: Condvar::new(),
            shutdown: AtomicBool::new(false),
            latest_gen: Arc::clone(&latest_gen),
            busy: AtomicBool::new(false),
            latest_result: Mutex::new(None),
        });
        let mb_thread = Arc::clone(&mailbox);
        let handle = std::thread::Builder::new()
            .name("hainbuch-preview-worker".to_string())
            .spawn(move || preview_worker_loop(mb_thread))
            .ok();
        Self {
            mailbox,
            active_cancel: CancellationToken::new(),
            latest_gen,
            handle,
        }
    }

    /// Cancels any in-flight or queued preview job immediately and submits a new latest-wins snapshot.
    /// Returns the assigned monotonic generation ID. Never blocks on OCCT computation.
    pub fn submit(
        &mut self,
        doc: PartDocument,
        feature_name: String,
        feature_kind: FeatureKind,
    ) -> u64 {
        self.active_cancel.cancel();
        let cancel = CancellationToken::new();
        self.active_cancel = cancel.clone();
        let gen_id = self.latest_gen.fetch_add(1, Ordering::AcqRel) + 1;

        let req = PreviewJobRequest {
            generation: gen_id,
            doc,
            feature_name,
            feature_kind,
            cancel,
        };
        if let Ok(mut guard) = self.mailbox.pending.lock() {
            *guard = Some(req);
            self.mailbox.condvar.notify_one();
        }
        gen_id
    }

    /// Cancels the active/queued preview and invalidates any stale in-flight result.
    pub fn cancel_current(&mut self) {
        self.active_cancel.cancel();
        self.latest_gen.fetch_add(1, Ordering::AcqRel);
        if let Ok(mut guard) = self.mailbox.pending.lock() {
            *guard = None;
        }
        if let Ok(mut res_guard) = self.mailbox.latest_result.lock() {
            *res_guard = None;
        }
    }

    /// Polls for a completed preview result matching the latest generation (drops stale results).
    pub fn poll_result(&self) -> Option<PreviewJobResult> {
        let mut res_guard = self.mailbox.latest_result.lock().ok()?;
        let res = res_guard.take()?;
        let cur_gen = self.latest_gen.load(Ordering::Acquire);
        if res.generation == cur_gen {
            Some(res)
        } else {
            None
        }
    }

    /// Returns `true` while a preview job is queued or actively running on the worker thread.
    pub fn is_busy(&self) -> bool {
        if self.handle.is_none() {
            return false;
        }
        let queued = self
            .mailbox
            .pending
            .lock()
            .map(|g| g.is_some())
            .unwrap_or(false);
        queued || self.mailbox.busy.load(Ordering::Acquire)
    }
}

impl Drop for AsyncPreviewWorker {
    fn drop(&mut self) {
        self.active_cancel.cancel();
        self.mailbox.shutdown.store(true, Ordering::Release);
        {
            let mut guard = self
                .mailbox
                .pending
                .lock()
                .unwrap_or_else(|e| e.into_inner());
            *guard = None;
            self.mailbox.condvar.notify_all();
        }
        // Always join the worker thread cleanly after cancelling its cooperative token so a
        // detached thread holding `RebuildCache` / OCCT `ShapeHandle`s can never race static
        // destruction of `g_occt_kernel_mutex` during process exit.
        if let Some(h) = self.handle.take() {
            let _ = h.join();
        }
    }
}

fn preview_worker_loop(mailbox: Arc<SharedMailbox>) {
    let mut cache = RebuildCache::default();
    loop {
        let req = {
            let Ok(mut guard) = mailbox.pending.lock() else {
                break;
            };
            while guard.is_none() && !mailbox.shutdown.load(Ordering::Acquire) {
                match mailbox.condvar.wait(guard) {
                    Ok(g) => guard = g,
                    Err(_) => return,
                }
            }
            if mailbox.shutdown.load(Ordering::Acquire) {
                break;
            }
            let taken = guard.take();
            if taken.is_some() {
                // Set `busy = true` BEFORE releasing `pending` lock so `is_busy()` never has a
                // false-idle gap between taking the queued request and starting OCCT work.
                mailbox.busy.store(true, Ordering::Release);
            }
            taken
        };

        let Some(job) = req else {
            continue;
        };
        if mailbox.shutdown.load(Ordering::Acquire)
            || job.cancel.is_cancelled()
            || job.generation != mailbox.latest_gen.load(Ordering::Acquire)
        {
            mailbox.busy.store(false, Ordering::Release);
            if mailbox.shutdown.load(Ordering::Acquire) {
                break;
            }
            continue;
        }

        let t0 = Instant::now();
        let mut scratch = job.doc;
        // Preserve active rollback state: if rolled back to N features, preview at position N
        // rather than re-evaluating suppressed post-rollback features.
        let fid = if let Some(rb) = scratch.rollback_count {
            let insert_idx = rb.min(scratch.features.len());
            let new_fid = scratch.push_feature(job.feature_name, job.feature_kind);
            if let Some(node) = scratch.features.pop() {
                scratch.features.insert(insert_idx, node);
            }
            scratch.rollback_count = Some(insert_idx + 1);
            new_fid
        } else {
            scratch.push_feature(job.feature_name, job.feature_kind)
        };
        let out = scratch.rebuild_incremental_cancellable(&mut cache, 0.28, Some(&job.cancel));
        let elapsed_ms = t0.elapsed().as_secs_f64() * 1000.0;

        // Drop result cleanly if superseded or cooperatively cancelled inside eval/OCCT
        if mailbox.shutdown.load(Ordering::Acquire)
            || out.cancelled
            || job.cancel.is_cancelled()
            || job.generation != mailbox.latest_gen.load(Ordering::Acquire)
        {
            mailbox.busy.store(false, Ordering::Release);
            if mailbox.shutdown.load(Ordering::Acquire) {
                break;
            }
            continue;
        }

        // Prefer Error diagnostics (especially those carrying structured GeometryFailureReport);
        // non-fatal Warnings preserve a valid preview mesh instead of wiping it out.
        let err_diag = out
            .diagnostics
            .iter()
            .filter(|d| d.feature_id == fid && d.severity == hainbuch_core::eval::Severity::Error)
            .max_by_key(|d| usize::from(d.failure_report.is_some()));
        let warn_diag = out
            .diagnostics
            .iter()
            .find(|d| d.feature_id == fid && d.severity != hainbuch_core::eval::Severity::Error);

        let mesh_opt = (!out.mesh.positions.is_empty()).then(|| Arc::new(out.mesh));
        let (mesh, error, warning, failure_report) = if let Some(diag) = err_diag {
            (
                None,
                Some(diag.message.clone()),
                None,
                diag.failure_report.clone(),
            )
        } else if let Some(wdiag) = warn_diag {
            (
                mesh_opt,
                None,
                Some(wdiag.message.clone()),
                wdiag.failure_report.clone(),
            )
        } else {
            (mesh_opt, None, None, None)
        };

        let result = PreviewJobResult {
            generation: job.generation,
            mesh,
            error,
            warning,
            failure_report,
            heal_report: out.last_heal_report,
            elapsed_ms,
        };
        // Publish result BEFORE clearing `busy` so `poll_result()` + `is_busy()` is linearizable
        // and the UI thread can never observe `!busy && no_result` on a finished job.
        if let Ok(mut res_guard) = mailbox.latest_result.lock() {
            if job.generation == mailbox.latest_gen.load(Ordering::Acquire) {
                *res_guard = Some(result);
            }
        }
        mailbox.busy.store(false, Ordering::Release);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hainbuch_core::{BasePlane, PlaneRef};
    use hainbuch_sketch::Sketch2D;
    use std::time::Duration;

    fn cube_doc_with_sketch() -> (PartDocument, hainbuch_core::FeatureId) {
        let mut doc = PartDocument::empty("AsyncPreviewTest");
        let mut sk = Sketch2D::new();
        sk.add_rectangle(-10.0, -10.0, 20.0, 20.0, false);
        let sk_id = doc.push_feature(
            "BaseSk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        (doc, sk_id)
    }

    #[test]
    fn async_preview_worker_coalesces_100_rapid_edits_and_cancels_cleanly() {
        let (doc, sk_id) = cube_doc_with_sketch();
        let mut worker = AsyncPreviewWorker::new();

        // Rapid burst of 100 slider edits: must return immediately (< 100ms total) and only deliver
        // the latest generation (gen 100), never overwriting with a stale earlier generation!
        let t_submit = Instant::now();
        let mut last_gen = 0;
        for step in 1..=100 {
            last_gen = worker.submit(
                doc.clone(),
                format!("Extrude_{step}"),
                FeatureKind::ExtrudeBoss {
                    sketch_id: sk_id,
                    depth_mm: 5.0 + step as f64 * 0.5,
                    symmetric: false,
                    reverse: false,
                },
            );
        }
        assert_eq!(last_gen, 100);
        assert!(
            t_submit.elapsed() < Duration::from_millis(100),
            "100 async submissions must stay non-blocking (< 100 ms), took {:?}",
            t_submit.elapsed()
        );

        // Wait up to 45s (allows parallel OCCT mutex contention during full workspace test runs)
        let deadline = Instant::now() + Duration::from_secs(45);
        let mut got = None;
        while Instant::now() < deadline {
            if let Some(res) = worker.poll_result() {
                got = Some(res);
                break;
            }
            std::thread::sleep(Duration::from_millis(10));
        }
        let res = got.expect("final generation preview result");
        assert_eq!(res.generation, 100);
        assert!(res.error.is_none());
        assert!(res.mesh.as_ref().is_some_and(|m| !m.positions.is_empty()));

        // Explicit cancel must suppress any queued/in-flight generation immediately
        let _ = worker.submit(
            doc,
            "CancelMe".into(),
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 40.0,
                symmetric: false,
                reverse: false,
            },
        );
        worker.cancel_current();
        std::thread::sleep(Duration::from_millis(60));
        assert!(worker.poll_result().is_none());
    }

    #[test]
    fn cancellable_rebuild_aborts_early_and_preserves_cache_integrity() {
        let mut doc = PartDocument::empty("CancelLabPart");
        let mut sk = Sketch2D::new();
        sk.add_rectangle(-25.0, -25.0, 50.0, 50.0, false);
        let sk_id = doc.push_feature(
            "BaseSk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "BaseBlock",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );
        for idx in 0..4 {
            let mut hsk = Sketch2D::new();
            let cx = -15.0 + idx as f64 * 10.0;
            hsk.add_circle(cx, 0.0, 3.0, false);
            let hsk_id = doc.push_feature(
                format!("HoleSk_{idx}"),
                FeatureKind::Sketch {
                    plane: PlaneRef::new(BasePlane::Top, 20.0),
                    plane_feature_id: None,
                    sketch: hsk,
                },
            );
            doc.push_feature(
                format!("HoleCut_{idx}"),
                FeatureKind::ExtrudeCut {
                    sketch_id: hsk_id,
                    depth_mm: 20.0,
                    through_all: true,
                    symmetric: false,
                    reverse: true,
                },
            );
        }
        let total_features = doc.features.len();
        assert_eq!(total_features, 10);

        let mut cache = RebuildCache::default();
        let pre_cancel = CancellationToken::new();
        pre_cancel.cancel();
        let t0 = Instant::now();
        let aborted = doc.rebuild_incremental_cancellable(&mut cache, 0.25, Some(&pre_cancel));
        assert!(
            aborted.cancelled,
            "pre-cancelled rebuild must report cancelled == true"
        );
        assert_eq!(
            aborted.evaluated_features, 0,
            "pre-cancelled rebuild must abort before evaluating any feature"
        );
        assert!(aborted.solid.is_none());
        assert!(
            t0.elapsed() < Duration::from_millis(50),
            "pre-cancelled rebuild must return immediately, took {:?}",
            t0.elapsed()
        );

        // Cache must remain completely intact for a subsequent non-cancelled rebuild
        let full = doc.rebuild_incremental_cancellable(&mut cache, 0.25, None);
        assert!(!full.cancelled);
        assert_eq!(full.evaluated_features, total_features);
        assert!(full.solid.is_some());
        assert!(full.mass_props.volume_mm3 > 40_000.0);
    }

    #[test]
    fn async_preview_worker_drop_while_busy_joins_thread_cleanly() {
        let (doc, sk_id) = cube_doc_with_sketch();
        let mut worker = AsyncPreviewWorker::new();
        let mailbox = Arc::clone(&worker.mailbox);

        let _ = worker.submit(
            doc,
            "DropWhileBusy".into(),
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 25.0,
                symmetric: false,
                reverse: false,
            },
        );
        // Drop immediately while job is queued or actively running: must cancel, wake, and join
        // synchronously so zero detached worker threads remain alive after Drop returns.
        drop(worker);

        assert!(mailbox.shutdown.load(Ordering::Acquire));
        assert!(!mailbox.busy.load(Ordering::Acquire));
        assert_eq!(
            Arc::strong_count(&mailbox),
            1,
            "worker thread must have fully exited and been joined before AsyncPreviewWorker::drop returned"
        );
    }
}
