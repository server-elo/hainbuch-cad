//! Asynchronous, Cancellable 3D Feature Preview Worker (Non-Blocking 60 FPS UI).
//!
//! Moves OCCT B-Rep preview tessellation off the `egui` UI thread onto a single reusable
//! background worker thread with:
//! - Immutable cryptographic [`PreviewRequestIdentity`] binding every request and result to
//!   document name, canonical document hash, active B-Rep solid SHA-256, resolved planes / TNP
//!   fingerprint, feature name, and canonical feature kind / selection / edit-index hash
//! - Latest-wins coalescing mailbox (rapid slider/gizmo drags collapse cleanly into the newest snapshot)
//! - Lock-free `AtomicU64` generation tracking with pre-debounce invalidation
//!   ([`AsyncPreviewWorker::invalidate_before_generation`]) that cancels/purges superseded jobs
//!   without ever dropping a newer in-flight or completed job
//! - Fail-closed generation + identity harvesting ([`AsyncPreviewWorker::poll_result_for`])
//! - Cooperative [`CancellationToken`] cancellation (`cancel_current()` trips in < 1 us)
//! - Persistent warm [`RebuildCache`] on the worker thread so upstream features are never cold-rebuilt
//! - Clean thread shutdown on `Drop` (zero leaked threads across 100+ start/cancel cycles).
//!
//! Note: Ghost preview geometry is an interactive visual/diagnostic aid and is NOT an
//! authoritative manufacturing release artifact.

use hainbuch_core::drawing::sha256_hex;
use hainbuch_core::evidence::ContentHash;
use hainbuch_core::failure::GeometryFailureReport;
use hainbuch_core::job::CancellationToken;
use hainbuch_core::tnp::TnpRegistry;
use hainbuch_core::{
    FeatureKind, PartDocument, RebuildCache, ResolvedRefPlane, SurfaceSeamContinuityReport,
};
#[cfg(test)]
use hainbuch_kernel::MassProperties;
use hainbuch_kernel::{BrepSolid, DeepHealReport, RenderMesh};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::thread::JoinHandle;
use std::time::Instant;

/// Immutable cryptographic identity of a 3D feature preview request.
///
/// Captures the full preview context (document name, canonical document content hash,
/// active B-Rep solid SHA-256, resolved reference planes / TNP provenance digest,
/// feature name, and canonical feature kind / selections / edit-index hash) so a stale
/// worker result from an earlier input, selection, Undo/Redo, or document switch can
/// NEVER be accepted as current — even if generation numbers collide.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PreviewRequestIdentity {
    pub doc_name: String,
    pub doc_content_hash: String,
    pub brep_solid_sha256: String,
    pub tnp_fingerprint_sha256: String,
    pub feature_name: String,
    pub feature_kind_sha256: String,
    pub combined_sha256: String,
}

impl PreviewRequestIdentity {
    /// Computes the deterministic SHA-256 identity of a live preview request context.
    #[allow(clippy::too_many_arguments)]
    pub fn compute(
        doc: &PartDocument,
        resolved_planes: &[ResolvedRefPlane],
        solid: Option<&BrepSolid>,
        existing_mesh: Option<&RenderMesh>,
        tnp_registry: Option<&TnpRegistry>,
        feature_name: &str,
        feature_kind: &FeatureKind,
        edit_index: Option<usize>,
        stage_tag: Option<&str>,
    ) -> Self {
        let doc_name = doc.name.clone();
        let doc_content_hash = ContentHash::from_json(doc).0;
        let brep_solid_sha256 = match solid {
            Some(s) => match s.canonical_brep_sha256() {
                Ok(hash) => hash,
                Err(err) => format!("ERR:{:?}", err.code),
            },
            None => "NONE".to_string(),
        };
        let tnp_fingerprint_sha256 =
            compute_tnp_and_context_fingerprint(doc, resolved_planes, existing_mesh, tnp_registry);
        let feature_name_owned = feature_name.to_string();
        let feature_kind_sha256 = ContentHash::from_json(&(feature_kind, edit_index, stage_tag)).0;
        let combined_sha256 = ContentHash::from_json(&(
            "hainbuch-preview-request-identity-v1",
            &doc_name,
            &doc_content_hash,
            &brep_solid_sha256,
            &tnp_fingerprint_sha256,
            &feature_name_owned,
            &feature_kind_sha256,
        ))
        .0;

        Self {
            doc_name,
            doc_content_hash,
            brep_solid_sha256,
            tnp_fingerprint_sha256,
            feature_name: feature_name_owned,
            feature_kind_sha256,
            combined_sha256,
        }
    }
}

#[inline]
fn canonical_f64_bits(v: f64) -> u64 {
    if v.is_nan() {
        u64::MAX
    } else if v == 0.0 {
        0
    } else {
        v.to_bits()
    }
}

#[inline]
fn canonical_f32_bits(v: f32) -> u32 {
    if v.is_nan() {
        u32::MAX
    } else if v == 0.0 {
        0
    } else {
        v.to_bits()
    }
}

fn compute_tnp_and_context_fingerprint(
    doc: &PartDocument,
    resolved_planes: &[ResolvedRefPlane],
    existing_mesh: Option<&RenderMesh>,
    tnp_registry: Option<&TnpRegistry>,
) -> String {
    let planes_hash = ContentHash::from_json(&resolved_planes).0;
    let doc_tnp_refs_hash = ContentHash::from_json(&(&doc.tnp_face_refs, &doc.tnp_edge_refs)).0;
    let live_tnp_hash = match tnp_registry {
        Some(reg) => ContentHash::from_json(reg).0,
        None => "NO_LIVE_TNP_REGISTRY".to_string(),
    };

    let mut mesh_bytes = Vec::with_capacity(256);
    match existing_mesh {
        Some(m) => {
            mesh_bytes.extend_from_slice(b"MESH_V1\0");
            mesh_bytes.extend_from_slice(&(m.positions.len() as u64).to_le_bytes());
            mesh_bytes.extend_from_slice(&(m.indices.len() as u64).to_le_bytes());
            mesh_bytes.extend_from_slice(&(m.faces.len() as u64).to_le_bytes());
            mesh_bytes.extend_from_slice(&(m.edges.len() as u64).to_le_bytes());
            for o in m.origin_offset_mm {
                mesh_bytes.extend_from_slice(&canonical_f64_bits(o).to_le_bytes());
            }
            for f in &m.faces {
                mesh_bytes.extend_from_slice(&f.id.to_le_bytes());
                mesh_bytes.extend_from_slice(&canonical_f64_bits(f.area_mm2).to_le_bytes());
                mesh_bytes.extend_from_slice(&canonical_f64_bits(f.radius_mm).to_le_bytes());
                mesh_bytes.push(u8::from(f.is_planar));
                mesh_bytes.push(u8::from(f.is_cylindrical));
                mesh_bytes.push(u8::from(f.is_internal));
                for c in f.normal {
                    mesh_bytes.extend_from_slice(&canonical_f32_bits(c).to_le_bytes());
                }
                for c in f.centroid_world_f64() {
                    mesh_bytes.extend_from_slice(&canonical_f64_bits(c).to_le_bytes());
                }
            }
            for e in &m.edges {
                mesh_bytes.extend_from_slice(&e.id.to_le_bytes());
                mesh_bytes.extend_from_slice(&canonical_f64_bits(e.length_mm).to_le_bytes());
                for c in e.midpoint {
                    mesh_bytes.extend_from_slice(&canonical_f32_bits(c).to_le_bytes());
                }
                mesh_bytes.extend_from_slice(&(e.face_ids.len() as u64).to_le_bytes());
                for fid in &e.face_ids {
                    mesh_bytes.extend_from_slice(&fid.to_le_bytes());
                }
            }
        }
        None => {
            mesh_bytes.extend_from_slice(b"NO_EXISTING_MESH");
        }
    }
    let mesh_topo_hash = sha256_hex(&mesh_bytes);

    let mut payload = Vec::with_capacity(320);
    payload.extend_from_slice(b"hainbuch-preview-tnp-context-v1\0");
    payload.extend_from_slice(planes_hash.as_bytes());
    payload.push(0);
    payload.extend_from_slice(doc_tnp_refs_hash.as_bytes());
    payload.push(0);
    payload.extend_from_slice(live_tnp_hash.as_bytes());
    payload.push(0);
    payload.extend_from_slice(mesh_topo_hash.as_bytes());
    sha256_hex(&payload)
}

/// Snapshot submitted from the UI thread to compute a ghost preview mesh asynchronously.
pub struct PreviewJobRequest {
    pub generation: u64,
    pub identity: PreviewRequestIdentity,
    pub doc: PartDocument,
    pub feature_name: String,
    pub feature_kind: FeatureKind,
    pub cancel: CancellationToken,
}

/// Result returned asynchronously from the preview worker for a specific `(generation, identity)`.
pub struct PreviewJobResult {
    pub generation: u64,
    pub identity: PreviewRequestIdentity,
    pub mesh: Option<Arc<RenderMesh>>,
    #[cfg(test)]
    pub mass_props: Option<MassProperties>,
    #[cfg(test)]
    pub brep_sha256: Option<String>,
    #[cfg(test)]
    pub tnp_registry: Option<TnpRegistry>,
    pub error: Option<String>,
    pub warning: Option<String>,
    pub failure_report: Option<GeometryFailureReport>,
    pub heal_report: Option<DeepHealReport>,
    pub surface_continuity: Option<SurfaceSeamContinuityReport>,
    pub elapsed_ms: f64,
}

#[cfg(test)]
struct PublishGateState {
    target_generation: u64,
    arrived: bool,
    released: bool,
    finished: bool,
}

#[cfg(test)]
struct PublishGate {
    state: Mutex<PublishGateState>,
    cv: Condvar,
}

/// Deterministic test synchronization handle that pauses a target worker generation right after
/// OCCT finishes computing and right before its publish/drop decision (zero `thread::sleep`).
#[cfg(test)]
pub struct PreviewTestGateHandle {
    gate: Arc<PublishGate>,
}

#[cfg(test)]
impl PreviewTestGateHandle {
    /// Blocks until the worker thread reaches the publish boundary for `target_generation`.
    pub fn wait_until_arrived(&self, timeout: std::time::Duration) -> bool {
        let Ok(mut guard) = self.gate.state.lock() else {
            return false;
        };
        let deadline = Instant::now() + timeout;
        while !guard.arrived {
            let Some(rem) = deadline.checked_duration_since(Instant::now()) else {
                return false;
            };
            match self.gate.cv.wait_timeout(guard, rem) {
                Ok((g, _)) => guard = g,
                Err(_) => return false,
            }
        }
        true
    }

    /// Releases the paused worker generation to proceed through its publish/drop gate.
    pub fn release(&self) {
        if let Ok(mut guard) = self.gate.state.lock() {
            guard.released = true;
            self.gate.cv.notify_all();
        }
    }

    /// Blocks until the released worker generation has completed its publish/drop step.
    pub fn wait_until_finished(&self, timeout: std::time::Duration) -> bool {
        let Ok(mut guard) = self.gate.state.lock() else {
            return false;
        };
        let deadline = Instant::now() + timeout;
        while !guard.finished {
            let Some(rem) = deadline.checked_duration_since(Instant::now()) else {
                return false;
            };
            match self.gate.cv.wait_timeout(guard, rem) {
                Ok((g, _)) => guard = g,
                Err(_) => return false,
            }
        }
        true
    }
}

struct SharedMailbox {
    pending: Mutex<Option<PreviewJobRequest>>,
    condvar: Condvar,
    shutdown: AtomicBool,
    latest_gen: Arc<AtomicU64>,
    active_gen: AtomicU64,
    busy: AtomicBool,
    latest_result: Mutex<Option<PreviewJobResult>>,
    stale_discarded: AtomicU64,
    #[cfg(test)]
    state_mu: Mutex<u64>,
    #[cfg(test)]
    state_cv: Condvar,
    #[cfg(test)]
    publish_gate: Mutex<Option<Arc<PublishGate>>>,
}

/// Reusable background preview worker owned by [`crate::commands::PendingFeatureCmd`].
pub struct AsyncPreviewWorker {
    mailbox: Arc<SharedMailbox>,
    active_cancel: CancellationToken,
    active_job_gen: u64,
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
            active_gen: AtomicU64::new(0),
            busy: AtomicBool::new(false),
            latest_result: Mutex::new(None),
            stale_discarded: AtomicU64::new(0),
            #[cfg(test)]
            state_mu: Mutex::new(0),
            #[cfg(test)]
            state_cv: Condvar::new(),
            #[cfg(test)]
            publish_gate: Mutex::new(None),
        });
        let mb_thread = Arc::clone(&mailbox);
        let handle = std::thread::Builder::new()
            .name("hainbuch-preview-worker".to_string())
            .spawn(move || preview_worker_loop(mb_thread))
            .ok();
        Self {
            mailbox,
            active_cancel: CancellationToken::new(),
            active_job_gen: 0,
            latest_gen,
            handle,
        }
    }

    /// Cancels any in-flight or queued preview job immediately and submits a new latest-wins snapshot
    /// with an auto-incremented monotonic generation ID and computed [`PreviewRequestIdentity`].
    /// Never blocks on OCCT computation.
    #[cfg(test)]
    pub fn submit(
        &mut self,
        doc: PartDocument,
        feature_name: String,
        feature_kind: FeatureKind,
    ) -> u64 {
        let gen_id = self.latest_gen.load(Ordering::Acquire).saturating_add(1);
        let identity = PreviewRequestIdentity::compute(
            &doc,
            &[],
            None,
            None,
            None,
            &feature_name,
            &feature_kind,
            None,
            None,
        );
        self.submit_with_generation(gen_id, identity, doc, feature_name, feature_kind)
    }

    /// Submits a preview job stamped with an explicit monotonic `generation` and immutable
    /// [`PreviewRequestIdentity`]. Rejects stale submissions whose `generation < latest_gen`
    /// fail-closed without disturbing any newer queued or active job.
    pub fn submit_with_generation(
        &mut self,
        generation: u64,
        identity: PreviewRequestIdentity,
        doc: PartDocument,
        feature_name: String,
        feature_kind: FeatureKind,
    ) -> u64 {
        let cur_floor = self.latest_gen.load(Ordering::Acquire);
        if generation < cur_floor {
            let total = self.mailbox.stale_discarded.fetch_add(1, Ordering::AcqRel) + 1;
            log::debug!(
                "preview worker rejected stale submission gen={generation} < floor={cur_floor} (total_discarded={total})"
            );
            return cur_floor;
        }

        self.active_cancel.cancel();
        let cancel = CancellationToken::new();
        self.active_cancel = cancel.clone();
        self.active_job_gen = generation;
        self.latest_gen.fetch_max(generation, Ordering::AcqRel);

        if let Ok(mut res_guard) = self.mailbox.latest_result.lock() {
            if let Some(existing) = res_guard.as_ref() {
                if existing.generation < generation
                    || (existing.generation == generation && existing.identity != identity)
                {
                    *res_guard = None;
                    self.mailbox.stale_discarded.fetch_add(1, Ordering::AcqRel);
                }
            }
        }

        let req = PreviewJobRequest {
            generation,
            identity,
            doc,
            feature_name,
            feature_kind,
            cancel,
        };
        if let Ok(mut guard) = self.mailbox.pending.lock() {
            let allow_replace = guard
                .as_ref()
                .is_none_or(|existing| generation >= existing.generation);
            if allow_replace {
                *guard = Some(req);
                self.mailbox.condvar.notify_one();
            }
        }
        generation
    }

    /// Immediately invalidates any queued, running, or completed worker job strictly older than
    /// `min_valid_gen` (pre-debounce invalidation) WITHOUT cancelling or dropping any job whose
    /// generation is `>= min_valid_gen`.
    pub fn invalidate_before_generation(&mut self, min_valid_gen: u64) {
        self.latest_gen.fetch_max(min_valid_gen, Ordering::AcqRel);
        if self.active_job_gen < min_valid_gen {
            self.active_cancel.cancel();
        }
        if let Ok(mut guard) = self.mailbox.pending.lock() {
            if guard
                .as_ref()
                .is_some_and(|req| req.generation < min_valid_gen)
            {
                *guard = None;
            }
        }
        if let Ok(mut res_guard) = self.mailbox.latest_result.lock() {
            if res_guard
                .as_ref()
                .is_some_and(|res| res.generation < min_valid_gen)
            {
                *res_guard = None;
                self.mailbox.stale_discarded.fetch_add(1, Ordering::AcqRel);
            }
        }
    }

    /// Cancels the active/queued preview and invalidates any stale in-flight result.
    #[cfg(test)]
    pub fn cancel_current(&mut self) {
        let next_gen = self.latest_gen.fetch_add(1, Ordering::AcqRel) + 1;
        self.active_cancel.cancel();
        self.active_job_gen = next_gen;
        if let Ok(mut guard) = self.mailbox.pending.lock() {
            *guard = None;
        }
        if let Ok(mut res_guard) = self.mailbox.latest_result.lock() {
            if res_guard.take().is_some() {
                self.mailbox.stale_discarded.fetch_add(1, Ordering::AcqRel);
            }
        }
    }

    /// Polls for a completed preview result matching the latest generation (drops older stale
    /// results, preserves any strictly newer generation untouched).
    #[cfg(test)]
    pub fn poll_result(&self) -> Option<PreviewJobResult> {
        let mut res_guard = self.mailbox.latest_result.lock().ok()?;
        let cur_gen = self.latest_gen.load(Ordering::Acquire);
        let res_gen = res_guard.as_ref()?.generation;
        if res_gen < cur_gen {
            *res_guard = None;
            self.mailbox.stale_discarded.fetch_add(1, Ordering::AcqRel);
            None
        } else if res_gen == cur_gen {
            res_guard.take()
        } else {
            // Strictly newer generation exists; never drop it.
            None
        }
    }

    /// Fail-closed harvest requiring BOTH exact `generation == expected_gen` AND exact
    /// `identity == *expected_identity`.
    ///
    /// - Older (`res.generation < expected_gen`) or identity-mismatched
    ///   (`res.generation == expected_gen && res.identity != *expected_identity`) results are
    ///   dropped fail-closed and counted in [`Self::stale_discarded_count`].
    /// - Strictly newer results (`res.generation > expected_gen`) are NEVER dropped or cleared.
    pub fn poll_result_for(
        &self,
        expected_gen: u64,
        expected_identity: &PreviewRequestIdentity,
    ) -> Option<PreviewJobResult> {
        let mut res_guard = self.mailbox.latest_result.lock().ok()?;
        let res_gen = res_guard.as_ref()?.generation;
        if res_gen > expected_gen {
            return None;
        }
        let res = res_guard.take()?;
        if res.generation == expected_gen && res.identity == *expected_identity {
            Some(res)
        } else {
            self.mailbox.stale_discarded.fetch_add(1, Ordering::AcqRel);
            None
        }
    }

    /// Discards any stale completed result strictly older than `min_valid_gen` (or matching
    /// `min_valid_gen` with a mismatched identity) without harvesting valid results or clearing
    /// any strictly newer result. Returns the number of stale results discarded (`0` or `1`).
    pub fn discard_stale_results(
        &self,
        min_valid_gen: u64,
        expected_identity: Option<&PreviewRequestIdentity>,
    ) -> u64 {
        let Ok(mut res_guard) = self.mailbox.latest_result.lock() else {
            return 0;
        };
        let is_stale = match res_guard.as_ref() {
            Some(res) if res.generation < min_valid_gen => true,
            Some(res) if res.generation == min_valid_gen => {
                expected_identity.is_some_and(|expected| res.identity != *expected)
            }
            _ => false,
        };
        if is_stale {
            *res_guard = None;
            self.mailbox.stale_discarded.fetch_add(1, Ordering::AcqRel);
            1
        } else {
            0
        }
    }

    /// Returns the total count of stale or identity-mismatched preview results rejected fail-closed.
    #[cfg(test)]
    pub fn stale_discarded_count(&self) -> u64 {
        self.mailbox.stale_discarded.load(Ordering::Acquire)
    }

    /// Returns the highest generation currently accepted/invalidated by this worker.
    #[cfg(test)]
    pub fn latest_generation(&self) -> u64 {
        self.latest_gen.load(Ordering::Acquire)
    }

    /// Returns `true` while a non-superseded preview job (`generation >= latest_gen`) is queued
    /// or actively running on the worker thread.
    pub fn is_busy(&self) -> bool {
        if self.handle.is_none() {
            return false;
        }
        let min_gen = self.latest_gen.load(Ordering::Acquire);
        let queued = self
            .mailbox
            .pending
            .lock()
            .map(|g| g.as_ref().is_some_and(|req| req.generation >= min_gen))
            .unwrap_or(false);
        let active_busy = self.mailbox.busy.load(Ordering::Acquire)
            && self.mailbox.active_gen.load(Ordering::Acquire) >= min_gen;
        queued || active_busy
    }

    /// Deterministic test hook: installs a barrier that pauses the worker thread right after
    /// finishing OCCT evaluation for `target_generation` and right before publish/drop.
    #[cfg(test)]
    pub fn install_publish_gate_for_test(&self, target_generation: u64) -> PreviewTestGateHandle {
        let gate = Arc::new(PublishGate {
            state: Mutex::new(PublishGateState {
                target_generation,
                arrived: false,
                released: false,
                finished: false,
            }),
            cv: Condvar::new(),
        });
        if let Ok(mut slot) = self.mailbox.publish_gate.lock() {
            *slot = Some(Arc::clone(&gate));
        }
        PreviewTestGateHandle { gate }
    }

    /// Deterministic test hook: injects a completed [`PreviewJobResult`] directly into the
    /// worker's result slot (e.g. simulating a late/forged arrival during debounce or after cancel).
    /// Intentionally does NOT advance `state_mu`, which strictly tracks real worker completions.
    #[cfg(test)]
    pub fn inject_completed_result_for_test(&self, result: PreviewJobResult) {
        if let Ok(mut res_guard) = self.mailbox.latest_result.lock() {
            *res_guard = Some(result);
        }
    }

    /// Deterministic test hook: waits on the worker's completion condition variable until
    /// `generation` has settled (published or dropped) without using `thread::sleep`.
    #[cfg(test)]
    pub fn wait_until_generation_settled_for_test(
        &self,
        generation: u64,
        timeout: std::time::Duration,
    ) -> bool {
        let Ok(mut guard) = self.mailbox.state_mu.lock() else {
            return false;
        };
        let deadline = Instant::now() + timeout;
        while *guard < generation {
            let Some(rem) = deadline.checked_duration_since(Instant::now()) else {
                return false;
            };
            match self.mailbox.state_cv.wait_timeout(guard, rem) {
                Ok((g, _)) => guard = g,
                Err(_) => return false,
            }
        }
        true
    }
}

impl Drop for AsyncPreviewWorker {
    fn drop(&mut self) {
        self.active_cancel.cancel();
        self.mailbox.shutdown.store(true, Ordering::Release);
        #[cfg(test)]
        if let Ok(slot) = self.mailbox.publish_gate.lock() {
            if let Some(ref gate) = *slot {
                if let Ok(mut gs) = gate.state.lock() {
                    gs.released = true;
                    gate.cv.notify_all();
                }
            }
        }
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

#[cfg(test)]
fn notify_generation_settled(mailbox: &SharedMailbox, generation: u64) {
    if let Ok(mut guard) = mailbox.state_mu.lock() {
        if generation > *guard {
            *guard = generation;
        }
        mailbox.state_cv.notify_all();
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
            if let Some(ref j) = taken {
                // Set `active_gen` and `busy = true` BEFORE releasing `pending` lock so `is_busy()`
                // never has a false-idle gap between taking the queued request and starting OCCT work.
                mailbox.active_gen.store(j.generation, Ordering::Release);
                mailbox.busy.store(true, Ordering::Release);
            }
            taken
        };

        let Some(job) = req else {
            continue;
        };
        if mailbox.shutdown.load(Ordering::Acquire)
            || job.cancel.is_cancelled()
            || job.generation < mailbox.latest_gen.load(Ordering::Acquire)
        {
            mailbox.stale_discarded.fetch_add(1, Ordering::AcqRel);
            mailbox.busy.store(false, Ordering::Release);
            #[cfg(test)]
            notify_generation_settled(&mailbox, job.generation);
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

        // Deterministic test barrier right after OCCT finishes and right before publish/drop.
        #[cfg(test)]
        let matched_gate: Option<Arc<PublishGate>> = mailbox
            .publish_gate
            .lock()
            .ok()
            .and_then(|g| g.clone())
            .filter(|gate| {
                gate.state
                    .lock()
                    .map(|s| s.target_generation == job.generation)
                    .unwrap_or(false)
            });
        #[cfg(test)]
        if let Some(ref gate) = matched_gate {
            if let Ok(mut gs) = gate.state.lock() {
                gs.arrived = true;
                gate.cv.notify_all();
                while !gs.released && !mailbox.shutdown.load(Ordering::Acquire) {
                    match gate.cv.wait(gs) {
                        Ok(next) => gs = next,
                        Err(_) => break,
                    }
                }
            }
        }

        // Drop result cleanly if superseded or cooperatively cancelled inside eval/OCCT
        if mailbox.shutdown.load(Ordering::Acquire)
            || out.cancelled
            || job.cancel.is_cancelled()
            || job.generation < mailbox.latest_gen.load(Ordering::Acquire)
        {
            mailbox.stale_discarded.fetch_add(1, Ordering::AcqRel);
            mailbox.busy.store(false, Ordering::Release);
            #[cfg(test)]
            {
                if let Some(ref gate) = matched_gate {
                    if let Ok(mut gs) = gate.state.lock() {
                        gs.finished = true;
                        gate.cv.notify_all();
                    }
                }
                notify_generation_settled(&mailbox, job.generation);
            }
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
        #[cfg(test)]
        let brep_sha_opt = out
            .solid
            .as_ref()
            .and_then(|s| s.canonical_brep_sha256().ok());
        #[cfg(test)]
        let mass_props_opt = out.solid.as_ref().map(|_| out.mass_props);
        #[cfg(test)]
        let tnp_opt = Some(out.tnp_registry);

        #[cfg(test)]
        let (mass_props, brep_sha256, tnp_registry) = if err_diag.is_some() {
            (None, None, None)
        } else {
            (mass_props_opt, brep_sha_opt, tnp_opt)
        };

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

        let surface_continuity = out.surface_continuity_reports.get(&fid).cloned();

        let result = PreviewJobResult {
            generation: job.generation,
            identity: job.identity,
            mesh,
            #[cfg(test)]
            mass_props,
            #[cfg(test)]
            brep_sha256,
            #[cfg(test)]
            tnp_registry,
            error,
            warning,
            failure_report,
            heal_report: out.last_heal_report,
            surface_continuity,
            elapsed_ms,
        };
        // Publish result BEFORE clearing `busy` so `poll_result_for()` + `is_busy()` is
        // linearizable and the UI thread can never observe `!busy && no_result` on a finished job.
        if let Ok(mut res_guard) = mailbox.latest_result.lock() {
            let cur_min_gen = mailbox.latest_gen.load(Ordering::Acquire);
            if !mailbox.shutdown.load(Ordering::Acquire)
                && !job.cancel.is_cancelled()
                && job.generation >= cur_min_gen
            {
                let should_store = res_guard
                    .as_ref()
                    .is_none_or(|existing| job.generation >= existing.generation);
                if should_store {
                    *res_guard = Some(result);
                } else {
                    mailbox.stale_discarded.fetch_add(1, Ordering::AcqRel);
                }
            } else {
                mailbox.stale_discarded.fetch_add(1, Ordering::AcqRel);
            }
        }
        mailbox.busy.store(false, Ordering::Release);
        #[cfg(test)]
        {
            if let Some(ref gate) = matched_gate {
                if let Ok(mut gs) = gate.state.lock() {
                    gs.finished = true;
                    gate.cv.notify_all();
                }
            }
            notify_generation_settled(&mailbox, job.generation);
        }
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

        assert!(
            worker.wait_until_generation_settled_for_test(100, Duration::from_secs(45)),
            "final generation 100 must settle deterministically"
        );
        let res = worker
            .poll_result()
            .expect("final generation preview result");
        assert_eq!(res.generation, 100);
        assert_eq!(res.identity.doc_name, "AsyncPreviewTest");
        assert_eq!(res.identity.feature_name, "Extrude_100");
        assert!(res.error.is_none());
        assert!(res.mesh.as_ref().is_some_and(|m| !m.positions.is_empty()));
        assert!(res.mass_props.is_some());
        assert!(res.brep_sha256.is_some());

        // Explicit cancel must suppress any queued/in-flight generation immediately
        let cancel_gen = worker.submit(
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
        assert!(!worker.is_busy());
        let _ = worker.wait_until_generation_settled_for_test(cancel_gen, Duration::from_secs(10));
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

    #[test]
    fn worker_pre_debounce_invalidation_rejects_gated_job_a_without_losing_newer_job_b() {
        let (doc, sk_id) = cube_doc_with_sketch();
        let mut worker = AsyncPreviewWorker::new();

        let kind_a = FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 10.0,
            symmetric: false,
            reverse: false,
        };
        let kind_b = FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 25.0,
            symmetric: false,
            reverse: false,
        };
        let id_a = PreviewRequestIdentity::compute(
            &doc,
            &[],
            None,
            None,
            None,
            "ExtrudeA",
            &kind_a,
            None,
            None,
        );
        let id_b = PreviewRequestIdentity::compute(
            &doc,
            &[],
            None,
            None,
            None,
            "ExtrudeB",
            &kind_b,
            None,
            None,
        );
        assert_ne!(id_a.feature_kind_sha256, id_b.feature_kind_sha256);
        assert_ne!(id_a.combined_sha256, id_b.combined_sha256);

        // Hold Job A (gen 2) deterministically right after OCCT finishes and before publish
        let gate_a = worker.install_publish_gate_for_test(2);
        assert_eq!(
            worker.submit_with_generation(2, id_a.clone(), doc.clone(), "ExtrudeA".into(), kind_a),
            2
        );
        assert!(
            gate_a.wait_until_arrived(Duration::from_secs(30)),
            "Job A must reach publish barrier deterministically"
        );

        // Pre-debounce invalidation to generation 3 while Job A is poised to publish,
        // and submit newer Job B (gen 3) into the pending mailbox while Job A is still blocked!
        worker.invalidate_before_generation(3);
        assert_eq!(
            worker.submit_with_generation(3, id_b.clone(), doc, "ExtrudeB".into(), kind_b),
            3
        );
        // Calling invalidate_before_generation(3) again must NOT cancel or delete Job B (gen 3)!
        worker.invalidate_before_generation(3);
        assert_eq!(worker.latest_generation(), 3);
        assert!(
            worker.is_busy(),
            "newer Job B (gen 3) must remain queued/active"
        );

        // Release Job A: it must be rejected fail-closed and MUST NOT delete or overwrite Job B!
        gate_a.release();
        assert!(
            gate_a.wait_until_finished(Duration::from_secs(10)),
            "Job A must finish its drop step cleanly"
        );
        assert!(
            worker.poll_result_for(2, &id_a).is_none(),
            "superseded Job A (gen 2) must NEVER be harvestable"
        );
        assert!(
            worker.stale_discarded_count() >= 1,
            "stale Job A drop must be counted"
        );

        // Newer Job B (gen 3) must now run and deliver exact matching generation + identity!
        assert!(
            worker.wait_until_generation_settled_for_test(3, Duration::from_secs(30)),
            "Job B (gen 3) must complete after Job A was dropped"
        );
        let res_b = worker
            .poll_result_for(3, &id_b)
            .expect("newer Job B must succeed and match (gen=3, id_b)");
        assert_eq!(res_b.generation, 3);
        assert_eq!(res_b.identity, id_b);
        assert!(res_b.error.is_none());
        let vol_b = res_b.mass_props.expect("Job B mass props").volume_mm3;
        assert!(
            (vol_b - 20.0 * 20.0 * 25.0).abs() < 1.0,
            "Job B volume must match 20x20x25 = 10000 mm^3, got {vol_b}"
        );
    }

    #[test]
    fn worker_rejects_matching_generation_with_mismatched_identity_fail_closed() {
        let (doc, sk_id) = cube_doc_with_sketch();
        let worker = AsyncPreviewWorker::new();

        let kind_a = FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 10.0,
            symmetric: false,
            reverse: false,
        };
        let kind_b = FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        };
        let id_a = PreviewRequestIdentity::compute(
            &doc,
            &[],
            None,
            None,
            None,
            "Extrude",
            &kind_a,
            None,
            None,
        );
        let id_b = PreviewRequestIdentity::compute(
            &doc,
            &[],
            None,
            None,
            None,
            "Extrude",
            &kind_b,
            None,
            None,
        );

        // Inject a result with the EXACT SAME generation (7) but mismatched identity (id_a vs id_b)
        worker.inject_completed_result_for_test(PreviewJobResult {
            generation: 7,
            identity: id_a,
            mesh: Some(Arc::new(RenderMesh::default())),
            mass_props: None,
            brep_sha256: None,
            tnp_registry: None,
            error: None,
            warning: None,
            failure_report: None,
            heal_report: None,
            surface_continuity: None,
            elapsed_ms: 1.0,
        });
        assert!(
            worker.poll_result_for(7, &id_b).is_none(),
            "matching generation with mismatched PreviewRequestIdentity MUST be rejected fail-closed"
        );
        assert_eq!(worker.stale_discarded_count(), 1);
    }

    #[test]
    fn worker_transports_surface_continuity_report_and_discards_stale_gated_surfacing_job() {
        use hainbuch_core::{
            BoundaryPatchMode, FaceSignature, SeamContinuityLevel, SurfaceProfileRef,
        };
        use hainbuch_kernel::SurfaceKind;

        let mut doc = PartDocument::empty("AsyncSurfaceContinuityTest");
        let mut sk = Sketch2D::new();
        sk.add_circle(0.0, 0.0, 30.0, false);
        let sk_id = doc.push_feature(
            "CylSk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "CylBoss",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 60.0,
                symmetric: false,
                reverse: false,
            },
        );
        let base_out = doc.rebuild(0.25);
        assert!(!base_out.has_errors());
        let cyl_face = base_out
            .mesh
            .faces
            .iter()
            .find(|f| f.surface_type == SurfaceKind::Cylinder)
            .expect("cylindrical support face");
        let cyl_fid = cyl_face.id;
        let cyl_sig = FaceSignature::from(cyl_face);

        let th = 20.0_f64.to_radians();
        let on_cyl_loop = vec![
            [30.0 * (-th).cos(), 15.0, 30.0 * (-th).sin()],
            [30.0 * th.cos(), 15.0, 30.0 * th.sin()],
            [30.0 * th.cos(), 45.0, 30.0 * th.sin()],
            [30.0 * (-th).cos(), 45.0, 30.0 * (-th).sin()],
        ];
        let far_off_loop = vec![
            [80.0, 10.0, -15.0],
            [110.0, 10.0, -15.0],
            [110.0, 40.0, 15.0],
            [80.0, 40.0, 15.0],
        ];

        let mut worker = AsyncPreviewWorker::new();

        // 1. Positive G1 supported patch -> PreviewJobResult carries verified SurfaceSeamContinuityReport
        let g1_kind = FeatureKind::BoundaryPatchG2 {
            boundary_3d: Vec::new(),
            boundary_ref: Some(SurfaceProfileRef::ManualPoints3D {
                points_3d: on_cyl_loop.clone(),
                flip_orientation: false,
            }),
            interior_guides_3d: vec![[33.5, 30.0, 0.0]],
            thickness_mm: 2.0,
            support_face_id: Some(cyl_fid),
            support_face_signature: Some(cyl_sig.clone()),
            continuity_mode: Some(BoundaryPatchMode::SupportedG1Tangent),
        };
        let g1_id = PreviewRequestIdentity::compute(
            &doc,
            &base_out.resolved_planes,
            base_out.solid.as_ref(),
            Some(&base_out.mesh),
            Some(&base_out.tnp_registry),
            "CylG1Patch",
            &g1_kind,
            None,
            None,
        );
        assert_eq!(
            worker.submit_with_generation(
                1,
                g1_id.clone(),
                doc.clone(),
                "CylG1Patch".into(),
                g1_kind.clone()
            ),
            1
        );
        assert!(worker.wait_until_generation_settled_for_test(1, Duration::from_secs(45)));
        let res1 = worker
            .poll_result_for(1, &g1_id)
            .expect("G1 preview result");
        assert!(res1.error.is_none(), "unexpected error: {:?}", res1.error);
        assert!(res1.mesh.is_some());
        let rep1 = res1
            .surface_continuity
            .expect("PreviewJobResult must carry SurfaceSeamContinuityReport");
        assert!(rep1.meets_requested);
        assert_eq!(rep1.requested_continuity, SeamContinuityLevel::G1Tangent);
        assert_eq!(rep1.achieved_continuity, SeamContinuityLevel::G1Tangent);
        assert_eq!(rep1.qualified_seam_count, 4);
        assert!(rep1.max_position_gap_mm <= rep1.pos_tol_mm);
        assert!(rep1.max_normal_angle_deg.expect("G1 angle") <= rep1.angle_tol_deg);

        // 2. Fail-closed 0-qualified-seams patch -> error + structured SurfaceSeamContinuityReport (meets_requested=false)
        let bad_kind = FeatureKind::BoundaryPatchG2 {
            boundary_3d: Vec::new(),
            boundary_ref: Some(SurfaceProfileRef::ManualPoints3D {
                points_3d: far_off_loop,
                flip_orientation: false,
            }),
            interior_guides_3d: vec![[95.0, 25.0, 8.0]],
            thickness_mm: 2.0,
            support_face_id: Some(cyl_fid),
            support_face_signature: Some(cyl_sig),
            continuity_mode: Some(BoundaryPatchMode::SupportedG1Tangent),
        };
        let bad_id = PreviewRequestIdentity::compute(
            &doc,
            &base_out.resolved_planes,
            base_out.solid.as_ref(),
            Some(&base_out.mesh),
            Some(&base_out.tnp_registry),
            "FailClosedPatch",
            &bad_kind,
            None,
            None,
        );
        assert_eq!(
            worker.submit_with_generation(
                2,
                bad_id.clone(),
                doc.clone(),
                "FailClosedPatch".into(),
                bad_kind
            ),
            2
        );
        assert!(worker.wait_until_generation_settled_for_test(2, Duration::from_secs(45)));
        let res2 = worker
            .poll_result_for(2, &bad_id)
            .expect("fail-closed preview result");
        assert!(res2.error.is_some(), "0 qualified seams must emit error");
        assert!(
            res2.mesh.is_none(),
            "fail-closed preview must not publish mesh"
        );
        let rep2 = res2
            .surface_continuity
            .expect("fail-closed preview must still carry diagnostic continuity report");
        assert!(!rep2.meets_requested);
        assert_eq!(rep2.qualified_seam_count, 0);
        assert_eq!(rep2.achieved_continuity, SeamContinuityLevel::None);

        // 3. Deterministic PublishGate race: hold FreeC0Plate (gen 3), invalidate & submit G1 (gen 4)
        let free_kind = FeatureKind::BoundaryPatchG2 {
            boundary_3d: Vec::new(),
            boundary_ref: Some(SurfaceProfileRef::ManualPoints3D {
                points_3d: on_cyl_loop,
                flip_orientation: false,
            }),
            interior_guides_3d: Vec::new(),
            thickness_mm: 2.0,
            support_face_id: None,
            support_face_signature: None,
            continuity_mode: Some(BoundaryPatchMode::FreeC0Plate),
        };
        let free_id = PreviewRequestIdentity::compute(
            &doc,
            &base_out.resolved_planes,
            base_out.solid.as_ref(),
            Some(&base_out.mesh),
            Some(&base_out.tnp_registry),
            "FreeC0Patch",
            &free_kind,
            None,
            None,
        );
        let gate3 = worker.install_publish_gate_for_test(3);
        assert_eq!(
            worker.submit_with_generation(
                3,
                free_id.clone(),
                doc.clone(),
                "FreeC0Patch".into(),
                free_kind
            ),
            3
        );
        assert!(gate3.wait_until_arrived(Duration::from_secs(45)));
        worker.invalidate_before_generation(4);
        assert_eq!(
            worker.submit_with_generation(4, g1_id.clone(), doc, "CylG1Patch".into(), g1_kind),
            4
        );
        gate3.release();
        assert!(gate3.wait_until_finished(Duration::from_secs(15)));
        assert!(
            worker.poll_result_for(3, &free_id).is_none(),
            "stale FreeC0Plate gen 3 must be discarded fail-closed"
        );
        assert!(worker.wait_until_generation_settled_for_test(4, Duration::from_secs(45)));
        let res4 = worker
            .poll_result_for(4, &g1_id)
            .expect("newer G1 gen 4 must succeed");
        let rep4 = res4
            .surface_continuity
            .expect("newer G1 gen 4 continuity report");
        assert_eq!(rep4.achieved_continuity, SeamContinuityLevel::G1Tangent);
        assert!(rep4.meets_requested);
    }
}
