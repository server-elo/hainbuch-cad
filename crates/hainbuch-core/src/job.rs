//! Cooperative job cancellation, deadline enforcement, progress reporting, and clean
//! child-process-tree termination shared across FEM, CFD, CalculiX, meshing, HLR, and desktop workers.

use std::fmt;
use std::process::Child;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Instant;

/// Thread-safe cooperative cancellation handle shared between caller/UI, Rust solver loops,
/// and OpenCASCADE C++ operations (`Message_ProgressIndicator`).
#[derive(Debug, Clone, Default)]
pub struct CancellationToken {
    cancelled: Arc<AtomicBool>,
    kernel_flag: hainbuch_kernel::KernelCancelFlag,
}

impl CancellationToken {
    pub fn new() -> Self {
        Self {
            cancelled: Arc::new(AtomicBool::new(false)),
            kernel_flag: hainbuch_kernel::KernelCancelFlag::new(),
        }
    }

    /// Signals cancellation to all holders of this token and any bound OCCT thread (idempotent, lock-free).
    pub fn cancel(&self) {
        self.cancelled.store(true, Ordering::Release);
        self.kernel_flag.cancel();
    }

    /// Returns `true` once [`Self::cancel`] or the paired kernel flag has been triggered.
    #[inline]
    pub fn is_cancelled(&self) -> bool {
        self.cancelled.load(Ordering::Acquire) || self.kernel_flag.is_cancelled()
    }

    /// Returns the paired OpenCASCADE C++ atomic cancellation flag for RAII thread binding.
    #[inline]
    pub fn kernel_flag(&self) -> &hainbuch_kernel::KernelCancelFlag {
        &self.kernel_flag
    }
}

/// Reason a long-running engineering computation stopped early.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum JobError {
    Cancelled,
    DeadlineExceeded,
    ResourceBudgetExceeded,
    /// Deterministic computational work budget (`fuel_limit`) exhausted (platform-independent).
    OutOfFuel,
}

impl fmt::Display for JobError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Cancelled => f.write_str("Berechnung wurde durch Benutzer abgebrochen"),
            Self::DeadlineExceeded => f.write_str("Zeitlimit der Berechnung ueberschritten"),
            Self::ResourceBudgetExceeded => {
                f.write_str("Ressourcenbudget (DOFs / Speicher) der Berechnung ueberschritten")
            }
            Self::OutOfFuel => {
                f.write_str("Deterministisches Arbeitsbudget (Fuel) der Berechnung erschoepft")
            }
        }
    }
}

impl std::error::Error for JobError {}

#[derive(Debug, Default)]
struct FuelInner {
    spent: u64,
    reserved: u64,
    closed: bool,
    /// True once this child state's own reservation has been settled into `parent`.
    /// Any still-outstanding grandchildren later forward their settlements recursively up
    /// through `parent` so zero fuel is ever lost or oversubscribed under arbitrary settlement order.
    propagated_to_parent: bool,
}

/// Jointly synchronized hierarchical fuel accounting state guaranteeing strict linearizability
/// across concurrent `consume_fuel`, `reserve_subtask_budget`, and multi-level `settle` calls:
/// - **Immutable global limit**: `limit` is stored directly in `FuelState` so cloning a context
///   with `with_fuel(None)` or `with_fuel(Some(larger))` can NEVER widen or remove the hard ceiling.
/// - **Check-before-write**: `consume_checked` NEVER mutates `spent` when the request would exceed
///   the effective ceiling, preserving `spent + reserved <= limit` at every instant.
/// - **Hierarchical multi-level settlement**: closing a child before its grandchildren keeps
///   outstanding grandchild reservations pinned in the parent and forwards late grandchild
///   settlements recursively up the ancestor chain (strict child-before-parent lock order -> deadlock-free).
#[derive(Debug)]
pub struct FuelState {
    limit: Option<u64>,
    parent: Option<Arc<FuelState>>,
    inner: Mutex<FuelInner>,
}

impl Default for FuelState {
    fn default() -> Self {
        Self::new()
    }
}

impl FuelState {
    pub fn new() -> Self {
        Self::with_limit(None, None)
    }

    pub fn with_limit(limit: Option<u64>, parent: Option<Arc<FuelState>>) -> Self {
        Self {
            limit,
            parent,
            inner: Mutex::new(FuelInner::default()),
        }
    }

    /// Returns the immutable hard ceiling owned by this `FuelState`.
    #[inline]
    pub fn limit(&self) -> Option<u64> {
        self.limit
    }

    /// Sets `spent` directly on standalone, unclosed, reservation-free states
    /// (intended for saturation/overflow regression tests; no-op on hierarchical or active states).
    pub fn store(&self, spent: u64, _order: Ordering) {
        if self.parent.is_some() {
            return;
        }
        let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        if g.closed || g.reserved > 0 {
            return;
        }
        g.spent = spent;
    }

    pub fn load_spent(&self) -> u64 {
        self.inner.lock().unwrap_or_else(|e| e.into_inner()).spent
    }

    pub fn load_reserved(&self) -> u64 {
        self.inner
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .reserved
    }

    pub fn is_closed(&self) -> bool {
        self.inner.lock().unwrap_or_else(|e| e.into_inner()).closed
    }

    pub fn load_committed(&self) -> u64 {
        let g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        g.spent.saturating_add(g.reserved)
    }

    fn check_ready(&self, caller_tighter_limit: Option<u64>) -> Result<(), JobError> {
        let eff_limit = self.effective_limit(caller_tighter_limit);
        let g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        if g.closed {
            return Err(JobError::OutOfFuel);
        }
        if let Some(lim) = eff_limit {
            let Some(committed) = g.spent.checked_add(g.reserved) else {
                return Err(JobError::OutOfFuel);
            };
            if committed > lim {
                return Err(JobError::OutOfFuel);
            }
        }
        Ok(())
    }

    fn mark_closed(&self) {
        let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        g.closed = true;
    }

    /// Atomically closes a standalone (`parent.is_none()`) subtask state for `merge_subtask_fuel`,
    /// returning its full committed work (`spent + reserved`) so un-settled reservations are never
    /// dropped and already-merged or reserved-child states cannot be double-merged.
    fn close_standalone_for_merge(&self) -> Result<u64, JobError> {
        if self.parent.is_some() {
            return Err(JobError::OutOfFuel);
        }
        let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        if g.closed {
            return Err(JobError::OutOfFuel);
        }
        g.closed = true;
        g.spent.checked_add(g.reserved).ok_or(JobError::OutOfFuel)
    }

    #[inline]
    fn effective_limit(&self, caller_tighter_limit: Option<u64>) -> Option<u64> {
        match (self.limit, caller_tighter_limit) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (Some(a), None) => Some(a),
            (None, b) => b,
        }
    }

    fn consume_checked(
        &self,
        units: u64,
        caller_tighter_limit: Option<u64>,
    ) -> Result<u64, JobError> {
        let eff_limit = self.effective_limit(caller_tighter_limit);
        let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        if g.closed {
            return Err(JobError::OutOfFuel);
        }
        if let Some(lim) = eff_limit {
            let Some(next_spent) = g.spent.checked_add(units) else {
                return Err(JobError::OutOfFuel);
            };
            let Some(committed) = next_spent.checked_add(g.reserved) else {
                return Err(JobError::OutOfFuel);
            };
            if committed > lim {
                return Err(JobError::OutOfFuel);
            }
            g.spent = next_spent;
            Ok(next_spent)
        } else {
            let next_spent = g.spent.saturating_add(units);
            g.spent = next_spent;
            Ok(next_spent)
        }
    }

    fn reserve_checked(
        &self,
        requested: u64,
        caller_tighter_limit: Option<u64>,
    ) -> Result<(), JobError> {
        let eff_limit = self.effective_limit(caller_tighter_limit);
        let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        if g.closed {
            return Err(JobError::OutOfFuel);
        }
        let Some(next_reserved) = g.reserved.checked_add(requested) else {
            return Err(JobError::OutOfFuel);
        };
        let Some(committed) = g.spent.checked_add(next_reserved) else {
            return Err(JobError::OutOfFuel);
        };
        if let Some(lim) = eff_limit {
            if committed > lim {
                return Err(JobError::OutOfFuel);
            }
        }
        g.reserved = next_reserved;
        Ok(())
    }

    /// Atomically closes this child fuel state and marks it as propagated to `parent`, returning
    /// `(own_spent, release_from_parent)` where `release_from_parent = reserved_units - still_reserved`.
    /// Any still-outstanding grandchild reservations remain pinned in `parent` until each grandchild
    /// settles, guaranteeing zero leaked fuel and zero oversubscription at any depth.
    fn close_for_settlement(&self, reserved_units: u64) -> (u64, u64) {
        let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
        g.closed = true;
        g.propagated_to_parent = true;
        let own_spent = g.spent.min(reserved_units);
        let still_reserved = g.reserved.min(reserved_units.saturating_sub(own_spent));
        let release_from_parent = reserved_units.saturating_sub(still_reserved);
        (own_spent, release_from_parent)
    }

    /// Receives a child's `(actual_spent, released_reserved)` transition in a single atomic step,
    /// recursively forwarding to `self.parent` if `self` had already settled before this descendant
    /// completed (child-before-parent lock order -> strictly deadlock-free).
    fn receive_settlement(&self, actual_spent: u64, released_reserved: u64) {
        let forward_to_parent = {
            let mut g = self.inner.lock().unwrap_or_else(|e| e.into_inner());
            g.reserved = g.reserved.saturating_sub(released_reserved);
            g.spent = g.spent.saturating_add(actual_spent);
            g.propagated_to_parent
        };
        if forward_to_parent {
            if let Some(ref p) = self.parent {
                p.receive_settlement(actual_spent, released_reserved);
            }
        }
    }
}

/// Shared execution context passed into solvers, meshers, and external subprocess runners.
#[derive(Debug, Clone)]
pub struct JobContext {
    pub cancellation: CancellationToken,
    pub deadline: Option<Instant>,
    /// Atomic progress counter in permille (`0..=1000`).
    pub progress: Arc<AtomicU32>,
    /// Optional hard ceiling on actual post-mesh solver DOFs (enforced before matrix assembly).
    pub max_dofs: Option<usize>,
    /// Optional hard ceiling on estimated post-mesh solver RAM bytes (enforced before matrix assembly).
    pub memory_budget_bytes: Option<usize>,
    /// Optional deterministic work-unit ceiling (`fuel`) independent of CPU speed or wall-clock load.
    pub fuel_limit: Option<u64>,
    /// Jointly synchronized `(fuel_spent, fuel_reserved)` state guaranteeing `spent + reserved <= limit`.
    pub fuel_spent: Arc<FuelState>,
}

impl Default for JobContext {
    fn default() -> Self {
        Self::new()
    }
}

impl JobContext {
    pub fn new() -> Self {
        Self {
            cancellation: CancellationToken::new(),
            deadline: None,
            progress: Arc::new(AtomicU32::new(0)),
            max_dofs: None,
            memory_budget_bytes: None,
            fuel_limit: None,
            fuel_spent: Arc::new(FuelState::new()),
        }
    }

    pub fn with_deadline(deadline: Instant) -> Self {
        Self {
            cancellation: CancellationToken::new(),
            deadline: Some(deadline),
            progress: Arc::new(AtomicU32::new(0)),
            max_dofs: None,
            memory_budget_bytes: None,
            fuel_limit: None,
            fuel_spent: Arc::new(FuelState::new()),
        }
    }

    /// Creates a new [`JobContext`] combining a wall-clock deadline with an immutable
    /// deterministic fuel ceiling stored directly in [`FuelState`].
    pub fn with_deadline_and_fuel(deadline: Instant, fuel_limit: u64) -> Self {
        Self {
            cancellation: CancellationToken::new(),
            deadline: Some(deadline),
            progress: Arc::new(AtomicU32::new(0)),
            max_dofs: None,
            memory_budget_bytes: None,
            fuel_limit: Some(fuel_limit),
            fuel_spent: Arc::new(FuelState::with_limit(Some(fuel_limit), None)),
        }
    }

    /// Creates a new [`JobContext`] with an immutable deterministic step/work budget (`fuel_limit`).
    pub fn with_fuel_limit(fuel_limit: u64) -> Self {
        Self {
            cancellation: CancellationToken::new(),
            deadline: None,
            progress: Arc::new(AtomicU32::new(0)),
            max_dofs: None,
            memory_budget_bytes: None,
            fuel_limit: Some(fuel_limit),
            fuel_spent: Arc::new(FuelState::with_limit(Some(fuel_limit), None)),
        }
    }

    /// Returns a cloned context sharing cancellation, deadline, progress, and fuel accounting
    /// with a monotonic (tighten-only) deterministic `fuel_limit`.
    ///
    /// Security invariant: `with_fuel(None)` or `with_fuel(Some(larger))` can NEVER weaken or
    /// remove an existing tighter limit stored in the shared [`FuelState`].
    pub fn with_fuel(&self, fuel_limit: Option<u64>) -> Self {
        let effective = match (self.fuel_spent.effective_limit(self.fuel_limit), fuel_limit) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (Some(a), None) => Some(a),
            (None, b) => b,
        };
        Self {
            cancellation: self.cancellation.clone(),
            deadline: self.deadline,
            progress: Arc::clone(&self.progress),
            max_dofs: self.max_dofs,
            memory_budget_bytes: self.memory_budget_bytes,
            fuel_limit: effective,
            fuel_spent: Arc::clone(&self.fuel_spent),
        }
    }

    /// Returns a cloned context sharing the same cancellation token, deadline, and progress
    /// counter, with monotonic (tighten-only) post-mesh DOF and memory ceilings enforced before
    /// solver assembly.
    ///
    /// Security invariant: `with_resource_limits(None, None)` or larger limits can NEVER weaken
    /// or remove an existing tighter ceiling on `self`.
    pub fn with_resource_limits(
        &self,
        max_dofs: Option<usize>,
        memory_budget_bytes: Option<usize>,
    ) -> Self {
        let eff_dofs = match (self.max_dofs, max_dofs) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (Some(a), None) => Some(a),
            (None, b) => b,
        };
        let eff_mem = match (self.memory_budget_bytes, memory_budget_bytes) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (Some(a), None) => Some(a),
            (None, b) => b,
        };
        Self {
            cancellation: self.cancellation.clone(),
            deadline: self.deadline,
            progress: Arc::clone(&self.progress),
            max_dofs: eff_dofs,
            memory_budget_bytes: eff_mem,
            fuel_limit: self.fuel_limit,
            fuel_spent: Arc::clone(&self.fuel_spent),
        }
    }

    /// Enforces actual post-mesh DOF and solver memory limits before allocating sparse matrices.
    pub fn check_mesh_budget(
        &self,
        actual_dofs: usize,
        estimated_solver_bytes: usize,
    ) -> Result<(), String> {
        if let Some(limit_dofs) = self.max_dofs {
            if actual_dofs > limit_dofs {
                return Err(format!(
                    "Ressourcenlimit ueberschritten (Post-Mesh): tatsaechliche {actual_dofs} DOFs > Limit {limit_dofs} DOFs — kontrollierter Abbruch vor Matrix-Assemblierung."
                ));
            }
        }
        if let Some(limit_bytes) = self.memory_budget_bytes {
            if estimated_solver_bytes > limit_bytes {
                return Err(format!(
                    "Speicherlimit ueberschritten (Post-Mesh): tatsaechlich benoetigt ~{:.1} MiB ({actual_dofs} DOFs) > Budget {:.1} MiB — kontrollierter Abbruch vor Matrix-Assemblierung.",
                    estimated_solver_bytes as f64 / (1024.0 * 1024.0),
                    limit_bytes as f64 / (1024.0 * 1024.0),
                ));
            }
        }
        Ok(())
    }

    /// Triggers cooperative cancellation of this job.
    pub fn cancel(&self) {
        self.cancellation.cancel();
    }

    /// Returns `true` if either explicit cancellation or the configured deadline has tripped.
    #[inline]
    pub fn is_cancelled(&self) -> bool {
        self.check().is_err()
    }

    /// Checks cooperative cancellation, wall-clock deadline, and deterministic fuel budget.
    #[inline]
    pub fn check(&self) -> Result<(), JobError> {
        if self.cancellation.is_cancelled() {
            return Err(JobError::Cancelled);
        }
        if let Some(dl) = self.deadline {
            if Instant::now() >= dl {
                return Err(JobError::DeadlineExceeded);
            }
        }
        self.fuel_spent.check_ready(self.fuel_limit)
    }

    /// Consumes `units` of deterministic work fuel atomically (overflow-safe saturation)
    /// and checks cancellation, deadline, and global fuel limit (`fuel_spent + fuel_reserved`).
    #[inline]
    pub fn consume_fuel(&self, units: u64) -> Result<(), JobError> {
        if self.cancellation.is_cancelled() {
            return Err(JobError::Cancelled);
        }
        if let Some(dl) = self.deadline {
            if Instant::now() >= dl {
                return Err(JobError::DeadlineExceeded);
            }
        }
        let _ = self.fuel_spent.consume_checked(units, self.fuel_limit)?;
        Ok(())
    }

    /// Creates an isolated child [`JobContext`] for a parallel subtask with its own deterministic
    /// fuel counter (`fuel_spent = 0`) and explicit `subtask_fuel_limit`, while still sharing
    /// cooperative cancellation, deadline, and post-mesh resource ceilings with the parent.
    ///
    /// For strict upfront global budget enforcement across concurrent subtasks, prefer
    /// [`Self::reserve_subtask_budget`], which atomically reserves `requested_limit` from this
    /// parent's `fuel_limit` before work starts and refunds unused fuel upon settlement.
    pub fn subtask_budget(&self, subtask_fuel_limit: u64) -> Self {
        let state = Arc::new(FuelState::with_limit(Some(subtask_fuel_limit), None));
        if self.check().is_err() {
            state.mark_closed();
        }
        Self {
            cancellation: self.cancellation.clone(),
            deadline: self.deadline,
            progress: Arc::new(AtomicU32::new(0)),
            max_dofs: self.max_dofs,
            memory_budget_bytes: self.memory_budget_bytes,
            fuel_limit: Some(subtask_fuel_limit),
            fuel_spent: state,
        }
    }

    /// Atomically reserves `requested_limit` fuel units from this parent's global `fuel_limit`
    /// BEFORE launching a parallel subtask.
    ///
    /// Guarantees the strictly linearizable global invariant `fuel_spent + fuel_reserved <= fuel_limit`
    /// across arbitrary multi-level nesting (`Parent -> Child -> Grandchild -> ...`) and arbitrary
    /// (including reversed or concurrent) settlement orders.
    pub fn reserve_subtask_budget(
        &self,
        requested_limit: u64,
    ) -> Result<ReservedSubtaskBudget, JobError> {
        self.check()?;
        self.fuel_spent
            .reserve_checked(requested_limit, self.fuel_limit)?;
        let child = Self {
            cancellation: self.cancellation.clone(),
            deadline: self.deadline,
            progress: Arc::new(AtomicU32::new(0)),
            max_dofs: self.max_dofs,
            memory_budget_bytes: self.memory_budget_bytes,
            fuel_limit: Some(requested_limit),
            fuel_spent: Arc::new(FuelState::with_limit(
                Some(requested_limit),
                Some(Arc::clone(&self.fuel_spent)),
            )),
        };
        Ok(ReservedSubtaskBudget {
            parent: self.clone(),
            child,
            reserved_units: requested_limit,
            settled: false,
        })
    }

    /// Deterministically closes a finished standalone subtask created by [`Self::subtask_budget`]
    /// and merges its full committed fuel (`spent + reserved`) into this parent context in a
    /// fixed caller-defined order (overflow-safe, prevents reuse or double-merging).
    pub fn merge_subtask_fuel(&self, subtask: &JobContext) -> Result<(), JobError> {
        let total_committed = subtask.fuel_spent.close_standalone_for_merge()?;
        self.consume_fuel(total_committed)
    }

    /// Returns total deterministic work units consumed so far.
    #[inline]
    pub fn fuel_spent(&self) -> u64 {
        self.fuel_spent.load_spent()
    }

    /// Returns total fuel units currently reserved upfront by active subtasks.
    #[inline]
    pub fn fuel_reserved(&self) -> u64 {
        self.fuel_spent.load_reserved()
    }

    /// Returns total committed fuel units (`spent + reserved`) saturating at `u64::MAX`.
    #[inline]
    pub fn fuel_committed(&self) -> u64 {
        self.fuel_spent.load_committed()
    }

    /// Updates progress fraction clamped to `[0.0, 1.0]`.
    pub fn set_progress(&self, fraction: f32) {
        let clamped = if fraction.is_finite() {
            fraction.clamp(0.0, 1.0)
        } else {
            0.0
        };
        let permille = (clamped * 1000.0).round() as u32;
        self.progress.store(permille.min(1000), Ordering::Release);
    }

    /// Reads current progress fraction in `[0.0, 1.0]`.
    pub fn progress_fraction(&self) -> f32 {
        (self.progress.load(Ordering::Acquire).min(1000) as f32) / 1000.0
    }
}

/// RAII handle for an upfront-reserved parallel subtask budget created by
/// [`JobContext::reserve_subtask_budget`].
///
/// Guarantees that actual subtask work is accounted into the parent and any unused reserved
/// fuel is refunded back to the parent's global budget atomically in a single critical section
/// on [`Self::settle`] or `Drop` (zero double-counting spike).
#[derive(Debug)]
pub struct ReservedSubtaskBudget {
    parent: JobContext,
    child: JobContext,
    reserved_units: u64,
    settled: bool,
}

impl ReservedSubtaskBudget {
    /// Returns the isolated deterministic [`JobContext`] to pass into the subtask worker.
    #[inline]
    pub fn context(&self) -> &JobContext {
        &self.child
    }

    /// Returns the upfront reserved fuel ceiling granted to this subtask.
    #[inline]
    pub fn reserved_units(&self) -> u64 {
        self.reserved_units
    }

    fn settle_inner(&mut self) -> u64 {
        if self.settled {
            return 0;
        }
        self.settled = true;
        // Atomically close child fuel state and pin any still-active grandchild reservations in
        // `parent` so late/out-of-order grandchild settlements propagate recursively up the tree.
        let (own_spent, release_from_parent) = self
            .child
            .fuel_spent
            .close_for_settlement(self.reserved_units);
        self.parent
            .fuel_spent
            .receive_settlement(own_spent, release_from_parent);
        own_spent
    }

    /// Settles this subtask's actual consumed fuel into the parent, refunds any unused reserved
    /// units, and returns the exact number of fuel units charged to the parent.
    pub fn settle(mut self) -> u64 {
        self.settle_inner()
    }
}

impl Drop for ReservedSubtaskBudget {
    fn drop(&mut self) {
        let _ = self.settle_inner();
    }
}

/// Terminates a spawned subprocess and its entire process group (`SIGKILL -pgid` on Unix,
/// `taskkill /F /T` + `Child::kill` on Windows) and reaps the child handle so zero zombie
/// solver processes remain after cancellation or timeout.
pub fn terminate_child_process_tree(child: &mut Child, child_pid: u32) {
    #[cfg(unix)]
    {
        if child_pid > 0 {
            let pgid = format!("-{child_pid}");
            let _ = std::process::Command::new("kill")
                .args(["-KILL", &pgid])
                .status();
        }
    }
    #[cfg(windows)]
    {
        if child_pid > 0 {
            let _ = std::process::Command::new("taskkill")
                .args(["/F", "/T", "/PID", &child_pid.to_string()])
                .status();
        }
    }
    let _ = child.kill();
    let _ = child.wait();
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;

    #[test]
    fn job_context_tracks_cancellation_deadline_and_progress() {
        let ctx = JobContext::new();
        assert!(ctx.check().is_ok());
        assert_eq!(ctx.progress_fraction(), 0.0);

        ctx.set_progress(0.425);
        assert!((ctx.progress_fraction() - 0.425).abs() < 1e-3);
        ctx.set_progress(f32::NAN);
        assert_eq!(ctx.progress_fraction(), 0.0);
        ctx.set_progress(2.5);
        assert_eq!(ctx.progress_fraction(), 1.0);

        let clone = ctx.clone();
        ctx.cancel();
        assert_eq!(clone.check(), Err(JobError::Cancelled));
        assert!(clone.is_cancelled());

        let expired = JobContext::with_deadline(Instant::now() - Duration::from_millis(1));
        assert_eq!(expired.check(), Err(JobError::DeadlineExceeded));
    }

    #[test]
    fn fuel_counter_enforces_check_before_write_saturation_and_non_reusable_settled_child() {
        // 1. Check-before-write global budget invariant:
        //    limit = 100, spent = 30, reserved = 60 -> consume_fuel(20) MUST fail WITHOUT mutating spent!
        let budget = JobContext::with_fuel_limit(100);
        assert!(budget.consume_fuel(30).is_ok());
        let res = budget.reserve_subtask_budget(60).expect("reserve 60");
        assert_eq!(budget.fuel_spent(), 30);
        assert_eq!(budget.fuel_reserved(), 60);
        assert_eq!(budget.consume_fuel(20), Err(JobError::OutOfFuel));
        assert_eq!(
            budget.fuel_spent(),
            30,
            "rejected consume_fuel MUST NOT mutate spent (invariant spent+reserved <= limit)"
        );
        assert_eq!(budget.fuel_spent() + budget.fuel_reserved(), 90);
        assert!(budget.consume_fuel(10).is_ok());
        assert_eq!(budget.fuel_spent() + budget.fuel_reserved(), 100);

        // 2. Settled child context MUST NOT be reusable via cloned handle!
        let leaked_child = res.context().clone();
        assert!(leaked_child.consume_fuel(12).is_ok());
        assert_eq!(res.settle(), 12);
        assert_eq!(leaked_child.check(), Err(JobError::OutOfFuel));
        assert_eq!(leaked_child.consume_fuel(1), Err(JobError::OutOfFuel));
        assert_eq!(budget.fuel_spent(), 52);
        assert_eq!(budget.fuel_reserved(), 0);

        // 3. Overflow-safe bounded rejection & unbounded saturation (zero wrap-around!)
        let bounded = JobContext::with_fuel_limit(100);
        bounded.fuel_spent.store(u64::MAX - 3, Ordering::Release);
        assert_eq!(bounded.consume_fuel(10), Err(JobError::OutOfFuel));
        assert_eq!(bounded.fuel_spent(), u64::MAX - 3);
        assert_eq!(bounded.check(), Err(JobError::OutOfFuel));

        let unbounded = JobContext::new();
        unbounded.fuel_spent.store(u64::MAX - 3, Ordering::Release);
        assert!(unbounded.consume_fuel(10).is_ok());
        assert_eq!(unbounded.fuel_spent(), u64::MAX);

        // 4. Per-subtask deterministic fuel across parallel threads (thread-schedule independent!)
        let parent = JobContext::with_fuel_limit(1_000);
        let children: Vec<JobContext> = (0..4).map(|_| parent.subtask_budget(50)).collect();
        let handles: Vec<_> = children
            .iter()
            .cloned()
            .map(|sub| {
                std::thread::spawn(move || {
                    let mut ok_steps = 0_u64;
                    for _ in 0..100 {
                        match sub.consume_fuel(1) {
                            Ok(()) => ok_steps += 1,
                            Err(JobError::OutOfFuel) => break,
                            Err(other) => panic!("unexpected error: {other:?}"),
                        }
                    }
                    ok_steps
                })
            })
            .collect();
        for h in handles {
            assert_eq!(h.join().expect("worker thread"), 50);
        }
        for sub in &children {
            assert_eq!(sub.fuel_spent(), 50);
            assert!(parent.merge_subtask_fuel(sub).is_ok());
        }
        assert_eq!(parent.fuel_spent(), 200);
    }

    #[test]
    fn hierarchical_three_level_reverse_and_concurrent_settlement_and_immutable_limits() {
        // 1. Immutable global limit: `with_fuel(None)` and `with_fuel(Some(999))` CANNOT weaken 100!
        let root = JobContext::with_fuel_limit(100);
        let bypass_none = root.with_fuel(None);
        let bypass_high = root.with_fuel(Some(999));
        let tighter = root.with_fuel(Some(40));
        assert_eq!(bypass_none.fuel_limit, Some(100));
        assert_eq!(bypass_high.fuel_limit, Some(100));
        assert_eq!(tighter.fuel_limit, Some(40));
        assert_eq!(tighter.consume_fuel(41), Err(JobError::OutOfFuel));
        assert!(bypass_none.consume_fuel(60).is_ok());
        assert_eq!(bypass_none.consume_fuel(41), Err(JobError::OutOfFuel));
        assert_eq!(bypass_high.consume_fuel(41), Err(JobError::OutOfFuel));
        assert_eq!(root.fuel_spent(), 60);

        // 2. Three-level hierarchy with REVERSE settlement order (Child settles BEFORE Grandchild!)
        let parent = JobContext::with_fuel_limit(100);
        let child = parent.reserve_subtask_budget(60).expect("child 60");
        child.context().consume_fuel(10).expect("child own 10");
        let grandchild = child
            .context()
            .reserve_subtask_budget(40)
            .expect("grandchild 40");
        let great_grandchild = grandchild
            .context()
            .reserve_subtask_budget(25)
            .expect("great_grandchild 25");

        // Settle child BEFORE grandchild and great_grandchild!
        assert_eq!(child.settle(), 10);
        assert_eq!(parent.fuel_spent(), 10);
        assert_eq!(
            parent.fuel_reserved(),
            40,
            "grandchild's 40 reservation MUST stay pinned in parent!"
        );
        // Parent cannot oversubscribe the pinned 40 units (10 + 40 = 50 committed -> max 50 more)
        assert_eq!(
            parent.reserve_subtask_budget(51).err(),
            Some(JobError::OutOfFuel)
        );

        // Now settle grandchild BEFORE great_grandchild!
        grandchild.context().consume_fuel(5).expect("gc own 5");
        assert_eq!(grandchild.settle(), 5);
        assert_eq!(parent.fuel_spent(), 15);
        assert_eq!(
            parent.fuel_reserved(),
            25,
            "great_grandchild's 25 reservation MUST stay pinned in parent!"
        );

        // Finally great_grandchild spends 18 and settles -> propagates all the way to parent!
        great_grandchild.context().consume_fuel(18).expect("ggc 18");
        assert_eq!(great_grandchild.settle(), 18);
        assert_eq!(parent.fuel_spent(), 33);
        assert_eq!(parent.fuel_reserved(), 0);
        assert_eq!(parent.fuel_committed(), 33);

        // 3. Concurrent racing settlement of child + two grandchildren across threads
        let race_root = Arc::new(JobContext::with_fuel_limit(100));
        let c = race_root.reserve_subtask_budget(60).expect("race child 60");
        c.context().consume_fuel(6).expect("c 6");
        let g1 = c.context().reserve_subtask_budget(25).expect("g1 25");
        let g2 = c.context().reserve_subtask_budget(25).expect("g2 25");
        let t1 = std::thread::spawn(move || {
            g1.context().consume_fuel(11).expect("g1 11");
            g1.settle()
        });
        let t2 = std::thread::spawn(move || {
            g2.context().consume_fuel(13).expect("g2 13");
            g2.settle()
        });
        let t3 = std::thread::spawn(move || c.settle());
        let _ = t1.join().expect("t1");
        let _ = t2.join().expect("t2");
        let _ = t3.join().expect("t3");
        assert_eq!(race_root.fuel_spent(), 30);
        assert_eq!(race_root.fuel_reserved(), 0);
    }
}
