//! Cooperative job cancellation, deadline enforcement, progress reporting, and clean
//! child-process-tree termination shared across FEM, CFD, CalculiX, meshing, HLR, and desktop workers.

use std::fmt;
use std::process::Child;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};
use std::sync::Arc;
use std::time::Instant;

/// Thread-safe cooperative cancellation handle shared between caller/UI and solver loops.
#[derive(Debug, Clone, Default)]
pub struct CancellationToken {
    cancelled: Arc<AtomicBool>,
}

impl CancellationToken {
    pub fn new() -> Self {
        Self {
            cancelled: Arc::new(AtomicBool::new(false)),
        }
    }

    /// Signals cancellation to all holders of this token (idempotent, lock-free).
    pub fn cancel(&self) {
        self.cancelled.store(true, Ordering::Release);
    }

    /// Returns `true` once [`Self::cancel`] has been invoked.
    #[inline]
    pub fn is_cancelled(&self) -> bool {
        self.cancelled.load(Ordering::Acquire)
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
    /// Atomic counter of deterministic fuel units spent in this job.
    pub fuel_spent: Arc<AtomicU64>,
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
            fuel_spent: Arc::new(AtomicU64::new(0)),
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
            fuel_spent: Arc::new(AtomicU64::new(0)),
        }
    }

    /// Creates a new [`JobContext`] with a deterministic step/work budget (`fuel_limit`).
    pub fn with_fuel_limit(fuel_limit: u64) -> Self {
        Self {
            cancellation: CancellationToken::new(),
            deadline: None,
            progress: Arc::new(AtomicU32::new(0)),
            max_dofs: None,
            memory_budget_bytes: None,
            fuel_limit: Some(fuel_limit),
            fuel_spent: Arc::new(AtomicU64::new(0)),
        }
    }

    /// Returns a cloned context sharing cancellation, deadline, progress, and fuel counter
    /// with an explicit deterministic `fuel_limit`.
    pub fn with_fuel(&self, fuel_limit: Option<u64>) -> Self {
        Self {
            cancellation: self.cancellation.clone(),
            deadline: self.deadline,
            progress: Arc::clone(&self.progress),
            max_dofs: self.max_dofs,
            memory_budget_bytes: self.memory_budget_bytes,
            fuel_limit,
            fuel_spent: Arc::clone(&self.fuel_spent),
        }
    }

    /// Returns a cloned context sharing the same cancellation token, deadline, and progress
    /// counter, with explicit post-mesh DOF and memory ceilings enforced before solver assembly.
    pub fn with_resource_limits(
        &self,
        max_dofs: Option<usize>,
        memory_budget_bytes: Option<usize>,
    ) -> Self {
        Self {
            cancellation: self.cancellation.clone(),
            deadline: self.deadline,
            progress: Arc::clone(&self.progress),
            max_dofs,
            memory_budget_bytes,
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
        if let Some(limit) = self.fuel_limit {
            if self.fuel_spent.load(Ordering::Acquire) > limit {
                return Err(JobError::OutOfFuel);
            }
        }
        Ok(())
    }

    /// Consumes `units` of deterministic work fuel and checks cancellation, deadline, and fuel limit.
    ///
    /// A job with `fuel_limit = Some(N)` stops deterministically with [`JobError::OutOfFuel`]
    /// at the exact same work-unit count on every CPU architecture and CI environment.
    #[inline]
    pub fn consume_fuel(&self, units: u64) -> Result<(), JobError> {
        let prev = self.fuel_spent.fetch_add(units, Ordering::AcqRel);
        let total = prev.saturating_add(units);
        if self.cancellation.is_cancelled() {
            return Err(JobError::Cancelled);
        }
        if let Some(dl) = self.deadline {
            if Instant::now() >= dl {
                return Err(JobError::DeadlineExceeded);
            }
        }
        if let Some(limit) = self.fuel_limit {
            if total > limit {
                return Err(JobError::OutOfFuel);
            }
        }
        Ok(())
    }

    /// Returns total deterministic work units consumed so far.
    #[inline]
    pub fn fuel_spent(&self) -> u64 {
        self.fuel_spent.load(Ordering::Acquire)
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
}
