//! Cooperative job cancellation, deadline enforcement, progress reporting, and clean
//! child-process-tree termination shared across FEM, CFD, CalculiX, meshing, HLR, and desktop workers.

use std::fmt;
use std::process::Child;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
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
}

impl fmt::Display for JobError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Cancelled => f.write_str("Berechnung wurde durch Benutzer abgebrochen"),
            Self::DeadlineExceeded => f.write_str("Zeitlimit der Berechnung ueberschritten"),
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
        }
    }

    pub fn with_deadline(deadline: Instant) -> Self {
        Self {
            cancellation: CancellationToken::new(),
            deadline: Some(deadline),
            progress: Arc::new(AtomicU32::new(0)),
        }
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

    /// Checks both cooperative cancellation and wall-clock deadline.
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
        Ok(())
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
