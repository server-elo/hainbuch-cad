//! Subprocess integration lab for the real compiled `hainbuch-cad` desktop binary.
//!
//! Verifies that `--help`, `-h`, `--version`, `-V`, unknown flags, unknown flags paired with
//! files, and multiple positional files all exit instantaneously (`< 2 s`) with exact exit codes
//! (`0` or `2`) and localized German diagnostics — NEVER launching a GUI window!

use std::process::Command;
use std::sync::Once;
use std::time::{Duration, Instant};

fn bin_path() -> &'static str {
    env!("CARGO_BIN_EXE_hainbuch-cad")
}

/// Primes the freshly compiled binary once so macOS Gatekeeper/AMFI cold scan (~2.5s on a brand-new
/// 120 MiB debug binary) does not skew per-invocation `< 2 s` timing assertions.
fn ensure_binary_warmed_once() {
    static WARM: Once = Once::new();
    WARM.call_once(|| {
        let output = Command::new(bin_path())
            .arg("--version")
            .output()
            .expect("failed to warm up hainbuch-cad binary");
        assert_eq!(
            output.status.code(),
            Some(0),
            "warm-up --version must exit 0"
        );
    });
}

fn run_cli(args: &[&str]) -> (i32, String, String, Duration) {
    ensure_binary_warmed_once();
    let t0 = Instant::now();
    let output = Command::new(bin_path())
        .args(args)
        .output()
        .expect("failed to execute hainbuch-cad binary");
    let elapsed = t0.elapsed();
    let code = output.status.code().unwrap_or(-1);
    let stdout = String::from_utf8_lossy(&output.stdout).into_owned();
    let stderr = String::from_utf8_lossy(&output.stderr).into_owned();
    (code, stdout, stderr, elapsed)
}

#[test]
fn cli_help_long_and_short_exit_zero_instantly_without_gui() {
    let (code_long, out_long, err_long, dur_long) = run_cli(&["--help"]);
    assert_eq!(code_long, 0, "stderr: {err_long}");
    assert!(
        dur_long < Duration::from_secs(2),
        "--help took too long: {dur_long:?}"
    );
    assert!(out_long.contains("Hainbuch CAD"));
    assert!(out_long.contains("19.4.0"));
    assert!(out_long.contains("19C3"));
    assert!(out_long.contains(".hcad"));
    assert!(out_long.contains(".hcproj"));
    assert!(out_long.contains(".step"));
    assert!(out_long.contains("--allow-multiple-instances"));
    assert!(err_long.is_empty(), "unexpected stderr: {err_long}");

    let (code_short, out_short, err_short, dur_short) = run_cli(&["-h"]);
    assert_eq!(code_short, 0, "stderr: {err_short}");
    assert!(
        dur_short < Duration::from_secs(2),
        "-h took too long: {dur_short:?}"
    );
    assert_eq!(out_short, out_long);
    assert!(err_short.is_empty(), "unexpected stderr: {err_short}");
}

#[test]
fn cli_version_long_and_short_exit_zero_with_authoritative_19c3_metadata() {
    let (code_long, out_long, err_long, dur_long) = run_cli(&["--version"]);
    assert_eq!(code_long, 0, "stderr: {err_long}");
    assert!(
        dur_long < Duration::from_secs(2),
        "--version took too long: {dur_long:?}"
    );
    assert!(out_long.contains("19.4.0"), "stdout: {out_long}");
    assert!(out_long.contains("19C3"), "stdout: {out_long}");
    assert!(out_long.contains("v19.25.7-Kandidat"), "stdout: {out_long}");
    assert!(err_long.is_empty(), "unexpected stderr: {err_long}");

    let (code_short, out_short, err_short, dur_short) = run_cli(&["-V"]);
    assert_eq!(code_short, 0, "stderr: {err_short}");
    assert!(
        dur_short < Duration::from_secs(2),
        "-V took too long: {dur_short:?}"
    );
    assert_eq!(out_short, out_long);
    assert!(err_short.is_empty(), "unexpected stderr: {err_short}");
}

#[test]
fn cli_unknown_flags_and_multi_file_exit_two_instantly_without_swallowing_files() {
    // 1. Standalone unknown flag
    let (code1, out1, err1, dur1) = run_cli(&["--unknown-flag"]);
    assert_eq!(code1, 2, "stdout: {out1}, stderr: {err1}");
    assert!(
        dur1 < Duration::from_secs(2),
        "--unknown-flag took too long: {dur1:?}"
    );
    assert!(out1.is_empty(), "unexpected stdout: {out1}");
    assert!(err1.contains("--unknown-flag"), "stderr: {err1}");
    assert!(err1.contains("--help"), "stderr: {err1}");

    // 2. Unknown flag followed by a file path MUST exit 2 and NOT swallow the file or launch GUI!
    let (code2, out2, err2, dur2) = run_cli(&["--unknown-flag", "some.hcad"]);
    assert_eq!(code2, 2, "stdout: {out2}, stderr: {err2}");
    assert!(
        dur2 < Duration::from_secs(2),
        "--unknown-flag some.hcad took too long: {dur2:?}"
    );
    assert!(out2.is_empty(), "unexpected stdout: {out2}");
    assert!(err2.contains("--unknown-flag"), "stderr: {err2}");
    assert!(err2.contains("--help"), "stderr: {err2}");

    // 3. Unknown short flag
    let (code3, out3, err3, dur3) = run_cli(&["-x"]);
    assert_eq!(code3, 2, "stdout: {out3}, stderr: {err3}");
    assert!(dur3 < Duration::from_secs(2), "-x took too long: {dur3:?}");
    assert!(out3.is_empty(), "unexpected stdout: {out3}");
    assert!(err3.contains("-x"), "stderr: {err3}");

    // 4. Two positional files MUST exit 2 with German diagnostic!
    let (code4, out4, err4, dur4) = run_cli(&["a.hcad", "b.hcad"]);
    assert_eq!(code4, 2, "stdout: {out4}, stderr: {err4}");
    assert!(
        dur4 < Duration::from_secs(2),
        "a.hcad b.hcad took too long: {dur4:?}"
    );
    assert!(out4.is_empty(), "unexpected stdout: {out4}");
    assert!(err4.contains("b.hcad"), "stderr: {err4}");
    assert!(err4.contains("Zu viele Eingabedateien"), "stderr: {err4}");
}
