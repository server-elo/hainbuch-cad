//! Subprocess integration lab for the real compiled `hainbuch-cad` desktop binary.
//!
//! Verifies that `--help`, `-h`, `--version`, `-V`, unknown flags, unknown flags paired with
//! files, and multiple positional files all exit instantaneously (`< 2 s`) with exact exit codes
//! (`0` or `2`) and localized German diagnostics — NEVER launching a GUI window!

use std::path::PathBuf;
use std::process::Command;
use std::sync::Once;
use std::time::{Duration, Instant};

#[derive(Debug, Clone, PartialEq, Eq)]
struct DeclaredCandidateMetadata {
    latest_github_release: String,
    cargo_version: String,
    cycle_tag: String,
    candidate_version: String,
}

impl DeclaredCandidateMetadata {
    fn expected_cli_version_line(&self) -> String {
        format!(
            "Hainbuch CAD {} (Zyklus {} / {})",
            self.cargo_version, self.cycle_tag, self.candidate_version
        )
    }
}

struct CliVersionSurfaces<'a> {
    version_stdout: &'a str,
    help_stdout: &'a str,
}

fn repo_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .and_then(|p| p.parent())
        .expect("workspace root")
        .to_path_buf()
}

fn extract_first_backtick_token(s: &str) -> Option<&str> {
    let start = s.find('`')? + 1;
    let rest = &s[start..];
    let end = rest.find('`')?;
    Some(&rest[..end])
}

fn extract_alnum_token_after<'a>(s: &'a str, prefix: &str) -> Option<&'a str> {
    let start = s.find(prefix)? + prefix.len();
    let rest = &s[start..];
    let len = rest
        .bytes()
        .take_while(|b| b.is_ascii_alphanumeric())
        .count();
    if len == 0 {
        None
    } else {
        Some(&rest[..len])
    }
}

fn parse_declared_current_candidate_from_docs(
    readme_text: &str,
    changelog_text: &str,
) -> Result<DeclaredCandidateMetadata, String> {
    // 1. Parse README.md strictly within the top status blockquote BEFORE the first `---` divider.
    let readme_head_lines: Vec<&str> = readme_text
        .lines()
        .take_while(|line| line.trim() != "---")
        .collect();
    if readme_head_lines.len() == readme_text.lines().count() {
        return Err("README.md missing top '---' section divider".to_string());
    }

    let status_idx = readme_head_lines
        .iter()
        .position(|line| {
            line.trim_start()
                .starts_with("> **Development Status & Release Distinction:**")
        })
        .ok_or_else(|| {
            "README.md head missing '> **Development Status & Release Distinction:**' block"
                .to_string()
        })?;

    let status_block: Vec<&str> = readme_head_lines[status_idx..]
        .iter()
        .copied()
        .take_while(|line| line.trim_start().starts_with('>'))
        .collect();

    let release_line = status_block
        .iter()
        .copied()
        .find(|line| line.contains("Latest Published GitHub Release"))
        .ok_or_else(|| {
            "README.md status block missing Latest Published GitHub Release line".to_string()
        })?;
    let release_after_colon = release_line
        .split_once(":**")
        .map(|(_, rhs)| rhs)
        .ok_or_else(|| "README.md Latest Published GitHub Release line malformed".to_string())?;
    let latest_github_release = extract_first_backtick_token(release_after_colon)
        .filter(|tok| tok.starts_with('v') && tok.len() > 1)
        .ok_or_else(|| "README.md missing backtick-quoted latest GitHub release".to_string())?
        .to_string();

    let cargo_line = status_block
        .iter()
        .copied()
        .find(|line| line.contains("Cargo package version"))
        .ok_or_else(|| "README.md status block missing Cargo package version line".to_string())?;
    let (_, after_cargo_label) = cargo_line
        .split_once("Cargo package version")
        .ok_or_else(|| "README.md Cargo package version line malformed".to_string())?;
    let cargo_version = extract_first_backtick_token(after_cargo_label)
        .filter(|tok| !tok.is_empty() && tok.bytes().all(|b| b.is_ascii_digit() || b == b'.'))
        .ok_or_else(|| "README.md missing backtick-quoted Cargo package version".to_string())?
        .to_string();

    let current_state_line = status_block
        .iter()
        .copied()
        .find(|line| line.contains("Current Development State"))
        .ok_or_else(|| {
            "README.md status block missing Current Development State line".to_string()
        })?;
    let (_, state_rhs) = current_state_line
        .split_once(":**")
        .ok_or_else(|| "README.md Current Development State line malformed".to_string())?;
    let readme_cycle_tag = extract_alnum_token_after(state_rhs, "Cycle ")
        .ok_or_else(|| {
            format!("README.md Current Development State missing 'Cycle <TAG>': {state_rhs}")
        })?
        .to_string();
    if let Some(zyklus_tag) = extract_alnum_token_after(state_rhs, "Entwicklungsstand Zyklus ") {
        if zyklus_tag != readme_cycle_tag {
            return Err(format!(
                "README.md Current Development State inconsistent: Cycle '{readme_cycle_tag}' != Entwicklungsstand Zyklus '{zyklus_tag}'"
            ));
        }
    }
    let after_cycle = state_rhs
        .split_once(&format!("Cycle {readme_cycle_tag}"))
        .map(|(_, tail)| tail)
        .unwrap_or(state_rhs);
    let readme_candidate_raw = extract_first_backtick_token(after_cycle)
        .filter(|tok| tok.starts_with('v') && tok.len() > 1)
        .ok_or_else(|| {
            format!(
                "README.md Current Development State missing candidate version after Cycle {readme_cycle_tag}: {state_rhs}"
            )
        })?;
    let readme_candidate_version = if readme_candidate_raw.ends_with("-Kandidat") {
        readme_candidate_raw.to_string()
    } else {
        format!("{readme_candidate_raw}-Kandidat")
    };

    // 2. Parse CHANGELOG.md strictly from the VERY FIRST `## [` heading line only.
    let first_heading = changelog_text
        .lines()
        .map(str::trim)
        .find(|line| line.starts_with("## ["))
        .ok_or_else(|| "CHANGELOG.md missing top '## [' heading".to_string())?;
    let inner = first_heading
        .strip_prefix("## [Unreleased — Entwicklungsstand Zyklus ")
        .and_then(|s| s.strip_suffix(']'))
        .ok_or_else(|| {
            format!(
                "CHANGELOG.md top heading must match '## [Unreleased — Entwicklungsstand Zyklus <CYCLE> / <CANDIDATE>]', got: '{first_heading}'"
            )
        })?;
    let (cl_cycle, cl_candidate) = inner.split_once(" / ").ok_or_else(|| {
        format!("CHANGELOG.md top heading missing ' / ' separator: '{first_heading}'")
    })?;
    let cl_cycle = cl_cycle.trim();
    let cl_candidate = cl_candidate.trim();
    if cl_cycle.is_empty() || !cl_cycle.bytes().all(|b| b.is_ascii_alphanumeric()) {
        return Err(format!("CHANGELOG.md invalid cycle tag: '{cl_cycle}'"));
    }
    if !cl_candidate.starts_with('v') || !cl_candidate.ends_with("-Kandidat") {
        return Err(format!(
            "CHANGELOG.md invalid candidate label (expected v...-Kandidat): '{cl_candidate}'"
        ));
    }

    // 3. Enforce strict README <-> CHANGELOG head agreement.
    if readme_cycle_tag != cl_cycle {
        return Err(format!(
            "README.md/CHANGELOG.md cycle drift: README declares '{readme_cycle_tag}', CHANGELOG top heading declares '{cl_cycle}'"
        ));
    }
    if readme_candidate_version != cl_candidate {
        return Err(format!(
            "README.md/CHANGELOG.md candidate drift: README declares '{readme_candidate_version}', CHANGELOG top heading declares '{cl_candidate}'"
        ));
    }

    Ok(DeclaredCandidateMetadata {
        latest_github_release,
        cargo_version,
        cycle_tag: readme_cycle_tag,
        candidate_version: readme_candidate_version,
    })
}

fn load_live_declared_candidate_from_repo_docs() -> DeclaredCandidateMetadata {
    let root = repo_root();
    let readme = std::fs::read_to_string(root.join("README.md"))
        .expect("failed to read repository README.md");
    let changelog = std::fs::read_to_string(root.join("CHANGELOG.md"))
        .expect("failed to read repository CHANGELOG.md");
    parse_declared_current_candidate_from_docs(&readme, &changelog)
        .expect("README.md and CHANGELOG.md top candidate headers must parse cleanly and agree")
}

fn validate_version_surfaces_against_declared(
    surfaces: &CliVersionSurfaces<'_>,
    declared: &DeclaredCandidateMetadata,
) -> Result<(), String> {
    let expected = declared.expected_cli_version_line();
    let mut errs = Vec::new();

    let ver_line = surfaces.version_stdout.trim();
    if ver_line != expected {
        errs.push(format!(
            "CLI --version drift: docs declare '{} / {}' (expected '{}'), but binary emitted '{}'",
            declared.cycle_tag, declared.candidate_version, expected, ver_line
        ));
    }

    let help_first = surfaces.help_stdout.lines().next().unwrap_or("").trim();
    if help_first != expected {
        errs.push(format!(
            "CLI --help header drift: docs declare '{} / {}' (expected '{}'), but binary emitted '{}'",
            declared.cycle_tag, declared.candidate_version, expected, help_first
        ));
    }

    if errs.is_empty() {
        Ok(())
    } else {
        Err(errs.join(" | "))
    }
}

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
    let declared = load_live_declared_candidate_from_repo_docs();
    assert_eq!(declared.latest_github_release, "v19.2.1");
    assert_eq!(declared.cargo_version, env!("CARGO_PKG_VERSION"));
    assert_eq!(declared.cycle_tag, "19C11");
    assert_eq!(declared.candidate_version, "v19.25.16-Kandidat");
    assert_ne!(
        declared.latest_github_release,
        format!("v{}", declared.cargo_version)
    );

    let (code_long, out_long, err_long, dur_long) = run_cli(&["--help"]);
    assert_eq!(code_long, 0, "stderr: {err_long}");
    assert!(
        dur_long < Duration::from_secs(2),
        "--help took too long: {dur_long:?}"
    );
    let expected_header = declared.expected_cli_version_line();
    let actual_header = out_long.lines().next().unwrap_or("").trim();
    assert_eq!(
        actual_header, expected_header,
        "CLI --help header must match declared README.md + CHANGELOG.md candidate metadata (declared {} / {}, got '{actual_header}')",
        declared.cycle_tag, declared.candidate_version
    );
    assert!(
        !actual_header.contains("19C3")
            && !actual_header.contains("v19.25.7-Kandidat")
            && !actual_header.contains("19C6")
            && !actual_header.contains("v19.25.11-Kandidat")
            && !actual_header.contains("19C7")
            && !actual_header.contains("v19.25.12-Kandidat")
            && !actual_header.contains("19C8")
            && !actual_header.contains("v19.25.13-Kandidat")
            && !actual_header.contains("19C9")
            && !actual_header.contains("v19.25.14-Kandidat")
            && !actual_header.contains("19C10")
            && !actual_header.contains("v19.25.15-Kandidat"),
        "CLI --help must not emit stale 19C3/19C6/19C7/19C8/19C9/19C10 metadata: {actual_header}"
    );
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
fn cli_version_long_and_short_exit_zero_matching_declared_docs() {
    let declared = load_live_declared_candidate_from_repo_docs();
    assert_eq!(declared.latest_github_release, "v19.2.1");
    assert_eq!(declared.cargo_version, env!("CARGO_PKG_VERSION"));
    assert_eq!(declared.cycle_tag, "19C11");
    assert_eq!(declared.candidate_version, "v19.25.16-Kandidat");

    let (code_long, out_long, err_long, dur_long) = run_cli(&["--version"]);
    assert_eq!(code_long, 0, "stderr: {err_long}");
    assert!(
        dur_long < Duration::from_secs(2),
        "--version took too long: {dur_long:?}"
    );
    assert!(err_long.is_empty(), "unexpected stderr: {err_long}");

    let (code_help, out_help, err_help, _) = run_cli(&["--help"]);
    assert_eq!(code_help, 0, "stderr: {err_help}");

    let validation = validate_version_surfaces_against_declared(
        &CliVersionSurfaces {
            version_stdout: &out_long,
            help_stdout: &out_help,
        },
        &declared,
    );
    assert!(
        validation.is_ok(),
        "Real compiled hainbuch-cad binary drifted from declared README.md + CHANGELOG.md metadata: {}",
        validation.unwrap_err()
    );
    assert!(
        !out_long.contains("19C3")
            && !out_long.contains("v19.25.7-Kandidat")
            && !out_long.contains("19C6")
            && !out_long.contains("v19.25.11-Kandidat")
            && !out_long.contains("19C7")
            && !out_long.contains("v19.25.12-Kandidat")
            && !out_long.contains("19C8")
            && !out_long.contains("v19.25.13-Kandidat")
            && !out_long.contains("19C9")
            && !out_long.contains("v19.25.14-Kandidat")
            && !out_long.contains("19C10")
            && !out_long.contains("v19.25.15-Kandidat"),
        "Real compiled binary --version must not emit stale 19C3/19C6/19C7/19C8/19C9/19C10 metadata: {out_long}"
    );

    // Source-level SSOT guard: startup.rs must re-export from hainbuch_core::version with ZERO duplicate literals!
    let startup_src =
        std::fs::read_to_string(repo_root().join("crates/hainbuch-app/src/startup.rs"))
            .expect("read crates/hainbuch-app/src/startup.rs");
    let startup_prod = startup_src
        .split("#[cfg(test)]")
        .next()
        .expect("startup.rs non-test section");
    assert!(
        startup_prod.contains("pub use hainbuch_core::version::"),
        "startup.rs must strictly re-export version metadata from hainbuch_core::version"
    );
    for forbidden in [
        "\"19C3\"",
        "\"19C6\"",
        "\"19C7\"",
        "\"19C8\"",
        "\"19C9\"",
        "\"19C10\"",
        "\"19C11\"",
        "\"v19.25.",
    ] {
        assert!(
            !startup_prod.contains(forbidden),
            "startup.rs non-test code must contain ZERO hardcoded {forbidden} literals"
        );
    }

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
fn stale_19c3_version_output_is_explicitly_rejected_against_declared_docs() {
    let declared = load_live_declared_candidate_from_repo_docs();
    for (stale_cycle, stale_candidate) in [
        ("19C3", "v19.25.7-Kandidat"),
        ("19C6", "v19.25.11-Kandidat"),
        ("19C7", "v19.25.12-Kandidat"),
        ("19C8", "v19.25.13-Kandidat"),
        ("19C9", "v19.25.14-Kandidat"),
        ("19C10", "v19.25.15-Kandidat"),
    ] {
        let stale_ver = format!("Hainbuch CAD 19.4.0 (Zyklus {stale_cycle} / {stale_candidate})\n");
        let stale_help = format!(
            "Hainbuch CAD 19.4.0 (Zyklus {stale_cycle} / {stale_candidate})\nParametrisches 3D-CAD- und Engineering-System\n"
        );

        let err = validate_version_surfaces_against_declared(
            &CliVersionSurfaces {
                version_stdout: &stale_ver,
                help_stdout: &stale_help,
            },
            &declared,
        )
        .expect_err("Validator MUST reject deliberately stale version/help output");
        assert!(
            err.contains("CLI --version drift") && err.contains("CLI --help header drift"),
            "Error must report both --version and --help drift for {stale_cycle}: {err}"
        );
        assert!(
            err.contains(stale_cycle) && err.contains(stale_candidate),
            "Error must name stale {stale_cycle} / {stale_candidate} output: {err}"
        );
        assert!(
            err.contains(&declared.cycle_tag) && err.contains(&declared.candidate_version),
            "Error must name declared '{}' / '{}': {err}",
            declared.cycle_tag,
            declared.candidate_version
        );
    }

    // Also prove the parser itself fails closed when README.md and CHANGELOG.md disagree!
    let readme_19c5b = r#"> **Development Status & Release Distinction:**
> - **Latest Published GitHub Release (`GET /releases/latest`):** **`v19.2.1`** (`2026-12-24`).
> - **Annotated Git Tag & Cargo Package Version on `main`:** Tag **`v19.4.0`** on `main @ 1fc67a9`, Cargo package version **`19.4.0`**.
> - **Current Development State (Candidate Branch `test`):** **Cycle 19C5B (`v19.25.10` candidate / Entwicklungsstand Zyklus 19C5B)** — test.

---
"#;
    let changelog_19c3 =
        "# Changelog\n\n## [Unreleased — Entwicklungsstand Zyklus 19C3 / v19.25.7-Kandidat]\n";
    let doc_err = parse_declared_current_candidate_from_docs(readme_19c5b, changelog_19c3)
        .expect_err("Parser MUST fail closed when README.md and CHANGELOG.md top headers disagree");
    assert!(
        doc_err.contains("19C5B") && doc_err.contains("19C3"),
        "Doc-mismatch error must name both cycles: {doc_err}"
    );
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
