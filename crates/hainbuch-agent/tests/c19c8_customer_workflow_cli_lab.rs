//! Cycle 19C8 (`v19.25.13`-Kandidat) Phase 1B — Independent Paying-Customer CLI Workflow Lab:
//!
//! Proves all four customer-readiness pillars end-to-end through the real compiled `hainbuch-cli`
//! binary (plus `AgentSession` `cad_add_feature` threaded bolt circle):
//! 1. **Test 1 (Full Customer End-to-End Flow — Normal Host WITH Gmsh AND Zero-Gmsh!):**
//!    `new --template flange --thread M12x1.5` -> `verify` -> `inspect` -> `export` (STEP + AP242)
//!    -> `render` -> `drawing` (SVG + PDF with default visible `BOHRUNGSTABELLE` & `M12x1.5`!)
//!    -> `dfm` -> `cam` (`G98`) -> `fem` (default `auto` WITH normal host Gmsh, default `auto`
//!    WITHOUT Gmsh, AND explicit `--mesher native`!)
//! 2. **Test 2 (Human-First `GEHT / GEHT NICHT` vs `--json` Contract & `solver-info`):**
//!    Verifies `--human` (before/after subcommand), `--summary`, `--short`, `HAINBUCH_CLI_FORMAT=human`,
//!    concise German output (`<= 14` lines, ZERO raw JSON `{}`), `--json` machine contract,
//!    conflict exit `2` (`--json --human`, `drawing --hole-table --no-hole-table`), `--no-hole-table`,
//!    and prominent `builtin_tet10` reporting in `solver-info`.
//! 3. **Test 3 (`add-thread` Upgrade & Negative Fail-Closed Controls):**
//!    Upgrades smooth `examples/spannflansch_dn110.hcad` (`0` authoritative threads) via
//!    `hainbuch-cli add-thread` -> `6` authoritative `M12x1.5` threads + drawing table, tests
//!    single threaded hole (`--x`/`--y`) and new threaded pattern (`--bcd`/`--count`) plus
//!    `cad_add_feature` auto-tap-drill, and verifies every fail-closed negative control
//!    (invalid `--thread M999x99` touches 0 files, `verify --min-wall 999` -> `GEHT NICHT`,
//!    `fem --mesher hex8 --res 5` -> `NICHT VERIFIZIERT`, `fem --mesher tet10` with missing Gmsh
//!    -> exit `1` + `--mesher auto`/`--mesher native` hint, and `fem --mesher native --fy -5000000`
//!    overload -> `GEHT NICHT (FAIL)` exit `1`).

use hainbuch_agent::AgentSession;
use serde_json::{json, Value};
use std::path::{Path, PathBuf};
use std::process::{Command, Output};
use std::sync::atomic::{AtomicU64, Ordering};

static WS_SEQ: AtomicU64 = AtomicU64::new(1);

struct TempWorkspace {
    dir: PathBuf,
}

impl TempWorkspace {
    fn new(tag: &str) -> Self {
        let id = WS_SEQ.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "hainbuch_c19c8_cli_lab_{tag}_{}_{}",
            std::process::id(),
            id
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("create temp workspace");
        Self { dir }
    }

    fn path(&self) -> &Path {
        &self.dir
    }

    fn copy_example(&self, example_name: &str, dest_name: &str) -> PathBuf {
        let src = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples")
            .join(example_name);
        let dst = self.dir.join(dest_name);
        std::fs::copy(&src, &dst).expect("copy example file");
        dst
    }
}

impl Drop for TempWorkspace {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

fn cli_bin() -> &'static str {
    env!("CARGO_BIN_EXE_hainbuch-cli")
}

fn run_cli(args: &[&str], cwd: &Path) -> Output {
    Command::new(cli_bin())
        .args(args)
        .current_dir(cwd)
        .env_remove("HAINBUCH_CLI_FORMAT")
        .output()
        .expect("spawn hainbuch-cli")
}

fn run_cli_with_env(args: &[&str], cwd: &Path, envs: &[(&str, Option<&str>)]) -> Output {
    let mut cmd = Command::new(cli_bin());
    cmd.args(args)
        .current_dir(cwd)
        .env_remove("HAINBUCH_CLI_FORMAT");
    for (k, v) in envs {
        match v {
            Some(val) => {
                cmd.env(k, val);
            }
            None => {
                cmd.env_remove(k);
            }
        }
    }
    cmd.output().expect("spawn hainbuch-cli with env")
}

/// Builds a PATH string with every directory containing a `gmsh` / `gmsh.exe` binary removed.
fn path_without_gmsh() -> String {
    let Some(path_os) = std::env::var_os("PATH") else {
        return String::new();
    };
    let kept: Vec<PathBuf> = std::env::split_paths(&path_os)
        .filter(|dir| !dir.join("gmsh").exists() && !dir.join("gmsh.exe").exists())
        .collect();
    std::env::join_paths(kept)
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_default()
}

fn stdout_str(out: &Output) -> String {
    String::from_utf8_lossy(&out.stdout).into_owned()
}

fn parse_stdout_json(out: &Output) -> Value {
    let txt = stdout_str(out);
    serde_json::from_str(&txt).unwrap_or_else(|e| {
        panic!(
            "failed to parse CLI JSON ({e}):\nstdout:\n{txt}\nstderr:\n{}",
            String::from_utf8_lossy(&out.stderr)
        )
    })
}

fn assert_concise_human_output(txt: &str, expected_verdict_prefix: &str, label: &str) {
    let lines: Vec<&str> = txt.lines().filter(|l| !l.trim().is_empty()).collect();
    assert!(
        !lines.is_empty() && lines.len() <= 14,
        "{label}: expected 1..=14 concise human lines, got {}:\n{txt}",
        lines.len()
    );
    let trimmed = txt.trim_start();
    assert!(
        !trimmed.starts_with('{') && !txt.contains('{') && !txt.contains('}'),
        "{label}: human output must contain ZERO JSON braces:\n{txt}"
    );
    assert!(
        lines[0].starts_with(expected_verdict_prefix),
        "{label}: line 1 must start with '{expected_verdict_prefix}', got:\n{txt}"
    );
}

#[test]
fn c19c8_test1_full_customer_workflow_zero_gmsh_end_to_end() {
    let ws = TempWorkspace::new("customer_e2e");
    let ws_str = ws.path().to_string_lossy().to_string();

    // 1. `new flansch.hcad --template flange --thread M12x1.5 --human`
    let out_new = run_cli(
        &[
            "new",
            "flansch.hcad",
            "--template",
            "flange",
            "--thread",
            "M12x1.5",
            "--human",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        out_new.status.success(),
        "new threaded flange failed: {}",
        stdout_str(&out_new)
    );
    let txt_new = stdout_str(&out_new);
    assert_concise_human_output(&txt_new, "GEHT (PASS)", "new");
    assert!(
        txt_new.contains("6× M12x1.5") && txt_new.contains("echt"),
        "new --human must announce 6× M12x1.5 (echt):\n{txt_new}"
    );
    assert!(ws.path().join("flansch.hcad").is_file());

    // 2. `verify flansch.hcad --human`
    let out_ver = run_cli(
        &[
            "verify",
            "flansch.hcad",
            "--human",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        out_ver.status.success(),
        "verify threaded flange failed:\n{}",
        stdout_str(&out_ver)
    );
    let txt_ver = stdout_str(&out_ver);
    assert_concise_human_output(&txt_ver, "GEHT (PASS)", "verify");
    assert!(
        txt_ver.contains("110×46 mm"),
        "verify --human missing 110×46 mm:\n{txt_ver}"
    );
    assert!(
        txt_ver.contains("1.6") && txt_ver.contains("kg"),
        "verify --human missing ~1.6 kg mass:\n{txt_ver}"
    );
    assert!(
        txt_ver.contains("6× M12x1.5"),
        "verify --human missing 6× M12x1.5 thread summary:\n{txt_ver}"
    );

    // 3. `inspect flansch.hcad --json` -> 6 authoritative threads, 0 inferred hints
    let out_insp = run_cli(
        &[
            "inspect",
            "flansch.hcad",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(out_insp.status.success());
    let j_insp = parse_stdout_json(&out_insp);
    assert_eq!(j_insp["ok"], true, "{j_insp}");
    assert_eq!(
        j_insp["authoritative_threads"].as_array().map(Vec::len),
        Some(6),
        "expected 6 authoritative threads: {j_insp}"
    );
    assert_eq!(j_insp["authoritative_thread_count"], 6);
    assert_eq!(
        j_insp["inferred_thread_hints"].as_array().map(Vec::len),
        Some(0),
        "expected 0 inferred thread hints: {j_insp}"
    );
    assert_eq!(j_insp["inferred_thread_hint_count"], 0);

    // 4. `export flansch.hcad flansch.step --human` (plus AP242 semantic PMI verification)
    let out_exp = run_cli(
        &[
            "export",
            "flansch.hcad",
            "flansch.step",
            "--human",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        out_exp.status.success(),
        "export STEP failed:\n{}",
        stdout_str(&out_exp)
    );
    assert_concise_human_output(&stdout_str(&out_exp), "GEHT (PASS)", "export step");
    let step_txt =
        std::fs::read_to_string(ws.path().join("flansch.step")).expect("read flansch.step");
    assert!(
        step_txt.contains("ISO-10303-21") && step_txt.contains("42CrMo4"),
        "exported flansch.step must be valid STEP with semantic material 42CrMo4"
    );

    let out_ap242 = run_cli(
        &[
            "export",
            "flansch.hcad",
            "flansch_ap242.step",
            "--ap242",
            "--human",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        out_ap242.status.success(),
        "export STEP AP242 failed:\n{}",
        stdout_str(&out_ap242)
    );
    assert_concise_human_output(&stdout_str(&out_ap242), "GEHT (PASS)", "export step ap242");
    let ap242_txt = std::fs::read_to_string(ws.path().join("flansch_ap242.step"))
        .expect("read flansch_ap242.step");
    assert!(
        ap242_txt.contains("M12x1.5"),
        "exported STEP AP242 must carry M12x1.5 thread PMI"
    );
    let ap242_pmi = std::fs::read_to_string(ws.path().join("flansch_ap242.pmi.json"))
        .expect("read flansch_ap242.pmi.json");
    assert!(
        ap242_pmi.contains("M12x1.5"),
        "exported STEP AP242 sidecar must carry M12x1.5"
    );

    // 5. `render flansch.hcad flansch.png --human`
    let out_ren = run_cli(
        &[
            "render",
            "flansch.hcad",
            "flansch.png",
            "--human",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        out_ren.status.success(),
        "render PNG failed:\n{}",
        stdout_str(&out_ren)
    );
    assert_concise_human_output(&stdout_str(&out_ren), "GEHT (PASS)", "render");
    let png_bytes = std::fs::read(ws.path().join("flansch.png")).expect("read flansch.png");
    assert!(
        png_bytes.len() > 1024 && png_bytes.starts_with(b"\x89PNG\r\n\x1a\n"),
        "flansch.png must be a valid PNG"
    );

    // 6. `drawing flansch.hcad flansch.svg --sheet A3 --human` & `flansch.pdf` (WITHOUT --hole-table!)
    let out_svg = run_cli(
        &[
            "drawing",
            "flansch.hcad",
            "flansch.svg",
            "--sheet",
            "A3",
            "--human",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        out_svg.status.success(),
        "drawing SVG failed:\n{}",
        stdout_str(&out_svg)
    );
    let txt_svg_cli = stdout_str(&out_svg);
    assert_concise_human_output(&txt_svg_cli, "GEHT (PASS)", "drawing svg");
    assert!(
        txt_svg_cli.contains("sichtbar"),
        "drawing --human should report visible hole table:\n{txt_svg_cli}"
    );
    let svg_src = std::fs::read_to_string(ws.path().join("flansch.svg")).expect("read flansch.svg");
    assert!(
        svg_src.contains("BOHRUNGSTABELLE"),
        "SVG must include BOHRUNGSTABELLE by default"
    );
    assert_eq!(
        svg_src.matches("M12x1.5 (Ø10.5)").count(),
        6,
        "SVG BOHRUNGSTABELLE must contain 6 M12x1.5 rows"
    );
    assert!(
        svg_src.contains("6× M12×1.5 (TK Ø88)"),
        "SVG must contain grouped 6× M12×1.5 (TK Ø88) thread label"
    );

    let out_pdf = run_cli(
        &[
            "drawing",
            "flansch.hcad",
            "flansch.pdf",
            "--sheet",
            "A3",
            "--human",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        out_pdf.status.success(),
        "drawing PDF failed:\n{}",
        stdout_str(&out_pdf)
    );
    assert_concise_human_output(&stdout_str(&out_pdf), "GEHT (PASS)", "drawing pdf");
    let pdf_bytes = std::fs::read(ws.path().join("flansch.pdf")).expect("read flansch.pdf");
    let pdf_txt = String::from_utf8_lossy(&pdf_bytes);
    assert!(pdf_txt.starts_with("%PDF-"));
    assert!(
        pdf_txt.contains("BOHRUNGSTABELLE"),
        "PDF must include BOHRUNGSTABELLE by default"
    );
    assert_eq!(
        pdf_txt.matches(r"M12x1.5 \(D10.5\)").count(),
        6,
        "PDF BOHRUNGSTABELLE must contain 6 M12x1.5 rows"
    );
    assert!(
        pdf_txt.contains(r"6x M12x1.5 \(TK D88\)"),
        "PDF must contain grouped 6x M12x1.5 thread label"
    );

    // 7. `dfm flansch.hcad --human` -> GEHT, Grade A
    let out_dfm = run_cli(
        &[
            "dfm",
            "flansch.hcad",
            "--human",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        out_dfm.status.success(),
        "dfm failed:\n{}",
        stdout_str(&out_dfm)
    );
    let txt_dfm = stdout_str(&out_dfm);
    assert_concise_human_output(&txt_dfm, "GEHT (PASS)", "dfm");
    assert!(
        txt_dfm.contains("Note A"),
        "dfm --human expected Grade A:\n{txt_dfm}"
    );

    // 8. `cam flansch.hcad --out flansch.nc --controller fanuc --human` -> GEHT, .nc contains G98
    let out_cam = run_cli(
        &[
            "cam",
            "flansch.hcad",
            "--out",
            "flansch.nc",
            "--controller",
            "fanuc",
            "--human",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        out_cam.status.success(),
        "cam failed:\n{}",
        stdout_str(&out_cam)
    );
    assert_concise_human_output(&stdout_str(&out_cam), "GEHT (PASS)", "cam");
    let nc_txt = std::fs::read_to_string(ws.path().join("flansch.nc")).expect("read flansch.nc");
    assert!(nc_txt.contains("G98"), "Fanuc G-code must contain G98");

    // 9a. Default customer FEM WITH normal host environment (Gmsh present on host):
    //     `hainbuch-cli fem flansch.hcad --human` & `--json` MUST ALWAYS exit 0 with verified
    //     quadratic Tet10 (`GEHT (PASS)`, `safety_release_allowed == true`, `0` inverted elements)
    //     and NEVER regress to unverified linear Gmsh Tet4 (`NOT_VERIFIED` / rc=1)!
    let out_fem_host_human = run_cli(
        &[
            "fem",
            "flansch.hcad",
            "--human",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        out_fem_host_human.status.success(),
        "default host `fem --human` must exit 0:\n{}",
        stdout_str(&out_fem_host_human)
    );
    let txt_fem_host = stdout_str(&out_fem_host_human);
    assert_concise_human_output(&txt_fem_host, "GEHT (PASS)", "fem host auto");
    assert!(
        txt_fem_host.contains("Tet10") && !txt_fem_host.contains("Tet4"),
        "default host FEM --human must report quadratic Tet10 (never Tet4):\n{txt_fem_host}"
    );
    assert!(
        txt_fem_host.contains("0 invertiert"),
        "default host FEM --human must report 0 inverted Tet10 elements:\n{txt_fem_host}"
    );

    let out_fem_host_json = run_cli(
        &["fem", "flansch.hcad", "--json", "--workspace-root", &ws_str],
        ws.path(),
    );
    assert!(
        out_fem_host_json.status.success(),
        "default host `fem --json` must exit 0:\n{}",
        stdout_str(&out_fem_host_json)
    );
    let j_fem_host = parse_stdout_json(&out_fem_host_json);
    assert_eq!(j_fem_host["ok"], true, "{j_fem_host}");
    assert_eq!(j_fem_host["verified"], true, "{j_fem_host}");
    assert_eq!(j_fem_host["overall_verdict"], "PASS", "{j_fem_host}");
    assert_eq!(j_fem_host["safety_release_allowed"], true, "{j_fem_host}");
    assert!(
        j_fem_host["mesher_used"]
            .as_str()
            .is_some_and(|s| s.contains("Conformal Tet10") && !s.contains("Tet4")),
        "default host FEM must use quadratic Conformal Tet10: {j_fem_host}"
    );
    assert_eq!(
        j_fem_host["tet10_jacobian_cert"]["certified_inverted_elements"], 0,
        "default host Tet10 must have 0 inverted elements: {j_fem_host}"
    );
    assert_eq!(
        j_fem_host["tet10_jacobian_cert"]["all_certified_positive"], true,
        "{j_fem_host}"
    );

    // 9b. Zero-Gmsh FEM: default `--mesher auto` WITHOUT Gmsh (PATH stripped + Gmsh env blocked)
    //     AND explicit `--mesher native` (PATH stripped + GMSH_BIN & HAINBUCH_GMSH_BIN removed)!
    let clean_path = path_without_gmsh();
    let out_fem_auto_human = run_cli_with_env(
        &[
            "fem",
            "flansch.hcad",
            "--human",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
        &[
            ("PATH", Some(&clean_path)),
            ("GMSH_BIN", None),
            (
                "HAINBUCH_GMSH_BIN",
                Some("/nonexistent/hainbuch_c19c8_no_gmsh"),
            ),
        ],
    );
    assert!(
        out_fem_auto_human.status.success(),
        "zero-Gmsh default `fem --human` must exit 0:\n{}",
        stdout_str(&out_fem_auto_human)
    );
    let txt_fem = stdout_str(&out_fem_auto_human);
    assert_concise_human_output(&txt_fem, "GEHT (PASS)", "fem zero-gmsh auto");
    assert!(
        txt_fem.contains("Integriert Tet10"),
        "zero-Gmsh FEM --human must report Integriert Tet10:\n{txt_fem}"
    );
    assert!(
        txt_fem.contains("0 invertiert"),
        "zero-Gmsh FEM --human must report 0 inverted Tet10 elements:\n{txt_fem}"
    );

    let out_fem_auto_json = run_cli_with_env(
        &["fem", "flansch.hcad", "--json", "--workspace-root", &ws_str],
        ws.path(),
        &[
            ("PATH", Some(&clean_path)),
            ("GMSH_BIN", None),
            (
                "HAINBUCH_GMSH_BIN",
                Some("/nonexistent/hainbuch_c19c8_no_gmsh"),
            ),
        ],
    );
    assert!(
        out_fem_auto_json.status.success(),
        "zero-Gmsh default `fem --json` must exit 0:\n{}",
        stdout_str(&out_fem_auto_json)
    );
    let j_fem = parse_stdout_json(&out_fem_auto_json);
    assert_eq!(j_fem["ok"], true, "{j_fem}");
    assert_eq!(j_fem["verified"], true, "{j_fem}");
    assert_eq!(j_fem["overall_verdict"], "PASS", "{j_fem}");
    assert_eq!(j_fem["safety_release_allowed"], true, "{j_fem}");
    assert!(
        j_fem["mesher_used"]
            .as_str()
            .is_some_and(|s| s.contains("Built-in Native")),
        "default zero-Gmsh FEM must use Built-in Native Tet10: {j_fem}"
    );
    assert!(
        j_fem["gmsh_version"].is_null(),
        "Built-in Native FEM must not attach gmsh_version: {j_fem}"
    );
    assert_eq!(
        j_fem["tet10_jacobian_cert"]["certified_inverted_elements"], 0,
        "Built-in Native Tet10 must have 0 inverted elements: {j_fem}"
    );
    assert_eq!(
        j_fem["tet10_jacobian_cert"]["all_certified_positive"], true,
        "{j_fem}"
    );

    // Explicit `--mesher native` also succeeds with zero Gmsh env vars
    let out_fem_native = run_cli_with_env(
        &[
            "fem",
            "flansch.hcad",
            "--mesher",
            "native",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
        &[
            ("PATH", Some(&clean_path)),
            ("GMSH_BIN", None),
            ("HAINBUCH_GMSH_BIN", None),
        ],
    );
    assert!(out_fem_native.status.success());
    let j_nat = parse_stdout_json(&out_fem_native);
    assert_eq!(j_nat["ok"], true);
    assert_eq!(j_nat["overall_verdict"], "PASS");
    assert_eq!(j_nat["safety_release_allowed"], true);
    assert!(j_nat["mesher_used"]
        .as_str()
        .is_some_and(|s| s.contains("Built-in Native")));
    assert_eq!(
        j_nat["tet10_jacobian_cert"]["certified_inverted_elements"],
        0
    );
    assert_eq!(j_nat["tet10_jacobian_cert"]["all_certified_positive"], true);
}

#[test]
fn c19c8_test2_human_vs_json_mode_solver_info_and_flag_conflicts() {
    let ws = TempWorkspace::new("modes_and_solver");
    let ws_str = ws.path().to_string_lossy().to_string();
    ws.copy_example("spannflansch_dn110.hcad", "dn110.hcad");

    // 1. `solver-info --human` prints built-in Tet10 FIRST before Gmsh & CalculiX
    let out_si_h = run_cli(&["solver-info", "--human"], ws.path());
    assert!(out_si_h.status.success());
    let txt_si = stdout_str(&out_si_h);
    assert_concise_human_output(&txt_si, "GEHT (PASS)", "solver-info --human");
    let idx_builtin = txt_si
        .find("Integrierter Tet10-Vernetzer : bereit (eingebaut, kein Zusatzprogramm noetig)")
        .expect("solver-info human must print built-in Tet10 status");
    let idx_gmsh = txt_si.find("Gmsh").expect("solver-info must mention Gmsh");
    let idx_ccx = txt_si
        .find("CalculiX")
        .expect("solver-info must mention CalculiX");
    assert!(
        idx_builtin < idx_gmsh && idx_builtin < idx_ccx,
        "built-in Tet10 must appear BEFORE Gmsh and CalculiX:\n{txt_si}"
    );

    // 2. `solver-info --json` reports `builtin_tet10` alongside existing `gmsh` & `ccx`
    let out_si_j = run_cli(&["solver-info", "--json"], ws.path());
    assert!(out_si_j.status.success());
    let j_si = parse_stdout_json(&out_si_j);
    assert_eq!(j_si["ok"], true);
    assert_eq!(j_si["builtin_tet10"]["runnable"], true, "{j_si}");
    assert_eq!(
        j_si["builtin_tet10"]["external_dependency_required"], false,
        "{j_si}"
    );
    assert!(j_si["gmsh"].is_object() && j_si["ccx"].is_object());

    // 3. Global `--human` / `--summary` / `--short` accepted BEFORE and AFTER subcommand,
    //    plus `HAINBUCH_CLI_FORMAT=human` env override!
    for (label, args, env_val) in [
        (
            "before --human",
            vec![
                "--human",
                "verify",
                "dn110.hcad",
                "--workspace-root",
                &ws_str,
            ],
            None,
        ),
        (
            "after --summary",
            vec![
                "verify",
                "dn110.hcad",
                "--summary",
                "--workspace-root",
                &ws_str,
            ],
            None,
        ),
        (
            "after --short",
            vec!["dfm", "dn110.hcad", "--short", "--workspace-root", &ws_str],
            None,
        ),
        (
            "env human verify",
            vec!["verify", "dn110.hcad", "--workspace-root", &ws_str],
            Some("human"),
        ),
        (
            "env summary cam",
            vec![
                "cam",
                "dn110.hcad",
                "--out",
                "dn110_env.nc",
                "--workspace-root",
                &ws_str,
            ],
            Some("summary"),
        ),
        (
            "env human drawing",
            vec![
                "drawing",
                "dn110.hcad",
                "dn110_env.svg",
                "--workspace-root",
                &ws_str,
            ],
            Some("human"),
        ),
    ] {
        let out = run_cli_with_env(&args, ws.path(), &[("HAINBUCH_CLI_FORMAT", env_val)]);
        assert!(
            out.status.success(),
            "{label} failed:\n{}",
            stdout_str(&out)
        );
        assert_concise_human_output(&stdout_str(&out), "GEHT (PASS)", label);
    }

    // 4. Explicit `--json` returns valid JSON even if `HAINBUCH_CLI_FORMAT=human` is set!
    let out_j_override = run_cli_with_env(
        &[
            "verify",
            "dn110.hcad",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
        &[("HAINBUCH_CLI_FORMAT", Some("human"))],
    );
    assert!(out_j_override.status.success());
    let j_ov = parse_stdout_json(&out_j_override);
    assert_eq!(j_ov["ok"], true);
    assert_eq!(j_ov["overall_verdict"], "PASS");

    // 5. Conflicting `--json` + (`--human`|`--summary`|`--short`) MUST exit 2!
    for conflict in [
        &["verify", "dn110.hcad", "--json", "--human"][..],
        &["--human", "verify", "dn110.hcad", "--json"][..],
        &["verify", "dn110.hcad", "--json", "--summary"][..],
        &["verify", "dn110.hcad", "--json", "--short"][..],
    ] {
        let out = run_cli(conflict, ws.path());
        assert_eq!(
            out.status.code(),
            Some(2),
            "conflict {conflict:?} must exit 2, got {:?}:\n{}",
            out.status.code(),
            stdout_str(&out)
        );
    }

    // 6. `drawing --hole-table --no-hole-table` exits 2, and `--no-hole-table` hides BOHRUNGSTABELLE
    let out_drw_conflict = run_cli(
        &[
            "drawing",
            "dn110.hcad",
            "conflict.svg",
            "--hole-table",
            "--no-hole-table",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert_eq!(out_drw_conflict.status.code(), Some(2));
    assert!(!ws.path().join("conflict.svg").exists());

    let out_no_ht = run_cli(
        &[
            "drawing",
            "dn110.hcad",
            "no_ht.svg",
            "--no-hole-table",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(out_no_ht.status.success());
    let j_no_ht = parse_stdout_json(&out_no_ht);
    assert_eq!(j_no_ht["show_hole_table"], false);
    let no_ht_svg = std::fs::read_to_string(ws.path().join("no_ht.svg")).expect("read no_ht.svg");
    assert!(!no_ht_svg.contains("BOHRUNGSTABELLE"));

    // 7. `--help` documents `--human` / `--summary` / `--json` and `add-thread`
    let out_help = run_cli(&["--help"], ws.path());
    assert!(out_help.status.success());
    let help_txt = stdout_str(&out_help);
    for needle in [
        "--human",
        "--summary",
        "--json",
        "add-thread",
        "--no-hole-table",
    ] {
        assert!(
            help_txt.contains(needle),
            "--help missing '{needle}':\n{help_txt}"
        );
    }
}

#[test]
fn c19c8_test3_add_thread_upgrade_and_negative_fail_closed_controls() {
    let ws = TempWorkspace::new("add_thread_and_negatives");
    let ws_str = ws.path().to_string_lossy().to_string();
    ws.copy_example("spannflansch_dn110.hcad", "smooth.hcad");

    // 1. Smooth example DN110 starts with 0 authoritative threads & 6 inferred hints
    let j_smooth = parse_stdout_json(&run_cli(
        &[
            "inspect",
            "smooth.hcad",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    ));
    assert_eq!(j_smooth["authoritative_thread_count"], 0);
    assert_eq!(j_smooth["inferred_thread_hint_count"], 6);

    // 2. Upgrade smooth flange via `add-thread smooth.hcad --thread M12x1.5 --out threaded.hcad`
    let out_up = run_cli(
        &[
            "add-thread",
            "smooth.hcad",
            "--thread",
            "M12x1.5",
            "--out",
            "threaded.hcad",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        out_up.status.success(),
        "add-thread upgrade failed:\n{}",
        stdout_str(&out_up)
    );
    let j_up = parse_stdout_json(&out_up);
    assert_eq!(j_up["ok"], true, "{j_up}");
    assert_eq!(j_up["authoritative_thread_count"], 6, "{j_up}");
    assert_eq!(j_up["inferred_thread_hint_count"], 0, "{j_up}");

    // Drawing of upgraded flange automatically displays BOHRUNGSTABELLE + M12x1.5 rows!
    let out_drw_up = run_cli(
        &[
            "drawing",
            "threaded.hcad",
            "threaded.svg",
            "--sheet",
            "A4",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(out_drw_up.status.success());
    let up_svg =
        std::fs::read_to_string(ws.path().join("threaded.svg")).expect("read threaded.svg");
    assert!(up_svg.contains("BOHRUNGSTABELLE"));
    assert_eq!(up_svg.matches("M12x1.5 (Ø10.5)").count(), 6);

    // Also test adding a single threaded hole (`--x --y`) and a new threaded pattern (`--bcd --count`)
    let out_single = run_cli(
        &[
            "add-thread",
            "threaded.hcad",
            "--thread",
            "M8",
            "--x",
            "26",
            "--y",
            "0",
            "--depth",
            "14",
            "--out",
            "threaded_plus_m8.hcad",
            "--human",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        out_single.status.success(),
        "add-thread single M8 failed:\n{}",
        stdout_str(&out_single)
    );
    assert_concise_human_output(&stdout_str(&out_single), "GEHT (PASS)", "add-thread single");
    let j_plus = parse_stdout_json(&run_cli(
        &[
            "inspect",
            "threaded_plus_m8.hcad",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    ));
    assert_eq!(j_plus["authoritative_thread_count"], 7, "{j_plus}");

    // Direct `AgentSession` `cad_add_feature` ("circular_hole_pattern") with `thread_designation`
    // auto-defaults `hole_dia_mm` to ISO tap-drill (8.5 mm for M10) and produces 4 authoritative threads
    let mut sess = AgentSession::new_sample_flange();
    let add_pat = sess.call_tool(
        "cad_add_feature",
        &json!({
            "type": "circular_hole_pattern",
            "name": "Zusatz_M10",
            "bolt_circle_dia_mm": 54.0,
            "count": 4,
            "thread_designation": "M10",
            "through_all": true
        }),
    );
    assert!(
        !add_pat.is_error,
        "cad_add_feature threaded circular_hole_pattern failed: {}",
        add_pat.payload
    );
    let st = sess.call_tool("cad_get_state", &json!({}));
    assert_eq!(
        st.payload["authoritative_thread_count"], 4,
        "{}",
        st.payload
    );

    // 3. Negative control: invalid `--thread M999x99` -> exit 1 (`GEHT NICHT`), sentinel untouched!
    let sentinel = ws.path().join("sentinel_untouched.hcad");
    std::fs::write(&sentinel, b"SENTINEL_C19C8_UNTOUCHED").expect("write sentinel");
    let out_bad_th = run_cli(
        &[
            "add-thread",
            "smooth.hcad",
            "--thread",
            "M999x99",
            "--out",
            "sentinel_untouched.hcad",
            "--human",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(!out_bad_th.status.success());
    assert_concise_human_output(&stdout_str(&out_bad_th), "GEHT NICHT (FAIL)", "bad thread");
    assert_eq!(
        std::fs::read(&sentinel).expect("read sentinel"),
        b"SENTINEL_C19C8_UNTOUCHED",
        "invalid --thread MUST NOT touch target file"
    );

    let out_bad_new = run_cli(
        &[
            "new",
            "never_created.hcad",
            "--template",
            "flange",
            "--thread",
            "M999x99",
            "--human",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(!out_bad_new.status.success());
    assert_concise_human_output(
        &stdout_str(&out_bad_new),
        "GEHT NICHT (FAIL)",
        "bad new thread",
    );
    assert!(
        !ws.path().join("never_created.hcad").exists(),
        "invalid new --thread must create 0 files"
    );

    // 4. Negative control: `verify --min-wall 999 --human` -> exit 1, `GEHT NICHT (FAIL)`
    let out_wall = run_cli(
        &[
            "verify",
            "smooth.hcad",
            "--min-wall",
            "999",
            "--human",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(!out_wall.status.success());
    assert_concise_human_output(&stdout_str(&out_wall), "GEHT NICHT (FAIL)", "verify fail");

    // 5. Negative control: `fem --mesher hex8 --res 5 --human` -> exit 1, `NICHT VERIFIZIERT`
    let out_hex = run_cli(
        &[
            "fem",
            "smooth.hcad",
            "--mesher",
            "hex8",
            "--res",
            "5",
            "--human",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(!out_hex.status.success());
    assert_concise_human_output(&stdout_str(&out_hex), "NICHT VERIFIZIERT", "fem hex8");

    // 6. Negative control: explicit `fem --mesher tet10` with missing Gmsh -> fail-closed exit 1 + helpful hint!
    let out_no_gmsh = run_cli_with_env(
        &[
            "fem",
            "smooth.hcad",
            "--mesher",
            "tet10",
            "--human",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
        &[
            ("GMSH_BIN", Some("/nonexistent/hainbuch_c19c8_missing_gmsh")),
            ("HAINBUCH_GMSH_BIN", None),
        ],
    );
    assert!(!out_no_gmsh.status.success());
    let txt_no_gmsh = stdout_str(&out_no_gmsh);
    assert_concise_human_output(&txt_no_gmsh, "GEHT NICHT (FAIL)", "fem tet10 no gmsh");
    assert!(
        txt_no_gmsh.contains("--mesher auto") && txt_no_gmsh.contains("--mesher native"),
        "missing Gmsh error must suggest --mesher auto / --mesher native:\n{txt_no_gmsh}"
    );

    // 7. Negative control: extreme overload `fem --mesher native --fy -5000000 --human` -> GEHT NICHT (FAIL) exit 1!
    let out_overload = run_cli(
        &[
            "fem",
            "smooth.hcad",
            "--mesher",
            "native",
            "--fy",
            "-5000000",
            "--human",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        !out_overload.status.success(),
        "overloaded native FEM must exit 1:\n{}",
        stdout_str(&out_overload)
    );
    assert_concise_human_output(
        &stdout_str(&out_overload),
        "GEHT NICHT (FAIL)",
        "fem native overload",
    );
}
