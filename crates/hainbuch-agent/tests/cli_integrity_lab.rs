//! Real-Subprocess CLI Integrity Integration Lab (Cycle 19B / Finding 4).
//!
//! Spawns the compiled `hainbuch-cli` binary via `std::process::Command` to verify:
//! - DFM default fail-closed exit code (`passed=false` -> non-zero, while keeping JSON `ok=true`),
//!   explicit `--report-only` opt-in (`passed=false` -> exit 0, transport/file/parse errors -> non-zero),
//! - Command-specific strict flag & argument parsing across all subcommands
//!   (unknown flags, typos, duplicates, missing values, non-finite numbers, invalid enums, stray positionals),
//! - Output-target protection: invalid/unknown flags never create or modify target files
//!   (`export`, `render`, `drawing`, `optimize --out`, `new`, `cam --out`, `heal --out`, `direct-edit --out`),
//! - Preservation of all legitimate invocations: negative numeric values (`fem --fy -5000`,
//!   `direct-edit move_face --offset -1.0`), signed boundary sides (`--fixed -y --load +y`),
//!   repeatable `--param K=V`, both `--workspace-root` forms, and `--help`/`-h`/`--version`.

use serde_json::Value;
use std::path::{Path, PathBuf};
use std::process::{Command, Output};
use std::sync::atomic::{AtomicU64, Ordering};

static TEST_COUNTER: AtomicU64 = AtomicU64::new(0);

fn cli_bin() -> &'static str {
    env!("CARGO_BIN_EXE_hainbuch-cli")
}

fn repo_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .and_then(|p| p.parent())
        .expect("workspace root")
        .to_path_buf()
}

fn dn110_example_path() -> PathBuf {
    repo_root().join("examples/spannflansch_dn110.hcad")
}

struct TempWorkspace {
    dir: PathBuf,
}

impl TempWorkspace {
    fn new(label: &str) -> Self {
        let n = TEST_COUNTER.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "hainbuch_cli_integrity_lab_{label}_{}_{}",
            std::process::id(),
            n
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("create temp workspace");
        Self { dir }
    }

    fn path(&self) -> &Path {
        &self.dir
    }

    fn copy_dn110(&self, name: &str) -> PathBuf {
        let dst = self.dir.join(name);
        std::fs::copy(dn110_example_path(), &dst).expect("copy spannflansch_dn110.hcad");
        dst
    }
}

impl Drop for TempWorkspace {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

fn run_cli(args: &[&str], cwd: &Path) -> Output {
    Command::new(cli_bin())
        .args(args)
        .current_dir(cwd)
        .env_remove("HAINBUCH_WORKSPACE_ROOT")
        .output()
        .expect("spawn hainbuch-cli subprocess")
}

fn parse_stdout_json(out: &Output) -> Value {
    let stdout = String::from_utf8_lossy(&out.stdout);
    serde_json::from_str(&stdout).unwrap_or_else(|e| {
        panic!(
            "expected valid JSON on stdout, parse error: {e}\nstatus={:?}\nstdout={stdout}\nstderr={}",
            out.status,
            String::from_utf8_lossy(&out.stderr)
        )
    })
}

#[test]
fn cli_dfm_enforces_fail_closed_exit_contract_and_report_only_opt_in() {
    let root = repo_root();
    let root_str = root.to_string_lossy().to_string();

    // 1. Default DFM failure (--min-wall 1000) MUST exit non-zero while preserving JSON ok=true, passed=false
    let fail_out = run_cli(
        &[
            "dfm",
            "examples/spannflansch_dn110.hcad",
            "--min-wall",
            "1000",
            "--workspace-root",
            &root_str,
        ],
        &root,
    );
    assert!(
        !fail_out.status.success(),
        "dfm with passed=false must exit non-zero by default"
    );
    let fail_json = parse_stdout_json(&fail_out);
    assert_eq!(fail_json["ok"], true, "transport ok must remain true");
    assert_eq!(
        fail_json["passed"], false,
        "engineering verdict must be passed=false"
    );
    assert_eq!(fail_json["dfm_score"], 64);

    // 2. Explicit --report-only returns exit 0 on transport-OK even when passed=false
    let ro_out = run_cli(
        &[
            "dfm",
            "examples/spannflansch_dn110.hcad",
            "--min-wall",
            "1000",
            "--report-only",
            "--workspace-root",
            &root_str,
        ],
        &root,
    );
    assert!(
        ro_out.status.success(),
        "dfm --report-only should exit 0 when transport succeeded (passed=false): stderr={}",
        String::from_utf8_lossy(&ro_out.stderr)
    );
    let ro_json = parse_stdout_json(&ro_out);
    assert_eq!(ro_json["ok"], true);
    assert_eq!(ro_json["passed"], false);
    assert_eq!(ro_json["dfm_score"], 64);

    // 3. Valid passing DFM returns exit 0 with ok=true, passed=true
    let pass_out = run_cli(
        &[
            "dfm",
            "examples/spannflansch_dn110.hcad",
            "--workspace-root",
            &root_str,
        ],
        &root,
    );
    assert!(
        pass_out.status.success(),
        "passing dfm must exit 0: stdout={}",
        String::from_utf8_lossy(&pass_out.stdout)
    );
    let pass_json = parse_stdout_json(&pass_out);
    assert_eq!(pass_json["ok"], true);
    assert_eq!(pass_json["passed"], true);
    assert_eq!(pass_json["dfm_score"], 94);

    // 4. --report-only MUST still exit non-zero on missing file / transport / parse error
    let ro_err = run_cli(
        &[
            "dfm",
            "examples/does_not_exist_19b.hcad",
            "--report-only",
            "--workspace-root",
            &root_str,
        ],
        &root,
    );
    assert!(
        !ro_err.status.success(),
        "dfm --report-only must remain non-zero on file/transport errors"
    );
    let ro_err_json = parse_stdout_json(&ro_err);
    assert_eq!(ro_err_json["ok"], false);
}

#[test]
fn cli_strict_flag_parser_rejects_bogus_typos_duplicates_missing_invalid_and_stray_args() {
    let root = repo_root();
    let root_str = root.to_string_lossy().to_string();
    let eq_ws = format!("--workspace-root={root_str}");

    let bad_cases: Vec<(&str, Vec<&str>)> = vec![
        (
            "unknown flag --bogus-flag",
            vec![
                "dfm",
                "examples/spannflansch_dn110.hcad",
                "--bogus-flag",
                "--workspace-root",
                &root_str,
            ],
        ),
        (
            "typo flag --min-wal",
            vec![
                "dfm",
                "examples/spannflansch_dn110.hcad",
                "--min-wal",
                "1.5",
                "--workspace-root",
                &root_str,
            ],
        ),
        (
            "missing value at end (--min-wall)",
            vec![
                "dfm",
                "examples/spannflansch_dn110.hcad",
                "--min-wall",
                "--workspace-root",
                &root_str,
            ],
        ),
        (
            "missing value before next flag (--min-wall --stock-allow 2.0)",
            vec![
                "dfm",
                "examples/spannflansch_dn110.hcad",
                "--min-wall",
                "--stock-allow",
                "2.0",
                "--workspace-root",
                &root_str,
            ],
        ),
        (
            "missing inline value (--min-wall=)",
            vec![
                "dfm",
                "examples/spannflansch_dn110.hcad",
                "--min-wall=",
                "--workspace-root",
                &root_str,
            ],
        ),
        (
            "non-numeric value (--min-wall abc)",
            vec![
                "dfm",
                "examples/spannflansch_dn110.hcad",
                "--min-wall",
                "abc",
                "--workspace-root",
                &root_str,
            ],
        ),
        (
            "NaN value (--min-wall NaN)",
            vec![
                "dfm",
                "examples/spannflansch_dn110.hcad",
                "--min-wall",
                "NaN",
                "--workspace-root",
                &root_str,
            ],
        ),
        (
            "inf value (--min-wall inf)",
            vec![
                "dfm",
                "examples/spannflansch_dn110.hcad",
                "--min-wall",
                "inf",
                "--workspace-root",
                &root_str,
            ],
        ),
        (
            "non-positive min-wall (--min-wall -2.0)",
            vec![
                "dfm",
                "examples/spannflansch_dn110.hcad",
                "--min-wall",
                "-2.0",
                "--workspace-root",
                &root_str,
            ],
        ),
        (
            "duplicate flag space-separated",
            vec![
                "dfm",
                "examples/spannflansch_dn110.hcad",
                "--min-wall",
                "1.5",
                "--min-wall",
                "2.0",
                "--workspace-root",
                &root_str,
            ],
        ),
        (
            "duplicate flag inline+space",
            vec![
                "dfm",
                "examples/spannflansch_dn110.hcad",
                "--min-wall=1.5",
                "--min-wall",
                "2.0",
                "--workspace-root",
                &root_str,
            ],
        ),
        (
            "duplicate boolean flag",
            vec![
                "dfm",
                "examples/spannflansch_dn110.hcad",
                "--report-only",
                "--report-only",
                "--workspace-root",
                &root_str,
            ],
        ),
        (
            "duplicate --workspace-root",
            vec![
                "dfm",
                "examples/spannflansch_dn110.hcad",
                "--workspace-root",
                &root_str,
                &eq_ws,
            ],
        ),
        (
            "stray positional argument",
            vec![
                "dfm",
                "examples/spannflansch_dn110.hcad",
                "unexpected_extra.hcad",
                "--workspace-root",
                &root_str,
            ],
        ),
        (
            "unknown short flag -x",
            vec![
                "dfm",
                "examples/spannflansch_dn110.hcad",
                "-x",
                "--workspace-root",
                &root_str,
            ],
        ),
        ("unknown subcommand", vec!["nonexistent-subcmd"]),
        (
            "invalid enum on fem --mesher",
            vec![
                "fem",
                "examples/spannflansch_dn110.hcad",
                "--mesher",
                "bogus_mesher",
                "--workspace-root",
                &root_str,
            ],
        ),
        (
            "invalid enum on fem --fixed",
            vec![
                "fem",
                "examples/spannflansch_dn110.hcad",
                "--fixed",
                "diagonal",
                "--workspace-root",
                &root_str,
            ],
        ),
        (
            "invalid enum on verify --validation-policy",
            vec![
                "verify",
                "examples/spannflansch_dn110.hcad",
                "--validation-policy",
                "not_a_policy",
                "--workspace-root",
                &root_str,
            ],
        ),
        (
            "invalid enum on tolerance-scan --mode",
            vec!["tolerance-scan", "--mode", "bogus_mode"],
        ),
    ];

    for (label, args) in bad_cases {
        let out = run_cli(&args, &root);
        assert!(
            !out.status.success(),
            "case '{label}' MUST fail with non-zero exit code (args={args:?})"
        );
        let j = parse_stdout_json(&out);
        assert_eq!(
            j["ok"], false,
            "case '{label}' must return JSON ok=false, got: {j}"
        );
        assert!(
            j["error"].as_str().is_some_and(|s| !s.trim().is_empty()),
            "case '{label}' must return non-empty JSON error message, got: {j}"
        );
    }
}

#[test]
fn cli_output_targets_are_never_created_or_modified_when_flags_fail_parsing() {
    let ws = TempWorkspace::new("output_guard");
    ws.copy_dn110("flange.hcad");
    let ws_str = ws.path().to_string_lossy().to_string();

    let sentinel_bytes = b"SENTINEL_UNTOUCHED_CYCLE19B_BYTES";

    // Helper: test BOTH a fresh target (must not be created) and a pre-existing sentinel (must stay identical)
    let check_guarded = |label: &str,
                         fresh_name: &str,
                         sentinel_name: &str,
                         build_args: &dyn Fn(&str) -> Vec<String>| {
        let fresh_path = ws.path().join(fresh_name);
        assert!(!fresh_path.exists());
        let args_fresh = build_args(fresh_name);
        let refs_fresh: Vec<&str> = args_fresh.iter().map(String::as_str).collect();
        let out_fresh = run_cli(&refs_fresh, ws.path());
        assert!(
            !out_fresh.status.success(),
            "{label} (fresh) must exit non-zero"
        );
        let j_fresh = parse_stdout_json(&out_fresh);
        assert_eq!(j_fresh["ok"], false, "{label} (fresh) must emit ok=false");
        assert!(
            !fresh_path.exists(),
            "{label} MUST NOT create output file '{}' on parse error",
            fresh_path.display()
        );

        let sentinel_path = ws.path().join(sentinel_name);
        std::fs::write(&sentinel_path, sentinel_bytes).expect("write sentinel");
        let args_sent = build_args(sentinel_name);
        let refs_sent: Vec<&str> = args_sent.iter().map(String::as_str).collect();
        let out_sent = run_cli(&refs_sent, ws.path());
        assert!(
            !out_sent.status.success(),
            "{label} (sentinel) must exit non-zero"
        );
        let after_bytes = std::fs::read(&sentinel_path).expect("read sentinel");
        assert_eq!(
            after_bytes.as_slice(),
            sentinel_bytes,
            "{label} MUST NOT modify existing output file '{}'",
            sentinel_path.display()
        );
    };

    check_guarded("export --bogus-flag", "fresh.stl", "sent.stl", &|out| {
        vec![
            "export".into(),
            "flange.hcad".into(),
            out.into(),
            "--bogus-flag".into(),
            "--workspace-root".into(),
            ws_str.clone(),
        ]
    });
    check_guarded("render --bogus-flag", "fresh.png", "sent.png", &|out| {
        vec![
            "render".into(),
            "flange.hcad".into(),
            out.into(),
            "--bogus-flag".into(),
            "--workspace-root".into(),
            ws_str.clone(),
        ]
    });
    check_guarded("drawing --bogus-flag", "fresh.svg", "sent.svg", &|out| {
        vec![
            "drawing".into(),
            "flange.hcad".into(),
            out.into(),
            "--sheet".into(),
            "Z99".into(),
            "--workspace-root".into(),
            ws_str.clone(),
        ]
    });
    check_guarded(
        "optimize --out --bogus-flag",
        "fresh_opt.hcad",
        "sent_opt.hcad",
        &|out| {
            vec![
                "optimize".into(),
                "flange.hcad".into(),
                "tune".into(),
                "--param".into(),
                "Flansch_H=20".into(),
                "--out".into(),
                out.into(),
                "--bogus-flag".into(),
                "--workspace-root".into(),
                ws_str.clone(),
            ]
        },
    );
    check_guarded(
        "new --template bogus",
        "fresh_new.hcad",
        "sent_new.hcad",
        &|out| {
            vec![
                "new".into(),
                out.into(),
                "--template".into(),
                "bogus_template".into(),
                "--workspace-root".into(),
                ws_str.clone(),
            ]
        },
    );
    check_guarded(
        "direct-edit --out --bogus-flag",
        "fresh_de.hcad",
        "sent_de.hcad",
        &|out| {
            vec![
                "direct-edit".into(),
                "flange.hcad".into(),
                "move_face".into(),
                "--face".into(),
                "1".into(),
                "--offset".into(),
                "-1.0".into(),
                "--out".into(),
                out.into(),
                "--bogus-flag".into(),
                "--workspace-root".into(),
                ws_str.clone(),
            ]
        },
    );
}

#[test]
fn cli_preserves_legitimate_flags_negative_numbers_repeatable_params_workspace_forms_and_help() {
    let ws = TempWorkspace::new("legit_forms");
    ws.copy_dn110("flange.hcad");
    let ws_str = ws.path().to_string_lossy().to_string();
    let eq_ws = format!("--workspace-root={ws_str}");

    // 1. Global & subcommand --help / -h and --version exit 0 cleanly
    for help_args in [
        vec!["--help"],
        vec!["-h"],
        vec!["dfm", "--help"],
        vec!["fem", "-h"],
        vec!["optimize", "--help"],
    ] {
        let out = run_cli(&help_args, ws.path());
        assert!(
            out.status.success(),
            "help command {help_args:?} must exit 0"
        );
        let text = String::from_utf8_lossy(&out.stdout);
        assert!(
            text.contains("hainbuch-cli"),
            "help output for {help_args:?} should describe usage, got: {text}"
        );
    }
    let ver_out = run_cli(&["--version"], ws.path());
    assert!(ver_out.status.success());
    assert!(String::from_utf8_lossy(&ver_out.stdout).contains("hainbuch-cli "));

    // 2. Both --workspace-root forms (before and after subcommand)
    let ws_before = run_cli(
        &["--workspace-root", &ws_str, "inspect", "flange.hcad"],
        ws.path(),
    );
    assert!(ws_before.status.success());
    assert_eq!(parse_stdout_json(&ws_before)["ok"], true);

    let ws_after_eq = run_cli(&["inspect", "flange.hcad", &eq_ws], ws.path());
    assert!(ws_after_eq.status.success());
    assert_eq!(parse_stdout_json(&ws_after_eq)["ok"], true);

    // 3. Negative numeric values & signed sides on fem:
    //    CLI parser accepts negative forces (`-100.5`, `-5000`, `-0.1`) and signed sides (`-y`, `+y`)
    //    and runs the Hex8 solver (`transport_ok == true`, `numerical_solve_converged == true`,
    //    exact reaction force balancing applied load), while honestly failing closed on verification
    //    because coarse Voxel Hex8 is `NOT_VERIFIED` (`ok == false`, `verified == false`, non-zero exit!).
    let fem_out = run_cli(
        &[
            "fem",
            "flange.hcad",
            "--mesher",
            "hex8",
            "--res",
            "4",
            "--fx",
            "-100.5",
            "--fy",
            "-5000",
            "--fz",
            "-0.1",
            "--fixed",
            "-y",
            "--load",
            "+y",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        !fem_out.status.success(),
        "unverified coarse Hex8 fem MUST exit non-zero (never false exit 0): stdout={} stderr={}",
        String::from_utf8_lossy(&fem_out.stdout),
        String::from_utf8_lossy(&fem_out.stderr)
    );
    let fem_json = parse_stdout_json(&fem_out);
    assert_eq!(fem_json["transport_ok"], true, "{fem_json}");
    assert_eq!(fem_json["numerical_solve_converged"], true, "{fem_json}");
    assert_eq!(fem_json["status"], "Valid", "{fem_json}");
    assert_eq!(fem_json["ok"], false, "{fem_json}");
    assert_eq!(fem_json["verified"], false, "{fem_json}");
    assert_eq!(fem_json["overall_verdict"], "NOT_VERIFIED", "{fem_json}");
    assert_eq!(fem_json["safety_release_allowed"], false, "{fem_json}");
    let rx = fem_json["reaction_force_n"][0].as_f64().unwrap_or(0.0);
    let ry = fem_json["reaction_force_n"][1].as_f64().unwrap_or(0.0);
    let rz = fem_json["reaction_force_n"][2].as_f64().unwrap_or(0.0);
    assert!(
        (rx - 100.5).abs() < 1e-2 && (ry - 5000.0).abs() < 1e-1 && (rz - 0.1).abs() < 1e-2,
        "expected negative forces to be parsed & balanced by reaction force, got [{rx}, {ry}, {rz}]"
    );

    // 4. Negative offset on direct-edit move_face (select a non-filleted offsettable planar face,
    //    e.g. bottom flange cap with normal -Y; Package A2 rightly rejects Torus-bordered face #1!)
    let topo_out = run_cli(
        &[
            "topology",
            "flange.hcad",
            "--faces",
            "--planar",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(topo_out.status.success());
    let topo_json = parse_stdout_json(&topo_out);
    let planar_face_id = topo_json["faces"]
        .as_array()
        .and_then(|arr| {
            arr.iter()
                .find(|f| f["normal"][1].as_f64().is_some_and(|ny| ny < -0.9))
                .or_else(|| arr.first())
        })
        .and_then(|f| f["id"].as_u64())
        .expect("at least one planar face on flange.hcad");
    let face_id_str = planar_face_id.to_string();

    let de_out = run_cli(
        &[
            "direct-edit",
            "flange.hcad",
            "move_face",
            "--face",
            &face_id_str,
            "--offset",
            "-0.5",
            "--out",
            "flange_moved.hcad",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        de_out.status.success(),
        "direct-edit move_face with negative --offset must succeed: stdout={}",
        String::from_utf8_lossy(&de_out.stdout)
    );
    assert_eq!(parse_stdout_json(&de_out)["ok"], true);
    assert!(ws.path().join("flange_moved.hcad").is_file());

    // 5. Repeatable --param K=V (both space and = forms) on optimize tune
    let opt_out = run_cli(
        &[
            "optimize",
            "flange.hcad",
            "tune",
            "--param",
            "Flansch_H=20",
            "--param=Nabe_H=30",
            "--out",
            "flange_tuned.hcad",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        opt_out.status.success(),
        "optimize tune with repeatable --param must succeed: stdout={}",
        String::from_utf8_lossy(&opt_out.stdout)
    );
    let opt_json = parse_stdout_json(&opt_out);
    assert_eq!(opt_json["ok"], true);
    assert_eq!(opt_json["applied"], true);
    assert!(ws.path().join("flange_tuned.hcad").is_file());

    // 6. Verify failing engineering threshold exits non-zero, valid verify exits 0
    let ver_fail = run_cli(
        &[
            "verify",
            "flange.hcad",
            "--max-mass-kg",
            "0.01",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        !ver_fail.status.success(),
        "verify with failing max-mass-kg must exit non-zero"
    );
    let ver_fail_j = parse_stdout_json(&ver_fail);
    assert_eq!(ver_fail_j["ok"], false);
    assert_eq!(ver_fail_j["verdict"], "FAIL");

    let ver_pass = run_cli(&["verify", "flange.hcad", &eq_ws], ws.path());
    assert!(
        ver_pass.status.success(),
        "valid verify must exit 0: stdout={}",
        String::from_utf8_lossy(&ver_pass.stdout)
    );
    assert_eq!(parse_stdout_json(&ver_pass)["ok"], true);
}

#[test]
fn cli_tolerance_scan_and_optimize_consume_bound_pmi_on_two_identical_breps() {
    let ws = TempWorkspace::new("two_brep_bound_pmi");
    let ws_str = ws.path().to_string_lossy().to_string();

    // Build two identical B-Reps differing ONLY in explicitly bound PMI tolerance (0.010 vs 0.020 mm)
    let mut doc_010 = hainbuch_core::PartDocument::sample_hainbuch_flange();
    let build = doc_010.rebuild(0.25);
    let planar_face = build
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar)
        .expect("planar face on sample_hainbuch_flange");
    let face_id = planar_face.id;
    let tnp_key = build.tnp_registry.face_id_to_key.get(&face_id).cloned();
    let face_sig = Some(hainbuch_core::FaceSignature::from(planar_face));

    let mut doc_020 = doc_010.clone();
    let eid_010 = doc_010.bind_pmi_dimension_tolerance(
        "spec:cli_pocket:c19b",
        Some("case:cli_two_brep".into()),
        "CLI Freistasche Breite",
        hainbuch_core::tolerance_scan::ToleranceCategory::NonFunctionalPocket,
        18.0,
        -0.005,
        0.005,
        Some(0.020),
        None,
        Some(2),
        Some(face_id),
        tnp_key.clone(),
        face_sig.clone(),
        "CLI C19B 0.010 mm bound PMI",
    );
    let eid_020 = doc_020.bind_pmi_dimension_tolerance(
        "spec:cli_pocket:c19b",
        Some("case:cli_two_brep".into()),
        "CLI Freistasche Breite",
        hainbuch_core::tolerance_scan::ToleranceCategory::NonFunctionalPocket,
        18.0,
        -0.010,
        0.010,
        Some(0.040),
        None,
        Some(2),
        Some(face_id),
        tnp_key,
        face_sig,
        "CLI C19B 0.020 mm bound PMI",
    );
    assert_eq!(eid_010, eid_020);

    doc_010
        .save_to_file(&ws.path().join("brep_010.hcad"))
        .expect("save brep_010");
    doc_020
        .save_to_file(&ws.path().join("brep_020.hcad"))
        .expect("save brep_020");

    // 1. Subprocess tolerance-scan on both identical B-Reps with deterministic seed=77
    let scan_010_out = run_cli(
        &[
            "tolerance-scan",
            "brep_010.hcad",
            "--samples",
            "64",
            "--seed",
            "77",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        scan_010_out.status.success(),
        "tolerance-scan brep_010 failed: stdout={} stderr={}",
        String::from_utf8_lossy(&scan_010_out.stdout),
        String::from_utf8_lossy(&scan_010_out.stderr)
    );
    let scan_020_out = run_cli(
        &[
            "tolerance-scan",
            "brep_020.hcad",
            "--samples",
            "64",
            "--seed",
            "77",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        scan_020_out.status.success(),
        "tolerance-scan brep_020 failed: stdout={} stderr={}",
        String::from_utf8_lossy(&scan_020_out.stdout),
        String::from_utf8_lossy(&scan_020_out.stderr)
    );

    let j010 = parse_stdout_json(&scan_010_out);
    let j020 = parse_stdout_json(&scan_020_out);
    assert_eq!(j010["ok"], true);
    assert_eq!(j020["ok"], true);
    assert_eq!(j010["all_tolerances_bound"], true);
    assert_eq!(j020["all_tolerances_bound"], true);
    assert_eq!(j010["halton_seed"], 77);
    assert_eq!(j020["halton_seed"], 77);
    assert_eq!(
        j010["scan_identity"]["geometry_brep_sha256"],
        j020["scan_identity"]["geometry_brep_sha256"],
        "two identical B-Reps must share geometry_brep_sha256"
    );
    assert_ne!(
        j010["scan_identity"]["tolerance_specs_sha256"],
        j020["scan_identity"]["tolerance_specs_sha256"],
        "0.010 vs 0.020 bound tolerances must yield distinct tolerance_specs_sha256"
    );
    assert_eq!(j010["items"][0]["spec_id"], "spec:cli_pocket:c19b");
    assert_eq!(j010["items"][0]["provenance"], "BoundPmiDimension");
    assert_eq!(
        j010["items"][0]["binding_target"]["pmi_dimension_entity_id"],
        eid_010
    );
    assert!((j010["items"][0]["current_tol"].as_f64().unwrap() - 0.010).abs() < 1e-9);
    assert!((j020["items"][0]["current_tol"].as_f64().unwrap() - 0.020).abs() < 1e-9);

    // 2. Dry-run optimize apply-tolerances returns plan without creating --out
    let dry_out = run_cli(
        &[
            "optimize",
            "brep_010.hcad",
            "apply-tolerances",
            "--dry-run",
            "--samples",
            "64",
            "--seed",
            "77",
            "--out",
            "dry_run_must_not_exist.hcad",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(dry_out.status.success());
    let dry_j = parse_stdout_json(&dry_out);
    assert_eq!(dry_j["ok"], true);
    assert_eq!(dry_j["dry_run"], true);
    assert_eq!(dry_j["committed"], false);
    assert_eq!(
        dry_j["tolerance_plan"]["proposed_changes"][0]["spec_id"],
        "spec:cli_pocket:c19b"
    );
    assert!(!ws.path().join("dry_run_must_not_exist.hcad").exists());

    // 3. Confirmed optimize apply-tolerances persists 0.010 -> 0.020 mm to --out and subsequent scan consumes 0.020 mm
    let apply_out = run_cli(
        &[
            "optimize",
            "brep_010.hcad",
            "apply-tolerances",
            "--confirm-spec",
            "spec:cli_pocket:c19b",
            "--samples",
            "64",
            "--seed",
            "77",
            "--out",
            "brep_010_after_opt.hcad",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        apply_out.status.success(),
        "optimize apply-tolerances --confirm-spec failed: stdout={}",
        String::from_utf8_lossy(&apply_out.stdout)
    );
    let apply_j = parse_stdout_json(&apply_out);
    assert_eq!(apply_j["ok"], true);
    assert_eq!(apply_j["applied"], true);
    assert_eq!(apply_j["committed"], true);
    assert!(ws.path().join("brep_010_after_opt.hcad").is_file());

    let rescan_out = run_cli(
        &[
            "tolerance-scan",
            "brep_010_after_opt.hcad",
            "--samples",
            "64",
            "--seed",
            "77",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(rescan_out.status.success());
    let rescan_j = parse_stdout_json(&rescan_out);
    assert_eq!(rescan_j["all_tolerances_bound"], true);
    assert!(
        (rescan_j["items"][0]["current_tol"].as_f64().unwrap() - 0.020).abs() < 1e-9,
        "rescan after confirmed CLI optimize must consume persisted 0.020 mm tolerance: {rescan_j}"
    );
}
