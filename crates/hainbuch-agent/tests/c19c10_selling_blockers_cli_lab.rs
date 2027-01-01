//! Cycle 19C10 (`v19.25.15-Kandidat`) Phase 1B — End-to-End Selling Blockers CLI Lab.
//!
//! Exercises the REAL compiled `hainbuch-cli` binary end-to-end across all Cycle 19C10 CLI
//! selling-blocker fixes (with zero weakening of any existing safety gate):
//! - Bug #1: Empty 0-feature `.hcad` & missing input file fail closed across `tolerance-scan`
//!   (all modes) and `optimize` (all actions) — NEVER fabricate `sample_flange`, `154.9 kN`,
//!   `Cpk 2.86`, or `144 -> 132 -> 77 -> 3 B-Rep-Finalisten` PASS.
//! - Bug #2: `tolerance-scan` missed runout targets (`haltewinkel_m8` 39.70 > 10.0 µm,
//!   `spannflansch_dn110` 9.57 > 5.0 µm, tight `monte_carlo_3d`) MUST exit `1`, emit
//!   `overall_verdict="FAIL"`, `passed=false`, `target_runout_met=false`, and print
//!   `GEHT NICHT (FAIL)` + `ZIEL VERFEHLT`, while achievable targets (`dn110` @ 25 µm) PASS
//!   and unannotated template defaults stay honestly `NICHT VERIFIZIERT`.
//! - Bug #3: `optimize` honest disk persistence (`persisted_to_disk`, `saved_to`, `saved_bytes`,
//!   `input_modified_in_place`, `content_changed_vs_input`), fail-closed exit `1` when `--out`
//!   is requested without commit (unconfirmed `apply-tolerances`, `workholding-multifidelity`
//!   without `--commit-best`, already-balanced `auto-balance` no-op), explicit in-memory warning
//!   when `--out` is omitted, and verified byte-change confirmation when written.
//! - Bug #4: `openfoam` `NOT_VERIFIED` fails closed with exit `1` by default (never exits `0`,
//!   never prints `Score=100/100`), explicit `--screening-only` opts into exit `0` while STILL
//!   printing `NICHT VERIFIZIERT` & `verified_cfd_score=null`, and converged spy solver PASS
//!   exits `0` with populated `verified_cfd_score`.
//! - Bug #5: `dfm` `FAIL` NEVER prints `GEHT (PASS)` — even with `--report-only --human`!
//! - Bug #6: `cam examples/haltewinkel_m8.hcad --out haltewinkel.nc` passes offline safety gates
//!   and writes valid verified NC G-code.
//! - Bug #8 (CLI): `assembly --human` explicitly prints `Kollisionen: N` (and colliding pair names),
//!   exits `1` (`GEHT NICHT (FAIL)`) when `collision_count > 0`, and with `--report-only` exits `0`
//!   while STILL printing `GEHT NICHT (FAIL)`!

use hainbuch_core::assembly::AssemblyDocument;
use hainbuch_core::{BasePlane, FeatureKind, MaterialKind, PartDocument, PlaneRef};
use hainbuch_sketch::Sketch2D;
use serde_json::Value;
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
            "hainbuch_c19c10_cli_lab_{tag}_{}_{}",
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
        std::fs::copy(&src, &dst)
            .unwrap_or_else(|e| panic!("copy example {example_name} failed: {e}"));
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

fn run_cli_with_env(args: &[&str], cwd: &Path, envs: &[(&str, &str)]) -> Output {
    let mut cmd = Command::new(cli_bin());
    cmd.args(args)
        .current_dir(cwd)
        .env_remove("HAINBUCH_CLI_FORMAT");
    for (k, v) in envs {
        cmd.env(k, v);
    }
    cmd.output().expect("spawn hainbuch-cli with env")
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

fn make_box_with_d5_through_bore() -> PartDocument {
    let mut doc = PartDocument::empty("C19C10_Box_D5_Bore");
    doc.material = MaterialKind::AlloySteel42CrMo4;
    let mut sk = Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 50.0, 40.0, false);
    let sk_id = doc.push_feature(
        "BaseSketch",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "BaseBoss",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );
    let mut sk_b = Sketch2D::new();
    sk_b.add_circle(0.0, 0.0, 2.5, false);
    let sk_b_id = doc.push_feature(
        "BoreSketch",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_b,
        },
    );
    doc.push_feature(
        "ThroughBore_D5",
        FeatureKind::ExtrudeCut {
            sketch_id: sk_b_id,
            depth_mm: 20.0,
            through_all: true,
            symmetric: false,
            reverse: false,
        },
    );
    doc
}

fn make_symmetric_balanced_cylinder() -> PartDocument {
    let mut doc = PartDocument::empty("C19C10_Balanced_Cylinder");
    doc.material = MaterialKind::AlloySteel42CrMo4;
    let mut sk = Sketch2D::new();
    sk.add_circle(0.0, 0.0, 40.0, false);
    let sk_id = doc.push_feature(
        "BaseCircle",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "CylinderBoss",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 30.0,
            symmetric: false,
            reverse: false,
        },
    );
    doc
}

fn make_solid_block(name: &str, w: f64, d: f64, h: f64) -> PartDocument {
    let mut doc = PartDocument::empty(name);
    doc.assign_material_explicit(MaterialKind::AlloySteel42CrMo4);
    let mut sk = Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, w, d, false);
    let sk_id = doc.push_feature(
        "Rect",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "Block",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: h,
            symmetric: false,
            reverse: false,
        },
    );
    doc
}

fn write_executable_script(path: &Path, content: &str) {
    std::fs::write(path, content).expect("write spy script");
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(path, std::fs::Permissions::from_mode(0o755))
            .expect("chmod +x spy script");
    }
}

fn create_spy_openfoam_suite(root: &Path) -> PathBuf {
    let bin_dir = root.join("spy_of_bin");
    std::fs::create_dir_all(&bin_dir).expect("create spy_of_bin");
    for tool in [
        "blockMesh",
        "surfaceFeatureExtract",
        "snappyHexMesh",
        "checkMesh",
    ] {
        write_executable_script(
            &bin_dir.join(tool),
            "#!/usr/bin/env bash\necho \"End\"\nexit 0\n",
        );
    }
    let solver = bin_dir.join("simpleFoam");
    write_executable_script(
        &solver,
        "#!/usr/bin/env bash\n\
         echo \"Time = 42\"\n\
         echo \"smoothSolver:  Solving for Ux, Initial residual = 2.0e-05, Final residual = 1.0e-06, No Iterations 2\"\n\
         echo \"smoothSolver:  Solving for Uy, Initial residual = 3.0e-05, Final residual = 1.0e-06, No Iterations 2\"\n\
         echo \"smoothSolver:  Solving for Uz, Initial residual = 1.5e-05, Final residual = 1.0e-06, No Iterations 2\"\n\
         echo \"GAMG:  Solving for p, Initial residual = 5.0e-05, Final residual = 2.0e-06, No Iterations 4\"\n\
         echo \"smoothSolver:  Solving for k, Initial residual = 4.0e-05, Final residual = 2.0e-06, No Iterations 2\"\n\
         echo \"smoothSolver:  Solving for omega, Initial residual = 6.0e-05, Final residual = 3.0e-06, No Iterations 2\"\n\
         echo \"time step continuity errors : sum local = 1.2e-07, global = -2.0e-09, cumulative = 3.4e-05\"\n\
         echo \"SIMPLE solution converged in 42 iterations\"\n\
         echo \"End\"\n\
         exit 0\n",
    );
    solver
}

#[test]
fn bug01_missing_file_and_empty_hcad_fail_closed_in_tolerance_scan_and_optimize() {
    let ws = TempWorkspace::new("bug01_empty_part");
    let ws_str = ws.path().to_string_lossy().to_string();

    // 1. `tolerance-scan` WITHOUT file MUST fail closed (never fabricate sample flange PASS!)
    let no_file_json = run_cli(
        &["tolerance-scan", "--json", "--workspace-root", &ws_str],
        ws.path(),
    );
    assert!(
        !no_file_json.status.success(),
        "tolerance-scan without file MUST exit non-zero:\n{}",
        stdout_str(&no_file_json)
    );
    let j_nf = parse_stdout_json(&no_file_json);
    assert_eq!(j_nf["ok"], false, "{j_nf}");

    let no_file_human = run_cli(
        &["tolerance-scan", "--human", "--workspace-root", &ws_str],
        ws.path(),
    );
    assert!(!no_file_human.status.success());
    let h_nf = stdout_str(&no_file_human);
    assert!(
        h_nf.starts_with("GEHT NICHT (FAIL)"),
        "tolerance-scan without file --human must print GEHT NICHT (FAIL):\n{h_nf}"
    );

    // 2. Empty 0-feature `.hcad` created via `new --template empty`
    let new_empty = run_cli(
        &[
            "new",
            "leer.hcad",
            "--template",
            "empty",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(new_empty.status.success(), "{}", stdout_str(&new_empty));

    // ALL tolerance-scan modes on empty `.hcad` MUST fail closed (exit 1, ok=false, geometry_valid=false)!
    for mode in [
        "scan",
        "monte_carlo_3d",
        "clamping_curve",
        "defeature_preview",
        "full",
    ] {
        let out = run_cli(
            &[
                "tolerance-scan",
                "leer.hcad",
                "--mode",
                mode,
                "--json",
                "--workspace-root",
                &ws_str,
            ],
            ws.path(),
        );
        assert!(
            !out.status.success(),
            "tolerance-scan --mode {mode} on empty .hcad MUST fail closed:\n{}",
            stdout_str(&out)
        );
        let j = parse_stdout_json(&out);
        assert_eq!(j["ok"], false, "mode={mode}: {j}");
        assert_eq!(
            j["details"]["geometry_valid"], false,
            "mode={mode} must flag geometry_valid=false: {j}"
        );
        let txt = stdout_str(&out);
        assert!(
            !txt.contains("154.9") && !txt.contains("2.86"),
            "mode={mode} must NEVER fabricate synthetic 154.9 kN / Cpk 2.86:\n{txt}"
        );
    }

    // 3. ALL optimize actions on empty `.hcad` MUST fail closed (exit 1, ok=false)!
    for action in [
        "workholding-multifidelity",
        "auto-balance",
        "add-kss",
        "apply-tolerances",
        "tune",
        "snapshot",
    ] {
        let out = run_cli(
            &[
                "optimize",
                "leer.hcad",
                action,
                "--json",
                "--workspace-root",
                &ws_str,
            ],
            ws.path(),
        );
        assert!(
            !out.status.success(),
            "optimize {action} on empty .hcad MUST fail closed:\n{}",
            stdout_str(&out)
        );
        let j = parse_stdout_json(&out);
        assert_eq!(j["ok"], false, "action={action}: {j}");
        assert_eq!(
            j["details"]["geometry_valid"], false,
            "action={action} must flag geometry_valid=false: {j}"
        );
    }
}

#[test]
fn bug02_tolerance_scan_missed_runout_target_fails_and_generous_target_passes() {
    let ws = TempWorkspace::new("bug02_runout_target");
    let ws_str = ws.path().to_string_lossy().to_string();
    ws.copy_example("haltewinkel_m8.hcad", "haltewinkel.hcad");
    ws.copy_example("spannflansch_dn110.hcad", "dn110.hcad");
    PartDocument::sample_hainbuch_flange()
        .save_to_file(&ws.path().join("unannotated.hcad"))
        .expect("save unannotated.hcad");

    // 1. haltewinkel_m8 @ 10 µm (P99 ~39.70 > 10.0) -> FAIL, exit 1, GEHT NICHT (FAIL) + ZIEL VERFEHLT
    let hw_json = run_cli(
        &[
            "tolerance-scan",
            "haltewinkel.hcad",
            "--target-runout",
            "10",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        !hw_json.status.success(),
        "haltewinkel_m8 P99 > 10 µm MUST exit 1:\n{}",
        stdout_str(&hw_json)
    );
    let j_hw = parse_stdout_json(&hw_json);
    assert_eq!(j_hw["ok"], false, "{j_hw}");
    assert_eq!(j_hw["overall_verdict"], "FAIL", "{j_hw}");
    assert_eq!(j_hw["passed"], false, "{j_hw}");
    assert_eq!(j_hw["target_runout_met"], false, "{j_hw}");
    assert!(j_hw["p99_runout_um"].as_f64().unwrap_or(0.0) > 10.0);

    let hw_human = run_cli(
        &[
            "tolerance-scan",
            "haltewinkel.hcad",
            "--target-runout",
            "10",
            "--human",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(!hw_human.status.success());
    let h_hw = stdout_str(&hw_human);
    assert!(
        h_hw.starts_with("GEHT NICHT (FAIL)"),
        "expected GEHT NICHT (FAIL):\n{h_hw}"
    );
    assert!(
        h_hw.contains("ZIEL VERFEHLT") && h_hw.contains("10.00"),
        "expected ZIEL VERFEHLT and target 10.00:\n{h_hw}"
    );

    // 2. spannflansch_dn110 @ 5 µm (P99 ~9.57 > 5.0) -> FAIL, exit 1, GEHT NICHT (FAIL)
    let dn_fail = run_cli(
        &[
            "tolerance-scan",
            "dn110.hcad",
            "--target-runout",
            "5",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        !dn_fail.status.success(),
        "dn110 P99 > 5 µm MUST exit 1:\n{}",
        stdout_str(&dn_fail)
    );
    let j_dnf = parse_stdout_json(&dn_fail);
    assert_eq!(j_dnf["ok"], false, "{j_dnf}");
    assert_eq!(j_dnf["overall_verdict"], "FAIL", "{j_dnf}");
    assert_eq!(j_dnf["target_runout_met"], false, "{j_dnf}");

    // 3. Positive control: spannflansch_dn110 @ 25 µm (P99 ~9.57 <= 25.0) -> PASS, exit 0, GEHT (PASS)
    let dn_pass = run_cli(
        &[
            "tolerance-scan",
            "dn110.hcad",
            "--target-runout",
            "25",
            "--human",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        dn_pass.status.success(),
        "dn110 @ 25 µm must exit 0:\n{}",
        stdout_str(&dn_pass)
    );
    let h_dnp = stdout_str(&dn_pass);
    assert!(
        h_dnp.starts_with("GEHT (PASS)"),
        "expected GEHT (PASS):\n{h_dnp}"
    );

    // 4. Exploratory template defaults (0 PMI) @ 25 µm -> honest NICHT VERIFIZIERT (never GEHT (PASS)!)
    let un_human = run_cli(
        &[
            "tolerance-scan",
            "unannotated.hcad",
            "--target-runout",
            "25",
            "--human",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    let h_un = stdout_str(&un_human);
    assert!(
        h_un.starts_with("NICHT VERIFIZIERT"),
        "exploratory template defaults MUST NOT print GEHT (PASS):\n{h_un}"
    );

    // 5. monte_carlo_3d tight target (2 µm) fails closed vs generous target (25 µm) passes
    let mc_fail = run_cli(
        &[
            "tolerance-scan",
            "dn110.hcad",
            "--mode",
            "monte_carlo_3d",
            "--target-runout",
            "2",
            "--samples",
            "512",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(!mc_fail.status.success());
    let j_mcf = parse_stdout_json(&mc_fail);
    assert_eq!(j_mcf["overall_verdict"], "FAIL", "{j_mcf}");
    assert_eq!(j_mcf["target_runout_met"], false, "{j_mcf}");

    let mc_pass = run_cli(
        &[
            "tolerance-scan",
            "dn110.hcad",
            "--mode",
            "monte_carlo_3d",
            "--target-runout",
            "25",
            "--samples",
            "512",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        mc_pass.status.success(),
        "monte_carlo_3d @ 25 µm must exit 0:\n{}",
        stdout_str(&mc_pass)
    );
    assert_eq!(parse_stdout_json(&mc_pass)["overall_verdict"], "PASS");
}

#[test]
fn bug03_optimize_honest_disk_persistence_and_fail_closed_unwritten_out() {
    let ws = TempWorkspace::new("bug03_opt_persist");
    let ws_str = ws.path().to_string_lossy().to_string();
    ws.copy_example("spannflansch_dn110.hcad", "dn110.hcad");
    make_symmetric_balanced_cylinder()
        .save_to_file(&ws.path().join("balanced.hcad"))
        .expect("save balanced.hcad");

    // 1. `apply-tolerances --out` WITHOUT `--confirm-spec` -> MUST fail closed (exit 1), file NOT created
    let unconf = run_cli(
        &[
            "optimize",
            "dn110.hcad",
            "apply-tolerances",
            "--out",
            "never_written_tol.hcad",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        !unconf.status.success(),
        "apply-tolerances --out without --confirm-spec MUST exit 1:\n{}",
        stdout_str(&unconf)
    );
    let j_un = parse_stdout_json(&unconf);
    assert_eq!(j_un["ok"], false, "{j_un}");
    assert_eq!(j_un["persisted_to_disk"], false, "{j_un}");
    assert!(j_un["saved_to"].is_null(), "{j_un}");
    assert!(!ws.path().join("never_written_tol.hcad").exists());

    // 2. `workholding-multifidelity --out` WITHOUT `--commit-best` -> MUST fail closed (exit 1)
    let wh_unconf = run_cli(
        &[
            "optimize",
            "dn110.hcad",
            "workholding-multifidelity",
            "--out",
            "never_written_wh.hcad",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        !wh_unconf.status.success(),
        "workholding-multifidelity --out without --commit-best MUST exit 1:\n{}",
        stdout_str(&wh_unconf)
    );
    let j_wh = parse_stdout_json(&wh_unconf);
    assert_eq!(j_wh["ok"], false, "{j_wh}");
    assert_eq!(j_wh["persisted_to_disk"], false, "{j_wh}");
    assert!(j_wh["saved_to"].is_null(), "{j_wh}");
    assert!(!ws.path().join("never_written_wh.hcad").exists());

    // 3. `auto-balance --out` on already-balanced cylinder -> MUST fail closed (exit 1), file NOT created,
    //    NEVER print GEHT (PASS) or "Gespeichert:"!
    let bal_noop = run_cli(
        &[
            "optimize",
            "balanced.hcad",
            "auto-balance",
            "--out",
            "never_written_bal.hcad",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        !bal_noop.status.success(),
        "auto-balance --out no-op on already-balanced part MUST exit 1:\n{}",
        stdout_str(&bal_noop)
    );
    let j_bn = parse_stdout_json(&bal_noop);
    assert_eq!(j_bn["ok"], false, "{j_bn}");
    assert_eq!(j_bn["already_balanced"], true, "{j_bn}");
    assert_eq!(j_bn["persisted_to_disk"], false, "{j_bn}");
    assert!(j_bn["saved_to"].is_null(), "{j_bn}");
    assert!(!ws.path().join("never_written_bal.hcad").exists());

    let bal_noop_h = run_cli(
        &[
            "optimize",
            "balanced.hcad",
            "auto-balance",
            "--out",
            "never_written_bal_h.hcad",
            "--human",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(!bal_noop_h.status.success());
    let h_bn = stdout_str(&bal_noop_h);
    assert!(
        h_bn.starts_with("GEHT NICHT (FAIL)") && !h_bn.contains("Gespeichert:"),
        "no-op --out must print GEHT NICHT (FAIL) and NEVER claim Gespeichert:\n{h_bn}"
    );

    // 4. Mutating `tune` WITHOUT `--out` -> explicitly warns NICHT auf Datentraeger gespeichert
    let tune_mem = run_cli(
        &[
            "optimize",
            "dn110.hcad",
            "tune",
            "--param",
            "Flansch_H=24",
            "--human",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(tune_mem.status.success(), "{}", stdout_str(&tune_mem));
    let h_tm = stdout_str(&tune_mem);
    assert!(
        h_tm.contains("NICHT auf Datentraeger gespeichert"),
        "mutating optimize without --out must warn clearly:\n{h_tm}"
    );

    // 5. Positive control: `tune` WITH `--out dn110_tuned.hcad` writes real modified file on disk!
    let tune_save = run_cli(
        &[
            "optimize",
            "dn110.hcad",
            "tune",
            "--param",
            "Flansch_H=24",
            "--out",
            "dn110_tuned.hcad",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        tune_save.status.success(),
        "committed tune --out must exit 0:\n{}",
        stdout_str(&tune_save)
    );
    let j_ts = parse_stdout_json(&tune_save);
    assert_eq!(j_ts["ok"], true, "{j_ts}");
    assert_eq!(j_ts["persisted_to_disk"], true, "{j_ts}");
    assert_eq!(j_ts["saved_to"], "dn110_tuned.hcad", "{j_ts}");
    assert!(j_ts["saved_bytes"].as_u64().unwrap_or(0) > 100, "{j_ts}");
    assert_eq!(j_ts["input_modified_in_place"], false, "{j_ts}");
    assert_eq!(j_ts["content_changed_vs_input"], true, "{j_ts}");
    assert!(ws.path().join("dn110_tuned.hcad").is_file());

    let tune_save_h = run_cli(
        &[
            "optimize",
            "dn110.hcad",
            "tune",
            "--param",
            "Flansch_H=24",
            "--out",
            "dn110_tuned_h.hcad",
            "--human",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(tune_save_h.status.success());
    let h_ts = stdout_str(&tune_save_h);
    assert!(
        h_ts.starts_with("GEHT (PASS)")
            && h_ts.contains("Gespeichert: dn110_tuned_h.hcad")
            && h_ts.contains("Datei geaendert"),
        "expected honest saved message:\n{h_ts}"
    );
}

#[test]
fn bug04_openfoam_not_verified_fails_closed_by_default_and_never_prints_score_100() {
    let ws = TempWorkspace::new("bug04_openfoam_verdict");
    let ws_str = ws.path().to_string_lossy().to_string();
    make_box_with_d5_through_bore()
        .save_to_file(&ws.path().join("box_bore.hcad"))
        .expect("save box_bore.hcad");

    // Discover bore face_id
    let disc = run_cli(
        &[
            "openfoam",
            "box_bore.hcad",
            "--fluid",
            "emulsion",
            "--pressure",
            "40",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(!disc.status.success());
    let j_disc = parse_stdout_json(&disc);
    let fid = j_disc["discovered_candidates"][0]["face_id"]
        .as_u64()
        .expect("bore face_id")
        .to_string();

    // 1. Default `openfoam` @ 40 bar (high 1D screening ~100/100, NOT_RUN / NOT_VERIFIED) ->
    //    MUST exit 1, ok=false, verified_cfd_score=null, NEVER print Score=100/100 or GEHT (PASS)!
    let def_json = run_cli(
        &[
            "openfoam",
            "box_bore.hcad",
            "--fluid",
            "emulsion",
            "--pressure",
            "40",
            "--confirm-passage-face",
            &fid,
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        !def_json.status.success(),
        "default openfoam NOT_VERIFIED MUST exit 1:\n{}",
        stdout_str(&def_json)
    );
    let j_def = parse_stdout_json(&def_json);
    assert_eq!(j_def["ok"], false, "{j_def}");
    assert_eq!(j_def["overall_verdict"], "NOT_VERIFIED", "{j_def}");
    assert_eq!(j_def["solver_outcome"], "NOT_RUN", "{j_def}");
    assert!(j_def["verified_cfd_score"].is_null(), "{j_def}");
    assert!(
        j_def["screening_index_0_100"].as_f64().unwrap_or(0.0) >= 95.0,
        "{j_def}"
    );

    let def_human = run_cli(
        &[
            "openfoam",
            "box_bore.hcad",
            "--fluid",
            "emulsion",
            "--pressure",
            "40",
            "--confirm-passage-face",
            &fid,
            "--human",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(!def_human.status.success());
    let h_def = stdout_str(&def_human);
    assert!(
        h_def.starts_with("NICHT VERIFIZIERT"),
        "expected NICHT VERIFIZIERT:\n{h_def}"
    );
    assert!(
        h_def.contains("3D-CFD-Score   : N/A (Solver nicht gelaufen)")
            && h_def.contains("1D-Screening-Index:"),
        "expected separated 3D-CFD-Score N/A and 1D-Screening-Index:\n{h_def}"
    );
    assert!(
        !h_def.contains("Score=100/100") && !h_def.contains("GEHT (PASS)"),
        "MUST NEVER print Score=100/100 or GEHT (PASS) on NOT_VERIFIED:\n{h_def}"
    );

    // 2. Explicit `--screening-only` -> exit 0, STILL NICHT VERIFIZIERT & verified_cfd_score=null!
    let scr_human = run_cli(
        &[
            "openfoam",
            "box_bore.hcad",
            "--fluid",
            "emulsion",
            "--pressure",
            "40",
            "--confirm-passage-face",
            &fid,
            "--screening-only",
            "--human",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        scr_human.status.success(),
        "--screening-only must exit 0:\n{}",
        stdout_str(&scr_human)
    );
    let h_scr = stdout_str(&scr_human);
    assert!(
        h_scr.starts_with("NICHT VERIFIZIERT")
            && !h_scr.contains("GEHT (PASS)")
            && !h_scr.contains("Score=100/100"),
        "--screening-only must STILL say NICHT VERIFIZIERT without Score=100/100:\n{h_scr}"
    );

    // 3. Positive control: converged spy 3D solver -> exit 0, PASS, populated verified_cfd_score!
    let spy_bin = create_spy_openfoam_suite(ws.path());
    let spy_bin_str = spy_bin.to_string_lossy().to_string();
    let pass_out = run_cli_with_env(
        &[
            "openfoam",
            "box_bore.hcad",
            "--fluid",
            "emulsion",
            "--pressure",
            "40",
            "--confirm-passage-face",
            &fid,
            "--export-dir",
            "spy_case",
            "--run-solver",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
        &[("HAINBUCH_OPENFOAM_BIN", &spy_bin_str)],
    );
    assert!(
        pass_out.status.success(),
        "converged spy 3D OpenFOAM solve must exit 0:\n{}",
        stdout_str(&pass_out)
    );
    let j_pass = parse_stdout_json(&pass_out);
    assert_eq!(j_pass["ok"], true, "{j_pass}");
    assert_eq!(j_pass["overall_verdict"], "PASS", "{j_pass}");
    assert!(
        j_pass["verified_cfd_score"].as_f64().unwrap_or(0.0) >= 95.0,
        "converged PASS solve must expose verified_cfd_score:\n{j_pass}"
    );
}

#[test]
fn bug05_dfm_fail_never_prints_geht_pass_even_with_report_only() {
    let ws = TempWorkspace::new("bug05_dfm_verdict");
    let ws_str = ws.path().to_string_lossy().to_string();
    ws.copy_example("spannflansch_dn110.hcad", "dn110.hcad");

    // 1. DFM FAIL WITH `--report-only --human` -> exit 0, MUST STILL print `GEHT NICHT (FAIL)`!
    let ro_fail = run_cli(
        &[
            "dfm",
            "dn110.hcad",
            "--min-wall",
            "50",
            "--report-only",
            "--human",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        ro_fail.status.success(),
        "dfm --report-only must exit 0:\n{}",
        stdout_str(&ro_fail)
    );
    let h_ro = stdout_str(&ro_fail);
    assert!(
        h_ro.starts_with("GEHT NICHT (FAIL)"),
        "DFM FAIL with --report-only MUST print GEHT NICHT (FAIL), NEVER GEHT (PASS):\n{h_ro}"
    );
    assert!(
        !h_ro.contains("GEHT (PASS)"),
        "DFM FAIL MUST NEVER contain GEHT (PASS):\n{h_ro}"
    );

    // 2. DFM FAIL WITHOUT `--report-only` -> exit 1 AND prints `GEHT NICHT (FAIL)`!
    let strict_fail = run_cli(
        &[
            "dfm",
            "dn110.hcad",
            "--min-wall",
            "50",
            "--human",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(!strict_fail.status.success());
    assert!(stdout_str(&strict_fail).starts_with("GEHT NICHT (FAIL)"));

    // 3. Positive control: DFM PASS -> exit 0 AND prints `GEHT (PASS)`!
    let pass_dfm = run_cli(
        &[
            "dfm",
            "dn110.hcad",
            "--min-wall",
            "1.5",
            "--human",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(pass_dfm.status.success(), "{}", stdout_str(&pass_dfm));
    assert!(stdout_str(&pass_dfm).starts_with("GEHT (PASS)"));
}

#[test]
fn bug06_cam_haltewinkel_and_bug08_assembly_collisions_cli() {
    let ws = TempWorkspace::new("bug06_bug08_cam_asm");
    let ws_str = ws.path().to_string_lossy().to_string();
    ws.copy_example("haltewinkel_m8.hcad", "haltewinkel.hcad");

    // 1. Bug #6 E2E CLI: `cam haltewinkel.hcad --out haltewinkel.nc` passes offline safety gate!
    let cam_out = run_cli(
        &[
            "cam",
            "haltewinkel.hcad",
            "--controller",
            "fanuc",
            "--out",
            "haltewinkel.nc",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        cam_out.status.success(),
        "haltewinkel_m8 CAM export must pass:\n{}",
        stdout_str(&cam_out)
    );
    let j_cam = parse_stdout_json(&cam_out);
    assert_eq!(j_cam["ok"], true, "{j_cam}");
    assert_eq!(j_cam["export_allowed"], true, "{j_cam}");
    assert!(ws.path().join("haltewinkel.nc").is_file());

    // 2. Bug #8 CLI: clean assembly prints `Kollisionen: 0` and exits 0 (`GEHT (PASS)`)
    let clean_asm = AssemblyDocument::sample_hainbuch_chuck_assembly();
    clean_asm
        .save_to_file(&ws.path().join("clean_chuck.hcasm"))
        .expect("save clean_chuck.hcasm");
    let asm_clean_h = run_cli(
        &[
            "assembly",
            "clean_chuck.hcasm",
            "--human",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        asm_clean_h.status.success(),
        "clean assembly must exit 0:\n{}",
        stdout_str(&asm_clean_h)
    );
    let h_clean = stdout_str(&asm_clean_h);
    assert!(
        h_clean.starts_with("GEHT (PASS)") && h_clean.contains("Kollisionen: 0"),
        "clean assembly --human must print GEHT (PASS) and Kollisionen: 0:\n{h_clean}"
    );

    // 3. Bug #8 CLI: colliding assembly -> exit 1 (`GEHT NICHT (FAIL)`), prints `Kollisionen: 1`
    //    and colliding pair names; `--report-only` exits 0 while STILL printing `GEHT NICHT (FAIL)`!
    let mut col_asm = AssemblyDocument::empty("Colliding_Test_Asm");
    col_asm.add_part_component(
        "Block_Alpha",
        "PN-ALPHA",
        make_solid_block("Block_Alpha", 40.0, 40.0, 40.0),
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0],
        true,
        [0.6, 0.6, 0.7],
    );
    col_asm.add_part_component(
        "Block_Beta",
        "PN-BETA",
        make_solid_block("Block_Beta", 40.0, 40.0, 40.0),
        [10.0, 0.0, 0.0],
        [0.0, 0.0, 0.0],
        true,
        [0.7, 0.5, 0.5],
    );
    col_asm
        .save_to_file(&ws.path().join("colliding.hcasm"))
        .expect("save colliding.hcasm");

    let asm_col_json = run_cli(
        &[
            "assembly",
            "colliding.hcasm",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        !asm_col_json.status.success(),
        "colliding assembly MUST fail closed (exit 1):\n{}",
        stdout_str(&asm_col_json)
    );
    let j_col = parse_stdout_json(&asm_col_json);
    assert_eq!(j_col["ok"], false, "{j_col}");
    assert_eq!(j_col["overall_verdict"], "FAIL", "{j_col}");
    assert_eq!(j_col["collision_count"], 1, "{j_col}");

    let asm_col_h = run_cli(
        &[
            "assembly",
            "colliding.hcasm",
            "--human",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(!asm_col_h.status.success());
    let h_col = stdout_str(&asm_col_h);
    assert!(
        h_col.starts_with("GEHT NICHT (FAIL)")
            && h_col.contains("Kollisionen: 1")
            && h_col.contains("Block_Alpha")
            && h_col.contains("Block_Beta"),
        "colliding assembly --human must print GEHT NICHT (FAIL), Kollisionen: 1, and pair names:\n{h_col}"
    );

    let asm_col_ro = run_cli(
        &[
            "assembly",
            "colliding.hcasm",
            "--report-only",
            "--human",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        asm_col_ro.status.success(),
        "assembly --report-only must exit 0:\n{}",
        stdout_str(&asm_col_ro)
    );
    let h_col_ro = stdout_str(&asm_col_ro);
    assert!(
        h_col_ro.starts_with("GEHT NICHT (FAIL)") && h_col_ro.contains("Kollisionen: 1"),
        "colliding assembly --report-only must STILL print GEHT NICHT (FAIL):\n{h_col_ro}"
    );
}
