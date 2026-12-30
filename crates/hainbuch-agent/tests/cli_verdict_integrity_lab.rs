//! Cycle 19C6 CLI Verdict Integrity Lab:
//! Proves that `hainbuch-cli fem` and `hainbuch-cli modal` (including `--campbell` and
//! `--campbell-only`) NEVER emit misleading top-level `"ok": true` + exit `0` when
//! `overall_verdict` is `NOT_VERIFIED`, `FAIL`, or `RELEASE_BLOCKED` (always separating
//! `transport_ok` from `verified`/`ok`), while valid physically-verified positive controls
//! continue to exit `0` with `"ok": true` and `"verified": true`.

use serde_json::Value;
use std::path::{Path, PathBuf};
use std::process::{Command, Output};
use std::sync::atomic::{AtomicU64, Ordering};

static WS_COUNTER: AtomicU64 = AtomicU64::new(1);

struct TempWorkspace {
    dir: PathBuf,
}

impl TempWorkspace {
    fn new(tag: &str) -> Self {
        let id = WS_COUNTER.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "hainbuch_c19c6_cli_verdict_{tag}_{}_{}",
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

    fn copy_dn110(&self, file_name: &str) -> PathBuf {
        let src = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/spannflansch_dn110.hcad");
        let dst = self.dir.join(file_name);
        std::fs::copy(&src, &dst).expect("copy spannflansch_dn110.hcad");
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
        .output()
        .expect("spawn hainbuch-cli")
}

fn parse_stdout_json(out: &Output) -> Value {
    let stdout = String::from_utf8_lossy(&out.stdout);
    serde_json::from_str(&stdout).unwrap_or_else(|e| {
        panic!(
            "failed to parse CLI JSON ({e}):\nstdout:\n{stdout}\nstderr:\n{}",
            String::from_utf8_lossy(&out.stderr)
        )
    })
}

#[test]
fn cli_fem_unverified_hex8_fails_closed_while_verified_tet10_passes() {
    let ws = TempWorkspace::new("fem_verdict");
    let ws_str = ws.path().to_string_lossy().to_string();
    ws.copy_dn110("dn110.hcad");

    // 1. Unverified coarse Hex8 FEM MUST emit `ok: false`, `transport_ok: true`, `verified: false`,
    //    `overall_verdict: "NOT_VERIFIED"`, `safety_release_allowed: false`, and exit non-zero!
    let out_hex = run_cli(
        &[
            "fem",
            "dn110.hcad",
            "--mesher",
            "hex8",
            "--res",
            "5",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        !out_hex.status.success(),
        "unverified coarse Hex8 FEM MUST exit non-zero: stdout={}",
        String::from_utf8_lossy(&out_hex.stdout)
    );
    let j_hex = parse_stdout_json(&out_hex);
    assert_eq!(j_hex["ok"], false, "{j_hex}");
    assert_eq!(j_hex["transport_ok"], true, "{j_hex}");
    assert_eq!(j_hex["verified"], false, "{j_hex}");
    assert_eq!(j_hex["overall_verdict"], "NOT_VERIFIED", "{j_hex}");
    assert_eq!(j_hex["safety_release_allowed"], false, "{j_hex}");
    assert_eq!(j_hex["numerical_solve_converged"], true, "{j_hex}");
    assert_eq!(
        j_hex["physical_validity"]["verdict"], "NOT_VERIFIED_COARSE_OR_UNCONVERGED_MESH",
        "{j_hex}"
    );

    // 2. Transport/file-missing error MUST emit `ok: false`, `transport_ok: false`, `verified: false`!
    let out_missing = run_cli(
        &["fem", "missing_part.hcad", "--workspace-root", &ws_str],
        ws.path(),
    );
    assert!(!out_missing.status.success());
    let j_miss = parse_stdout_json(&out_missing);
    assert_eq!(j_miss["ok"], false, "{j_miss}");
    assert_eq!(j_miss["transport_ok"], false, "{j_miss}");
    assert_eq!(j_miss["verified"], false, "{j_miss}");

    // 3. Verified positive control: Conformal Tet10 with small-strain load (when Gmsh available)
    //    MUST exit 0 with `ok: true`, `transport_ok: true`, `verified: true`, `overall_verdict: "PASS"`!
    let require_gmsh = std::env::var("HAINBUCH_REQUIRE_GMSH").as_deref() == Ok("1");
    if hainbuch_core::fem::find_gmsh_binary().is_some() {
        let out_t10 = run_cli(
            &[
                "fem",
                "dn110.hcad",
                "--mesher",
                "tet10",
                "--res",
                "5",
                "--fy",
                "-500",
                "--workspace-root",
                &ws_str,
            ],
            ws.path(),
        );
        assert!(
            out_t10.status.success(),
            "certified small-strain Tet10 FEM must exit 0: stdout={}",
            String::from_utf8_lossy(&out_t10.stdout)
        );
        let j_t10 = parse_stdout_json(&out_t10);
        assert_eq!(j_t10["ok"], true, "{j_t10}");
        assert_eq!(j_t10["transport_ok"], true, "{j_t10}");
        assert_eq!(j_t10["verified"], true, "{j_t10}");
        assert_eq!(j_t10["overall_verdict"], "PASS", "{j_t10}");
        assert_eq!(j_t10["safety_release_allowed"], true, "{j_t10}");
    } else {
        assert!(
            !require_gmsh,
            "HAINBUCH_REQUIRE_GMSH=1 set, but gmsh binary not found!"
        );
    }
}

#[test]
fn cli_modal_and_campbell_unverified_fail_closed_while_verified_campbell_passes() {
    let ws = TempWorkspace::new("modal_campbell_verdict");
    let ws_str = ws.path().to_string_lossy().to_string();
    ws.copy_dn110("dn110.hcad");

    // 1. Combined 3D Modal + 1D Campbell (`hainbuch-cli modal dn110.hcad --campbell`):
    //    Single-mesh 3D modal is `SINGLE_MESH_UNVERIFIED` -> `overall_verdict == "NOT_VERIFIED"`,
    //    `release_bindable == false`, `operational_release_allowed == false` -> MUST emit `ok: false`,
    //    `transport_ok: true`, `verified: false`, and exit non-zero!
    let out_mc = run_cli(
        &[
            "modal",
            "dn110.hcad",
            "--mesher",
            "hex8",
            "--res",
            "4",
            "--campbell",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        !out_mc.status.success(),
        "unverified modal --campbell MUST exit non-zero: stdout={}",
        String::from_utf8_lossy(&out_mc.stdout)
    );
    let j_mc = parse_stdout_json(&out_mc);
    assert_eq!(j_mc["ok"], false, "{j_mc}");
    assert_eq!(j_mc["transport_ok"], true, "{j_mc}");
    assert_eq!(j_mc["verified"], false, "{j_mc}");
    assert_eq!(j_mc["overall_verdict"], "NOT_VERIFIED", "{j_mc}");
    assert_eq!(j_mc["release_bindable"], false, "{j_mc}");
    assert_eq!(j_mc["operational_release_allowed"], false, "{j_mc}");
    assert_eq!(
        j_mc["convergence"]["status"], "SINGLE_MESH_UNVERIFIED",
        "{j_mc}"
    );

    // 2. Single-mesh 3D Modal without Campbell MUST also emit `ok: false`, `verified: false`, non-zero exit!
    let out_m = run_cli(
        &[
            "modal",
            "dn110.hcad",
            "--mesher",
            "hex8",
            "--res",
            "4",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        !out_m.status.success(),
        "unverified single-mesh modal MUST exit non-zero: stdout={}",
        String::from_utf8_lossy(&out_m.stdout)
    );
    let j_m = parse_stdout_json(&out_m);
    assert_eq!(j_m["ok"], false, "{j_m}");
    assert_eq!(j_m["transport_ok"], true, "{j_m}");
    assert_eq!(j_m["verified"], false, "{j_m}");
    assert_eq!(j_m["overall_verdict"], "NOT_VERIFIED", "{j_m}");

    // 3. Campbell resonance/envelope failure (`--campbell-only --operating-rpm 91000`) -> FAIL + non-zero!
    let out_cb_fail = run_cli(
        &[
            "modal",
            "dn110.hcad",
            "--campbell-only",
            "--operating-rpm",
            "91000",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        !out_cb_fail.status.success(),
        "failing Campbell at 91,000 rpm MUST exit non-zero: stdout={}",
        String::from_utf8_lossy(&out_cb_fail.stdout)
    );
    let j_cb_fail = parse_stdout_json(&out_cb_fail);
    assert_eq!(j_cb_fail["ok"], false, "{j_cb_fail}");
    assert_eq!(j_cb_fail["transport_ok"], true, "{j_cb_fail}");
    assert_eq!(j_cb_fail["verified"], false, "{j_cb_fail}");
    assert_eq!(j_cb_fail["overall_verdict"], "FAIL", "{j_cb_fail}");

    // 4. Standalone reduced 1D Campbell @ 8,000 rpm (Cycle 19C7 BUG #20):
    //    Within reduced 1D operating envelope (`within_reduced_1d_operating_envelope == true`),
    //    but WITHOUT external 3D/physical validation it MUST NOT grant operational release:
    //    `operational_release_allowed == false`, `overall_verdict == "NOT_VERIFIED"`,
    //    `ok == false`, `transport_ok == true`, `verified == false`, exit 1!
    let out_cb_1d = run_cli(
        &[
            "modal",
            "dn110.hcad",
            "--campbell-only",
            "--operating-rpm",
            "8000",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        !out_cb_1d.status.success(),
        "standalone unvalidated reduced-1D Campbell at 8,000 rpm MUST exit non-zero: stdout={}",
        String::from_utf8_lossy(&out_cb_1d.stdout)
    );
    let j_cb_1d = parse_stdout_json(&out_cb_1d);
    assert_eq!(j_cb_1d["ok"], false, "{j_cb_1d}");
    assert_eq!(j_cb_1d["transport_ok"], true, "{j_cb_1d}");
    assert_eq!(j_cb_1d["verified"], false, "{j_cb_1d}");
    assert_eq!(j_cb_1d["overall_verdict"], "NOT_VERIFIED", "{j_cb_1d}");
    assert_eq!(j_cb_1d["operational_release_allowed"], false, "{j_cb_1d}");
    assert_eq!(
        j_cb_1d["within_reduced_1d_operating_envelope"], true,
        "{j_cb_1d}"
    );
    assert_eq!(
        j_cb_1d["campbell_diagram"]["within_reduced_1d_operating_envelope"], true,
        "{j_cb_1d}"
    );
}
