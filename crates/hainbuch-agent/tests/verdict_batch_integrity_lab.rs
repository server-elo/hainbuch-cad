//! Cycle 19B2 (`v19.25.2`-candidate — "OK trotz falsch") Real-Subprocess & AgentSession Integrity Lab.
//!
//! Spawns the compiled `hainbuch-cli` binary (`CARGO_BIN_EXE_hainbuch-cli`) and drives `AgentSession`
//! + `McpServer` directly to prove fail-closed enforcement across:
//! - Punkt 1: Typed `OverallEngineeringVerdict` (`Pass`, `Fail`, `NotVerified`, `ReleaseBlocked`),
//!   batch default stop-on-failure, `--continue-on-error` diagnostic-only continuation (NEVER writing
//!   release artifacts after failed/stale verification), Stale-PASS invalidation (`open A -> verify
//!   -> open B -> save`, edits, undo/redo, PMI drift), `industrial_release` blocking, and preserving
//!   normal unverified draft saves (`open -> edit -> save`).
//! - Punkt 3: Strict `cad_verify_engineering` JSON schema across CLI, Batch, and MCP (rejects typos
//!   like `max_mas_kg` and `criteria.max_mas_kg`, nested unknown keys in `coupled_scenario` /
//!   `fem_static`, duplicate flat+nested criteria & aliases, wrong types, NaN/negative bounds).
//! - Punkt 4: Offline CAM export safety gate via `validate_cam_export_safety` &
//!   `write_verified_cam_gcode_file` (blocks holder collision, travel violation, and unremoved-stock
//!   finishing without roughing, leaves sentinels 100% untouched, returns non-zero CLI exit while
//!   keeping diagnostics readable).
//! - Punkt 2 & 7 (Agent/CLI consistency): TNP-bound GD&T crossed-datum evaluation + `NotVerified`
//!   verdicts through `inspect --gdt` / `verify --require-pmi-gdt` / `cad_measure`, and authoritative
//!   threads only in `drawing` / `export --ap242` (zero heuristic `M12x1.5` on smooth DN110 Ø10.5 bores).

use hainbuch_agent::{AgentSession, McpServer};
use serde_json::{json, Value};
use std::path::{Path, PathBuf};
use std::process::{Command, Output};
use std::sync::atomic::{AtomicU64, Ordering};

static LAB_COUNTER: AtomicU64 = AtomicU64::new(0);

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
        let n = LAB_COUNTER.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "hainbuch_c19b2_lab_{label}_{}_{}",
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

    fn write_json(&self, name: &str, val: &Value) -> PathBuf {
        let p = self.dir.join(name);
        std::fs::write(
            &p,
            serde_json::to_string_pretty(val).expect("serialize json"),
        )
        .expect("write json file");
        p
    }

    fn write_sentinel(&self, name: &str, bytes: &[u8]) -> PathBuf {
        let p = self.dir.join(name);
        std::fs::write(&p, bytes).expect("write sentinel");
        p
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
fn cli_batch_aborts_on_failed_verify_dfm_and_blocks_artifacts_even_with_continue_on_error() {
    let ws = TempWorkspace::new("batch_abort");
    let ws_str = ws.path().to_string_lossy().to_string();
    ws.copy_dn110("dn110_a.hcad");

    // 1. Default batch: max_mass_kg=0.001 fails verify -> immediate abort, non-zero exit, sentinel untouched
    let sent_hcad = ws.write_sentinel("sentinel_save.hcad", b"SENTINEL_ABORT_HCAD");
    ws.write_json(
        "batch_fail_verify.json",
        &json!([
            { "tool": "cad_open", "args": { "path": "dn110_a.hcad" } },
            { "tool": "cad_verify_engineering", "args": { "max_mass_kg": 0.001 } },
            { "tool": "cad_save", "args": { "path": "sentinel_save.hcad" } }
        ]),
    );
    let out = run_cli(
        &[
            "batch",
            "batch_fail_verify.json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        !out.status.success(),
        "batch with failing verify MUST exit non-zero"
    );
    let j = parse_stdout_json(&out);
    assert_eq!(j["ok"], false, "batch ok must be false: {j}");
    assert_eq!(j["overall_verdict"], "FAIL", "{j}");
    assert_eq!(j["steps_executed"], 2, "cad_save must never execute: {j}");
    assert_eq!(j["stopped_early"], true);
    assert_eq!(
        std::fs::read(&sent_hcad).expect("read sentinel"),
        b"SENTINEL_ABORT_HCAD",
        "sentinel file must remain 100% untouched"
    );

    // 2. Default batch: failing cad_dfm_check (min_wall_mm=1000) -> immediate abort, sentinel untouched
    let sent_dfm = ws.write_sentinel("sentinel_dfm.hcad", b"SENTINEL_DFM_HCAD");
    ws.write_json(
        "batch_fail_dfm.json",
        &json!([
            { "tool": "cad_open", "args": { "path": "dn110_a.hcad" } },
            { "tool": "cad_dfm_check", "args": { "min_wall_mm": 1000.0 } },
            { "tool": "cad_save", "args": { "path": "sentinel_dfm.hcad" } }
        ]),
    );
    let out_dfm = run_cli(
        &["batch", "batch_fail_dfm.json", "--workspace-root", &ws_str],
        ws.path(),
    );
    assert!(
        !out_dfm.status.success(),
        "batch with failed DFM must exit non-zero"
    );
    let j_dfm = parse_stdout_json(&out_dfm);
    assert_eq!(j_dfm["ok"], false);
    assert_eq!(j_dfm["steps_executed"], 2);
    assert_eq!(
        std::fs::read(&sent_dfm).expect("read dfm sentinel"),
        b"SENTINEL_DFM_HCAD"
    );

    // 3. Explicit --continue-on-error: read-only diagnosis continues, ALL 4 release artifacts STAY BLOCKED, exit stays non-zero!
    let sent_s = ws.write_sentinel("coe_save.hcad", b"COE_SAVE_SENT");
    let sent_e = ws.write_sentinel("coe_exp.step", b"COE_EXP_SENT");
    let sent_c = ws.write_sentinel("coe_cam.nc", b"COE_CAM_SENT");
    let sent_d = ws.write_sentinel("coe_drw.svg", b"COE_DRW_SENT");
    ws.write_json(
        "batch_coe.json",
        &json!([
            { "tool": "cad_open", "args": { "path": "dn110_a.hcad" } },
            { "tool": "cad_verify_engineering", "args": { "max_mass_kg": 0.001 } },
            { "tool": "cad_get_state", "args": {} },
            { "tool": "cad_save", "args": { "path": "coe_save.hcad" } },
            { "tool": "cad_export", "args": { "output_path": "coe_exp.step" } },
            { "tool": "cad_cam_generate", "args": { "controller": "fanuc", "output_path": "coe_cam.nc" } },
            { "tool": "cad_generate_drawing", "args": { "format": "svg", "output_path": "coe_drw.svg" } }
        ]),
    );
    let out_coe = run_cli(
        &[
            "batch",
            "batch_coe.json",
            "--continue-on-error",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        !out_coe.status.success(),
        "--continue-on-error MUST still exit non-zero after failed verify"
    );
    let j_coe = parse_stdout_json(&out_coe);
    assert_eq!(j_coe["ok"], false);
    assert_eq!(j_coe["steps_executed"], 7);
    assert_eq!(
        j_coe["results"][2]["step_failed"], false,
        "diagnostic read step cad_get_state must still execute cleanly under --continue-on-error"
    );
    for idx in 3..=6 {
        assert_eq!(
            j_coe["results"][idx]["is_error"], true,
            "release artifact step #{idx} must be blocked under --continue-on-error: {}",
            j_coe["results"][idx]
        );
    }
    assert_eq!(std::fs::read(&sent_s).unwrap(), b"COE_SAVE_SENT");
    assert_eq!(std::fs::read(&sent_e).unwrap(), b"COE_EXP_SENT");
    assert_eq!(std::fs::read(&sent_c).unwrap(), b"COE_CAM_SENT");
    assert_eq!(std::fs::read(&sent_d).unwrap(), b"COE_DRW_SENT");
}

#[test]
fn cli_batch_blocks_stale_pass_open_a_verify_open_b_save_while_allowing_draft_and_reverified() {
    let ws = TempWorkspace::new("stale_pass");
    let ws_str = ws.path().to_string_lossy().to_string();
    ws.copy_dn110("part_a.hcad");

    // Build identically named Part B with Flansch_H = 20 mm (~1.7523 kg > 1.7 kg)
    let prep = run_cli(
        &[
            "optimize",
            "part_a.hcad",
            "tune",
            "--param",
            "Flansch_H=20",
            "--out",
            "part_b.hcad",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(prep.status.success(), "prep part_b failed");

    // Confirm baseline masses: A (~1.6255 kg <= 1.7 PASS) vs B (~1.7523 kg > 1.7 FAIL)
    let check_a = run_cli(
        &[
            "verify",
            "part_a.hcad",
            "--max-mass-kg",
            "1.7",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(check_a.status.success());
    let ja = parse_stdout_json(&check_a);
    assert_eq!(ja["overall_verdict"], "PASS");
    assert!(ja["mass_kg"].as_f64().unwrap() < 1.7);

    let check_b = run_cli(
        &[
            "verify",
            "part_b.hcad",
            "--max-mass-kg",
            "1.7",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(!check_b.status.success());
    let jb = parse_stdout_json(&check_b);
    assert_eq!(jb["overall_verdict"], "FAIL");
    assert!(jb["mass_kg"].as_f64().unwrap() > 1.7);

    // 1. Stale PASS negative: open A -> verify(PASS @ 1.7) -> open B -> save(sentinel) -> MUST BLOCK!
    let sent_stale = ws.write_sentinel("sentinel_stale.hcad", b"STALE_SENTINEL_UNTOUCHED");
    ws.write_json(
        "batch_stale_open_b.json",
        &json!([
            { "tool": "cad_open", "args": { "path": "part_a.hcad" } },
            { "tool": "cad_verify_engineering", "args": { "max_mass_kg": 1.7 } },
            { "tool": "cad_open", "args": { "path": "part_b.hcad" } },
            { "tool": "cad_save", "args": { "path": "sentinel_stale.hcad" } }
        ]),
    );
    let out_stale = run_cli(
        &[
            "batch",
            "batch_stale_open_b.json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        !out_stale.status.success(),
        "open A -> verify -> open B -> save MUST fail closed"
    );
    let js = parse_stdout_json(&out_stale);
    assert_eq!(js["ok"], false, "{js}");
    assert_eq!(js["results"][1]["result"]["overall_verdict"], "PASS");
    assert_eq!(js["results"][3]["is_error"], true, "{js}");
    assert_eq!(
        std::fs::read(&sent_stale).unwrap(),
        b"STALE_SENTINEL_UNTOUCHED",
        "stale PASS MUST NOT overwrite sentinel"
    );

    // 2. Stale PASS via edit + undo: open A -> verify(PASS) -> edit -> undo -> save -> MUST BLOCK!
    let sent_undo = ws.write_sentinel("sentinel_undo.hcad", b"UNDO_SENTINEL_UNTOUCHED");
    ws.write_json(
        "batch_stale_undo.json",
        &json!([
            { "tool": "cad_open", "args": { "path": "part_a.hcad" } },
            { "tool": "cad_verify_engineering", "args": { "max_mass_kg": 1.7 } },
            { "tool": "cad_set_parameter", "args": { "name": "Flansch_H", "expr": "20" } },
            { "tool": "cad_undo_redo", "args": { "action": "undo" } },
            { "tool": "cad_save", "args": { "path": "sentinel_undo.hcad" } }
        ]),
    );
    let out_undo = run_cli(
        &[
            "batch",
            "batch_stale_undo.json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        !out_undo.status.success(),
        "undo after verify must invalidate PASS until re-verified"
    );
    assert_eq!(
        std::fs::read(&sent_undo).unwrap(),
        b"UNDO_SENTINEL_UNTOUCHED"
    );

    // 3. Normal draft save WITHOUT prior verify MUST remain allowed!
    ws.write_json(
        "batch_draft_save.json",
        &json!([
            { "tool": "cad_open", "args": { "path": "part_a.hcad" } },
            { "tool": "cad_set_parameter", "args": { "name": "Flansch_H", "expr": "19" } },
            { "tool": "cad_save", "args": { "path": "draft_19mm.hcad" } }
        ]),
    );
    let out_draft = run_cli(
        &[
            "batch",
            "batch_draft_save.json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        out_draft.status.success(),
        "normal draft edit -> save without verify must succeed: {}",
        String::from_utf8_lossy(&out_draft.stdout)
    );
    assert!(ws.path().join("draft_19mm.hcad").is_file());

    // 4. Positive: verify PASS -> save -> export on SAME unchanged model succeeds;
    //    AND open A -> verify -> open B -> re-verify(PASS @ 2.0) -> save succeeds!
    ws.write_json(
        "batch_reverified.json",
        &json!([
            { "tool": "cad_open", "args": { "path": "part_a.hcad" } },
            { "tool": "cad_verify_engineering", "args": { "max_mass_kg": 1.7 } },
            { "tool": "cad_save", "args": { "path": "verified_a.hcad" } },
            { "tool": "cad_export", "args": { "output_path": "verified_a.step" } },
            { "tool": "cad_open", "args": { "path": "part_b.hcad" } },
            { "tool": "cad_verify_engineering", "args": { "max_mass_kg": 2.0 } },
            { "tool": "cad_save", "args": { "path": "verified_b.hcad" } }
        ]),
    );
    let out_rev = run_cli(
        &[
            "batch",
            "batch_reverified.json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        out_rev.status.success(),
        "verified and re-verified batch must succeed: {}",
        String::from_utf8_lossy(&out_rev.stdout)
    );
    let j_rev = parse_stdout_json(&out_rev);
    assert_eq!(j_rev["ok"], true);
    assert_eq!(j_rev["overall_verdict"], "PASS");
    assert!(ws.path().join("verified_a.hcad").is_file());
    assert!(ws.path().join("verified_a.step").is_file());
    assert!(ws.path().join("verified_b.hcad").is_file());
}

#[test]
fn cli_batch_and_mcp_enforce_strict_verify_schema_and_block_industrial_release_and_not_verified() {
    let ws = TempWorkspace::new("schema_and_policy");
    let ws_str = ws.path().to_string_lossy().to_string();
    ws.copy_dn110("flange.hcad");

    // 1. Typo `max_mas_kg` in batch -> fail closed, sentinel untouched
    let sent_typo = ws.write_sentinel("sent_typo.hcad", b"TYPO_SENTINEL");
    ws.write_json(
        "batch_typo.json",
        &json!([
            { "tool": "cad_open", "args": { "path": "flange.hcad" } },
            { "tool": "cad_verify_engineering", "args": { "max_mas_kg": 0.001 } },
            { "tool": "cad_save", "args": { "path": "sent_typo.hcad" } }
        ]),
    );
    let out_typo = run_cli(
        &["batch", "batch_typo.json", "--workspace-root", &ws_str],
        ws.path(),
    );
    assert!(!out_typo.status.success());
    let j_typo = parse_stdout_json(&out_typo);
    assert_eq!(j_typo["ok"], false);
    assert_eq!(j_typo["steps_executed"], 2);
    assert_eq!(j_typo["results"][1]["is_error"], true);
    assert!(j_typo["results"][1]["result"]["error"]
        .as_str()
        .unwrap_or("")
        .contains("max_mas_kg"));
    assert_eq!(std::fs::read(&sent_typo).unwrap(), b"TYPO_SENTINEL");

    // 2. Duplicate flat + nested criteria & wrong types in batch -> fail closed
    for (name, bad_args) in [
        (
            "dup_crit.json",
            json!({ "max_mass_kg": 1.7, "criteria": { "max_mass_kg": 2.0 } }),
        ),
        ("bad_type.json", json!({ "max_mass_kg": "1.7" })),
        ("bad_bool.json", json!({ "verify_pmi_gdt": "yes" })),
        (
            "nested_typo.json",
            json!({ "criteria": { "max_mas_kg": 0.001 } }),
        ),
        ("neg_bound.json", json!({ "max_mass_kg": -1.0 })),
    ] {
        ws.write_json(
            name,
            &json!([
                { "tool": "cad_open", "args": { "path": "flange.hcad" } },
                { "tool": "cad_verify_engineering", "args": bad_args }
            ]),
        );
        let out_bad = run_cli(&["batch", name, "--workspace-root", &ws_str], ws.path());
        assert!(
            !out_bad.status.success(),
            "batch '{name}' must fail closed on invalid verify schema"
        );
        let jb = parse_stdout_json(&out_bad);
        assert_eq!(jb["results"][1]["is_error"], true, "{jb}");
    }

    // 3. Same strict schema enforced identically over MCP JSON-RPC (`McpServer`)
    let mut srv = McpServer::new(AgentSession::new_sample_flange());
    let mcp_typo = srv
        .handle_message(&json!({
            "jsonrpc": "2.0",
            "id": 10,
            "method": "tools/call",
            "params": {
                "name": "cad_verify_engineering",
                "arguments": { "max_mas_kg": 0.001 }
            }
        }))
        .expect("mcp response");
    assert_eq!(
        mcp_typo["result"]["isError"], true,
        "MCP cad_verify_engineering must reject max_mas_kg typo: {mcp_typo}"
    );

    // 4. `industrial_release`: core checks PASS, release_allowed=false -> RELEASE_BLOCKED, non-zero exit, batch blocks save!
    let out_ind = run_cli(
        &[
            "verify",
            "flange.hcad",
            "--validation-policy",
            "industrial_release",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        !out_ind.status.success(),
        "cli verify --validation-policy industrial_release must exit non-zero"
    );
    let j_ind = parse_stdout_json(&out_ind);
    assert_eq!(j_ind["ok"], false);
    assert_eq!(j_ind["overall_verdict"], "RELEASE_BLOCKED", "{j_ind}");
    assert_eq!(j_ind["overall_passed"], false);
    assert_eq!(j_ind["release_allowed"], false);

    let sent_ind = ws.write_sentinel("sent_ind.hcad", b"IND_SENTINEL");
    ws.write_json(
        "batch_ind.json",
        &json!([
            { "tool": "cad_open", "args": { "path": "flange.hcad" } },
            { "tool": "cad_verify_engineering", "args": { "validation_policy": "industrial_release" } },
            { "tool": "cad_save", "args": { "path": "sent_ind.hcad" } }
        ]),
    );
    let out_ind_b = run_cli(
        &["batch", "batch_ind.json", "--workspace-root", &ws_str],
        ws.path(),
    );
    assert!(!out_ind_b.status.success());
    let j_ind_b = parse_stdout_json(&out_ind_b);
    assert_eq!(j_ind_b["ok"], false);
    assert_eq!(j_ind_b["overall_verdict"], "RELEASE_BLOCKED", "{j_ind_b}");
    assert_eq!(j_ind_b["steps_executed"], 2);
    assert_eq!(std::fs::read(&sent_ind).unwrap(), b"IND_SENTINEL");

    // 5. `--require-pmi-gdt` on an unannotated part (0 PMI GD&T) -> NOT_VERIFIED, non-zero exit, batch blocks save!
    let mut unannotated_doc = hainbuch_core::PartDocument::sample_hainbuch_flange();
    unannotated_doc.pmi_datums.clear();
    unannotated_doc.pmi_gdt.clear();
    unannotated_doc
        .save_to_file(&ws.path().join("unannotated_flange.hcad"))
        .expect("save unannotated_flange.hcad");

    let out_nv = run_cli(
        &[
            "verify",
            "unannotated_flange.hcad",
            "--require-pmi-gdt",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        !out_nv.status.success(),
        "verify --require-pmi-gdt on unannotated part must exit non-zero"
    );
    let j_nv = parse_stdout_json(&out_nv);
    assert_eq!(j_nv["ok"], false);
    assert_eq!(j_nv["overall_verdict"], "NOT_VERIFIED", "{j_nv}");
    assert_eq!(j_nv["overall_passed"], false);
    assert_eq!(j_nv["gdt_metrology"]["overall_passed"], false);
    assert_eq!(j_nv["gdt_metrology"]["overall_status"], "NotVerified");

    let sent_nv = ws.write_sentinel("sent_nv.hcad", b"NV_SENTINEL");
    ws.write_json(
        "batch_nv.json",
        &json!([
            { "tool": "cad_open", "args": { "path": "unannotated_flange.hcad" } },
            { "tool": "cad_verify_engineering", "args": { "require_pmi_gdt_present": true } },
            { "tool": "cad_save", "args": { "path": "sent_nv.hcad" } }
        ]),
    );
    let out_nv_b = run_cli(
        &["batch", "batch_nv.json", "--workspace-root", &ws_str],
        ws.path(),
    );
    assert!(!out_nv_b.status.success());
    let j_nv_b = parse_stdout_json(&out_nv_b);
    assert_eq!(j_nv_b["overall_verdict"], "NOT_VERIFIED", "{j_nv_b}");
    assert_eq!(j_nv_b["steps_executed"], 2);
    assert_eq!(std::fs::read(&sent_nv).unwrap(), b"NV_SENTINEL");
}

#[test]
fn cli_cam_and_batch_block_unsafe_nc_export_preserve_sentinels_and_keep_diagnostics_readable() {
    let ws = TempWorkspace::new("cam_safety");
    let ws_str = ws.path().to_string_lossy().to_string();
    ws.copy_dn110("flange.hcad");

    // 1. Holder-collision part (flange Ø110x18 + ultra-tall hub Ø56x190 = 208 mm,
    //    exceeding the 180 mm maximum extended-reach tool stickout while staying inside DMU 50 Z travel)
    ws.write_json(
        "build_tall.json",
        &json!([
            { "tool": "cad_new_part", "args": { "name": "TallSteppedHub", "template": "empty" } },
            { "tool": "cad_add_sketch", "args": { "name": "Flange", "plane": "top", "entities": [{ "type": "circle", "cx": 0.0, "cy": 0.0, "radius": 55.0 }] } },
            { "tool": "cad_add_feature", "args": { "type": "extrude_boss", "sketch_id": 1, "depth_mm": 18.0 } },
            { "tool": "cad_add_sketch", "args": { "name": "Hub", "plane": "top", "offset_mm": 18.0, "entities": [{ "type": "circle", "cx": 0.0, "cy": 0.0, "radius": 28.0 }] } },
            { "tool": "cad_add_feature", "args": { "type": "extrude_boss", "sketch_id": 3, "depth_mm": 190.0 } },
            { "tool": "cad_save", "args": { "path": "tall_hub.hcad" } }
        ]),
    );
    assert!(run_cli(
        &["batch", "build_tall.json", "--workspace-root", &ws_str],
        ws.path()
    )
    .status
    .success());

    let sent_holder = ws.write_sentinel("sent_holder.nc", b"SENTINEL_HOLDER_NC");
    let out_holder = run_cli(
        &[
            "cam",
            "tall_hub.hcad",
            "--controller",
            "fanuc",
            "--out",
            "sent_holder.nc",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        !out_holder.status.success(),
        "cli cam with holder collision MUST exit non-zero"
    );
    let j_holder = parse_stdout_json(&out_holder);
    assert_eq!(j_holder["ok"], false, "{j_holder}");
    assert_eq!(j_holder["export_allowed"], false);
    assert_eq!(j_holder["export_safety"]["export_allowed"], false);
    assert_eq!(j_holder["file_written"], false);
    assert!(j_holder["output_path"].is_null());
    assert!(
        !j_holder["safety_report"]["holder_collisions"]
            .as_array()
            .unwrap()
            .is_empty(),
        "diagnostic holder_collisions must remain readable: {j_holder}"
    );
    assert!(!j_holder["export_safety"]["blocking_reasons"]
        .as_array()
        .unwrap()
        .is_empty());
    assert_eq!(
        std::fs::read(&sent_holder).unwrap(),
        b"SENTINEL_HOLDER_NC",
        "sentinel NC file MUST remain 100% untouched on holder collision"
    );

    // 2. Unremoved-stock finishing without roughing (DN110 stock_allow=15 -> 61 mm stock top vs 18 mm finishing)
    let sent_stock = ws.write_sentinel("sent_stock.nc", b"SENTINEL_STOCK_NC");
    ws.write_json(
        "batch_unremoved_stock.json",
        &json!([
            { "tool": "cad_open", "args": { "path": "flange.hcad" } },
            {
                "tool": "cad_cam_generate",
                "args": {
                    "controller": "fanuc",
                    "stock_allowance_mm": 15.0,
                    "enable_facing": false,
                    "enable_contour_25d": false,
                    "enable_drilling": false,
                    "enable_3axis_surface": true,
                    "enable_5axis_indexed": false,
                    "output_path": "sent_stock.nc"
                }
            }
        ]),
    );
    let out_stock = run_cli(
        &[
            "batch",
            "batch_unremoved_stock.json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        !out_stock.status.success(),
        "batch finishing without roughing (43 mm unremoved stock) MUST exit non-zero"
    );
    let j_stock = parse_stdout_json(&out_stock);
    let cam_stock = &j_stock["results"][1]["result"];
    assert_eq!(cam_stock["ok"], false, "{cam_stock}");
    assert_eq!(cam_stock["export_allowed"], false);
    assert_eq!(cam_stock["file_written"], false);
    assert!(
        !cam_stock["safety_report"]["unremoved_stock_violations"]
            .as_array()
            .unwrap()
            .is_empty(),
        "unremoved_stock_violations must be populated for diagnostics: {cam_stock}"
    );
    assert_eq!(
        std::fs::read(&sent_stock).unwrap(),
        b"SENTINEL_STOCK_NC",
        "sentinel NC file MUST remain 100% untouched when unremoved stock blocks export"
    );

    // 3. Positive control: valid rough+finish DN110 CAM writes NC file and exits 0
    let out_ok = run_cli(
        &[
            "cam",
            "flange.hcad",
            "--controller",
            "fanuc",
            "--out",
            "valid_dn110.nc",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        out_ok.status.success(),
        "safe DN110 CAM must exit 0: stdout={}",
        String::from_utf8_lossy(&out_ok.stdout)
    );
    let j_ok = parse_stdout_json(&out_ok);
    assert_eq!(j_ok["ok"], true);
    assert_eq!(j_ok["export_allowed"], true);
    assert_eq!(j_ok["file_written"], true);
    assert!(ws.path().join("valid_dn110.nc").is_file());
    assert!(std::fs::read_to_string(ws.path().join("valid_dn110.nc"))
        .unwrap()
        .contains("M30"));
}

#[test]
fn cli_and_agent_propagate_tnp_gdt_crossed_datum_failure_and_authoritative_threads_only() {
    let ws = TempWorkspace::new("gdt_and_threads");
    let ws_str = ws.path().to_string_lossy().to_string();
    ws.copy_dn110("flange.hcad");

    // 1. Authoritative threads only in CLI drawing & STEP AP242 export on smooth DN110 (6x Ø10.5 bores, 0 explicit threads)
    let out_drw = run_cli(
        &[
            "drawing",
            "flange.hcad",
            "flange.svg",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        out_drw.status.success(),
        "cli drawing failed: {}",
        String::from_utf8_lossy(&out_drw.stdout)
    );
    let j_drw = parse_stdout_json(&out_drw);
    assert_eq!(
        j_drw["detected_threads"].as_array().map(Vec::len),
        Some(0),
        "smooth DN110 bores must emit 0 authoritative threads: {j_drw}"
    );
    assert!(
        !j_drw["heuristic_thread_hints"]
            .as_array()
            .unwrap()
            .is_empty(),
        "heuristic_thread_hints should separately report unverified Ø10.5 hints: {j_drw}"
    );
    let svg = std::fs::read_to_string(ws.path().join("flange.svg")).expect("read svg");
    assert!(
        !svg.contains("M12x1.5"),
        "SVG must NOT claim unverified M12x1.5 threads on smooth Ø10.5 bores"
    );

    let out_ap242 = run_cli(
        &[
            "export",
            "flange.hcad",
            "flange_ap242.step",
            "--ap242",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        out_ap242.status.success(),
        "cli export --ap242 failed: {}",
        String::from_utf8_lossy(&out_ap242.stdout)
    );
    let step_txt =
        std::fs::read_to_string(ws.path().join("flange_ap242.step")).expect("read ap242 step");
    assert!(
        !step_txt.contains("THREAD: M12x1.5"),
        "STEP AP242 must NOT emit heuristic THREAD: M12x1.5 comment"
    );
    let pmi_json: Value = serde_json::from_str(
        &std::fs::read_to_string(ws.path().join("flange_ap242.pmi.json")).expect("read pmi.json"),
    )
    .expect("parse pmi.json");
    assert_eq!(
        pmi_json["threads"].as_array().map(Vec::len),
        Some(0),
        "PMI sidecar 'threads' must contain 0 authoritative threads on smooth DN110: {pmi_json}"
    );

    // 2. Crossed-datum eccentric control geometry:
    //    - Large coaxial outer cylinder Ø60 (R=30, y=[0,25]) concentric with inspected Ø30 bore (R=15, y=[0,20])
    //    - Smaller intentionally eccentric Ø20 boss (R=10, offset X=+0.080 mm, y=[25,45]) explicitly bound as Datum A via TNP!
    //    - Runout callout (tol=0.050 mm) on Ø30 bore against Datum A -> coaxial ~0.001 mm vs true eccentric A ~0.160 mm!
    let mut sess = AgentSession::new_empty("CrossedDatumCliControl")
        .with_workspace_root(Some(ws.path().to_path_buf()));
    assert!(
        !sess
            .call_tool(
                "cad_add_sketch",
                &json!({
                    "name": "OuterCyl",
                    "plane": "top",
                    "entities": [{ "type": "circle", "cx": 0.0, "cy": 0.0, "radius": 30.0 }]
                }),
            )
            .is_error
    );
    assert!(
        !sess
            .call_tool(
                "cad_add_feature",
                &json!({ "type": "extrude_boss", "sketch_id": 1, "depth_mm": 25.0 }),
            )
            .is_error
    );
    assert!(
        !sess
            .call_tool(
                "cad_add_sketch",
                &json!({
                    "name": "CoaxialBore",
                    "plane": "top",
                    "entities": [{ "type": "circle", "cx": 0.0, "cy": 0.0, "radius": 15.0 }]
                }),
            )
            .is_error
    );
    assert!(
        !sess
            .call_tool(
                "cad_add_feature",
                &json!({ "type": "extrude_cut", "sketch_id": 3, "depth_mm": 20.0 }),
            )
            .is_error
    );
    assert!(
        !sess
            .call_tool(
                "cad_add_sketch",
                &json!({
                    "name": "EccentricDatumA",
                    "plane": "top",
                    "offset_mm": 25.0,
                    "entities": [{ "type": "circle", "cx": 0.08, "cy": 0.0, "radius": 10.0 }]
                }),
            )
            .is_error
    );
    assert!(
        !sess
            .call_tool(
                "cad_add_feature",
                &json!({ "type": "extrude_boss", "sketch_id": 5, "depth_mm": 20.0 }),
            )
            .is_error
    );

    let datum_a_face = sess
        .last_build
        .mesh
        .faces
        .iter()
        .find(|f| f.is_cylindrical && !f.is_internal && (f.radius_mm - 10.0).abs() < 0.5)
        .expect("eccentric R=10 Datum A cylinder face")
        .clone();
    let bore_face = sess
        .last_build
        .mesh
        .faces
        .iter()
        .find(|f| f.is_cylindrical && f.is_internal && (f.radius_mm - 15.0).abs() < 0.5)
        .expect("coaxial R=15 bore face")
        .clone();

    sess.doc.pmi_datums.push(hainbuch_core::drawing::DatumTag {
        letter: "A".into(),
        x_mm: 0.0,
        y_mm: 0.0,
        target_face_id: Some(datum_a_face.id),
        tnp_face_key: sess
            .last_build
            .tnp_registry
            .face_id_to_key
            .get(&datum_a_face.id)
            .cloned(),
        target_face_signature: Some(hainbuch_core::FaceSignature::from(&datum_a_face)),
    });
    sess.doc.pmi_gdt.push(hainbuch_core::drawing::GdtCallout {
        symbol: hainbuch_core::drawing::GdtSymbol::Runout,
        tolerance_mm: 0.050,
        datum: "A".into(),
        note: "Ø30 Bore vs Eccentric Datum A".into(),
        target_face_id: Some(bore_face.id),
        tnp_face_key: sess
            .last_build
            .tnp_registry
            .face_id_to_key
            .get(&bore_face.id)
            .cloned(),
        target_face_signature: Some(hainbuch_core::FaceSignature::from(&bore_face)),
    });

    assert!(
        !sess
            .call_tool("cad_save", &json!({ "path": "crossed_datum.hcad" }))
            .is_error
    );

    // 2a. Direct cad_measure(mode="gdt_runout") uses TNP and reports Fail + structured binding_trace
    let m_gdt = sess.call_tool("cad_measure", &json!({ "mode": "gdt_runout" }));
    assert!(!m_gdt.is_error, "{}", m_gdt.payload);
    assert_eq!(m_gdt.payload["overall_passed"], false, "{}", m_gdt.payload);
    assert_eq!(m_gdt.payload["overall_status"], "Fail", "{}", m_gdt.payload);
    let check0 = &m_gdt.payload["gdt_checks"][0];
    assert_eq!(check0["status"], "Fail", "{check0}");
    assert_eq!(
        check0["resolved_datum_face_id"].as_u64(),
        Some(u64::from(datum_a_face.id)),
        "must resolve eccentric Datum A instead of falling back to Ø60 cylinder: {check0}"
    );
    assert_eq!(
        check0["resolved_target_face_id"].as_u64(),
        Some(u64::from(bore_face.id)),
        "{check0}"
    );
    assert!(check0["binding_trace"].is_object(), "{check0}");
    assert_eq!(
        check0["binding_trace"]["datum_method"], "TnpKey",
        "{check0}"
    );
    assert_eq!(
        check0["binding_trace"]["target_method"], "TnpKey",
        "{check0}"
    );

    // 2b. CLI `inspect --gdt` & `verify` on saved `.hcad` propagate the exact same Fail & trace!
    let out_insp = run_cli(
        &[
            "inspect",
            "crossed_datum.hcad",
            "--gdt",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(out_insp.status.success());
    let j_insp = parse_stdout_json(&out_insp);
    assert_eq!(
        j_insp["gdt_metrology"]["overall_status"], "Fail",
        "{j_insp}"
    );
    assert!(j_insp["gdt_metrology"]["gdt_checks"][0]["binding_trace"].is_object());

    let out_ver = run_cli(
        &["verify", "crossed_datum.hcad", "--workspace-root", &ws_str],
        ws.path(),
    );
    assert!(
        !out_ver.status.success(),
        "cli verify on crossed-datum eccentric control MUST exit non-zero"
    );
    let j_ver = parse_stdout_json(&out_ver);
    assert_eq!(j_ver["overall_verdict"], "FAIL", "{j_ver}");
    assert_eq!(j_ver["overall_passed"], false);
    assert_eq!(j_ver["gdt_metrology"]["overall_status"], "Fail");
}
