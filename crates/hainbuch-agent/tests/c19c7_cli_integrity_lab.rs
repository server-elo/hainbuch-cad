//! Cycle 19C7 (`v19.25.12-Kandidat`) CLI & Agent Integrity Regression Lab.
//!
//! End-to-end AFTER-GREEN proof via real compiled `hainbuch-cli` subprocesses and `AgentSession`
//! for EVERY Cycle 19C7 CLI/Agent bug (#5, #6, #7, #8, #9, #10, #11, #12, #20) while preserving
//! all Cycle 19C6 pass invariants (zero `env::set_var`/`remove_var`, zero non-test panics).

use hainbuch_agent::AgentSession;
use serde_json::{json, Value};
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
            "hainbuch_c19c7_cli_lab_{tag}_{}_{}",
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

    fn write_json(&self, file_name: &str, val: &Value) -> PathBuf {
        let dst = self.dir.join(file_name);
        std::fs::write(
            &dst,
            serde_json::to_string_pretty(val).expect("serialize json"),
        )
        .expect("write json");
        dst
    }

    fn write_sentinel(&self, file_name: &str, content: &[u8]) -> PathBuf {
        let dst = self.dir.join(file_name);
        std::fs::write(&dst, content).expect("write sentinel");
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

fn run_cli_with_env(args: &[&str], cwd: &Path, env_key: &str, env_val: &str) -> Output {
    Command::new(cli_bin())
        .args(args)
        .current_dir(cwd)
        .env(env_key, env_val)
        .output()
        .expect("spawn hainbuch-cli with env")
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
fn bug05_drawing_only_gdt_blocks_silent_hcad_loss_and_persists_in_hcproj() {
    let ws = TempWorkspace::new("bug05_gdt_save");
    let ws_str = ws.path().to_string_lossy().to_string();
    ws.copy_example("spannflansch_dn110.hcad", "dn110.hcad");

    // 1. Unacknowledged save to .hcad with DrawingOnly GD&T annotation MUST FAIL CLOSED
    //    (exit 1, ok=false, zero silent drop, pre-existing sentinel untouched)!
    let sentinel = ws.write_sentinel("sentinel.hcad", b"C19C7_BUG05_SENTINEL_UNTOUCHED");
    ws.write_json(
        "batch_hcad_drop.json",
        &json!([
            { "tool": "cad_open", "args": { "path": "dn110.hcad" } },
            {
                "tool": "cad_drawing_annotate",
                "args": {
                    "gdt_callouts": [{
                        "symbol": "flatness",
                        "tolerance_mm": 0.01,
                        "note": "c19c7_drawing_only_callout"
                    }]
                }
            },
            { "tool": "cad_save", "args": { "path": "sentinel.hcad" } }
        ]),
    );
    let out_drop = run_cli(
        &["batch", "batch_hcad_drop.json", "--workspace-root", &ws_str],
        ws.path(),
    );
    assert!(
        !out_drop.status.success(),
        "Saving DrawingOnly GD&T to .hcad without acknowledgement MUST fail closed: {}",
        String::from_utf8_lossy(&out_drop.stdout)
    );
    let j_drop = parse_stdout_json(&out_drop);
    assert_eq!(j_drop["ok"], false, "{j_drop}");
    let save_step = &j_drop["results"][2]["result"];
    assert_eq!(save_step["ok"], false, "{save_step}");
    assert_eq!(save_step["details"]["file_written"], false, "{save_step}");
    assert_eq!(
        save_step["details"]["drawing_only_gdt_count"], 1,
        "{save_step}"
    );
    assert_eq!(
        save_step["details"]["recommended_format"], "hcproj",
        "{save_step}"
    );
    assert_eq!(
        std::fs::read(&sentinel).expect("read sentinel"),
        b"C19C7_BUG05_SENTINEL_UNTOUCHED",
        "sentinel.hcad must remain 100% byte-identical"
    );

    // 2. Saving as .hcproj persists ALL 5 GD&T callouts (4 Model-PMI + 1 DrawingOnly) losslessly
    //    AND restores them cleanly on reopen while preserving Model-PMI (4) separation!
    ws.write_json(
        "batch_hcproj_ok.json",
        &json!([
            { "tool": "cad_open", "args": { "path": "dn110.hcad" } },
            {
                "tool": "cad_drawing_annotate",
                "args": {
                    "gdt_callouts": [{
                        "symbol": "flatness",
                        "tolerance_mm": 0.01,
                        "note": "c19c7_drawing_only_callout"
                    }]
                }
            },
            { "tool": "cad_save", "args": { "path": "annotated_out.hcproj" } }
        ]),
    );
    let out_proj = run_cli(
        &["batch", "batch_hcproj_ok.json", "--workspace-root", &ws_str],
        ws.path(),
    );
    assert!(
        out_proj.status.success(),
        "Saving DrawingOnly GD&T to .hcproj must succeed: {}",
        String::from_utf8_lossy(&out_proj.stdout)
    );
    let j_proj = parse_stdout_json(&out_proj);
    assert_eq!(j_proj["ok"], true, "{j_proj}");
    assert_eq!(
        j_proj["results"][2]["result"]["drawing_persisted"], true,
        "{j_proj}"
    );
    assert_eq!(
        j_proj["results"][2]["result"]["drawing_only_gdt_count"], 1,
        "{j_proj}"
    );

    let mut reopen_sess =
        AgentSession::default().with_workspace_root(Some(ws.path().to_path_buf()));
    let reopen = reopen_sess.call_tool("cad_open", &json!({ "path": "annotated_out.hcproj" }));
    assert!(
        !reopen.is_error,
        "reopen .hcproj failed: {}",
        reopen.payload
    );
    assert_eq!(reopen_sess.doc.pmi_gdt.len(), 4, "Model-PMI stays at 4");
    assert_eq!(
        reopen_sess.drawing_only_gdt_count(),
        1,
        "DrawingOnly GD&T count restored on .hcproj reopen"
    );
    let drw = reopen_sess
        .last_drawing
        .as_ref()
        .expect("DrawingDocument restored from .hcproj");
    assert_eq!(drw.gdt_callouts.len(), 5);
    assert!(
        drw.gdt_callouts
            .iter()
            .any(|g| g.note == "c19c7_drawing_only_callout"),
        "restored drawing must preserve c19c7_drawing_only_callout"
    );

    // 3. Explicit allow_discard_drawing_annotations=true writes .hcad with explicit warning (never silent)
    let ack_save = reopen_sess.call_tool(
        "cad_save",
        &json!({ "path": "ack_discard.hcad", "allow_discard_drawing_annotations": true }),
    );
    assert!(!ack_save.is_error, "{}", ack_save.payload);
    assert_eq!(ack_save.payload["discarded_drawing_annotations_count"], 1);
    assert!(ack_save.payload["warnings"]
        .as_array()
        .is_some_and(|w| !w.is_empty()));

    // 4. Plain cad_generate_drawing (0 DrawingOnly annotations) + cad_save(.hcad) stays green!
    let mut clean_sess = AgentSession::default().with_workspace_root(Some(ws.path().to_path_buf()));
    assert!(
        !clean_sess
            .call_tool("cad_open", &json!({ "path": "dn110.hcad" }))
            .is_error
    );
    assert!(
        !clean_sess
            .call_tool(
                "cad_generate_drawing",
                &json!({ "format": "svg", "output_path": "clean.svg" })
            )
            .is_error
    );
    let clean_save = clean_sess.call_tool("cad_save", &json!({ "path": "clean_saved.hcad" }));
    assert!(
        !clean_save.is_error,
        "saving .hcad with 0 DrawingOnly annotations must succeed: {}",
        clean_save.payload
    );
}

#[test]
fn bug06_verify_min_wall_999_fails_and_blocks_batch_save_sentinel() {
    let ws = TempWorkspace::new("bug06_min_wall");
    let ws_str = ws.path().to_string_lossy().to_string();
    ws.copy_example("spannflansch_dn110.hcad", "dn110.hcad");

    // 1. CLI verify --min-wall 999 -> FAIL, ok=false, exit 1
    let out_fail = run_cli(
        &[
            "verify",
            "dn110.hcad",
            "--min-wall",
            "999",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        !out_fail.status.success(),
        "verify --min-wall 999 on DN110 MUST exit 1: {}",
        String::from_utf8_lossy(&out_fail.stdout)
    );
    let j_fail = parse_stdout_json(&out_fail);
    assert_eq!(j_fail["ok"], false, "{j_fail}");
    assert_eq!(j_fail["overall_verdict"], "FAIL", "{j_fail}");

    // 2. Positive control: --min-wall 1.0 -> PASS, ok=true, exit 0
    let out_ok = run_cli(
        &[
            "verify",
            "dn110.hcad",
            "--min-wall",
            "1.0",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        out_ok.status.success(),
        "verify --min-wall 1.0 on DN110 must exit 0: {}",
        String::from_utf8_lossy(&out_ok.stdout)
    );
    let j_ok = parse_stdout_json(&out_ok);
    assert_eq!(j_ok["ok"], true, "{j_ok}");
    assert_eq!(j_ok["overall_verdict"], "PASS", "{j_ok}");

    // 3. Batch [cad_open, cad_verify_engineering(min_wall_thickness_mm: 999), cad_save(sentinel)]
    //    -> exit 1 AND sentinel 100% byte-identical!
    let sentinel = ws.write_sentinel("sentinel_wall.hcad", b"C19C7_BUG06_WALL_SENTINEL");
    ws.write_json(
        "batch_wall_999.json",
        &json!([
            { "tool": "cad_open", "args": { "path": "dn110.hcad" } },
            { "tool": "cad_verify_engineering", "args": { "min_wall_thickness_mm": 999.0 } },
            { "tool": "cad_save", "args": { "path": "sentinel_wall.hcad" } }
        ]),
    );
    let out_b = run_cli(
        &["batch", "batch_wall_999.json", "--workspace-root", &ws_str],
        ws.path(),
    );
    assert!(!out_b.status.success());
    let jb = parse_stdout_json(&out_b);
    assert_eq!(jb["ok"], false, "{jb}");
    assert_eq!(jb["overall_verdict"], "FAIL", "{jb}");
    assert_eq!(jb["steps_executed"], 2, "cad_save must be blocked: {jb}");
    assert_eq!(
        std::fs::read(&sentinel).expect("read sentinel"),
        b"C19C7_BUG06_WALL_SENTINEL"
    );
}

#[test]
fn bug07_auto_balance_missed_target_fails_closed_with_zero_bore_and_no_out_file() {
    let ws = TempWorkspace::new("bug07_autobalance");
    let ws_str = ws.path().to_string_lossy().to_string();
    ws.copy_example("haltewinkel_m8.hcad", "winkel.hcad");

    // 1. Heavily asymmetric bracket with target G2.5 and restricted max-dia/max-depth ->
    //    MUST report ok=false, target_achieved=false, overall_verdict=FAIL, exit 1,
    //    AND write ZERO new --out file and NEVER overwrite a pre-existing sentinel --out!
    let sentinel = ws.write_sentinel("sentinel_bal.hcad", b"C19C7_BUG07_BAL_SENTINEL");
    let out_miss = run_cli(
        &[
            "optimize",
            "winkel.hcad",
            "auto-balance",
            "--rpm",
            "6000",
            "--target-grade",
            "G2_5",
            "--max-dia",
            "6",
            "--max-depth",
            "8",
            "--out",
            "sentinel_bal.hcad",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        !out_miss.status.success(),
        "Missed G2.5 auto-balance MUST exit 1: {}",
        String::from_utf8_lossy(&out_miss.stdout)
    );
    let j_miss = parse_stdout_json(&out_miss);
    assert_eq!(j_miss["ok"], false, "{j_miss}");
    assert_eq!(j_miss["target_achieved"], false, "{j_miss}");
    assert_eq!(j_miss["overall_verdict"], "FAIL", "{j_miss}");
    assert_eq!(j_miss["applied"], false, "{j_miss}");
    assert_eq!(j_miss["committed"], false, "{j_miss}");
    assert!(
        j_miss["residual_grade_achieved"]
            .as_str()
            .is_some_and(|s| s.contains("100")),
        "expected > G 100 residual grade: {j_miss}"
    );
    assert!(
        j_miss["failure_reasons"]
            .as_array()
            .is_some_and(|a| !a.is_empty()),
        "failure_reasons must explain missed target: {j_miss}"
    );
    assert_eq!(
        std::fs::read(&sentinel).expect("read sentinel"),
        b"C19C7_BUG07_BAL_SENTINEL",
        "pre-existing --out sentinel must remain 100% untouched on missed target"
    );

    // Non-existent --out must NOT be created either
    let out_fresh = run_cli(
        &[
            "optimize",
            "winkel.hcad",
            "auto-balance",
            "--rpm",
            "6000",
            "--target-grade",
            "G2_5",
            "--max-dia",
            "6",
            "--max-depth",
            "8",
            "--out",
            "never_created_bal.hcad",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(!out_fresh.status.success());
    assert!(!ws.path().join("never_created_bal.hcad").exists());

    // 2. AgentSession: genuinely balanceable unbalanced rotor honors require_confirmation=true (read-only preview)
    //    AND physically unbalanceable sample_flange (G_dyn > 100) fails closed without committing!
    let mut flange_sess = AgentSession::new_sample_flange();
    let flange_feats_before = flange_sess.doc.features.len();
    let flange_miss = flange_sess.call_tool(
        "cad_optimize_part",
        &json!({
            "action": "auto_balance",
            "rpm": 6000.0,
            "axis": "Y",
            "target_grade": "G2_5"
        }),
    );
    assert!(!flange_miss.is_error, "{}", flange_miss.payload);
    assert_eq!(flange_miss.payload["ok"], false, "{}", flange_miss.payload);
    assert_eq!(flange_miss.payload["target_achieved"], false);
    assert_eq!(flange_miss.payload["overall_verdict"], "FAIL");
    assert_eq!(flange_miss.payload["committed"], false);
    assert_eq!(flange_sess.doc.features.len(), flange_feats_before);

    let mut rotor_doc = hainbuch_core::PartDocument::empty("Balanceable_Rotor_C19C7");
    rotor_doc.material = hainbuch_core::MaterialKind::AlloySteel42CrMo4;
    let mut sk = hainbuch_sketch::Sketch2D::new();
    sk.add_circle(0.0, 0.0, 60.0, false);
    let sk_id = rotor_doc.push_feature(
        "Skizze_Rotor",
        hainbuch_core::FeatureKind::Sketch {
            plane: hainbuch_core::PlaneRef::new(hainbuch_core::BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    rotor_doc.push_feature(
        "Rotor_Zylinder",
        hainbuch_core::FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 80.0,
            symmetric: false,
            reverse: false,
        },
    );
    rotor_doc.push_feature(
        "Asymmetrische_Bohrung",
        hainbuch_core::FeatureKind::HoleWizard {
            plane: hainbuch_core::PlaneRef::new(hainbuch_core::BasePlane::Top, 0.0),
            x_mm: 40.0,
            y_mm: 0.0,
            diameter_mm: 14.0,
            depth_mm: 35.0,
            through_all: false,
            counterbore_dia_mm: 0.0,
            counterbore_depth_mm: 0.0,
            thread_designation: None,
            countersink_dia_mm: 0.0,
            countersink_angle_deg: 90.0,
            modeled_thread_3d: false,
        },
    );
    let rotor_path = ws.path().join("balanceable_rotor.hcad");
    rotor_doc
        .save_to_file(&rotor_path)
        .expect("save balanceable_rotor.hcad");

    let mut sess = AgentSession::default().with_workspace_root(Some(ws.path().to_path_buf()));
    assert!(
        !sess
            .call_tool("cad_open", &json!({ "path": "balanceable_rotor.hcad" }))
            .is_error
    );
    let feat_before = sess.doc.features.len();
    let preview = sess.call_tool(
        "cad_optimize_part",
        &json!({
            "action": "auto_balance",
            "rpm": 6000.0,
            "axis": "Y",
            "target_grade": "G2_5",
            "max_hole_depth_mm": 45.0,
            "require_confirmation": true
        }),
    );
    assert!(!preview.is_error, "{}", preview.payload);
    assert_eq!(preview.payload["ok"], true, "{}", preview.payload);
    assert_eq!(
        preview.payload["target_achieved"], true,
        "{}",
        preview.payload
    );
    assert_eq!(preview.payload["committed"], false);
    assert_eq!(preview.payload["confirmation_required"], true);
    assert_eq!(sess.doc.features.len(), feat_before);

    // 3. Verified positive control via CLI on balanceable_rotor -> ok=true, target_achieved=true, PASS, exit 0, writes --out!
    let out_pass = run_cli(
        &[
            "optimize",
            "balanceable_rotor.hcad",
            "auto-balance",
            "--rpm",
            "6000",
            "--axis",
            "Y",
            "--target-grade",
            "G2_5",
            "--max-depth",
            "45",
            "--out",
            "balanced_ok.hcad",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        out_pass.status.success(),
        "Achievable G2.5 auto-balance must exit 0: {}",
        String::from_utf8_lossy(&out_pass.stdout)
    );
    let j_pass = parse_stdout_json(&out_pass);
    assert_eq!(j_pass["ok"], true, "{j_pass}");
    assert_eq!(j_pass["target_achieved"], true, "{j_pass}");
    assert_eq!(j_pass["verify_clean"], true, "{j_pass}");
    assert_eq!(j_pass["overall_verdict"], "PASS", "{j_pass}");
    assert_eq!(j_pass["committed"], true, "{j_pass}");
    assert!(ws.path().join("balanced_ok.hcad").is_file());
}

#[test]
fn bug08_topology_untruncated_and_authoritative_edge_counts_consistent() {
    let ws = TempWorkspace::new("bug08_topology");
    let ws_str = ws.path().to_string_lossy().to_string();
    ws.copy_example("spannflansch_dn110.hcad", "dn110.hcad");
    ws.copy_example("futterkoerper_toplus_mini_65_evo_pro.hcad", "futter.hcad");

    // 1. Complex >64-face part (`futter.hcad`, 458 faces): default topology returns FULL list (NO silent 64 cap!)
    let out_topo = run_cli(
        &["topology", "futter.hcad", "--workspace-root", &ws_str],
        ws.path(),
    );
    assert!(out_topo.status.success());
    let jt = parse_stdout_json(&out_topo);
    let total_faces = jt["total_faces"].as_u64().expect("total_faces");
    let total_edges = jt["total_edges"].as_u64().expect("total_edges");
    assert!(
        total_faces > 64,
        "expected complex >64-face part, got {total_faces}"
    );
    assert_eq!(jt["truncated"], false, "{jt}");
    assert_eq!(jt["faces_truncated"], false, "{jt}");
    assert_eq!(jt["edges_truncated"], false, "{jt}");
    assert_eq!(jt["matched_faces"], total_faces);
    assert_eq!(jt["returned_faces"], total_faces);
    assert_eq!(
        jt["faces"].as_array().map(Vec::len),
        Some(total_faces as usize)
    );
    let sel_edges = jt["selectable_edges"].as_u64().expect("selectable_edges");
    assert_eq!(jt["matched_edges"], sel_edges);
    assert_eq!(jt["returned_edges"], sel_edges);
    assert_eq!(
        jt["edges"].as_array().map(Vec::len),
        Some(sel_edges as usize)
    );

    // 2. Explicit --limit 20 explicitly marks truncated=true and reports full totals!
    let out_lim = run_cli(
        &[
            "topology",
            "futter.hcad",
            "--limit",
            "20",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(out_lim.status.success());
    let jl = parse_stdout_json(&out_lim);
    assert_eq!(jl["total_faces"], total_faces);
    assert_eq!(jl["matched_faces"], total_faces);
    assert_eq!(jl["returned_faces"], 20);
    assert_eq!(jl["faces"].as_array().map(Vec::len), Some(20));
    assert_eq!(jl["returned_edges"], 20);
    assert_eq!(jl["edges"].as_array().map(Vec::len), Some(20));
    assert_eq!(jl["truncated"], true);
    assert_eq!(jl["faces_truncated"], true);
    assert_eq!(jl["edges_truncated"], true);

    // 3. Single authoritative edge_count / face_count across topology, inspect, and verify (ZERO contradictions!)
    let out_ins_f = run_cli(
        &["inspect", "futter.hcad", "--workspace-root", &ws_str],
        ws.path(),
    );
    assert!(out_ins_f.status.success());
    let jif = parse_stdout_json(&out_ins_f);
    assert_eq!(jif["mass_properties"]["face_count"], total_faces);
    assert_eq!(jif["geometry_audit"]["face_count"], total_faces);
    assert_eq!(jif["mass_properties"]["edge_count"], total_edges);
    assert_eq!(jif["geometry_audit"]["edge_count"], total_edges);
    let last_ft_edges = jif["feature_timings"]
        .as_array()
        .and_then(|a| a.last())
        .and_then(|t| t.get("edge_count"))
        .and_then(Value::as_u64);
    assert_eq!(last_ft_edges, Some(total_edges));

    // Also verify on DN110 (25 faces, 61 authoritative B-Rep edges across inspect, topology, verify!)
    let jtd = parse_stdout_json(&run_cli(
        &["topology", "dn110.hcad", "--workspace-root", &ws_str],
        ws.path(),
    ));
    let jid = parse_stdout_json(&run_cli(
        &["inspect", "dn110.hcad", "--workspace-root", &ws_str],
        ws.path(),
    ));
    let jvd = parse_stdout_json(&run_cli(
        &["verify", "dn110.hcad", "--workspace-root", &ws_str],
        ws.path(),
    ));
    assert_eq!(jtd["total_edges"], 61);
    assert_eq!(jid["mass_properties"]["edge_count"], 61);
    assert_eq!(jid["geometry_audit"]["edge_count"], 61);
    assert_eq!(jvd["edge_count"], 61);
    assert_eq!(jtd["total_faces"], 25);
    assert_eq!(jid["mass_properties"]["face_count"], 25);
    assert_eq!(jvd["face_count"], 25);
}

#[test]
fn bug09_hmac_key_id_without_secret_fails_closed_cli_and_session() {
    let ws = TempWorkspace::new("bug09_hmac");
    let ws_str = ws.path().to_string_lossy().to_string();
    ws.copy_example("spannflansch_dn110.hcad", "dn110.hcad");

    // 1. CLI --hmac-key-id alone WITHOUT --hmac-secret-env -> exit 1, ok=false!
    let out_alone = run_cli(
        &[
            "verify",
            "dn110.hcad",
            "--evidence-graph",
            "--hmac-key-id",
            "my-audit-key",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        !out_alone.status.success(),
        "--hmac-key-id without --hmac-secret-env MUST exit 1: {}",
        String::from_utf8_lossy(&out_alone.stdout)
    );
    let j_alone = parse_stdout_json(&out_alone);
    assert_eq!(j_alone["ok"], false, "{j_alone}");
    assert!(j_alone["error"]
        .as_str()
        .is_some_and(|e| e.contains("--hmac-secret-env")));

    // 2. CLI --hmac-key-id with unset/empty env var -> exit 1, ok=false!
    let out_missing_env = run_cli(
        &[
            "verify",
            "dn110.hcad",
            "--evidence-graph",
            "--hmac-key-id",
            "my-audit-key",
            "--hmac-secret-env",
            "HAINBUCH_C19C7_UNSET_SECRET_XYZ",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(!out_missing_env.status.success());
    assert_eq!(parse_stdout_json(&out_missing_env)["ok"], false);

    let out_empty_env = run_cli_with_env(
        &[
            "verify",
            "dn110.hcad",
            "--evidence-graph",
            "--hmac-key-id",
            "my-audit-key",
            "--hmac-secret-env",
            "HAINBUCH_C19C7_EMPTY_SECRET",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
        "HAINBUCH_C19C7_EMPTY_SECRET",
        "   ",
    );
    assert!(!out_empty_env.status.success());
    assert_eq!(parse_stdout_json(&out_empty_env)["ok"], false);

    // 3. Direct AgentSession call with hmac_key_id alone -> is_error=true, ok=false!
    let mut sess = AgentSession::default().with_workspace_root(Some(ws.path().to_path_buf()));
    assert!(
        !sess
            .call_tool("cad_open", &json!({ "path": "dn110.hcad" }))
            .is_error
    );
    let sess_res = sess.call_tool(
        "cad_verify_engineering",
        &json!({
            "build_evidence_graph": true,
            "hmac_key_id": "my-audit-key"
        }),
    );
    assert!(sess_res.is_error, "{}", sess_res.payload);
    assert_eq!(sess_res.payload["ok"], false);

    // 4. Positive control: --hmac-key-id + valid 16+ byte env var -> PASS, exit 0, signature populated!
    let out_signed = run_cli_with_env(
        &[
            "verify",
            "dn110.hcad",
            "--evidence-graph",
            "--hmac-key-id",
            "my-audit-key",
            "--hmac-secret-env",
            "HAINBUCH_C19C7_VALID_SECRET",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
        "HAINBUCH_C19C7_VALID_SECRET",
        "0123456789abcdef_valid_hmac_secret",
    );
    assert!(
        out_signed.status.success(),
        "valid HMAC signing must exit 0: {}",
        String::from_utf8_lossy(&out_signed.stdout)
    );
    let j_signed = parse_stdout_json(&out_signed);
    assert_eq!(j_signed["ok"], true, "{j_signed}");
    assert_eq!(j_signed["overall_verdict"], "PASS", "{j_signed}");
    assert_eq!(
        j_signed["evidence_graph"]["signature_key_id"], "my-audit-key",
        "{j_signed}"
    );
    assert!(
        j_signed["evidence_graph"]["certificate_hmac_sha256"]
            .as_str()
            .is_some_and(|s| s.len() == 64),
        "expected 64-char hex HMAC signature: {j_signed}"
    );
}

#[test]
fn bug10_heuristic_dn110_bores_never_emitted_as_verified_threads() {
    let ws = TempWorkspace::new("bug10_threads");
    let ws_str = ws.path().to_string_lossy().to_string();
    ws.copy_example("spannflansch_dn110.hcad", "dn110.hcad");

    // 1. inspect, topology, dfm: authoritative_thread_count == 0, every heuristic entry explicitly unverified & inferred!
    for sub in ["inspect", "topology", "dfm"] {
        let out = run_cli(&[sub, "dn110.hcad", "--workspace-root", &ws_str], ws.path());
        assert!(out.status.success(), "{sub} failed");
        let j = parse_stdout_json(&out);
        assert_eq!(
            j["authoritative_thread_count"], 0,
            "{sub} must report 0 authoritative threads on smooth Ø10.5 DN110 bores: {j}"
        );
        assert_eq!(
            j["authoritative_threads"].as_array().map(Vec::len),
            Some(0),
            "{sub} authoritative_threads must be empty"
        );
        let hints = j["inferred_thread_hints"]
            .as_array()
            .expect("inferred_thread_hints array");
        assert_eq!(hints.len(), 6, "{sub} should expose 6 Ø10.5 hints");
        for t in hints {
            assert_eq!(
                t["verified"], false,
                "{sub} hint must have verified=false: {t}"
            );
            assert_eq!(
                t["is_authoritative"], false,
                "{sub} hint must have is_authoritative=false: {t}"
            );
            assert_eq!(
                t["inferred"], true,
                "{sub} hint must have inferred=true: {t}"
            );
        }
        for t in j["detected_threads"]
            .as_array()
            .expect("detected_threads array")
        {
            assert_eq!(
                t["verified"], false,
                "{sub} detected_threads item must be verified=false: {t}"
            );
            assert_eq!(t["is_authoritative"], false);
            assert_eq!(t["inferred"], true);
        }
    }

    // 2. featureworks: threads == [] and thread_count == 0 (never lists smooth bores as real threads!),
    //    separately exposing inferred_thread_hints (6) with verified=false, inferred=true!
    let out_fw = run_cli(
        &["featureworks", "dn110.hcad", "--workspace-root", &ws_str],
        ws.path(),
    );
    assert!(out_fw.status.success());
    let jfw = parse_stdout_json(&out_fw);
    assert_eq!(jfw["thread_count"], 0, "{jfw}");
    assert_eq!(jfw["authoritative_thread_count"], 0, "{jfw}");
    assert_eq!(jfw["threads"].as_array().map(Vec::len), Some(0), "{jfw}");
    assert_eq!(jfw["inferred_thread_hint_count"], 6, "{jfw}");
    for t in jfw["inferred_thread_hints"].as_array().expect("hints") {
        assert_eq!(t["verified"], false);
        assert_eq!(t["is_authoritative"], false);
        assert_eq!(t["inferred"], true);
    }

    // 3. verify: authoritative_thread_count == 0, inferred_thread_hint_count == 6
    let out_ver = run_cli(
        &["verify", "dn110.hcad", "--workspace-root", &ws_str],
        ws.path(),
    );
    assert!(out_ver.status.success());
    let jv = parse_stdout_json(&out_ver);
    assert_eq!(jv["authoritative_thread_count"], 0, "{jv}");
    assert_eq!(jv["inferred_thread_hint_count"], 6, "{jv}");
}

#[test]
fn bug11_fanuc_nc_emits_g98_g99_and_modal_validator_rejects_missing_return_plane() {
    let ws = TempWorkspace::new("bug11_fanuc");
    let ws_str = ws.path().to_string_lossy().to_string();
    ws.copy_example("spannflansch_dn110.hcad", "dn110.hcad");

    // 1. Real CLI Fanuc CAM export on DN110 -> emits G98/G99 (> 0 occurrences), 0 modal errors, exit 0!
    let out_cam = run_cli(
        &[
            "cam",
            "dn110.hcad",
            "--controller",
            "fanuc",
            "--out",
            "dn110_fanuc.nc",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        out_cam.status.success(),
        "Fanuc CAM on DN110 must succeed: {}",
        String::from_utf8_lossy(&out_cam.stdout)
    );
    let jcam = parse_stdout_json(&out_cam);
    assert_eq!(jcam["ok"], true, "{jcam}");
    assert_eq!(jcam["export_allowed"], true, "{jcam}");
    assert_eq!(jcam["file_written"], true, "{jcam}");
    assert_eq!(
        jcam["safety_report"]["controller_modal_errors"]
            .as_array()
            .map(Vec::len),
        Some(0),
        "{jcam}"
    );
    let nc = std::fs::read_to_string(ws.path().join("dn110_fanuc.nc")).expect("read nc");
    let g98_g99 = nc.matches("G98").count() + nc.matches("G99").count();
    assert!(
        g98_g99 > 0,
        "Fanuc NC MUST contain G98 or G99 return-plane codes, found 0"
    );

    // 2. Validator strictly rejects canned drilling cycle missing G98/G99
    let missing_g98_g99 = "%\nO1001\nG90 G17 G40 G49 G80 G21 G94 G97 G54\nT04 M06\nG43 H04 Z50.000\nS1500 M03\nG83 X10.000 Y0.000 Z-10.000 R2.000 Q4.0 F200\nG80\nM30\n%\n";
    let errs = hainbuch_core::cam::validate_controller_modal_states(
        missing_g98_g99,
        hainbuch_core::cam::PostProcessor::IsoFanuc,
    );
    assert!(
        errs.iter().any(|e| e.contains("G98") && e.contains("G99")),
        "validator must reject missing G98/G99: {errs:?}"
    );
}

#[test]
fn bug12_iges_export_and_import_honestly_report_feature_hole_thread_pmi_loss() {
    let ws = TempWorkspace::new("bug12_iges");
    let ws_str = ws.path().to_string_lossy().to_string();
    ws.copy_example("spannflansch_dn110.hcad", "dn110.hcad");

    // 1. Export 11-feature parametric DN110 to .igs -> explicit lossy_neutral_format, feature counts & warnings!
    let out_exp = run_cli(
        &[
            "export",
            "dn110.hcad",
            "dn110.igs",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        out_exp.status.success(),
        "IGES export failed: {}",
        String::from_utf8_lossy(&out_exp.stdout)
    );
    let je = parse_stdout_json(&out_exp);
    assert_eq!(je["ok"], true, "{je}");
    assert_eq!(je["lossy_neutral_format"], true, "{je}");
    assert_eq!(je["preserves_parametric_features"], false, "{je}");
    assert_eq!(je["preserves_analytic_surfaces"], false, "{je}");
    assert_eq!(je["preserves_threads_and_pmi"], false, "{je}");
    assert_eq!(je["preserves_material"], false, "{je}");
    let orig_feats = je["original_feature_count"]
        .as_u64()
        .expect("original_feature_count");
    assert!(orig_feats >= 9, "DN110 has >= 9 features, got {orig_feats}");
    assert_eq!(je["resulting_feature_count"], 1, "{je}");
    assert_eq!(je["dropped_parametric_features"], orig_feats - 1, "{je}");
    let exp_warnings = je["warnings"].as_array().expect("export warnings array");
    assert!(!exp_warnings.is_empty(), "{je}");
    assert!(
        exp_warnings
            .iter()
            .filter_map(Value::as_str)
            .any(|w| w.contains("IGES") && w.contains("Bohrungen") && w.contains("PMI")),
        "IGES export warnings must explain hole/thread/PMI loss: {exp_warnings:?}"
    );

    // 2. Inspect reimported .igs -> explicit lossy_neutral_format=true, non-empty warnings & Warning diagnostic!
    let out_imp = run_cli(
        &["inspect", "dn110.igs", "--workspace-root", &ws_str],
        ws.path(),
    );
    assert!(
        out_imp.status.success(),
        "IGES inspect failed: {}",
        String::from_utf8_lossy(&out_imp.stdout)
    );
    let ji = parse_stdout_json(&out_imp);
    assert_eq!(ji["lossy_neutral_format"], true, "{ji}");
    assert_eq!(
        ji["interchange_loss_report"]["lossy_neutral_format"], true,
        "{ji}"
    );
    let imp_warnings = ji["warnings"].as_array().expect("import warnings array");
    assert!(!imp_warnings.is_empty(), "{ji}");
    assert!(
        imp_warnings
            .iter()
            .filter_map(Value::as_str)
            .any(|w| w.contains("IGES")),
        "IGES import warnings must mention IGES: {imp_warnings:?}"
    );
    assert!(
        ji["diagnostics"]
            .as_array()
            .is_some_and(|ds| ds.iter().any(|d| d["severity"] == "Warning"
                && d["message"].as_str().is_some_and(|m| m.contains("IGES")))),
        "IGES inspect diagnostics must include explicit Warning: {}",
        ji["diagnostics"]
    );
}

#[test]
fn bug20_all_six_cli_honesty_and_consistency_fixes() {
    let ws = TempWorkspace::new("bug20_cli_honesty");
    let ws_str = ws.path().to_string_lossy().to_string();
    ws.copy_example("spannflansch_dn110.hcad", "dn110.hcad");

    // 1. `new datei.xyz` MUST fail closed (exit 1, ok=false, 0 files written); `.hcad`/`.hcproj` succeed!
    let out_xyz = run_cli(
        &["new", "datei.xyz", "--workspace-root", &ws_str],
        ws.path(),
    );
    assert!(
        !out_xyz.status.success(),
        "new datei.xyz MUST exit 1: {}",
        String::from_utf8_lossy(&out_xyz.stdout)
    );
    let j_xyz = parse_stdout_json(&out_xyz);
    assert_eq!(j_xyz["ok"], false, "{j_xyz}");
    assert_eq!(j_xyz["details"]["file_written"], false, "{j_xyz}");
    assert!(
        !ws.path().join("datei.xyz").exists(),
        "datei.xyz must NOT be written"
    );

    let out_noext = run_cli(
        &["new", "no_extension_file", "--workspace-root", &ws_str],
        ws.path(),
    );
    assert!(!out_noext.status.success());
    assert!(!ws.path().join("no_extension_file").exists());

    assert!(run_cli(
        &["new", "ok_part.hcad", "--workspace-root", &ws_str],
        ws.path()
    )
    .status
    .success());
    assert!(ws.path().join("ok_part.hcad").is_file());
    assert!(run_cli(
        &["new", "ok_proj.hcproj", "--workspace-root", &ws_str],
        ws.path()
    )
    .status
    .success());
    assert!(ws.path().join("ok_proj.hcproj").is_file());

    // 2. `tolerance-scan <file> --samples 128` executes exact 128 samples (in both scan and monte_carlo_3d, plus 16 & 600!)
    let unannotated = hainbuch_core::PartDocument::sample_hainbuch_flange();
    unannotated
        .save_to_file(&ws.path().join("unannotated_flange.hcad"))
        .expect("save unannotated_flange.hcad");

    let j_ts_128 = parse_stdout_json(&run_cli(
        &[
            "tolerance-scan",
            "dn110.hcad",
            "--samples",
            "128",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    ));
    assert_eq!(j_ts_128["sample_count"], 128, "{j_ts_128}");
    assert_eq!(j_ts_128["pmi_bound_spec_count"], 0, "{j_ts_128}");

    let j_mc_128 = parse_stdout_json(&run_cli(
        &[
            "tolerance-scan",
            "unannotated_flange.hcad",
            "--mode",
            "monte_carlo_3d",
            "--samples",
            "128",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    ));
    assert_eq!(j_mc_128["sample_count"], 128, "{j_mc_128}");

    let j_ts_16 = parse_stdout_json(&run_cli(
        &[
            "tolerance-scan",
            "unannotated_flange.hcad",
            "--samples",
            "16",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    ));
    assert_eq!(j_ts_16["sample_count"], 16, "{j_ts_16}");

    // 3. `tolerance-scan` without bound PMI surfaces `using_exploratory_template_defaults: true`,
    //    `pmi_bound_spec_count: 0`, and explicit `exploratory_template_warning` (in both `scan` and `full`!)
    assert_eq!(
        j_ts_16["using_exploratory_template_defaults"], true,
        "{j_ts_16}"
    );
    assert_eq!(j_ts_16["pmi_bound_spec_count"], 0, "{j_ts_16}");
    assert!(
        j_ts_16["exploratory_template_warning"]
            .as_str()
            .is_some_and(|w| w
                .contains(hainbuch_core::tolerance_scan::TOLERANCE_SPEC_EXPLORATORY_DEFAULT_CODE)),
        "expected exploratory template warning banner: {j_ts_16}"
    );
    let j_full = parse_stdout_json(&run_cli(
        &[
            "tolerance-scan",
            "unannotated_flange.hcad",
            "--mode",
            "full",
            "--samples",
            "128",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    ));
    assert_eq!(j_full["sample_count"], 128, "{j_full}");
    assert_eq!(
        j_full["using_exploratory_template_defaults"], true,
        "{j_full}"
    );
    assert_eq!(j_full["pmi_bound_spec_count"], 0, "{j_full}");
    assert!(j_full["exploratory_template_warning"].as_str().is_some());

    // 4. `optimize ... tune --param UNKNOWN_PARAM=5` fails closed in BOTH CLI and AgentSession,
    //    listing valid parameter names!
    let out_unk = run_cli(
        &[
            "optimize",
            "dn110.hcad",
            "tune",
            "--param",
            "UNKNOWN_PARAM=5",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        !out_unk.status.success(),
        "optimize tune --param UNKNOWN_PARAM=5 MUST exit 1: {}",
        String::from_utf8_lossy(&out_unk.stdout)
    );
    let j_unk = parse_stdout_json(&out_unk);
    assert_eq!(j_unk["ok"], false, "{j_unk}");
    assert!(
        j_unk["details"]["valid_parameters"]
            .as_array()
            .is_some_and(|a| a.iter().any(|v| v == "Flansch_H")),
        "error must list valid parameter names: {j_unk}"
    );

    let mut sess = AgentSession::new_sample_flange();
    let sess_unk = sess.call_tool(
        "cad_optimize_part",
        &json!({
            "action": "tune_parameters",
            "parameters": { "UNKNOWN_PARAM": 5.0 }
        }),
    );
    assert!(sess_unk.is_error, "{}", sess_unk.payload);
    assert_eq!(sess_unk.payload["ok"], false);
    assert!(sess_unk.payload["details"]["valid_parameters"]
        .as_array()
        .is_some_and(|a| a.iter().any(|v| v == "Flansch_H")));

    // Positive control: known parameter succeeds
    let out_known = run_cli(
        &[
            "optimize",
            "dn110.hcad",
            "tune",
            "--param",
            "Flansch_H=20",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(out_known.status.success());
    assert_eq!(parse_stdout_json(&out_known)["ok"], true);

    // 5. `modal ... --campbell-only` returns operational_release_allowed=false,
    //    within_reduced_1d_operating_envelope=true, overall_verdict=NOT_VERIFIED, ok=false, exit 1!
    let out_cb = run_cli(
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
    assert!(!out_cb.status.success());
    let j_cb = parse_stdout_json(&out_cb);
    assert_eq!(j_cb["ok"], false, "{j_cb}");
    assert_eq!(j_cb["overall_verdict"], "NOT_VERIFIED", "{j_cb}");
    assert_eq!(j_cb["operational_release_allowed"], false, "{j_cb}");
    assert_eq!(j_cb["within_reduced_1d_operating_envelope"], true, "{j_cb}");

    // 6. `--version`, `-V`, and `--help` all use `hainbuch_core::version::display_version_long()` (single SSOT!)
    let expected_ver = format!(
        "hainbuch-cli {}",
        hainbuch_core::version::display_version_long()
    );
    assert_eq!(
        expected_ver,
        "hainbuch-cli 19.4.0 (Zyklus 19C11 / v19.25.16-Kandidat)"
    );
    for flag in ["--version", "-V"] {
        let out_v = run_cli(&[flag], ws.path());
        assert!(out_v.status.success(), "{flag} failed");
        assert_eq!(
            String::from_utf8_lossy(&out_v.stdout).trim(),
            expected_ver,
            "{flag} must match single-source hainbuch_core::version::display_version_long()"
        );
    }
    let out_h = run_cli(&["--help"], ws.path());
    assert!(out_h.status.success());
    let help_first_line = String::from_utf8_lossy(&out_h.stdout)
        .lines()
        .next()
        .unwrap_or("")
        .to_string();
    assert!(
        help_first_line.starts_with(&expected_ver),
        "--help header must start with '{expected_ver}', got '{help_first_line}'"
    );

    // Non-circular SSOT guard: hainbuch-cli.rs MUST NOT hardcode duplicate cycle/candidate literals!
    let cli_src = std::fs::read_to_string(
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("src/bin/hainbuch-cli.rs"),
    )
    .expect("read hainbuch-cli.rs");
    let cli_non_test = cli_src.split("#[cfg(test)]").next().unwrap_or(&cli_src);
    assert!(
        !cli_non_test.contains("19C7")
            && !cli_non_test.contains("19C8")
            && !cli_non_test.contains("19C9")
            && !cli_non_test.contains("19C10")
            && !cli_non_test.contains("19C11")
            && !cli_non_test.contains("v19.25."),
        "hainbuch-cli.rs must read version strictly from hainbuch_core::version (zero second constant!)"
    );
}
