//! Cycle 19B3 CLI / MCP / Batch Integration Lab:
//! - Package 1: Optimizer read-only default, immutable cryptographic plan binding, fail-closed
//!   confirmation matrix (stale/empty/duplicate/unknown/policy-0.50mm), Undo/Redo, `.hcad` reopen,
//!   STEP roundtrip, and live B-Rep/TNP/PMI face-ID validation (`face_id = 999999` -> `InvalidFaceId`).
//! - Package 2: Combined Modal + Campbell fail-closed verdict (`91,000 rpm` & `1e9 rpm`
//!   `OutOfPhysicalValidity`), explicit model provenance (`Continuum3DFea` vs
//!   `Reduced1DLumpedTimoshenkoShaftBearing`), frequency discrepancy honesty, single-mesh
//!   convergence honesty (`SingleMeshUnverified`, `release_bindable = false`), and static FEM
//!   physical usability (`1e9 N` -> `FAIL` vs small-strain elastic positive controls).
//! - Package 3: Strict shared FEM/Modal/DFM input parsers across CLI/MCP/Batch (exact Batch case
//!   `grid_resolution=1, fixed_side="botom", load_side="tp"`), honest external CCX execution probe
//!   (fake `ccx` printing `"This is Version 2.20"` -> `ExecutionProbeFailed` vs live `ccx`),
//!   DFM blocking overall verdict decoupled from advisory score (`min_wall = 4.0` on DN110), and
//!   Addendum `#522` (`5` annotated / `4` checked `DrawingOnly` PMI gate).

use hainbuch_agent::{AgentSession, McpServer};
use hainbuch_core::tolerance_scan::ToleranceCategory;
use hainbuch_core::{FaceSignature, PartDocument};
use serde_json::{json, Value};
use std::path::{Path, PathBuf};
use std::process::{Command, Output};
use std::sync::atomic::{AtomicU64, Ordering};

static C19B3_COUNTER: AtomicU64 = AtomicU64::new(0);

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
        let n = C19B3_COUNTER.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "hainbuch_c19b3_cli_lab_{label}_{}_{}",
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

fn run_cli_with_env(args: &[&str], cwd: &Path, env_pairs: &[(&str, &str)]) -> Output {
    let mut cmd = Command::new(cli_bin());
    cmd.args(args)
        .current_dir(cwd)
        .env_remove("HAINBUCH_WORKSPACE_ROOT");
    for &(k, v) in env_pairs {
        cmd.env(k, v);
    }
    cmd.output().expect("spawn hainbuch-cli subprocess")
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

fn mcp_call_json(srv: &mut McpServer, id: u64, tool: &str, args: Value) -> (bool, Value) {
    let resp = srv
        .handle_message(&json!({
            "jsonrpc": "2.0",
            "id": id,
            "method": "tools/call",
            "params": { "name": tool, "arguments": args }
        }))
        .expect("mcp response");
    let is_error = resp["result"]["isError"].as_bool().unwrap_or(true);
    let text = resp["result"]["content"][0]["text"]
        .as_str()
        .expect("mcp content text");
    let payload: Value = serde_json::from_str(text).expect("parse mcp json text");
    (is_error, payload)
}

fn build_bound_dn110_part(candidate_wider_tol_mm: f64) -> (PartDocument, u32) {
    let mut doc = PartDocument::load_from_file(&dn110_example_path()).expect("load DN110");
    let build = doc.rebuild(0.25);
    let planar_face = build
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar)
        .expect("planar face on DN110");
    let fid = planar_face.id;
    let tnp_key = build.tnp_registry.face_id_to_key.get(&fid).cloned();
    let sig = Some(FaceSignature::from(planar_face));
    let valid_feature_id = doc.features.first().map(|f| f.id);
    doc.bind_pmi_dimension_tolerance(
        "spec:dn110_pocket_c19b3",
        Some("case:c19b3_opt".into()),
        "Freistasche Breite",
        ToleranceCategory::NonFunctionalPocket,
        18.0,
        -0.005,
        0.005,
        Some(candidate_wider_tol_mm),
        None,
        valid_feature_id,
        Some(fid),
        tnp_key,
        sig,
        "Cycle 19B3 CAD-bound PMI tolerance",
    );
    (doc, fid)
}

#[test]
fn t1_optimizer_readonly_default_plan_binding_undo_reopen_step_and_live_face_id_validation() {
    let ws = TempWorkspace::new("opt_plan_faceid");
    let ws_str = ws.path().to_string_lossy().to_string();

    // Build a CAD-bound DN110 part (safe candidate 0.010 -> 0.020 mm) and an unsafe 0.50 mm part
    let (safe_doc, live_face_id) = build_bound_dn110_part(0.020);
    let safe_path = ws.path().join("dn110_bound_safe.hcad");
    safe_doc.save_to_file(&safe_path).expect("save safe part");

    let (unsafe_doc, _) = build_bound_dn110_part(0.500);
    let unsafe_path = ws.path().join("dn110_bound_unsafe_050.hcad");
    unsafe_doc
        .save_to_file(&unsafe_path)
        .expect("save unsafe 0.50 mm part");

    // 1. Default CLI `optimize <file> apply-tolerances` WITHOUT `--confirm-spec`:
    //    - WITH `--out` (no `--dry-run`): MUST stay read-only, NEVER overwrite `--out` sentinel,
    //      AND fail closed (exit 1, ok=false, persisted_to_disk=false, saved_to=null) so the caller
    //      is NEVER misled into thinking `--out` was written!
    //    - WITHOUT `--out`: read-only preview exits 0 with ok=true and persisted_to_disk=false.
    let sent_ro = ws.write_sentinel("sentinel_readonly.hcad", b"READONLY_SENTINEL_INTACT");
    let ro_out = run_cli(
        &[
            "optimize",
            "dn110_bound_safe.hcad",
            "apply-tolerances",
            "--samples",
            "64",
            "--seed",
            "42",
            "--out",
            "sentinel_readonly.hcad",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        !ro_out.status.success(),
        "unconfirmed apply-tolerances with --out (without --dry-run) must fail closed (exit 1): {}",
        String::from_utf8_lossy(&ro_out.stdout)
    );
    let ro_j = parse_stdout_json(&ro_out);
    assert_eq!(ro_j["ok"], false);
    assert_eq!(ro_j["applied"], false);
    assert_eq!(ro_j["committed"], false);
    assert_eq!(ro_j["persisted_to_disk"], false);
    assert!(ro_j["saved_to"].is_null());
    assert_eq!(ro_j["read_only_preview"], true);
    let plan_fp = ro_j["plan_fingerprint_sha256"]
        .as_str()
        .expect("64-char plan_fingerprint_sha256")
        .to_string();
    assert_eq!(plan_fp.len(), 64);
    assert_eq!(
        std::fs::read(&sent_ro).unwrap(),
        b"READONLY_SENTINEL_INTACT",
        "default unconfirmed CLI optimize must NOT overwrite sentinel"
    );

    let ro_preview_no_out = run_cli(
        &[
            "optimize",
            "dn110_bound_safe.hcad",
            "apply-tolerances",
            "--samples",
            "64",
            "--seed",
            "42",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        ro_preview_no_out.status.success(),
        "read-only preview without --out should exit 0: {}",
        String::from_utf8_lossy(&ro_preview_no_out.stdout)
    );
    let ro_prev_j = parse_stdout_json(&ro_preview_no_out);
    assert_eq!(ro_prev_j["ok"], true);
    assert_eq!(ro_prev_j["persisted_to_disk"], false);
    assert!(ro_prev_j["saved_to"].is_null());
    assert_eq!(ro_prev_j["read_only_preview"], true);

    // 2. Reject duplicate, unknown, stale fingerprint, and unsafe 0.50 mm policy violation fail-closed
    //    with non-zero CLI exit and untouched sentinel!
    let sent_rej = ws.write_sentinel("sentinel_rejected.hcad", b"REJECTED_SENTINEL_INTACT");

    let dup_out = run_cli(
        &[
            "optimize",
            "dn110_bound_safe.hcad",
            "apply-tolerances",
            "--confirm-spec",
            "spec:dn110_pocket_c19b3",
            "--confirm-spec",
            "spec:dn110_pocket_c19b3",
            "--plan-fingerprint",
            &plan_fp,
            "--out",
            "sentinel_rejected.hcad",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        !dup_out.status.success(),
        "duplicate --confirm-spec must fail closed"
    );
    assert_eq!(
        std::fs::read(&sent_rej).unwrap(),
        b"REJECTED_SENTINEL_INTACT"
    );

    let unk_out = run_cli(
        &[
            "optimize",
            "dn110_bound_safe.hcad",
            "apply-tolerances",
            "--confirm-spec",
            "spec:nonexistent_id",
            "--plan-fingerprint",
            &plan_fp,
            "--samples",
            "64",
            "--seed",
            "42",
            "--out",
            "sentinel_rejected.hcad",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        !unk_out.status.success(),
        "unknown --confirm-spec must fail closed"
    );
    assert_eq!(
        std::fs::read(&sent_rej).unwrap(),
        b"REJECTED_SENTINEL_INTACT"
    );

    let stale_fp = "0".repeat(64);
    let stale_out = run_cli(
        &[
            "optimize",
            "dn110_bound_safe.hcad",
            "apply-tolerances",
            "--confirm-spec",
            "spec:dn110_pocket_c19b3",
            "--plan-fingerprint",
            &stale_fp,
            "--samples",
            "64",
            "--seed",
            "42",
            "--out",
            "sentinel_rejected.hcad",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        !stale_out.status.success(),
        "stale --plan-fingerprint must fail closed"
    );
    let stale_j = parse_stdout_json(&stale_out);
    assert!(
        stale_j["error"]
            .as_str()
            .unwrap_or("")
            .contains("PLAN_FINGERPRINT_MISMATCH"),
        "expected PLAN_FINGERPRINT_MISMATCH: {stale_j}"
    );
    assert_eq!(
        std::fs::read(&sent_rej).unwrap(),
        b"REJECTED_SENTINEL_INTACT"
    );

    // Unsafe 0.50 mm policy violation (exceeds max_non_functional_pocket_mm = 0.250 & ratio > 6x)
    let unsafe_out = run_cli(
        &[
            "optimize",
            "dn110_bound_unsafe_050.hcad",
            "apply-tolerances",
            "--confirm-spec",
            "spec:dn110_pocket_c19b3",
            "--samples",
            "64",
            "--seed",
            "42",
            "--out",
            "sentinel_rejected.hcad",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        !unsafe_out.status.success(),
        "unsafe 0.50 mm policy-violating candidate must fail closed"
    );
    let unsafe_j = parse_stdout_json(&unsafe_out);
    assert!(
        !unsafe_j["details"]["tolerance_plan"]["blocked_ambiguous_items"]
            .as_array()
            .unwrap_or(&Vec::new())
            .is_empty(),
        "0.50 mm candidate must be recorded in blocked_ambiguous_items: {unsafe_j}"
    );
    assert_eq!(
        std::fs::read(&sent_rej).unwrap(),
        b"REJECTED_SENTINEL_INTACT"
    );

    // 2b. Functional EndstopFlatness/Plananschlag negative control on CLI: validly bound functional
    //     datum face must NEVER be loosened even with explicit --confirm-spec (0 mutation, sentinel untouched!)
    let mut functional_doc = PartDocument::sample_hainbuch_flange();
    let f_build = functional_doc.rebuild(0.25);
    let f_planar = f_build
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar)
        .expect("planar face on sample_hainbuch_flange");
    let f_fid = f_planar.id;
    let f_tnp = f_build.tnp_registry.face_id_to_key.get(&f_fid).cloned();
    let f_sig = Some(FaceSignature::from(f_planar));
    let f_feat = functional_doc.features.first().map(|f| f.id);
    functional_doc.bind_pmi_gdt_tolerance(
        "spec:endstop_flatness_functional_cli_neg",
        Some("case:c19b3_functional_neg".into()),
        "Plananschlag Ebenheit",
        ToleranceCategory::EndstopFlatness,
        hainbuch_core::drawing::GdtSymbol::Flatness,
        0.005,
        "",
        Some(0.015),
        f_feat,
        Some(f_fid),
        f_tnp,
        f_sig,
        "Functional EndstopFlatness CLI negative control",
    );
    let func_path = ws.path().join("flange_functional_endstop.hcad");
    functional_doc
        .save_to_file(&func_path)
        .expect("save functional endstop part");
    let func_out = run_cli(
        &[
            "optimize",
            "flange_functional_endstop.hcad",
            "apply-tolerances",
            "--confirm-spec",
            "spec:endstop_flatness_functional_cli_neg",
            "--samples",
            "48",
            "--seed",
            "42",
            "--out",
            "sentinel_rejected.hcad",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        !func_out.status.success(),
        "functional EndstopFlatness loosening must fail closed on CLI"
    );
    let func_j = parse_stdout_json(&func_out);
    assert_eq!(
        func_j["details"]["tolerance_plan"]["proposed_changes"]
            .as_array()
            .map(Vec::len),
        Some(0),
        "functional EndstopFlatness must have 0 loosening proposals: {func_j}"
    );
    assert_eq!(
        std::fs::read(&sent_rej).unwrap(),
        b"REJECTED_SENTINEL_INTACT"
    );

    // 3. Confirmed plan-bound CLI apply persists 0.010 -> 0.020 mm cleanly
    let ok_apply = run_cli(
        &[
            "optimize",
            "dn110_bound_safe.hcad",
            "apply-tolerances",
            "--confirm-spec",
            "spec:dn110_pocket_c19b3",
            "--plan-fingerprint",
            &plan_fp,
            "--samples",
            "64",
            "--seed",
            "42",
            "--out",
            "dn110_committed.hcad",
            "--json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        ok_apply.status.success(),
        "confirmed plan-bound CLI apply failed: {}",
        String::from_utf8_lossy(&ok_apply.stdout)
    );
    let ok_j = parse_stdout_json(&ok_apply);
    assert_eq!(ok_j["applied"], true);
    assert_eq!(ok_j["committed"], true);
    assert!(ws.path().join("dn110_committed.hcad").is_file());

    // 4. MCP & AgentSession checks: stale after model edit, unit/policy mismatch, empty list,
    //    confirmed commit, Undo/Redo, .hcad reopen, and STEP roundtrip!
    let mut sess = AgentSession::default().with_workspace_root(Some(ws.path().to_path_buf()));
    assert!(
        !sess
            .call_tool("cad_open", &json!({ "path": "dn110_bound_safe.hcad" }))
            .is_error
    );
    let prev = sess.call_tool(
        "cad_optimize_part",
        &json!({ "action": "apply_tolerances", "sample_count": 64, "halton_seed": 42 }),
    );
    assert!(!prev.is_error);
    assert_eq!(prev.payload["committed"], false);
    assert_eq!(prev.payload["applied"], false);
    let fp_before_edit = prev.payload["plan_fingerprint_sha256"]
        .as_str()
        .expect("fp")
        .to_string();

    // Unit mismatch & empty list must fail closed with 0 mutation
    let bad_unit = sess.call_tool(
        "cad_optimize_part",
        &json!({
            "action": "apply_tolerances",
            "unit_system": "inch",
            "confirmed_spec_ids": ["spec:dn110_pocket_c19b3"],
            "plan_fingerprint_sha256": fp_before_edit,
            "sample_count": 64,
            "halton_seed": 42
        }),
    );
    assert!(
        bad_unit.is_error,
        "unsupported unit_system must fail closed"
    );
    let empty_ids = sess.call_tool(
        "cad_optimize_part",
        &json!({
            "action": "apply_tolerances",
            "confirmed_spec_ids": [],
            "plan_fingerprint_sha256": fp_before_edit,
            "sample_count": 64,
            "halton_seed": 42
        }),
    );
    assert!(
        empty_ids.is_error,
        "empty confirmed_spec_ids must fail closed"
    );

    // Mutate geometry parameter after preview -> stale plan_fingerprint_sha256 MUST fail closed!
    assert!(
        !sess
            .call_tool(
                "cad_set_parameter",
                &json!({ "name": "Flansch_H", "expr": "19" })
            )
            .is_error
    );
    let stale_after_edit = sess.call_tool(
        "cad_optimize_part",
        &json!({
            "action": "apply_tolerances",
            "confirmed_spec_ids": ["spec:dn110_pocket_c19b3"],
            "plan_fingerprint_sha256": fp_before_edit,
            "sample_count": 64,
            "halton_seed": 42
        }),
    );
    assert!(
        stale_after_edit.is_error,
        "stale fingerprint after model change must fail closed: {}",
        stale_after_edit.payload
    );
    // Undo the parameter edit back to baseline, capture fresh fingerprint, commit, then test Undo/Redo + STEP!
    assert!(
        !sess
            .call_tool("cad_undo_redo", &json!({ "action": "undo" }))
            .is_error
    );
    let fresh_prev = sess.call_tool(
        "cad_optimize_part",
        &json!({ "action": "apply_tolerances", "dry_run": true, "sample_count": 64, "halton_seed": 42 }),
    );
    let fresh_fp = fresh_prev.payload["plan_fingerprint_sha256"]
        .as_str()
        .expect("fresh fp")
        .to_string();
    let commit = sess.call_tool(
        "cad_optimize_part",
        &json!({
            "action": "apply_tolerances",
            "confirmed_spec_ids": ["spec:dn110_pocket_c19b3"],
            "plan_fingerprint_sha256": fresh_fp,
            "sample_count": 64,
            "halton_seed": 42
        }),
    );
    assert!(
        !commit.is_error,
        "fresh confirmed apply failed: {}",
        commit.payload
    );
    assert_eq!(commit.payload["committed"], true);
    let tol_width = |s: &AgentSession| {
        s.doc.pmi_dimensions[0].upper_tol_si.unwrap()
            - s.doc.pmi_dimensions[0].lower_tol_si.unwrap()
    };
    assert!((tol_width(&sess) - 0.020).abs() < 1e-9);
    assert!(
        !sess
            .call_tool("cad_undo_redo", &json!({ "action": "undo" }))
            .is_error
    );
    assert!(
        (tol_width(&sess) - 0.010).abs() < 1e-9,
        "Undo must restore 0.010 mm"
    );
    assert!(
        !sess
            .call_tool("cad_undo_redo", &json!({ "action": "redo" }))
            .is_error
    );
    assert!(
        (tol_width(&sess) - 0.020).abs() < 1e-9,
        "Redo must restore 0.020 mm"
    );

    // Save/reopen + STEP roundtrip verification on committed model
    assert!(
        !sess
            .call_tool("cad_save", &json!({ "path": "reopen_check.hcad" }))
            .is_error
    );
    let mut reopened = AgentSession::default().with_workspace_root(Some(ws.path().to_path_buf()));
    assert!(
        !reopened
            .call_tool("cad_open", &json!({ "path": "reopen_check.hcad" }))
            .is_error
    );
    assert!((tol_width(&reopened) - 0.020).abs() < 1e-9);
    let step_ver = reopened.call_tool(
        "cad_verify_engineering",
        &json!({ "verify_step_roundtrip": true }),
    );
    assert!(
        !step_ver.is_error,
        "STEP roundtrip verify failed: {}",
        step_ver.payload
    );
    assert_eq!(
        step_ver.payload["overall_verdict"], "PASS",
        "{}",
        step_ver.payload
    );

    // 5. Live B-Rep/TNP/PMI Face-ID validation in cad_tolerance_scan:
    //    Negative: face_id = 999999 on DN110 (25 faces) -> NEVER bound (InvalidFaceId)!
    let bad_face_scan = reopened.call_tool(
        "cad_tolerance_scan",
        &json!({
            "mode": "scan",
            "sample_count": 48,
            "halton_seed": 7,
            "custom_tolerances": [{
                "spec_id": "spec:bogus_face_999999",
                "name": "Phantom Face 999999",
                "category": "NonFunctionalPocket",
                "unit": "mm",
                "current_tol": 0.01,
                "candidate_wider_tol": 0.02,
                "current_machining_process": "CNC",
                "candidate_machining_process": "CNC",
                "estimated_cost_saving_pct": 10.0,
                "provenance": "BoundPmiDimension",
                "binding_target": {
                    "face_id": 999999
                }
            }]
        }),
    );
    assert!(!bad_face_scan.is_error, "{}", bad_face_scan.payload);
    assert_eq!(
        bad_face_scan.payload["all_tolerances_bound"], false,
        "face_id=999999 on 25-face DN110 must NEVER be marked bound: {}",
        bad_face_scan.payload
    );
    assert_eq!(
        bad_face_scan.payload["target_binding_reports"][0]["status"], "InvalidFaceId",
        "expected InvalidFaceId status: {}",
        bad_face_scan.payload
    );

    //    Positive: real live B-Rep/TNP/PMI target on DN110 -> BoundVerified & all_tolerances_bound=true!
    let live_tnp_key = reopened
        .last_build
        .tnp_registry
        .face_id_to_key
        .get(&live_face_id)
        .cloned();
    let live_pmi_eid = reopened.doc.pmi_dimensions[0].step_entity_id;
    let good_face_scan = reopened.call_tool(
        "cad_tolerance_scan",
        &json!({
            "mode": "scan",
            "sample_count": 48,
            "halton_seed": 7,
            "custom_tolerances": [{
                "spec_id": "spec:dn110_live_face_bound",
                "name": "Live Bound DN110 Face",
                "category": "NonFunctionalPocket",
                "unit": "mm",
                "current_tol": 0.02,
                "candidate_wider_tol": 0.04,
                "current_machining_process": "CNC",
                "candidate_machining_process": "CNC",
                "estimated_cost_saving_pct": 10.0,
                "provenance": "BoundPmiDimension",
                "binding_target": {
                    "part_name": reopened.doc.name,
                    "face_id": live_face_id,
                    "tnp_face_key": live_tnp_key,
                    "pmi_dimension_entity_id": live_pmi_eid
                }
            }]
        }),
    );
    assert!(!good_face_scan.is_error, "{}", good_face_scan.payload);
    assert_eq!(
        good_face_scan.payload["all_tolerances_bound"], true,
        "{}",
        good_face_scan.payload
    );
    assert_eq!(
        good_face_scan.payload["target_binding_reports"][0]["status"], "BoundVerified",
        "live bound face {live_face_id} must report BoundVerified: {}",
        good_face_scan.payload
    );
}

#[test]
fn t2_combined_modal_campbell_physical_rpm_provenance_convergence_and_fem_physical_usability() {
    let ws = TempWorkspace::new("modal_campbell_fem");
    let ws_str = ws.path().to_string_lossy().to_string();
    ws.copy_dn110("dn110.hcad");

    // 1. Combined Modal + Campbell @ 91,000 rpm -> MUST fail closed (overall_verdict=FAIL, exit 1),
    //    surface BOTH model_provenance records, frequency_discrepancy, and SingleMeshUnverified!
    let out_91k = run_cli(
        &[
            "modal",
            "dn110.hcad",
            "--mesher",
            "hex8",
            "--res",
            "4",
            "--modes",
            "4",
            "--campbell",
            "--operating-rpm",
            "91000",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        !out_91k.status.success(),
        "combined Modal + Campbell at 91,000 rpm MUST exit non-zero"
    );
    let j91 = parse_stdout_json(&out_91k);
    assert_eq!(j91["ok"], false, "{j91}");
    assert_eq!(j91["overall_verdict"], "FAIL", "{j91}");
    assert_eq!(j91["release_bindable"], false, "{j91}");
    assert_eq!(j91["operational_release_allowed"], false, "{j91}");
    assert_eq!(
        j91["model_provenance"]["model_kind"], "3DContinuumFea",
        "{j91}"
    );
    assert_eq!(
        j91["campbell_diagram"]["model_provenance"]["model_kind"],
        "Reduced1DLumpedTimoshenkoShaftBearing",
        "{j91}"
    );
    assert_eq!(
        j91["campbell_diagram"]["model_provenance"]["not_equivalent_to_3d_continuum_modal"],
        true
    );
    assert_eq!(
        j91["convergence"]["status"], "SINGLE_MESH_UNVERIFIED",
        "{j91}"
    );
    assert_eq!(j91["convergence"]["converged"], false);
    assert_eq!(
        j91["frequency_discrepancy"]["models_are_not_equivalent"], true,
        "frequency_discrepancy must warn models are NOT equivalent: {j91}"
    );
    let modal_f1 = j91["frequency_discrepancy"]["modal_3d_first_mode_hz"]
        .as_f64()
        .unwrap_or(0.0);
    let cb_f1 = j91["frequency_discrepancy"]["campbell_1d_static_mode1_hz"]
        .as_f64()
        .unwrap_or(0.0);
    assert!(
        modal_f1 > 10_000.0 && cb_f1 > 500.0 && cb_f1 < 5_000.0,
        "expected distinct 3D continuum ({modal_f1} Hz) vs 1D shaft-bearing ({cb_f1} Hz)"
    );

    // 2. Unphysical 1e9 rpm -> OutOfPhysicalValidity, overall_verdict=FAIL, NEVER PASS, exit non-zero!
    let out_1e9 = run_cli(
        &[
            "modal",
            "dn110.hcad",
            "--campbell-only",
            "--operating-rpm",
            "1000000000",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        !out_1e9.status.success(),
        "Campbell at 1e9 rpm MUST exit non-zero"
    );
    let j1e9 = parse_stdout_json(&out_1e9);
    assert_eq!(j1e9["ok"], false, "{j1e9}");
    assert_eq!(j1e9["overall_verdict"], "FAIL", "{j1e9}");
    assert_eq!(j1e9["operational_release_allowed"], false, "{j1e9}");
    assert_eq!(
        j1e9["physical_validity"]["verdict"], "OUT_OF_PHYSICAL_VALIDITY",
        "{j1e9}"
    );

    // Combined Modal + Campbell @ 1e9 rpm in Batch -> aborts & leaves sentinel untouched!
    let sent_modal = ws.write_sentinel("sentinel_modal_1e9.hcad", b"MODAL_1E9_SENTINEL");
    ws.write_json(
        "batch_modal_1e9.json",
        &json!([
            { "tool": "cad_open", "args": { "path": "dn110.hcad" } },
            {
                "tool": "cad_modal_analysis",
                "args": {
                    "mesher": "hex8",
                    "grid_resolution": 4,
                    "num_modes": 4,
                    "include_campbell": true,
                    "operating_rpm": 1.0e9
                }
            },
            { "tool": "cad_save", "args": { "path": "sentinel_modal_1e9.hcad" } }
        ]),
    );
    let b_1e9 = run_cli(
        &["batch", "batch_modal_1e9.json", "--workspace-root", &ws_str],
        ws.path(),
    );
    assert!(
        !b_1e9.status.success(),
        "Batch modal+campbell 1e9 rpm must exit non-zero"
    );
    let jb1e9 = parse_stdout_json(&b_1e9);
    assert_eq!(jb1e9["overall_verdict"], "FAIL", "{jb1e9}");
    assert_eq!(jb1e9["steps_executed"], 2);
    assert_eq!(std::fs::read(&sent_modal).unwrap(), b"MODAL_1E9_SENTINEL");

    // 3. Standalone reduced-1D Campbell @ 8,000 rpm (Cycle 19C7 BUG #20):
    //    Physical envelope & reduced 1D operating envelope pass (`within_reduced_1d_operating_envelope=true`),
    //    but unvalidated standalone 1D Campbell MUST NOT grant operational release:
    //    `overall_verdict=NOT_VERIFIED`, `operational_release_allowed=false`, `ok=false`, exit 1!
    let out_8k = run_cli(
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
        !out_8k.status.success(),
        "standalone unvalidated reduced-1D Campbell at 8,000 rpm MUST exit non-zero: {}",
        String::from_utf8_lossy(&out_8k.stdout)
    );
    let j8k = parse_stdout_json(&out_8k);
    assert_eq!(j8k["ok"], false, "{j8k}");
    assert_eq!(j8k["transport_ok"], true, "{j8k}");
    assert_eq!(j8k["verified"], false, "{j8k}");
    assert_eq!(j8k["overall_verdict"], "NOT_VERIFIED", "{j8k}");
    assert_eq!(j8k["operational_release_allowed"], false, "{j8k}");
    assert_eq!(j8k["within_reduced_1d_operating_envelope"], true, "{j8k}");
    assert_eq!(
        j8k["physical_validity"]["verdict"],
        "VALID_WITHIN_PHYSICAL_ENVELOPE"
    );

    // 4. Static FEM unrealistic 1e9 N load on DN110 -> numerical_solve_converged=true vs
    //    physical_validity=FAIL_LARGE_DEFORMATION_INVALIDATES_LINEAR_THEORY, overall_verdict=FAIL,
    //    safety_release_allowed=false, CLI & Batch exit non-zero!
    let fem_1e9 = run_cli(
        &[
            "fem",
            "dn110.hcad",
            "--mesher",
            "hex8",
            "--res",
            "4",
            "--fy",
            "-1000000000",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        !fem_1e9.status.success(),
        "FEM under unrealistic 1e9 N load MUST exit non-zero"
    );
    let jf1e9 = parse_stdout_json(&fem_1e9);
    assert_eq!(jf1e9["ok"], false, "{jf1e9}");
    assert_eq!(jf1e9["numerical_solve_converged"], true, "{jf1e9}");
    assert_eq!(jf1e9["overall_verdict"], "FAIL", "{jf1e9}");
    assert_eq!(jf1e9["safety_release_allowed"], false, "{jf1e9}");
    assert_eq!(
        jf1e9["physical_validity"]["verdict"], "FAIL_LARGE_DEFORMATION_INVALIDATES_LINEAR_THEORY",
        "{jf1e9}"
    );
    assert_eq!(
        jf1e9["physical_validity"]["large_deformation_invalidates_linear_theory"],
        true
    );
    assert_eq!(jf1e9["physical_validity"]["yield_exceeded"], true);

    // Batch with unrealistic 1e9 N FEM aborts & leaves sentinel untouched
    let sent_fem = ws.write_sentinel("sentinel_fem_1e9.hcad", b"FEM_1E9_SENTINEL");
    ws.write_json(
        "batch_fem_1e9.json",
        &json!([
            { "tool": "cad_open", "args": { "path": "dn110.hcad" } },
            {
                "tool": "cad_run_fem",
                "args": {
                    "mesher": "hex8",
                    "grid_resolution": 4,
                    "force_n": [0.0, -1.0e9, 0.0]
                }
            },
            { "tool": "cad_save", "args": { "path": "sentinel_fem_1e9.hcad" } }
        ]),
    );
    let bf1e9 = run_cli(
        &["batch", "batch_fem_1e9.json", "--workspace-root", &ws_str],
        ws.path(),
    );
    assert!(
        !bf1e9.status.success(),
        "Batch unrealistic FEM must exit non-zero"
    );
    assert_eq!(std::fs::read(&sent_fem).unwrap(), b"FEM_1E9_SENTINEL");

    // 5. Legitimate small-strain elastic positive control on DN110 (Tet10 when Gmsh available)
    let require_gmsh = std::env::var("HAINBUCH_REQUIRE_GMSH").as_deref() == Ok("1");
    if hainbuch_core::fem::find_gmsh_binary().is_some() {
        let fem_pos = run_cli(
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
            fem_pos.status.success(),
            "legitimate small-strain Tet10 FEM must exit 0: {}",
            String::from_utf8_lossy(&fem_pos.stdout)
        );
        let jfpos = parse_stdout_json(&fem_pos);
        assert_eq!(jfpos["ok"], true, "{jfpos}");
        assert_eq!(jfpos["numerical_solve_converged"], true, "{jfpos}");
        assert_eq!(jfpos["overall_verdict"], "PASS", "{jfpos}");
        assert_eq!(jfpos["safety_release_allowed"], true, "{jfpos}");
        assert_eq!(
            jfpos["physical_validity"]["verdict"], "VALID_SMALL_STRAIN_WITHIN_YIELD",
            "{jfpos}"
        );
    } else {
        assert!(
            !require_gmsh,
            "HAINBUCH_REQUIRE_GMSH=1 set, but gmsh binary not found!"
        );
    }
}

#[test]
fn t3_strict_fem_modal_dfm_inputs_honest_ccx_probe_and_dfm_blocking_verdict() {
    let ws = TempWorkspace::new("strict_inputs_ccx_dfm");
    let ws_str = ws.path().to_string_lossy().to_string();
    ws.copy_dn110("dn110.hcad");

    // 1. Exact Batch negative case: grid_resolution=1, fixed_side="botom", load_side="tp"
    //    MUST fail closed with explicit error & non-zero exit (NEVER identical to 4/bottom/top!).
    ws.write_json(
        "batch_bad_fem_inputs.json",
        &json!([
            { "tool": "cad_open", "args": { "path": "dn110.hcad" } },
            {
                "tool": "cad_run_fem",
                "args": {
                    "mesher": "hex8",
                    "grid_resolution": 1,
                    "fixed_side": "botom",
                    "load_side": "tp",
                    "force_n": [0.0, -500.0, 0.0]
                }
            }
        ]),
    );
    let bad_batch = run_cli(
        &[
            "batch",
            "batch_bad_fem_inputs.json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        !bad_batch.status.success(),
        "Batch with grid_resolution=1, fixed_side='botom', load_side='tp' MUST exit non-zero"
    );
    let jb = parse_stdout_json(&bad_batch);
    assert_eq!(jb["ok"], false, "{jb}");
    assert_eq!(jb["results"][1]["is_error"], true, "{jb}");

    // CLI negative cases: --res 1, --fixed botom, --load tp, modal --modes 0/7, --operating-rpm -10
    for cli_args in [
        vec![
            "fem",
            "dn110.hcad",
            "--res",
            "1",
            "--workspace-root",
            &ws_str,
        ],
        vec![
            "fem",
            "dn110.hcad",
            "--fixed",
            "botom",
            "--workspace-root",
            &ws_str,
        ],
        vec![
            "fem",
            "dn110.hcad",
            "--load",
            "tp",
            "--workspace-root",
            &ws_str,
        ],
        vec![
            "modal",
            "dn110.hcad",
            "--modes",
            "0",
            "--workspace-root",
            &ws_str,
        ],
        vec![
            "modal",
            "dn110.hcad",
            "--modes",
            "7",
            "--workspace-root",
            &ws_str,
        ],
        vec![
            "modal",
            "dn110.hcad",
            "--res",
            "1",
            "--workspace-root",
            &ws_str,
        ],
        vec![
            "modal",
            "dn110.hcad",
            "--campbell-only",
            "--operating-rpm",
            "-10",
            "--workspace-root",
            &ws_str,
        ],
    ] {
        let out = run_cli(&cli_args, ws.path());
        assert!(
            !out.status.success(),
            "expected non-zero exit for invalid CLI args {cli_args:?}, stdout={}",
            String::from_utf8_lossy(&out.stdout)
        );
    }

    // MCP strict unknown keys / wrong JSON types / invalid ranges + omitted-defaults positive controls!
    let mut srv = McpServer::new(AgentSession::new_sample_flange());
    for (id, tool, bad_args) in [
        (1, "cad_run_fem", json!({ "grid_res": 4 })),
        (2, "cad_run_fem", json!({ "grid_resolution": "4" })),
        (3, "cad_run_fem", json!({ "grid_resolution": 1 })),
        (4, "cad_run_fem", json!({ "fixed_side": "botom" })),
        (5, "cad_run_fem", json!({ "load_side": "tp" })),
        (6, "cad_run_fem", json!({ "mesher": "bogus" })),
        (7, "cad_modal_analysis", json!({ "num_modes": 7 })),
        (8, "cad_modal_analysis", json!({ "fixed_sid": "bottom" })),
        (
            9,
            "cad_modal_analysis",
            json!({ "campbell_only": true, "operating_rpm": 0.0 }),
        ),
        (10, "cad_dfm_check", json!({ "min_wal_mm": 1.5 })),
        (11, "cad_dfm_check", json!({ "min_wall_mm": -1.0 })),
        (12, "cad_dfm_check", json!({ "min_wall_mm": "1.5" })),
    ] {
        let (is_err, payload) = mcp_call_json(&mut srv, id, tool, bad_args);
        assert!(
            is_err,
            "MCP {tool} must reject invalid args fail-closed (case {id}): {payload}"
        );
    }

    // Omitted fields cleanly use documented defaults (grid_resolution=4, fixed_side=Bottom, load_side=Top)
    let (err_def_fem, p_def_fem) = mcp_call_json(
        &mut srv,
        20,
        "cad_run_fem",
        json!({ "mesher": "hex8", "force_n": [0.0, -500.0, 0.0] }),
    );
    assert!(!err_def_fem, "omitted FEM defaults failed: {p_def_fem}");
    assert_eq!(p_def_fem["ok"], true, "{p_def_fem}");
    let (err_def_modal, p_def_modal) = mcp_call_json(
        &mut srv,
        21,
        "cad_modal_analysis",
        json!({ "mesher": "hex8" }),
    );
    assert!(
        !err_def_modal,
        "omitted Modal defaults failed: {p_def_modal}"
    );
    assert_eq!(p_def_modal["mode_count"], 4, "{p_def_modal}");
    let (err_def_dfm, p_def_dfm) = mcp_call_json(&mut srv, 22, "cad_dfm_check", json!({}));
    assert!(!err_def_dfm, "omitted DFM defaults failed: {p_def_dfm}");
    assert_eq!(p_def_dfm["overall_verdict"], "PASS", "{p_def_dfm}");

    // 2. Honest External CCX Execution Probe: fake ccx printing "This is Version 2.20" (exit 201 on -v)
    //    while failing solve -> MUST report calculix_installed=false, execution_verified=false,
    //    calculix_probe_tier="ExecutionProbeFailed"!
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        let fake_ccx = ws.path().join("fake_ccx");
        let script = "#!/bin/sh\nif [ \"$1\" = \"-v\" ]; then\n  echo \"This is Version 2.20\"\n  exit 201\nfi\necho \"*ERROR: fake ccx cannot solve\" >&2\nexit 1\n";
        std::fs::write(&fake_ccx, script).expect("write fake_ccx");
        let mut perms = std::fs::metadata(&fake_ccx).unwrap().permissions();
        perms.set_mode(0o755);
        std::fs::set_permissions(&fake_ccx, perms).expect("chmod +x fake_ccx");
        let fake_ccx_str = fake_ccx.to_string_lossy().to_string();

        let fake_scan = run_cli_with_env(
            &[
                "tolerance-scan",
                "dn110.hcad",
                "--target-runout",
                "25",
                "--samples",
                "32",
                "--refresh-probe",
                "--json",
                "--workspace-root",
                &ws_str,
            ],
            ws.path(),
            &[("HAINBUCH_CCX_BIN", &fake_ccx_str)],
        );
        assert!(
            fake_scan.status.success(),
            "tolerance-scan with fake ccx in scan mode should report honest probe: {}",
            String::from_utf8_lossy(&fake_scan.stdout)
        );
        let jfake = parse_stdout_json(&fake_scan);
        assert_eq!(
            jfake["calculix_installed"], false,
            "fake ccx must NEVER report calculix_installed=true: {jfake}"
        );
        assert_eq!(jfake["execution_verified"], false, "{jfake}");
        assert_eq!(jfake["version_banner_compatible"], true, "{jfake}");
        assert_eq!(
            jfake["calculix_probe_tier"], "ExecutionProbeFailed",
            "{jfake}"
        );

        // Attempting run_calculix with fake ccx MUST fail closed with non-zero exit
        let fake_run = run_cli_with_env(
            &[
                "tolerance-scan",
                "dn110.hcad",
                "--mode",
                "run_calculix",
                "--grid-res",
                "4",
                "--refresh-probe",
                "--json",
                "--workspace-root",
                &ws_str,
            ],
            ws.path(),
            &[("HAINBUCH_CCX_BIN", &fake_ccx_str)],
        );
        assert!(
            !fake_run.status.success(),
            "run_calculix with fake ccx must exit non-zero"
        );
        let jfrun = parse_stdout_json(&fake_run);
        assert_eq!(jfrun["details"]["calculix_installed"], false, "{jfrun}");
        assert_eq!(jfrun["details"]["execution_verified"], false, "{jfrun}");
        assert_eq!(
            jfrun["details"]["calculix_probe_tier"], "ExecutionProbeFailed",
            "{jfrun}"
        );
    }

    // Positive control with live ccx (mandatory when HAINBUCH_REQUIRE_CCX=1)
    if hainbuch_core::tolerance_scan::resolve_calculix_for_test(
        "t3_strict_fem_modal_dfm_inputs_honest_ccx_probe_and_dfm_blocking_verdict",
    )
    .unwrap_or_else(|e| panic!("{e}"))
    .is_some()
    {
        let live_scan = run_cli(
            &[
                "tolerance-scan",
                "dn110.hcad",
                "--target-runout",
                "25",
                "--samples",
                "32",
                "--refresh-probe",
                "--json",
                "--workspace-root",
                &ws_str,
            ],
            ws.path(),
        );
        assert!(live_scan.status.success());
        let jlive = parse_stdout_json(&live_scan);
        assert_eq!(jlive["calculix_installed"], true, "{jlive}");
        assert_eq!(jlive["execution_verified"], true, "{jlive}");
        assert_eq!(
            jlive["calculix_probe_tier"], "VerifiedMinimalExecution",
            "{jlive}"
        );
    }

    // 3. DFM Blocking Overall Verdict decoupled from Advisory Score:
    //    DN110 with min_wall=4.0 mm (t_min ~ 3.126 mm) -> overall_verdict=FAIL, blocking_failed=true,
    //    non-zero exit regardless of advisory score B!
    let dfm_fail = run_cli(
        &[
            "dfm",
            "dn110.hcad",
            "--min-wall",
            "4.0",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        !dfm_fail.status.success(),
        "DFM min_wall=4.0 on DN110 MUST exit non-zero despite advisory grade B"
    );
    let jdfm = parse_stdout_json(&dfm_fail);
    assert_eq!(jdfm["ok"], true, "{jdfm}");
    assert_eq!(jdfm["overall_verdict"], "FAIL", "{jdfm}");
    assert_eq!(jdfm["passed"], false, "{jdfm}");
    assert_eq!(jdfm["blocking_failed"], true, "{jdfm}");
    assert_eq!(jdfm["score_is_advisory_only"], true, "{jdfm}");
    assert_eq!(jdfm["dfm_score_note"], "advisory_only_non_gating", "{jdfm}");
    assert!(
        jdfm["advisory_score"].as_u64().unwrap_or(0) >= 75,
        "expected advisory score in Grade B range: {jdfm}"
    );
    assert_eq!(jdfm["advisory_grade"], "B", "{jdfm}");
    assert!(
        !jdfm["blocking_reasons"]
            .as_array()
            .unwrap_or(&Vec::new())
            .is_empty(),
        "blocking_reasons must explain wall thickness violation: {jdfm}"
    );
}

#[test]
fn t4_addendum_522_five_annotated_four_checked_drawing_only_pmi_gate() {
    let ws = TempWorkspace::new("addendum_522_pmi");
    let ws_str = ws.path().to_string_lossy().to_string();
    ws.copy_dn110("input.hcad");

    // 1. Exact Linux audit Batch sequence on DN110 (4 Model-PMI + 1 DrawingOnly impossible flatness):
    //    Under default model_and_drawing_annotations -> NOT_VERIFIED, release_allowed=false,
    //    drawing_release_allowed=false, exit 1, downstream release save blocked & sentinel untouched!
    let sent_rel = ws.write_sentinel("sentinel_release.hcad", b"PMI_522_SENTINEL_UNTOUCHED");
    ws.write_json(
        "batch_522_default.json",
        &json!([
            { "tool": "cad_open", "args": { "path": "input.hcad" } },
            {
                "tool": "cad_drawing_annotate",
                "args": {
                    "gdt_callouts": [{
                        "symbol": "flatness",
                        "tolerance_mm": 0.000001,
                        "note": "audit impossible tolerance"
                    }]
                }
            },
            { "tool": "cad_verify_engineering", "args": { "spec": { "verify_pmi_gdt": true } } },
            { "tool": "cad_save", "args": { "path": "sentinel_release.hcad" } }
        ]),
    );
    let out_522 = run_cli(
        &[
            "batch",
            "batch_522_default.json",
            "--workspace-root",
            &ws_str,
        ],
        ws.path(),
    );
    assert!(
        !out_522.status.success(),
        "Batch with 4 Model-PMI + 1 unverified DrawingOnly callout MUST exit non-zero"
    );
    let j522 = parse_stdout_json(&out_522);
    assert_eq!(j522["ok"], false, "{j522}");
    assert_eq!(j522["overall_verdict"], "NOT_VERIFIED", "{j522}");
    assert_eq!(
        j522["steps_executed"], 3,
        "cad_save must be aborted: {j522}"
    );
    assert_eq!(
        j522["results"][1]["result"]["gdt_callouts_count"], 5,
        "drawing must show 5 total callouts (4 model + 1 DrawingOnly)"
    );
    assert_eq!(j522["results"][1]["result"]["model_pmi_gdt_count"], 4);
    assert_eq!(j522["results"][1]["result"]["drawing_only_gdt_count"], 1);

    let ver_res = &j522["results"][2]["result"];
    assert_eq!(ver_res["annotated_model_pmi_count"], 4, "{ver_res}");
    assert_eq!(ver_res["evaluated_gdt_count"], 4, "{ver_res}");
    assert_eq!(ver_res["drawing_only_gdt_count"], 1, "{ver_res}");
    assert_eq!(ver_res["unverified_drawing_only_gdt_count"], 1, "{ver_res}");
    assert_eq!(ver_res["total_manufacturing_gdt_count"], 5, "{ver_res}");
    assert_eq!(
        ver_res["pmi_verification_scope"], "model_and_drawing_annotations",
        "{ver_res}"
    );
    assert_eq!(ver_res["overall_verdict"], "NOT_VERIFIED", "{ver_res}");
    assert_eq!(ver_res["release_allowed"], false, "{ver_res}");
    assert_eq!(ver_res["drawing_release_allowed"], false, "{ver_res}");
    assert_eq!(
        std::fs::read(&sent_rel).unwrap(),
        b"PMI_522_SENTINEL_UNTOUCHED",
        "downstream release save sentinel must remain 100% untouched"
    );

    // 2. Explicit pmi_verification_scope="model_pmi_only_concept":
    //    declares concept-only Model-PMI scope, preserves unverified_drawing_only_gdt_count=1,
    //    keeps drawing_release_allowed=false & release_allowed=false, NEVER mutates doc.pmi_gdt!
    let mut sess = AgentSession::default().with_workspace_root(Some(ws.path().to_path_buf()));
    assert!(
        !sess
            .call_tool("cad_open", &json!({ "path": "input.hcad" }))
            .is_error
    );
    assert_eq!(sess.doc.pmi_gdt.len(), 4);
    let ann = sess.call_tool(
        "cad_drawing_annotate",
        &json!({
            "gdt_callouts": [{
                "symbol": "flatness",
                "tolerance_mm": 0.000001,
                "note": "audit impossible tolerance"
            }]
        }),
    );
    assert!(!ann.is_error);
    assert_eq!(ann.payload["gdt_callouts_count"], 5);
    assert_eq!(
        sess.doc.pmi_gdt.len(),
        4,
        "cad_drawing_annotate must NEVER mutate doc.pmi_gdt"
    );

    let concept_ver = sess.call_tool(
        "cad_verify_engineering",
        &json!({
            "pmi_verification_scope": "model_pmi_only_concept",
            "spec": { "verify_pmi_gdt": true }
        }),
    );
    assert!(!concept_ver.is_error, "{}", concept_ver.payload);
    assert_eq!(
        concept_ver.payload["pmi_verification_scope"], "model_pmi_only_concept",
        "{}",
        concept_ver.payload
    );
    assert_eq!(concept_ver.payload["annotated_model_pmi_count"], 4);
    assert_eq!(concept_ver.payload["evaluated_gdt_count"], 4);
    assert_eq!(concept_ver.payload["drawing_only_gdt_count"], 1);
    assert_eq!(concept_ver.payload["unverified_drawing_only_gdt_count"], 1);
    assert_eq!(concept_ver.payload["total_manufacturing_gdt_count"], 5);
    assert_eq!(concept_ver.payload["drawing_release_allowed"], false);
    assert_eq!(concept_ver.payload["release_allowed"], false);
    assert_eq!(
        sess.doc.pmi_gdt.len(),
        4,
        "cad_verify_engineering must NEVER mutate doc.pmi_gdt"
    );

    // Invalid pmi_verification_scope must be rejected fail-closed!
    let bad_scope = sess.call_tool(
        "cad_verify_engineering",
        &json!({ "pmi_verification_scope": "bogus_scope" }),
    );
    assert!(
        bad_scope.is_error,
        "invalid pmi_verification_scope must fail closed"
    );

    // 3. Legitimate Draft exports (cad_generate_drawing + lossless .hcproj draft save, OR
    //    explicitly acknowledged allow_discard_drawing_annotations .hcad draft save WITHOUT
    //    release claim) stay GREEN while keeping persistent doc.pmi_gdt untouched at 4!
    //    (Cycle 19C7 BUG #5: unacknowledged .hcad save with unpersisted DrawingOnly GD&T fails closed!)
    ws.write_json(
        "batch_522_draft.json",
        &json!([
            { "tool": "cad_open", "args": { "path": "input.hcad" } },
            {
                "tool": "cad_drawing_annotate",
                "args": {
                    "gdt_callouts": [{
                        "symbol": "flatness",
                        "tolerance_mm": 0.000001,
                        "note": "draft callout"
                    }]
                }
            },
            { "tool": "cad_generate_drawing", "args": { "format": "svg", "output_path": "draft_sheet.svg" } },
            { "tool": "cad_save", "args": { "path": "draft_saved.hcproj" } },
            { "tool": "cad_save", "args": { "path": "draft_saved.hcad", "allow_discard_drawing_annotations": true } }
        ]),
    );
    let draft_out = run_cli(
        &["batch", "batch_522_draft.json", "--workspace-root", &ws_str],
        ws.path(),
    );
    assert!(
        draft_out.status.success(),
        "legitimate draft drawing + lossless .hcproj / acknowledged .hcad save without release claim must stay green: {}",
        String::from_utf8_lossy(&draft_out.stdout)
    );
    assert!(ws.path().join("draft_sheet.svg").is_file());
    assert!(ws.path().join("draft_saved.hcproj").is_file());
    assert!(ws.path().join("draft_saved.hcad").is_file());
    let reloaded_draft =
        PartDocument::load_from_file(&ws.path().join("draft_saved.hcad")).expect("reload draft");
    assert_eq!(
        reloaded_draft.pmi_gdt.len(),
        4,
        "draft save must keep persistent doc.pmi_gdt at 4"
    );

    // 4. Zero DrawingOnly positive control on DN110 -> PASS, drawing_release_allowed=true, exit 0!
    ws.write_json(
        "batch_522_clean.json",
        &json!([
            { "tool": "cad_open", "args": { "path": "input.hcad" } },
            { "tool": "cad_verify_engineering", "args": { "spec": { "verify_pmi_gdt": true } } }
        ]),
    );
    let clean_out = run_cli(
        &["batch", "batch_522_clean.json", "--workspace-root", &ws_str],
        ws.path(),
    );
    assert!(
        clean_out.status.success(),
        "DN110 with 0 DrawingOnly callouts must PASS cleanly: {}",
        String::from_utf8_lossy(&clean_out.stdout)
    );
    let jclean = parse_stdout_json(&clean_out);
    assert_eq!(jclean["overall_verdict"], "PASS", "{jclean}");
    let cver = &jclean["results"][1]["result"];
    assert_eq!(cver["annotated_model_pmi_count"], 4);
    assert_eq!(cver["evaluated_gdt_count"], 4);
    assert_eq!(cver["drawing_only_gdt_count"], 0);
    assert_eq!(cver["unverified_drawing_only_gdt_count"], 0);
    assert_eq!(cver["total_manufacturing_gdt_count"], 4);
    assert_eq!(cver["drawing_release_allowed"], true);
    assert_eq!(cver["release_allowed"], true);
}
