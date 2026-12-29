//! Cycle 19C Phase 2A — CLI / Batch / MCP Direct-Edit & Linked-STEP Integrity Lab.
//!
//! Spawns the real compiled `hainbuch-cli` binary (`CARGO_BIN_EXE_hainbuch-cli`) and drives
//! `McpServer` + `AgentSession` end-to-end across Cycle 19C Packages A, B, D, E, and F:
//!
//! - **Package A1 (Atomic `delete_face`)**: DN110 (`25` faces) rejects `[1]`, `[15]`, `[16]` and
//!   mixed `[15, 4]`, `[4, 15]`, `[16, 4]`, `[4, 16]` atomically across CLI `direct-edit`, Batch,
//!   and MCP (`ok: false`, non-zero exit, exact face ID named, `0` commit, `0` undo push, target
//!   output files untouched); `[4]` alone removes the M10 bore (`25 -> 24` faces) with clean Undo/Redo.
//! - **Package A2 (Conical `move_face`)**: `loft_circles(PlaneFrame::top(), [0, 30], [20, 10], true)`
//!   `+3 mm` -> `22842.520184251 mm³` (`R_top = 9.0`, `[9.6, 32, 0]` outside, `3` faces, `0` cylinders),
//!   `-3 mm` -> `20951.281406790 mm³` (`R_top = 11.0`, `[10.5, 28, 0]` outside, `3` faces),
//!   apex-crossing (`+35 mm`) and unsupported torus/filleted cap fail closed with `0` mutation & `0` undo push.
//! - **Package B (`250 m` Oblique STEP Blind Hole `EditBlindHoleDeeper`)**: Far-origin oblique STEP
//!   roundtrip (`Ø10 × 10 -> 10.5 mm`, `rem_wall: 1.0 -> 0.5 mm`, `ΔV = -39.269908 mm³`) verified via
//!   CLI `featureworks` + `AgentSession` `EditRecognizedHole`.
//! - **Package F (Linked-STEP Reload / Rebuild / Save / Reopen / Verify / FEM Integrity)**:
//!   Reproduces Lorenc's exact 5-step Linux Batch/CLI sequence end-to-end plus plain STEP swap,
//!   missing linked file, tampered/swapped/removed `.pmi.json` sidecar, real legacy `48f0bc81`
//!   missing-`material_status` `.hcad` & embedded `.hcproj`, `ExplicitUserAssigned` lifecycle,
//!   and native `.hcad` preservation.
//! - **Package D & E Parity**: Dynamic `occt_version()` (zero hardcoded `"OpenCASCADE 7.9"` in
//!   `crates/hainbuch-agent/src/`), exact `36` MCP tools unchanged, E1 `UnassignedUnknown` &
//!   E3 `FemResult::physical_validity` / `ModalAnalysisResult` evidence gates through CLI & MCP.

use hainbuch_agent::mcp::tool_definitions;
use hainbuch_agent::{AgentSession, McpServer};
use hainbuch_core::drawing::{
    export_document_step_ap242_with_fidelity, generate_drawing, sha256_hex, DrawingDocument,
    StepAp242ExportFidelityPolicy,
};
use hainbuch_core::evidence::{NODE_MATERIAL, NODE_STRUCTURAL_FEM};
use hainbuch_core::project::ProjectPackage;
use hainbuch_core::step_validation::compute_sidecar_material_seal_sha256;
use hainbuch_core::{
    export_step_with_semantic_material, BasePlane, FeatureKind, MaterialAssignmentStatus,
    MaterialKind, PartDocument, PlaneRef, RecognizedHoleEditKind,
};
use hainbuch_kernel::{BrepSolid, PlaneFrame};
use hainbuch_sketch::Sketch2D;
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
            "hainbuch_c19c_cli_lab_{label}_{}_{}",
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

fn mcp_call_tool(srv: &mut McpServer, id: u64, name: &str, args: Value) -> (bool, Value) {
    let req = json!({
        "jsonrpc": "2.0",
        "id": id,
        "method": "tools/call",
        "params": {
            "name": name,
            "arguments": args
        }
    });
    let resp = srv.handle_message(&req).expect("MCP response");
    let result = &resp["result"];
    let is_err = result["isError"].as_bool().unwrap_or(true);
    let txt = result["content"][0]["text"].as_str().unwrap_or("{}");
    let payload: Value = serde_json::from_str(txt).expect("parse MCP tool text JSON");
    (is_err, payload)
}

fn build_truncated_cone_doc() -> PartDocument {
    let mut doc = PartDocument::empty("Cycle19C_TruncatedCone");
    let mut sk = Sketch2D::new();
    let p0 = sk.add_point(0.0, 0.0, true);
    let p1 = sk.add_point(20.0, 0.0, false);
    let p2 = sk.add_point(10.0, 30.0, false);
    let p3 = sk.add_point(0.0, 30.0, false);
    sk.add_line(p0, p1, false);
    sk.add_line(p1, p2, false);
    sk.add_line(p2, p3, false);
    sk.add_line(p3, p0, false);
    let f_sk = doc.push_feature(
        "ConeSketch",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Front, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "ConeRevolve",
        FeatureKind::RevolveBoss {
            sketch_id: f_sk,
            angle_deg: 360.0,
        },
    );
    doc
}

// =============================================================================
// TEST 1: PACKAGE A1 — DN110 ATOMIC delete_face ACROSS CLI, BATCH & MCP
// =============================================================================

#[test]
fn package_a1_cli_batch_mcp_dn110_delete_face_atomic_fail_closed_and_positive_undo() {
    let ws = TempWorkspace::new("pkga1_delete_face");
    let ws_str = ws.path().to_string_lossy().to_string();
    ws.copy_dn110("dn110.hcad");

    let sentinel_path = ws.path().join("sentinel.hcad");
    let sentinel_bytes = b"SENTINEL_C19C_DIRECT_EDIT_DO_NOT_OVERWRITE\n";
    std::fs::write(&sentinel_path, sentinel_bytes).expect("write sentinel");

    // 1. CLI `direct-edit` on [1], [15], [16] and mixed [15,4], [4,15], [16,4], [4,16]
    //    MUST fail closed (exit != 0, ok: false, face ID named, sentinel & --out untouched!)
    for (faces_arg, must_name) in [
        ("1", "1"),
        ("15", "15"),
        ("16", "16"),
        ("15,4", "15"),
        ("4,15", "15"),
        ("16,4", "16"),
        ("4,16", "16"),
    ] {
        let out = run_cli(
            &[
                "--workspace-root",
                &ws_str,
                "direct-edit",
                "dn110.hcad",
                "delete_face",
                "--faces",
                faces_arg,
                "--out",
                "sentinel.hcad",
            ],
            ws.path(),
        );
        assert!(
            !out.status.success(),
            "CLI direct-edit delete_face({faces_arg}) must exit non-zero"
        );
        let j = parse_stdout_json(&out);
        assert_eq!(j["ok"], false);
        let err = j["error"].as_str().unwrap_or("");
        assert!(
            err.contains(must_name),
            "CLI delete_face({faces_arg}) error must name un-deleted face {must_name}: {err}"
        );
        assert_eq!(j["details"]["rolled_back"], true);
        assert_eq!(
            std::fs::read(&sentinel_path).expect("read sentinel"),
            sentinel_bytes,
            "sentinel.hcad must remain 100% untouched on failed delete_face({faces_arg})"
        );
    }

    // 2. Non-existent target `--out` MUST NOT be created on failure
    let never_created = ws.path().join("never_created.hcad");
    let out_nc = run_cli(
        &[
            "--workspace-root",
            &ws_str,
            "direct-edit",
            "dn110.hcad",
            "delete_face",
            "--faces",
            "15,4",
            "--out",
            "never_created.hcad",
        ],
        ws.path(),
    );
    assert!(!out_nc.status.success());
    assert!(
        !never_created.exists(),
        "failed direct-edit must never create target --out file"
    );

    // 3. Batch sequence `[cad_open, cad_direct_edit([15, 4]), cad_save]` fails closed with exit != 0
    //    and stops before saving!
    let batch_fail = ws.write_json(
        "batch_del_fail.json",
        &json!([
            { "tool": "cad_open", "args": { "path": "dn110.hcad" } },
            { "tool": "cad_direct_edit", "args": { "action": "delete_face", "face_ids": [15, 4] } },
            { "tool": "cad_save", "args": { "path": "batch_never.hcad" } }
        ]),
    );
    let out_bf = run_cli(
        &[
            "--workspace-root",
            &ws_str,
            "batch",
            batch_fail.to_str().unwrap(),
        ],
        ws.path(),
    );
    assert!(
        !out_bf.status.success(),
        "Batch with failed delete_face must exit non-zero"
    );
    let j_bf = parse_stdout_json(&out_bf);
    assert_eq!(j_bf["ok"], false);
    assert_eq!(j_bf["stopped_early"], true);
    assert!(!ws.path().join("batch_never.hcad").exists());
    let step1_err = j_bf["results"][1]["result"]["error"].as_str().unwrap_or("");
    assert!(
        step1_err.contains("15"),
        "Batch step error must name face 15: {step1_err}"
    );

    // 4. Positive control via CLI: `delete_face([4])` succeeds cleanly (25 -> 24 faces)!
    let out_ok = run_cli(
        &[
            "--workspace-root",
            &ws_str,
            "direct-edit",
            "dn110.hcad",
            "delete_face",
            "--face",
            "4",
            "--out",
            "dn110_del4.hcad",
        ],
        ws.path(),
    );
    assert!(
        out_ok.status.success(),
        "CLI delete_face([4]) failed: {}",
        String::from_utf8_lossy(&out_ok.stdout)
    );
    let j_ok = parse_stdout_json(&out_ok);
    assert_eq!(j_ok["ok"], true);
    assert_eq!(j_ok["faces_before"], 25);
    assert_eq!(j_ok["faces_after"], 24);
    assert!(ws.path().join("dn110_del4.hcad").is_file());

    let out_ins = run_cli(
        &["--workspace-root", &ws_str, "inspect", "dn110_del4.hcad"],
        ws.path(),
    );
    assert!(out_ins.status.success());
    let j_ins = parse_stdout_json(&out_ins);
    assert_eq!(j_ins["mass_properties"]["face_count"], 24);

    // 5. MCP parity: exact 36 tools, failed mixed [4, 16] leaves undo_len untouched, [4] Undo/Redo works!
    let defs = tool_definitions();
    assert_eq!(
        defs.as_array().expect("tools array").len(),
        36,
        "Cycle 19C strictly preserves exact 36 MCP tools"
    );
    let mut srv = McpServer::new(
        AgentSession::new_empty("McpDeleteFace").with_workspace_root(Some(ws.path().to_path_buf())),
    );
    let (err_open, j_open) =
        mcp_call_tool(&mut srv, 1, "cad_open", json!({ "path": "dn110.hcad" }));
    assert!(!err_open);
    let base_undo_len = j_open["undo_len"].as_u64().expect("undo_len");

    let (err_mix, j_mix) = mcp_call_tool(
        &mut srv,
        2,
        "cad_direct_edit",
        json!({ "action": "delete_face", "face_ids": [4, 16] }),
    );
    assert!(err_mix, "MCP mixed [4, 16] must fail closed");
    assert_eq!(j_mix["ok"], false);
    assert!(j_mix["error"].as_str().unwrap_or("").contains("16"));
    let (_, j_st_after_fail) = mcp_call_tool(&mut srv, 3, "cad_get_state", json!({}));
    assert_eq!(j_st_after_fail["undo_len"].as_u64(), Some(base_undo_len));
    assert_eq!(j_st_after_fail["mass_properties"]["face_count"], 25);

    let (err_del4, j_del4) = mcp_call_tool(
        &mut srv,
        4,
        "cad_direct_edit",
        json!({ "action": "delete_face", "face_ids": [4] }),
    );
    assert!(!err_del4);
    assert_eq!(j_del4["faces_after"], 24);
    let (err_undo, j_undo) =
        mcp_call_tool(&mut srv, 5, "cad_undo_redo", json!({ "action": "undo" }));
    assert!(!err_undo);
    assert_eq!(j_undo["mass_properties"]["face_count"], 25);
    assert_eq!(j_undo["undo_len"].as_u64(), Some(base_undo_len));
    let (err_redo, j_redo) =
        mcp_call_tool(&mut srv, 6, "cad_undo_redo", json!({ "action": "redo" }));
    assert!(!err_redo);
    assert_eq!(j_redo["mass_properties"]["face_count"], 24);
}

// =============================================================================
// TEST 2: PACKAGE A2 — EXACT CONICAL move_face & FAIL-CLOSED REJECTION
// =============================================================================

#[test]
fn package_a2_cli_batch_mcp_conical_move_face_frustum_plus3_minus3_and_fail_closed() {
    let ws = TempWorkspace::new("pkga2_conical_move");
    let ws_str = ws.path().to_string_lossy().to_string();

    // Cross-check kernel loft_circles baseline identity with parametric truncated cone doc
    let loft_cone = BrepSolid::loft_circles(PlaneFrame::top(), &[0.0, 30.0], &[20.0, 10.0], true)
        .expect("loft_circles");
    let loft_vol = loft_cone.mass_properties().volume_mm3;
    assert!((loft_vol - 21_991.148_575_129).abs() < 1e-3);

    let cone_doc = build_truncated_cone_doc();
    let cone_out = cone_doc.rebuild(0.2);
    assert!((cone_out.mass_props.volume_mm3 - loft_vol).abs() < 1e-2);
    assert_eq!(cone_out.mass_props.num_faces, 3);
    let top_fid = cone_out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.9)
        .expect("top face")
        .id;
    let cone_path = ws.path().join("cone.hcad");
    cone_doc.save_to_file(&cone_path).expect("save cone.hcad");

    // 1. CLI `move_face +3 mm` -> 22842.520184251 mm³, R_top = 9.0, 3 faces, 0 cylinders, [9.6,32,0] outside
    let top_fid_str = top_fid.to_string();
    let out_p3 = run_cli(
        &[
            "--workspace-root",
            &ws_str,
            "direct-edit",
            "cone.hcad",
            "move_face",
            "--face",
            &top_fid_str,
            "--offset",
            "3",
            "--out",
            "cone_p3.hcad",
        ],
        ws.path(),
    );
    assert!(
        out_p3.status.success(),
        "CLI move_face +3 failed: {}",
        String::from_utf8_lossy(&out_p3.stdout)
    );
    let j_p3 = parse_stdout_json(&out_p3);
    assert_eq!(j_p3["ok"], true);
    assert_eq!(j_p3["faces_after"], 3);
    let vol_p3 = j_p3["volume_mm3"].as_f64().unwrap_or(0.0);
    assert!(
        (vol_p3 - 22_842.520_184_251).abs() < 1e-2,
        "move_face +3 expected 22842.520184251 mm³, got {vol_p3}"
    );
    let doc_p3 = PartDocument::load_from_file(&ws.path().join("cone_p3.hcad")).expect("load p3");
    let build_p3 = doc_p3.rebuild(0.2);
    assert_eq!(build_p3.mass_props.num_faces, 3);
    assert_eq!(
        build_p3
            .mesh
            .faces
            .iter()
            .filter(|f| f.is_cylindrical)
            .count(),
        0,
        "zero cylindrical steps allowed on conical move_face +3"
    );
    let solid_p3 = build_p3.solid.as_ref().expect("p3 solid");
    let p3_cls = solid_p3.classify_points_in_solid(&[[9.6, 32.0, 0.0], [9.0, 32.0, 0.0]]);
    assert!(!p3_cls[0], "[9.6, 32, 0] must be OUTSIDE +3 cone");
    assert!(p3_cls[1], "[9.0, 32, 0] must be INSIDE +3 cone");

    // 2. CLI `move_face -3 mm` -> 20951.281406790 mm³, R_top = 11.0, 3 faces, [10.5,28,0] outside
    let out_m3 = run_cli(
        &[
            "--workspace-root",
            &ws_str,
            "direct-edit",
            "cone.hcad",
            "move_face",
            "--face",
            &top_fid_str,
            "--offset",
            "-3",
            "--out",
            "cone_m3.hcad",
        ],
        ws.path(),
    );
    assert!(
        out_m3.status.success(),
        "CLI move_face -3 failed: {}",
        String::from_utf8_lossy(&out_m3.stdout)
    );
    let j_m3 = parse_stdout_json(&out_m3);
    assert_eq!(j_m3["ok"], true);
    assert_eq!(j_m3["faces_after"], 3);
    let vol_m3 = j_m3["volume_mm3"].as_f64().unwrap_or(0.0);
    assert!(
        (vol_m3 - 20_951.281_406_790).abs() < 1e-2,
        "move_face -3 expected 20951.281406790 mm³, got {vol_m3}"
    );
    let doc_m3 = PartDocument::load_from_file(&ws.path().join("cone_m3.hcad")).expect("load m3");
    let build_m3 = doc_m3.rebuild(0.2);
    assert_eq!(build_m3.mass_props.num_faces, 3);
    assert_eq!(
        build_m3
            .mesh
            .faces
            .iter()
            .filter(|f| f.is_cylindrical)
            .count(),
        0
    );
    let solid_m3 = build_m3.solid.as_ref().expect("m3 solid");
    let m3_cls = solid_m3.classify_points_in_solid(&[[10.5, 28.0, 0.0], [10.5, 26.0, 0.0]]);
    assert!(!m3_cls[0], "[10.5, 28, 0] must be OUTSIDE -3 cone");
    assert!(m3_cls[1], "[10.5, 26, 0] must be INSIDE -3 cone");

    // 3. CLI apex-crossing `+35 mm` MUST fail closed (non-zero exit, ok: false, no output file!)
    let out_apex = run_cli(
        &[
            "--workspace-root",
            &ws_str,
            "direct-edit",
            "cone.hcad",
            "move_face",
            "--face",
            &top_fid_str,
            "--offset",
            "35",
            "--out",
            "cone_apex_never.hcad",
        ],
        ws.path(),
    );
    assert!(
        !out_apex.status.success(),
        "apex-crossing move_face(+35) must exit non-zero"
    );
    let j_apex = parse_stdout_json(&out_apex);
    assert_eq!(j_apex["ok"], false);
    assert_eq!(j_apex["details"]["rolled_back"], true);
    assert!(!ws.path().join("cone_apex_never.hcad").exists());

    // 4. Unsupported torus/filleted cap move_face MUST fail closed with 0 mutation & 0 undo push!
    let mut torus_doc = PartDocument::empty("TorusCapPart");
    let mut tsk = Sketch2D::new();
    tsk.add_circle(0.0, 0.0, 20.0, false);
    let f_tsk = torus_doc.push_feature(
        "CylSketch",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: tsk,
        },
    );
    torus_doc.push_feature(
        "CylBoss",
        FeatureKind::ExtrudeBoss {
            sketch_id: f_tsk,
            depth_mm: 30.0,
            symmetric: false,
            reverse: false,
        },
    );
    let base_cyl_out = torus_doc.rebuild(0.2);
    let top_edge_id = base_cyl_out
        .mesh
        .edges
        .iter()
        .find(|e| (e.midpoint[1] as f64 - 30.0).abs() < 0.5)
        .expect("top circular edge")
        .id;
    torus_doc.push_feature(
        "TopFilletTorus",
        FeatureKind::Fillet {
            edge_ids: vec![top_edge_id],
            edge_signatures: Vec::new(),
            radius_mm: 4.0,
            radius_end_mm: None,
        },
    );
    let torus_path = ws.path().join("torus_cap.hcad");
    torus_doc.save_to_file(&torus_path).expect("save torus_cap");

    let mut srv = McpServer::new(
        AgentSession::new_empty("TorusMcp").with_workspace_root(Some(ws.path().to_path_buf())),
    );
    let (open_err, open_j) =
        mcp_call_tool(&mut srv, 1, "cad_open", json!({ "path": "torus_cap.hcad" }));
    assert!(!open_err);
    let pre_undo = open_j["undo_len"].as_u64().expect("undo_len");
    let pre_faces = srv.session.last_build.mass_props.num_faces;
    let top_filleted_cap = srv
        .session
        .last_build
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.9)
        .expect("filleted top planar cap bordering torus")
        .id;

    let (tor_err, tor_j) = mcp_call_tool(
        &mut srv,
        2,
        "cad_direct_edit",
        json!({ "action": "move_face", "face_id": top_filleted_cap, "offset_mm": 3.0 }),
    );
    assert!(
        tor_err,
        "move_face on torus/filleted cap must fail closed, got: {tor_j}"
    );
    assert_eq!(tor_j["ok"], false);
    assert_eq!(tor_j["details"]["rolled_back"], true);
    assert_eq!(srv.session.undo_len() as u64, pre_undo);
    assert_eq!(srv.session.last_build.mass_props.num_faces, pre_faces);
}

// =============================================================================
// TEST 3: PACKAGE B — 250 m OBLIQUE STEP BLIND HOLE (EditBlindHoleDeeper)
// =============================================================================

#[test]
fn package_b_far_250m_oblique_step_blind_hole_cli_and_session_parity() {
    let ws = TempWorkspace::new("pkgb_250m_blind_hole");
    let ws_str = ws.path().to_string_lossy().to_string();

    // Build oblique blind hole Ø10 x 10 mm on a 40x11x40 plate, transform to ~250 m oblique pose, export STEP
    let plate = BrepSolid::make_box([40.0, 11.0, 40.0], [-20.0, 0.0, -20.0]).expect("plate");
    let drill =
        BrepSolid::make_cylinder(5.0, 11.0, [0.0, 1.0, 0.0], [0.0, 1.0, 0.0]).expect("drill");
    let near_part = plate.cut(&drill).expect("cut blind hole");
    let far_part = near_part
        .transformed([250_000.0, -120_000.0, 75_000.0], [23.5, -41.2, 17.8])
        .expect("transform 250 m oblique");
    let far_step = ws.path().join("far_250m_blind.step");
    far_part.export_step(&far_step).expect("export far STEP");

    // 1. CLI `featureworks` recognizes the blind hole cleanly on the far 250 m STEP
    let out_fw = run_cli(
        &[
            "--workspace-root",
            &ws_str,
            "featureworks",
            "far_250m_blind.step",
        ],
        ws.path(),
    );
    assert!(
        out_fw.status.success(),
        "CLI featureworks failed: {}",
        String::from_utf8_lossy(&out_fw.stdout)
    );
    let j_fw = parse_stdout_json(&out_fw);
    assert_eq!(j_fw["ok"], true);
    let holes = j_fw["holes"].as_array().expect("recognized holes");
    assert!(
        holes
            .iter()
            .any(|h| !h["is_through"].as_bool().unwrap_or(true)),
        "expected recognized blind hole on 250 m oblique STEP: {holes:?}"
    );

    // 2. AgentSession: open far STEP -> EditBlindHoleDeeper 10 -> 10.5 mm (rem_wall 1.0 -> 0.5 mm)
    let mut sess =
        AgentSession::new_empty("PkgB_FarBlind").with_workspace_root(Some(ws.path().to_path_buf()));
    let open_res = sess.call_tool("cad_open", &json!({ "path": "far_250m_blind.step" }));
    assert!(
        !open_res.is_error,
        "open far step failed: {}",
        open_res.payload
    );
    let base_vol = sess.last_build.mass_props.volume_mm3;
    let base_faces = sess.last_build.mass_props.num_faces;
    let rec = hainbuch_core::featureworks::recognize_brep_features_with_provenance(
        sess.last_build.solid.as_ref().expect("far solid"),
        &sess.last_build.mesh,
        &sess.last_build.detected_threads,
        Some(&sess.doc.geometry_provenance),
    );
    let blind = rec
        .holes
        .iter()
        .find(|h| !h.is_through && (h.diameter_mm - 10.0).abs() < 0.2)
        .expect("recognized Ø10 blind hole");

    let edit_fid = sess.doc.add_edit_recognized_hole(
        "DeepenFarBlindHole",
        blind,
        RecognizedHoleEditKind::DepthOnly,
        None,
        Some(10.5),
        Some(&sess.last_build.mesh),
    );
    sess.doc
        .auto_bind_tnp_for_feature(edit_fid, &sess.last_build.tnp_registry);
    sess.rebuild();
    assert!(
        !sess.last_build.has_errors(),
        "EditBlindHoleDeeper at 250 m produced errors: {:?}",
        sess.last_build.diagnostics
    );
    let post_solid = sess.last_build.solid.as_ref().expect("deepened solid");
    let audit = post_solid.validate_geometry_report();
    assert!(
        audit.is_valid,
        "invalid post-edit solid: {:?}",
        audit.issues
    );
    assert_eq!(audit.solid_count, 1);
    assert_eq!(audit.open_shell_count, 0);
    assert_eq!(audit.face_count, base_faces);
    let expected_dv = -std::f64::consts::PI * 5.0_f64.powi(2) * 0.5;
    let actual_dv = audit.volume_mm3 - base_vol;
    assert!(
        (actual_dv - expected_dv).abs() < 0.05,
        "250 m blind hole ΔV mismatch: actual={actual_dv:.6}, expected={expected_dv:.6}"
    );
}

// =============================================================================
// TEST 4: PACKAGE F — LORENC'S EXACT 5-STEP LINUX BATCH/CLI SEQUENCE
// =============================================================================

#[test]
fn package_f_lorenc_exact_linux_batch_cli_linked_step_sequence() {
    let ws = TempWorkspace::new("pkgf_lorenc_seq");
    let ws_str = ws.path().to_string_lossy().to_string();

    // Step 1: Export DN110 Alu (Aluminum6061) -> linked.step, Steel (AlloySteel42CrMo4) -> steel.step (no sidecars)
    let mut alu_doc = PartDocument::load_from_file(&dn110_example_path()).expect("load dn110");
    alu_doc.material = MaterialKind::Aluminum6061;
    let alu_out = alu_doc.rebuild(0.25);
    let alu_solid = alu_out.solid.as_ref().expect("dn110 solid");
    let linked_step = ws.path().join("linked.step");
    let exp_alu =
        export_step_with_semantic_material(&alu_doc, alu_solid, &linked_step).expect("export alu");
    let alu_sha = exp_alu.step_sha256;
    assert!(!linked_step.with_extension("pmi.json").exists());

    let mut steel_doc = alu_doc.clone();
    steel_doc.material = MaterialKind::AlloySteel42CrMo4;
    let steel_step = ws.path().join("steel.step");
    let exp_steel = export_step_with_semantic_material(&steel_doc, alu_solid, &steel_step)
        .expect("export steel");
    let steel_sha = exp_steel.step_sha256;
    assert!(!steel_step.with_extension("pmi.json").exists());
    assert_ne!(alu_sha, steel_sha);

    // Step 2: Batch `cad_open linked.step` -> `cad_save linked.hcad`.
    //         Fresh CLI `verify linked.hcad --max-mass-kg 1 --no-gdt` -> PASS 0.5590893 kg (exit 0)!
    let b_create = ws.write_json(
        "step2_create_linked.json",
        &json!([
            { "tool": "cad_open", "args": { "path": "linked.step" } },
            { "tool": "cad_save", "args": { "path": "linked.hcad" } }
        ]),
    );
    let out_b2 = run_cli(
        &[
            "--workspace-root",
            &ws_str,
            "batch",
            b_create.to_str().unwrap(),
        ],
        ws.path(),
    );
    assert!(
        out_b2.status.success(),
        "step2 batch failed: {}",
        String::from_utf8_lossy(&out_b2.stdout)
    );
    let out_v2 = run_cli(
        &[
            "--workspace-root",
            &ws_str,
            "verify",
            "linked.hcad",
            "--max-mass-kg",
            "1",
            "--no-gdt",
        ],
        ws.path(),
    );
    assert!(
        out_v2.status.success(),
        "step2 baseline verify must PASS: {}",
        String::from_utf8_lossy(&out_v2.stdout)
    );
    let j_v2 = parse_stdout_json(&out_v2);
    assert_eq!(j_v2["overall_verdict"], "PASS");
    assert_eq!(j_v2["source_drift_detected"], false);
    assert!(j_v2["linked_source_audit"].is_object());
    let base_mass = j_v2["verified_mass_kg"]
        .as_f64()
        .expect("alu verified mass");
    assert!((base_mass - 0.559_089_3).abs() < 1e-3, "got {base_mass}");

    // Step 3: Replace ONLY linked.step with steel.step (same geometry, different SHA):
    //   - Fresh raw STEP verify -> FAIL exit 1 (~1.62550036 kg)
    //   - Fresh linked.hcad verify -> NOT_VERIFIED exit 1 (NEVER old Alu 0.559 kg PASS!)
    //   - Fresh linked.hcad FEM & Modal -> BLOCKED exit 1
    //   - Batch `cad_open linked.hcad -> cad_save reopened.hcad` -> NEVER carries old SHA or Verified status!
    std::fs::copy(&steel_step, &linked_step).expect("overwrite linked.step with steel.step");

    let out_raw = run_cli(
        &[
            "--workspace-root",
            &ws_str,
            "verify",
            "linked.step",
            "--max-mass-kg",
            "1",
            "--no-gdt",
        ],
        ws.path(),
    );
    assert!(!out_raw.status.success(), "raw steel STEP must FAIL exit 1");
    let j_raw = parse_stdout_json(&out_raw);
    assert_eq!(j_raw["overall_verdict"], "FAIL");
    let raw_steel_mass = j_raw["verified_mass_kg"].as_f64().expect("steel mass");
    assert!(
        (raw_steel_mass - 1.625_500_36).abs() < 1e-3,
        "got {raw_steel_mass}"
    );

    let out_v3 = run_cli(
        &[
            "--workspace-root",
            &ws_str,
            "verify",
            "linked.hcad",
            "--max-mass-kg",
            "1",
            "--no-gdt",
        ],
        ws.path(),
    );
    assert!(
        !out_v3.status.success(),
        "drifted linked.hcad verify must exit 1"
    );
    let j_v3 = parse_stdout_json(&out_v3);
    assert_eq!(j_v3["overall_verdict"], "NOT_VERIFIED");
    assert_eq!(j_v3["material_status"], "unassigned_unknown");
    assert!(j_v3["verified_mass_kg"].is_null());
    assert_eq!(j_v3["source_drift_detected"], true);
    assert_eq!(
        j_v3["detected_live_source_sha256"].as_str(),
        Some(steel_sha.as_str())
    );
    assert_eq!(j_v3["detected_live_material"], "AlloySteel42CrMo4");
    assert!(j_v3["source_drift_reason"].as_str().is_some());
    assert_eq!(j_v3["linked_source_audit"]["drift_detected"], true);

    let out_fem3 = run_cli(
        &[
            "--workspace-root",
            &ws_str,
            "fem",
            "linked.hcad",
            "--mesher",
            "hex8",
            "--res",
            "4",
        ],
        ws.path(),
    );
    assert!(
        !out_fem3.status.success(),
        "FEM on drifted linked.hcad must exit 1"
    );
    let j_fem3 = parse_stdout_json(&out_fem3);
    assert_eq!(j_fem3["ok"], false);
    assert_eq!(j_fem3["details"]["source_drift_detected"], true);

    let b_reopen = ws.write_json(
        "step3_reopen_save.json",
        &json!([
            { "tool": "cad_open", "args": { "path": "linked.hcad" } },
            { "tool": "cad_save", "args": { "path": "reopened.hcad" } }
        ]),
    );
    let out_b3 = run_cli(
        &[
            "--workspace-root",
            &ws_str,
            "batch",
            b_reopen.to_str().unwrap(),
        ],
        ws.path(),
    );
    assert!(
        out_b3.status.success(),
        "step3 reopen+save batch failed: {}",
        String::from_utf8_lossy(&out_b3.stdout)
    );
    let reopened_json: Value = serde_json::from_str(
        &std::fs::read_to_string(ws.path().join("reopened.hcad")).expect("read reopened.hcad"),
    )
    .expect("parse reopened.hcad");
    assert_eq!(reopened_json["material_status"], "unassigned_unknown");
    assert_eq!(
        reopened_json["material_provenance"]["status"],
        "unassigned_unknown"
    );
    assert_eq!(
        reopened_json["material_provenance"]["source_drift_detected"],
        true
    );
    assert_eq!(
        reopened_json["material_provenance"]["linked_source_sha256"].as_str(),
        Some(steel_sha.as_str())
    );
    assert_ne!(
        reopened_json["material_provenance"]["linked_source_sha256"].as_str(),
        Some(alu_sha.as_str())
    );

    let out_v3_re = run_cli(
        &[
            "--workspace-root",
            &ws_str,
            "verify",
            "reopened.hcad",
            "--max-mass-kg",
            "1",
            "--no-gdt",
        ],
        ws.path(),
    );
    assert!(!out_v3_re.status.success());
    let j_v3_re = parse_stdout_json(&out_v3_re);
    assert_eq!(j_v3_re["overall_verdict"], "NOT_VERIFIED");

    // Step 5A (same-geom Steel): Explicit user-confirmed refresh -> adopts Steel (~1.6255 kg) -> FAIL (exit 1)!
    let out_v5a = run_cli(
        &[
            "--workspace-root",
            &ws_str,
            "verify",
            "linked.hcad",
            "--confirm-linked-source-refresh",
            "--max-mass-kg",
            "1",
            "--no-gdt",
        ],
        ws.path(),
    );
    assert!(
        !out_v5a.status.success(),
        "confirmed Steel 1.6255 kg must FAIL exit 1"
    );
    let j_v5a = parse_stdout_json(&out_v5a);
    assert_eq!(j_v5a["overall_verdict"], "FAIL");
    assert_eq!(j_v5a["material_status"], "imported_step_semantic_verified");
    assert_eq!(j_v5a["source_drift_detected"], false);
    assert!((j_v5a["verified_mass_kg"].as_f64().unwrap_or(0.0) - 1.625_500_36).abs() < 1e-3);

    // Step 4: Replace linked.step with sample_flange Steel (CHANGED geometry 207070.11 -> 208317.35 mm³):
    //   - linked.hcad rebuilds exact new volume (~208,317.35 mm³) while failing closed NOT_VERIFIED (exit 1)
    //     (NEVER 0.56245685 kg Alu PASS!)
    let mut sample_steel_doc = PartDocument::sample_hainbuch_flange();
    sample_steel_doc.material = MaterialKind::AlloySteel42CrMo4;
    let sample_steel_out = sample_steel_doc.rebuild(0.25);
    let sample_steel_solid = sample_steel_out
        .solid
        .as_ref()
        .expect("sample_flange solid");
    let sample_steel_step = ws.path().join("sample_flange_steel.step");
    export_step_with_semantic_material(&sample_steel_doc, sample_steel_solid, &sample_steel_step)
        .expect("export sample_flange steel");
    std::fs::copy(&sample_steel_step, &linked_step)
        .expect("replace linked.step with sample_flange");

    let out_v4 = run_cli(
        &[
            "--workspace-root",
            &ws_str,
            "verify",
            "linked.hcad",
            "--max-mass-kg",
            "1",
            "--no-gdt",
        ],
        ws.path(),
    );
    assert!(
        !out_v4.status.success(),
        "changed-geom swapped linked.hcad must exit 1"
    );
    let j_v4 = parse_stdout_json(&out_v4);
    assert_eq!(j_v4["overall_verdict"], "NOT_VERIFIED");
    assert_eq!(j_v4["material_status"], "unassigned_unknown");
    assert!(j_v4["verified_mass_kg"].is_null());
    assert_eq!(j_v4["source_drift_detected"], true);
    let rebuilt_vol = j_v4["volume_mm3"].as_f64().unwrap_or(0.0);
    assert!(
        (rebuilt_vol - 208_317.35).abs() < 2.0,
        "linked.hcad must rebuild exact new sample_flange volume (~208317.35 mm³), got {rebuilt_vol}"
    );

    // Step 5B (changed-geom Steel): Explicit user-confirmed refresh via Batch `cad_set_parameter`
    //   adopts Steel (~1.6353 kg) -> save confirmed.hcad -> fresh CLI verify truthfully FAILs (exit 1)!
    let b_confirm = ws.write_json(
        "step5_confirm_refresh.json",
        &json!([
            { "tool": "cad_open", "args": { "path": "linked.hcad" } },
            { "tool": "cad_set_parameter", "args": { "confirm_linked_source_refresh": true } },
            { "tool": "cad_save", "args": { "path": "confirmed_sample_steel.hcad" } }
        ]),
    );
    let out_b5 = run_cli(
        &[
            "--workspace-root",
            &ws_str,
            "batch",
            b_confirm.to_str().unwrap(),
        ],
        ws.path(),
    );
    assert!(
        out_b5.status.success(),
        "step5 confirm batch failed: {}",
        String::from_utf8_lossy(&out_b5.stdout)
    );
    let j_b5 = parse_stdout_json(&out_b5);
    assert_eq!(
        j_b5["results"][1]["result"]["linked_source_refresh_confirmed"],
        true
    );
    assert_eq!(
        j_b5["results"][1]["result"]["material"],
        "AlloySteel42CrMo4"
    );
    assert_eq!(j_b5["results"][1]["result"]["source_drift_detected"], false);

    let out_v5b = run_cli(
        &[
            "--workspace-root",
            &ws_str,
            "verify",
            "confirmed_sample_steel.hcad",
            "--max-mass-kg",
            "1",
            "--no-gdt",
        ],
        ws.path(),
    );
    assert!(
        !out_v5b.status.success(),
        "confirmed sample_flange Steel (1.6353 kg) must FAIL exit 1"
    );
    let j_v5b = parse_stdout_json(&out_v5b);
    assert_eq!(j_v5b["overall_verdict"], "FAIL");
    assert_eq!(j_v5b["material_status"], "imported_step_semantic_verified");
    assert_eq!(j_v5b["source_drift_detected"], false);
    assert!((j_v5b["verified_mass_kg"].as_f64().unwrap_or(0.0) - 1.635_291_21).abs() < 1e-3);
}

// =============================================================================
// TEST 5: PACKAGE F — PLAIN/MISSING/SIDECAR/LEGACY 48f0bc81/EXPLICIT/NATIVE
// =============================================================================

#[test]
fn package_f_plain_missing_sidecar_legacy_48f0bc81_explicit_and_native_cli_mcp() {
    let ws = TempWorkspace::new("pkgf_edge_cases");
    let ws_str = ws.path().to_string_lossy().to_string();

    let mut alu_doc = PartDocument::load_from_file(&dn110_example_path()).expect("load dn110");
    alu_doc.material = MaterialKind::Aluminum6061;
    let alu_out = alu_doc.rebuild(0.25);
    let alu_solid = alu_out.solid.as_ref().expect("dn110 solid");

    // Master files: semantic Alu STEP, semantic Steel STEP, plain (no material) STEP
    let alu_master = ws.path().join("alu_master.step");
    export_step_with_semantic_material(&alu_doc, alu_solid, &alu_master).expect("export alu");
    let mut steel_src = alu_doc.clone();
    steel_src.material = MaterialKind::AlloySteel42CrMo4;
    let steel_master = ws.path().join("steel_master.step");
    let exp_steel = export_step_with_semantic_material(&steel_src, alu_solid, &steel_master)
        .expect("export steel");
    let plain_master = ws.path().join("plain_master.step");
    alu_solid.export_step(&plain_master).expect("export plain");
    let plain_bytes = std::fs::read(&plain_master).expect("read plain");
    let plain_sha = sha256_hex(&plain_bytes);

    // -------------------------------------------------------------------------
    // A. Swap with plain/unknown STEP -> NOT_VERIFIED, refresh without material fails,
    //    refresh with explicit material="6061" succeeds & passes max_mass=1 kg!
    // -------------------------------------------------------------------------
    let step_plain_case = ws.path().join("swap_plain.step");
    std::fs::copy(&alu_master, &step_plain_case).expect("copy alu");
    let (doc_p, _) = PartDocument::import_from_cad_file(&step_plain_case, 0.25).expect("import");
    doc_p
        .save_to_file(&ws.path().join("swap_plain.hcad"))
        .expect("save");
    std::fs::copy(&plain_master, &step_plain_case).expect("swap with plain");

    let out_vp = run_cli(
        &[
            "--workspace-root",
            &ws_str,
            "verify",
            "swap_plain.hcad",
            "--max-mass-kg",
            "1",
            "--no-gdt",
        ],
        ws.path(),
    );
    assert!(!out_vp.status.success());
    assert_eq!(
        parse_stdout_json(&out_vp)["overall_verdict"],
        "NOT_VERIFIED"
    );

    // Refresh without material fails closed on plain STEP
    let out_ref_fail = run_cli(
        &[
            "--workspace-root",
            &ws_str,
            "verify",
            "swap_plain.hcad",
            "--confirm-linked-source-refresh",
            "--max-mass-kg",
            "1",
            "--no-gdt",
        ],
        ws.path(),
    );
    assert!(!out_ref_fail.status.success());
    assert_eq!(parse_stdout_json(&out_ref_fail)["ok"], false);

    // Refresh WITH explicit --material 6061 succeeds -> PASS (0.559 kg)
    let out_ref_ok = run_cli(
        &[
            "--workspace-root",
            &ws_str,
            "verify",
            "swap_plain.hcad",
            "--confirm-linked-source-refresh",
            "--material",
            "6061",
            "--max-mass-kg",
            "1",
            "--no-gdt",
        ],
        ws.path(),
    );
    assert!(
        out_ref_ok.status.success(),
        "refresh with --material 6061 failed: {}",
        String::from_utf8_lossy(&out_ref_ok.stdout)
    );
    let j_ref_ok = parse_stdout_json(&out_ref_ok);
    assert_eq!(j_ref_ok["overall_verdict"], "PASS");
    assert_eq!(j_ref_ok["material_status"], "explicit_user_assigned");

    // -------------------------------------------------------------------------
    // B. Missing/deleted linked STEP -> fails closed, FEM blocked, refresh fails closed!
    // -------------------------------------------------------------------------
    let step_del = ws.path().join("deleted_src.step");
    std::fs::copy(&alu_master, &step_del).expect("copy");
    let (doc_del, _) = PartDocument::import_from_cad_file(&step_del, 0.25).expect("import");
    doc_del
        .save_to_file(&ws.path().join("deleted_src.hcad"))
        .expect("save");
    std::fs::remove_file(&step_del).expect("delete linked step");

    let out_vdel = run_cli(
        &[
            "--workspace-root",
            &ws_str,
            "verify",
            "deleted_src.hcad",
            "--max-mass-kg",
            "1",
            "--no-gdt",
        ],
        ws.path(),
    );
    assert!(!out_vdel.status.success());
    let j_vdel = parse_stdout_json(&out_vdel);
    assert_eq!(j_vdel["material_status"], "unassigned_unknown");
    assert_eq!(j_vdel["source_drift_detected"], true);
    assert_eq!(
        j_vdel["linked_source_audit"]["entries"][0]["status"],
        "source_missing_or_unreadable"
    );
    assert!(!run_cli(
        &[
            "--workspace-root",
            &ws_str,
            "fem",
            "deleted_src.hcad",
            "--mesher",
            "hex8",
            "--res",
            "4"
        ],
        ws.path()
    )
    .status
    .success());
    assert!(!run_cli(
        &[
            "--workspace-root",
            &ws_str,
            "verify",
            "deleted_src.hcad",
            "--confirm-linked-source-refresh",
            "--material",
            "6061",
            "--max-mass-kg",
            "1",
            "--no-gdt",
        ],
        ws.path()
    )
    .status
    .success());

    // -------------------------------------------------------------------------
    // C. Sidecar tamper & removal (AP242 + sealed sidecar) -> fail closed!
    // -------------------------------------------------------------------------
    let ap_step = ws.path().join("ap_sidecar.step");
    let drw_cfg = DrawingDocument::for_part(&alu_doc);
    let drw = generate_drawing(
        &alu_doc,
        alu_solid,
        &alu_out.mesh,
        &alu_out.mass_props,
        alu_out.mass_grams,
        &drw_cfg,
    );
    export_document_step_ap242_with_fidelity(
        &alu_doc,
        alu_solid,
        &drw,
        &ap_step,
        Some(&alu_out.tnp_registry),
        false,
        StepAp242ExportFidelityPolicy::StrictLossless,
    )
    .expect("export ap242");
    let (doc_ap, _) = PartDocument::import_from_cad_file(&ap_step, 0.25).expect("import ap242");
    doc_ap
        .save_to_file(&ws.path().join("ap_sidecar.hcad"))
        .expect("save ap_sidecar.hcad");

    // Tamper sidecar -> NOT_VERIFIED, refresh(None) fails closed
    let sc_path = ap_step.with_extension("pmi.json");
    std::fs::write(
        &sc_path,
        r#"{"schema":"AP242DIS","step_sha256":"0000000000000000000000000000000000000000000000000000000000000000","material_kind":"AlloySteel42CrMo4"}"#,
    )
    .expect("tamper sidecar");
    let out_vtamp = run_cli(
        &[
            "--workspace-root",
            &ws_str,
            "verify",
            "ap_sidecar.hcad",
            "--max-mass-kg",
            "1",
            "--no-gdt",
        ],
        ws.path(),
    );
    assert!(!out_vtamp.status.success());
    let j_vtamp = parse_stdout_json(&out_vtamp);
    assert_eq!(j_vtamp["overall_verdict"], "NOT_VERIFIED");
    assert_eq!(j_vtamp["source_drift_detected"], true);
    assert!(!run_cli(
        &[
            "--workspace-root",
            &ws_str,
            "verify",
            "ap_sidecar.hcad",
            "--confirm-linked-source-refresh",
            "--max-mass-kg",
            "1",
            "--no-gdt",
        ],
        ws.path()
    )
    .status
    .success());

    // Remove sidecar -> NOT_VERIFIED
    std::fs::remove_file(&sc_path).expect("remove sidecar");
    let out_vrem = run_cli(
        &[
            "--workspace-root",
            &ws_str,
            "verify",
            "ap_sidecar.hcad",
            "--max-mass-kg",
            "1",
            "--no-gdt",
        ],
        ws.path(),
    );
    assert!(!out_vrem.status.success());
    assert_eq!(
        parse_stdout_json(&out_vrem)["overall_verdict"],
        "NOT_VERIFIED"
    );

    // -------------------------------------------------------------------------
    // D. Real legacy 48f0bc81 missing-`material_status` .hcad AND embedded .hcproj!
    // -------------------------------------------------------------------------
    let tagged_step = ws.path().join("legacy_tagged.step");
    std::fs::copy(&alu_master, &tagged_step).expect("copy tagged alu step");
    let mut legacy_doc = PartDocument::empty("legacy_tagged");
    legacy_doc.material = MaterialKind::AlloySteel42CrMo4;
    legacy_doc.push_feature(
        "CAD_Import_legacy_tagged",
        FeatureKind::ImportedStep { path: tagged_step },
    );
    let legacy_json = serde_json::to_string_pretty(&legacy_doc).expect("serialize legacy");
    let legacy_val: Value = serde_json::from_str(&legacy_json).expect("parse legacy");
    assert!(legacy_val.get("material_status").is_none());
    std::fs::write(ws.path().join("legacy_48f0bc81.hcad"), &legacy_json)
        .expect("write legacy.hcad");
    ProjectPackage::from_part(legacy_doc, None, None)
        .save_hcproj(&ws.path().join("legacy_48f0bc81.hcproj"))
        .expect("save legacy.hcproj");

    for fname in ["legacy_48f0bc81.hcad", "legacy_48f0bc81.hcproj"] {
        let out_leg = run_cli(
            &[
                "--workspace-root",
                &ws_str,
                "verify",
                fname,
                "--min-mass-kg",
                "1",
                "--no-gdt",
            ],
            ws.path(),
        );
        assert!(
            !out_leg.status.success(),
            "{fname} must NEVER falsely PASS as synthetic Steel"
        );
        let j_leg = parse_stdout_json(&out_leg);
        assert_eq!(j_leg["overall_verdict"], "NOT_VERIFIED", "{fname}: {j_leg}");
        assert_eq!(j_leg["material_status"], "unassigned_unknown");
        assert!(j_leg["verified_mass_kg"].is_null());
        assert_eq!(j_leg["detected_live_material"], "Aluminum6061");

        // Explicit refresh recovers true ISO 10303 Alu (0.559 kg) -> min-mass-kg 1 truthfully FAILs!
        let out_leg_ref = run_cli(
            &[
                "--workspace-root",
                &ws_str,
                "verify",
                fname,
                "--confirm-linked-source-refresh",
                "--min-mass-kg",
                "1",
                "--no-gdt",
            ],
            ws.path(),
        );
        assert!(!out_leg_ref.status.success());
        let j_leg_ref = parse_stdout_json(&out_leg_ref);
        assert_eq!(j_leg_ref["overall_verdict"], "FAIL");
        assert_eq!(
            j_leg_ref["material_status"],
            "imported_step_semantic_verified"
        );
        assert!((j_leg_ref["verified_mass_kg"].as_f64().unwrap_or(0.0) - 0.559_089_3).abs() < 1e-3);
    }

    // -------------------------------------------------------------------------
    // E. ExplicitUserAssigned lifecycle on linked STEP + native .hcad unaffected!
    // -------------------------------------------------------------------------
    let exp_step = ws.path().join("explicit_step.step");
    std::fs::write(&exp_step, &plain_bytes).expect("write plain");
    let alu_seal = compute_sidecar_material_seal_sha256(
        &plain_sha,
        alu_out.mass_props.volume_mm3,
        alu_out.mass_props.num_faces,
        MaterialKind::Aluminum6061,
        2.70,
    );
    assert_eq!(alu_seal.len(), 64);

    // Assign explicit Aluminum6061 via MCP cad_set_parameter -> save -> unchanged verify PASS!
    let mut srv = McpServer::new(
        AgentSession::new_empty("ExplicitLife").with_workspace_root(Some(ws.path().to_path_buf())),
    );
    let (e_o, j_o) = mcp_call_tool(
        &mut srv,
        1,
        "cad_open",
        json!({ "path": "explicit_step.step" }),
    );
    assert!(!e_o);
    assert_eq!(j_o["material_status"], "unassigned_unknown");
    let (e_m, j_m) = mcp_call_tool(
        &mut srv,
        2,
        "cad_set_parameter",
        json!({ "material": "6061" }),
    );
    assert!(!e_m);
    assert_eq!(j_m["material_status"], "explicit_user_assigned");
    assert_eq!(
        j_m["material_provenance"]["linked_source_sha256"].as_str(),
        Some(plain_sha.as_str())
    );
    let (e_s, _) = mcp_call_tool(
        &mut srv,
        3,
        "cad_save",
        json!({ "path": "explicit_linked.hcad" }),
    );
    assert!(!e_s);

    let out_exp_ok = run_cli(
        &[
            "--workspace-root",
            &ws_str,
            "verify",
            "explicit_linked.hcad",
            "--max-mass-kg",
            "1",
            "--no-gdt",
        ],
        ws.path(),
    );
    assert!(out_exp_ok.status.success());
    assert_eq!(parse_stdout_json(&out_exp_ok)["overall_verdict"], "PASS");

    // Swap linked file with Steel -> old ExplicitUserAssigned MUST invalidate!
    std::fs::copy(&steel_master, &exp_step).expect("swap explicit step with steel");
    let out_exp_sw = run_cli(
        &[
            "--workspace-root",
            &ws_str,
            "verify",
            "explicit_linked.hcad",
            "--max-mass-kg",
            "1",
            "--no-gdt",
        ],
        ws.path(),
    );
    assert!(!out_exp_sw.status.success());
    let j_exp_sw = parse_stdout_json(&out_exp_sw);
    assert_eq!(j_exp_sw["overall_verdict"], "NOT_VERIFIED");
    assert_eq!(j_exp_sw["material_status"], "unassigned_unknown");
    assert_eq!(
        j_exp_sw["detected_live_source_sha256"].as_str(),
        Some(exp_steel.step_sha256.as_str())
    );

    // Native .hcad (0 linked CAD features) stays 100% unaffected!
    alu_doc
        .save_to_file(&ws.path().join("native_dn110_alu.hcad"))
        .expect("save native alu");
    let out_nat = run_cli(
        &[
            "--workspace-root",
            &ws_str,
            "verify",
            "native_dn110_alu.hcad",
            "--max-mass-kg",
            "1",
            "--no-gdt",
        ],
        ws.path(),
    );
    assert!(out_nat.status.success());
    let j_nat = parse_stdout_json(&out_nat);
    assert_eq!(j_nat["overall_verdict"], "PASS");
    assert_eq!(j_nat["source_drift_detected"], false);
    assert!(j_nat["linked_source_audit"].is_null());
}

// =============================================================================
// TEST 6: PACKAGE D & E PARITY — DYNAMIC OCCT VERSION, E1 & E3 EVIDENCE GATES
// =============================================================================

#[test]
fn package_d_and_e_occt_version_and_unassigned_fem_physical_validity_modal_gates() {
    let ws = TempWorkspace::new("pkgde_parity");
    let ws_str = ws.path().to_string_lossy().to_string();

    // 1. Package D: dynamic OCCT version non-empty & zero hardcoded "OpenCASCADE 7.9" in hainbuch-agent/src
    let occt_ver = hainbuch_kernel::occt_version();
    assert!(
        !occt_ver.trim().is_empty(),
        "occt_version() must be non-empty"
    );
    let agent_src = Path::new(env!("CARGO_MANIFEST_DIR")).join("src");
    for rel in [
        "lib.rs",
        "session.rs",
        "mcp.rs",
        "render.rs",
        "bin/hainbuch-cli.rs",
        "bin/hainbuch-mcp.rs",
    ] {
        let text = std::fs::read_to_string(agent_src.join(rel)).expect("read agent src");
        assert!(
            !text.contains("OpenCASCADE 7.9") && !text.contains("7.9.3"),
            "hardcoded OCCT 7.9 version string found in crates/hainbuch-agent/src/{rel}"
        );
    }

    // 2. Package E1: UnassignedUnknown plain STEP blocks FEM, Modal, and Evidence Graph policies!
    let alu_doc = PartDocument::load_from_file(&dn110_example_path()).expect("load dn110");
    let alu_out = alu_doc.rebuild(0.25);
    let plain_step = ws.path().join("e1_plain.step");
    alu_out
        .solid
        .as_ref()
        .expect("solid")
        .export_step(&plain_step)
        .expect("export plain");

    let mut srv = McpServer::new(
        AgentSession::new_empty("PkgE_Mcp").with_workspace_root(Some(ws.path().to_path_buf())),
    );
    let (err_o, _) = mcp_call_tool(&mut srv, 1, "cad_open", json!({ "path": "e1_plain.step" }));
    assert!(!err_o);
    assert_eq!(
        srv.session.doc.material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );

    let (err_fem, _) = mcp_call_tool(
        &mut srv,
        2,
        "cad_run_fem",
        json!({ "mesher": "hex8", "grid_resolution": 4 }),
    );
    assert!(err_fem, "E1: FEM must reject UnassignedUnknown");

    let (err_mod, _) = mcp_call_tool(
        &mut srv,
        3,
        "cad_modal_analysis",
        json!({ "num_modes": 2, "mesher": "hex8", "grid_resolution": 4 }),
    );
    assert!(err_mod, "E1: Modal must reject UnassignedUnknown");

    let (err_ver, j_ver) = mcp_call_tool(
        &mut srv,
        4,
        "cad_verify_engineering",
        json!({
            "verify_pmi_gdt": false,
            "build_evidence_graph": true,
            "validation_policy": "concept_design"
        }),
    );
    assert!(!err_ver);
    assert_eq!(j_ver["ok"], false);
    assert_eq!(j_ver["release_allowed"], false);
    assert_eq!(j_ver["evidence_graph"]["release_allowed"], false);
    assert_eq!(
        j_ver["evidence_graph"]["nodes"][NODE_MATERIAL]["status"],
        "NotVerified"
    );

    // 3. Package E3: Large-deformation / yield-exceeded linear FEM physical_validity propagates
    //    through cad_run_fem (ok: false, overall_verdict: FAIL) AND cad_verify_engineering evidence graph!
    let mut beam_doc = PartDocument::empty("SlenderBeam_E3");
    beam_doc.assign_material_explicit(MaterialKind::Aluminum6061);
    let mut bsk = Sketch2D::new();
    bsk.add_rectangle(0.0, 0.0, 10.0, 10.0, false);
    let f_bsk = beam_doc.push_feature(
        "BeamSketch",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: bsk,
        },
    );
    beam_doc.push_feature(
        "BeamExtrude",
        FeatureKind::ExtrudeBoss {
            sketch_id: f_bsk,
            depth_mm: 120.0,
            symmetric: false,
            reverse: false,
        },
    );
    let beam_path = ws.path().join("slender_beam.hcad");
    beam_doc.save_to_file(&beam_path).expect("save beam");

    let out_fem_fail = run_cli(
        &[
            "--workspace-root",
            &ws_str,
            "fem",
            "slender_beam.hcad",
            "--mesher",
            "tet10",
            "--res",
            "6",
            "--fixed",
            "bottom",
            "--load",
            "top",
            "--fx",
            "50000",
            "--fy",
            "0",
            "--fz",
            "0",
        ],
        ws.path(),
    );
    assert!(
        !out_fem_fail.status.success(),
        "E3: extreme lateral load causing large deformation/yield must exit non-zero"
    );
    let j_ff = parse_stdout_json(&out_fem_fail);
    assert_eq!(j_ff["ok"], false);
    assert_eq!(j_ff["overall_verdict"], "FAIL");
    assert_eq!(j_ff["safety_release_allowed"], false);
    let pv = j_ff["physical_validity"]["verdict"].as_str().unwrap_or("");
    assert!(
        pv.starts_with("FAIL_"),
        "expected physical_validity.verdict FAIL_*, got: {} (full={})",
        pv,
        j_ff["physical_validity"]
    );
    assert!(
        j_ff["physical_validity"]["yield_exceeded"] == true
            || j_ff["physical_validity"]["large_deformation_invalidates_linear_theory"] == true,
        "expected yield or large-deformation invalidation flag: {}",
        j_ff["physical_validity"]
    );

    // Same extreme solve inside MCP session attaches failing NODE_STRUCTURAL_FEM -> verify blocks release!
    let (e_bo, _) = mcp_call_tool(
        &mut srv,
        5,
        "cad_open",
        json!({ "path": "slender_beam.hcad" }),
    );
    assert!(!e_bo);
    let (_, j_m_fem) = mcp_call_tool(
        &mut srv,
        6,
        "cad_run_fem",
        json!({
            "mesher": "tet10",
            "grid_resolution": 6,
            "fixed_side": "bottom",
            "load_side": "top",
            "force_n": [50000.0, 0.0, 0.0],
            "attach_evidence": true
        }),
    );
    assert_eq!(j_m_fem["ok"], false);
    assert_eq!(j_m_fem["overall_verdict"], "FAIL");
    assert_eq!(j_m_fem["evidence_attached"], true);

    let (_, j_m_ver) = mcp_call_tool(
        &mut srv,
        7,
        "cad_verify_engineering",
        json!({
            "verify_pmi_gdt": false,
            "build_evidence_graph": true,
            "validation_policy": "industrial_release"
        }),
    );
    assert_eq!(j_m_ver["ok"], false);
    assert_eq!(j_m_ver["release_allowed"], false);
    assert_eq!(j_m_ver["evidence_graph"]["release_allowed"], false);
    assert_eq!(
        j_m_ver["evidence_graph"]["nodes"][NODE_STRUCTURAL_FEM]["status"],
        "Failed"
    );
    assert_eq!(
        j_m_ver["evidence_graph"]["nodes"][NODE_STRUCTURAL_FEM]["verdict"],
        "FAIL"
    );

    // 4. Package E3-B: Modal analysis reports sealed numerical_eigen_converged, convergence, release_bindable
    let (e_mod_ok, j_mod_ok) = mcp_call_tool(
        &mut srv,
        8,
        "cad_modal_analysis",
        json!({
            "num_modes": 2,
            "mesher": "tet10",
            "grid_resolution": 5,
            "fixed_side": "bottom"
        }),
    );
    assert!(!e_mod_ok, "modal on verified beam failed: {j_mod_ok}");
    assert_eq!(j_mod_ok["integrity_verified"], true);
    assert_eq!(j_mod_ok["model_binding_verified"], true);
    assert_eq!(j_mod_ok["numerical_eigen_converged"], true);
    assert!(j_mod_ok["convergence"].is_object());
    assert!(j_mod_ok["release_bindable"].is_boolean());
}

// =============================================================================
// TEST 7: PACKAGE F DRAWING FOLLOW-UP — SVG / PDF / DXF TITLE BLOCK MASS & DRIFT
// =============================================================================

#[test]
fn package_f_drawing_svg_pdf_dxf_unverified_and_drifted_never_print_zero_mass_cli_session() {
    let ws = TempWorkspace::new("pkgf_drawing_mass");
    let ws_str = ws.path().to_string_lossy().to_string();

    // Prepare verified Alu DN110 native .hcad, plain STEP .hcad, and drifted linked STEP .hcad
    let mut alu_doc = PartDocument::load_from_file(&dn110_example_path()).expect("load dn110");
    alu_doc.material = MaterialKind::Aluminum6061;
    let alu_out = alu_doc.rebuild(0.25);
    let alu_solid = alu_out.solid.as_ref().expect("dn110 solid");
    alu_doc
        .save_to_file(&ws.path().join("alu.hcad"))
        .expect("save alu.hcad");

    // Plain (unverified) STEP -> plain.hcad
    let plain_step = ws.path().join("plain.step");
    alu_solid
        .export_step(&plain_step)
        .expect("export plain STEP");
    let (plain_doc, _) =
        PartDocument::import_from_cad_file(&plain_step, 0.25).expect("import plain");
    assert_eq!(
        plain_doc.material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );
    plain_doc
        .save_to_file(&ws.path().join("plain.hcad"))
        .expect("save plain.hcad");

    // Linked Alu STEP -> linked.hcad, then swap linked.step on disk with Steel STEP -> drifted!
    let linked_step = ws.path().join("linked.step");
    export_step_with_semantic_material(&alu_doc, alu_solid, &linked_step)
        .expect("export linked alu");
    let (linked_doc, _) =
        PartDocument::import_from_cad_file(&linked_step, 0.25).expect("import linked alu");
    linked_doc
        .save_to_file(&ws.path().join("linked.hcad"))
        .expect("save linked.hcad");

    let mut steel_doc = alu_doc.clone();
    steel_doc.material = MaterialKind::AlloySteel42CrMo4;
    let steel_step = ws.path().join("steel.step");
    export_step_with_semantic_material(&steel_doc, alu_solid, &steel_step).expect("export steel");
    std::fs::copy(&steel_step, &linked_step).expect("swap linked.step with steel.step");

    // 1. Plain STEP `plain.hcad` -> SVG / PDF / DXF Draft exports succeed, print "UNBEKANNT / N/A", ZERO "0.0 g"!
    for ext in ["svg", "pdf", "dxf"] {
        let out_name = format!("plain.{ext}");
        let out = run_cli(
            &[
                "--workspace-root",
                &ws_str,
                "drawing",
                "plain.hcad",
                &out_name,
            ],
            ws.path(),
        );
        assert!(
            out.status.success(),
            "CLI drawing plain.hcad -> {out_name} must succeed as Draft: {}",
            String::from_utf8_lossy(&out.stdout)
        );
        let j = parse_stdout_json(&out);
        assert_eq!(j["ok"], true);
        assert_eq!(j["mass_verified"], false);
        assert_eq!(j["title_block_mass_display"], "UNBEKANNT / N/A");
        assert_eq!(j["material_status"], "unassigned_unknown");
        assert_eq!(j["linked_source_drift_detected"], false);
        assert_eq!(j["is_approved"], false);
        assert_eq!(j["is_draft_unapproved"], true);
        assert!(j["verified_mass_kg"].is_null());

        let bytes = std::fs::read(ws.path().join(&out_name)).expect("read drawing output");
        let text = String::from_utf8_lossy(&bytes);
        assert!(
            text.contains("UNBEKANNT / N/A"),
            "{out_name} must contain 'UNBEKANNT / N/A' in title block"
        );
        assert!(
            !text.contains("0.0 g"),
            "{out_name} must NEVER print literal '0.0 g' on unverified material"
        );
    }

    // 2. Drifted linked STEP `linked.hcad` -> SVG / PDF / DXF Draft exports print "UNBEKANNT / N/A",
    //    ZERO "0.0 g" and ZERO stale "559.1 g", with linked_source_drift_detected == true!
    for ext in ["svg", "pdf", "dxf"] {
        let out_name = format!("drifted.{ext}");
        let out = run_cli(
            &[
                "--workspace-root",
                &ws_str,
                "drawing",
                "linked.hcad",
                &out_name,
            ],
            ws.path(),
        );
        assert!(
            out.status.success(),
            "CLI drawing drifted linked.hcad -> {out_name} must succeed as Draft: {}",
            String::from_utf8_lossy(&out.stdout)
        );
        let j = parse_stdout_json(&out);
        assert_eq!(j["ok"], true);
        assert_eq!(j["mass_verified"], false);
        assert_eq!(j["title_block_mass_display"], "UNBEKANNT / N/A");
        assert_eq!(j["material_status"], "unassigned_unknown");
        assert_eq!(j["linked_source_drift_detected"], true);
        assert!(j["linked_source_drift_reason"].as_str().is_some());
        assert_eq!(j["is_approved"], false);
        assert!(j["verified_mass_kg"].is_null());

        let bytes = std::fs::read(ws.path().join(&out_name)).expect("read drifted drawing");
        let text = String::from_utf8_lossy(&bytes);
        assert!(
            text.contains("UNBEKANNT / N/A"),
            "{out_name} must contain 'UNBEKANNT / N/A' when linked STEP drifted"
        );
        assert!(
            !text.contains("0.0 g"),
            "{out_name} must NEVER print literal '0.0 g' on drifted linked STEP"
        );
        assert!(
            !text.contains("559.1 g"),
            "{out_name} must NEVER print stale Alu '559.1 g' after Steel swap"
        );
    }

    // 3. Verified Alu control `alu.hcad` -> SVG / PDF / DXF print "559.1 g" with mass_verified == true!
    for ext in ["svg", "pdf", "dxf"] {
        let out_name = format!("alu.{ext}");
        let out = run_cli(
            &[
                "--workspace-root",
                &ws_str,
                "drawing",
                "alu.hcad",
                &out_name,
            ],
            ws.path(),
        );
        assert!(
            out.status.success(),
            "CLI drawing verified alu.hcad -> {out_name} failed: {}",
            String::from_utf8_lossy(&out.stdout)
        );
        let j = parse_stdout_json(&out);
        assert_eq!(j["ok"], true);
        assert_eq!(j["mass_verified"], true);
        assert_eq!(j["title_block_mass_display"], "559.1 g");
        assert_eq!(j["linked_source_drift_detected"], false);
        assert!(j["verified_mass_kg"]
            .as_f64()
            .is_some_and(|m| (m - 0.559_089_3).abs() < 1e-3));

        let bytes = std::fs::read(ws.path().join(&out_name)).expect("read alu drawing");
        let text = String::from_utf8_lossy(&bytes);
        assert!(
            text.contains("559.1 g"),
            "{out_name} must print verified Alu mass '559.1 g'"
        );
        assert!(
            !text.contains("UNBEKANNT / N/A"),
            "{out_name} must not print UNBEKANNT / N/A for verified Alu control"
        );
    }

    // 4. Already-open AgentSession live swap reconciliation in `cad_generate_drawing`:
    //    open valid linked Alu -> swap STEP on disk -> cad_generate_drawing immediately prints UNBEKANNT / N/A!
    let live_step = ws.path().join("live_swap.step");
    export_step_with_semantic_material(&alu_doc, alu_solid, &live_step).expect("export live alu");
    let (live_doc, _) = PartDocument::import_from_cad_file(&live_step, 0.25).expect("import live");
    live_doc
        .save_to_file(&ws.path().join("live_swap.hcad"))
        .expect("save live_swap.hcad");

    let mut sess = AgentSession::new_empty("LiveDrawingDrift")
        .with_workspace_root(Some(ws.path().to_path_buf()));
    let o_res = sess.call_tool("cad_open", &json!({ "path": "live_swap.hcad" }));
    assert!(!o_res.is_error);
    assert_eq!(
        o_res.payload["material_status"],
        "imported_step_semantic_verified"
    );

    // Overwrite live_swap.step on disk while session stays open!
    std::fs::copy(&steel_step, &live_step).expect("swap live_swap.step with steel");
    let drw_res = sess.call_tool(
        "cad_generate_drawing",
        &json!({ "format": "svg", "output_path": "live_drifted.svg" }),
    );
    assert!(
        !drw_res.is_error,
        "live drifted drawing failed: {}",
        drw_res.payload
    );
    assert_eq!(drw_res.payload["mass_verified"], false);
    assert_eq!(
        drw_res.payload["title_block_mass_display"],
        "UNBEKANNT / N/A"
    );
    assert_eq!(drw_res.payload["linked_source_drift_detected"], true);
    assert_eq!(drw_res.payload["material_status"], "unassigned_unknown");
    let live_svg = std::fs::read_to_string(ws.path().join("live_drifted.svg")).expect("read svg");
    assert!(live_svg.contains("UNBEKANNT / N/A"));
    assert!(!live_svg.contains("0.0 g"));
    assert!(!live_svg.contains("559.1 g"));
}
