//! Cycle 19C2 Phase 1B — CLI / Batch / MCP Assembly Material Identity, Content-Bound STEP Cache,
//! Authoritative Per-Leaf Assembly FEM & Gmsh Solver Provenance Lab.
//!
//! Spawns the real compiled `hainbuch-cli` binary (`CARGO_BIN_EXE_hainbuch-cli`) and exercises
//! `AgentSession` + `McpServer` end-to-end across all Cycle 19C2 deliverables:
//! - **P0 A**: Assembly material identity provenance (`all_materials_verified`,
//!   `unverified_material_components`, `verified_total_mass_grams`, `verified_mass_kg`,
//!   `verified_center_of_gravity_mm`, `has_material_source_drift`, per-leaf provenance),
//!   fail-closed mass-dependent exports (BOM CSV/JSON, URDF, offline mass report — sentinel 100%
//!   untouched / `0` bytes written), geometry-only exports staying allowed (STEP, STL, draft
//!   assembly drawing with `"UNBEKANNT / N/A"` and `approval_valid: false`), and explicit
//!   source-SHA-bound overrides (`assign_component_material_explicit`) + drift invalidation.
//! - **P1 B**: Content-bound STEP assembly cache invalidating immediately on identical `179,852` B
//!   length + identical `mtime` (`207,070.11 -> 208,317.35 mm³`) across full & lightweight modes.
//! - **P0 C**: Authoritative per-leaf assembly FEM (`capture_from_assembly_authoritative`) —
//!   reproducing Lorenc's exact stacked-Y `[Steel, Alu]` vs `[Alu, Alu]` vs `[Steel, Steel]`
//!   (`10.55 g` / `5.40 g` / `15.70 g`, `disp(All-Steel) < disp(Mixed) < disp(All-Alu)`),
//!   proving byte-identical `composite_material_sha256` & displacement regardless of whether an
//!   unrelated Alu or Steel DN110 part is active (`3.03x` bug eliminated), and fail-closed
//!   rejection of plain STEP / pre-19B4 legacy `.hcad` / drifted linked STEP assemblies.
//! - **Package D**: Exact `hainbuch-cli solver-info --json` & `cad_run_fem` Gmsh provenance
//!   (`gmsh_version`, `gmsh_resolved_path`, `gmsh_source`) + exact `.github/workflows/build-windows.yml`
//!   DN110 R1.0 (`Flansch_H=18 -> 20 mm`) conformal `Tet10` batch JSON sequence.
//!
//! ZERO `std::env::set_var` / `remove_var` calls (100% process-safe subprocess `.env(...)`).

use hainbuch_agent::mcp::tool_definitions;
use hainbuch_agent::{AgentSession, McpServer};
use hainbuch_core::assembly::{AssemblyDocument, ComponentSource};
use hainbuch_core::fem::{
    resolve_gmsh_solver_report, INTERNAL_INTEGRITY_SEAL_BOUNDARY_NOTE,
    PREFERRED_VERIFIED_GMSH_VERSION,
};
use hainbuch_core::{
    export_step_with_semantic_material, BasePlane, FeatureKind, MaterialAssignmentStatus,
    MaterialKind, PartDocument, PlaneRef,
};
use hainbuch_sketch::Sketch2D;
use serde_json::{json, Value};
use std::collections::HashSet;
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
            "hainbuch_c19c2_cli_lab_{label}_{}_{}",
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

    fn write_json(&self, name: &str, val: &Value) -> PathBuf {
        let p = self.dir.join(name);
        std::fs::write(
            &p,
            serde_json::to_string_pretty(val).expect("serialize json"),
        )
        .expect("write json");
        p
    }
}

impl Drop for TempWorkspace {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

fn run_cli(args: &[&str], ws: &Path) -> Output {
    Command::new(cli_bin())
        .arg("--workspace-root")
        .arg(ws)
        .args(args)
        .current_dir(ws)
        .env_remove("HAINBUCH_WORKSPACE_ROOT")
        .output()
        .expect("spawn hainbuch-cli")
}

fn parse_stdout_json(out: &Output) -> Value {
    let stdout = String::from_utf8_lossy(&out.stdout);
    serde_json::from_str(&stdout).unwrap_or_else(|e| {
        panic!(
            "Failed to parse hainbuch-cli stdout as JSON: {e}\nstatus={:?}\nstdout:\n{stdout}\nstderr:\n{}",
            out.status,
            String::from_utf8_lossy(&out.stderr)
        )
    })
}

fn load_dn110_alu() -> (PartDocument, hainbuch_core::RebuildOutput) {
    let mut doc = PartDocument::load_from_file(&dn110_example_path()).expect("load DN110");
    doc.assign_material_explicit(MaterialKind::Aluminum6061);
    let out = doc.rebuild(0.25);
    assert!(
        (out.mass_props.volume_mm3 - 207_070.109_6).abs() < 1.0,
        "unexpected DN110 volume: {:.4}",
        out.mass_props.volume_mm3
    );
    (doc, out)
}

fn build_sample_flange_steel() -> (PartDocument, hainbuch_core::RebuildOutput) {
    let mut doc = PartDocument::sample_hainbuch_flange();
    doc.assign_material_explicit(MaterialKind::AlloySteel42CrMo4);
    let out = doc.rebuild(0.25);
    assert!(
        (out.mass_props.volume_mm3 - 208_317.351_7).abs() < 2.0,
        "unexpected sample flange volume: {:.4}",
        out.mass_props.volume_mm3
    );
    (doc, out)
}

fn pad_step_to_len(raw: &[u8], target_len: usize) -> Vec<u8> {
    assert!(
        raw.len() <= target_len,
        "raw STEP len {} exceeds target {target_len}",
        raw.len()
    );
    let mut out = raw.to_vec();
    let pad = target_len - out.len();
    if pad >= 6 {
        out.extend_from_slice(b"\n/*");
        out.resize(target_len - 2, b'P');
        out.extend_from_slice(b"*/");
    } else {
        out.resize(target_len, b' ');
    }
    assert_eq!(out.len(), target_len);
    out
}

fn make_10mm_cube_doc(name: &str, mat: MaterialKind) -> PartDocument {
    let mut doc = PartDocument::empty(name);
    doc.assign_material_explicit(mat);
    let mut sk = Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 10.0, 10.0, false);
    let sk_id = doc.push_feature(
        "CubeSketch",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "CubeExtrude",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 10.0,
            symmetric: false,
            reverse: false,
        },
    );
    doc
}

fn make_stacked_y_hcasm(
    ws: &Path,
    filename: &str,
    asm_name: &str,
    lower_mat: MaterialKind,
    upper_mat: MaterialKind,
) -> PathBuf {
    let mut asm = AssemblyDocument::empty(asm_name);
    asm.add_part_component(
        "LowerBlock",
        "P-LOWER",
        make_10mm_cube_doc("LowerBlock", lower_mat),
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0],
        true,
        [0.6, 0.6, 0.65],
    );
    asm.add_part_component(
        "UpperBlock",
        "P-UPPER",
        make_10mm_cube_doc("UpperBlock", upper_mat),
        [0.0, 10.0, 0.0],
        [0.0, 0.0, 0.0],
        true,
        [0.8, 0.82, 0.86],
    );
    let p = ws.join(filename);
    asm.save_to_file(&p).expect("save stacked Y .hcasm");
    p
}

fn make_pre19b4_legacy_neutral_hcad_json(step_path: &Path) -> String {
    let legacy_json = json!({
        "schema_version": 2,
        "name": "LegacyPre19B4ImportedPart",
        "material": "AlloySteel42CrMo4",
        "features": [
            {
                "id": 1,
                "name": "ImportedStep1",
                "suppressed": false,
                "kind": {
                    "ImportedStep": {
                        "path": step_path.to_string_lossy()
                    }
                }
            }
        ],
        "next_feature_id": 2
    });
    serde_json::to_string_pretty(&legacy_json).expect("serialize legacy .hcad")
}

fn require_live_gmsh_or_skip(test_name: &str) -> bool {
    let require_gmsh = std::env::var("HAINBUCH_REQUIRE_GMSH").ok().as_deref() == Some("1");
    let rep = resolve_gmsh_solver_report();
    if !rep.is_runnable() {
        assert!(
            !require_gmsh,
            "{test_name}: HAINBUCH_REQUIRE_GMSH=1 is set, but Gmsh is not runnable: {rep:?}"
        );
        return false;
    }
    true
}

fn mcp_call_tool(srv: &mut McpServer, id: u64, name: &str, arguments: Value) -> (Value, Value) {
    let req = json!({
        "jsonrpc": "2.0",
        "id": id,
        "method": "tools/call",
        "params": {
            "name": name,
            "arguments": arguments
        }
    });
    let resp = srv
        .handle_message(&req)
        .expect("MCP tools/call must yield JSON-RPC response");
    let text = resp["result"]["content"][0]["text"]
        .as_str()
        .expect("MCP text content");
    let payload: Value = serde_json::from_str(text).expect("parse MCP tool JSON payload");
    (resp, payload)
}

#[test]
fn p0a_assembly_material_identity_exports_and_drawings_cli_mcp() {
    // Pure bug-fix invariant: strictly EXACT 36 MCP tools unchanged.
    assert_eq!(
        tool_definitions()
            .as_array()
            .expect("tool_definitions")
            .len(),
        36,
        "Cycle 19C2 must preserve EXACT 36 MCP tools (0 new tools)"
    );

    let ws = TempWorkspace::new("p0a_mat_exports");
    let (alu_doc, alu_out) = load_dn110_alu();
    let alu_solid = alu_out.solid.as_ref().expect("DN110 solid");
    let expected_alu_g =
        (alu_out.mass_props.volume_mm3 / 1000.0) * MaterialKind::Aluminum6061.density_g_cm3();

    // 1. Plain STEP (unassigned material) and Semantic Alu STEP
    let plain_step = ws.path().join("dn110_plain.step");
    alu_solid
        .export_step(&plain_step)
        .expect("export plain STEP");
    let sem_step = ws.path().join("dn110_sem_alu.step");
    export_step_with_semantic_material(&alu_doc, alu_solid, &sem_step)
        .expect("export semantic Alu STEP");

    let mut plain_asm = AssemblyDocument::empty("PlainStepAssembly");
    plain_asm.add_step_component(
        "PlainFlange",
        "DN110-PLAIN",
        plain_step.clone(),
        [0.0; 3],
        [0.0; 3],
        true,
        [0.7; 3],
    );
    let plain_hcasm = ws.path().join("plain.hcasm");
    plain_asm
        .save_to_file(&plain_hcasm)
        .expect("save plain.hcasm");

    let mut sem_asm = AssemblyDocument::empty("SemanticAluAssembly");
    sem_asm.add_step_component(
        "SemAluFlange",
        "DN110-ALU",
        sem_step.clone(),
        [0.0; 3],
        [0.0; 3],
        true,
        [0.7; 3],
    );
    let sem_hcasm = ws.path().join("sem_alu.hcasm");
    sem_asm
        .save_to_file(&sem_hcasm)
        .expect("save sem_alu.hcasm");

    // 2. CLI `inspect plain.hcasm` + `assembly plain.hcasm`: geometry OK, material fail-closed null
    for cmd_args in [
        vec!["inspect", "plain.hcasm"],
        vec!["assembly", "plain.hcasm"],
    ] {
        let out = run_cli(&cmd_args, ws.path());
        assert!(
            out.status.success(),
            "{cmd_args:?} geometry open must succeed cleanly: {}",
            String::from_utf8_lossy(&out.stdout)
        );
        let p = parse_stdout_json(&out);
        assert_eq!(p["ok"], true, "{cmd_args:?}: {p}");
        assert_eq!(p["has_blocking_errors"], false, "{cmd_args:?}: {p}");
        assert_eq!(p["all_materials_verified"], false, "{cmd_args:?}: {p}");
        assert!(
            !p["unverified_material_components"]
                .as_array()
                .expect("unverified_material_components array")
                .is_empty(),
            "{cmd_args:?}: must list unverified component"
        );
        assert!(
            p["verified_total_mass_grams"].is_null(),
            "{cmd_args:?}: verified_total_mass_grams MUST be null (never 1625.5 or 0.0): {p}"
        );
        assert!(
            p["verified_mass_kg"].is_null(),
            "{cmd_args:?}: verified_mass_kg MUST be null: {p}"
        );
        assert!(
            p["verified_center_of_gravity_mm"].is_null(),
            "{cmd_args:?}: verified_center_of_gravity_mm MUST be null: {p}"
        );
        assert!(
            p["total_mass_grams"].is_null(),
            "{cmd_args:?}: total_mass_grams MUST be null when unverified: {p}"
        );
        assert_eq!(p["has_material_source_drift"], false, "{cmd_args:?}: {p}");
        let leaves = p["leaves"].as_array().expect("leaves array");
        assert_eq!(leaves.len(), 1);
        assert_eq!(leaves[0]["leaf_id"], "root/comp_1#0");
        assert_eq!(leaves[0]["material_status"], "unassigned_unknown");
        assert!(leaves[0]["verified_material"].is_null());
        assert!(leaves[0]["verified_mass_grams"].is_null());
        assert_eq!(leaves[0]["source_drift_detected"], false);
    }

    // 3. Fail-closed mass-dependent exports on plain.hcasm: sentinel 100% untouched (0 bytes written)!
    let sentinel_bom_csv = ws.path().join("sentinel_bom.csv");
    let sentinel_bom_json = ws.path().join("sentinel_bom.json");
    let sentinel_mass_rep = ws.path().join("sentinel_mass_report.json");
    let sentinel_urdf = ws.path().join("sentinel_robot.urdf");
    let sentinel_bytes = b"DO_NOT_OVERWRITE_SENTINEL_19C2\n";
    for sp in [
        &sentinel_bom_csv,
        &sentinel_bom_json,
        &sentinel_mass_rep,
        &sentinel_urdf,
    ] {
        std::fs::write(sp, sentinel_bytes).expect("write sentinel");
    }

    for (flag, file_name, path_ref) in [
        ("--export-bom-csv", "sentinel_bom.csv", &sentinel_bom_csv),
        ("--export-bom-json", "sentinel_bom.json", &sentinel_bom_json),
        (
            "--export-mass-report",
            "sentinel_mass_report.json",
            &sentinel_mass_rep,
        ),
        ("--export-urdf", "sentinel_robot.urdf", &sentinel_urdf),
    ] {
        let out = run_cli(&["assembly", "plain.hcasm", flag, file_name], ws.path());
        assert!(
            !out.status.success(),
            "Mass-dependent export {flag} on unverified assembly MUST exit non-zero"
        );
        let p = parse_stdout_json(&out);
        assert_eq!(p["ok"], false, "{flag} must return ok=false: {p}");
        assert_eq!(
            p["details"]["file_written"], false,
            "{flag} must report file_written=false: {p}"
        );
        assert_eq!(
            p["details"]["bytes_written"], 0,
            "{flag} must report bytes_written=0: {p}"
        );
        assert_eq!(
            std::fs::read(path_ref).expect("read sentinel"),
            sentinel_bytes,
            "Sentinel file {} MUST remain 100% untouched on failed {flag}",
            path_ref.display()
        );
    }
    assert!(
        !ws.path().join("sentinel_robot_meshes").exists(),
        "Failed URDF export must not create <stem>_meshes directory"
    );

    // 4. Geometry-only exports (STEP, STL, draft assembly SVG drawing) MUST stay allowed!
    let step_out = run_cli(&["export", "plain.hcasm", "plain_out.step"], ws.path());
    assert!(
        step_out.status.success(),
        "Geometry-only STEP export must succeed on unverified assembly: {}",
        String::from_utf8_lossy(&step_out.stdout)
    );
    assert!(ws.path().join("plain_out.step").metadata().unwrap().len() > 1000);

    let stl_out = run_cli(&["export", "plain.hcasm", "plain_out.stl"], ws.path());
    assert!(
        stl_out.status.success(),
        "Geometry-only STL export must succeed on unverified assembly: {}",
        String::from_utf8_lossy(&stl_out.stdout)
    );
    assert!(ws.path().join("plain_out.stl").metadata().unwrap().len() > 500);

    let drw_out = run_cli(&["drawing", "plain.hcasm", "plain_draft.svg"], ws.path());
    assert!(
        drw_out.status.success(),
        "Geometry-only draft assembly drawing must succeed on unverified assembly: {}",
        String::from_utf8_lossy(&drw_out.stdout)
    );
    let drw_p = parse_stdout_json(&drw_out);
    assert_eq!(drw_p["ok"], true);
    assert_eq!(drw_p["drawing_kind"], "assembly");
    assert_eq!(drw_p["all_materials_verified"], false);
    assert_eq!(drw_p["mass_verified"], false);
    assert_eq!(drw_p["approval_valid"], false);
    assert_eq!(drw_p["is_approved"], false);
    assert_eq!(drw_p["is_draft_unapproved"], true);
    assert_eq!(drw_p["title_block_mass_display"], "UNBEKANNT / N/A");
    assert!(drw_p["verified_total_mass_grams"].is_null());
    let draft_svg = std::fs::read_to_string(ws.path().join("plain_draft.svg")).expect("read svg");
    assert!(
        draft_svg.contains("UNBEKANNT / N/A"),
        "Draft assembly SVG must print UNBEKANNT / N/A"
    );
    assert!(
        !draft_svg.contains("1625.5 g") && !draft_svg.contains(">0.0 g<"),
        "Draft assembly SVG must NEVER print fake Steel 1625.5 g or 0.0 g"
    );

    // 5. Semantic Alu STEP assembly: verified ~559.09 g across CLI, MCP, BOM CSV/JSON, mass report, URDF & drawing
    let sem_out = run_cli(
        &[
            "assembly",
            "sem_alu.hcasm",
            "--export-bom-csv",
            "sem_bom.csv",
            "--export-bom-json",
            "sem_bom.json",
            "--export-mass-report",
            "sem_mass_report.json",
            "--export-urdf",
            "sem_robot.urdf",
        ],
        ws.path(),
    );
    assert!(
        sem_out.status.success(),
        "Verified semantic Alu assembly exports must succeed: {}",
        String::from_utf8_lossy(&sem_out.stdout)
    );
    let sem_p = parse_stdout_json(&sem_out);
    assert_eq!(sem_p["all_materials_verified"], true);
    assert_eq!(sem_p["has_material_source_drift"], false);
    let sem_mass = sem_p["verified_total_mass_grams"]
        .as_f64()
        .expect("verified Alu mass");
    assert!(
        (sem_mass - expected_alu_g).abs() < 0.25,
        "Expected ~{expected_alu_g:.3} g Alu, got {sem_mass:.3} g"
    );
    let sem_mass_kg = sem_p["verified_mass_kg"].as_f64().expect("verified kg");
    assert!((sem_mass_kg - expected_alu_g / 1000.0).abs() < 1e-3);
    assert!(sem_p["verified_center_of_gravity_mm"].is_array());
    assert_eq!(
        sem_p["leaves"][0]["material_status"],
        "imported_step_semantic_verified"
    );
    assert_eq!(sem_p["leaves"][0]["verified_material"], "Aluminum6061");
    assert!(ws.path().join("sem_bom.csv").is_file());
    assert!(ws.path().join("sem_bom.json").is_file());
    assert!(ws.path().join("sem_mass_report.json").is_file());
    assert!(ws.path().join("sem_robot.urdf").is_file());

    let sem_drw = run_cli(&["drawing", "sem_alu.hcasm", "sem_alu.svg"], ws.path());
    assert!(sem_drw.status.success());
    let sem_drw_p = parse_stdout_json(&sem_drw);
    assert_eq!(sem_drw_p["mass_verified"], true);
    assert_eq!(sem_drw_p["title_block_mass_display"], "559.1 g");

    // 6. Explicit override via `--set-material 1=6061` bound to source SHA-256 -> verified, then
    //    overwrite underlying STEP bytes -> immediate source drift invalidation fail-closed!
    let assign_out = run_cli(
        &[
            "assembly",
            "plain.hcasm",
            "--set-material",
            "1=6061",
            "--save",
            "assigned.hcasm",
            "--export-bom-csv",
            "assigned_bom.csv",
        ],
        ws.path(),
    );
    assert!(
        assign_out.status.success(),
        "Explicit SHA-bound override must succeed: {}",
        String::from_utf8_lossy(&assign_out.stdout)
    );
    let assign_p = parse_stdout_json(&assign_out);
    assert_eq!(assign_p["all_materials_verified"], true);
    assert_eq!(assign_p["has_material_source_drift"], false);
    assert!(
        (assign_p["verified_total_mass_grams"].as_f64().unwrap() - expected_alu_g).abs() < 0.25
    );
    assert_eq!(
        assign_p["leaves"][0]["material_status"],
        "explicit_user_assigned"
    );

    // Now alter plain_step bytes on disk (swap to sample flange geometry!) -> drift detected!
    let (_steel_doc, steel_out) = build_sample_flange_steel();
    steel_out
        .solid
        .as_ref()
        .expect("flange solid")
        .export_step(&plain_step)
        .expect("overwrite plain_step with drifted geometry");

    let drifted_bom = ws.path().join("drifted_bom_sentinel.csv");
    std::fs::write(&drifted_bom, sentinel_bytes).expect("write drifted sentinel");
    let drift_out = run_cli(
        &[
            "assembly",
            "assigned.hcasm",
            "--export-bom-csv",
            "drifted_bom_sentinel.csv",
        ],
        ws.path(),
    );
    assert!(
        !drift_out.status.success(),
        "Drifted source-bound override must fail closed on BOM export"
    );
    let drift_p = parse_stdout_json(&drift_out);
    assert_eq!(drift_p["ok"], false);
    assert_eq!(drift_p["details"]["all_materials_verified"], false);
    assert_eq!(drift_p["details"]["has_material_source_drift"], true);
    assert_eq!(
        std::fs::read(&drifted_bom).expect("read drifted sentinel"),
        sentinel_bytes,
        "Drifted BOM sentinel must remain untouched"
    );

    // Also verify via MCP Server (`cad_open` + `cad_get_state` + `cad_generate_drawing`)!
    let mut srv = McpServer::new(AgentSession::new_empty("McpAsmLab"));
    srv.session
        .set_workspace_root(Some(ws.path().to_path_buf()));
    let (r_open, p_open) =
        mcp_call_tool(&mut srv, 1, "cad_open", json!({ "path": "assigned.hcasm" }));
    assert_eq!(r_open["result"]["isError"], false);
    assert_eq!(p_open["all_materials_verified"], false);
    assert_eq!(p_open["has_material_source_drift"], true);
    assert!(p_open["verified_total_mass_grams"].is_null());

    let (r_st, p_st) = mcp_call_tool(&mut srv, 2, "cad_get_state", json!({}));
    assert_eq!(r_st["result"]["isError"], false);
    assert_eq!(p_st["active_document_kind"], "assembly");
    assert_eq!(p_st["all_materials_verified"], false);
    assert_eq!(p_st["has_material_source_drift"], true);
    assert!(p_st["verified_total_mass_grams"].is_null());
    assert!(p_st["verified_mass_kg"].is_null());
    assert_eq!(p_st["leaves"][0]["source_drift_detected"], true);

    let (r_drw, p_drw) = mcp_call_tool(
        &mut srv,
        3,
        "cad_generate_drawing",
        json!({ "format": "svg", "output_path": "mcp_drifted.svg" }),
    );
    assert_eq!(r_drw["result"]["isError"], false);
    assert_eq!(p_drw["drawing_kind"], "assembly");
    assert_eq!(p_drw["has_material_source_drift"], true);
    assert_eq!(p_drw["linked_source_drift_detected"], true);
    assert_eq!(p_drw["approval_valid"], false);
    assert_eq!(p_drw["title_block_mass_display"], "UNBEKANNT / N/A");
}

#[test]
fn p1b_content_bound_step_assembly_cache_same_size_same_mtime_cli_session() {
    let ws = TempWorkspace::new("p1b_step_cache");
    let (alu_doc, alu_out) = load_dn110_alu();
    let (steel_doc, steel_out) = build_sample_flange_steel();

    let raw_a_path = ws.path().join("raw_dn110.step");
    let raw_b_path = ws.path().join("raw_flange.step");
    export_step_with_semantic_material(&alu_doc, alu_out.solid.as_ref().unwrap(), &raw_a_path)
        .expect("export step A");
    export_step_with_semantic_material(&steel_doc, steel_out.solid.as_ref().unwrap(), &raw_b_path)
        .expect("export step B");

    let raw_a = std::fs::read(&raw_a_path).expect("read A");
    let raw_b = std::fs::read(&raw_b_path).expect("read B");
    let target_len = 179_852usize.max(raw_a.len().max(raw_b.len()) + 6);
    assert!(
        raw_a.len() + 6 <= target_len && raw_b.len() + 6 <= target_len,
        "Both STEP fixtures must fit target_len={target_len} padded length (got a={}, b={})",
        raw_a.len(),
        raw_b.len()
    );
    let padded_a = pad_step_to_len(&raw_a, target_len);
    let padded_b = pad_step_to_len(&raw_b, target_len);
    assert_eq!(padded_a.len(), target_len);
    assert_eq!(padded_b.len(), target_len);

    let slot_step = ws.path().join("slot.step");
    std::fs::write(&slot_step, &padded_a).expect("write padded A");
    let orig_mtime = std::fs::metadata(&slot_step)
        .expect("meta A")
        .modified()
        .expect("mtime A");

    let mut asm = AssemblyDocument::empty("CacheSwapAssembly");
    asm.add_step_component(
        "SlotFlange",
        "SLOT-01",
        slot_step.clone(),
        [0.0; 3],
        [0.0; 3],
        true,
        [0.7; 3],
    );
    let asm_path = ws.path().join("cache_swap.hcasm");
    asm.save_to_file(&asm_path).expect("save cache_swap.hcasm");

    // 1. Warm BOTH full & lightweight caches in an active AgentSession
    let mut sess =
        AgentSession::new_empty("CacheLab").with_workspace_root(Some(ws.path().to_path_buf()));
    let full_a = sess.call_tool(
        "cad_assembly_run",
        &json!({ "mode": "open", "path": "cache_swap.hcasm", "lightweight": false }),
    );
    assert!(!full_a.is_error, "full_a failed: {}", full_a.payload);
    let vol_full_a = full_a.payload["components"][0]["volume_mm3"]
        .as_f64()
        .expect("vol full A");
    assert!(
        (vol_full_a - 207_070.11).abs() < 1.5,
        "Expected ~207,070.11 mm³ initially (full), got {vol_full_a:.4}"
    );

    let ldr_a = sess.call_tool(
        "cad_assembly_run",
        &json!({ "mode": "open", "path": "cache_swap.hcasm", "lightweight": true }),
    );
    assert!(!ldr_a.is_error, "ldr_a failed: {}", ldr_a.payload);
    let vol_ldr_a = ldr_a.payload["components"][0]["volume_mm3"]
        .as_f64()
        .expect("vol ldr A");
    assert!(
        (vol_ldr_a - 207_070.11).abs() < 1.5,
        "Expected ~207,070.11 mm³ initially (lightweight), got {vol_ldr_a:.4}"
    );

    // 2. Replace slot.step with DIFFERENT geometry padded to IDENTICAL `target_len` bytes AND identical mtime!
    std::fs::write(&slot_step, &padded_b).expect("write padded B");
    std::fs::OpenOptions::new()
        .write(true)
        .open(&slot_step)
        .expect("open slot for set_modified")
        .set_modified(orig_mtime)
        .expect("restore exact mtime");
    let meta_b = std::fs::metadata(&slot_step).expect("meta B");
    assert_eq!(meta_b.len(), target_len as u64);
    assert_eq!(meta_b.modified().expect("mtime B"), orig_mtime);

    // 3. Re-run inside the SAME warm AgentSession (full AND lightweight) -> immediate invalidation!
    let full_b = sess.call_tool(
        "cad_assembly_run",
        &json!({ "mode": "inspect", "lightweight": false }),
    );
    assert!(!full_b.is_error, "full_b failed: {}", full_b.payload);
    let vol_full_b = full_b.payload["components"][0]["volume_mm3"]
        .as_f64()
        .expect("vol full B");
    assert!(
        (vol_full_b - 208_317.35).abs() < 2.0,
        "Full warm cache MUST invalidate on identical size+mtime swap: expected ~208,317.35 mm³, got {vol_full_b:.4}"
    );

    let ldr_b = sess.call_tool(
        "cad_assembly_run",
        &json!({ "mode": "open", "path": "cache_swap.hcasm", "lightweight": true }),
    );
    assert!(!ldr_b.is_error, "ldr_b failed: {}", ldr_b.payload);
    let vol_ldr_b = ldr_b.payload["components"][0]["volume_mm3"]
        .as_f64()
        .expect("vol ldr B");
    assert!(
        (vol_ldr_b - 208_317.35).abs() < 2.0,
        "LDR warm cache MUST invalidate on identical size+mtime swap: expected ~208,317.35 mm³, got {vol_ldr_b:.4}"
    );

    // 4. Also verify CLI `assembly cache_swap.hcasm` sees the exact updated 208,317.35 mm³ volume
    let cli_b = run_cli(&["assembly", "cache_swap.hcasm"], ws.path());
    assert!(cli_b.status.success());
    let cli_p = parse_stdout_json(&cli_b);
    let vol_cli_b = cli_p["components"][0]["volume_mm3"]
        .as_f64()
        .expect("vol cli B");
    assert!(
        (vol_cli_b - 208_317.35).abs() < 2.0,
        "CLI assembly must report ~208,317.35 mm³, got {vol_cli_b:.4}"
    );
}

#[test]
fn p0c_authoritative_per_leaf_assembly_fem_lorenc_exact_cli_batch_mcp() {
    if !require_live_gmsh_or_skip(
        "p0c_authoritative_per_leaf_assembly_fem_lorenc_exact_cli_batch_mcp",
    ) {
        return;
    }

    let ws = TempWorkspace::new("p0c_per_leaf_fem");

    // 1. Lorenc's exact 2x 10x10x10 mm stacked Y assemblies: Mixed [Steel, Alu], All-Alu, All-Steel
    let _steel_hcasm = make_stacked_y_hcasm(
        ws.path(),
        "stacked_all_steel.hcasm",
        "StackedY_AllSteel",
        MaterialKind::AlloySteel42CrMo4,
        MaterialKind::AlloySteel42CrMo4,
    );
    let _mixed_hcasm = make_stacked_y_hcasm(
        ws.path(),
        "stacked_mixed_steel_alu.hcasm",
        "StackedY_MixedSteelAlu",
        MaterialKind::AlloySteel42CrMo4,
        MaterialKind::Aluminum6061,
    );
    let _alu_hcasm = make_stacked_y_hcasm(
        ws.path(),
        "stacked_all_alu.hcasm",
        "StackedY_AllAlu",
        MaterialKind::Aluminum6061,
        MaterialKind::Aluminum6061,
    );

    let run_stacked_cli = |hcasm: &str| -> Value {
        let out = run_cli(
            &[
                "assembly",
                hcasm,
                "--run-nbody-contact",
                "--contact-mode",
                "bonded",
                "--grid-res",
                "4",
                "--fixed-body",
                "0",
                "--loaded-body",
                "1",
                "--fx",
                "0",
                "--fy",
                "-100",
                "--fz",
                "0",
            ],
            ws.path(),
        );
        assert!(
            out.status.success(),
            "CLI assembly --run-nbody-contact failed on {hcasm}: {}",
            String::from_utf8_lossy(&out.stdout)
        );
        parse_stdout_json(&out)
    };

    let p_steel = run_stacked_cli("stacked_all_steel.hcasm");
    let p_mixed = run_stacked_cli("stacked_mixed_steel_alu.hcasm");
    let p_alu = run_stacked_cli("stacked_all_alu.hcasm");

    // Verify exact authoritative BOM masses: All-Steel 15.7 g, Mixed 10.55 g, All-Alu 5.4 g
    assert!((p_steel["verified_total_mass_grams"].as_f64().unwrap() - 15.70).abs() < 0.05);
    assert!((p_mixed["verified_total_mass_grams"].as_f64().unwrap() - 10.55).abs() < 0.05);
    assert!((p_alu["verified_total_mass_grams"].as_f64().unwrap() - 5.40).abs() < 0.05);

    let f_steel = &p_steel["nbody_contact_fem"];
    let f_mixed = &p_mixed["nbody_contact_fem"];
    let f_alu = &p_alu["nbody_contact_fem"];

    for (label, fem) in [
        ("All-Steel", f_steel),
        ("Mixed", f_mixed),
        ("All-Alu", f_alu),
    ] {
        assert_eq!(fem["converged"], true, "{label} must converge");
        assert_eq!(fem["integrity_verified"], true, "{label} integrity");
        assert_eq!(fem["model_binding_verified"], true, "{label} binding");
        assert_eq!(
            fem["externally_physically_validated"], false,
            "{label} must never claim external physical validation"
        );
        assert_eq!(
            fem["internal_integrity_boundary_note"].as_str(),
            Some(INTERNAL_INTEGRITY_SEAL_BOUNDARY_NOTE),
            "{label} must include explicit internal_integrity_boundary_note"
        );
        let bms = fem["body_materials"]
            .as_array()
            .expect("body_materials array");
        assert_eq!(bms.len(), 2);
        for (idx, bm) in bms.iter().enumerate() {
            assert!(
                bm["leaf_id"].as_str().is_some_and(|s| !s.is_empty()),
                "{label} body {idx} must expose leaf_id"
            );
            assert_eq!(
                bm["material_provenance_sha256"].as_str().map(str::len),
                Some(64),
                "{label} body {idx} must expose 64-hex material_provenance_sha256"
            );
        }
    }

    assert_eq!(
        f_mixed["body_materials"][0]["material"],
        "AlloySteel42CrMo4"
    );
    assert_eq!(f_mixed["body_materials"][1]["material"], "Aluminum6061");

    // Strictly distinct composite_material_sha256 across All-Steel, Mixed, All-Alu
    let mat_shas: HashSet<&str> = [
        f_steel["composite_material_sha256"].as_str().unwrap(),
        f_mixed["composite_material_sha256"].as_str().unwrap(),
        f_alu["composite_material_sha256"].as_str().unwrap(),
    ]
    .into_iter()
    .collect();
    assert_eq!(
        mat_shas.len(),
        3,
        "All-Steel, Mixed, and All-Alu MUST yield 3 strictly distinct composite_material_sha256 digests"
    );

    // Physical stiffness ordering: disp(All-Steel) < disp(Mixed) < disp(All-Alu)!
    let d_steel = f_steel["max_displacement_mm"].as_f64().unwrap();
    let d_mixed = f_mixed["max_displacement_mm"].as_f64().unwrap();
    let d_alu = f_alu["max_displacement_mm"].as_f64().unwrap();
    assert!(
        d_steel > 0.0 && d_steel < d_mixed && d_mixed < d_alu,
        "Expected 0 < disp(All-Steel) < disp(Mixed) < disp(All-Alu), got steel={d_steel:.8}, mixed={d_mixed:.8}, alu={d_alu:.8}"
    );

    // 2. Lorenc's 3.03x Active-Doc Leakage Invariance Test via CLI `batch`:
    //    Open unrelated Alu DN110 vs unrelated Steel DN110 BEFORE running the EXACT SAME Mixed assembly!
    let mut dn110_alu = PartDocument::load_from_file(&dn110_example_path()).expect("load DN110");
    dn110_alu.assign_material_explicit(MaterialKind::Aluminum6061);
    dn110_alu
        .save_to_file(&ws.path().join("unrelated_alu_dn110.hcad"))
        .expect("save Alu DN110");

    let mut dn110_steel = PartDocument::load_from_file(&dn110_example_path()).expect("load DN110");
    dn110_steel.assign_material_explicit(MaterialKind::AlloySteel42CrMo4);
    dn110_steel
        .save_to_file(&ws.path().join("unrelated_steel_dn110.hcad"))
        .expect("save Steel DN110");

    let run_mixed_after_open_part = |part_file: &str, batch_file: &str| -> Value {
        ws.write_json(
            batch_file,
            &json!([
                { "tool": "cad_open", "args": { "path": part_file } },
                { "tool": "cad_get_state", "args": {} },
                {
                    "tool": "cad_assembly_run",
                    "args": {
                        "mode": "open",
                        "path": "stacked_mixed_steel_alu.hcasm",
                        "run_nbody_contact": true,
                        "contact_mode": "bonded",
                        "grid_resolution": 4,
                        "fixed_body_index": 0,
                        "loaded_body_index": 1,
                        "force_n": [0.0, -100.0, 0.0]
                    }
                }
            ]),
        );
        let out = run_cli(&["batch", batch_file], ws.path());
        assert!(
            out.status.success(),
            "Batch with active {part_file} failed: {}",
            String::from_utf8_lossy(&out.stdout)
        );
        parse_stdout_json(&out)
    };

    let b_after_alu =
        run_mixed_after_open_part("unrelated_alu_dn110.hcad", "batch_alu_active.json");
    let b_after_steel =
        run_mixed_after_open_part("unrelated_steel_dn110.hcad", "batch_steel_active.json");

    assert_eq!(
        b_after_alu["results"][1]["result"]["material"],
        "Aluminum6061"
    );
    assert_eq!(
        b_after_steel["results"][1]["result"]["material"],
        "AlloySteel42CrMo4"
    );

    let fem_after_alu = &b_after_alu["results"][2]["result"]["nbody_contact_fem"];
    let fem_after_steel = &b_after_steel["results"][2]["result"]["nbody_contact_fem"];
    assert_eq!(
        fem_after_alu["composite_material_sha256"], fem_after_steel["composite_material_sha256"],
        "Unrelated active Alu vs Steel part MUST produce byte-identical composite_material_sha256"
    );
    assert_eq!(
        fem_after_alu["composite_model_hash"], fem_after_steel["composite_model_hash"],
        "Unrelated active Alu vs Steel part MUST produce byte-identical composite_model_hash"
    );
    let disp_after_alu = fem_after_alu["max_displacement_mm"].as_f64().unwrap();
    let disp_after_steel = fem_after_steel["max_displacement_mm"].as_f64().unwrap();
    assert!(
        (disp_after_alu - disp_after_steel).abs() < 1e-9,
        "Active part doc MUST NOT alter assembly FEM displacement (3.03x corruption eliminated): alu_open={disp_after_alu:.10}, steel_open={disp_after_steel:.10}"
    );
    assert!(
        (disp_after_alu - d_mixed).abs() < 1e-9,
        "Batch displacement must match standalone assembly CLI displacement"
    );

    // 3. Fail-Closed Negative Controls: plain STEP, pre-19B4 legacy .hcad, and drifted linked STEP!
    let cube_doc = make_10mm_cube_doc("CubeRaw", MaterialKind::AlloySteel42CrMo4);
    let cube_solid = cube_doc.rebuild(0.25).solid.expect("cube solid");

    // 3a. Unverified plain STEP component
    let plain_cube_step = ws.path().join("plain_cube.step");
    cube_solid
        .export_step(&plain_cube_step)
        .expect("export plain cube STEP");
    let mut asm_plain = AssemblyDocument::empty("UnverifiedPlainStepAsm");
    asm_plain.add_part_component(
        "LowerSteel",
        "P1",
        make_10mm_cube_doc("LowerSteel", MaterialKind::AlloySteel42CrMo4),
        [0.0, 0.0, 0.0],
        [0.0; 3],
        true,
        [0.6; 3],
    );
    asm_plain.add_step_component(
        "UpperPlainStep",
        "P2",
        plain_cube_step.clone(),
        [0.0, 10.0, 0.0],
        [0.0; 3],
        true,
        [0.8; 3],
    );
    asm_plain
        .save_to_file(&ws.path().join("fem_plain_step.hcasm"))
        .expect("save fem_plain_step.hcasm");

    // 3b. Pre-19B4 legacy .hcad wrapping neutral STEP import (no material_status field)
    let legacy_hcad_path = ws.path().join("legacy_pre19b4.hcad");
    std::fs::write(
        &legacy_hcad_path,
        make_pre19b4_legacy_neutral_hcad_json(&plain_cube_step),
    )
    .expect("write legacy hcad");
    let legacy_part = PartDocument::load_from_file(&legacy_hcad_path).expect("load legacy hcad");
    let mut asm_legacy = AssemblyDocument::empty("LegacyPre19B4Asm");
    asm_legacy.add_part_component(
        "LowerSteel",
        "P1",
        make_10mm_cube_doc("LowerSteel", MaterialKind::AlloySteel42CrMo4),
        [0.0, 0.0, 0.0],
        [0.0; 3],
        true,
        [0.6; 3],
    );
    asm_legacy.add_part_component(
        "UpperLegacy",
        "P2",
        legacy_part,
        [0.0, 10.0, 0.0],
        [0.0; 3],
        true,
        [0.8; 3],
    );
    asm_legacy
        .save_to_file(&ws.path().join("fem_legacy_hcad.hcasm"))
        .expect("save fem_legacy_hcad.hcasm");

    // 3c. Drifted linked STEP component (explicitly bound, then STEP modified on disk)
    let drifted_step = ws.path().join("drifted_cube.step");
    cube_solid
        .export_step(&drifted_step)
        .expect("export drifted_cube.step");
    let mut asm_drifted = AssemblyDocument::empty("DriftedLinkedStepAsm");
    asm_drifted.add_part_component(
        "LowerSteel",
        "P1",
        make_10mm_cube_doc("LowerSteel", MaterialKind::AlloySteel42CrMo4),
        [0.0, 0.0, 0.0],
        [0.0; 3],
        true,
        [0.6; 3],
    );
    let drifted_cid = asm_drifted.add_step_component(
        "UpperDriftedStep",
        "P2",
        drifted_step.clone(),
        [0.0, 10.0, 0.0],
        [0.0; 3],
        true,
        [0.8; 3],
    );
    asm_drifted
        .assign_component_material_explicit(drifted_cid, MaterialKind::Aluminum6061)
        .expect("bind explicit Alu override");
    asm_drifted
        .save_to_file(&ws.path().join("fem_drifted_step.hcasm"))
        .expect("save fem_drifted_step.hcasm");
    // Append STEP comment -> bytes & SHA-256 change, invalidating override!
    let mut drifted_bytes = std::fs::read(&drifted_step).expect("read drifted step");
    drifted_bytes.extend_from_slice(b"\n/* DRIFTED_19C2 */\n");
    std::fs::write(&drifted_step, drifted_bytes).expect("modify drifted step");

    for (label, hcasm) in [
        ("plain STEP", "fem_plain_step.hcasm"),
        ("pre-19B4 legacy .hcad", "fem_legacy_hcad.hcasm"),
        ("drifted linked STEP", "fem_drifted_step.hcasm"),
    ] {
        let fem_fail = run_cli(
            &[
                "assembly",
                hcasm,
                "--run-nbody-contact",
                "--contact-mode",
                "bonded",
                "--grid-res",
                "4",
                "--fx",
                "0",
                "--fy",
                "-100",
                "--fz",
                "0",
            ],
            ws.path(),
        );
        assert!(
            !fem_fail.status.success(),
            "Multi-body FEM MUST fail closed (non-zero exit) on {label}"
        );
        let p = parse_stdout_json(&fem_fail);
        assert_eq!(p["ok"], false, "{label} FEM must report ok=false: {p}");
        assert_eq!(
            p["details"]["all_materials_verified"], false,
            "{label} FEM details must report all_materials_verified=false"
        );
        if label.contains("drifted") {
            assert_eq!(p["details"]["has_material_source_drift"], true);
        }

        // Geometry MUST remain usable (geometry-only STEP export still exits 0!)
        let geom_step = format!("{hcasm}.geom_only.step");
        let geom_ok = run_cli(&["export", hcasm, &geom_step], ws.path());
        assert!(
            geom_ok.status.success(),
            "Geometry-only STEP export must remain usable for {label}: {}",
            String::from_utf8_lossy(&geom_ok.stdout)
        );
        assert!(ws.path().join(&geom_step).metadata().unwrap().len() > 1000);
    }
}

#[test]
fn package_d_solver_info_json_and_dn110_r1_tet10_batch_workflow_parity() {
    let ws = TempWorkspace::new("pkg_d_solver_tet10");
    let require_gmsh = std::env::var("HAINBUCH_REQUIRE_GMSH").ok().as_deref() == Some("1");
    let require_ccx = std::env::var("HAINBUCH_REQUIRE_CCX").ok().as_deref() == Some("1");

    // 1. `hainbuch-cli solver-info --json` exact JSON contract (matching .github/workflows/build-windows.yml)
    let si_out = run_cli(&["solver-info", "--json"], ws.path());
    assert!(
        si_out.status.success(),
        "hainbuch-cli solver-info --json must exit 0: {}",
        String::from_utf8_lossy(&si_out.stderr)
    );
    let si = parse_stdout_json(&si_out);
    assert_eq!(si["ok"], true, "solver-info ok != true: {si}");

    let gmsh = si["gmsh"].as_object().expect("gmsh object");
    for req_key in [
        "runnable",
        "resolved_path",
        "source",
        "version",
        "version_major",
        "version_minor",
        "version_patch",
        "preferred_verified_version",
        "candidates_checked",
        "diagnostic",
    ] {
        assert!(
            gmsh.contains_key(req_key),
            "solver-info gmsh missing key '{req_key}': {si}"
        );
    }
    assert_eq!(
        gmsh["preferred_verified_version"].as_str(),
        Some(PREFERRED_VERIFIED_GMSH_VERSION)
    );
    assert!(gmsh["candidates_checked"].is_array());

    let ccx = si["ccx"].as_object().expect("ccx object");
    for req_key in [
        "runnable",
        "resolved_path",
        "source",
        "version",
        "diagnostic",
    ] {
        assert!(
            ccx.contains_key(req_key),
            "solver-info ccx missing key '{req_key}': {si}"
        );
    }

    if require_gmsh {
        assert_eq!(gmsh["runnable"], true, "HAINBUCH_REQUIRE_GMSH=1: {si}");
        let gpath = gmsh["resolved_path"]
            .as_str()
            .expect("gmsh.resolved_path string");
        assert!(Path::new(gpath).is_file(), "gmsh path must exist: {gpath}");
        assert!(
            matches!(
                gmsh["source"].as_str(),
                Some("EnvOverride" | "BundledExeDir" | "SystemPath" | "StandardFallback")
            ),
            "invalid gmsh.source: {:?}",
            gmsh["source"]
        );
        assert!(
            gmsh["version"].as_str().is_some_and(|v| !v.is_empty()),
            "gmsh.version must be non-empty"
        );
        assert_eq!(gmsh["version_major"].as_u64(), Some(4));
    }
    if require_ccx {
        assert_eq!(ccx["runnable"], true, "HAINBUCH_REQUIRE_CCX=1: {si}");
        let cpath = ccx["resolved_path"]
            .as_str()
            .expect("ccx.resolved_path string");
        assert!(Path::new(cpath).is_file(), "ccx path must exist: {cpath}");
        assert!(
            matches!(
                ccx["source"].as_str(),
                Some("EnvOverride" | "BundledExeDir" | "SystemPath" | "StandardFallback")
            ),
            "invalid ccx.source: {:?}",
            ccx["source"]
        );
        assert!(
            ccx["version"].as_str().is_some_and(|v| !v.is_empty()),
            "ccx.version must be non-empty"
        );
    }

    // 2. Human-mode `hainbuch-cli solver-info` exits 0 & prints Gmsh/CalculiX lines
    let human_out = run_cli(&["solver-info"], ws.path());
    assert!(human_out.status.success());
    let human_txt = String::from_utf8_lossy(&human_out.stdout);
    assert!(human_txt.contains("Gmsh") && human_txt.contains("CalculiX"));

    // 3. Subprocess EnvOverride fail-closed probe (ZERO std::env::set_var!)
    let bad_env_out = Command::new(cli_bin())
        .args(["solver-info", "--json"])
        .current_dir(ws.path())
        .env(
            "HAINBUCH_GMSH_BIN",
            "/nonexistent/hainbuch_c19c2_missing_gmsh",
        )
        .env_remove("GMSH_BIN")
        .output()
        .expect("spawn solver-info with bad HAINBUCH_GMSH_BIN");
    assert!(bad_env_out.status.success());
    let bad_si = parse_stdout_json(&bad_env_out);
    assert_eq!(bad_si["ok"], true);
    assert_eq!(bad_si["gmsh"]["runnable"], false);
    assert!(bad_si["gmsh"]["resolved_path"].is_null());

    // 4. Exact `.github/workflows/build-windows.yml` DN110 R1.0 (Flansch_H=18 -> 20 mm) Conformal
    //    Tet10 batch JSON sequence + exact `cad_run_fem` Gmsh provenance & Bernstein gate checks!
    if !require_live_gmsh_or_skip("package_d_dn110_r1_18_to_20_tet10_batch") {
        return;
    }

    ws.write_json(
        "dn110_r1_18_to_20_tet10.json",
        &json!([
            { "tool": "cad_new_part", "args": { "template": "sample_flange", "name": "CI_DN110_R1_Tet10" } },
            { "tool": "cad_run_fem", "args": { "mesher": "tet10", "grid_resolution": 6 } },
            { "tool": "cad_set_parameter", "args": { "name": "Flansch_H", "expr": "20", "unit": "mm" } },
            { "tool": "cad_run_fem", "args": { "mesher": "tet10", "grid_resolution": 6 } },
            { "tool": "cad_run_fem", "args": { "mesher": "hex8", "grid_resolution": 5 } }
        ]),
    );
    let batch_out = run_cli(&["batch", "dn110_r1_18_to_20_tet10.json"], ws.path());
    assert!(
        batch_out.status.success(),
        "DN110 R1.0 Tet10 batch failed: {}",
        String::from_utf8_lossy(&batch_out.stdout)
    );
    let data = parse_stdout_json(&batch_out);
    assert_eq!(data["ok"], true, "Tet10 batch ok != true: {data}");
    let results = data["results"].as_array().expect("results array");
    assert_eq!(results.len(), 5);
    for (idx, step) in results.iter().enumerate() {
        assert_eq!(step["is_error"], false, "step #{idx} is_error: {step}");
        assert_eq!(
            step["step_failed"], false,
            "step #{idx} step_failed: {step}"
        );
    }

    let expected_gmsh_ver = gmsh["version"].as_str().expect("expected gmsh version");
    let expected_gmsh_src = gmsh["source"].as_str().expect("expected gmsh source");
    let expected_gmsh_canon =
        std::fs::canonicalize(gmsh["resolved_path"].as_str().expect("expected gmsh path"))
            .expect("canonicalize expected gmsh path");

    let mut fem_results = Vec::new();
    for (step_idx, flansch_h) in [(1usize, "18mm"), (3usize, "20mm")] {
        let r = &results[step_idx]["result"];
        assert_eq!(r["ok"], true, "[{flansch_h}] FEM ok != true: {r}");
        assert_eq!(r["status"], "Valid", "[{flansch_h}] status != Valid: {r}");
        assert_eq!(r["converged"], true, "[{flansch_h}] converged != true: {r}");
        let mesher_used = r["mesher_used"].as_str().unwrap_or("");
        assert!(
            mesher_used.contains("Tet10") && mesher_used.contains("Gmsh"),
            "[{flansch_h}] expected Conformal Tet10 Gmsh, got '{mesher_used}'"
        );
        let num_elements = r["num_elements"].as_u64().unwrap_or(0);
        assert!(
            num_elements > 1000,
            "[{flansch_h}] too few Tet10 elements: {num_elements}"
        );
        let disp = r["max_displacement_mm"].as_f64().unwrap_or(0.0);
        let vm = r["max_von_mises_mpa"].as_f64().unwrap_or(0.0);
        assert!(disp.is_finite() && disp > 0.0 && vm.is_finite() && vm > 0.0);

        // Exact Gmsh provenance matching `build-windows.yml`!
        assert_eq!(
            r["gmsh_version"].as_str(),
            Some(expected_gmsh_ver),
            "[{flansch_h}] gmsh_version mismatch"
        );
        assert_eq!(
            r["gmsh_source"].as_str(),
            Some(expected_gmsh_src),
            "[{flansch_h}] gmsh_source mismatch"
        );
        let fem_gmsh_canon = std::fs::canonicalize(
            r["gmsh_resolved_path"]
                .as_str()
                .expect("gmsh_resolved_path"),
        )
        .expect("canonicalize fem gmsh path");
        assert_eq!(
            fem_gmsh_canon, expected_gmsh_canon,
            "[{flansch_h}] gmsh_resolved_path mismatch"
        );

        let cert = r["tet10_jacobian_cert"]
            .as_object()
            .expect("tet10_jacobian_cert object");
        let total_el = cert["total_elements"].as_u64().unwrap_or(0);
        let pos_el = cert["certified_positive_elements"].as_u64().unwrap_or(0);
        let inv_el = cert["certified_inverted_elements"]
            .as_u64()
            .unwrap_or(u64::MAX);
        let inc_el = cert["inconclusive_elements"].as_u64().unwrap_or(u64::MAX);
        let min_lb = cert["min_bernstein_lb"].as_f64().unwrap_or(0.0);
        assert!(total_el > 1000);
        assert_eq!(pos_el, total_el);
        assert_eq!(inv_el, 0);
        assert_eq!(inc_el, 0);
        assert_eq!(cert["all_certified_positive"], true);
        assert!(min_lb.is_finite() && min_lb > 0.0);

        fem_results.push(r);
    }

    assert_ne!(
        fem_results[0]["brep_solid_sha256"], fem_results[1]["brep_solid_sha256"],
        "Flansch_H 18->20 mm must change brep_solid_sha256"
    );
    assert!(
        fem_results[1]["mass_kg"].as_f64().unwrap() > fem_results[0]["mass_kg"].as_f64().unwrap(),
        "Flansch_H 20 mm mass_kg must exceed 18 mm mass_kg"
    );

    // Step 4 (Hex8): non-Gmsh mesher must emit null for gmsh_* fields (honest provenance)
    let r_hex8 = &results[4]["result"];
    assert_eq!(r_hex8["ok"], true);
    assert!(r_hex8["gmsh_version"].is_null());
    assert!(r_hex8["gmsh_resolved_path"].is_null());
    assert!(r_hex8["gmsh_source"].is_null());
}

#[test]
fn c19c4_cli_and_mcp_embedded_native_alu_override_clear_save_reopen_and_fem() {
    // Pure bug-fix invariant: strictly EXACT 36 MCP tools unchanged.
    assert_eq!(
        tool_definitions()
            .as_array()
            .expect("tool_definitions")
            .len(),
        36,
        "Cycle 19C4 must preserve EXACT 36 MCP tools (0 new tools)"
    );

    let ws = TempWorkspace::new("c19c4_native_alu");
    let (alu_doc, alu_out) = load_dn110_alu();
    let expected_alu_g =
        (alu_out.mass_props.volume_mm3 / 1000.0) * MaterialKind::Aluminum6061.density_g_cm3();
    let expected_steel_g =
        (alu_out.mass_props.volume_mm3 / 1000.0) * MaterialKind::AlloySteel42CrMo4.density_g_cm3();
    assert!(
        (expected_alu_g - 559.089296).abs() < 0.05,
        "unexpected DN110 Alu mass: {expected_alu_g:.6} g"
    );
    assert!(
        (expected_steel_g - 1_625.500360).abs() < 0.10,
        "unexpected DN110 Steel mass: {expected_steel_g:.6} g"
    );

    // 1. Save assembly containing embedded native DN110 Al6061 (559.089296 g)
    let mut asm = AssemblyDocument::empty("C19C4_NativeAluDN110");
    let cid = asm.add_part_component(
        "DN110_NativeAlu",
        "DN110-AL",
        alu_doc,
        [0.0; 3],
        [0.0; 3],
        true,
        [0.72, 0.76, 0.81],
    );
    assert_eq!(cid, 1);
    let init_hcasm = ws.path().join("native_alu.hcasm");
    asm.save_to_file(&init_hcasm)
        .expect("save native_alu.hcasm");

    // 2. Real compiled `hainbuch-cli assembly ... --set-material 1=42CrMo4 --save overridden.hcasm`
    let ov_out = run_cli(
        &[
            "assembly",
            "native_alu.hcasm",
            "--set-material",
            "1=42CrMo4",
            "--save",
            "overridden.hcasm",
        ],
        ws.path(),
    );
    assert!(
        ov_out.status.success(),
        "CLI override failed: {}",
        String::from_utf8_lossy(&ov_out.stdout)
    );
    let ov_p = parse_stdout_json(&ov_out);
    assert_eq!(ov_p["ok"], true);
    assert_eq!(ov_p["all_materials_verified"], true);
    assert_eq!(ov_p["has_material_source_drift"], false);
    let ov_mass = ov_p["verified_total_mass_grams"]
        .as_f64()
        .expect("overridden Steel mass");
    assert!(
        (ov_mass - expected_steel_g).abs() < 0.30,
        "Expected ~{expected_steel_g:.6} g Steel, got {ov_mass:.6} g"
    );
    assert_eq!(
        ov_p["components"][0]["verified_material"],
        "AlloySteel42CrMo4"
    );
    assert_eq!(
        ov_p["components"][0]["component_override"],
        "AlloySteel42CrMo4"
    );
    assert_eq!(ov_p["leaves"][0]["verified_material"], "AlloySteel42CrMo4");
    assert_eq!(ov_p["leaves"][0]["component_override"], "AlloySteel42CrMo4");
    assert_eq!(
        ov_p["leaves"][0]["material_status"],
        "explicit_user_assigned"
    );

    // Inspect saved `overridden.hcasm` directly: embedded `PartDocument.material` MUST STILL be Aluminum6061!
    let saved_ov = AssemblyDocument::load_from_file(&ws.path().join("overridden.hcasm"))
        .expect("reload overridden.hcasm");
    assert_eq!(
        saved_ov.components[0].material,
        Some(MaterialKind::AlloySteel42CrMo4)
    );
    match &saved_ov.components[0].source {
        ComponentSource::EmbeddedPart(part) => {
            assert_eq!(
                part.material,
                MaterialKind::Aluminum6061,
                "overridden.hcasm MUST keep embedded part.material as Aluminum6061"
            );
            assert_eq!(
                part.material_status,
                MaterialAssignmentStatus::ExplicitUserAssigned
            );
        }
        other => panic!("expected EmbeddedPart in overridden.hcasm, got {other:?}"),
    }

    // 3. Real compiled `hainbuch-cli assembly overridden.hcasm --set-material 1=clear --save cleared.hcasm`
    let clr_out = run_cli(
        &[
            "assembly",
            "overridden.hcasm",
            "--set-material",
            "1=clear",
            "--save",
            "cleared.hcasm",
        ],
        ws.path(),
    );
    assert!(
        clr_out.status.success(),
        "CLI clear failed: {}",
        String::from_utf8_lossy(&clr_out.stdout)
    );
    let clr_p = parse_stdout_json(&clr_out);
    assert_eq!(clr_p["ok"], true);
    assert_eq!(clr_p["all_materials_verified"], true);
    assert_eq!(clr_p["has_material_source_drift"], false);
    let clr_mass = clr_p["verified_total_mass_grams"]
        .as_f64()
        .expect("restored Alu mass");
    assert!(
        (clr_mass - expected_alu_g).abs() < 0.25,
        "Expected restored ~{expected_alu_g:.6} g Alu, got {clr_mass:.6} g"
    );
    assert_eq!(clr_p["components"][0]["verified_material"], "Aluminum6061");
    assert!(
        clr_p["components"][0]["component_override"].is_null(),
        "cleared component_override must be null: {}",
        clr_p["components"][0]
    );
    assert_eq!(clr_p["leaves"][0]["verified_material"], "Aluminum6061");
    assert!(
        clr_p["leaves"][0]["component_override"].is_null(),
        "cleared leaf component_override must be null: {}",
        clr_p["leaves"][0]
    );

    let saved_clr = AssemblyDocument::load_from_file(&ws.path().join("cleared.hcasm"))
        .expect("reload cleared.hcasm");
    assert_eq!(saved_clr.components[0].material, None);
    assert!(saved_clr.component_material_source_bindings.is_empty());
    match &saved_clr.components[0].source {
        ComponentSource::EmbeddedPart(part) => {
            assert_eq!(part.material, MaterialKind::Aluminum6061);
        }
        other => panic!("expected EmbeddedPart in cleared.hcasm, got {other:?}"),
    }

    // 4. Reopen `cleared.hcasm` in BOTH full AND `--lightweight` modes + checked exports + drawing
    for (label, args) in [
        ("full assembly", vec!["assembly", "cleared.hcasm"]),
        (
            "lightweight assembly",
            vec!["assembly", "cleared.hcasm", "--lightweight"],
        ),
        ("inspect", vec!["inspect", "cleared.hcasm"]),
    ] {
        let out = run_cli(&args, ws.path());
        assert!(
            out.status.success(),
            "Reopen {label} failed: {}",
            String::from_utf8_lossy(&out.stdout)
        );
        let p = parse_stdout_json(&out);
        assert_eq!(p["ok"], true, "{label}: {p}");
        assert_eq!(p["all_materials_verified"], true, "{label}: {p}");
        let m = p["verified_total_mass_grams"]
            .as_f64()
            .expect("reopened Alu mass");
        assert!(
            (m - expected_alu_g).abs() < 0.25,
            "{label}: expected ~{expected_alu_g:.6} g Alu, got {m:.6} g"
        );
        assert_eq!(
            p["components"][0]["verified_material"], "Aluminum6061",
            "{label}"
        );
        assert!(
            p["components"][0]["component_override"].is_null(),
            "{label}: component_override must remain null"
        );
        assert_eq!(
            p["leaves"][0]["verified_material"], "Aluminum6061",
            "{label}"
        );
        assert!(
            p["leaves"][0]["component_override"].is_null(),
            "{label}: leaf component_override must remain null"
        );
    }

    let exp_out = run_cli(
        &[
            "assembly",
            "cleared.hcasm",
            "--export-bom-csv",
            "cleared_bom.csv",
            "--export-bom-json",
            "cleared_bom.json",
            "--export-mass-report",
            "cleared_mass.json",
            "--export-urdf",
            "cleared_robot.urdf",
        ],
        ws.path(),
    );
    assert!(
        exp_out.status.success(),
        "Checked exports on cleared Al6061 assembly failed: {}",
        String::from_utf8_lossy(&exp_out.stdout)
    );
    let bom_csv =
        std::fs::read_to_string(ws.path().join("cleared_bom.csv")).expect("read cleared_bom.csv");
    assert!(
        bom_csv.contains("6061") && !bom_csv.contains("42CrMo4"),
        "Cleared BOM CSV must reflect Al6061, not 42CrMo4:\n{bom_csv}"
    );
    let mass_rep: Value = serde_json::from_str(
        &std::fs::read_to_string(ws.path().join("cleared_mass.json"))
            .expect("read cleared_mass.json"),
    )
    .expect("parse cleared_mass.json");
    assert!(
        (mass_rep["verified_total_mass_grams"].as_f64().unwrap() - expected_alu_g).abs() < 0.25
    );
    assert_eq!(mass_rep["leaves"][0]["verified_material"], "Aluminum6061");
    assert!(mass_rep["leaves"][0]["component_override"].is_null());
    assert!(ws.path().join("cleared_bom.json").is_file());
    assert!(ws.path().join("cleared_robot.urdf").is_file());

    let drw_out = run_cli(&["drawing", "cleared.hcasm", "cleared_alu.svg"], ws.path());
    assert!(drw_out.status.success());
    let drw_p = parse_stdout_json(&drw_out);
    assert_eq!(drw_p["mass_verified"], true);
    assert_eq!(drw_p["title_block_mass_display"], "559.1 g");

    // 5. MCP `cad_assembly_run` (`clear: true` & `material: null` & lightweight & conflict check)
    let mut srv = McpServer::new(AgentSession::new_empty("C19C4NativeMcp"));
    srv.session
        .set_workspace_root(Some(ws.path().to_path_buf()));

    let (r_open, p_open) = mcp_call_tool(
        &mut srv,
        1,
        "cad_open",
        json!({ "path": "overridden.hcasm" }),
    );
    assert_eq!(r_open["result"]["isError"], false);
    assert!((p_open["verified_total_mass_grams"].as_f64().unwrap() - expected_steel_g).abs() < 0.3);
    assert_eq!(
        p_open["components"][0]["component_override"],
        "AlloySteel42CrMo4"
    );

    // Clear with `clear: true`
    let (r_clr1, p_clr1) = mcp_call_tool(
        &mut srv,
        2,
        "cad_assembly_run",
        json!({
            "mode": "inspect",
            "component_materials": [{ "component_id": 1, "clear": true }]
        }),
    );
    assert_eq!(r_clr1["result"]["isError"], false);
    assert!((p_clr1["verified_total_mass_grams"].as_f64().unwrap() - expected_alu_g).abs() < 0.25);
    assert_eq!(p_clr1["components"][0]["verified_material"], "Aluminum6061");
    assert!(p_clr1["components"][0]["component_override"].is_null());

    // Re-apply Steel override, verify conflicting `{clear: true, material: "42CrMo4"}` fails closed,
    // then clear with `material: null`
    let (r_ov2, p_ov2) = mcp_call_tool(
        &mut srv,
        3,
        "cad_assembly_run",
        json!({
            "mode": "inspect",
            "component_materials": [{ "component_id": 1, "material": "42CrMo4" }]
        }),
    );
    assert_eq!(r_ov2["result"]["isError"], false);
    assert!((p_ov2["verified_total_mass_grams"].as_f64().unwrap() - expected_steel_g).abs() < 0.3);
    assert_eq!(
        p_ov2["components"][0]["component_override"],
        "AlloySteel42CrMo4"
    );

    let (r_conflict, p_conflict) = mcp_call_tool(
        &mut srv,
        4,
        "cad_assembly_run",
        json!({
            "mode": "inspect",
            "component_materials": [{ "component_id": 1, "clear": true, "material": "42CrMo4" }]
        }),
    );
    assert_eq!(
        r_conflict["result"]["isError"], true,
        "Conflicting clear=true + material must fail closed: {p_conflict}"
    );

    let (r_clr2, p_clr2) = mcp_call_tool(
        &mut srv,
        5,
        "cad_assembly_run",
        json!({
            "mode": "inspect",
            "component_materials": [{ "component_id": 1, "material": Value::Null }]
        }),
    );
    assert_eq!(r_clr2["result"]["isError"], false);
    assert!((p_clr2["verified_total_mass_grams"].as_f64().unwrap() - expected_alu_g).abs() < 0.25);
    assert_eq!(p_clr2["components"][0]["verified_material"], "Aluminum6061");
    assert!(p_clr2["components"][0]["component_override"].is_null());

    // Lightweight reopen in MCP session confirms restored Aluminum6061
    let (r_ldr, p_ldr) = mcp_call_tool(
        &mut srv,
        6,
        "cad_assembly_run",
        json!({ "mode": "open", "path": "cleared.hcasm", "lightweight": true }),
    );
    assert_eq!(r_ldr["result"]["isError"], false);
    assert_eq!(p_ldr["lightweight"], true);
    assert!((p_ldr["verified_total_mass_grams"].as_f64().unwrap() - expected_alu_g).abs() < 0.25);
    assert_eq!(p_ldr["components"][0]["verified_material"], "Aluminum6061");
    assert!(p_ldr["components"][0]["component_override"].is_null());

    // 6. Live N-body contact FEM via CLI + MCP on embedded native [LowerSteel, UpperNativeAlu]
    if !require_live_gmsh_or_skip(
        "c19c4_cli_and_mcp_embedded_native_alu_override_clear_save_reopen_and_fem",
    ) {
        return;
    }

    let _fem_hcasm = make_stacked_y_hcasm(
        ws.path(),
        "fem_native_alu.hcasm",
        "C19C4_FemNativeAlu",
        MaterialKind::AlloySteel42CrMo4,
        MaterialKind::Aluminum6061,
    );

    let fem_init_out = run_cli(
        &[
            "assembly",
            "fem_native_alu.hcasm",
            "--run-nbody-contact",
            "--contact-mode",
            "bonded",
            "--grid-res",
            "4",
            "--fixed-body",
            "0",
            "--loaded-body",
            "1",
            "--fx",
            "0",
            "--fy",
            "-100",
            "--fz",
            "0",
        ],
        ws.path(),
    );
    assert!(
        fem_init_out.status.success(),
        "Initial FEM failed: {}",
        String::from_utf8_lossy(&fem_init_out.stdout)
    );
    let fem_init_p = parse_stdout_json(&fem_init_out);
    let d_init = fem_init_p["nbody_contact_fem"]["max_displacement_mm"]
        .as_f64()
        .expect("init disp");
    let sha_init = fem_init_p["nbody_contact_fem"]["composite_material_sha256"]
        .as_str()
        .expect("init composite_material_sha256")
        .to_string();
    assert_eq!(
        fem_init_p["nbody_contact_fem"]["body_materials"][1]["material"],
        "Aluminum6061"
    );

    // Override upper block (comp #2) -> 42CrMo4 + save + FEM: stiffer response, embedded doc still Al6061
    let fem_ov_out = run_cli(
        &[
            "assembly",
            "fem_native_alu.hcasm",
            "--set-material",
            "2=42CrMo4",
            "--save",
            "fem_native_overridden.hcasm",
            "--run-nbody-contact",
            "--contact-mode",
            "bonded",
            "--grid-res",
            "4",
            "--fixed-body",
            "0",
            "--loaded-body",
            "1",
            "--fx",
            "0",
            "--fy",
            "-100",
            "--fz",
            "0",
        ],
        ws.path(),
    );
    assert!(
        fem_ov_out.status.success(),
        "Overridden FEM failed: {}",
        String::from_utf8_lossy(&fem_ov_out.stdout)
    );
    let fem_ov_p = parse_stdout_json(&fem_ov_out);
    let d_steel = fem_ov_p["nbody_contact_fem"]["max_displacement_mm"]
        .as_f64()
        .expect("steel disp");
    let sha_steel = fem_ov_p["nbody_contact_fem"]["composite_material_sha256"]
        .as_str()
        .expect("steel sha")
        .to_string();
    assert_eq!(
        fem_ov_p["nbody_contact_fem"]["body_materials"][1]["material"],
        "AlloySteel42CrMo4"
    );
    assert_ne!(sha_steel, sha_init);
    assert!(
        d_steel > 0.0 && d_steel < d_init,
        "Overridden All-Steel must be stiffer than Mixed [Steel,Alu]: steel={d_steel:.8}, init={d_init:.8}"
    );
    let fem_ov_doc =
        AssemblyDocument::load_from_file(&ws.path().join("fem_native_overridden.hcasm"))
            .expect("reload fem_native_overridden.hcasm");
    match &fem_ov_doc.components[1].source {
        ComponentSource::EmbeddedPart(p) => assert_eq!(p.material, MaterialKind::Aluminum6061),
        other => panic!("expected EmbeddedPart, got {other:?}"),
    }

    // Clear upper block override via CLI `--set-material 2=clear` -> exact Al6061 FEM restored!
    let fem_clr_out = run_cli(
        &[
            "assembly",
            "fem_native_overridden.hcasm",
            "--set-material",
            "2=clear",
            "--save",
            "fem_native_cleared.hcasm",
            "--run-nbody-contact",
            "--contact-mode",
            "bonded",
            "--grid-res",
            "4",
            "--fixed-body",
            "0",
            "--loaded-body",
            "1",
            "--fx",
            "0",
            "--fy",
            "-100",
            "--fz",
            "0",
        ],
        ws.path(),
    );
    assert!(
        fem_clr_out.status.success(),
        "Cleared FEM failed: {}",
        String::from_utf8_lossy(&fem_clr_out.stdout)
    );
    let fem_clr_p = parse_stdout_json(&fem_clr_out);
    assert_eq!(
        fem_clr_p["nbody_contact_fem"]["body_materials"][1]["material"],
        "Aluminum6061"
    );
    assert_eq!(
        fem_clr_p["nbody_contact_fem"]["composite_material_sha256"].as_str(),
        Some(sha_init.as_str()),
        "Cleared FEM must restore exact initial composite_material_sha256"
    );
    let d_cleared = fem_clr_p["nbody_contact_fem"]["max_displacement_mm"]
        .as_f64()
        .expect("cleared disp");
    assert!(
        (d_cleared - d_init).abs() < 1e-9 && d_cleared > d_steel,
        "Cleared FEM must restore exact Alu displacement: cleared={d_cleared:.10}, init={d_init:.10}, steel={d_steel:.10}"
    );

    // MCP `cad_assembly_run` clearing with `material: null` + `run_nbody_contact: true`
    let (r_mcp_fem, p_mcp_fem) = mcp_call_tool(
        &mut srv,
        7,
        "cad_assembly_run",
        json!({
            "mode": "open",
            "path": "fem_native_overridden.hcasm",
            "component_materials": [{ "component_id": 2, "material": Value::Null }],
            "run_nbody_contact": true,
            "contact_mode": "bonded",
            "grid_resolution": 4,
            "fixed_body_index": 0,
            "loaded_body_index": 1,
            "force_n": [0.0, -100.0, 0.0]
        }),
    );
    assert_eq!(
        r_mcp_fem["result"]["isError"], false,
        "MCP FEM clear failed: {p_mcp_fem}"
    );
    assert_eq!(
        p_mcp_fem["nbody_contact_fem"]["body_materials"][1]["material"],
        "Aluminum6061"
    );
    assert_eq!(
        p_mcp_fem["nbody_contact_fem"]["composite_material_sha256"].as_str(),
        Some(sha_init.as_str())
    );
    assert!(p_mcp_fem["components"][1]["component_override"].is_null());
    let d_mcp = p_mcp_fem["nbody_contact_fem"]["max_displacement_mm"]
        .as_f64()
        .expect("mcp cleared disp");
    assert!((d_mcp - d_init).abs() < 1e-9);
}

#[test]
fn c19c4_cli_and_mcp_embedded_plain_step_override_clear_fail_closed_exports_and_fem() {
    let ws = TempWorkspace::new("c19c4_emb_plain_step");
    let (_alu_doc, alu_out) = load_dn110_alu();
    let alu_solid = alu_out.solid.as_ref().expect("DN110 solid");
    let expected_steel_g =
        (alu_out.mass_props.volume_mm3 / 1000.0) * MaterialKind::AlloySteel42CrMo4.density_g_cm3();
    assert!(
        (expected_steel_g - 1_625.500360).abs() < 0.10,
        "unexpected DN110 Steel mass: {expected_steel_g:.6} g"
    );

    // 1. Export plain DN110 STEP (no sidecar, no semantic material) and embed as PartDocument
    let plain_step = ws.path().join("dn110_embedded_plain.step");
    alu_solid
        .export_step(&plain_step)
        .expect("export plain DN110 STEP");
    let (plain_part, _) =
        PartDocument::import_from_cad_file(&plain_step, 0.25).expect("import plain STEP");
    assert_eq!(
        plain_part.material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );

    let mut asm = AssemblyDocument::empty("C19C4_EmbeddedPlainStepDN110");
    let cid = asm.add_part_component(
        "DN110_EmbeddedPlain",
        "DN110-EPL",
        plain_part,
        [0.0; 3],
        [0.0; 3],
        true,
        [0.65, 0.68, 0.72],
    );
    assert_eq!(cid, 1);
    let init_hcasm = ws.path().join("emb_plain.hcasm");
    asm.save_to_file(&init_hcasm).expect("save emb_plain.hcasm");

    let sentinel_bytes = b"DO_NOT_OVERWRITE_SENTINEL_19C4\n";
    let assert_all_checked_exports_fail_closed = |hcasm: &str, prefix: &str| {
        let s_csv = ws.path().join(format!("{prefix}_bom.csv"));
        let s_json = ws.path().join(format!("{prefix}_bom.json"));
        let s_mass = ws.path().join(format!("{prefix}_mass.json"));
        let s_urdf = ws.path().join(format!("{prefix}_robot.urdf"));
        for sp in [&s_csv, &s_json, &s_mass, &s_urdf] {
            std::fs::write(sp, sentinel_bytes).expect("write sentinel");
        }
        for (flag, fname, sp) in [
            ("--export-bom-csv", format!("{prefix}_bom.csv"), &s_csv),
            ("--export-bom-json", format!("{prefix}_bom.json"), &s_json),
            (
                "--export-mass-report",
                format!("{prefix}_mass.json"),
                &s_mass,
            ),
            ("--export-urdf", format!("{prefix}_robot.urdf"), &s_urdf),
        ] {
            let out = run_cli(&["assembly", hcasm, flag, &fname], ws.path());
            assert!(
                !out.status.success(),
                "{prefix}: {flag} on unverified embedded plain STEP MUST fail closed"
            );
            let p = parse_stdout_json(&out);
            assert_eq!(p["ok"], false, "{prefix} {flag}: {p}");
            assert_eq!(p["details"]["file_written"], false, "{prefix} {flag}: {p}");
            assert_eq!(p["details"]["bytes_written"], 0, "{prefix} {flag}: {p}");
            assert_eq!(
                std::fs::read(sp).expect("read sentinel"),
                sentinel_bytes,
                "{prefix} {flag}: pre-existing sentinel MUST remain byte-identical"
            );
        }
        assert!(
            !ws.path().join(format!("{prefix}_robot_meshes")).exists(),
            "{prefix}: failed URDF export must not create _meshes directory"
        );
    };

    // 2. Initial inspect & assembly: UnassignedUnknown, verified_mass == null, checked exports fail closed,
    //    while geometry STEP export still succeeds!
    for args in [
        vec!["inspect", "emb_plain.hcasm"],
        vec!["assembly", "emb_plain.hcasm"],
    ] {
        let out = run_cli(&args, ws.path());
        assert!(
            out.status.success(),
            "Initial {args:?} must open geometry cleanly: {}",
            String::from_utf8_lossy(&out.stdout)
        );
        let p = parse_stdout_json(&out);
        assert_eq!(p["ok"], true);
        assert_eq!(p["all_materials_verified"], false);
        assert!(p["verified_total_mass_grams"].is_null());
        assert!(p["verified_mass_kg"].is_null());
        assert!(p["verified_center_of_gravity_mm"].is_null());
        assert_eq!(p["leaves"][0]["material_status"], "unassigned_unknown");
        assert!(p["components"][0]["component_override"].is_null());
    }
    assert_all_checked_exports_fail_closed("emb_plain.hcasm", "init");

    let init_step_out = run_cli(
        &[
            "assembly",
            "emb_plain.hcasm",
            "--export-step",
            "init_geom.step",
        ],
        ws.path(),
    );
    assert!(
        init_step_out.status.success(),
        "Geometry STEP export must succeed on unverified embedded plain STEP"
    );
    assert!(ws.path().join("init_geom.step").metadata().unwrap().len() > 1000);

    // 3. CLI `--set-material 1=42CrMo4 --save emb_plain_overridden.hcasm`: verified 1,625.500360 g,
    //    checked exports succeed, embedded PartDocument.material_status remains UnassignedUnknown!
    let ov_out = run_cli(
        &[
            "assembly",
            "emb_plain.hcasm",
            "--set-material",
            "1=42CrMo4",
            "--save",
            "emb_plain_overridden.hcasm",
            "--export-bom-csv",
            "ov_bom.csv",
            "--export-bom-json",
            "ov_bom.json",
            "--export-mass-report",
            "ov_mass.json",
            "--export-urdf",
            "ov_robot.urdf",
        ],
        ws.path(),
    );
    assert!(
        ov_out.status.success(),
        "Override on embedded plain STEP must succeed: {}",
        String::from_utf8_lossy(&ov_out.stdout)
    );
    let ov_p = parse_stdout_json(&ov_out);
    assert_eq!(ov_p["all_materials_verified"], true);
    assert_eq!(ov_p["has_material_source_drift"], false);
    assert!(
        (ov_p["verified_total_mass_grams"].as_f64().unwrap() - expected_steel_g).abs() < 0.30,
        "Expected ~{expected_steel_g:.6} g Steel, got {}",
        ov_p["verified_total_mass_grams"]
    );
    assert_eq!(
        ov_p["components"][0]["verified_material"],
        "AlloySteel42CrMo4"
    );
    assert_eq!(
        ov_p["components"][0]["component_override"],
        "AlloySteel42CrMo4"
    );
    assert_eq!(
        ov_p["components"][0]["component_override_source_sha256"]
            .as_str()
            .map(str::len),
        Some(64),
        "Bound linked embedded override must expose 64-hex source SHA-256"
    );
    assert!(ws.path().join("ov_bom.csv").is_file());
    assert!(ws.path().join("ov_bom.json").is_file());
    assert!(ws.path().join("ov_mass.json").is_file());
    assert!(ws.path().join("ov_robot.urdf").is_file());

    let saved_ov = AssemblyDocument::load_from_file(&ws.path().join("emb_plain_overridden.hcasm"))
        .expect("reload emb_plain_overridden.hcasm");
    assert_eq!(
        saved_ov.components[0].material,
        Some(MaterialKind::AlloySteel42CrMo4)
    );
    assert!(saved_ov.component_material_source_bindings.contains_key(&1));
    match &saved_ov.components[0].source {
        ComponentSource::EmbeddedPart(part) => {
            assert_eq!(
                part.material_status,
                MaterialAssignmentStatus::UnassignedUnknown,
                "Embedded plain STEP PartDocument.material_status MUST remain UnassignedUnknown!"
            );
        }
        other => panic!("expected EmbeddedPart, got {other:?}"),
    }

    // 4. CLI `--set-material 1=clear --save emb_plain_cleared.hcasm` -> reopen full & `--lightweight`:
    //    back to UnassignedUnknown, verified_mass == null, ALL checked exports fail closed leaving
    //    sentinels byte-identical, while `--export-step` geometry export still works!
    let clr_out = run_cli(
        &[
            "assembly",
            "emb_plain_overridden.hcasm",
            "--set-material",
            "1=clear",
            "--save",
            "emb_plain_cleared.hcasm",
        ],
        ws.path(),
    );
    assert!(
        clr_out.status.success(),
        "Clear on embedded plain STEP failed: {}",
        String::from_utf8_lossy(&clr_out.stdout)
    );
    let clr_p = parse_stdout_json(&clr_out);
    assert_eq!(clr_p["ok"], true);
    assert_eq!(clr_p["all_materials_verified"], false);
    assert!(clr_p["verified_total_mass_grams"].is_null());
    assert!(clr_p["verified_mass_kg"].is_null());
    assert_eq!(clr_p["leaves"][0]["material_status"], "unassigned_unknown");
    assert!(clr_p["components"][0]["component_override"].is_null());
    assert!(clr_p["components"][0]["component_override_source_sha256"].is_null());

    for (label, args) in [
        ("cleared full", vec!["assembly", "emb_plain_cleared.hcasm"]),
        (
            "cleared lightweight",
            vec!["assembly", "emb_plain_cleared.hcasm", "--lightweight"],
        ),
        (
            "cleared inspect",
            vec!["inspect", "emb_plain_cleared.hcasm"],
        ),
    ] {
        let out = run_cli(&args, ws.path());
        assert!(out.status.success(), "{label} failed");
        let p = parse_stdout_json(&out);
        assert_eq!(p["ok"], true, "{label}");
        assert_eq!(p["all_materials_verified"], false, "{label}");
        assert!(p["verified_total_mass_grams"].is_null(), "{label}");
        assert_eq!(
            p["leaves"][0]["material_status"], "unassigned_unknown",
            "{label}"
        );
        assert!(
            p["components"][0]["component_override"].is_null(),
            "{label}"
        );
    }
    assert_all_checked_exports_fail_closed("emb_plain_cleared.hcasm", "cleared");

    let clr_step_out = run_cli(
        &[
            "assembly",
            "emb_plain_cleared.hcasm",
            "--export-step",
            "cleared_geom.step",
        ],
        ws.path(),
    );
    assert!(
        clr_step_out.status.success(),
        "Geometry STEP export must still succeed after clear: {}",
        String::from_utf8_lossy(&clr_step_out.stdout)
    );
    assert!(
        ws.path()
            .join("cleared_geom.step")
            .metadata()
            .unwrap()
            .len()
            > 1000
    );

    let clr_drw_out = run_cli(
        &["drawing", "emb_plain_cleared.hcasm", "cleared_draft.svg"],
        ws.path(),
    );
    assert!(clr_drw_out.status.success());
    let clr_drw_p = parse_stdout_json(&clr_drw_out);
    assert_eq!(clr_drw_p["all_materials_verified"], false);
    assert_eq!(clr_drw_p["mass_verified"], false);
    assert_eq!(clr_drw_p["approval_valid"], false);
    assert_eq!(clr_drw_p["title_block_mass_display"], "UNBEKANNT / N/A");

    // Verify MCP clear via `material: null` + lightweight reopen -> `cad_export` STEP works!
    let mut srv = McpServer::new(AgentSession::new_empty("C19C4EmbPlainMcp"));
    srv.session
        .set_workspace_root(Some(ws.path().to_path_buf()));
    let (r_mcp_clr, p_mcp_clr) = mcp_call_tool(
        &mut srv,
        1,
        "cad_assembly_run",
        json!({
            "mode": "open",
            "path": "emb_plain_overridden.hcasm",
            "component_materials": [{ "component_id": 1, "material": Value::Null }]
        }),
    );
    assert_eq!(r_mcp_clr["result"]["isError"], false);
    assert_eq!(p_mcp_clr["all_materials_verified"], false);
    assert!(p_mcp_clr["verified_total_mass_grams"].is_null());
    assert!(p_mcp_clr["components"][0]["component_override"].is_null());

    let (r_ldr_open, p_ldr_open) = mcp_call_tool(
        &mut srv,
        2,
        "cad_assembly_run",
        json!({
            "mode": "open",
            "path": "emb_plain_cleared.hcasm",
            "lightweight": true
        }),
    );
    assert_eq!(r_ldr_open["result"]["isError"], false);
    assert_eq!(p_ldr_open["lightweight"], true);
    assert_eq!(p_ldr_open["all_materials_verified"], false);

    let (r_exp_step, p_exp_step) = mcp_call_tool(
        &mut srv,
        3,
        "cad_export",
        json!({ "output_path": "mcp_ldr_cleared_geom.step" }),
    );
    assert_eq!(
        r_exp_step["result"]["isError"], false,
        "Geometry STEP export after lightweight open must succeed: {p_exp_step}"
    );
    assert!(
        ws.path()
            .join("mcp_ldr_cleared_geom.step")
            .metadata()
            .unwrap()
            .len()
            > 1000
    );

    // 5. 2-body stacked-Y [LowerSteel, UpperEmbeddedPlainStep]: N-body contact FEM lifecycle
    //    (fail-closed initially -> succeeds when overridden -> fails closed after clear -> fails closed on drift)
    let cube_doc = make_10mm_cube_doc("PlainCubeRaw", MaterialKind::AlloySteel42CrMo4);
    let cube_solid = cube_doc.rebuild(0.25).solid.expect("cube solid");
    let plain_cube_step = ws.path().join("emb_plain_cube.step");
    cube_solid
        .export_step(&plain_cube_step)
        .expect("export plain cube STEP");
    let (plain_cube_part, _) =
        PartDocument::import_from_cad_file(&plain_cube_step, 0.25).expect("import plain cube STEP");
    assert_eq!(
        plain_cube_part.material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );

    let mut fem_asm = AssemblyDocument::empty("C19C4_FemEmbPlainStep");
    fem_asm.add_part_component(
        "LowerSteel",
        "P-LOW",
        make_10mm_cube_doc("LowerSteel", MaterialKind::AlloySteel42CrMo4),
        [0.0, 0.0, 0.0],
        [0.0; 3],
        true,
        [0.6; 3],
    );
    fem_asm.add_part_component(
        "UpperEmbeddedPlainStep",
        "P-UP-PLAIN",
        plain_cube_part,
        [0.0, 10.0, 0.0],
        [0.0; 3],
        true,
        [0.8; 3],
    );
    fem_asm
        .save_to_file(&ws.path().join("fem_emb_plain.hcasm"))
        .expect("save fem_emb_plain.hcasm");

    // 5a. Initial FEM fails closed; geometry STEP export still succeeds
    let fem_init_fail = run_cli(
        &[
            "assembly",
            "fem_emb_plain.hcasm",
            "--run-nbody-contact",
            "--contact-mode",
            "bonded",
            "--grid-res",
            "4",
            "--fx",
            "0",
            "--fy",
            "-100",
            "--fz",
            "0",
        ],
        ws.path(),
    );
    assert!(
        !fem_init_fail.status.success(),
        "Initial FEM on embedded plain STEP MUST fail closed"
    );
    let fem_init_fail_p = parse_stdout_json(&fem_init_fail);
    assert_eq!(fem_init_fail_p["ok"], false);
    assert_eq!(fem_init_fail_p["details"]["all_materials_verified"], false);

    if require_live_gmsh_or_skip(
        "c19c4_cli_and_mcp_embedded_plain_step_override_clear_fail_closed_exports_and_fem",
    ) {
        // 5b. Override #2 -> 42CrMo4 + save -> FEM succeeds!
        let fem_ov_ok = run_cli(
            &[
                "assembly",
                "fem_emb_plain.hcasm",
                "--set-material",
                "2=42CrMo4",
                "--save",
                "fem_emb_plain_ov.hcasm",
                "--run-nbody-contact",
                "--contact-mode",
                "bonded",
                "--grid-res",
                "4",
                "--fixed-body",
                "0",
                "--loaded-body",
                "1",
                "--fx",
                "0",
                "--fy",
                "-100",
                "--fz",
                "0",
            ],
            ws.path(),
        );
        assert!(
            fem_ov_ok.status.success(),
            "Overridden embedded plain STEP FEM must succeed: {}",
            String::from_utf8_lossy(&fem_ov_ok.stdout)
        );
        let fem_ov_p = parse_stdout_json(&fem_ov_ok);
        assert_eq!(fem_ov_p["nbody_contact_fem"]["converged"], true);
        assert_eq!(
            fem_ov_p["nbody_contact_fem"]["body_materials"][1]["material"],
            "AlloySteel42CrMo4"
        );

        // 5c. Clear #2 -> save -> FEM fails closed again, while --export-step works!
        let fem_clr_save = run_cli(
            &[
                "assembly",
                "fem_emb_plain_ov.hcasm",
                "--set-material",
                "2=clear",
                "--save",
                "fem_emb_plain_clr.hcasm",
            ],
            ws.path(),
        );
        assert!(fem_clr_save.status.success());

        let fem_clr_fail = run_cli(
            &[
                "assembly",
                "fem_emb_plain_clr.hcasm",
                "--run-nbody-contact",
                "--contact-mode",
                "bonded",
                "--grid-res",
                "4",
                "--fx",
                "0",
                "--fy",
                "-100",
                "--fz",
                "0",
            ],
            ws.path(),
        );
        assert!(
            !fem_clr_fail.status.success(),
            "Cleared embedded plain STEP FEM MUST fail closed"
        );
        let fem_clr_fail_p = parse_stdout_json(&fem_clr_fail);
        assert_eq!(fem_clr_fail_p["ok"], false);
        assert_eq!(fem_clr_fail_p["details"]["all_materials_verified"], false);

        let fem_clr_geom = run_cli(
            &[
                "assembly",
                "fem_emb_plain_clr.hcasm",
                "--export-step",
                "fem_clr_geom.step",
            ],
            ws.path(),
        );
        assert!(fem_clr_geom.status.success());
        assert!(
            ws.path()
                .join("fem_clr_geom.step")
                .metadata()
                .unwrap()
                .len()
                > 1000
        );

        // 5d. External STEP drift on `fem_emb_plain_ov.hcasm` -> FEM fails closed with drift=true!
        let mut cube_bytes = std::fs::read(&plain_cube_step).expect("read cube step");
        cube_bytes.extend_from_slice(b"\n/* DRIFT_19C4_CUBE */\n");
        std::fs::write(&plain_cube_step, cube_bytes).expect("drift cube step");

        let fem_drift_fail = run_cli(
            &[
                "assembly",
                "fem_emb_plain_ov.hcasm",
                "--run-nbody-contact",
                "--contact-mode",
                "bonded",
                "--grid-res",
                "4",
                "--fx",
                "0",
                "--fy",
                "-100",
                "--fz",
                "0",
            ],
            ws.path(),
        );
        assert!(
            !fem_drift_fail.status.success(),
            "Drifted embedded plain STEP FEM MUST fail closed"
        );
        let fem_drift_p = parse_stdout_json(&fem_drift_fail);
        assert_eq!(fem_drift_p["ok"], false);
        assert_eq!(fem_drift_p["details"]["all_materials_verified"], false);
        assert_eq!(fem_drift_p["details"]["has_material_source_drift"], true);
    }

    // 6. External STEP drift on DN110 `emb_plain_overridden.hcasm` through BOTH CLI & MCP
    let mut dn110_bytes = std::fs::read(&plain_step).expect("read dn110 plain step");
    dn110_bytes.extend_from_slice(b"\n/* DRIFT_19C4_DN110 */\n");
    std::fs::write(&plain_step, dn110_bytes).expect("drift dn110 plain step");

    let drift_sentinel = ws.path().join("drift_emb_bom.csv");
    std::fs::write(&drift_sentinel, sentinel_bytes).expect("write drift sentinel");
    let cli_drift = run_cli(
        &[
            "assembly",
            "emb_plain_overridden.hcasm",
            "--export-bom-csv",
            "drift_emb_bom.csv",
        ],
        ws.path(),
    );
    assert!(
        !cli_drift.status.success(),
        "Drifted bound override on embedded STEP must fail closed on BOM export"
    );
    let cli_drift_p = parse_stdout_json(&cli_drift);
    assert_eq!(cli_drift_p["ok"], false);
    assert_eq!(cli_drift_p["details"]["all_materials_verified"], false);
    assert_eq!(cli_drift_p["details"]["has_material_source_drift"], true);
    assert_eq!(
        std::fs::read(&drift_sentinel).expect("read drift sentinel"),
        sentinel_bytes
    );

    let (r_mcp_drift, p_mcp_drift) = mcp_call_tool(
        &mut srv,
        4,
        "cad_open",
        json!({ "path": "emb_plain_overridden.hcasm" }),
    );
    assert_eq!(r_mcp_drift["result"]["isError"], false);
    assert_eq!(p_mcp_drift["all_materials_verified"], false);
    assert_eq!(p_mcp_drift["has_material_source_drift"], true);
    assert!(p_mcp_drift["verified_total_mass_grams"].is_null());

    let (r_mcp_drw, p_mcp_drw) = mcp_call_tool(
        &mut srv,
        5,
        "cad_generate_drawing",
        json!({ "format": "svg", "output_path": "mcp_emb_drifted.svg" }),
    );
    assert_eq!(r_mcp_drw["result"]["isError"], false);
    assert_eq!(p_mcp_drw["has_material_source_drift"], true);
    assert_eq!(p_mcp_drw["approval_valid"], false);
    assert_eq!(p_mcp_drw["title_block_mass_display"], "UNBEKANNT / N/A");

    // 7. Direct plain STEP (`ComponentSource::StepFile`) positive control: override -> clear -> reopen!
    let direct_step = ws.path().join("dn110_direct_plain.step");
    alu_solid
        .export_step(&direct_step)
        .expect("export direct plain STEP");
    let mut direct_asm = AssemblyDocument::empty("C19C4_DirectPlainStepControl");
    direct_asm.add_step_component(
        "DirectPlainFlange",
        "DN110-DIR",
        direct_step,
        [0.0; 3],
        [0.0; 3],
        true,
        [0.7; 3],
    );
    direct_asm
        .save_to_file(&ws.path().join("direct_plain.hcasm"))
        .expect("save direct_plain.hcasm");

    let dir_ov = run_cli(
        &[
            "assembly",
            "direct_plain.hcasm",
            "--set-material",
            "1=42CrMo4",
            "--save",
            "direct_overridden.hcasm",
        ],
        ws.path(),
    );
    assert!(dir_ov.status.success());
    let dir_ov_p = parse_stdout_json(&dir_ov);
    assert_eq!(dir_ov_p["all_materials_verified"], true);
    assert_eq!(
        dir_ov_p["components"][0]["component_override"],
        "AlloySteel42CrMo4"
    );
    assert!(
        (dir_ov_p["verified_total_mass_grams"].as_f64().unwrap() - expected_steel_g).abs() < 0.30
    );

    let dir_clr = run_cli(
        &[
            "assembly",
            "direct_overridden.hcasm",
            "--set-material",
            "1=clear",
            "--save",
            "direct_cleared.hcasm",
        ],
        ws.path(),
    );
    assert!(dir_clr.status.success());
    let dir_clr_p = parse_stdout_json(&dir_clr);
    assert_eq!(dir_clr_p["all_materials_verified"], false);
    assert!(dir_clr_p["verified_total_mass_grams"].is_null());
    assert!(dir_clr_p["components"][0]["component_override"].is_null());

    for args in [
        vec!["assembly", "direct_cleared.hcasm"],
        vec!["assembly", "direct_cleared.hcasm", "--lightweight"],
    ] {
        let out = run_cli(&args, ws.path());
        assert!(out.status.success());
        let p = parse_stdout_json(&out);
        assert_eq!(p["all_materials_verified"], false);
        assert!(p["verified_total_mass_grams"].is_null());
        assert_eq!(p["leaves"][0]["material_status"], "unassigned_unknown");
        assert!(p["components"][0]["component_override"].is_null());
    }
}
