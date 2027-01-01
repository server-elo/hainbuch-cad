//! Cycle 19B4 CLI / Batch / MCP OpenFOAM CFD & STEP/Interchange Integrity Laboratory.
//!
//! Spawns real `hainbuch-cli` subprocesses (`CARGO_BIN_EXE_hainbuch-cli`) and drives `AgentSession`
//! + `McpServer` directly (ZERO `std::env::set_var` / `remove_var`!) to prove end-to-end:
//!
//! **Package A — OpenFOAM CFD Integrity:**
//! - Solid `50×40×20` box (`0` holes) Emulsion `40 bar` & explicit `0` channels: NO phantom `6×Ø5`,
//!   NO `Score 100`/`20` `OK`, `overall_verdict != PASS`, `case_export_allowed = false`, `0` files
//!   created, `0` spy invocations, non-zero CLI & Batch exit.
//! - DN110 (`6×Ø10.5` bolt holes): excluded as `BOLT_OR_FASTENER_HOLE_EXCLUDED`, `0` confirmed
//!   passages, fail-closed (`0` files created, `0` spy invocations, non-zero exit).
//! - Air `40 bar`: `INCOMPRESSIBLE_MODEL_INVALID_COMPRESSIBLE_REGIME` (`Ma ~ 6.1 >> 0.30`),
//!   `BLOCKED_BEFORE_EXPORT` BEFORE writing ANY file (`0/U`, `Allrun`, STL) or launching solver
//!   (both when solver is missing AND when spy solver is present), sentinel untouched, non-zero exit.
//! - Stale geometry (`expected_geometry_brep_sha256` mismatch & post-confirmation mutation):
//!   fail-closed BEFORE file creation or solver launch (`0` files, `0` spy invocations).
//! - Positive control (`50×40×20` box + real `Ø5×20` through-bore + explicit user confirmation +
//!   Emulsion `2 bar`): honest 1D screening (`~15.92 m/s`, `~18.75 L/min`), `INCOMPRESSIBLE_VALID`,
//!   `case_export_allowed = true`, offline `export_case` writes valid `0/U`, `Allrun`, STL, manifest
//!   (explicitly marked 1D screening + offline draft, NOT 3D CFD proof or production approval!),
//!   and hermetic spy solver execution proves both converged PASS and missing-continuity NOT_VERIFIED.
//!
//! **Package B — STEP Semantic Material Provenance, `UnassignedUnknown`, Format-Conflict & STL/IGES:**
//! - Native Alu DN110 (`~0.559 kg`): `min_mass 1 kg` -> `FAIL` (`exit 1`); `max_mass 1 kg` -> `PASS` (`exit 0`).
//! - Own STEP AP214 & AP242 roundtrip (WITH and WITHOUT `.pmi.json` sidecar): preserves Alu (`~0.559 kg`),
//!   `min 1 kg` -> `FAIL` (`exit 1`), `max 1 kg` -> `PASS` (`exit 0`).
//! - Independently generated third-party STEP (standard ISO 10303 `MATERIAL_DESIGNATION` +
//!   `MASS_DENSITY_MEASURE`, zero Hainbuch comments/sidecar): recognizes Alu (`~0.559 kg`).
//! - Geometry-identical plain STEP with NO material: `unassigned_unknown`, `verified_mass_kg = null`,
//!   geometry still measurable & editable, BOTH `min 1 kg` AND `max 1 kg` fail closed as `NOT_VERIFIED`
//!   (`release_allowed = false`, `exit 1`), FEM/modal/balancing rejected; explicit user material assignment
//!   transitions cleanly to `explicit_user_assigned` and restores exact native `FAIL` / `PASS` parity!
//! - Tampered / wrong / foreign `.pmi.json` sidecar: rejected fail-closed (never trusts tampered material).
//! - Export format-extension conflict (`format = "step"`, `path = "mislabeled.stl"`, and `--ap242` -> `.stl`):
//!   fails closed BEFORE touching disk (`0` bytes written, pre-existing sentinel 100% byte-identical, `exit 1`).
//! - Honest STL & IGES DN110 roundtrip: STL -> `imported_faceted_mesh`, `is_faceted_mesh = true`,
//!   `has_native_feature_history = false`, `0` hallucinated chamfers (`faceted_mesh_not_analytic_b_rep`),
//!   `unassigned_unknown`; IGES -> `imported_neutral_b_rep`, `has_native_feature_history = false`,
//!   `unassigned_unknown`, honest geometry & limitations.

use hainbuch_agent::{AgentSession, McpServer};
use hainbuch_core::{BasePlane, FeatureKind, MaterialKind, PartDocument, PlaneRef};
use hainbuch_sketch::Sketch2D;
use serde_json::{json, Value};
use std::path::{Path, PathBuf};
use std::process::{Command, Output};
use std::sync::atomic::{AtomicU64, Ordering};

static LAB_COUNTER: AtomicU64 = AtomicU64::new(1);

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
            "hainbuch_c19b4_cli_lab_{label}_{}_{}",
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

    fn write_sentinel_dir(&self, rel_dir: &str) -> (PathBuf, PathBuf) {
        let d = self.dir.join(rel_dir);
        std::fs::create_dir_all(&d).expect("create sentinel dir");
        let sentinel = d.join("sentinel.txt");
        std::fs::write(&sentinel, b"DO_NOT_TOUCH_19B4").expect("write sentinel");
        (d, sentinel)
    }
}

impl Drop for TempWorkspace {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

fn run_cli(args: &[&str], ws: &Path) -> Output {
    let mut cmd = Command::new(cli_bin());
    cmd.arg("--workspace-root")
        .arg(ws)
        .args(args)
        .current_dir(ws)
        .env_remove("HAINBUCH_WORKSPACE_ROOT")
        .env_remove("HAINBUCH_OPENFOAM_BIN");
    cmd.output().expect("spawn hainbuch-cli")
}

fn run_cli_with_openfoam_bin(args: &[&str], ws: &Path, solver_bin: &Path) -> Output {
    let mut cmd = Command::new(cli_bin());
    cmd.arg("--workspace-root")
        .arg(ws)
        .args(args)
        .current_dir(ws)
        .env_remove("HAINBUCH_WORKSPACE_ROOT")
        .env("HAINBUCH_OPENFOAM_BIN", solver_bin);
    cmd.output().expect("spawn hainbuch-cli with spy solver")
}

fn parse_stdout_json(out: &Output) -> Value {
    let stdout = String::from_utf8_lossy(&out.stdout);
    serde_json::from_str(&stdout).unwrap_or_else(|e| {
        panic!(
            "CLI stdout was not valid JSON ({e}):\nstatus={:?}\nstdout={stdout}\nstderr={}",
            out.status,
            String::from_utf8_lossy(&out.stderr)
        )
    })
}

fn dir_entry_names(dir: &Path) -> Vec<String> {
    let mut names: Vec<String> = std::fs::read_dir(dir)
        .expect("read_dir")
        .filter_map(|e| e.ok())
        .map(|e| e.file_name().to_string_lossy().to_string())
        .collect();
    names.sort();
    names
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

/// Builds a hermetic directory of mock OpenFOAM tools (`blockMesh`, `surfaceFeatureExtract`,
/// `snappyHexMesh`, `checkMesh`, `simpleFoam`) where EVERY invocation appends to `marker_file`.
fn create_spy_solver_suite(root: &Path, emit_continuity: bool) -> (PathBuf, PathBuf) {
    let bin_dir = root.join("spy_bin");
    std::fs::create_dir_all(&bin_dir).expect("create spy_bin");
    let marker = root.join("spy_invocations.log");
    let marker_str = marker.to_string_lossy().replace('\'', "'\\''");

    for tool in [
        "blockMesh",
        "surfaceFeatureExtract",
        "snappyHexMesh",
        "checkMesh",
    ] {
        write_executable_script(
            &bin_dir.join(tool),
            &format!(
                "#!/usr/bin/env bash\necho \"{tool}\" >> '{marker_str}'\necho \"End\"\nexit 0\n"
            ),
        );
    }

    let continuity_line = if emit_continuity {
        "echo \"time step continuity errors : sum local = 1.2e-07, global = -2.0e-09, cumulative = 3.4e-05\""
    } else {
        "# continuity intentionally omitted"
    };

    let solver_path = bin_dir.join("simpleFoam");
    write_executable_script(
        &solver_path,
        &format!(
            "#!/usr/bin/env bash\n\
             echo \"simpleFoam\" >> '{marker_str}'\n\
             echo \"Time = 42\"\n\
             echo \"smoothSolver:  Solving for Ux, Initial residual = 2.0e-05, Final residual = 1.0e-06, No Iterations 2\"\n\
             echo \"smoothSolver:  Solving for Uy, Initial residual = 3.0e-05, Final residual = 1.0e-06, No Iterations 2\"\n\
             echo \"smoothSolver:  Solving for Uz, Initial residual = 1.5e-05, Final residual = 1.0e-06, No Iterations 2\"\n\
             echo \"GAMG:  Solving for p, Initial residual = 5.0e-05, Final residual = 2.0e-06, No Iterations 4\"\n\
             echo \"smoothSolver:  Solving for k, Initial residual = 4.0e-05, Final residual = 2.0e-06, No Iterations 2\"\n\
             echo \"smoothSolver:  Solving for omega, Initial residual = 6.0e-05, Final residual = 3.0e-06, No Iterations 2\"\n\
             {continuity_line}\n\
             echo \"SIMPLE solution converged in 42 iterations\"\n\
             echo \"End\"\n\
             exit 0\n"
        ),
    );

    (solver_path, marker)
}

fn make_solid_box_50x40x20() -> PartDocument {
    let mut doc = PartDocument::empty("SolidBox_50x40x20");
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
    doc
}

fn make_box_50x40x20_with_d5_through_bore() -> PartDocument {
    let mut doc = make_solid_box_50x40x20();
    doc.name = "Box_50x40x20_ThroughBore_D5".to_string();
    let mut sk = Sketch2D::new();
    sk.add_circle(0.0, 0.0, 2.5, false);
    let sk_id = doc.push_feature(
        "BoreSketch",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "ThroughBore_D5",
        FeatureKind::ExtrudeCut {
            sketch_id: sk_id,
            depth_mm: 20.0,
            through_all: true,
            symmetric: false,
            reverse: false,
        },
    );
    doc
}

fn make_alu_dn110_doc() -> PartDocument {
    let mut doc = PartDocument::load_from_file(&dn110_example_path())
        .expect("load examples/spannflansch_dn110.hcad");
    doc.assign_material_explicit(MaterialKind::Aluminum6061);
    doc
}

/// Injects standard third-party ISO 10303-214 semantic material entities (ZERO Hainbuch comments,
/// ZERO Hainbuch sidecar) directly into a raw OCCT STEP file in SI `kg/m³`.
fn synthesize_third_party_iso_material_step(
    raw_step: &str,
    material_name: &str,
    density_kg_m3: f64,
) -> String {
    let mut max_id = 0u64;
    let mut pd_id = None;
    let mut pds_id = None;
    let mut ctx_id = None;
    let data_pos = raw_step.find("DATA;").expect("DATA; section");
    let endsec_rel = raw_step[data_pos..]
        .find("ENDSEC;")
        .expect("ENDSEC; in DATA");
    let data_body = &raw_step[data_pos + 5..data_pos + endsec_rel];
    for stmt in data_body.split(';') {
        let t = stmt.trim();
        if let Some(rest) = t.strip_prefix('#') {
            if let Some(eq) = rest.find('=') {
                if let Ok(id) = rest[..eq].trim().parse::<u64>() {
                    max_id = max_id.max(id);
                    let rhs = rest[eq + 1..].trim();
                    if pd_id.is_none() && rhs.starts_with("PRODUCT_DEFINITION(") {
                        pd_id = Some(id);
                    }
                    if pds_id.is_none() && rhs.starts_with("PRODUCT_DEFINITION_SHAPE(") {
                        pds_id = Some(id);
                    }
                    if ctx_id.is_none()
                        && rhs.contains("GEOMETRIC_REPRESENTATION_CONTEXT")
                        && rhs.contains("GLOBAL_UNIT_ASSIGNED_CONTEXT")
                    {
                        ctx_id = Some(id);
                    }
                }
            }
        }
    }
    let pd = pd_id.expect("PRODUCT_DEFINITION");
    let pds = pds_id.expect("PRODUCT_DEFINITION_SHAPE");
    let ctx = ctx_id.expect("GEOMETRIC_REPRESENTATION_CONTEXT");

    let u1 = max_id + 1;
    let u2 = max_id + 2;
    let e1 = max_id + 3;
    let e2 = max_id + 4;
    let du = max_id + 5;
    let mri = max_id + 6;
    let rep = max_id + 7;
    let prop = max_id + 8;
    let pdr = max_id + 9;
    let des = max_id + 10;

    let block = format!(
        "#{u1} = ( MASS_UNIT() NAMED_UNIT(*) SI_UNIT(.KILO.,.GRAM.) );\n\
         #{u2} = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT($,.METRE.) );\n\
         #{e1} = DERIVED_UNIT_ELEMENT(#{u1},1.0);\n\
         #{e2} = DERIVED_UNIT_ELEMENT(#{u2},-3.0);\n\
         #{du} = DERIVED_UNIT((#{e1},#{e2}));\n\
         #{mri} = MEASURE_REPRESENTATION_ITEM('density',MASS_DENSITY_MEASURE({density_kg_m3:.6}),#{du});\n\
         #{rep} = REPRESENTATION('density',(#{mri}),#{ctx});\n\
         #{prop} = PROPERTY_DEFINITION('material property','',#{pds});\n\
         #{pdr} = PROPERTY_DEFINITION_REPRESENTATION(#{prop},#{rep});\n\
         #{des} = MATERIAL_DESIGNATION('{material_name}',(#{pd}));\n"
    );

    let insert_at = data_pos + endsec_rel;
    let mut out = String::with_capacity(raw_step.len() + block.len() + 8);
    out.push_str(&raw_step[..insert_at]);
    out.push_str(&block);
    out.push_str(&raw_step[insert_at..]);
    out
}

fn mcp_call(srv: &mut McpServer, id: u64, name: &str, arguments: Value) -> (bool, Value) {
    let resp = srv
        .handle_message(&json!({
            "jsonrpc": "2.0",
            "id": id,
            "method": "tools/call",
            "params": {
                "name": name,
                "arguments": arguments
            }
        }))
        .expect("MCP JSON-RPC reply");
    let is_err = resp["result"]["isError"].as_bool().unwrap_or(true);
    let txt = resp["result"]["content"][0]["text"]
        .as_str()
        .unwrap_or("{}");
    let parsed: Value = serde_json::from_str(txt).expect("MCP content JSON");
    (is_err, parsed)
}

// ============================================================================
// PACKAGE A — OpenFOAM CFD CLI / Batch / MCP Fail-Closed Integrity
// ============================================================================

#[test]
fn task1a_solid_box_and_zero_channels_fail_closed_cli_batch_mcp_and_spy() {
    let ws = TempWorkspace::new("cfd_solid_box");
    let spy_root = TempWorkspace::new("cfd_solid_spy");
    let (spy_solver, spy_marker) = create_spy_solver_suite(spy_root.path(), true);

    let box_doc = make_solid_box_50x40x20();
    box_doc
        .save_to_file(&ws.path().join("solid_box.hcad"))
        .expect("save solid_box.hcad");

    // 1. CLI `openfoam` + `cfd` alias on solid box Emulsion 40 bar -> NO phantom 6×Ø5, Score 0, exit != 0
    for subcmd in ["openfoam", "cfd"] {
        let out = run_cli(
            &[
                subcmd,
                "solid_box.hcad",
                "--fluid",
                "emulsion",
                "--pressure",
                "40",
                "--json",
            ],
            ws.path(),
        );
        assert!(
            !out.status.success(),
            "{subcmd} on solid box MUST exit non-zero"
        );
        let j = parse_stdout_json(&out);
        assert_eq!(j["ok"], false);
        assert_eq!(j["overall_verdict"], "NOT_VERIFIED");
        assert_eq!(j["flushing_verdict"], "NOT_VERIFIED");
        assert_eq!(j["chip_evacuation_score"], 0.0);
        assert_eq!(j["jet_velocity_m_s"], 0.0);
        assert_eq!(j["total_flow_l_min"], 0.0);
        assert_eq!(j["estimation"]["confirmed_passage_count"], 0);
        assert_eq!(j["estimation"]["is_3d_cfd_proof"], false);
        assert_eq!(j["estimation"]["grants_production_approval"], false);
        assert_eq!(j["model_validity"]["status"], "INCOMPRESSIBLE_VALID");
        assert_eq!(j["case_suitability"]["case_export_allowed"], false);
        assert_eq!(j["case_suitability"]["solver_launch_allowed"], false);
        assert_eq!(j["solver_outcome"], "NOT_RUN");
        assert_eq!(
            j["discovered_candidates"].as_array().map(|a| a.len()),
            Some(0)
        );
        assert_eq!(j["confirmed_passages"].as_array().map(|a| a.len()), Some(0));
    }

    // 2. Explicit --bore-count 0 MUST ALSO score 0 (never Score 20 OK) and exit non-zero
    let out_zero = run_cli(
        &[
            "openfoam",
            "solid_box.hcad",
            "--fluid",
            "emulsion",
            "--pressure",
            "40",
            "--bore-count",
            "0",
            "--json",
        ],
        ws.path(),
    );
    assert!(!out_zero.status.success());
    let jz = parse_stdout_json(&out_zero);
    assert_eq!(jz["ok"], false);
    assert_eq!(jz["chip_evacuation_score"], 0.0);
    assert_eq!(jz["overall_verdict"], "NOT_VERIFIED");
    assert_eq!(jz["case_suitability"]["case_export_allowed"], false);

    // 3. export_case & run_solver via CLI WITH spy solver -> 0 files created, sentinel untouched, 0 spy invocations
    let (sentinel_dir, sentinel_file) = ws.write_sentinel_dir("existing_solid_case");
    let non_existent = ws.path().join("must_not_create_solid");

    let out_exp = run_cli(
        &[
            "openfoam",
            "solid_box.hcad",
            "--fluid",
            "emulsion",
            "--pressure",
            "40",
            "--export-dir",
            "must_not_create_solid",
            "--json",
        ],
        ws.path(),
    );
    assert!(!out_exp.status.success());
    let j_exp = parse_stdout_json(&out_exp);
    assert_eq!(j_exp["ok"], false);
    assert_eq!(j_exp["details"]["solver_outcome"], "BLOCKED_BEFORE_EXPORT");
    assert_eq!(j_exp["details"]["files_written_count"], 0);
    assert!(!non_existent.exists());

    let out_run = run_cli_with_openfoam_bin(
        &[
            "openfoam",
            "solid_box.hcad",
            "--fluid",
            "emulsion",
            "--pressure",
            "40",
            "--export-dir",
            "existing_solid_case",
            "--run-solver",
            "--json",
        ],
        ws.path(),
        &spy_solver,
    );
    assert!(!out_run.status.success());
    let j_run = parse_stdout_json(&out_run);
    assert_eq!(j_run["ok"], false);
    assert_eq!(j_run["details"]["solver_outcome"], "BLOCKED_BEFORE_EXPORT");
    assert_eq!(j_run["details"]["files_written_count"], 0);
    assert_eq!(dir_entry_names(&sentinel_dir), vec!["sentinel.txt"]);
    assert_eq!(std::fs::read(&sentinel_file).unwrap(), b"DO_NOT_TOUCH_19B4");
    assert!(
        !spy_marker.exists(),
        "spy solver MUST have 0 invocations on solid box"
    );

    // 4. Batch fail-closed on solid box
    ws.write_json(
        "batch_solid.json",
        &json!([
            { "tool": "cad_open", "args": { "path": "solid_box.hcad" } },
            { "tool": "cad_openfoam_cfd", "args": { "mode": "run_solver", "fluid": "emulsion", "supply_pressure_bar": 40.0, "output_dir": "existing_solid_case" } }
        ]),
    );
    let out_batch =
        run_cli_with_openfoam_bin(&["batch", "batch_solid.json"], ws.path(), &spy_solver);
    assert!(!out_batch.status.success());
    let jb = parse_stdout_json(&out_batch);
    assert_eq!(jb["ok"], false);
    assert_eq!(dir_entry_names(&sentinel_dir), vec!["sentinel.txt"]);
    assert!(!spy_marker.exists());

    // 5. In-process AgentSession with explicit solver_bin_override -> 0 spy invocations
    let mut sess = AgentSession::new_empty("SolidSession")
        .with_workspace_root(Some(ws.path().to_path_buf()))
        .with_openfoam_solver_bin_override(Some(spy_solver));
    let r_open = sess.call_tool("cad_open", &json!({ "path": "solid_box.hcad" }));
    assert!(!r_open.is_error);
    let r_cfd = sess.call_tool(
        "cad_openfoam_cfd",
        &json!({
            "mode": "run_solver",
            "fluid": "emulsion",
            "supply_pressure_bar": 40.0,
            "output_dir": "existing_solid_case"
        }),
    );
    assert!(r_cfd.is_error);
    assert_eq!(
        r_cfd.payload["details"]["solver_outcome"],
        "BLOCKED_BEFORE_EXPORT"
    );
    assert_eq!(r_cfd.payload["details"]["files_written_count"], 0);
    assert_eq!(dir_entry_names(&sentinel_dir), vec!["sentinel.txt"]);
    assert!(!spy_marker.exists());
}

#[test]
fn task1b_dn110_bolt_holes_excluded_and_fail_closed_cli_batch_and_spy() {
    let ws = TempWorkspace::new("cfd_dn110_bolts");
    let spy_root = TempWorkspace::new("cfd_dn110_spy");
    let (spy_solver, spy_marker) = create_spy_solver_suite(spy_root.path(), true);

    std::fs::copy(dn110_example_path(), ws.path().join("dn110.hcad")).expect("copy DN110");
    let (sentinel_dir, sentinel_file) = ws.write_sentinel_dir("dn110_existing");

    // 1. CLI analyze on DN110 -> all 6×Ø10.5 bolt holes excluded as BoltOrFastenerHoleExcluded, 0 confirmed
    let out_an = run_cli(
        &[
            "openfoam",
            "dn110.hcad",
            "--fluid",
            "emulsion",
            "--pressure",
            "40",
            "--json",
        ],
        ws.path(),
    );
    assert!(
        !out_an.status.success(),
        "DN110 without KSS must exit non-zero"
    );
    let ja = parse_stdout_json(&out_an);
    assert_eq!(ja["ok"], false);
    assert_eq!(ja["overall_verdict"], "NOT_VERIFIED");
    assert_eq!(ja["chip_evacuation_score"], 0.0);
    assert_eq!(ja["jet_velocity_m_s"], 0.0);
    assert_eq!(ja["case_suitability"]["case_export_allowed"], false);
    assert_eq!(
        ja["confirmed_passages"].as_array().map(|a| a.len()),
        Some(0)
    );
    let cands = ja["discovered_candidates"]
        .as_array()
        .expect("discovered_candidates array");
    assert_eq!(cands.len(), 6, "DN110 should expose 6 bolt-hole candidates");
    assert!(cands
        .iter()
        .all(|c| c["role"] == "BOLT_OR_FASTENER_HOLE_EXCLUDED"));

    // 2. CLI run_solver with spy -> BlockedBeforeExport, 0 files, sentinel untouched, 0 spy invocations
    let out_run = run_cli_with_openfoam_bin(
        &[
            "openfoam",
            "dn110.hcad",
            "--fluid",
            "emulsion",
            "--pressure",
            "40",
            "--export-dir",
            "dn110_existing",
            "--run-solver",
            "--json",
        ],
        ws.path(),
        &spy_solver,
    );
    assert!(!out_run.status.success());
    let jr = parse_stdout_json(&out_run);
    assert_eq!(jr["details"]["solver_outcome"], "BLOCKED_BEFORE_EXPORT");
    assert_eq!(jr["details"]["files_written_count"], 0);
    assert_eq!(dir_entry_names(&sentinel_dir), vec!["sentinel.txt"]);
    assert_eq!(std::fs::read(&sentinel_file).unwrap(), b"DO_NOT_TOUCH_19B4");
    assert!(
        !spy_marker.exists(),
        "spy solver MUST have 0 invocations on DN110"
    );
}

#[test]
fn task1c_air_40_bar_compressible_regime_fails_closed_before_export_and_launch() {
    let ws = TempWorkspace::new("cfd_air_40bar");
    let spy_root = TempWorkspace::new("cfd_air_spy");
    let (spy_solver, spy_marker) = create_spy_solver_suite(spy_root.path(), true);

    let box_bore = make_box_50x40x20_with_d5_through_bore();
    box_bore
        .save_to_file(&ws.path().join("box_bore.hcad"))
        .expect("save box_bore.hcad");

    // Discover the real Ø5 through-bore face ID
    let disc_out = run_cli(&["openfoam", "box_bore.hcad", "--json"], ws.path());
    assert!(!disc_out.status.success());
    let j_disc = parse_stdout_json(&disc_out);
    let bore_fid = j_disc["discovered_candidates"][0]["face_id"]
        .as_u64()
        .expect("discovered Ø5 bore face_id");
    let bore_fid_str = bore_fid.to_string();

    let (sentinel_dir, sentinel_file) = ws.write_sentinel_dir("air_sentinel_dir");
    let never_dir = ws.path().join("air_never_created");

    // 1. Air 40 bar analyze WITH confirmed bore -> IncompressibleModelInvalidCompressibleRegime (Ma ~ 6.1)
    let out_an = run_cli(
        &[
            "openfoam",
            "box_bore.hcad",
            "--fluid",
            "air",
            "--pressure",
            "40",
            "--confirm-passage-face",
            &bore_fid_str,
            "--json",
        ],
        ws.path(),
    );
    assert!(!out_an.status.success(), "Air 40 bar MUST exit non-zero");
    let ja = parse_stdout_json(&out_an);
    assert_eq!(ja["ok"], false);
    assert_eq!(ja["overall_verdict"], "FAIL");
    assert_eq!(ja["flushing_verdict"], "FAIL");
    assert_eq!(ja["chip_evacuation_score"], 0.0);
    assert_eq!(
        ja["model_validity"]["status"],
        "INCOMPRESSIBLE_MODEL_INVALID_COMPRESSIBLE_REGIME"
    );
    assert_eq!(ja["model_validity"]["incompressible_model_valid"], false);
    let ma = ja["model_validity"]["mach_number"].as_f64().unwrap_or(0.0);
    assert!(
        ma > 5.0,
        "Air 40 bar Mach number must be ~6.1 >> 0.30, got {ma:.3}"
    );
    assert_eq!(ja["case_suitability"]["case_export_allowed"], false);

    // 2. Air 40 bar export_case -> BlockedBeforeExport, 0 files created!
    let out_exp = run_cli(
        &[
            "openfoam",
            "box_bore.hcad",
            "--fluid",
            "air",
            "--pressure",
            "40",
            "--confirm-passage-face",
            &bore_fid_str,
            "--export-dir",
            "air_never_created",
            "--json",
        ],
        ws.path(),
    );
    assert!(!out_exp.status.success());
    let je = parse_stdout_json(&out_exp);
    assert_eq!(je["details"]["solver_outcome"], "BLOCKED_BEFORE_EXPORT");
    assert_eq!(je["details"]["files_written_count"], 0);
    assert!(
        !never_dir.exists(),
        "Air 40 bar export MUST NOT create target dir"
    );

    // 3. Air 40 bar run_solver WITHOUT installed solver -> STILL BlockedBeforeExport (NOT SolverNotInstalled!) & 0 files
    let out_run_nosolver = run_cli(
        &[
            "openfoam",
            "box_bore.hcad",
            "--fluid",
            "air",
            "--pressure",
            "40",
            "--confirm-passage-face",
            &bore_fid_str,
            "--export-dir",
            "air_sentinel_dir",
            "--run-solver",
            "--json",
        ],
        ws.path(),
    );
    assert!(!out_run_nosolver.status.success());
    let jrn = parse_stdout_json(&out_run_nosolver);
    assert_eq!(jrn["details"]["solver_outcome"], "BLOCKED_BEFORE_EXPORT");
    assert_eq!(jrn["details"]["files_written_count"], 0);
    assert_eq!(dir_entry_names(&sentinel_dir), vec!["sentinel.txt"]);
    assert_eq!(std::fs::read(&sentinel_file).unwrap(), b"DO_NOT_TOUCH_19B4");

    // 4. Air 40 bar run_solver WITH hermetic spy solver -> BlockedBeforeExport, 0 files, 0 spy invocations!
    let out_run_spy = run_cli_with_openfoam_bin(
        &[
            "openfoam",
            "box_bore.hcad",
            "--fluid",
            "air",
            "--pressure",
            "40",
            "--confirm-passage-face",
            &bore_fid_str,
            "--export-dir",
            "air_sentinel_dir",
            "--run-solver",
            "--json",
        ],
        ws.path(),
        &spy_solver,
    );
    assert!(!out_run_spy.status.success());
    let jrs = parse_stdout_json(&out_run_spy);
    assert_eq!(jrs["details"]["solver_outcome"], "BLOCKED_BEFORE_EXPORT");
    assert_eq!(jrs["details"]["files_written_count"], 0);
    assert_eq!(dir_entry_names(&sentinel_dir), vec!["sentinel.txt"]);
    assert!(
        !spy_marker.exists(),
        "spy solver MUST have 0 invocations on Air 40 bar"
    );
}

#[test]
fn task1d_stale_geometry_sha_and_mutation_fail_closed_before_export_and_launch() {
    let ws = TempWorkspace::new("cfd_stale_geom");
    let spy_root = TempWorkspace::new("cfd_stale_spy");
    let (spy_solver, spy_marker) = create_spy_solver_suite(spy_root.path(), true);

    let box_bore = make_box_50x40x20_with_d5_through_bore();
    box_bore
        .save_to_file(&ws.path().join("box_bore.hcad"))
        .expect("save box_bore.hcad");

    // Capture live B-Rep SHA-256 and face ID on initial geometry
    let mut sess = AgentSession::new_empty("StaleTest")
        .with_workspace_root(Some(ws.path().to_path_buf()))
        .with_openfoam_solver_bin_override(Some(spy_solver.clone()));
    assert!(
        !sess
            .call_tool("cad_open", &json!({ "path": "box_bore.hcad" }))
            .is_error
    );
    let init_an = sess.call_tool("cad_openfoam_cfd", &json!({ "mode": "analyze" }));
    let bore_fid = init_an.payload["discovered_candidates"][0]["face_id"]
        .as_u64()
        .expect("initial bore face_id") as u32;
    let initial_sha = init_an.payload["case_suitability"]["live_geometry_brep_sha256"]
        .as_str()
        .expect("initial live_geometry_brep_sha256")
        .to_string();

    let (sentinel_dir, sentinel_file) = ws.write_sentinel_dir("stale_sentinel");

    // 1. CLI explicit mismatched --expected-brep-sha256 -> BlockedBeforeExport, 0 files, 0 spy invocations
    let out_bad_sha = run_cli_with_openfoam_bin(
        &[
            "openfoam",
            "box_bore.hcad",
            "--fluid",
            "emulsion",
            "--pressure",
            "2",
            "--confirm-passage-face",
            &bore_fid.to_string(),
            "--expected-brep-sha256",
            "0000000000000000000000000000000000000000000000000000000000000000",
            "--export-dir",
            "stale_sentinel",
            "--run-solver",
            "--json",
        ],
        ws.path(),
        &spy_solver,
    );
    assert!(!out_bad_sha.status.success());
    let j_bad = parse_stdout_json(&out_bad_sha);
    assert_eq!(j_bad["details"]["overall_verdict"], "FAIL");
    assert_eq!(
        j_bad["details"]["case_suitability"]["passage_provenance"],
        "STALE_GEOMETRY_BINDING"
    );
    assert_eq!(j_bad["details"]["solver_outcome"], "BLOCKED_BEFORE_EXPORT");
    assert_eq!(j_bad["details"]["files_written_count"], 0);
    assert_eq!(dir_entry_names(&sentinel_dir), vec!["sentinel.txt"]);
    assert_eq!(std::fs::read(&sentinel_file).unwrap(), b"DO_NOT_TOUCH_19B4");
    assert!(!spy_marker.exists());

    // 2. Mutate geometry in session (change box depth 20 -> 30 mm), then try run_solver with old SHA
    let r_edit = sess.call_tool(
        "cad_edit_feature",
        &json!({
            "feature_id": 2,
            "action": "set_fields",
            "fields": { "depth_mm": 30.0 }
        }),
    );
    assert!(
        !r_edit.is_error,
        "geometry mutation failed: {}",
        r_edit.payload
    );
    let r_stale = sess.call_tool(
        "cad_openfoam_cfd",
        &json!({
            "mode": "run_solver",
            "fluid": "emulsion",
            "supply_pressure_bar": 2.0,
            "confirmed_passage_face_ids": [bore_fid],
            "expected_geometry_brep_sha256": initial_sha,
            "output_dir": "stale_sentinel"
        }),
    );
    assert!(
        r_stale.is_error,
        "mutated geometry with stale SHA must fail closed"
    );
    assert_eq!(r_stale.payload["details"]["overall_verdict"], "FAIL");
    assert_eq!(
        r_stale.payload["details"]["case_suitability"]["passage_provenance"],
        "STALE_GEOMETRY_BINDING"
    );
    assert_eq!(
        r_stale.payload["details"]["solver_outcome"],
        "BLOCKED_BEFORE_EXPORT"
    );
    assert_eq!(r_stale.payload["details"]["files_written_count"], 0);
    assert_eq!(dir_entry_names(&sentinel_dir), vec!["sentinel.txt"]);
    assert!(
        !spy_marker.exists(),
        "spy solver MUST have 0 invocations on stale geometry"
    );
}

#[test]
fn task1e_positive_control_confirmed_bore_emulsion_2bar_export_human_and_spy_solve() {
    let ws = TempWorkspace::new("cfd_pos_ctrl");
    let spy_ok_root = TempWorkspace::new("cfd_pos_spy_ok");
    let (spy_ok_solver, spy_ok_marker) = create_spy_solver_suite(spy_ok_root.path(), true);
    let spy_nocont_root = TempWorkspace::new("cfd_pos_spy_nocont");
    let (spy_nocont_solver, _spy_nocont_marker) =
        create_spy_solver_suite(spy_nocont_root.path(), false);

    let box_bore = make_box_50x40x20_with_d5_through_bore();
    box_bore
        .save_to_file(&ws.path().join("box_bore.hcad"))
        .expect("save box_bore.hcad");

    // 1. Discover unconfirmed through-bore -> CANDIDATE_THROUGH_HOLE_UNCONFIRMED, blocked
    let out_disc = run_cli(
        &[
            "openfoam",
            "box_bore.hcad",
            "--fluid",
            "emulsion",
            "--pressure",
            "2",
            "--json",
        ],
        ws.path(),
    );
    assert!(!out_disc.status.success());
    let jd = parse_stdout_json(&out_disc);
    assert_eq!(
        jd["discovered_candidates"][0]["role"],
        "CANDIDATE_THROUGH_HOLE_UNCONFIRMED"
    );
    let bore_fid = jd["discovered_candidates"][0]["face_id"]
        .as_u64()
        .expect("bore face_id");
    let bore_fid_str = bore_fid.to_string();

    // 2. Default CLI analyze WITH --confirm-passage-face (no --screening-only) ->
    //    honest 1D screening (~15.92 m/s, ~18.75 L/min), NOT_VERIFIED, verified_cfd_score=null,
    //    ok=false, exit 1 (MUST NOT exit 0 without explicit --screening-only or converged 3D solve!)
    let out_an = run_cli(
        &[
            "openfoam",
            "box_bore.hcad",
            "--fluid",
            "emulsion",
            "--pressure",
            "2",
            "--confirm-passage-face",
            &bore_fid_str,
            "--json",
        ],
        ws.path(),
    );
    assert!(
        !out_an.status.success(),
        "default openfoam analyze with NOT_VERIFIED MUST fail closed (exit 1): {}",
        String::from_utf8_lossy(&out_an.stdout)
    );
    let ja = parse_stdout_json(&out_an);
    assert_eq!(ja["ok"], false);
    assert_eq!(ja["transport_ok"], true);
    assert_eq!(ja["verified"], false);
    assert_eq!(ja["overall_verdict"], "NOT_VERIFIED");
    assert!(ja["verified_cfd_score"].is_null(), "{ja}");
    assert!(
        ja["screening_index_0_100"].as_f64().unwrap_or(0.0) > 0.0,
        "{ja}"
    );
    assert_eq!(ja["estimation"]["is_3d_cfd_proof"], false);
    assert_eq!(ja["estimation"]["grants_production_approval"], false);
    assert_eq!(ja["model_validity"]["status"], "INCOMPRESSIBLE_VALID");
    assert_eq!(ja["case_suitability"]["case_export_allowed"], true);
    assert_eq!(ja["case_suitability"]["geometry_binding_verified"], true);
    assert_eq!(ja["solver_outcome"], "NOT_RUN");
    let v_jet = ja["jet_velocity_m_s"].as_f64().unwrap_or(0.0);
    let q_lmin = ja["total_flow_l_min"].as_f64().unwrap_or(0.0);
    assert!(
        (v_jet - 15.92).abs() < 0.25,
        "expected ~15.92 m/s, got {v_jet:.3}"
    );
    assert!(
        (q_lmin - 18.75).abs() < 0.30,
        "expected ~18.75 L/min, got {q_lmin:.3}"
    );

    // 2b. Explicit --screening-only opt-in -> exit 0 while STILL reporting NOT_VERIFIED & verified_cfd_score=null!
    let out_an_scr = run_cli(
        &[
            "openfoam",
            "box_bore.hcad",
            "--fluid",
            "emulsion",
            "--pressure",
            "2",
            "--confirm-passage-face",
            &bore_fid_str,
            "--screening-only",
            "--json",
        ],
        ws.path(),
    );
    assert!(
        out_an_scr.status.success(),
        "explicit --screening-only analyze must exit 0: {}",
        String::from_utf8_lossy(&out_an_scr.stdout)
    );
    let jas = parse_stdout_json(&out_an_scr);
    assert_eq!(jas["ok"], true);
    assert_eq!(jas["verified"], false);
    assert_eq!(jas["screening_only"], true);
    assert_eq!(jas["overall_verdict"], "NOT_VERIFIED");
    assert!(jas["verified_cfd_score"].is_null(), "{jas}");

    // 3. Human CLI output cleanly renders all 4 layers, NEVER prints GEHT (PASS) or Score=100/100
    let out_human = run_cli(
        &[
            "openfoam",
            "box_bore.hcad",
            "--fluid",
            "emulsion",
            "--pressure",
            "2",
            "--confirm-passage-face",
            &bore_fid_str,
        ],
        ws.path(),
    );
    assert!(
        !out_human.status.success(),
        "default human openfoam without --screening-only must exit 1"
    );
    let human_txt = String::from_utf8_lossy(&out_human.stdout);
    assert!(
        human_txt.starts_with("NICHT VERIFIZIERT"),
        "expected NICHT VERIFIZIERT prefix:\n{human_txt}"
    );
    assert!(
        !human_txt.contains("GEHT (PASS)") && !human_txt.contains("Score=100/100"),
        "NOT_VERIFIED openfoam MUST NOT print GEHT (PASS) or Score=100/100:\n{human_txt}"
    );
    for needle in [
        "overall=NOT_VERIFIED",
        "Layer 1 (1D)",
        "Layer 2 (Model)",
        "INCOMPRESSIBLE_VALID",
        "Layer 3 (Case)",
        "3D-CFD-Score   : N/A",
        "1D-Screening-Index:",
        "Layer 4 (Solve)",
    ] {
        assert!(
            human_txt.contains(needle),
            "human CLI output missing '{needle}':\n{human_txt}"
        );
    }

    let out_human_scr = run_cli(
        &[
            "openfoam",
            "box_bore.hcad",
            "--fluid",
            "emulsion",
            "--pressure",
            "2",
            "--confirm-passage-face",
            &bore_fid_str,
            "--screening-only",
        ],
        ws.path(),
    );
    assert!(
        out_human_scr.status.success(),
        "human --screening-only must exit 0"
    );
    let human_scr_txt = String::from_utf8_lossy(&out_human_scr.stdout);
    assert!(
        human_scr_txt.starts_with("NICHT VERIFIZIERT"),
        "human --screening-only must STILL print NICHT VERIFIZIERT:\n{human_scr_txt}"
    );
    assert!(
        !human_scr_txt.contains("GEHT (PASS)") && !human_scr_txt.contains("Score=100/100"),
        "human --screening-only must NEVER print GEHT (PASS) or Score=100/100:\n{human_scr_txt}"
    );

    // 4. Offline export_case writes valid 0/U, Allrun, STL, manifest & marks offline draft (NOT 3D CFD proof!):
    //    default exits 1 (NOT_VERIFIED), explicit --screening-only exits 0 while staying NOT_VERIFIED!
    let out_exp = run_cli(
        &[
            "openfoam",
            "box_bore.hcad",
            "--fluid",
            "emulsion",
            "--pressure",
            "2",
            "--confirm-passage-face",
            &bore_fid_str,
            "--export-dir",
            "pos_case_draft",
            "--json",
        ],
        ws.path(),
    );
    assert!(
        !out_exp.status.success(),
        "default offline export_case without --screening-only must exit 1 (NOT_VERIFIED)"
    );
    let je = parse_stdout_json(&out_exp);
    assert_eq!(je["ok"], false);
    assert_eq!(je["overall_verdict"], "NOT_VERIFIED");
    assert!(je["verified_cfd_score"].is_null(), "{je}");
    assert_eq!(je["offline_case_draft_only"], true);
    assert_eq!(je["is_3d_cfd_proof"], false);
    assert_eq!(je["grants_production_approval"], false);
    assert_eq!(je["solver_outcome"], "NOT_RUN");
    assert!(ws.path().join("pos_case_draft/0/U").is_file());
    assert!(ws.path().join("pos_case_draft/Allrun").is_file());
    assert!(ws
        .path()
        .join("pos_case_draft/hainbuch_case_manifest.json")
        .is_file());

    let out_exp_scr = run_cli(
        &[
            "openfoam",
            "box_bore.hcad",
            "--fluid",
            "emulsion",
            "--pressure",
            "2",
            "--confirm-passage-face",
            &bore_fid_str,
            "--export-dir",
            "pos_case_draft_scr",
            "--screening-only",
            "--json",
        ],
        ws.path(),
    );
    assert!(
        out_exp_scr.status.success(),
        "offline export_case with --screening-only must exit 0"
    );
    let jes = parse_stdout_json(&out_exp_scr);
    assert_eq!(jes["ok"], true);
    assert_eq!(jes["verified"], false);
    assert_eq!(jes["overall_verdict"], "NOT_VERIFIED");
    assert!(jes["verified_cfd_score"].is_null(), "{jes}");
    assert!(ws.path().join("pos_case_draft_scr/Allrun").is_file());

    // 5. Hermetic spy solver run: converged with verified continuity -> PASS (exit 0), spy invoked!
    let out_spy_pass = run_cli_with_openfoam_bin(
        &[
            "openfoam",
            "box_bore.hcad",
            "--fluid",
            "emulsion",
            "--pressure",
            "2",
            "--confirm-passage-face",
            &bore_fid_str,
            "--export-dir",
            "pos_case_spy_pass",
            "--run-solver",
            "--json",
        ],
        ws.path(),
        &spy_ok_solver,
    );
    assert!(
        out_spy_pass.status.success(),
        "converged spy solve with verified continuity must exit 0: {}",
        String::from_utf8_lossy(&out_spy_pass.stdout)
    );
    let jsp = parse_stdout_json(&out_spy_pass);
    assert_eq!(jsp["ok"], true);
    assert_eq!(jsp["verified"], true);
    assert_eq!(jsp["overall_verdict"], "PASS");
    assert_eq!(jsp["solver_outcome"], "COMPLETED");
    assert_eq!(jsp["converged"], true);
    assert_eq!(jsp["continuity_ok"], true);
    assert!(
        jsp["verified_cfd_score"].as_f64().is_some(),
        "converged PASS solve must populate verified_cfd_score: {jsp}"
    );
    let spy_log = std::fs::read_to_string(&spy_ok_marker).expect("spy log written");
    assert!(spy_log.contains("simpleFoam"));

    // 6. Hermetic spy solver run WITHOUT continuity diagnostics -> NOT_VERIFIED (exit 1)!
    let out_spy_nocont = run_cli_with_openfoam_bin(
        &[
            "openfoam",
            "box_bore.hcad",
            "--fluid",
            "emulsion",
            "--pressure",
            "2",
            "--confirm-passage-face",
            &bore_fid_str,
            "--export-dir",
            "pos_case_spy_nocont",
            "--run-solver",
            "--json",
        ],
        ws.path(),
        &spy_nocont_solver,
    );
    assert!(
        !out_spy_nocont.status.success(),
        "spy solve missing continuity diagnostics MUST fail closed (exit != 0)"
    );
    let jsn = parse_stdout_json(&out_spy_nocont);
    assert_eq!(jsn["ok"], false);
    assert_eq!(jsn["details"]["overall_verdict"], "NOT_VERIFIED");
    assert_eq!(jsn["details"]["continuity_ok"], false);
    assert!(jsn["details"]["verified_cfd_score"].is_null(), "{jsn}");
}

// ============================================================================
// PACKAGE B — STEP Semantic Material Provenance, UnassignedUnknown, Format-Conflict & STL/IGES
// ============================================================================

#[test]
fn task2a_alu_dn110_native_and_own_step_ap242_roundtrip_cli_batch_mcp() {
    let ws = TempWorkspace::new("step_alu_rt");
    let alu_doc = make_alu_dn110_doc();
    alu_doc
        .save_to_file(&ws.path().join("dn110_alu.hcad"))
        .expect("save dn110_alu.hcad");

    // 1. Native Alu DN110 (~0.559 kg): min 1 kg -> FAIL (exit 1); max 1 kg -> PASS (exit 0)
    let nat_min = run_cli(
        &["verify", "dn110_alu.hcad", "--min-mass-kg", "1.0"],
        ws.path(),
    );
    assert!(!nat_min.status.success(), "native Alu min 1 kg must exit 1");
    let j_nat_min = parse_stdout_json(&nat_min);
    assert_eq!(j_nat_min["overall_verdict"], "FAIL");
    assert!((j_nat_min["verified_mass_kg"].as_f64().unwrap_or(0.0) - 0.559).abs() < 0.01);

    let nat_max = run_cli(
        &["verify", "dn110_alu.hcad", "--max-mass-kg", "1.0"],
        ws.path(),
    );
    assert!(nat_max.status.success(), "native Alu max 1 kg must exit 0");
    let j_nat_max = parse_stdout_json(&nat_max);
    assert_eq!(j_nat_max["overall_verdict"], "PASS");

    // 2. Own STEP AP214 export & roundtrip (no sidecar)
    let exp_step = run_cli(&["export", "dn110_alu.hcad", "dn110_alu.step"], ws.path());
    assert!(exp_step.status.success());
    let j_exp_step = parse_stdout_json(&exp_step);
    assert_eq!(j_exp_step["semantic_material_injected"], true);
    assert_eq!(j_exp_step["caxif_gvp_injected"], true);
    assert!(!ws.path().join("dn110_alu.pmi.json").exists());

    let ins_step = run_cli(&["inspect", "dn110_alu.step"], ws.path());
    assert!(ins_step.status.success());
    let j_ins_step = parse_stdout_json(&ins_step);
    assert_eq!(j_ins_step["material"], "Aluminum6061");
    assert_eq!(
        j_ins_step["material_status"],
        "imported_step_semantic_verified"
    );
    assert!((j_ins_step["verified_mass_kg"].as_f64().unwrap_or(0.0) - 0.559).abs() < 0.01);
    assert_eq!(
        j_ins_step["geometry_provenance"]["has_native_feature_history"],
        false
    );
    assert_eq!(j_ins_step["geometry_provenance"]["is_faceted_mesh"], false);

    let step_min = run_cli(
        &["verify", "dn110_alu.step", "--min-mass-kg", "1.0"],
        ws.path(),
    );
    assert!(!step_min.status.success());
    assert_eq!(parse_stdout_json(&step_min)["overall_verdict"], "FAIL");

    let step_max = run_cli(
        &["verify", "dn110_alu.step", "--max-mass-kg", "1.0"],
        ws.path(),
    );
    assert!(step_max.status.success());
    assert_eq!(parse_stdout_json(&step_max)["overall_verdict"], "PASS");

    // 3. Own STEP AP242 export & roundtrip WITH sidecar AND WITHOUT sidecar
    let exp_ap242 = run_cli(
        &[
            "export",
            "dn110_alu.hcad",
            "dn110_alu_ap242.step",
            "--ap242",
        ],
        ws.path(),
    );
    assert!(exp_ap242.status.success());
    assert!(ws.path().join("dn110_alu_ap242.pmi.json").is_file());

    // WITH sidecar (using --no-gdt on examples/spannflansch_dn110 AP242 drawing-only PMI, plus
    // full default verify_pmi_gdt=true on sample_hainbuch_flange Alu 6061 below!)
    let ap_min_with = run_cli(
        &["verify", "dn110_alu_ap242.step", "--min-mass-kg", "1.0"],
        ws.path(),
    );
    assert!(!ap_min_with.status.success());
    let j_ap_min_with = parse_stdout_json(&ap_min_with);
    assert_eq!(j_ap_min_with["overall_verdict"], "FAIL");
    assert!((j_ap_min_with["verified_mass_kg"].as_f64().unwrap_or(0.0) - 0.559).abs() < 0.01);

    let ap_max_with = run_cli(
        &[
            "verify",
            "dn110_alu_ap242.step",
            "--max-mass-kg",
            "1.0",
            "--no-gdt",
        ],
        ws.path(),
    );
    assert!(
        ap_max_with.status.success(),
        "AP242 with sidecar max 1 kg failed: {}",
        String::from_utf8_lossy(&ap_max_with.stdout)
    );
    let j_ap_max_with = parse_stdout_json(&ap_max_with);
    assert_eq!(j_ap_max_with["overall_verdict"], "PASS");
    assert_eq!(
        j_ap_max_with["material_status"],
        "imported_step_semantic_verified"
    );
    assert_eq!(
        j_ap_max_with["material_provenance"]["sidecar_verified"],
        true
    );

    // WITHOUT sidecar (delete .pmi.json) -> STILL verified via ISO 10303 entities!
    std::fs::remove_file(ws.path().join("dn110_alu_ap242.pmi.json")).expect("remove sidecar");
    let ap_min_no = run_cli(
        &["verify", "dn110_alu_ap242.step", "--min-mass-kg", "1.0"],
        ws.path(),
    );
    assert!(!ap_min_no.status.success());
    assert_eq!(parse_stdout_json(&ap_min_no)["overall_verdict"], "FAIL");

    let ap_max_no = run_cli(
        &[
            "verify",
            "dn110_alu_ap242.step",
            "--max-mass-kg",
            "1.0",
            "--no-gdt",
        ],
        ws.path(),
    );
    assert!(
        ap_max_no.status.success(),
        "AP242 without sidecar max 1 kg failed: {}",
        String::from_utf8_lossy(&ap_max_no.stdout)
    );
    let j_ap_max_no = parse_stdout_json(&ap_max_no);
    assert_eq!(j_ap_max_no["overall_verdict"], "PASS");
    assert_eq!(
        j_ap_max_no["material_status"],
        "imported_step_semantic_verified"
    );
    assert!((j_ap_max_no["verified_mass_kg"].as_f64().unwrap_or(0.0) - 0.559).abs() < 0.01);

    // 4. sample_hainbuch_flange (Alu 6061, default verify WITH verify_pmi_gdt=true):
    //    AP242 WITH sidecar and WITHOUT sidecar -> min 1 kg FAIL, max 1 kg PASS!
    let mut sample_alu = PartDocument::sample_hainbuch_flange();
    sample_alu.assign_material_explicit(MaterialKind::Aluminum6061);
    sample_alu
        .save_to_file(&ws.path().join("sample_alu.hcad"))
        .expect("save sample_alu.hcad");
    let exp_s_ap = run_cli(
        &[
            "export",
            "sample_alu.hcad",
            "sample_alu_ap242.step",
            "--ap242",
        ],
        ws.path(),
    );
    assert!(exp_s_ap.status.success());
    let s_max_with = run_cli(
        &["verify", "sample_alu_ap242.step", "--max-mass-kg", "1.0"],
        ws.path(),
    );
    assert!(
        s_max_with.status.success(),
        "sample_alu AP242 with sidecar (default GD&T) must PASS: {}",
        String::from_utf8_lossy(&s_max_with.stdout)
    );
    assert_eq!(parse_stdout_json(&s_max_with)["overall_verdict"], "PASS");
    std::fs::remove_file(ws.path().join("sample_alu_ap242.pmi.json"))
        .expect("remove sample sidecar");
    let s_max_no = run_cli(
        &["verify", "sample_alu_ap242.step", "--max-mass-kg", "1.0"],
        ws.path(),
    );
    assert!(
        s_max_no.status.success(),
        "sample_alu AP242 without sidecar (default GD&T) must PASS: {}",
        String::from_utf8_lossy(&s_max_no.stdout)
    );
    assert_eq!(parse_stdout_json(&s_max_no)["overall_verdict"], "PASS");
}

#[test]
fn task2b_third_party_step_plain_step_unassigned_and_tampered_sidecar_cli_batch_mcp() {
    let ws = TempWorkspace::new("step_unassigned_tamper");
    let alu_doc = make_alu_dn110_doc();
    let alu_build = alu_doc.rebuild(0.25);
    let alu_solid = alu_build.solid.as_ref().expect("Alu DN110 solid");

    // Write raw geometry-only OCCT STEP (ZERO material, ZERO Hainbuch comments, ZERO sidecar)
    let plain_step_path = ws.path().join("dn110_plain.step");
    alu_solid
        .export_step(&plain_step_path)
        .expect("export raw plain STEP");
    let raw_step_txt = std::fs::read_to_string(&plain_step_path).expect("read raw STEP");

    // 1. Independently generated third-party STEP (standard ISO 10303 MATERIAL_DESIGNATION + MASS_DENSITY_MEASURE)
    let third_party_txt =
        synthesize_third_party_iso_material_step(&raw_step_txt, "Aluminum 6061-T6", 2700.0);
    assert!(
        !third_party_txt.to_ascii_lowercase().contains("hainbuch"),
        "third-party STEP must contain zero Hainbuch comments"
    );
    std::fs::write(ws.path().join("third_party_alu.step"), &third_party_txt)
        .expect("write third_party_alu.step");

    let tp_min = run_cli(
        &["verify", "third_party_alu.step", "--min-mass-kg", "1.0"],
        ws.path(),
    );
    assert!(!tp_min.status.success());
    let j_tp_min = parse_stdout_json(&tp_min);
    assert_eq!(j_tp_min["overall_verdict"], "FAIL");
    assert_eq!(
        j_tp_min["material_status"],
        "imported_step_semantic_verified"
    );
    assert!((j_tp_min["verified_mass_kg"].as_f64().unwrap_or(0.0) - 0.559).abs() < 0.01);

    let tp_max = run_cli(
        &["verify", "third_party_alu.step", "--max-mass-kg", "1.0"],
        ws.path(),
    );
    assert!(tp_max.status.success());
    assert_eq!(parse_stdout_json(&tp_max)["overall_verdict"], "PASS");

    // 2. Plain STEP with NO material -> UnassignedUnknown, NEVER fake Steel 1.6255 kg!
    let plain_ins = run_cli(&["inspect", "dn110_plain.step"], ws.path());
    assert!(plain_ins.status.success());
    let j_plain_ins = parse_stdout_json(&plain_ins);
    assert_eq!(j_plain_ins["material_status"], "unassigned_unknown");
    assert!(j_plain_ins["material"].is_null());
    assert!(j_plain_ins["verified_mass_kg"].is_null());
    assert!(j_plain_ins["inertia_kg_mm2"].is_null());
    assert_eq!(j_plain_ins["mass_properties"]["mass_grams"], 0.0);

    // BOTH min 1 kg AND max 1 kg fail closed as NOT_VERIFIED (release_allowed=false, exit 1)!
    for flag in ["--min-mass-kg", "--max-mass-kg"] {
        let ver = run_cli(&["verify", "dn110_plain.step", flag, "1.0"], ws.path());
        assert!(
            !ver.status.success(),
            "plain STEP {flag} 1.0 MUST fail closed (exit 1)"
        );
        let jv = parse_stdout_json(&ver);
        assert_eq!(jv["overall_verdict"], "NOT_VERIFIED");
        assert_eq!(jv["release_allowed"], false);
        assert_eq!(jv["material_status"], "unassigned_unknown");
        assert!(jv["verified_mass_kg"].is_null());
    }

    // FEM & modal MUST fail closed on UnassignedUnknown!
    let fem_un = run_cli(&["fem", "dn110_plain.step", "--res", "4"], ws.path());
    assert!(
        !fem_un.status.success(),
        "FEM on UnassignedUnknown must fail closed"
    );
    let modal_un = run_cli(
        &["modal", "dn110_plain.step", "--res", "4", "--modes", "2"],
        ws.path(),
    );
    assert!(
        !modal_un.status.success(),
        "Modal on UnassignedUnknown must fail closed"
    );

    // Geometry STILL measurable & editable on UnassignedUnknown via MCP, while balancing fails closed!
    let mut srv = McpServer::new(
        AgentSession::new_empty("PlainMcp").with_workspace_root(Some(ws.path().to_path_buf())),
    );
    let (err_open, j_open) = mcp_call(
        &mut srv,
        1,
        "cad_open",
        json!({ "path": "dn110_plain.step" }),
    );
    assert!(!err_open);
    assert_eq!(j_open["material_status"], "unassigned_unknown");
    assert!(j_open["verified_mass_kg"].is_null());

    let (err_mq, j_mq) = mcp_call(
        &mut srv,
        2,
        "cad_measure",
        json!({ "mode": "mesh_quality" }),
    );
    assert!(
        !err_mq,
        "geometry mesh_quality must still succeed on plain STEP"
    );
    assert_eq!(j_mq["material_status"], "unassigned_unknown");
    assert!(j_mq["verified_mass_kg"].is_null());

    let (err_bal, j_bal) = mcp_call(
        &mut srv,
        3,
        "cad_measure",
        json!({ "mode": "mass_inertia_balancing", "rpm": 6000.0 }),
    );
    assert!(
        err_bal,
        "mass_inertia_balancing must fail closed on UnassignedUnknown"
    );
    assert_eq!(j_bal["details"]["material_status"], "unassigned_unknown");
    assert!(j_bal["details"]["verified_mass_kg"].is_null());

    // 3. Explicit user material assignment -> transitions cleanly to ExplicitUserAssigned, restores FAIL / PASS!
    let cli_min_alu = run_cli(
        &[
            "verify",
            "dn110_plain.step",
            "--material",
            "6061",
            "--min-mass-kg",
            "1.0",
        ],
        ws.path(),
    );
    assert!(!cli_min_alu.status.success());
    let j_cmin = parse_stdout_json(&cli_min_alu);
    assert_eq!(j_cmin["overall_verdict"], "FAIL");
    assert_eq!(j_cmin["material_status"], "explicit_user_assigned");
    assert!((j_cmin["verified_mass_kg"].as_f64().unwrap_or(0.0) - 0.559).abs() < 0.01);

    let cli_max_alu = run_cli(
        &[
            "verify",
            "dn110_plain.step",
            "--material",
            "6061",
            "--max-mass-kg",
            "1.0",
        ],
        ws.path(),
    );
    assert!(cli_max_alu.status.success());
    let j_cmax = parse_stdout_json(&cli_max_alu);
    assert_eq!(j_cmax["overall_verdict"], "PASS");
    assert_eq!(j_cmax["material_status"], "explicit_user_assigned");

    // Also verify Batch explicit material assignment via `cad_optimize_part(action="tune_parameters", material="6061")`
    ws.write_json(
        "batch_assign_alu.json",
        &json!([
            { "tool": "cad_open", "args": { "path": "dn110_plain.step" } },
            { "tool": "cad_optimize_part", "args": { "action": "tune_parameters", "material": "6061" } },
            { "tool": "cad_verify_engineering", "args": { "max_mass_kg": 1.0 } }
        ]),
    );
    let out_b_alu = run_cli(&["batch", "batch_assign_alu.json"], ws.path());
    assert!(
        out_b_alu.status.success(),
        "batch explicit Alu assignment + max_mass 1 kg must PASS: {}",
        String::from_utf8_lossy(&out_b_alu.stdout)
    );
    let jba = parse_stdout_json(&out_b_alu);
    assert_eq!(jba["ok"], true);
    assert_eq!(jba["overall_verdict"], "PASS");
    assert_eq!(
        jba["results"][1]["result"]["material_status"],
        "explicit_user_assigned"
    );

    // 4. Tampered / foreign `.pmi.json` sidecar -> rejected fail-closed!
    alu_doc
        .save_to_file(&ws.path().join("dn110_alu.hcad"))
        .expect("save dn110_alu.hcad");
    let exp_ap = run_cli(
        &["export", "dn110_alu.hcad", "sealed_ap242.step", "--ap242"],
        ws.path(),
    );
    assert!(exp_ap.status.success());
    let valid_sidecar_raw =
        std::fs::read_to_string(ws.path().join("sealed_ap242.pmi.json")).expect("read sidecar");

    // 4a. Foreign valid sidecar copied next to geometry-identical plain STEP -> SHA-256 mismatch -> rejected!
    std::fs::write(ws.path().join("dn110_plain.pmi.json"), &valid_sidecar_raw)
        .expect("copy foreign sidecar");
    let foreign_ver = run_cli(
        &["verify", "dn110_plain.step", "--max-mass-kg", "1.0"],
        ws.path(),
    );
    assert!(
        !foreign_ver.status.success(),
        "plain STEP with foreign .pmi.json sidecar MUST fail closed"
    );
    let jfv = parse_stdout_json(&foreign_ver);
    assert_eq!(jfv["overall_verdict"], "NOT_VERIFIED");
    assert_eq!(jfv["material_status"], "unassigned_unknown");
    assert_eq!(jfv["material_provenance"]["sidecar_verified"], false);
    assert!(jfv["material_provenance"]["sidecar_rejection_reason"]
        .as_str()
        .is_some_and(|s| !s.is_empty()));

    // 4b. Tampered Steel sidecar next to sealed Alu AP242 STEP -> NEVER trusts Steel!
    let mut tampered_val: Value = serde_json::from_str(&valid_sidecar_raw).expect("parse sidecar");
    tampered_val["material"] = json!("AlloySteel42CrMo4");
    tampered_val["material_name"] = json!("42CrMo4 (Vergütungsstahl)");
    std::fs::write(
        ws.path().join("sealed_ap242.pmi.json"),
        serde_json::to_string_pretty(&tampered_val).unwrap(),
    )
    .expect("write tampered sidecar");
    let tamp_ver = run_cli(
        &[
            "verify",
            "sealed_ap242.step",
            "--max-mass-kg",
            "1.0",
            "--no-gdt",
        ],
        ws.path(),
    );
    assert!(
        tamp_ver.status.success(),
        "verified ISO 10303 Alu inside STEP must NOT be overridden by tampered Steel sidecar: {}",
        String::from_utf8_lossy(&tamp_ver.stdout)
    );
    let jtv = parse_stdout_json(&tamp_ver);
    assert_eq!(jtv["overall_verdict"], "PASS");
    assert!((jtv["verified_mass_kg"].as_f64().unwrap_or(0.0) - 0.559).abs() < 0.01);
    assert_eq!(jtv["material_provenance"]["sidecar_verified"], false);
    assert!(jtv["material_provenance"]["sidecar_rejection_reason"]
        .as_str()
        .is_some_and(|s| !s.is_empty()));
}

#[test]
fn task2c_export_format_extension_conflict_preserves_sentinel_cli_batch_mcp() {
    let ws = TempWorkspace::new("format_conflict");
    let alu_doc = make_alu_dn110_doc();
    alu_doc
        .save_to_file(&ws.path().join("dn110.hcad"))
        .expect("save dn110.hcad");

    let sentinel_bytes = b"PREEXISTING_STL_SENTINEL_19B4_UNTOUCHED";
    let mislabeled = ws.path().join("mislabeled.stl");
    std::fs::write(&mislabeled, sentinel_bytes).expect("write mislabeled.stl sentinel");

    // 1. CLI `export dn110.hcad mislabeled.stl --format step` -> exit 1, 0 bytes written
    let out1 = run_cli(
        &["export", "dn110.hcad", "mislabeled.stl", "--format", "step"],
        ws.path(),
    );
    assert!(
        !out1.status.success(),
        "format=step on .stl MUST exit non-zero"
    );
    let j1 = parse_stdout_json(&out1);
    assert_eq!(j1["ok"], false);
    assert_eq!(j1["details"]["file_written"], false);
    assert_eq!(j1["details"]["bytes_written"], 0);
    assert_eq!(
        std::fs::read(&mislabeled).unwrap(),
        sentinel_bytes,
        "mislabeled.stl sentinel MUST be 100% byte-identical"
    );

    // 2. CLI `export dn110.hcad mislabeled.stl --ap242` -> exit 1, 0 bytes written, no sidecar
    let out2 = run_cli(
        &["export", "dn110.hcad", "mislabeled.stl", "--ap242"],
        ws.path(),
    );
    assert!(!out2.status.success(), "--ap242 on .stl MUST exit non-zero");
    assert_eq!(std::fs::read(&mislabeled).unwrap(), sentinel_bytes);
    assert!(!ws.path().join("mislabeled.pmi.json").exists());

    // 3. Batch `cad_export` format="step" on "mislabeled.stl" and non-existent subdir -> exit 1, 0 files/dirs created
    ws.write_json(
        "batch_conflict.json",
        &json!([
            { "tool": "cad_open", "args": { "path": "dn110.hcad" } },
            { "tool": "cad_export", "args": { "format": "step", "output_path": "mislabeled.stl" } }
        ]),
    );
    let out_b = run_cli(&["batch", "batch_conflict.json"], ws.path());
    assert!(!out_b.status.success());
    let jb = parse_stdout_json(&out_b);
    assert_eq!(jb["ok"], false);
    assert_eq!(std::fs::read(&mislabeled).unwrap(), sentinel_bytes);

    // 4. MCP `cad_export` on non-existent subdir -> error and subdir NOT created!
    let mut srv = McpServer::new(
        AgentSession::new_empty("FmtMcp").with_workspace_root(Some(ws.path().to_path_buf())),
    );
    let (e_open, _) = mcp_call(&mut srv, 1, "cad_open", json!({ "path": "dn110.hcad" }));
    assert!(!e_open);
    let (e_exp, j_exp) = mcp_call(
        &mut srv,
        2,
        "cad_export",
        json!({ "format": "step", "output_path": "never_created_subdir/mislabeled.stl" }),
    );
    assert!(e_exp);
    assert_eq!(j_exp["ok"], false);
    assert_eq!(j_exp["details"]["bytes_written"], 0);
    assert!(!ws.path().join("never_created_subdir").exists());
}

#[test]
fn task2d_honest_stl_faceted_featureworks_and_honest_iges_roundtrip_cli_mcp() {
    let ws = TempWorkspace::new("stl_iges_honest");
    let alu_doc = make_alu_dn110_doc();
    alu_doc
        .save_to_file(&ws.path().join("dn110_alu.hcad"))
        .expect("save dn110_alu.hcad");

    // Export DN110 to STL & IGES via CLI
    let exp_stl = run_cli(
        &[
            "export",
            "dn110_alu.hcad",
            "dn110.stl",
            "--deflection",
            "0.1",
        ],
        ws.path(),
    );
    assert!(exp_stl.status.success(), "STL export failed");
    let exp_iges = run_cli(&["export", "dn110_alu.hcad", "dn110.iges"], ws.path());
    assert!(exp_iges.status.success(), "IGES export failed");

    // 1. STL DN110 roundtrip: ImportedFacetedMesh, 0 hallucinated chamfers, UnassignedUnknown
    let ins_stl = run_cli(&["inspect", "dn110.stl"], ws.path());
    assert!(ins_stl.status.success());
    let j_stl = parse_stdout_json(&ins_stl);
    assert_eq!(j_stl["material_status"], "unassigned_unknown");
    assert!(j_stl["verified_mass_kg"].is_null());
    assert_eq!(
        j_stl["geometry_provenance"]["kind"],
        "imported_faceted_mesh"
    );
    assert_eq!(j_stl["geometry_provenance"]["is_faceted_mesh"], true);
    assert_eq!(
        j_stl["geometry_provenance"]["has_native_feature_history"],
        false
    );
    assert!(j_stl["geometry_provenance"]["format_limitations"]
        .as_array()
        .is_some_and(|a| !a.is_empty()));

    let fw_stl = run_cli(&["featureworks", "dn110.stl"], ws.path());
    assert!(fw_stl.status.success());
    let j_fw_stl = parse_stdout_json(&fw_stl);
    assert_eq!(
        j_fw_stl["recognition_status"],
        "faceted_mesh_not_analytic_b_rep"
    );
    assert!(j_fw_stl["recognition_diagnostic"]
        .as_str()
        .is_some_and(|s| !s.is_empty()));
    assert_eq!(
        j_fw_stl["chamfer_count"], 0,
        "faceted STL MUST produce 0 hallucinated chamfers"
    );
    assert_eq!(j_fw_stl["hole_count"], 0);
    assert_eq!(j_fw_stl["fillet_count"], 0);
    assert_eq!(j_fw_stl["pocket_count"], 0);

    // 2. IGES DN110 roundtrip: ImportedNeutralBRep, UnassignedUnknown, honest geometry & limitations
    let ins_iges = run_cli(&["inspect", "dn110.iges"], ws.path());
    assert!(ins_iges.status.success());
    let j_iges = parse_stdout_json(&ins_iges);
    assert_eq!(j_iges["material_status"], "unassigned_unknown");
    assert!(j_iges["verified_mass_kg"].is_null());
    assert_eq!(
        j_iges["geometry_provenance"]["kind"],
        "imported_neutral_b_rep"
    );
    assert_eq!(j_iges["geometry_provenance"]["format"], "iges");
    assert_eq!(j_iges["geometry_provenance"]["is_faceted_mesh"], false);
    assert_eq!(
        j_iges["geometry_provenance"]["has_native_feature_history"],
        false
    );
    assert!(j_iges["geometry_provenance"]["format_limitations"]
        .as_array()
        .is_some_and(|a| !a.is_empty()));
    let iges_vol = j_iges["mass_properties"]["volume_mm3"]
        .as_f64()
        .unwrap_or(0.0);
    assert!(
        (iges_vol - 207_070.11).abs() < 25.0,
        "IGES DN110 volume should match ~207,070 mm³, got {iges_vol:.2}"
    );
    assert_eq!(j_iges["mass_properties"]["face_count"], 25);
    let fw_iges = run_cli(&["featureworks", "dn110.iges"], ws.path());
    assert!(fw_iges.status.success());
    let j_fw_iges = parse_stdout_json(&fw_iges);
    assert_eq!(j_fw_iges["geometry_audit"]["face_count"], 25);
    assert_eq!(j_fw_iges["geometry_audit"]["edge_count"], 61);

    // IGES verify fails closed on mass until explicit material assignment
    let iges_ver_un = run_cli(&["verify", "dn110.iges", "--max-mass-kg", "1.0"], ws.path());
    assert!(!iges_ver_un.status.success());
    assert_eq!(
        parse_stdout_json(&iges_ver_un)["overall_verdict"],
        "NOT_VERIFIED"
    );

    let iges_ver_alu = run_cli(
        &[
            "verify",
            "dn110.iges",
            "--material",
            "6061",
            "--max-mass-kg",
            "1.0",
        ],
        ws.path(),
    );
    assert!(iges_ver_alu.status.success());
    assert_eq!(parse_stdout_json(&iges_ver_alu)["overall_verdict"], "PASS");
}
