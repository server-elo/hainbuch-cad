#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]
//! `hainbuch-cli`: Headless, deterministic `--json` CLI for AI agents, shell automation, and CI.
//!
//! Commands:
//!   hainbuch-cli new <out.hcad|.hcproj> [--template empty|sample_flange] [--name NAME] [--material MAT]
//!   hainbuch-cli inspect <file.hcad|.hcproj> [--balancing-rpm RPM] [--axis X|Y|Z] [--balancing-grade G2.5] [--gdt]
//!   hainbuch-cli topology <file.hcad|.hcproj> [--faces|--edges] [--planar] [--cylindrical]
//!   hainbuch-cli render <file.hcad|.hcproj> <out.png> [--preset quad|iso|front|top|right|section_z|section_x] [--width 960] [--height 720] [--annotate-ids] [--no-ssaa]
//!   hainbuch-cli export <file.hcad|.hcproj> <out.step|.iges|.stl|.3mf|.brep|.obj|.gltf> [--ap242] [--deflection MM]
//!   hainbuch-cli dfm <file.hcad|.hcproj> [--stock-allow 2.0] [--min-wall 1.5] [--min-fillet 0.5]
//!   hainbuch-cli verify <file.hcad|.hcproj> [--step-roundtrip] [--min-wall 1.0] [--target-vol MM3] [--vol-tol-pct 1.0] [--max-mass-kg KG] [--balancing-rpm RPM] [--balancing-grade G2_5] [--evidence-graph] [--validation-policy concept_design|industrial_release|safety_critical_production|digital_twin_release] [--coupled-scenario FILE_OR_JSON] [--hmac-key-id ID] [--hmac-secret-env VAR] [--no-watertight-mesh] [--max-mesh-vol-err-pct PCT] [--no-gdt]
//!   hainbuch-cli tolerance-scan [file.hcad|file.hcproj|file.hcasm] [--mode scan|defeature_preview|export_calculix|run_calculix|full|clamping_curve|monte_carlo_3d] [--rpm 6000] [--draw-force 40000] [--samples 128] [--calculix-out out.inp] [--run-ccx] [--timeout 120] [--grid-res 8] [--no-defeature] [--json]
//!   hainbuch-cli openfoam <file.hcad|.hcproj> [--fluid emulsion|oil|air] [--pressure 40] [--rpm 6000] [--gap-um 5] [--bore-roughness-um 3.2] [--export-dir <dir>] [--run-solver] [--json]
//!   hainbuch-cli optimize <file.hcad|.hcproj> <auto-balance|add-kss|apply-tolerances|tune|snapshot|workholding-multifidelity> [--rpm 6000] [--target-grade G2_5] [--out <out.hcad>] [--count 6] [--dia 5] [--bcd 95] [--depth 25] [--material <mat>] [--param K=V] [--dry-run] [--json]
//!   hainbuch-cli featureworks <file.hcad|.hcproj|.step|.iges|.brep|.stl>
//!   hainbuch-cli cam <file.hcad|.hcproj> [--controller fanuc|siemens_840d|heidenhain] [--out <file.nc|.mpf|.h>] [--stock-allow 2.0] [--stepdown 6.0] [--adaptive-trochoidal]
//!   hainbuch-cli fem <file.hcad|.hcproj> [--mesher auto|tet4|tet10|hex8] [--res 10] [--analysis-type static|thermal|buckling|thermomechanical] [--adaptive] [--fx 0 --fy -5000 --fz 0]
//!   hainbuch-cli modal <file.hcad|.hcproj> [--modes 4] [--mesher auto|tet4|tet10|hex8] [--res 8] [--fixed bottom] [--campbell] [--campbell-only] [--operating-rpm 8000] [--damping 0.02] [--anisotropy 1.0] [--unbalance 0]
//!   hainbuch-cli drawing <file.hcad|.hcproj> <out.svg|.pdf|.dxf> [--sheet A4|A3]
//!   hainbuch-cli heal <file.hcad|.hcproj|.step> [--out <out.hcad|.hcproj>]
//!   hainbuch-cli direct-edit <file.hcad|.hcproj> <delete_face|move_face|split_face|deep_heal> [--face ID] [--faces ID1,ID2] [--offset MM] [--plane right] [--plane-offset MM] [--angle DEG] [--name NAME] [--out <out.hcad|.hcproj>]
//!   hainbuch-cli batch <script.json>
//!       Executes a JSON array of `{ "tool": "cad_...", "args": { ... } }` steps in one session!

use hainbuch_agent::{AgentSession, ToolResult};
use serde_json::{json, Value};
use std::path::PathBuf;
use std::process::ExitCode;

fn print_result(res: &ToolResult) -> ExitCode {
    println!(
        "{}",
        serde_json::to_string_pretty(&res.payload).unwrap_or_else(|_| "{}".into())
    );
    if res.is_error {
        ExitCode::FAILURE
    } else {
        ExitCode::SUCCESS
    }
}

fn flag_val<'a>(args: &'a [String], key: &str) -> Option<&'a str> {
    let eq_prefix = format!("{key}=");
    for (idx, a) in args.iter().enumerate() {
        if a == key {
            return args.get(idx + 1).map(String::as_str);
        }
        if let Some(rest) = a.strip_prefix(&eq_prefix) {
            return Some(rest);
        }
    }
    None
}

fn parse_f64_flag(args: &[String], key: &str) -> Result<Option<f64>, ToolResult> {
    let Some(raw) = flag_val(args, key) else {
        return Ok(None);
    };
    match raw.parse::<f64>() {
        Ok(v) if v.is_finite() => Ok(Some(v)),
        _ => Err(ToolResult::err(
            format!("Invalid numeric value '{raw}' for flag '{key}'"),
            json!({ "flag": key, "value": raw }),
        )),
    }
}

fn parse_u64_flag(args: &[String], key: &str) -> Result<Option<u64>, ToolResult> {
    let Some(raw) = flag_val(args, key) else {
        return Ok(None);
    };
    match raw.parse::<u64>() {
        Ok(v) => Ok(Some(v)),
        _ => Err(ToolResult::err(
            format!("Invalid integer value '{raw}' for flag '{key}'"),
            json!({ "flag": key, "value": raw }),
        )),
    }
}

fn has_flag(args: &[String], key: &str) -> bool {
    args.iter().any(|a| a == key)
}

fn extract_global_flags_with_env(
    raw_args: &[String],
    env_ws: Option<std::ffi::OsString>,
) -> Result<(Vec<String>, Option<PathBuf>), ToolResult> {
    let mut filtered = Vec::with_capacity(raw_args.len());
    let mut cli_ws_root: Option<PathBuf> = None;
    let mut i = 0;
    while i < raw_args.len() {
        let arg = raw_args[i].as_str();
        if arg == "--workspace-root" {
            let Some(next) = raw_args.get(i + 1) else {
                return Err(ToolResult::err(
                    "Missing directory value for '--workspace-root'",
                    json!({ "flag": "--workspace-root" }),
                ));
            };
            let trimmed = next.trim();
            if trimmed.is_empty() || trimmed.starts_with('-') {
                return Err(ToolResult::err(
                    format!("Missing or invalid directory value '{next}' for '--workspace-root'"),
                    json!({ "flag": "--workspace-root", "value": next }),
                ));
            }
            cli_ws_root = Some(PathBuf::from(trimmed));
            i += 2;
            continue;
        }
        if let Some(rest) = arg.strip_prefix("--workspace-root=") {
            let trimmed = rest.trim();
            if trimmed.is_empty() {
                return Err(ToolResult::err(
                    "Missing directory value for '--workspace-root='",
                    json!({ "flag": "--workspace-root=" }),
                ));
            }
            cli_ws_root = Some(PathBuf::from(trimmed));
            i += 1;
            continue;
        }
        if arg.starts_with("--workspace-")
            || arg == "--workspace"
            || arg.starts_with("--workspace=")
        {
            return Err(ToolResult::err(
                format!(
                    "Unknown workspace flag '{arg}' (expected '--workspace-root <DIR>' or '--workspace-root=<DIR>')"
                ),
                json!({ "flag": arg }),
            ));
        }
        filtered.push(raw_args[i].clone());
        i += 1;
    }

    let ws_root = if let Some(p) = cli_ws_root {
        Some(p)
    } else if let Some(os_val) = env_ws.filter(|v| !v.is_empty()) {
        if let Some(s) = os_val.to_str() {
            let trimmed = s.trim();
            if trimmed.is_empty() {
                return Err(ToolResult::err(
                    "HAINBUCH_WORKSPACE_ROOT cannot be whitespace-only",
                    json!({ "env": "HAINBUCH_WORKSPACE_ROOT" }),
                ));
            }
            Some(PathBuf::from(trimmed))
        } else {
            Some(PathBuf::from(os_val))
        }
    } else {
        None
    };

    if let Some(ref root) = ws_root {
        match std::fs::canonicalize(root) {
            Ok(canon) if canon.is_dir() => {}
            Ok(canon) => {
                return Err(ToolResult::err(
                    format!("Workspace root '{}' is not a directory", canon.display()),
                    json!({ "workspace_root": root.to_string_lossy() }),
                ));
            }
            Err(e) => {
                return Err(ToolResult::err(
                    format!(
                        "Workspace root '{}' cannot be resolved: {e}",
                        root.display()
                    ),
                    json!({ "workspace_root": root.to_string_lossy() }),
                ));
            }
        }
    }

    Ok((filtered, ws_root))
}

fn extract_global_flags(raw_args: &[String]) -> Result<(Vec<String>, Option<PathBuf>), ToolResult> {
    extract_global_flags_with_env(raw_args, std::env::var_os("HAINBUCH_WORKSPACE_ROOT"))
}

fn new_cli_session(ws_root: Option<PathBuf>) -> AgentSession {
    let mut sess = AgentSession::default();
    if let Some(root) = ws_root {
        sess.set_workspace_root(Some(root));
    }
    sess
}

fn open_session(path: &str, ws_root: Option<PathBuf>) -> Result<AgentSession, ToolResult> {
    let mut sess = new_cli_session(ws_root);
    let res = sess.call_tool("cad_open", &json!({ "path": path }));
    if res.is_error {
        Err(res)
    } else {
        Ok(sess)
    }
}

fn run_batch_command(script_path: &str, args: &[String], ws_root: Option<PathBuf>) -> ToolResult {
    let mut sess = new_cli_session(ws_root);
    let resolved_script = match sess.resolve_sandboxed_path(script_path) {
        Ok(p) => p,
        Err(e) => {
            return ToolResult::err(e, json!({ "script_path": script_path }));
        }
    };
    let raw = match std::fs::read_to_string(&resolved_script) {
        Ok(s) => s,
        Err(e) => {
            return ToolResult::err(
                format!("Failed to read batch file '{script_path}': {e}"),
                json!({ "script_path": script_path }),
            );
        }
    };
    let steps: Vec<Value> = match serde_json::from_str(&raw) {
        Ok(v) => v,
        Err(e) => {
            return ToolResult::err(format!("Invalid batch JSON array: {e}"), json!({}));
        }
    };
    let mut results = Vec::with_capacity(steps.len());
    let mut any_err = false;
    for (idx, step) in steps.iter().enumerate() {
        let tool = step.get("tool").and_then(|v| v.as_str()).unwrap_or("");
        let tool_args = step.get("args").cloned().unwrap_or_else(|| json!({}));
        let res = sess.call_tool(tool, &tool_args);
        if res.is_error {
            any_err = true;
        }
        results.push(json!({
            "step": idx,
            "tool": tool,
            "is_error": res.is_error,
            "result": res.payload,
        }));
        if res.is_error && !has_flag(args, "--continue-on-error") {
            break;
        }
    }
    ToolResult {
        payload: json!({
            "ok": !any_err,
            "steps_executed": results.len(),
            "results": results,
        }),
        image_png_base64: None,
        is_error: any_err,
    }
}

fn run_tolerance_scan_command(args: &[String], ws_root: Option<PathBuf>) -> ToolResult {
    let file_arg = args.get(1).filter(|a| !a.starts_with('-'));

    let rpm = match parse_f64_flag(args, "--rpm") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let draw_force = match parse_f64_flag(args, "--draw-force") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let target_runout = match parse_f64_flag(args, "--target-runout") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let samples = match parse_u64_flag(args, "--samples") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let grid_res = match parse_u64_flag(args, "--grid-res") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let timeout_secs = match parse_u64_flag(args, "--timeout") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let calculix_out = flag_val(args, "--calculix-out");
    let run_ccx = has_flag(args, "--run-ccx");
    let single_body = has_flag(args, "--single-body");
    let explicit_mode = flag_val(args, "--mode");
    let mode = match (explicit_mode, run_ccx) {
        (Some("export_calculix"), true) => "run_calculix",
        (Some("scan"), true) => "full",
        (Some("defeature_preview"), true) => {
            return ToolResult::err(
                "Incompatible flags: '--run-ccx' cannot be combined with '--mode defeature_preview' (use '--mode full' or '--mode run_calculix')",
                json!({}),
            );
        }
        (Some(m), _) => m,
        (None, true) => "full",
        (None, false) if calculix_out.is_some() => "full",
        (None, false) => "scan",
    };

    let mut sess = if let Some(path) = file_arg {
        match open_session(path, ws_root) {
            Ok(s) => s,
            Err(e) => return e,
        }
    } else {
        let mut s = AgentSession::new_sample_flange();
        if let Some(root) = ws_root {
            s.set_workspace_root(Some(root));
        }
        s
    };

    let is_hcasm = file_arg.is_some_and(|p| p.to_ascii_lowercase().ends_with(".hcasm"));
    let mut scan_args = json!({
        "mode": mode,
        "auto_defeature": !has_flag(args, "--no-defeature"),
        "multi_body": !single_body,
    });
    if run_ccx && mode == "full" {
        scan_args["run_solver"] = json!(true);
    }
    if is_hcasm && !single_body {
        scan_args["multi_body"] = json!(true);
    }
    if let Some(v) = rpm {
        scan_args["spindle_rpm"] = json!(v);
    }
    if let Some(v) = draw_force {
        scan_args["axial_draw_force_n"] = json!(v);
    }
    if let Some(v) = target_runout {
        scan_args["target_max_runout_um"] = json!(v);
    }
    if let Some(v) = samples {
        scan_args["sample_count"] = json!(v);
    }
    if let Some(v) = grid_res {
        scan_args["grid_resolution"] = json!(v);
    }
    if let Some(v) = timeout_secs {
        scan_args["timeout_secs"] = json!(v);
    }
    if let Some(out) = calculix_out {
        scan_args["output_path"] = json!(out);
    }

    sess.call_tool("cad_tolerance_scan", &scan_args)
}

fn run_openfoam_command(args: &[String], ws_root: Option<PathBuf>) -> ToolResult {
    let Some(file) = args.get(1).filter(|a| !a.starts_with('-')) else {
        return ToolResult::err(
            "Usage: hainbuch-cli openfoam <file.hcad|.hcproj> [--fluid emulsion|oil|air] [--pressure 40] [--rpm 6000] [--gap-um 5] [--export-dir <dir>] [--run-solver] [--json]",
            json!({}),
        );
    };
    let pressure = match parse_f64_flag(args, "--pressure") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let rpm = match parse_f64_flag(args, "--rpm") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let gap_um = match parse_f64_flag(args, "--gap-um") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let seal_len = match parse_f64_flag(args, "--seal-len") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let bore_count = match parse_u64_flag(args, "--bore-count") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let bore_dia = match parse_f64_flag(args, "--bore-dia") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let bore_len = match parse_f64_flag(args, "--bore-len") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let bore_roughness = match parse_f64_flag(args, "--bore-roughness-um") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let timeout = match parse_u64_flag(args, "--timeout") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let export_dir = flag_val(args, "--export-dir");
    let mode = if has_flag(args, "--run-solver") {
        "run_solver"
    } else if export_dir.is_some() {
        "export_case"
    } else {
        "analyze"
    };

    let mut sess = match open_session(file, ws_root) {
        Ok(s) => s,
        Err(e) => return e,
    };

    let mut cfd_args = json!({
        "mode": mode,
        "auto_defeature": !has_flag(args, "--no-defeature"),
    });
    if let Some(fluid) = flag_val(args, "--fluid") {
        cfd_args["fluid"] = json!(fluid);
    }
    if let Some(v) = pressure {
        cfd_args["supply_pressure_bar"] = json!(v);
    }
    if let Some(v) = rpm {
        cfd_args["spindle_rpm"] = json!(v);
    }
    if let Some(v) = gap_um {
        cfd_args["joint_gap_um"] = json!(v);
    }
    if let Some(v) = seal_len {
        cfd_args["gap_seal_length_mm"] = json!(v);
    }
    if let Some(v) = bore_count {
        cfd_args["flush_bore_count"] = json!(v);
    }
    if let Some(v) = bore_dia {
        cfd_args["flush_bore_dia_mm"] = json!(v);
    }
    if let Some(v) = bore_len {
        cfd_args["flush_bore_length_mm"] = json!(v);
    }
    if let Some(v) = bore_roughness {
        cfd_args["bore_roughness_um"] = json!(v);
    }
    if let Some(v) = timeout {
        cfd_args["timeout_secs"] = json!(v);
    }
    if let Some(dir) = export_dir {
        cfd_args["output_dir"] = json!(dir);
    }

    sess.call_tool("cad_openfoam_cfd", &cfd_args)
}

fn print_openfoam_human(payload: &Value) {
    let mode = payload
        .get("mode")
        .and_then(|v| v.as_str())
        .unwrap_or("analyze");
    let part = payload
        .get("part_name")
        .and_then(|v| v.as_str())
        .unwrap_or("Part");
    let report = payload.get("export_report").unwrap_or(payload);
    let quick = report
        .get("quick_analysis")
        .or_else(|| payload.get("quick_analysis"))
        .unwrap_or(payload);

    let fluid = quick
        .get("fluid_name")
        .and_then(|v| v.as_str())
        .unwrap_or("");
    let p_bar = quick
        .get("supply_pressure_bar")
        .and_then(|v| v.as_f64())
        .unwrap_or(0.0);
    let rpm = quick
        .get("spindle_rpm")
        .and_then(|v| v.as_f64())
        .unwrap_or(0.0);
    let v_jet = quick
        .get("jet_velocity_m_s")
        .and_then(|v| v.as_f64())
        .unwrap_or(0.0);
    let flow = quick
        .get("total_flow_l_min")
        .and_then(|v| v.as_f64())
        .unwrap_or(0.0);
    let re = quick
        .get("reynolds_bore")
        .and_then(|v| v.as_f64())
        .unwrap_or(0.0);
    let regime = quick
        .get("flow_regime")
        .and_then(|v| v.as_str())
        .unwrap_or("");
    let leak = quick
        .get("gap_leakage_ml_min")
        .and_then(|v| v.as_f64())
        .unwrap_or(0.0);
    let ingress = quick
        .get("chip_ingress_risk")
        .and_then(|v| v.as_bool())
        .unwrap_or(false);
    let wind_w = quick
        .get("windage_power_loss_w")
        .and_then(|v| v.as_f64())
        .unwrap_or(0.0);
    let wind_nm = quick
        .get("windage_torque_nm")
        .and_then(|v| v.as_f64())
        .unwrap_or(0.0);
    let score = quick
        .get("chip_evacuation_score")
        .and_then(|v| v.as_f64())
        .unwrap_or(0.0);
    let verdict = quick
        .get("verdict_de")
        .and_then(|v| v.as_str())
        .unwrap_or("");

    println!("=== Hainbuch CAD OpenFOAM KSS & Windage CFD ({part}, mode={mode}) ===");
    println!("Fluid / Load   : {fluid} @ {p_bar:.1} bar, {rpm:.0} rpm");
    println!("KSS Flushing   : v_jet={v_jet:.2} m/s | Q={flow:.2} l/min | Re={re:.0} ({regime})");
    println!(
        "Seal & Windage : gap leakage={leak:.2} ml/min (ingress_risk={ingress}) | windage={wind_w:.1} W ({wind_nm:.3} Nm)"
    );
    println!("Score / Verdict: {score:.0}/100 — {verdict}");
    if let Some(case_dir) = report
        .get("case_dir")
        .or_else(|| payload.get("case_dir"))
        .and_then(|v| v.as_str())
    {
        let tris = report
            .get("stl_triangle_count")
            .or_else(|| payload.get("stl_triangle_count"))
            .and_then(|v| v.as_u64())
            .unwrap_or(0);
        let nfiles = report
            .get("files_written")
            .or_else(|| payload.get("files_written"))
            .and_then(|v| v.as_array())
            .map(|a| a.len())
            .unwrap_or(0);
        println!("Exported Case  : {case_dir} ({nfiles} files, {tris} STL triangles)");
    }
    let solve = payload.get("solve_result").unwrap_or(payload);
    if let Some(exit_code) = solve.get("exit_code").and_then(|v| v.as_i64()) {
        let converged = solve
            .get("converged")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        let elapsed_s = solve
            .get("elapsed_s")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        let dp_str = solve
            .get("pressure_drop_bar")
            .and_then(|v| v.as_f64())
            .map(|v| format!("{v:.3} bar"))
            .unwrap_or_else(|| "n/a".to_string());
        let tq_str = solve
            .get("drag_torque_nm")
            .and_then(|v| v.as_f64())
            .map(|v| format!("{v:.4} Nm"))
            .unwrap_or_else(|| "n/a".to_string());
        println!(
            "OpenFOAM Solve : exit={exit_code} | converged={converged} | elapsed={elapsed_s:.2}s | dP={dp_str} | M_drag={tq_str}"
        );
    }
}

fn run_optimize_command(args: &[String], ws_root: Option<PathBuf>) -> ToolResult {
    let (Some(file), Some(raw_action)) = (
        args.get(1).filter(|a| !a.starts_with('-')),
        args.get(2).filter(|a| !a.starts_with('-')),
    ) else {
        return ToolResult::err(
            "Usage: hainbuch-cli optimize <file.hcad|.hcproj> <auto-balance|add-kss|apply-tolerances|tune|snapshot> [--rpm 6000] [--target-grade G2_5] [--out <out.hcad>] [--count 6] [--dia 5] [--bcd 95] [--depth 25] [--material <mat>] [--param K=V] [--dry-run] [--json]",
            json!({}),
        );
    };

    let action = match raw_action.trim().to_ascii_lowercase().as_str() {
        "snapshot" => "snapshot",
        "auto-balance" | "auto_balance" => "auto_balance",
        "add-kss" | "add_kss" | "add-kss-channels" | "add_kss_channels" => "add_kss_channels",
        "apply-tolerances" | "apply_tolerances" => "apply_tolerances",
        "tune" | "tune-parameters" | "tune_parameters" => "tune_parameters",
        "workholding-multifidelity" | "workholding_multifidelity" | "workholding" => {
            "workholding_multifidelity"
        }
        other => {
            return ToolResult::err(
                format!("Unknown optimize action '{other}'"),
                json!({ "valid": ["auto-balance", "add-kss", "apply-tolerances", "tune", "snapshot", "workholding-multifidelity"] }),
            );
        }
    };

    let rpm = match parse_f64_flag(args, "--rpm") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let count = match parse_u64_flag(args, "--count") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let dia = match parse_f64_flag(args, "--dia") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let bcd = match parse_f64_flag(args, "--bcd") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let depth = match parse_f64_flag(args, "--depth") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let max_dia = match parse_f64_flag(args, "--max-dia") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let max_depth = match parse_f64_flag(args, "--max-depth") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let min_wall = match parse_f64_flag(args, "--min-wall") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let draw_force = match parse_f64_flag(args, "--draw-force") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let samples = match parse_u64_flag(args, "--samples") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let operating_rpm = match parse_f64_flag(args, "--operating-rpm") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let max_runout = match parse_f64_flag(args, "--max-runout") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let min_clamping_kn = match parse_f64_flag(args, "--min-clamping-kn") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let max_mass_kg = match parse_f64_flag(args, "--max-mass-kg") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let commit_best = has_flag(args, "--commit-best");
    let dry_run = has_flag(args, "--dry-run");
    let out_path = flag_val(args, "--out");

    // Collect repeatable --param NAME=VAL flags
    let mut param_map = serde_json::Map::new();
    let mut i = 0;
    while i < args.len() {
        let a = args[i].as_str();
        let spec_opt = if a == "--param" {
            let Some(next) = args.get(i + 1) else {
                return ToolResult::err(
                    "Missing value for '--param' (expected NAME=VAL)",
                    json!({}),
                );
            };
            i += 2;
            Some(next.as_str())
        } else if let Some(rest) = a.strip_prefix("--param=") {
            i += 1;
            Some(rest)
        } else {
            i += 1;
            None
        };
        if let Some(spec) = spec_opt {
            let Some((k, v_str)) = spec.split_once('=') else {
                return ToolResult::err(
                    format!("Invalid --param '{spec}' (expected NAME=NUMBER)"),
                    json!({ "param": spec }),
                );
            };
            let k = k.trim();
            if k.is_empty() {
                return ToolResult::err("Empty parameter name in --param", json!({}));
            }
            let Ok(val) = v_str.trim().parse::<f64>() else {
                return ToolResult::err(
                    format!("Invalid numeric value '{v_str}' for --param '{k}'"),
                    json!({ "param": spec }),
                );
            };
            if !val.is_finite() {
                return ToolResult::err(
                    format!("Non-finite value '{v_str}' for --param '{k}'"),
                    json!({ "param": spec }),
                );
            }
            param_map.insert(k.to_string(), json!(val));
        }
    }

    let mut sess = match open_session(file, ws_root) {
        Ok(s) => s,
        Err(e) => return e,
    };

    if let Some(out_p) = out_path {
        if let Err(e) = sess.resolve_sandboxed_output_path(out_p) {
            return ToolResult::err(e, json!({ "out": out_p }));
        }
    }

    let mut opt_args = json!({
        "action": action,
        "dry_run": dry_run,
    });
    if let Some(v) = rpm {
        opt_args["rpm"] = json!(v);
    }
    if let Some(ax) = flag_val(args, "--axis") {
        opt_args["axis"] = json!(ax);
    }
    if let Some(gr) = flag_val(args, "--target-grade") {
        opt_args["target_grade"] = json!(gr);
    }
    if has_flag(args, "--from-top") {
        opt_args["drill_from_top"] = json!(true);
    }
    if let Some(v) = max_dia {
        opt_args["max_hole_dia_mm"] = json!(v);
    }
    if let Some(v) = max_depth {
        opt_args["max_hole_depth_mm"] = json!(v);
    }
    if let Some(v) = min_wall {
        opt_args["min_wall_margin_mm"] = json!(v);
    }
    if let Some(v) = count {
        opt_args["count"] = json!(v);
    }
    if let Some(v) = dia {
        opt_args["dia_mm"] = json!(v);
    }
    if let Some(v) = bcd {
        opt_args["bcd_mm"] = json!(v);
    }
    if let Some(v) = depth {
        opt_args["depth_mm"] = json!(v);
    }
    if let Some(mat) = flag_val(args, "--material") {
        opt_args["material"] = json!(mat);
    }
    if !param_map.is_empty() {
        opt_args["parameters"] = Value::Object(param_map);
    }
    if let Some(v) = draw_force {
        opt_args["axial_draw_force_n"] = json!(v);
    }
    if let Some(v) = samples {
        opt_args["sample_count"] = json!(v);
    }
    if let Some(v) = operating_rpm {
        opt_args["operating_rpm"] = json!(v);
    }
    if let Some(v) = max_runout {
        opt_args["max_runout_um"] = json!(v);
    }
    if let Some(v) = min_clamping_kn {
        opt_args["min_clamping_force_kn"] = json!(v);
    }
    if let Some(v) = max_mass_kg {
        opt_args["max_mass_kg"] = json!(v);
    }
    if commit_best {
        opt_args["commit_best_candidate"] = json!(true);
    }

    let mut res = sess.call_tool("cad_optimize_part", &opt_args);
    if res.is_error {
        return res;
    }

    if let Some(out_p) = out_path {
        if !dry_run {
            let save_res = sess.call_tool("cad_save", &json!({ "path": out_p }));
            if save_res.is_error {
                return save_res;
            }
            if let Some(obj) = res.payload.as_object_mut() {
                obj.insert("saved_to".into(), json!(out_p));
            }
        }
    }

    res
}

fn print_optimize_human(payload: &Value) {
    let action = payload
        .get("action")
        .and_then(|v| v.as_str())
        .unwrap_or("optimize");
    if action == "snapshot" {
        let snap = payload.get("snapshot").unwrap_or(payload);
        let mass = snap.get("mass_kg").and_then(|v| v.as_f64()).unwrap_or(0.0);
        let g = snap
            .get("balancing_g_mm_s")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        let grade = snap
            .get("balancing_grade")
            .and_then(|v| v.as_str())
            .unwrap_or("");
        let kss = snap
            .get("kss_flow_l_min")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        let gdt = snap
            .get("pmi_gdt_count")
            .and_then(|v| v.as_u64())
            .unwrap_or(0);
        println!("=== Hainbuch CAD Engineering Snapshot ===");
        println!("Mass={mass:.3} kg | Balance G={g:.3} mm/s ({grade}) | KSS={kss:.1} l/min | PMI GD&T={gdt}");
        return;
    }

    let name = payload
        .get("action_name")
        .and_then(|v| v.as_str())
        .unwrap_or(action);
    let applied = payload
        .get("applied")
        .and_then(|v| v.as_bool())
        .unwrap_or(false);
    let dry_run = payload
        .get("dry_run")
        .and_then(|v| v.as_bool())
        .unwrap_or(false);
    let summary = payload
        .get("summary_de")
        .and_then(|v| v.as_str())
        .unwrap_or("");

    println!("=== Hainbuch CAD Optimizer: {name} (applied={applied}, dry_run={dry_run}) ===");
    println!("Summary : {summary}");
    if let (Some(before), Some(after)) = (payload.get("before"), payload.get("after")) {
        let m0 = before
            .get("mass_kg")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        let m1 = after.get("mass_kg").and_then(|v| v.as_f64()).unwrap_or(0.0);
        let g0 = before
            .get("balancing_g_mm_s")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        let g1 = after
            .get("balancing_g_mm_s")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        let q0 = before
            .get("kss_flow_l_min")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        let q1 = after
            .get("kss_flow_l_min")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        println!("Before -> After:");
        println!("  Mass    : {m0:.3} kg -> {m1:.3} kg");
        println!("  Balance : G={g0:.3} mm/s -> G={g1:.3} mm/s");
        println!("  KSS Flow: {q0:.1} l/min -> {q1:.1} l/min");
    }
    if let Some(details) = payload.get("details_de").and_then(|v| v.as_array()) {
        for d in details {
            if let Some(line) = d.as_str() {
                println!("  - {line}");
            }
        }
    }
    if let Some(saved) = payload.get("saved_to").and_then(|v| v.as_str()) {
        println!("Saved to: {saved}");
    }
}

fn print_tolerance_scan_human(payload: &Value) {
    let mode = payload
        .get("mode")
        .and_then(|v| v.as_str())
        .unwrap_or("scan");
    let scan_obj = payload.get("scan_report").unwrap_or(payload);

    if let Some(items) = scan_obj.get("items").and_then(|v| v.as_array()) {
        let name = scan_obj
            .get("assembly_name")
            .and_then(|v| v.as_str())
            .unwrap_or("Part");
        let n_samples = scan_obj
            .get("sample_count")
            .and_then(|v| v.as_u64())
            .unwrap_or(0);
        let f_rad_kn = scan_obj
            .get("effective_radial_clamping_force_n")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0)
            * 1e-3;
        let f_cf_kn = scan_obj
            .get("centrifugal_loss_n")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0)
            * 1e-3;
        let rigid_tir = scan_obj
            .get("rigid_worst_case_runout_um")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        let elastic_mean = scan_obj
            .get("elastic_mean_runout_um")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        let elastic_p99 = scan_obj
            .get("elastic_p99_runout_um")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        let avg_gain = scan_obj
            .get("elastic_averaging_gain_pct")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        let bearing = scan_obj
            .get("cone_contact_bearing_pct")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        let wear = scan_obj
            .get("cone_wear_work_mj_per_cycle")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        let bolt_sf = scan_obj
            .get("bolt_lift_off_safety_factor")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        let gap_um = scan_obj
            .get("max_joint_gap_opening_um")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        let savings = scan_obj
            .get("total_safe_cost_saving_pct")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        let overconstrained = scan_obj
            .get("overconstraint_detected")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);

        println!(
            "=== Hainbuch CAD 360° Tolerance Scan ({name}, {n_samples} samples, mode={mode}) ==="
        );
        println!("Clamping Force : {f_rad_kn:.1} kN radial (centrifugal loss: {f_cf_kn:.2} kN)");
        println!(
            "Runout (TIR)   : rigid={rigid_tir:.2} um | elastic mean={elastic_mean:.2} um | elastic P99={elastic_p99:.2} um (averaging gain: {avg_gain:.1}%)"
        );
        println!(
            "Cone & Flange  : bearing={bearing:.1}% | wear={wear:.0} mJ/cycle | bolt SF={bolt_sf:.2} | gap={gap_um:.2} um"
        );
        println!(
            "Summary        : overconstraint={overconstrained} | safe cost saving potential={savings:.0}%"
        );
        println!();
        for item in items {
            let tl = match item
                .get("traffic_light")
                .and_then(|v| v.as_str())
                .unwrap_or("")
            {
                "RedOverconstrained" => "RED-OVERCONSTRAINED",
                "GreenLoosen" => "GREEN-LOOSEN",
                "YellowControlDirection" => "YELLOW-DIRECTION",
                "RedKeepTight" => "RED-KEEP-TIGHT",
                other => other,
            };
            let item_name = item.get("name").and_then(|v| v.as_str()).unwrap_or("");
            let cur = item
                .get("current_tol")
                .and_then(|v| v.as_f64())
                .unwrap_or(0.0);
            let wide = item
                .get("candidate_wider_tol")
                .and_then(|v| v.as_f64())
                .unwrap_or(0.0);
            let unit = item.get("unit").and_then(|v| v.as_str()).unwrap_or("");
            let dtir = item
                .get("delta_runout_um")
                .and_then(|v| v.as_f64())
                .unwrap_or(0.0);
            let rec = item
                .get("recommendation_de")
                .and_then(|v| v.as_str())
                .unwrap_or("");
            println!("  [{tl:<19}] {item_name}: {cur} -> {wide} {unit} (dTIR={dtir:+.2} um)");
            if !rec.is_empty() {
                println!("      {rec}");
            }
        }
    }

    let def_obj = payload.get("defeature_report").or_else(|| {
        if mode == "defeature_preview" {
            Some(payload)
        } else {
            None
        }
    });
    if let Some(df) = def_obj.filter(|v| v.is_object()) {
        let orig = df
            .get("original_feature_count")
            .and_then(|v| v.as_u64())
            .unwrap_or(0);
        let active = df
            .get("active_feature_count")
            .and_then(|v| v.as_u64())
            .unwrap_or(0);
        let preserved = df
            .get("preserved_functional_features")
            .and_then(|v| v.as_u64())
            .unwrap_or(0);
        let red_pct = df
            .get("triangle_reduction_pct")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        println!(
            "\nDefeature      : {orig} -> {active} active features ({preserved} functional preserved, triangle reduction={red_pct:.1}%)"
        );
    }

    let ccx_obj = payload
        .get("export_report")
        .or_else(|| payload.get("calculix_export"))
        .or_else(|| {
            if mode == "export_calculix" {
                Some(payload)
            } else {
                None
            }
        });
    if let Some(ccx) = ccx_obj.filter(|v| v.is_object()) {
        let out_p = ccx
            .get("output_path")
            .and_then(|v| v.as_str())
            .unwrap_or("");
        let nodes = ccx.get("node_count").and_then(|v| v.as_u64()).unwrap_or(0);
        let elems = ccx
            .get("element_count")
            .and_then(|v| v.as_u64())
            .unwrap_or(0);
        let bolts = ccx
            .get("bolt_pretension_sections")
            .and_then(|v| v.as_u64())
            .unwrap_or(0);
        let mesher = ccx
            .get("mesher_used")
            .and_then(|v| v.as_str())
            .unwrap_or("");
        let bytes = ccx
            .get("file_size_bytes")
            .and_then(|v| v.as_u64())
            .unwrap_or(0);
        let val_errs = payload
            .get("validation_errors")
            .and_then(|v| v.as_array())
            .map(|a| a.len())
            .unwrap_or(0);
        let multi_body = payload
            .get("multi_body_assembly")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        println!(
            "\nCalculiX .inp  : {out_p} ({mesher}, multi_body={multi_body}, {nodes} nodes, {elems} C3D4 elements, {bolts} bolt pretension section(s), {bytes} bytes, validation_errors={val_errs})"
        );
    }

    let solve_obj = payload.get("solve_result").or_else(|| {
        if mode == "run_calculix" {
            Some(payload)
        } else {
            None
        }
    });
    if let Some(sr) = solve_obj.filter(|v| v.is_object()) {
        let bin = sr
            .get("solver_binary")
            .and_then(|v| v.as_str())
            .unwrap_or("ccx");
        let code = sr.get("exit_code").and_then(|v| v.as_i64()).unwrap_or(-1);
        let conv = sr
            .get("converged")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        let dt = sr.get("elapsed_s").and_then(|v| v.as_f64()).unwrap_or(0.0);
        let u_max = sr
            .get("max_displacement_mm")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        let tir = sr
            .get("max_radial_tir_um")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        let vm = sr
            .get("max_von_mises_mpa")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        let p_c = sr
            .get("max_contact_pressure_mpa")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        let gap = sr
            .get("max_gap_opening_um")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        println!(
            "CalculiX Solve : {bin} | exit={code} | converged={conv} | {dt:.2} s | max_u={u_max:.4} mm | TIR={tir:.2} um | VonMises={vm:.1} MPa | p_contact={p_c:.1} MPa | gap={gap:.2} um"
        );
    }
}

fn print_usage() {
    eprintln!(
        "hainbuch-cli {} — Headless JSON CAD Automation CLI\n\n\
         COMMANDS:\n  \
           new <out.hcad|.hcproj> [--template empty|sample_flange] [--name NAME] [--material 42CrMo4|6061|...]\n  \
           inspect <file.hcad|.hcproj> [--balancing-rpm RPM] [--axis X|Y|Z] [--balancing-grade G2.5] [--gdt]\n  \
           topology <file.hcad|.hcproj> [--faces|--edges] [--planar] [--cylindrical]\n  \
           render <file.hcad|.hcproj> <out.png> [--preset quad|iso|front|top|right|section_z|section_x] [--width 960] [--height 720] [--annotate-ids] [--no-ssaa]\n  \
           export <file.hcad|.hcproj> <out.step|.iges|.stl|.3mf|.brep|.obj|.gltf> [--ap242] [--deflection MM]\n  \
           dfm <file.hcad|.hcproj> [--stock-allow 2.0] [--min-wall 1.5] [--min-fillet 0.5]\n  \
           verify <file.hcad|.hcproj> [--step-roundtrip] [--min-wall 1.0] [--target-vol MM3] [--vol-tol-pct 1.0] [--max-mass-kg KG] [--balancing-rpm RPM] [--balancing-grade G2_5] [--evidence-graph] [--validation-policy concept_design|industrial_release|safety_critical_production|digital_twin_release] [--coupled-scenario FILE_OR_JSON] [--hmac-key-id ID] [--hmac-secret-env VAR] [--no-watertight-mesh] [--max-mesh-vol-err-pct PCT] [--no-gdt]\n  \
           tolerance-scan [file.hcad|file.hcproj|file.hcasm] [--mode scan|defeature_preview|export_calculix|run_calculix|full|clamping_curve|monte_carlo_3d] [--rpm 6000] [--draw-force 40000] [--samples 128] [--calculix-out out.inp] [--run-ccx] [--timeout 120] [--grid-res 8] [--no-defeature] [--json]\n  \
           openfoam <file.hcad|.hcproj> [--fluid emulsion|oil|air] [--pressure 40] [--rpm 6000] [--gap-um 5] [--bore-roughness-um 3.2] [--export-dir <dir>] [--run-solver] [--json]\n  \
           optimize <file.hcad|.hcproj> <auto-balance|add-kss|apply-tolerances|tune|snapshot|workholding-multifidelity> [--rpm 6000] [--target-grade G2_5] [--out <out.hcad>] [--count 6] [--dia 5] [--bcd 95] [--depth 25] [--material <mat>] [--param K=V] [--dry-run] [--json]\n  \
           featureworks <file.hcad|.hcproj|.step|.iges|.brep|.stl>\n  \
           cam <file.hcad|.hcproj> [--controller fanuc|siemens_840d|heidenhain] [--out <file.nc|.mpf|.h>] [--stock-allow 2.0] [--stepdown 6.0] [--adaptive-trochoidal]\n  \
           fem <file.hcad|.hcproj> [--mesher auto|tet4|tet10|hex8] [--res 10] [--analysis-type static|thermal|buckling|thermomechanical] [--adaptive] [--fixed bottom] [--load top] [--fx 0] [--fy -5000] [--fz 0]\n  \
           modal <file.hcad|.hcproj> [--modes 4] [--mesher auto|tet4|tet10|hex8] [--res 8] [--fixed bottom] [--campbell] [--campbell-only] [--operating-rpm 8000] [--damping 0.02] [--anisotropy 1.0] [--unbalance 0]\n  \
           drawing <file.hcad|.hcproj> <out.svg|.pdf|.dxf> [--sheet A4|A3]\n  \
           heal <file.hcad|.hcproj|.step> [--out <out.hcad|.hcproj>]\n  \
           direct-edit <file.hcad|.hcproj> <delete_face|move_face|split_face|deep_heal> [--face ID] [--faces ID1,ID2] [--offset MM] [--plane right] [--plane-offset MM] [--angle DEG] [--name NAME] [--out <out.hcad|.hcproj>]\n  \
           batch <steps.json>  (JSON array of {{\"tool\": \"cad_...\", \"args\": {{...}}}})\n",
        env!("CARGO_PKG_VERSION")
    );
}

fn main() -> ExitCode {
    let raw_args: Vec<String> = std::env::args().skip(1).collect();
    if raw_args.is_empty() {
        print_usage();
        return ExitCode::SUCCESS;
    }
    let (args, ws_root) = match extract_global_flags(&raw_args) {
        Ok(pair) => pair,
        Err(err_res) => return print_result(&err_res),
    };
    if args.is_empty() {
        print_usage();
        return ExitCode::FAILURE;
    }
    if args[0] == "--help" || args[0] == "-h" {
        print_usage();
        return ExitCode::SUCCESS;
    }
    if args[0] == "--version" || args[0] == "-V" {
        println!("hainbuch-cli {}", env!("CARGO_PKG_VERSION"));
        return ExitCode::SUCCESS;
    }

    match args[0].as_str() {
        "new" => {
            let Some(out_path) = args.get(1) else {
                eprintln!("Usage: hainbuch-cli new <out.hcad|.hcproj>");
                return ExitCode::FAILURE;
            };
            let mut sess = new_cli_session(ws_root);
            let mut new_args = json!({
                "template": flag_val(&args, "--template").unwrap_or("empty"),
                "name": flag_val(&args, "--name").unwrap_or("Part1"),
            });
            if let Some(m) = flag_val(&args, "--material") {
                new_args["material"] = json!(m);
            }
            let r1 = sess.call_tool("cad_new_part", &new_args);
            if r1.is_error {
                return print_result(&r1);
            }
            let r2 = sess.call_tool("cad_save", &json!({ "path": out_path }));
            print_result(&r2)
        }
        "inspect" => {
            let Some(path) = args.get(1) else {
                eprintln!("Usage: hainbuch-cli inspect <file.hcad|.hcproj> [--balancing-rpm RPM] [--axis X|Y|Z] [--balancing-grade G2.5] [--gdt]");
                return ExitCode::FAILURE;
            };
            let bal_rpm = match parse_f64_flag(&args, "--balancing-rpm") {
                Ok(v) => v,
                Err(e) => return print_result(&e),
            };
            match open_session(path, ws_root) {
                Ok(mut s) => {
                    let mut st = s.call_tool("cad_get_state", &json!({}));
                    if !st.is_error {
                        if let Some(rpm) = bal_rpm {
                            let mut m_args = json!({
                                "mode": "mass_inertia_balancing",
                                "rpm": rpm,
                            });
                            if let Some(ax) = flag_val(&args, "--axis") {
                                m_args["axis"] = json!(ax);
                            }
                            if let Some(gr) = flag_val(&args, "--balancing-grade") {
                                m_args["target_grade"] = json!(gr);
                            }
                            let bal_res = s.call_tool("cad_measure", &m_args);
                            if bal_res.is_error {
                                return print_result(&bal_res);
                            }
                            if let Some(obj) = st.payload.as_object_mut() {
                                obj.insert(
                                    "balancing_iso1940".into(),
                                    bal_res.payload["balancing_iso1940"].clone(),
                                );
                            }
                        }
                        if has_flag(&args, "--gdt") {
                            let gdt_res =
                                s.call_tool("cad_measure", &json!({ "mode": "gdt_runout" }));
                            if gdt_res.is_error {
                                return print_result(&gdt_res);
                            }
                            if let Some(obj) = st.payload.as_object_mut() {
                                obj.insert("gdt_metrology".into(), gdt_res.payload);
                            }
                        }
                    }
                    print_result(&st)
                }
                Err(e) => print_result(&e),
            }
        }
        "topology" => {
            let Some(path) = args.get(1) else {
                eprintln!("Usage: hainbuch-cli topology <file.hcad|.hcproj>");
                return ExitCode::FAILURE;
            };
            let kind = if has_flag(&args, "--faces") {
                "faces"
            } else if has_flag(&args, "--edges") {
                "edges"
            } else {
                "both"
            };
            match open_session(path, ws_root) {
                Ok(mut s) => print_result(&s.call_tool(
                    "cad_inspect_topology",
                    &json!({
                        "kind": kind,
                        "planar_only": has_flag(&args, "--planar"),
                        "cylindrical_only": has_flag(&args, "--cylindrical"),
                        "circular_only": has_flag(&args, "--circular"),
                    }),
                )),
                Err(e) => print_result(&e),
            }
        }
        "render" => {
            let (Some(path), Some(out_png)) = (args.get(1), args.get(2)) else {
                eprintln!(
                    "Usage: hainbuch-cli render <file.hcad|.hcproj> <out.png> [--preset quad]"
                );
                return ExitCode::FAILURE;
            };
            let preset = flag_val(&args, "--preset").unwrap_or("quad");
            let width: u64 = match parse_u64_flag(&args, "--width") {
                Ok(v) => v.unwrap_or(960),
                Err(e) => return print_result(&e),
            };
            let height: u64 = match parse_u64_flag(&args, "--height") {
                Ok(v) => v.unwrap_or(720),
                Err(e) => return print_result(&e),
            };
            let ssaa = !has_flag(&args, "--no-ssaa");
            let annotate_ids = has_flag(&args, "--annotate-ids");
            match open_session(path, ws_root) {
                Ok(mut s) => print_result(&s.call_tool(
                    "cad_render_views",
                    &json!({
                        "preset": preset,
                        "width": width,
                        "height": height,
                        "ssaa": ssaa,
                        "annotate_ids": annotate_ids,
                        "output_path": out_png,
                    }),
                )),
                Err(e) => print_result(&e),
            }
        }
        "dfm" => {
            let Some(path) = args.get(1) else {
                eprintln!("Usage: hainbuch-cli dfm <file.hcad|.hcproj> [--stock-allow 2.0] [--min-wall 1.5] [--min-fillet 0.5]");
                return ExitCode::FAILURE;
            };
            let stock_allow: f64 = match parse_f64_flag(&args, "--stock-allow") {
                Ok(v) => v.unwrap_or(2.0),
                Err(e) => return print_result(&e),
            };
            let min_wall: f64 = match parse_f64_flag(&args, "--min-wall") {
                Ok(v) => v.unwrap_or(1.5),
                Err(e) => return print_result(&e),
            };
            let min_fillet: f64 = match parse_f64_flag(&args, "--min-fillet") {
                Ok(v) => v.unwrap_or(0.5),
                Err(e) => return print_result(&e),
            };
            match open_session(path, ws_root) {
                Ok(mut s) => print_result(&s.call_tool(
                    "cad_dfm_check",
                    &json!({
                        "stock_allowance_mm": stock_allow,
                        "min_wall_mm": min_wall,
                        "min_fillet_mm": min_fillet,
                    }),
                )),
                Err(e) => print_result(&e),
            }
        }
        "featureworks" => {
            let Some(path) = args.get(1) else {
                eprintln!(
                    "Usage: hainbuch-cli featureworks <file.hcad|.hcproj|.step|.iges|.brep|.stl>"
                );
                return ExitCode::FAILURE;
            };
            match open_session(path, ws_root) {
                Ok(mut s) => print_result(&s.call_tool("cad_featureworks", &json!({}))),
                Err(e) => print_result(&e),
            }
        }
        "modal" => {
            let Some(path) = args.get(1) else {
                eprintln!("Usage: hainbuch-cli modal <file.hcad|.hcproj> [--modes 4] [--mesher auto|tet4|tet10|hex8] [--res 8] [--fixed bottom]");
                return ExitCode::FAILURE;
            };
            let modes: u64 = match parse_u64_flag(&args, "--modes") {
                Ok(v) => v.unwrap_or(4),
                Err(e) => return print_result(&e),
            };
            let res: u64 = match parse_u64_flag(&args, "--res") {
                Ok(v) => v.unwrap_or(8),
                Err(e) => return print_result(&e),
            };
            let op_rpm = match parse_f64_flag(&args, "--operating-rpm") {
                Ok(v) => v,
                Err(e) => return print_result(&e),
            };
            let damping = match parse_f64_flag(&args, "--damping") {
                Ok(v) => v,
                Err(e) => return print_result(&e),
            };
            let anisotropy = match parse_f64_flag(&args, "--anisotropy") {
                Ok(v) => v,
                Err(e) => return print_result(&e),
            };
            let unbalance = match parse_f64_flag(&args, "--unbalance") {
                Ok(v) => v,
                Err(e) => return print_result(&e),
            };
            let mut modal_args = json!({
                "num_modes": modes,
                "mesher": flag_val(&args, "--mesher").unwrap_or("auto"),
                "grid_resolution": res,
                "fixed_side": flag_val(&args, "--fixed").unwrap_or("bottom"),
                "include_campbell": has_flag(&args, "--campbell"),
                "campbell_only": has_flag(&args, "--campbell-only"),
            });
            if let Some(v) = op_rpm {
                modal_args["operating_rpm"] = json!(v);
            }
            if let Some(v) = damping {
                modal_args["bearing_damping_ratio"] = json!(v);
            }
            if let Some(v) = anisotropy {
                modal_args["bearing_anisotropy_ratio"] = json!(v);
            }
            if let Some(v) = unbalance {
                modal_args["residual_unbalance_g_mm"] = json!(v);
            }
            match open_session(path, ws_root) {
                Ok(mut s) => print_result(&s.call_tool("cad_modal_analysis", &modal_args)),
                Err(e) => print_result(&e),
            }
        }
        "cam" => {
            let Some(path) = args.get(1) else {
                eprintln!("Usage: hainbuch-cli cam <file.hcad|.hcproj> [--controller fanuc|siemens_840d|heidenhain] [--out <file>]");
                return ExitCode::FAILURE;
            };
            let controller = flag_val(&args, "--controller").unwrap_or("fanuc");
            let stock_allow: f64 = match parse_f64_flag(&args, "--stock-allow") {
                Ok(v) => v.unwrap_or(2.0),
                Err(e) => return print_result(&e),
            };
            let stepdown: f64 = match parse_f64_flag(&args, "--stepdown") {
                Ok(v) => v.unwrap_or(6.0),
                Err(e) => return print_result(&e),
            };
            let mut cam_args = json!({
                "controller": controller,
                "stock_allowance_mm": stock_allow,
                "stepdown_mm": stepdown,
                "enable_adaptive_trochoidal": has_flag(&args, "--adaptive-trochoidal"),
            });
            if let Some(out_nc) = flag_val(&args, "--out") {
                cam_args["output_path"] = json!(out_nc);
            }
            match open_session(path, ws_root) {
                Ok(mut s) => print_result(&s.call_tool("cad_cam_generate", &cam_args)),
                Err(e) => print_result(&e),
            }
        }
        "export" => {
            let (Some(path), Some(out_file)) = (args.get(1), args.get(2)) else {
                eprintln!("Usage: hainbuch-cli export <file.hcad|.hcproj> <out.step|.iges|.stl|.3mf|.brep|.obj|.gltf> [--ap242] [--deflection MM]");
                return ExitCode::FAILURE;
            };
            let defl = match parse_f64_flag(&args, "--deflection") {
                Ok(v) => v,
                Err(e) => return print_result(&e),
            };
            let is_ap242 = args.iter().any(|a| a == "--ap242");
            let mut exp_args = if is_ap242 {
                json!({ "output_path": out_file, "format": "step_ap242" })
            } else {
                json!({ "output_path": out_file })
            };
            if let Some(d) = defl {
                exp_args["deflection_mm"] = json!(d);
            }
            match open_session(path, ws_root) {
                Ok(mut s) => print_result(&s.call_tool("cad_export", &exp_args)),
                Err(e) => print_result(&e),
            }
        }
        "fem" => {
            let Some(path) = args.get(1) else {
                eprintln!("Usage: hainbuch-cli fem <file.hcad|.hcproj>");
                return ExitCode::FAILURE;
            };
            let res: u64 = match parse_u64_flag(&args, "--res") {
                Ok(v) => v.unwrap_or(10),
                Err(e) => return print_result(&e),
            };
            let fx: f64 = match parse_f64_flag(&args, "--fx") {
                Ok(v) => v.unwrap_or(0.0),
                Err(e) => return print_result(&e),
            };
            let fy: f64 = match parse_f64_flag(&args, "--fy") {
                Ok(v) => v.unwrap_or(-5000.0),
                Err(e) => return print_result(&e),
            };
            let fz: f64 = match parse_f64_flag(&args, "--fz") {
                Ok(v) => v.unwrap_or(0.0),
                Err(e) => return print_result(&e),
            };
            let mut fem_args = json!({
                "mesher": flag_val(&args, "--mesher").unwrap_or("auto"),
                "grid_resolution": res,
                "fixed_side": flag_val(&args, "--fixed").unwrap_or("bottom"),
                "load_side": flag_val(&args, "--load").unwrap_or("top"),
                "force_n": [fx, fy, fz],
                "adaptive_convergence": has_flag(&args, "--adaptive"),
            });
            if let Some(at) = flag_val(&args, "--analysis-type") {
                fem_args["analysis_type"] = json!(at);
            }
            match open_session(path, ws_root) {
                Ok(mut s) => print_result(&s.call_tool("cad_run_fem", &fem_args)),
                Err(e) => print_result(&e),
            }
        }
        "drawing" => {
            let (Some(path), Some(out_file)) = (args.get(1), args.get(2)) else {
                eprintln!("Usage: hainbuch-cli drawing <file.hcad|.hcproj> <out.svg|.pdf|.dxf>");
                return ExitCode::FAILURE;
            };
            let ext = std::path::Path::new(out_file)
                .extension()
                .and_then(|s| s.to_str())
                .unwrap_or("svg")
                .to_ascii_lowercase();
            match open_session(path, ws_root) {
                Ok(mut s) => print_result(&s.call_tool(
                    "cad_generate_drawing",
                    &json!({
                        "format": ext,
                        "output_path": out_file,
                        "sheet_size": flag_val(&args, "--sheet").unwrap_or("A4"),
                    }),
                )),
                Err(e) => print_result(&e),
            }
        }
        "heal" => {
            let Some(path) = args.get(1) else {
                eprintln!(
                    "Usage: hainbuch-cli heal <file.hcad|.hcproj|.step> [--out <out.hcad|.hcproj>]"
                );
                return ExitCode::FAILURE;
            };
            match open_session(path, ws_root) {
                Ok(mut s) => {
                    let res = s.call_tool("cad_direct_edit", &json!({ "action": "deep_heal" }));
                    if res.is_error {
                        return print_result(&res);
                    }
                    if let Some(out_path) = flag_val(&args, "--out") {
                        let save_res = s.call_tool("cad_save", &json!({ "path": out_path }));
                        if save_res.is_error {
                            return print_result(&save_res);
                        }
                    }
                    print_result(&res)
                }
                Err(e) => print_result(&e),
            }
        }
        "direct-edit" => {
            let (Some(path), Some(action)) = (args.get(1), args.get(2)) else {
                eprintln!(
                    "Usage: hainbuch-cli direct-edit <file.hcad|.hcproj> <delete_face|move_face|split_face|deep_heal> [--face ID] [--faces ID1,ID2] [--offset MM] [--plane right] [--plane-offset MM] [--angle DEG] [--name NAME] [--out <out.hcad|.hcproj>]"
                );
                return ExitCode::FAILURE;
            };
            let mut de_args = json!({ "action": action });
            match parse_u64_flag(&args, "--face") {
                Ok(Some(fid)) => de_args["face_id"] = json!(fid),
                Ok(None) => {}
                Err(e) => return print_result(&e),
            }
            if let Some(fids_str) = flag_val(&args, "--faces") {
                let mut ids: Vec<u64> = Vec::new();
                for tok in fids_str.split(',') {
                    let t = tok.trim();
                    if t.is_empty() {
                        continue;
                    }
                    match t.parse::<u64>() {
                        Ok(id) => ids.push(id),
                        Err(_) => {
                            return print_result(&ToolResult::err(
                                format!("Invalid integer face ID '{t}' in --faces '{fids_str}'"),
                                json!({ "flag": "--faces", "value": fids_str }),
                            ));
                        }
                    }
                }
                de_args["face_ids"] = json!(ids);
            }
            match parse_f64_flag(&args, "--offset") {
                Ok(Some(off)) => de_args["offset_mm"] = json!(off),
                Ok(None) => {}
                Err(e) => return print_result(&e),
            }
            if let Some(plane) = flag_val(&args, "--plane") {
                de_args["plane"] = json!(plane);
            }
            match parse_f64_flag(&args, "--plane-offset") {
                Ok(Some(poff)) => de_args["plane_offset_mm"] = json!(poff),
                Ok(None) => {}
                Err(e) => return print_result(&e),
            }
            match parse_f64_flag(&args, "--angle") {
                Ok(Some(ang)) => de_args["angle_deg"] = json!(ang),
                Ok(None) => {}
                Err(e) => return print_result(&e),
            }
            if let Some(name) = flag_val(&args, "--name") {
                de_args["name"] = json!(name);
            }
            match open_session(path, ws_root) {
                Ok(mut s) => {
                    let res = s.call_tool("cad_direct_edit", &de_args);
                    if res.is_error {
                        return print_result(&res);
                    }
                    if let Some(out_path) = flag_val(&args, "--out") {
                        let save_res = s.call_tool("cad_save", &json!({ "path": out_path }));
                        if save_res.is_error {
                            return print_result(&save_res);
                        }
                    }
                    print_result(&res)
                }
                Err(e) => print_result(&e),
            }
        }
        "batch" => {
            let Some(script_path) = args.get(1) else {
                eprintln!("Usage: hainbuch-cli batch <steps.json>");
                return ExitCode::FAILURE;
            };
            let summary = run_batch_command(script_path, &args, ws_root);
            print_result(&summary)
        }
        "verify" => {
            let Some(file) = args.get(1) else {
                eprintln!("Usage: hainbuch-cli verify <file.hcad|.hcproj> [--step-roundtrip] [--min-wall 1.0] [--target-vol MM3] [--vol-tol-pct 1.0] [--min-mass-kg KG] [--max-mass-kg KG] [--balancing-rpm RPM] [--balancing-grade G2_5] [--no-watertight-mesh] [--max-mesh-vol-err-pct PCT] [--no-gdt] [--workspace-root DIR]");
                return ExitCode::FAILURE;
            };
            let min_wall = match parse_f64_flag(&args, "--min-wall") {
                Ok(v) => v,
                Err(e) => return print_result(&e),
            };
            let target_vol = match parse_f64_flag(&args, "--target-vol") {
                Ok(v) => v,
                Err(e) => return print_result(&e),
            };
            let vol_tol = match parse_f64_flag(&args, "--vol-tol-pct") {
                Ok(v) => v,
                Err(e) => return print_result(&e),
            };
            let min_mass = match parse_f64_flag(&args, "--min-mass-kg") {
                Ok(v) => v,
                Err(e) => return print_result(&e),
            };
            let max_mass = match parse_f64_flag(&args, "--max-mass-kg") {
                Ok(v) => v,
                Err(e) => return print_result(&e),
            };
            let balancing_rpm = match parse_f64_flag(&args, "--balancing-rpm") {
                Ok(v) => v,
                Err(e) => return print_result(&e),
            };
            let max_mesh_vol_err = match parse_f64_flag(&args, "--max-mesh-vol-err-pct") {
                Ok(v) => v,
                Err(e) => return print_result(&e),
            };
            let mut sess = match open_session(file, ws_root) {
                Ok(s) => s,
                Err(e) => return print_result(&e),
            };
            let mut v_args = json!({
                "verify_step_roundtrip": has_flag(&args, "--step-roundtrip"),
                "require_watertight_mesh": !has_flag(&args, "--no-watertight-mesh"),
                "verify_pmi_gdt": !has_flag(&args, "--no-gdt"),
            });
            if let Some(mw) = min_wall {
                v_args["min_wall_thickness_mm"] = json!(mw);
            }
            if let Some(tv) = target_vol {
                v_args["target_volume_mm3"] = json!(tv);
            }
            if let Some(vt) = vol_tol {
                v_args["volume_tolerance_pct"] = json!(vt);
            }
            if let Some(mm) = min_mass {
                v_args["min_mass_kg"] = json!(mm);
            }
            if let Some(mm) = max_mass {
                v_args["max_mass_kg"] = json!(mm);
            }
            if let Some(rpm) = balancing_rpm {
                v_args["balancing_rpm"] = json!(rpm);
            }
            if let Some(grade) = flag_val(&args, "--balancing-grade") {
                v_args["target_balancing_grade"] = json!(grade);
            }
            if let Some(me) = max_mesh_vol_err {
                v_args["max_mesh_volume_error_pct"] = json!(me);
            }
            if has_flag(&args, "--evidence-graph") {
                v_args["build_evidence_graph"] = json!(true);
            }
            if let Some(vp) = flag_val(&args, "--validation-policy") {
                v_args["validation_policy"] = json!(vp);
            }
            if let Some(kid) = flag_val(&args, "--hmac-key-id") {
                v_args["hmac_key_id"] = json!(kid);
            }
            if let Some(senv) = flag_val(&args, "--hmac-secret-env") {
                v_args["hmac_secret_env"] = json!(senv);
            }
            if let Some(sc_raw) = flag_val(&args, "--coupled-scenario") {
                let sc_json_str = if sc_raw.trim_start().starts_with('{') {
                    sc_raw.to_string()
                } else {
                    let resolved = match sess.resolve_sandboxed_path(sc_raw) {
                        Ok(p) => p,
                        Err(e) => {
                            return print_result(&ToolResult::err(
                                e,
                                json!({ "coupled_scenario": sc_raw }),
                            ));
                        }
                    };
                    match std::fs::read_to_string(&resolved) {
                        Ok(s) => s,
                        Err(e) => {
                            return print_result(&ToolResult::err(
                                format!("Failed to read coupled_scenario file '{sc_raw}': {e}"),
                                json!({ "coupled_scenario": sc_raw }),
                            ));
                        }
                    }
                };
                match serde_json::from_str::<Value>(&sc_json_str) {
                    Ok(v) => v_args["coupled_scenario"] = v,
                    Err(e) => {
                        return print_result(&ToolResult::err(
                            format!("Invalid coupled_scenario JSON: {e}"),
                            json!({}),
                        ));
                    }
                }
            }
            let res = sess.call_tool("cad_verify_engineering", &v_args);
            let exit_fail =
                res.is_error || res.payload.get("ok").and_then(|v| v.as_bool()) == Some(false);
            println!(
                "{}",
                serde_json::to_string_pretty(&res.payload).unwrap_or_else(|_| "{}".into())
            );
            if exit_fail {
                ExitCode::FAILURE
            } else {
                ExitCode::SUCCESS
            }
        }
        "tolerance-scan" => {
            let res = run_tolerance_scan_command(&args, ws_root);
            if res.is_error || has_flag(&args, "--json") {
                print_result(&res)
            } else {
                print_tolerance_scan_human(&res.payload);
                ExitCode::SUCCESS
            }
        }
        "openfoam" => {
            let res = run_openfoam_command(&args, ws_root);
            if res.is_error || has_flag(&args, "--json") {
                print_result(&res)
            } else {
                print_openfoam_human(&res.payload);
                ExitCode::SUCCESS
            }
        }
        "optimize" => {
            let res = run_optimize_command(&args, ws_root);
            if res.is_error || has_flag(&args, "--json") {
                print_result(&res)
            } else {
                print_optimize_human(&res.payload);
                ExitCode::SUCCESS
            }
        }
        other => {
            eprintln!("Unknown subcommand '{other}'. Run `hainbuch-cli --help`.");
            ExitCode::FAILURE
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn svec(items: &[&str]) -> Vec<String> {
        items.iter().map(|s| (*s).to_string()).collect()
    }

    #[test]
    fn cli_extract_global_flags_supports_space_and_equals_and_fails_closed() {
        let dir = std::env::temp_dir().join(format!(
            "hainbuch_cli_flags_test_{}_{}",
            std::process::id(),
            hainbuch_core::live_sync::now_unix_ms()
        ));
        std::fs::create_dir_all(&dir).unwrap();
        let dir_str = dir.to_string_lossy().to_string();
        let eq_flag = format!("--workspace-root={dir_str}");

        // 1. --workspace-root <dir> before or after subcommand
        let (filtered1, ws1) = extract_global_flags_with_env(
            &svec(&["--workspace-root", &dir_str, "batch", "a.json"]),
            None,
        )
        .expect("valid --workspace-root <dir>");
        assert_eq!(filtered1, svec(&["batch", "a.json"]));
        assert_eq!(ws1, Some(dir.clone()));

        // 2. --workspace-root=<dir> before or after subcommand
        let (filtered2, ws2) =
            extract_global_flags_with_env(&svec(&["batch", "a.json", &eq_flag]), None)
                .expect("valid --workspace-root=<dir>");
        assert_eq!(filtered2, svec(&["batch", "a.json"]));
        assert_eq!(ws2, Some(dir.clone()));

        // 3. Fail closed when --workspace-root is missing value, empty, followed by a flag, misspelled, or nonexistent
        for bad_args in [
            svec(&["inspect", "part.hcad", "--workspace-root"]),
            svec(&["--workspace-root"]),
            svec(&["inspect", "part.hcad", "--workspace-root="]),
            svec(&["inspect", "part.hcad", "--workspace-root=   "]),
            svec(&["topology", "part.hcad", "--workspace-root", "--planar"]),
            svec(&["inspect", "part.hcad", "--workspace-rot", &dir_str]),
            svec(&[
                "inspect",
                "part.hcad",
                &format!("--workspace-dir={dir_str}"),
            ]),
            svec(&["inspect", "part.hcad", "--workspace"]),
            svec(&[
                "inspect",
                "part.hcad",
                "--workspace-root=/definitely/nonexistent/hainbuch_ws_xyz",
            ]),
        ] {
            let res = extract_global_flags_with_env(&bad_args, None);
            assert!(
                res.is_err(),
                "expected fail-closed error for args {bad_args:?}, got {res:?}"
            );
        }

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn cli_batch_enforces_workspace_root_before_reading_script() {
        let base = std::env::temp_dir().join(format!(
            "hainbuch_cli_batch_sandbox_{}_{}",
            std::process::id(),
            hainbuch_core::live_sync::now_unix_ms()
        ));
        let ws = base.join("ws");
        let outside = base.join("outside");
        std::fs::create_dir_all(&ws).unwrap();
        std::fs::create_dir_all(&outside).unwrap();

        // Put non-JSON secret file outside workspace: if read_to_string ran before sandbox check,
        // it would fail with "Invalid batch JSON array" instead of a workspace sandbox rejection!
        let secret_file = outside.join("secret.json");
        std::fs::write(&secret_file, "NOT_VALID_JSON_SECRET_CONTENT").unwrap();

        let bad_rel = run_batch_command("../outside/secret.json", &[], Some(ws.clone()));
        assert!(bad_rel.is_error);
        let err_msg = bad_rel.payload["error"].as_str().unwrap_or("");
        assert!(
            err_msg.contains("workspace root"),
            "batch must reject outside script_path before reading file, got: {}",
            bad_rel.payload
        );
        assert!(!err_msg.contains("Invalid batch JSON"));

        #[cfg(unix)]
        {
            std::os::unix::fs::symlink(&secret_file, ws.join("escaped_batch.json")).unwrap();
            let bad_sym = run_batch_command("escaped_batch.json", &[], Some(ws.clone()));
            assert!(bad_sym.is_error);
            let sym_msg = bad_sym.payload["error"].as_str().unwrap_or("");
            assert!(
                sym_msg.contains("workspace root"),
                "batch must reject symlinked script_path escaping workspace root, got: {}",
                bad_sym.payload
            );
        }

        // Valid batch script inside workspace executes with workspace_root active
        let valid_script = ws.join("steps.json");
        std::fs::write(
            &valid_script,
            serde_json::to_string(&json!([
                { "tool": "cad_new_part", "args": { "name": "CliBatchPart", "template": "sample_flange" } },
                { "tool": "cad_save", "args": { "path": "saved_from_batch.hcad" } }
            ]))
            .unwrap(),
        )
        .unwrap();

        let ok_res = run_batch_command("steps.json", &[], Some(ws.clone()));
        assert!(
            !ok_res.is_error,
            "valid in-workspace batch failed: {}",
            ok_res.payload
        );
        assert!(ws.join("saved_from_batch.hcad").is_file());

        let _ = std::fs::remove_dir_all(&base);
    }

    #[test]
    fn cli_tolerance_scan_runs_and_enforces_workspace_sandbox() {
        let base = std::env::temp_dir().join(format!(
            "hainbuch_cli_tolscan_{}_{}",
            std::process::id(),
            hainbuch_core::live_sync::now_unix_ms()
        ));
        let ws = base.join("ws");
        std::fs::create_dir_all(&ws).unwrap();

        // 1. Default scan + CalculiX export inside workspace
        let ok_res = run_tolerance_scan_command(
            &svec(&[
                "tolerance-scan",
                "--rpm",
                "6000",
                "--draw-force",
                "40000",
                "--samples",
                "64",
                "--grid-res",
                "4",
                "--calculix-out",
                "chuck_deck.inp",
                "--json",
            ]),
            Some(ws.clone()),
        );
        assert!(
            !ok_res.is_error,
            "CLI tolerance-scan failed: {}",
            ok_res.payload
        );
        assert_eq!(ok_res.payload["mode"], "full");
        assert!(ok_res.payload["scan_report"]["items"]
            .as_array()
            .is_some_and(|a| a.len() == 6));
        assert!(ws.join("chuck_deck.inp").is_file());

        // 2. Reject path traversal on --calculix-out
        let bad_out = run_tolerance_scan_command(
            &svec(&[
                "tolerance-scan",
                "--calculix-out",
                "../escaped_deck.inp",
                "--json",
            ]),
            Some(ws.clone()),
        );
        assert!(
            bad_out.is_error,
            "path traversal on --calculix-out must fail"
        );
        assert!(!base.join("escaped_deck.inp").exists());

        // 3. Automatic multi-body export for .hcasm input
        let asm = hainbuch_core::assembly::AssemblyDocument::sample_hainbuch_chuck_assembly();
        let asm_path = ws.join("sample_chuck.hcasm");
        asm.save_to_file(&asm_path).unwrap();
        let mb_res = run_tolerance_scan_command(
            &svec(&[
                "tolerance-scan",
                "sample_chuck.hcasm",
                "--mode",
                "export_calculix",
                "--grid-res",
                "4",
                "--calculix-out",
                "asm_multibody.inp",
                "--json",
            ]),
            Some(ws.clone()),
        );
        assert!(
            !mb_res.is_error,
            "CLI multi-body export failed: {}",
            mb_res.payload
        );
        assert_eq!(mb_res.payload["multi_body_assembly"], true);
        assert_eq!(
            mb_res.payload["validation_errors"]
                .as_array()
                .map(|a| a.len()),
            Some(0),
            "multi-body deck must pass validation: {}",
            mb_res.payload
        );
        assert!(ws.join("asm_multibody.inp").is_file());

        // 4. Live --run-ccx solve (mandatory when HAINBUCH_REQUIRE_CCX=1; unmistakable optional skip notice otherwise)
        if hainbuch_core::tolerance_scan::resolve_calculix_for_test(
            "cli_tolerance_scan_runs_and_enforces_workspace_sandbox",
        )
        .unwrap_or_else(|e| panic!("{e}"))
        .is_some()
        {
            let ccx_res = run_tolerance_scan_command(
                &svec(&[
                    "tolerance-scan",
                    "--run-ccx",
                    "--grid-res",
                    "4",
                    "--samples",
                    "32",
                    "--calculix-out",
                    "live_solve.inp",
                    "--json",
                ]),
                Some(ws.clone()),
            );
            assert!(
                !ccx_res.is_error,
                "CLI tolerance-scan --run-ccx failed: {}",
                ccx_res.payload
            );
            assert_eq!(ccx_res.payload["solve_result"]["converged"], true);
            assert_eq!(ccx_res.payload["solve_result"]["exit_code"], 0);
        }

        let _ = std::fs::remove_dir_all(&base);
    }

    #[test]
    fn cli_openfoam_and_optimize_subcommands_run_and_enforce_sandbox() {
        let base = std::env::temp_dir().join(format!(
            "hainbuch_cli_v13_{}_{}",
            std::process::id(),
            hainbuch_core::live_sync::now_unix_ms()
        ));
        let ws = base.join("ws");
        std::fs::create_dir_all(&ws).unwrap();

        let part = hainbuch_core::PartDocument::sample_hainbuch_flange();
        let part_path = ws.join("flange.hcad");
        part.save_to_file(&part_path).unwrap();

        // 1. openfoam analyze
        let cfd_an = run_openfoam_command(
            &svec(&[
                "openfoam",
                "flange.hcad",
                "--fluid",
                "emulsion",
                "--pressure",
                "40",
                "--rpm",
                "6000",
                "--gap-um",
                "5",
                "--json",
            ]),
            Some(ws.clone()),
        );
        assert!(
            !cfd_an.is_error,
            "CLI openfoam analyze failed: {}",
            cfd_an.payload
        );
        assert!(cfd_an.payload["jet_velocity_m_s"].as_f64().unwrap_or(0.0) > 10.0);

        // 2. openfoam --export-dir inside workspace + traversal rejection
        let cfd_exp = run_openfoam_command(
            &svec(&[
                "openfoam",
                "flange.hcad",
                "--export-dir",
                "cfd_case",
                "--json",
            ]),
            Some(ws.clone()),
        );
        assert!(
            !cfd_exp.is_error,
            "CLI openfoam export failed: {}",
            cfd_exp.payload
        );
        assert!(ws.join("cfd_case/Allrun").is_file());
        assert!(ws.join("cfd_case/system/controlDict").is_file());

        let cfd_bad = run_openfoam_command(
            &svec(&[
                "openfoam",
                "flange.hcad",
                "--export-dir",
                "../escaped_cfd",
                "--json",
            ]),
            Some(ws.clone()),
        );
        assert!(
            cfd_bad.is_error,
            "CLI openfoam --export-dir path traversal must fail"
        );
        assert!(!base.join("escaped_cfd").exists());

        // 3. optimize add-kss + save --out inside workspace + traversal rejection
        let opt_kss = run_optimize_command(
            &svec(&[
                "optimize",
                "flange.hcad",
                "add-kss",
                "--count",
                "6",
                "--dia",
                "5",
                "--bcd",
                "50",
                "--depth",
                "12",
                "--out",
                "flange_kss.hcad",
                "--json",
            ]),
            Some(ws.clone()),
        );
        assert!(
            !opt_kss.is_error,
            "CLI optimize add-kss failed: {}",
            opt_kss.payload
        );
        assert_eq!(opt_kss.payload["applied"], true);
        assert!(ws.join("flange_kss.hcad").is_file());

        // 4. optimize apply-tolerances & tune
        let opt_tol = run_optimize_command(
            &svec(&[
                "optimize",
                "flange.hcad",
                "apply-tolerances",
                "--rpm",
                "6000",
                "--json",
            ]),
            Some(ws.clone()),
        );
        assert!(
            !opt_tol.is_error,
            "CLI optimize apply-tolerances failed: {}",
            opt_tol.payload
        );
        assert_eq!(opt_tol.payload["applied"], true);

        let opt_tune = run_optimize_command(
            &svec(&[
                "optimize",
                "flange.hcad",
                "tune",
                "--material",
                "Ti6Al4V",
                "--param",
                "kss_pressure=60",
                "--out",
                "flange_ti.hcad",
                "--json",
            ]),
            Some(ws.clone()),
        );
        assert!(
            !opt_tune.is_error,
            "CLI optimize tune failed: {}",
            opt_tune.payload
        );
        assert_eq!(opt_tune.payload["applied"], true);
        assert!(ws.join("flange_ti.hcad").is_file());

        let opt_bad = run_optimize_command(
            &svec(&[
                "optimize",
                "flange.hcad",
                "apply-tolerances",
                "--out",
                "../escaped_opt.hcad",
                "--json",
            ]),
            Some(ws.clone()),
        );
        assert!(opt_bad.is_error, "CLI optimize --out traversal must fail");
        assert!(!base.join("escaped_opt.hcad").exists());

        let _ = std::fs::remove_dir_all(&base);
    }
}
