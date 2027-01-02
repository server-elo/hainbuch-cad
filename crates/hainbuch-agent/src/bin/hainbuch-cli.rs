#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]
//! `hainbuch-cli`: Headless, deterministic `--json` CLI for AI agents, shell automation, and CI.
//!
//! Commands:
//!   hainbuch-cli new <out.hcad|.hcproj> [--template empty|sample_flange] [--name NAME] [--material MAT]
//!   hainbuch-cli inspect <file.hcad|.hcproj|.hcasm|.step|.iges|.stl|.brep> [--material MAT] [--balancing-rpm RPM] [--axis X|Y|Z] [--balancing-grade G2.5] [--gdt]
//!   hainbuch-cli topology <file.hcad|.hcproj> [--faces|--edges] [--planar] [--cylindrical]
//!   hainbuch-cli render <file.hcad|.hcproj> <out.png> [--preset quad|iso|front|top|right|section_z|section_x] [--width 960] [--height 720] [--annotate-ids] [--no-ssaa]
//!   hainbuch-cli export <file.hcad|.hcproj|.hcasm|.step|.iges|.stl|.brep> <out.step|.iges|.stl|.3mf|.brep|.obj|.gltf> [--format FMT] [--ap242] [--material MAT] [--deflection MM]
//!   hainbuch-cli assembly <file.hcasm> [--set-material COMP_ID=MAT]... [--export-step OUT.step] [--export-stl OUT.stl] [--export-bom-csv OUT.csv] [--export-bom-json OUT.json] [--export-mass-report OUT.json] [--export-urdf OUT.urdf] [--save OUT.hcasm] [--lightweight] [--report-only] [--run-nbody-contact] [--contact-mode bonded|frictionless|frictional] [--friction-mu 0.2] [--grid-res 5] [--fixed-body 0] [--loaded-body 1] [--fx 0 --fy -10000 --fz 0] [--pretension 0]
//!   hainbuch-cli solver-info [--json] [--refresh-probe]
//!   hainbuch-cli dfm <file.hcad|.hcproj> [--stock-allow 2.0] [--min-wall 1.5] [--min-fillet 0.5] [--report-only]
//!   hainbuch-cli verify <file.hcad|.hcproj|.step|.iges|.stl|.brep> [--material MAT] [--step-roundtrip] [--min-wall 1.0] [--target-vol MM3] [--vol-tol-pct 1.0] [--min-mass-kg KG] [--max-mass-kg KG] [--balancing-rpm RPM] [--balancing-grade G2_5] [--evidence-graph] [--validation-policy concept_design|industrial_release|safety_critical_production|digital_twin_release] [--coupled-scenario FILE_OR_JSON] [--hmac-key-id ID] [--hmac-secret-env VAR] [--no-watertight-mesh] [--max-mesh-vol-err-pct PCT] [--no-gdt]
//!   hainbuch-cli tolerance-scan <file.hcad|file.hcproj|file.hcasm> [--mode scan|defeature_preview|export_calculix|run_calculix|full|clamping_curve|monte_carlo_3d] [--rpm 6000] [--draw-force 40000] [--target-runout 10] [--samples 128] [--seed 0] [--calculix-out out.inp] [--run-ccx] [--single-body] [--timeout 120] [--grid-res 8] [--no-defeature] [--json]
//!   hainbuch-cli openfoam <file.hcad|.hcproj|.step> [--fluid emulsion|oil|air] [--pressure 40] [--rpm 6000] [--gap-um 5] [--seal-len 18] [--bore-count N] [--bore-dia MM] [--bore-len MM] [--bore-roughness-um 3.2] [--confirm-passage-face ID]... [--expected-brep-sha256 SHA256] [--confirmed-by NAME] [--export-dir <dir>] [--run-solver] [--screening-only] [--report-only] [--timeout 300] [--no-defeature] [--json]
//!   hainbuch-cli optimize <file.hcad|.hcproj> <auto-balance|add-kss|apply-tolerances|tune|snapshot|workholding-multifidelity> [--rpm 6000] [--axis Y] [--target-grade G2_5] [--out <out.hcad>] [--count 6] [--dia 5] [--bcd 95] [--depth 25] [--seed 0] [--confirm-spec SPEC_ID] [--material <mat>] [--param K=V] [--dry-run] [--json]
//!   hainbuch-cli featureworks <file.hcad|.hcproj|.step|.iges|.brep|.stl>
//!   hainbuch-cli cam <file.hcad|.hcproj> [--controller fanuc|siemens_840d|heidenhain] [--out <file.nc|.mpf|.h>] [--stock-allow 2.0] [--stepdown 6.0] [--adaptive-trochoidal]
//!   hainbuch-cli fem <file.hcad|.hcproj> [--mesher auto|tet4|tet10|hex8] [--res 10] [--analysis-type static|thermal|buckling|thermomechanical] [--adaptive] [--fixed bottom] [--load top] [--fx 0 --fy -5000 --fz 0]
//!   hainbuch-cli modal <file.hcad|.hcproj> [--modes 4] [--mesher auto|tet4|tet10|hex8] [--res 8] [--fixed bottom] [--campbell] [--campbell-only] [--operating-rpm 8000] [--damping 0.02] [--anisotropy 1.0] [--unbalance 0]
//!   hainbuch-cli drawing <file.hcad|.hcproj|.hcasm> <out.svg|.pdf|.dxf> [--sheet A4|A3]
//!   hainbuch-cli heal <file.hcad|.hcproj|.step> [--out <out.hcad|.hcproj>]
//!   hainbuch-cli direct-edit <file.hcad|.hcproj> <delete_face|move_face|split_face|deep_heal> [--face ID] [--faces ID1,ID2] [--offset MM] [--plane right] [--plane-offset MM] [--angle DEG] [--name NAME] [--out <out.hcad|.hcproj>]
//!   hainbuch-cli batch <script.json> [--continue-on-error]
//!       Executes a JSON array of `{ "tool": "cad_...", "args": { ... } }` steps in one session!
//!
//! Global options (accepted before or after subcommand):
//!   --workspace-root <DIR> | --workspace-root=<DIR>
//!   --help | -h | --version | -V

use hainbuch_agent::{AgentSession, RenderViewPreset, ToolResult};
use hainbuch_core::fem::{
    resolve_gmsh_solver_report, resolve_gmsh_solver_report_uncached,
    validate_opt_fem_grid_resolution, validate_opt_modal_num_modes, BoundarySide, FemMesherKind,
};
use hainbuch_core::threads::lookup_thread_spec;
use hainbuch_core::tolerance_scan::{
    detect_calculix_solver_verified, refresh_calculix_solver_verified,
};
use hainbuch_core::verify::OverallEngineeringVerdict;
use hainbuch_core::FeatureKind;
use serde_json::{json, Value};
use std::collections::{BTreeMap, HashMap, HashSet};
use std::io::IsTerminal;
use std::path::{Path, PathBuf};
use std::process::ExitCode;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum CliOutputMode {
    Human,
    Json,
}

#[derive(Debug, Clone)]
struct GlobalCliOptions {
    workspace_root: Option<PathBuf>,
    output_mode: CliOutputMode,
    explicit_output_override: bool,
}

#[derive(Debug)]
enum GlobalFlagError {
    Standard(ToolResult),
    UsageConflict(ToolResult),
}

fn resolve_cli_output_mode(
    cli_json: bool,
    cli_human: bool,
    env_fmt: Option<&str>,
    stdout_is_tty: bool,
) -> Result<CliOutputMode, String> {
    if cli_json && cli_human {
        return Err(
            "Konflikt: '--json' kann nicht gleichzeitig mit '--human', '--summary' oder '--short' verwendet werden."
                .to_string(),
        );
    }
    if cli_json {
        return Ok(CliOutputMode::Json);
    }
    if cli_human {
        return Ok(CliOutputMode::Human);
    }
    if let Some(raw) = env_fmt {
        let norm = raw.trim().to_ascii_lowercase();
        if !norm.is_empty() {
            return match norm.as_str() {
                "human" | "summary" | "short" => Ok(CliOutputMode::Human),
                "json" => Ok(CliOutputMode::Json),
                _ => Err(format!(
                    "Ungueltiger Wert '{raw}' fuer HAINBUCH_CLI_FORMAT (erwartet: human | summary | short | json)."
                )),
            };
        }
    }
    if stdout_is_tty {
        Ok(CliOutputMode::Human)
    } else {
        Ok(CliOutputMode::Json)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ValueDomain {
    General,
    Numeric,
    AxisOrSide,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum FlagKind {
    Bool,
    Value {
        repeatable: bool,
        domain: ValueDomain,
    },
}

#[derive(Debug, Clone, Copy)]
struct FlagSpec {
    name: &'static str,
    kind: FlagKind,
}

impl FlagSpec {
    const fn bool(name: &'static str) -> Self {
        Self {
            name,
            kind: FlagKind::Bool,
        }
    }

    const fn val(name: &'static str) -> Self {
        Self {
            name,
            kind: FlagKind::Value {
                repeatable: false,
                domain: ValueDomain::General,
            },
        }
    }

    const fn num(name: &'static str) -> Self {
        Self {
            name,
            kind: FlagKind::Value {
                repeatable: false,
                domain: ValueDomain::Numeric,
            },
        }
    }

    const fn axis_or_side(name: &'static str) -> Self {
        Self {
            name,
            kind: FlagKind::Value {
                repeatable: false,
                domain: ValueDomain::AxisOrSide,
            },
        }
    }

    const fn repeatable_val(name: &'static str) -> Self {
        Self {
            name,
            kind: FlagKind::Value {
                repeatable: true,
                domain: ValueDomain::General,
            },
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct CommandSpec {
    name: &'static str,
    usage: &'static str,
    min_positionals: usize,
    max_positionals: usize,
    flags: &'static [FlagSpec],
}

#[derive(Debug, Clone)]
struct ParsedArgs {
    positionals: Vec<String>,
    bools: HashSet<String>,
    values: HashMap<String, Vec<String>>,
}

#[derive(Debug, Clone)]
enum ParseOutcome {
    Help,
    Parsed(ParsedArgs),
}

impl ParsedArgs {
    fn has(&self, flag: &str) -> bool {
        self.bools.contains(flag)
    }

    fn val(&self, flag: &str) -> Option<&str> {
        self.values
            .get(flag)
            .and_then(|v| v.first())
            .map(String::as_str)
    }

    fn vals(&self, flag: &str) -> &[String] {
        self.values.get(flag).map(Vec::as_slice).unwrap_or(&[])
    }

    fn f64(&self, flag: &str) -> Result<Option<f64>, ToolResult> {
        let Some(raw) = self.val(flag) else {
            return Ok(None);
        };
        match raw.trim().parse::<f64>() {
            Ok(v) if v.is_finite() => Ok(Some(v)),
            _ => Err(ToolResult::err(
                format!("Invalid numeric value '{raw}' for flag '{flag}'"),
                json!({ "flag": flag, "value": raw }),
            )),
        }
    }

    fn f64_non_negative(&self, flag: &str) -> Result<Option<f64>, ToolResult> {
        let Some(v) = self.f64(flag)? else {
            return Ok(None);
        };
        if v < 0.0 {
            return Err(ToolResult::err(
                format!("Flag '{flag}' must be >= 0 (got {v})"),
                json!({ "flag": flag, "value": v }),
            ));
        }
        Ok(Some(v))
    }

    fn f64_positive(&self, flag: &str) -> Result<Option<f64>, ToolResult> {
        let Some(v) = self.f64(flag)? else {
            return Ok(None);
        };
        if v <= 0.0 {
            return Err(ToolResult::err(
                format!("Flag '{flag}' must be > 0 (got {v})"),
                json!({ "flag": flag, "value": v }),
            ));
        }
        Ok(Some(v))
    }

    fn u64(&self, flag: &str) -> Result<Option<u64>, ToolResult> {
        let Some(raw) = self.val(flag) else {
            return Ok(None);
        };
        match raw.trim().parse::<u64>() {
            Ok(v) => Ok(Some(v)),
            _ => Err(ToolResult::err(
                format!("Invalid integer value '{raw}' for flag '{flag}'"),
                json!({ "flag": flag, "value": raw }),
            )),
        }
    }

    fn u64_positive(&self, flag: &str) -> Result<Option<u64>, ToolResult> {
        let Some(v) = self.u64(flag)? else {
            return Ok(None);
        };
        if v == 0 {
            return Err(ToolResult::err(
                format!("Flag '{flag}' must be >= 1 (got 0)"),
                json!({ "flag": flag, "value": 0 }),
            ));
        }
        Ok(Some(v))
    }
}

fn is_missing_value_token(next: &str, domain: ValueDomain) -> bool {
    if next.is_empty() {
        return true;
    }
    if matches!(next, "--" | "--help" | "-h" | "--version" | "-V") {
        return true;
    }
    if next.starts_with("--") {
        return true;
    }
    if next.starts_with('-') && next.len() > 1 {
        return match domain {
            ValueDomain::Numeric => next.trim().parse::<f64>().is_err(),
            ValueDomain::AxisOrSide => !matches!(
                next.trim().to_ascii_lowercase().as_str(),
                "-x" | "-y" | "-z"
            ),
            ValueDomain::General => true,
        };
    }
    false
}

fn parse_command_args(spec: &CommandSpec, tokens: &[String]) -> Result<ParseOutcome, ToolResult> {
    let mut positionals: Vec<String> = Vec::new();
    let mut bools: HashSet<String> = HashSet::new();
    let mut values: HashMap<String, Vec<String>> = HashMap::new();
    let mut help_seen = false;
    let mut end_of_flags = false;

    let mut i = 0;
    while i < tokens.len() {
        let tok = tokens[i].as_str();
        if end_of_flags {
            positionals.push(tokens[i].clone());
            i += 1;
            continue;
        }
        if tok == "--" {
            end_of_flags = true;
            i += 1;
            continue;
        }
        if tok == "--help" || tok == "-h" {
            if help_seen {
                return Err(ToolResult::err(
                    format!("Duplicate flag '{tok}' for command '{}'", spec.name),
                    json!({ "command": spec.name, "flag": tok }),
                ));
            }
            help_seen = true;
            i += 1;
            continue;
        }
        if tok.starts_with("--") {
            let (flag_name, inline_val) = match tok.split_once('=') {
                Some((k, v)) => (k, Some(v)),
                None => (tok, None),
            };
            let Some(fspec) = spec.flags.iter().find(|f| f.name == flag_name) else {
                return Err(ToolResult::err(
                    format!("Unknown flag '{flag_name}' for command '{}'", spec.name),
                    json!({
                        "command": spec.name,
                        "flag": flag_name,
                        "usage": spec.usage,
                    }),
                ));
            };
            match fspec.kind {
                FlagKind::Bool => {
                    if inline_val.is_some() {
                        return Err(ToolResult::err(
                            format!(
                                "Boolean flag '{flag_name}' does not accept a value (got '{tok}')"
                            ),
                            json!({ "command": spec.name, "flag": flag_name, "token": tok }),
                        ));
                    }
                    if !bools.insert(flag_name.to_string()) {
                        return Err(ToolResult::err(
                            format!("Duplicate flag '{flag_name}' for command '{}'", spec.name),
                            json!({ "command": spec.name, "flag": flag_name }),
                        ));
                    }
                    i += 1;
                }
                FlagKind::Value { repeatable, domain } => {
                    if !repeatable && values.contains_key(flag_name) {
                        return Err(ToolResult::err(
                            format!("Duplicate flag '{flag_name}' for command '{}'", spec.name),
                            json!({ "command": spec.name, "flag": flag_name }),
                        ));
                    }
                    let val_str = if let Some(v) = inline_val {
                        if v.trim().is_empty() {
                            return Err(ToolResult::err(
                                format!("Missing value for flag '{flag_name}'"),
                                json!({ "command": spec.name, "flag": flag_name }),
                            ));
                        }
                        i += 1;
                        v.to_string()
                    } else {
                        let Some(next) = tokens.get(i + 1) else {
                            return Err(ToolResult::err(
                                format!("Missing value for flag '{flag_name}'"),
                                json!({ "command": spec.name, "flag": flag_name }),
                            ));
                        };
                        if is_missing_value_token(next, domain) {
                            return Err(ToolResult::err(
                                format!(
                                    "Missing value for flag '{flag_name}' (unexpected token '{next}')"
                                ),
                                json!({
                                    "command": spec.name,
                                    "flag": flag_name,
                                    "unexpected_token": next,
                                }),
                            ));
                        }
                        i += 2;
                        next.clone()
                    };
                    values
                        .entry(flag_name.to_string())
                        .or_default()
                        .push(val_str);
                }
            }
            continue;
        }
        if tok.starts_with('-') && tok.len() > 1 {
            return Err(ToolResult::err(
                format!("Unknown flag '{tok}' for command '{}'", spec.name),
                json!({
                    "command": spec.name,
                    "flag": tok,
                    "usage": spec.usage,
                }),
            ));
        }
        positionals.push(tokens[i].clone());
        i += 1;
    }

    if help_seen {
        return Ok(ParseOutcome::Help);
    }

    if positionals.len() < spec.min_positionals {
        return Err(ToolResult::err(
            format!(
                "Missing required positional argument(s) for '{}' (expected at least {}, got {})",
                spec.name,
                spec.min_positionals,
                positionals.len()
            ),
            json!({ "command": spec.name, "usage": spec.usage }),
        ));
    }
    if positionals.len() > spec.max_positionals {
        let extra = &positionals[spec.max_positionals..];
        return Err(ToolResult::err(
            format!(
                "Unexpected extra positional argument(s) for '{}': {}",
                spec.name,
                extra.join(", ")
            ),
            json!({
                "command": spec.name,
                "extra_args": extra,
                "usage": spec.usage,
            }),
        ));
    }

    Ok(ParseOutcome::Parsed(ParsedArgs {
        positionals,
        bools,
        values,
    }))
}

const SPEC_NEW: CommandSpec = CommandSpec {
    name: "new",
    usage: "hainbuch-cli new <out.hcad|.hcproj> [--template empty|flange|sample_flange] [--thread M12x1.5] [--3d] [--name NAME] [--material 42CrMo4|6061|...]",
    min_positionals: 1,
    max_positionals: 1,
    flags: &[
        FlagSpec::val("--template"),
        FlagSpec::val("--thread"),
        FlagSpec::bool("--3d"),
        FlagSpec::val("--name"),
        FlagSpec::val("--material"),
    ],
};

const SPEC_ADD_THREAD: CommandSpec = CommandSpec {
    name: "add-thread",
    usage: "hainbuch-cli add-thread <file.hcad|.hcproj> --thread <M12x1.5> [--feature-id N | --bcd MM --count N | --x MM --y MM] [--depth MM | --through] [--3d] [--out <out.hcad|.hcproj>]",
    min_positionals: 1,
    max_positionals: 1,
    flags: &[
        FlagSpec::val("--thread"),
        FlagSpec::num("--feature-id"),
        FlagSpec::num("--bcd"),
        FlagSpec::num("--count"),
        FlagSpec::num("--x"),
        FlagSpec::num("--y"),
        FlagSpec::num("--depth"),
        FlagSpec::bool("--through"),
        FlagSpec::bool("--3d"),
        FlagSpec::val("--out"),
    ],
};

const SPEC_INSPECT: CommandSpec = CommandSpec {
    name: "inspect",
    usage: "hainbuch-cli inspect <file.hcad|.hcproj|.hcasm|.step|.iges|.stl|.brep> [--material MAT] [--confirm-linked-source-refresh] [--balancing-rpm RPM] [--axis X|Y|Z] [--balancing-grade G2.5] [--gdt]",
    min_positionals: 1,
    max_positionals: 1,
    flags: &[
        FlagSpec::val("--material"),
        FlagSpec::bool("--confirm-linked-source-refresh"),
        FlagSpec::num("--balancing-rpm"),
        FlagSpec::axis_or_side("--axis"),
        FlagSpec::val("--balancing-grade"),
        FlagSpec::bool("--gdt"),
    ],
};

const SPEC_TOPOLOGY: CommandSpec = CommandSpec {
    name: "topology",
    usage: "hainbuch-cli topology <file.hcad|.hcproj> [--faces|--edges] [--planar] [--cylindrical] [--circular] [--limit N]",
    min_positionals: 1,
    max_positionals: 1,
    flags: &[
        FlagSpec::bool("--faces"),
        FlagSpec::bool("--edges"),
        FlagSpec::bool("--planar"),
        FlagSpec::bool("--cylindrical"),
        FlagSpec::bool("--circular"),
        FlagSpec::num("--limit"),
    ],
};

const SPEC_RENDER: CommandSpec = CommandSpec {
    name: "render",
    usage: "hainbuch-cli render <file.hcad|.hcproj> <out.png> [--preset quad|iso|front|top|right|section_z|section_x] [--width 960] [--height 720] [--annotate-ids] [--no-ssaa]",
    min_positionals: 2,
    max_positionals: 2,
    flags: &[
        FlagSpec::val("--preset"),
        FlagSpec::num("--width"),
        FlagSpec::num("--height"),
        FlagSpec::bool("--annotate-ids"),
        FlagSpec::bool("--no-ssaa"),
    ],
};

const SPEC_EXPORT: CommandSpec = CommandSpec {
    name: "export",
    usage: "hainbuch-cli export <file.hcad|.hcproj|.hcasm|.step|.iges|.stl|.brep> <out.step|.iges|.stl|.3mf|.brep|.obj|.gltf> [--format FMT] [--ap242] [--material MAT] [--confirm-linked-source-refresh] [--deflection MM]",
    min_positionals: 2,
    max_positionals: 2,
    flags: &[
        FlagSpec::val("--format"),
        FlagSpec::bool("--ap242"),
        FlagSpec::val("--material"),
        FlagSpec::bool("--confirm-linked-source-refresh"),
        FlagSpec::num("--deflection"),
    ],
};

const SPEC_DFM: CommandSpec = CommandSpec {
    name: "dfm",
    usage: "hainbuch-cli dfm <file.hcad|.hcproj> [--stock-allow 2.0] [--min-wall 1.5] [--min-fillet 0.5] [--report-only]",
    min_positionals: 1,
    max_positionals: 1,
    flags: &[
        FlagSpec::num("--stock-allow"),
        FlagSpec::num("--min-wall"),
        FlagSpec::num("--min-fillet"),
        FlagSpec::bool("--report-only"),
    ],
};

const SPEC_VERIFY: CommandSpec = CommandSpec {
    name: "verify",
    usage: "hainbuch-cli verify <file.hcad|.hcproj|.step|.iges|.stl|.brep> [--material MAT] [--confirm-linked-source-refresh] [--step-roundtrip] [--min-wall 1.0] [--target-vol MM3] [--vol-tol-pct 1.0] [--min-mass-kg KG] [--max-mass-kg KG] [--balancing-rpm RPM] [--balancing-grade G2_5] [--evidence-graph] [--validation-policy concept_design|industrial_release|safety_critical_production|digital_twin_release] [--coupled-scenario FILE_OR_JSON] [--hmac-key-id ID] [--hmac-secret-env VAR] [--no-watertight-mesh] [--max-mesh-vol-err-pct PCT] [--no-gdt] [--require-pmi-gdt] [--pmi-verification-scope model_and_drawing_annotations|model_pmi_only_concept]",
    min_positionals: 1,
    max_positionals: 1,
    flags: &[
        FlagSpec::val("--material"),
        FlagSpec::bool("--confirm-linked-source-refresh"),
        FlagSpec::bool("--step-roundtrip"),
        FlagSpec::num("--min-wall"),
        FlagSpec::num("--target-vol"),
        FlagSpec::num("--vol-tol-pct"),
        FlagSpec::num("--min-mass-kg"),
        FlagSpec::num("--max-mass-kg"),
        FlagSpec::num("--balancing-rpm"),
        FlagSpec::val("--balancing-grade"),
        FlagSpec::bool("--evidence-graph"),
        FlagSpec::val("--validation-policy"),
        FlagSpec::val("--coupled-scenario"),
        FlagSpec::val("--hmac-key-id"),
        FlagSpec::val("--hmac-secret-env"),
        FlagSpec::bool("--no-watertight-mesh"),
        FlagSpec::num("--max-mesh-vol-err-pct"),
        FlagSpec::bool("--no-gdt"),
        FlagSpec::bool("--require-pmi-gdt"),
        FlagSpec::val("--pmi-verification-scope"),
    ],
};

const SPEC_TOLERANCE_SCAN: CommandSpec = CommandSpec {
    name: "tolerance-scan",
    usage: "hainbuch-cli tolerance-scan <file.hcad|file.hcproj|file.hcasm> [--mode scan|defeature_preview|export_calculix|run_calculix|full|clamping_curve|monte_carlo_3d] [--rpm 6000] [--draw-force 40000] [--target-runout 10] [--samples 128] [--seed 0] [--calculix-out out.inp] [--run-ccx] [--refresh-probe] [--single-body] [--timeout 120] [--grid-res 8] [--no-defeature] [--json]",
    min_positionals: 1,
    max_positionals: 1,
    flags: &[
        FlagSpec::val("--mode"),
        FlagSpec::num("--rpm"),
        FlagSpec::num("--draw-force"),
        FlagSpec::num("--target-runout"),
        FlagSpec::num("--samples"),
        FlagSpec::num("--seed"),
        FlagSpec::num("--grid-res"),
        FlagSpec::num("--timeout"),
        FlagSpec::val("--calculix-out"),
        FlagSpec::bool("--run-ccx"),
        FlagSpec::bool("--refresh-probe"),
        FlagSpec::bool("--single-body"),
        FlagSpec::bool("--no-defeature"),
        FlagSpec::bool("--json"),
    ],
};

const SPEC_OPENFOAM: CommandSpec = CommandSpec {
    name: "openfoam",
    usage: "hainbuch-cli openfoam <file.hcad|.hcproj|.step> [--fluid emulsion|oil|air] [--pressure 40] [--rpm 6000] [--gap-um 5] [--seal-len 18] [--bore-count N] [--bore-dia MM] [--bore-len MM] [--bore-roughness-um 3.2] [--confirm-passage-face ID]... [--expected-brep-sha256 SHA256] [--confirmed-by NAME] [--export-dir <dir>] [--run-solver] [--screening-only] [--report-only] [--timeout 300] [--no-defeature] [--json]",
    min_positionals: 1,
    max_positionals: 1,
    flags: &[
        FlagSpec::val("--fluid"),
        FlagSpec::num("--pressure"),
        FlagSpec::num("--rpm"),
        FlagSpec::num("--gap-um"),
        FlagSpec::num("--seal-len"),
        FlagSpec::num("--bore-count"),
        FlagSpec::num("--bore-dia"),
        FlagSpec::num("--bore-len"),
        FlagSpec::num("--bore-roughness-um"),
        FlagSpec::repeatable_val("--confirm-passage-face"),
        FlagSpec::val("--expected-brep-sha256"),
        FlagSpec::val("--confirmed-by"),
        FlagSpec::num("--timeout"),
        FlagSpec::val("--export-dir"),
        FlagSpec::bool("--run-solver"),
        FlagSpec::bool("--screening-only"),
        FlagSpec::bool("--report-only"),
        FlagSpec::bool("--no-defeature"),
        FlagSpec::bool("--json"),
    ],
};

const SPEC_OPTIMIZE: CommandSpec = CommandSpec {
    name: "optimize",
    usage: "hainbuch-cli optimize <file.hcad|.hcproj> <auto-balance|add-kss|apply-tolerances|tune|snapshot|workholding-multifidelity> [--rpm 6000] [--axis Y] [--target-grade G2_5] [--out <out.hcad>] [--count 6] [--dia 5] [--bcd 95] [--depth 25] [--max-dia 16] [--max-depth 30] [--min-wall 6] [--draw-force 40000] [--samples 128] [--seed 0] [--confirm-spec SPEC_ID] [--plan-fingerprint SHA256] [--operating-rpm 6000] [--max-runout 10] [--min-clamping-kn 20] [--max-mass-kg 10] [--material <mat>] [--param K=V] [--from-top] [--commit-best] [--dry-run] [--json]",
    min_positionals: 2,
    max_positionals: 2,
    flags: &[
        FlagSpec::num("--rpm"),
        FlagSpec::axis_or_side("--axis"),
        FlagSpec::val("--target-grade"),
        FlagSpec::val("--out"),
        FlagSpec::num("--count"),
        FlagSpec::num("--dia"),
        FlagSpec::num("--bcd"),
        FlagSpec::num("--depth"),
        FlagSpec::num("--max-dia"),
        FlagSpec::num("--max-depth"),
        FlagSpec::num("--min-wall"),
        FlagSpec::num("--draw-force"),
        FlagSpec::num("--samples"),
        FlagSpec::num("--seed"),
        FlagSpec::repeatable_val("--confirm-spec"),
        FlagSpec::val("--plan-fingerprint"),
        FlagSpec::num("--operating-rpm"),
        FlagSpec::num("--max-runout"),
        FlagSpec::num("--min-clamping-kn"),
        FlagSpec::num("--max-mass-kg"),
        FlagSpec::val("--material"),
        FlagSpec::repeatable_val("--param"),
        FlagSpec::bool("--from-top"),
        FlagSpec::bool("--commit-best"),
        FlagSpec::bool("--dry-run"),
        FlagSpec::bool("--json"),
    ],
};

const SPEC_FEATUREWORKS: CommandSpec = CommandSpec {
    name: "featureworks",
    usage: "hainbuch-cli featureworks <file.hcad|.hcproj|.step|.iges|.brep|.stl>",
    min_positionals: 1,
    max_positionals: 1,
    flags: &[],
};

const SPEC_CAM: CommandSpec = CommandSpec {
    name: "cam",
    usage: "hainbuch-cli cam <file.hcad|.hcproj> [--controller fanuc|siemens_840d|heidenhain] [--out <file.nc|.mpf|.h>] [--stock-allow 2.0] [--stepdown 6.0] [--adaptive-trochoidal]",
    min_positionals: 1,
    max_positionals: 1,
    flags: &[
        FlagSpec::val("--controller"),
        FlagSpec::val("--out"),
        FlagSpec::num("--stock-allow"),
        FlagSpec::num("--stepdown"),
        FlagSpec::bool("--adaptive-trochoidal"),
    ],
};

const SPEC_FEM: CommandSpec = CommandSpec {
    name: "fem",
    usage: "hainbuch-cli fem <file.hcad|.hcproj|.step> [--material MAT] [--confirm-linked-source-refresh] [--mesher auto|native|tet4|tet10|hex8] [--res 4] [--analysis-type static|thermal|buckling|thermomechanical] [--adaptive] [--fixed bottom] [--load top] [--fx 0] [--fy -5000] [--fz 0]",
    min_positionals: 1,
    max_positionals: 1,
    flags: &[
        FlagSpec::val("--material"),
        FlagSpec::bool("--confirm-linked-source-refresh"),
        FlagSpec::val("--mesher"),
        FlagSpec::num("--res"),
        FlagSpec::val("--analysis-type"),
        FlagSpec::bool("--adaptive"),
        FlagSpec::axis_or_side("--fixed"),
        FlagSpec::axis_or_side("--load"),
        FlagSpec::num("--fx"),
        FlagSpec::num("--fy"),
        FlagSpec::num("--fz"),
    ],
};

const SPEC_MODAL: CommandSpec = CommandSpec {
    name: "modal",
    usage: "hainbuch-cli modal <file.hcad|.hcproj|.step> [--material MAT] [--confirm-linked-source-refresh] [--modes 4] [--mesher auto|native|tet4|tet10|hex8] [--res 4] [--fixed bottom] [--campbell] [--campbell-only] [--operating-rpm 8000] [--max-rpm 24000] [--damping 0.02] [--anisotropy 1.0] [--unbalance 0]",
    min_positionals: 1,
    max_positionals: 1,
    flags: &[
        FlagSpec::val("--material"),
        FlagSpec::bool("--confirm-linked-source-refresh"),
        FlagSpec::num("--modes"),
        FlagSpec::val("--mesher"),
        FlagSpec::num("--res"),
        FlagSpec::axis_or_side("--fixed"),
        FlagSpec::bool("--campbell"),
        FlagSpec::bool("--campbell-only"),
        FlagSpec::num("--operating-rpm"),
        FlagSpec::num("--max-rpm"),
        FlagSpec::num("--damping"),
        FlagSpec::num("--anisotropy"),
        FlagSpec::num("--unbalance"),
    ],
};

const SPEC_DRAWING: CommandSpec = CommandSpec {
    name: "drawing",
    usage: "hainbuch-cli drawing <file.hcad|.hcproj|.hcasm> <out.svg|.pdf|.dxf> [--sheet A4|A3|A2|A1|A0] [--hole-table] [--no-hole-table]",
    min_positionals: 2,
    max_positionals: 2,
    flags: &[
        FlagSpec::val("--sheet"),
        FlagSpec::bool("--hole-table"),
        FlagSpec::bool("--no-hole-table"),
    ],
};

const SPEC_ASSEMBLY: CommandSpec = CommandSpec {
    name: "assembly",
    usage: "hainbuch-cli assembly <file.hcasm> [--set-material COMP_ID=MAT]... [--export-step OUT.step] [--export-stl OUT.stl] [--export-bom-csv OUT.csv] [--export-bom-json OUT.json] [--export-mass-report OUT.json] [--export-urdf OUT.urdf] [--save OUT.hcasm] [--lightweight] [--report-only] [--run-nbody-contact] [--contact-mode bonded|frictionless|frictional] [--friction-mu 0.2] [--grid-res 5] [--fixed-body 0] [--loaded-body 1] [--fx 0] [--fy -10000] [--fz 0] [--pretension 0]",
    min_positionals: 1,
    max_positionals: 1,
    flags: &[
        FlagSpec::repeatable_val("--set-material"),
        FlagSpec::val("--export-step"),
        FlagSpec::val("--export-stl"),
        FlagSpec::val("--export-bom-csv"),
        FlagSpec::val("--export-bom-json"),
        FlagSpec::val("--export-mass-report"),
        FlagSpec::val("--export-urdf"),
        FlagSpec::val("--save"),
        FlagSpec::bool("--lightweight"),
        FlagSpec::bool("--report-only"),
        FlagSpec::bool("--run-nbody-contact"),
        FlagSpec::val("--contact-mode"),
        FlagSpec::num("--friction-mu"),
        FlagSpec::num("--grid-res"),
        FlagSpec::num("--fixed-body"),
        FlagSpec::num("--loaded-body"),
        FlagSpec::num("--fx"),
        FlagSpec::num("--fy"),
        FlagSpec::num("--fz"),
        FlagSpec::num("--pretension"),
    ],
};

const SPEC_SOLVER_INFO: CommandSpec = CommandSpec {
    name: "solver-info",
    usage: "hainbuch-cli solver-info [--json] [--refresh-probe]",
    min_positionals: 0,
    max_positionals: 0,
    flags: &[FlagSpec::bool("--json"), FlagSpec::bool("--refresh-probe")],
};

const SPEC_HEAL: CommandSpec = CommandSpec {
    name: "heal",
    usage: "hainbuch-cli heal <file.hcad|.hcproj|.step> [--out <out.hcad|.hcproj>]",
    min_positionals: 1,
    max_positionals: 1,
    flags: &[FlagSpec::val("--out")],
};

const SPEC_DIRECT_EDIT: CommandSpec = CommandSpec {
    name: "direct-edit",
    usage: "hainbuch-cli direct-edit <file.hcad|.hcproj> <delete_face|move_face|split_face|deep_heal> [--face ID] [--faces ID1,ID2] [--offset MM] [--plane right] [--plane-offset MM] [--angle DEG] [--name NAME] [--out <out.hcad|.hcproj>]",
    min_positionals: 2,
    max_positionals: 2,
    flags: &[
        FlagSpec::num("--face"),
        FlagSpec::val("--faces"),
        FlagSpec::num("--offset"),
        FlagSpec::val("--plane"),
        FlagSpec::num("--plane-offset"),
        FlagSpec::num("--angle"),
        FlagSpec::val("--name"),
        FlagSpec::val("--out"),
    ],
};

const SPEC_BATCH: CommandSpec = CommandSpec {
    name: "batch",
    usage: "hainbuch-cli batch <steps.json> [--continue-on-error]",
    min_positionals: 1,
    max_positionals: 1,
    flags: &[FlagSpec::bool("--continue-on-error")],
};

const ALL_SPECS: &[&CommandSpec] = &[
    &SPEC_NEW,
    &SPEC_ADD_THREAD,
    &SPEC_INSPECT,
    &SPEC_TOPOLOGY,
    &SPEC_RENDER,
    &SPEC_EXPORT,
    &SPEC_DFM,
    &SPEC_VERIFY,
    &SPEC_TOLERANCE_SCAN,
    &SPEC_OPENFOAM,
    &SPEC_OPTIMIZE,
    &SPEC_FEATUREWORKS,
    &SPEC_CAM,
    &SPEC_FEM,
    &SPEC_MODAL,
    &SPEC_DRAWING,
    &SPEC_ASSEMBLY,
    &SPEC_SOLVER_INFO,
    &SPEC_HEAL,
    &SPEC_DIRECT_EDIT,
    &SPEC_BATCH,
];

fn find_command_spec(name: &str) -> Option<&'static CommandSpec> {
    if name == "cfd" {
        return Some(&SPEC_OPENFOAM);
    }
    ALL_SPECS.iter().copied().find(|s| s.name == name)
}

fn validate_template(raw: &str) -> Result<(), ToolResult> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "empty" | "sample_flange" | "flange" | "hainbuch_flange" => Ok(()),
        _ => Err(ToolResult::err(
            format!("Invalid value '{raw}' for '--template' (expected empty | sample_flange)"),
            json!({ "flag": "--template", "value": raw, "valid": ["empty", "sample_flange"] }),
        )),
    }
}

fn validate_axis(flag: &str, raw: &str) -> Result<(), ToolResult> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "x" | "+x" | "-x" | "y" | "+y" | "-y" | "z" | "+z" | "-z" => Ok(()),
        _ => Err(ToolResult::err(
            format!("Invalid value '{raw}' for '{flag}' (expected X, Y, or Z)"),
            json!({ "flag": flag, "value": raw, "valid": ["X", "Y", "Z"] }),
        )),
    }
}

fn validate_balancing_grade(flag: &str, raw: &str) -> Result<(), ToolResult> {
    let norm: String = raw
        .trim()
        .to_ascii_uppercase()
        .chars()
        .filter(|c| !c.is_whitespace())
        .collect();
    match norm.as_str() {
        "G0.4" | "G0_4" | "G0,4" | "0.4" | "G1" | "G1.0" | "G1_0" | "G1,0" | "1" | "1.0"
        | "G2.5" | "G2_5" | "G2,5" | "2.5" | "G6.3" | "G6_3" | "G6,3" | "6.3" | "G16" | "G16.0"
        | "16" | "16.0" | "G40" | "G40.0" | "40" | "40.0" => Ok(()),
        _ => Err(ToolResult::err(
            format!(
                "Invalid value '{raw}' for '{flag}' (expected G0_4, G1_0, G2_5, G6_3, G16, or G40)"
            ),
            json!({
                "flag": flag,
                "value": raw,
                "valid": ["G0_4", "G1_0", "G2_5", "G6_3", "G16", "G40"]
            }),
        )),
    }
}

fn validate_mesher(raw: &str) -> Result<(), ToolResult> {
    FemMesherKind::parse_strict(raw).map(|_| ()).map_err(|msg| {
        ToolResult::err(
            msg,
            json!({
                "flag": "--mesher",
                "value": raw,
                "valid": ["auto", "native", "builtin", "native_tet10", "builtin_tet10", "tet4", "tet10", "hex8"]
            }),
        )
    })
}

fn validate_boundary_side(flag: &str, raw: &str) -> Result<(), ToolResult> {
    BoundarySide::parse_strict(raw).map(|_| ()).map_err(|msg| {
        ToolResult::err(
            msg,
            json!({
                "flag": flag,
                "value": raw,
                "valid": ["bottom", "top", "left", "right", "back", "front"]
            }),
        )
    })
}

fn validate_pmi_verification_scope(raw: &str) -> Result<&'static str, ToolResult> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "model_and_drawing_annotations" => Ok("model_and_drawing_annotations"),
        "model_pmi_only_concept" => Ok("model_pmi_only_concept"),
        _ => Err(ToolResult::err(
            format!(
                "Invalid value '{raw}' for '--pmi-verification-scope' (expected model_and_drawing_annotations | model_pmi_only_concept)"
            ),
            json!({
                "flag": "--pmi-verification-scope",
                "value": raw,
                "valid": ["model_and_drawing_annotations", "model_pmi_only_concept"],
            }),
        )),
    }
}

fn validate_fem_analysis_type(raw: &str) -> Result<(), ToolResult> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "static" | "thermal" | "buckling" | "thermomechanical" | "thermo_mechanical"
        | "elastoplastic" | "nonlinear" | "plasticity" | "nlgeom" | "large_deformation"
        | "geometric_nonlinear" | "adaptive_convergence" => Ok(()),
        _ => Err(ToolResult::err(
            format!(
                "Invalid value '{raw}' for '--analysis-type' (expected static | thermal | buckling | thermomechanical | elastoplastic | nlgeom | adaptive_convergence)"
            ),
            json!({
                "flag": "--analysis-type",
                "value": raw,
                "valid": ["static", "thermal", "buckling", "thermomechanical", "elastoplastic", "nlgeom", "adaptive_convergence"]
            }),
        )),
    }
}

fn validate_cam_controller(raw: &str) -> Result<(), ToolResult> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "fanuc" | "iso" | "iso_fanuc" | "siemens_840d" | "siemens" | "sinumerik" | "840d"
        | "heidenhain" | "heidenhain_tnc" | "tnc" | "tnc640" => Ok(()),
        _ => Err(ToolResult::err(
            format!(
                "Invalid value '{raw}' for '--controller' (expected fanuc | siemens_840d | heidenhain)"
            ),
            json!({ "flag": "--controller", "value": raw, "valid": ["fanuc", "siemens_840d", "heidenhain"] }),
        )),
    }
}

fn validate_sheet_size(raw: &str) -> Result<(), ToolResult> {
    match raw.trim().to_ascii_uppercase().as_str() {
        "A4" | "A4LANDSCAPE" | "A3" | "A3LANDSCAPE" | "A2" | "A2LANDSCAPE" | "A1"
        | "A1LANDSCAPE" | "A0" | "A0LANDSCAPE" => Ok(()),
        _ => Err(ToolResult::err(
            format!("Invalid value '{raw}' for '--sheet' (expected A4 | A3 | A2 | A1 | A0)"),
            json!({ "flag": "--sheet", "value": raw, "valid": ["A4", "A3", "A2", "A1", "A0"] }),
        )),
    }
}

fn validate_base_plane(raw: &str) -> Result<(), ToolResult> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "front" | "vorne" | "xy" | "back" | "hinten" | "top" | "oben" | "xz" | "bottom"
        | "unten" | "right" | "rechts" | "yz" | "left" | "links" => Ok(()),
        _ => Err(ToolResult::err(
            format!(
                "Invalid value '{raw}' for '--plane' (expected front | back | top | bottom | right | left)"
            ),
            json!({ "flag": "--plane", "value": raw, "valid": ["front", "back", "top", "bottom", "right", "left"] }),
        )),
    }
}

fn validate_validation_policy(raw: &str) -> Result<(), ToolResult> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "concept_design"
        | "industrial_release"
        | "safety_critical_production"
        | "accredited_production_release"
        | "accredited_lab_signed_release"
        | "digital_twin_release" => Ok(()),
        _ => Err(ToolResult::err(
            format!(
                "Invalid value '{raw}' for '--validation-policy' (expected concept_design | industrial_release | safety_critical_production | accredited_production_release | accredited_lab_signed_release | digital_twin_release)"
            ),
            json!({ "flag": "--validation-policy", "value": raw }),
        )),
    }
}

fn validate_openfoam_fluid(raw: &str) -> Result<(), ToolResult> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "emulsion" | "emulsion5pct" | "kss" | "water" | "oil" | "neat_oil" | "cutting_oil"
        | "neatcuttingoil" | "air" | "compressed_air" | "compressedair" => Ok(()),
        _ => Err(ToolResult::err(
            format!("Invalid value '{raw}' for '--fluid' (expected emulsion | oil | air)"),
            json!({ "flag": "--fluid", "value": raw, "valid": ["emulsion", "oil", "air"] }),
        )),
    }
}

fn validate_tolerance_scan_mode(raw: &str) -> Result<&'static str, ToolResult> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "scan" => Ok("scan"),
        "defeature_preview" => Ok("defeature_preview"),
        "export_calculix" => Ok("export_calculix"),
        "run_calculix" => Ok("run_calculix"),
        "full" => Ok("full"),
        "clamping_curve" => Ok("clamping_curve"),
        "monte_carlo_3d" => Ok("monte_carlo_3d"),
        _ => Err(ToolResult::err(
            format!(
                "Invalid value '{raw}' for '--mode' (expected scan | defeature_preview | export_calculix | run_calculix | full | clamping_curve | monte_carlo_3d)"
            ),
            json!({
                "flag": "--mode",
                "value": raw,
                "valid": ["scan", "defeature_preview", "export_calculix", "run_calculix", "full", "clamping_curve", "monte_carlo_3d"]
            }),
        )),
    }
}

fn validate_material(raw: &str) -> Result<(), ToolResult> {
    if hainbuch_core::MaterialKind::from_str_alias(raw).is_some() {
        Ok(())
    } else {
        Err(ToolResult::err(
            format!("Unknown material '{raw}'"),
            json!({
                "flag": "--material",
                "value": raw,
                "valid": ["42CrMo4", "6061", "304", "Ti6Al4V", "Brass", "POM", "CFRP", "Inconel718", "AZ91D", "CCMR", "Rubber"]
            }),
        ))
    }
}

fn evaluate_standard_exit_code(res: &ToolResult) -> ExitCode {
    if res.is_error {
        return ExitCode::FAILURE;
    }
    if res.payload.get("ok").and_then(Value::as_bool) != Some(true) {
        return ExitCode::FAILURE;
    }
    ExitCode::SUCCESS
}

fn evaluate_dfm_exit_code(res: &ToolResult, report_only: bool) -> ExitCode {
    if evaluate_standard_exit_code(res) != ExitCode::SUCCESS {
        return ExitCode::FAILURE;
    }
    if report_only {
        return ExitCode::SUCCESS;
    }
    if res.payload.get("blocking_failed").and_then(Value::as_bool) == Some(true) {
        return ExitCode::FAILURE;
    }
    if let Some(v_str) = res.payload.get("overall_verdict").and_then(Value::as_str) {
        let Some(verdict) = OverallEngineeringVerdict::from_wire_str(v_str) else {
            return ExitCode::FAILURE;
        };
        if !verdict.is_pass() {
            return ExitCode::FAILURE;
        }
    }
    if res.payload.get("passed").and_then(Value::as_bool) == Some(true) {
        ExitCode::SUCCESS
    } else {
        ExitCode::FAILURE
    }
}

fn evaluate_solver_tool_exit_code(res: &ToolResult) -> ExitCode {
    if evaluate_standard_exit_code(res) != ExitCode::SUCCESS {
        return ExitCode::FAILURE;
    }
    if let Some(v_str) = res.payload.get("overall_verdict").and_then(Value::as_str) {
        match OverallEngineeringVerdict::from_wire_str(v_str) {
            Some(OverallEngineeringVerdict::Fail | OverallEngineeringVerdict::ReleaseBlocked)
            | None => return ExitCode::FAILURE,
            Some(OverallEngineeringVerdict::Pass | OverallEngineeringVerdict::NotVerified) => {}
        }
    }
    if res.payload.get("passed").and_then(Value::as_bool) == Some(false) {
        return ExitCode::FAILURE;
    }
    if res
        .payload
        .get("target_runout_met")
        .and_then(Value::as_bool)
        == Some(false)
    {
        return ExitCode::FAILURE;
    }
    if res.payload.get("geometry_valid").and_then(Value::as_bool) == Some(false) {
        return ExitCode::FAILURE;
    }
    if res.payload.get("deck_valid").and_then(Value::as_bool) == Some(false) {
        return ExitCode::FAILURE;
    }
    if res
        .payload
        .get("model_validity")
        .and_then(|v| v.get("incompressible_model_valid"))
        .and_then(Value::as_bool)
        == Some(false)
    {
        return ExitCode::FAILURE;
    }
    if res
        .payload
        .get("case_suitability")
        .and_then(|v| v.get("case_export_allowed"))
        .and_then(Value::as_bool)
        == Some(false)
    {
        return ExitCode::FAILURE;
    }
    if let Some(outcome) = res.payload.get("solver_outcome").and_then(Value::as_str) {
        if matches!(
            outcome,
            "BLOCKED_BEFORE_EXPORT" | "SOLVER_NOT_INSTALLED" | "FAILED"
        ) {
            return ExitCode::FAILURE;
        }
    }
    if let Some(sr) = res.payload.get("solve_result").filter(|v| v.is_object()) {
        if sr.get("converged").and_then(Value::as_bool) != Some(true) {
            return ExitCode::FAILURE;
        }
        if sr.get("continuity_ok").and_then(Value::as_bool) == Some(false) {
            return ExitCode::FAILURE;
        }
        if sr.get("exit_code").and_then(Value::as_i64) != Some(0) {
            return ExitCode::FAILURE;
        }
    }
    if let Some(code) = res.payload.get("exit_code").and_then(Value::as_i64) {
        if code != 0 {
            return ExitCode::FAILURE;
        }
    }
    if let Some(conv) = res.payload.get("converged").and_then(Value::as_bool) {
        if !conv {
            return ExitCode::FAILURE;
        }
    }
    if res.payload.get("continuity_ok").and_then(Value::as_bool) == Some(false) {
        return ExitCode::FAILURE;
    }
    ExitCode::SUCCESS
}

fn finalize_cli_openfoam_result(
    mut res: ToolResult,
    screening_only: bool,
) -> (ToolResult, ExitCode) {
    if res.is_error {
        if let Some(obj) = res.payload.as_object_mut() {
            obj.insert("ok".into(), json!(false));
            obj.insert("transport_ok".into(), json!(false));
            obj.insert("verified".into(), json!(false));
            obj.insert("screening_only".into(), json!(screening_only));
        }
        return (res, ExitCode::FAILURE);
    }
    let solver_base_ok = evaluate_solver_tool_exit_code(&res) == ExitCode::SUCCESS;
    let verdict = res
        .payload
        .get("overall_verdict")
        .and_then(Value::as_str)
        .and_then(OverallEngineeringVerdict::from_wire_str);
    let solver_outcome = res
        .payload
        .get("solver_outcome")
        .and_then(Value::as_str)
        .unwrap_or("NOT_RUN");
    let is_verified_pass = solver_base_ok
        && matches!(verdict, Some(OverallEngineeringVerdict::Pass))
        && solver_outcome == "COMPLETED";
    let is_screening_opt_in_ok = screening_only
        && solver_base_ok
        && matches!(verdict, Some(OverallEngineeringVerdict::NotVerified))
        && solver_outcome == "NOT_RUN";

    let (ok_val, exit_code) = if is_verified_pass || is_screening_opt_in_ok {
        (true, ExitCode::SUCCESS)
    } else {
        (false, ExitCode::FAILURE)
    };

    if let Some(obj) = res.payload.as_object_mut() {
        obj.insert("transport_ok".into(), json!(true));
        obj.insert("verified".into(), json!(is_verified_pass));
        obj.insert("screening_only".into(), json!(screening_only));
        obj.insert("ok".into(), json!(ok_val));
    }
    (res, exit_code)
}

fn finalize_cli_assembly_result(mut res: ToolResult, report_only: bool) -> (ToolResult, ExitCode) {
    if evaluate_standard_exit_code(&res) != ExitCode::SUCCESS {
        return (res, ExitCode::FAILURE);
    }
    let collision_count = res
        .payload
        .get("collision_count")
        .and_then(Value::as_u64)
        .unwrap_or(0);
    if collision_count > 0 {
        if let Some(obj) = res.payload.as_object_mut() {
            obj.insert("transport_ok".into(), json!(true));
            obj.insert("passed".into(), json!(false));
            obj.insert(
                "overall_verdict".into(),
                json!(OverallEngineeringVerdict::Fail),
            );
            obj.insert("report_only".into(), json!(report_only));
            if !report_only {
                obj.insert("ok".into(), json!(false));
            }
        }
        let code = if report_only {
            ExitCode::SUCCESS
        } else {
            ExitCode::FAILURE
        };
        (res, code)
    } else {
        (res, ExitCode::SUCCESS)
    }
}

fn evaluate_verify_exit_code(res: &ToolResult) -> ExitCode {
    if evaluate_standard_exit_code(res) != ExitCode::SUCCESS {
        return ExitCode::FAILURE;
    }
    let Some(verdict_str) = res.payload.get("overall_verdict").and_then(Value::as_str) else {
        return ExitCode::FAILURE;
    };
    let Some(verdict) = OverallEngineeringVerdict::from_wire_str(verdict_str) else {
        return ExitCode::FAILURE;
    };
    if !verdict.is_pass() {
        return ExitCode::FAILURE;
    }
    if res.payload.get("overall_passed").and_then(Value::as_bool) != Some(true) {
        return ExitCode::FAILURE;
    }
    if res.payload.get("release_allowed").and_then(Value::as_bool) == Some(false) {
        return ExitCode::FAILURE;
    }
    if res
        .payload
        .get("drawing_release_allowed")
        .and_then(Value::as_bool)
        == Some(false)
    {
        return ExitCode::FAILURE;
    }
    if res
        .payload
        .get("release_decision")
        .and_then(|v| v.get("release_allowed"))
        .and_then(Value::as_bool)
        == Some(false)
    {
        return ExitCode::FAILURE;
    }
    if res
        .payload
        .get("evidence_graph")
        .and_then(|v| v.get("release_allowed"))
        .and_then(Value::as_bool)
        == Some(false)
    {
        return ExitCode::FAILURE;
    }
    ExitCode::SUCCESS
}

fn evaluate_cam_exit_code(res: &ToolResult) -> ExitCode {
    if evaluate_standard_exit_code(res) != ExitCode::SUCCESS {
        return ExitCode::FAILURE;
    }
    if let Some(allowed) = res
        .payload
        .get("export_safety")
        .and_then(|v| v.get("export_allowed"))
        .and_then(Value::as_bool)
    {
        if !allowed {
            return ExitCode::FAILURE;
        }
    }
    if res.payload.get("export_allowed").and_then(Value::as_bool) == Some(false) {
        return ExitCode::FAILURE;
    }
    ExitCode::SUCCESS
}

fn evaluate_batch_step_failure(
    tool: &str,
    res: &ToolResult,
) -> (Option<String>, Option<OverallEngineeringVerdict>) {
    if res.is_error {
        let msg = res
            .payload
            .get("error")
            .and_then(Value::as_str)
            .unwrap_or("Tool call failed")
            .to_string();
        let verdict = res
            .payload
            .get("details")
            .and_then(|d| d.get("overall_verdict"))
            .and_then(Value::as_str)
            .and_then(OverallEngineeringVerdict::from_wire_str)
            .or(Some(OverallEngineeringVerdict::Fail));
        return (Some(msg), verdict);
    }
    match tool {
        "cad_verify_engineering" => {
            let parsed_verdict = res
                .payload
                .get("overall_verdict")
                .and_then(Value::as_str)
                .and_then(OverallEngineeringVerdict::from_wire_str);
            let Some(verdict) = parsed_verdict else {
                return (
                    Some(
                        "cad_verify_engineering returned missing or invalid overall_verdict".into(),
                    ),
                    Some(OverallEngineeringVerdict::NotVerified),
                );
            };
            if !verdict.is_pass() {
                return (
                    Some(format!(
                        "cad_verify_engineering verdict {} blocks release",
                        verdict.as_str()
                    )),
                    Some(verdict),
                );
            }
            if res.payload.get("overall_passed").and_then(Value::as_bool) != Some(true)
                || res.payload.get("ok").and_then(Value::as_bool) != Some(true)
            {
                return (
                    Some("cad_verify_engineering did not pass overall verification".into()),
                    Some(OverallEngineeringVerdict::Fail),
                );
            }
            if res.payload.get("release_allowed").and_then(Value::as_bool) == Some(false)
                || res
                    .payload
                    .get("drawing_release_allowed")
                    .and_then(Value::as_bool)
                    == Some(false)
                || res
                    .payload
                    .get("release_decision")
                    .and_then(|v| v.get("release_allowed"))
                    .and_then(Value::as_bool)
                    == Some(false)
                || res
                    .payload
                    .get("evidence_graph")
                    .and_then(|v| v.get("release_allowed"))
                    .and_then(Value::as_bool)
                    == Some(false)
            {
                return (
                    Some("cad_verify_engineering release_allowed=false".into()),
                    Some(OverallEngineeringVerdict::ReleaseBlocked),
                );
            }
            (None, Some(OverallEngineeringVerdict::Pass))
        }
        "cad_dfm_check" => {
            let dfm_verdict = res
                .payload
                .get("overall_verdict")
                .and_then(Value::as_str)
                .and_then(OverallEngineeringVerdict::from_wire_str);
            let blocking_failed =
                res.payload.get("blocking_failed").and_then(Value::as_bool) == Some(true);
            if res.payload.get("ok").and_then(Value::as_bool) != Some(true)
                || res.payload.get("passed").and_then(Value::as_bool) != Some(true)
                || blocking_failed
                || dfm_verdict.is_some_and(|v| !v.is_pass())
            {
                let v = dfm_verdict.unwrap_or(OverallEngineeringVerdict::Fail);
                (
                    Some(format!(
                        "cad_dfm_check failed manufacturability gate (overall_verdict={})",
                        v.as_str()
                    )),
                    Some(v),
                )
            } else {
                (None, None)
            }
        }
        "cad_cam_generate" => {
            if evaluate_cam_exit_code(res) != ExitCode::SUCCESS {
                let status = res
                    .payload
                    .get("export_safety")
                    .and_then(|v| v.get("status"))
                    .and_then(Value::as_str)
                    .unwrap_or("Blocked");
                (
                    Some(format!(
                        "cad_cam_generate blocked by offline safety gate ({status})"
                    )),
                    Some(OverallEngineeringVerdict::ReleaseBlocked),
                )
            } else {
                (None, None)
            }
        }
        "cad_tolerance_scan" | "cad_openfoam_cfd" | "cad_run_fem" | "cad_modal_analysis" => {
            if evaluate_solver_tool_exit_code(res) != ExitCode::SUCCESS {
                let verdict = res
                    .payload
                    .get("overall_verdict")
                    .and_then(Value::as_str)
                    .and_then(OverallEngineeringVerdict::from_wire_str)
                    .unwrap_or(OverallEngineeringVerdict::Fail);
                (
                    Some(format!(
                        "{tool} failed engineering/solver verification gate (overall_verdict={})",
                        verdict.as_str()
                    )),
                    Some(verdict),
                )
            } else {
                (None, None)
            }
        }
        _ => {
            if res.payload.get("ok").and_then(Value::as_bool) != Some(true) {
                (
                    Some(format!("Tool '{tool}' returned ok != true")),
                    Some(OverallEngineeringVerdict::Fail),
                )
            } else {
                (None, None)
            }
        }
    }
}

fn print_json_payload(payload: &Value) {
    println!(
        "{}",
        serde_json::to_string_pretty(payload).unwrap_or_else(|_| "{}".into())
    );
}

fn sanitize_human_text(raw: &str, max_chars: usize) -> String {
    let mut cleaned = String::with_capacity(raw.len().min(max_chars + 4));
    let mut prev_ws = false;
    for ch in raw.chars() {
        let mapped = match ch {
            '{' => '(',
            '}' => ')',
            '\n' | '\r' | '\t' => ' ',
            other => other,
        };
        if mapped == ' ' {
            if !prev_ws && !cleaned.is_empty() {
                cleaned.push(' ');
            }
            prev_ws = true;
        } else {
            cleaned.push(mapped);
            prev_ws = false;
        }
        if cleaned.chars().count() >= max_chars {
            cleaned.push_str("...");
            break;
        }
    }
    cleaned.trim().to_string()
}

fn format_bytes_human(bytes: u64) -> String {
    if bytes < 1024 {
        format!("{bytes} B")
    } else if bytes < 1024 * 1024 {
        format!("{:.1} KB", bytes as f64 / 1024.0)
    } else {
        format!("{:.2} MB", bytes as f64 / (1024.0 * 1024.0))
    }
}

fn format_bbox_human(bbox: [f64; 3]) -> String {
    let [dx, dy, dz] = bbox;
    if dx <= 0.0 && dy <= 0.0 && dz <= 0.0 {
        return "leer".to_string();
    }
    if (dx - dz).abs() < 0.25 && dx > 0.1 && dy > 0.1 {
        format!("{dx:.0}×{dy:.0} mm (Ø{dx:.0} × H{dy:.0} mm)")
    } else {
        format!("{dx:.1}×{dy:.1}×{dz:.1} mm")
    }
}

fn extract_bbox_from_payload(payload: &Value) -> Option<[f64; 3]> {
    if let Some(arr) = payload
        .get("bbox_size_mm")
        .or_else(|| payload.get("part_bbox_mm"))
        .and_then(Value::as_array)
    {
        if arr.len() == 3 {
            let x = arr[0].as_f64()?;
            let y = arr[1].as_f64()?;
            let z = arr[2].as_f64()?;
            return Some([x, y, z]);
        }
    }
    let mp = payload.get("mass_properties")?;
    if let Some(arr) = mp.get("bbox_size_mm").and_then(Value::as_array) {
        if arr.len() == 3 {
            return Some([arr[0].as_f64()?, arr[1].as_f64()?, arr[2].as_f64()?]);
        }
    }
    let bmin = mp.get("bbox_min_mm").and_then(Value::as_array)?;
    let bmax = mp.get("bbox_max_mm").and_then(Value::as_array)?;
    if bmin.len() == 3 && bmax.len() == 3 {
        return Some([
            (bmax[0].as_f64()? - bmin[0].as_f64()?).abs(),
            (bmax[1].as_f64()? - bmin[1].as_f64()?).abs(),
            (bmax[2].as_f64()? - bmin[2].as_f64()?).abs(),
        ]);
    }
    None
}

fn format_mass_human(payload: &Value) -> String {
    if let Some(kg) = payload
        .get("verified_mass_kg")
        .and_then(Value::as_f64)
        .filter(|v| v.is_finite() && *v > 0.0)
    {
        return format!("{kg:.2} kg");
    }
    if let Some(kg) = payload
        .get("mass_kg")
        .and_then(Value::as_f64)
        .filter(|v| v.is_finite() && *v > 0.0)
    {
        return format!("{kg:.2} kg");
    }
    if let Some(g) = payload
        .get("mass_properties")
        .and_then(|mp| mp.get("mass_grams"))
        .and_then(Value::as_f64)
        .filter(|v| v.is_finite() && *v > 0.0)
    {
        return format!("{:.2} kg", g / 1000.0);
    }
    if let Some(disp) = payload
        .get("title_block_mass_display")
        .and_then(Value::as_str)
        .filter(|s| !s.is_empty())
    {
        return sanitize_human_text(disp, 40);
    }
    "n/a".to_string()
}

fn format_material_human(payload: &Value) -> String {
    for key in [
        "material_display_name",
        "material_label",
        "title_block_material_display",
        "material",
    ] {
        if let Some(s) = payload
            .get(key)
            .and_then(Value::as_str)
            .map(str::trim)
            .filter(|s| !s.is_empty())
        {
            return sanitize_human_text(s, 48);
        }
    }
    "unbekannt".to_string()
}

fn format_threads_human(payload: &Value) -> String {
    let mut auth_groups: BTreeMap<String, usize> = BTreeMap::new();
    let mut any_modeled_3d = false;
    let mut auth_count: usize = 0;
    let mut inferred_count: usize = 0;

    if let Some(arr) = payload
        .get("authoritative_threads")
        .and_then(Value::as_array)
    {
        auth_count = arr.len();
        for t in arr {
            let desig = t
                .get("designation")
                .and_then(Value::as_str)
                .unwrap_or("ISO")
                .trim();
            let lh = t.get("left_hand").and_then(Value::as_bool).unwrap_or(false);
            if t.get("modeled_3d")
                .and_then(Value::as_bool)
                .unwrap_or(false)
            {
                any_modeled_3d = true;
            }
            let key = if lh && !desig.to_ascii_uppercase().contains("LH") {
                format!("{desig} LH")
            } else {
                desig.to_string()
            };
            *auth_groups.entry(key).or_insert(0) += 1;
        }
        inferred_count = payload
            .get("inferred_thread_hint_count")
            .and_then(Value::as_u64)
            .map(|n| n as usize)
            .or_else(|| {
                payload
                    .get("inferred_thread_hints")
                    .and_then(Value::as_array)
                    .map(Vec::len)
            })
            .unwrap_or(0);
    } else if let Some(arr) = payload.get("detected_threads").and_then(Value::as_array) {
        for t in arr {
            let is_auth = t
                .get("is_authoritative")
                .and_then(Value::as_bool)
                .or_else(|| t.get("verified").and_then(Value::as_bool))
                .unwrap_or_else(|| !t.get("inferred").and_then(Value::as_bool).unwrap_or(false));
            if is_auth {
                auth_count += 1;
                let desig = t
                    .get("designation")
                    .and_then(Value::as_str)
                    .unwrap_or("ISO")
                    .trim();
                let lh = t.get("left_hand").and_then(Value::as_bool).unwrap_or(false);
                if t.get("modeled_3d")
                    .and_then(Value::as_bool)
                    .unwrap_or(false)
                {
                    any_modeled_3d = true;
                }
                let key = if lh && !desig.to_ascii_uppercase().contains("LH") {
                    format!("{desig} LH")
                } else {
                    desig.to_string()
                };
                *auth_groups.entry(key).or_insert(0) += 1;
            } else {
                inferred_count += 1;
            }
        }
        if inferred_count == 0 {
            inferred_count = payload
                .get("heuristic_thread_hints")
                .and_then(Value::as_array)
                .map(Vec::len)
                .unwrap_or(0);
        }
    } else {
        auth_count = payload
            .get("authoritative_thread_count")
            .and_then(Value::as_u64)
            .unwrap_or(0) as usize;
        inferred_count = payload
            .get("inferred_thread_hint_count")
            .and_then(Value::as_u64)
            .unwrap_or(0) as usize;
    }

    if auth_count == 0 && inferred_count == 0 {
        return "keine".to_string();
    }
    let auth_part = if auth_count == 0 {
        "0 echt".to_string()
    } else if auth_groups.is_empty() {
        format!("{auth_count} echt")
    } else {
        let grouped = auth_groups
            .iter()
            .map(|(k, v)| format!("{v}× {k}"))
            .collect::<Vec<_>>()
            .join(", ");
        if any_modeled_3d {
            format!("{grouped} (echt, 3D-Helix)")
        } else {
            format!("{grouped} (echt)")
        }
    };
    if inferred_count > 0 {
        format!("{auth_part} / {inferred_count} vermutet")
    } else {
        auth_part
    }
}

fn format_mesher_human(mesher_used: &str) -> String {
    if mesher_used.contains("Built-in Native") {
        "Integriert Tet10 (eingebaut, ohne Gmsh)".to_string()
    } else if mesher_used.contains("Gmsh") && mesher_used.contains("Tet10") {
        "Gmsh Tet10 (extern)".to_string()
    } else if mesher_used.contains("Gmsh") && mesher_used.contains("Tet4") {
        "Gmsh Tet4 (extern)".to_string()
    } else if mesher_used.contains("Hex8") || mesher_used.contains("Voxel") {
        "Voxel Hex8 (Schnell-Naeherung, nicht verifiziert)".to_string()
    } else if mesher_used.trim().is_empty() {
        "unbekannt".to_string()
    } else {
        sanitize_human_text(mesher_used, 64)
    }
}

fn human_verdict_prefix(payload: &Value, is_error: bool, exit_code: ExitCode) -> &'static str {
    if is_error {
        return "GEHT NICHT (FAIL)";
    }
    if let Some(ov_str) = payload.get("overall_verdict").and_then(Value::as_str) {
        if let Some(ov) = OverallEngineeringVerdict::from_wire_str(ov_str) {
            match ov {
                OverallEngineeringVerdict::Fail | OverallEngineeringVerdict::ReleaseBlocked => {
                    return "GEHT NICHT (FAIL)";
                }
                OverallEngineeringVerdict::NotVerified => {
                    return "NICHT VERIFIZIERT";
                }
                OverallEngineeringVerdict::Pass => {}
            }
        } else {
            let up = ov_str.trim().to_ascii_uppercase();
            if matches!(
                up.as_str(),
                "FAIL" | "RELEASE_BLOCKED" | "BLOCKED" | "REJECTED"
            ) {
                return "GEHT NICHT (FAIL)";
            }
            if matches!(up.as_str(), "NOT_VERIFIED" | "UNVERIFIED") {
                return "NICHT VERIFIZIERT";
            }
        }
    }
    if payload.get("blocking_failed").and_then(Value::as_bool) == Some(true)
        || payload.get("passed").and_then(Value::as_bool) == Some(false)
        || payload.get("target_runout_met").and_then(Value::as_bool) == Some(false)
        || payload
            .get("collision_count")
            .and_then(Value::as_u64)
            .unwrap_or(0)
            > 0
    {
        return "GEHT NICHT (FAIL)";
    }
    if exit_code != ExitCode::SUCCESS {
        "GEHT NICHT (FAIL)"
    } else {
        "GEHT (PASS)"
    }
}

fn human_error_remedy(err_msg: &str) -> Option<&'static str> {
    let lower = err_msg.to_ascii_lowercase();
    if lower.contains("gmsh") {
        Some("Fuer verifiziertes FEM ohne Zusatzprogramm '--mesher auto' oder '--mesher native' verwenden.")
    } else if lower.contains("gewinde") || lower.contains("iso_thread_specs") {
        Some("Gueltige ISO/DIN-Gewindebezeichnung angeben, z.B. M6, M8, M10, M12 oder M12x1.5.")
    } else if lower.contains("workspace root") {
        Some("Pfad innerhalb des aktiven '--workspace-root' Verzeichnisses angeben.")
    } else if lower.contains("material") {
        Some("Gueltigen Werkstoff mit '--material 42CrMo4' (oder 6061, 304, Ti6Al4V) angeben.")
    } else if lower.contains("konflikt") || lower.contains("incompatible") {
        Some("Widerspruechliche Optionen entfernen (z.B. '--json' ODER '--human').")
    } else {
        None
    }
}

fn print_human_error(cmd_label: &str, res: &ToolResult) {
    let err_raw = res
        .payload
        .get("error")
        .and_then(Value::as_str)
        .unwrap_or("Ausfuehrung fehlgeschlagen");
    let err_clean = sanitize_human_text(err_raw, 180);
    println!("GEHT NICHT (FAIL) — {cmd_label}: {err_clean}");
    if let Some(hint) = res
        .payload
        .get("details")
        .and_then(|d| d.get("hint"))
        .and_then(Value::as_str)
        .filter(|s| !s.is_empty())
    {
        println!("Abhilfe    : {}", sanitize_human_text(hint, 160));
    } else if let Some(rem) = human_error_remedy(err_raw) {
        println!("Abhilfe    : {rem}");
    }
    println!("Hinweis: --json zeigt alle technischen Rohdaten.");
}

fn print_human_summary(cmd: &str, res: &ToolResult, exit_code: ExitCode) {
    let cmd_label = match cmd {
        "new" => "Neues Bauteil",
        "add-thread" => "Gewinde",
        "inspect" => "Inspektion",
        "verify" => "Pruefung (Verify)",
        "dfm" => "Fertigbarkeit (DFM)",
        "fem" => "Festigkeit (FEM)",
        "modal" => "Modalanalyse",
        "cam" => "CNC-Programm (CAM)",
        "drawing" => "Zeichnung",
        "export" => "CAD-Export",
        "render" => "3D-Vorschau",
        "topology" => "Topologie",
        "featureworks" => "Feature-Erkennung",
        "assembly" => "Baugruppe",
        "heal" => "Geometrie-Heilung",
        "direct-edit" => "Direktbearbeitung",
        "batch" => "Batch-Lauf",
        "solver-info" => "Solver-Status",
        "tolerance-scan" => "Toleranz-Scan",
        "openfoam" | "cfd" => "OpenFOAM CFD",
        "optimize" => "Optimierung",
        _ => "Befehl",
    };

    if res.is_error {
        print_human_error(cmd_label, res);
        return;
    }

    let p = &res.payload;
    let verdict = human_verdict_prefix(p, res.is_error, exit_code);

    match cmd {
        "new" => {
            let part = p
                .get("part_name")
                .and_then(Value::as_str)
                .unwrap_or("Bauteil");
            let path = p.get("path").and_then(Value::as_str).unwrap_or("");
            let fmt = p.get("format").and_then(Value::as_str).unwrap_or("hcad");
            println!("{verdict} — {cmd_label}: {}", sanitize_human_text(part, 72));
            println!("Datei      : {} ({fmt})", sanitize_human_text(path, 100));
            if let Some(bbox) = extract_bbox_from_payload(p) {
                println!(
                    "Abmessungen: {} | Masse: {} | Werkstoff: {}",
                    format_bbox_human(bbox),
                    format_mass_human(p),
                    format_material_human(p)
                );
            }
            println!("Gewinde    : {}", format_threads_human(p));
            println!("Hinweis: --json zeigt alle technischen Rohdaten.");
        }
        "add-thread" => {
            let desig = p
                .get("thread_designation")
                .and_then(Value::as_str)
                .unwrap_or("ISO");
            let mode_txt = if p
                .get("modeled_3d")
                .and_then(Value::as_bool)
                .unwrap_or(false)
            {
                "3D-Helix"
            } else {
                "symbolisch + PMI"
            };
            let out_p = p.get("output_path").and_then(Value::as_str).unwrap_or("");
            println!("{verdict} — {cmd_label}: {desig} ({mode_txt})");
            println!("Datei      : {}", sanitize_human_text(out_p, 110));
            println!("Gewinde    : {}", format_threads_human(p));
            println!("Hinweis: --json zeigt alle technischen Rohdaten.");
        }
        "inspect" => {
            let part = p
                .get("part_name")
                .and_then(Value::as_str)
                .unwrap_or("Bauteil");
            let dims = extract_bbox_from_payload(p)
                .map(format_bbox_human)
                .unwrap_or_else(|| "n/a".to_string());
            let n_feat = p
                .get("features")
                .and_then(Value::as_array)
                .map(Vec::len)
                .unwrap_or(0);
            let n_faces = p
                .get("mass_properties")
                .and_then(|mp| mp.get("face_count"))
                .and_then(Value::as_u64)
                .unwrap_or(0);
            println!("{verdict} — {cmd_label}: {}", sanitize_human_text(part, 72));
            println!(
                "Abmessungen: {dims} | Masse: {} | Werkstoff: {}",
                format_mass_human(p),
                format_material_human(p)
            );
            println!(
                "Struktur   : {n_feat} Features | {n_faces} Flaechen | Gewinde: {}",
                format_threads_human(p)
            );
            println!("Hinweis: --json zeigt alle technischen Rohdaten.");
        }
        "verify" => {
            let part = p
                .get("part_name")
                .and_then(Value::as_str)
                .unwrap_or("Bauteil");
            let dims = extract_bbox_from_payload(p)
                .map(format_bbox_human)
                .unwrap_or_else(|| "n/a".to_string());
            let passed_c = p.get("passed_count").and_then(Value::as_u64).unwrap_or(0);
            let warn_c = p.get("warn_count").and_then(Value::as_u64).unwrap_or(0);
            let nv_c = p
                .get("not_verified_count")
                .and_then(Value::as_u64)
                .unwrap_or(0);
            let fail_c = p.get("failed_count").and_then(Value::as_u64).unwrap_or(0);
            let total_c = passed_c + warn_c + nv_c + fail_c;
            let rel_allowed = p
                .get("release_allowed")
                .and_then(Value::as_bool)
                .unwrap_or(false);
            let drw_approved = p
                .get("drawing_approval_valid")
                .and_then(Value::as_bool)
                .unwrap_or(false);
            let drw_rel_status = p
                .get("drawing_release_status")
                .and_then(Value::as_str)
                .unwrap_or(if drw_approved {
                    "APPROVED_RELEASED"
                } else {
                    "DRAFT_UNAPPROVED"
                });
            let status_suffix = if rel_allowed && drw_approved {
                "CAD-Check: OK | Zeichnung: FREIGEGEBEN"
            } else if rel_allowed && drw_rel_status == "INVALIDATED_STALE" {
                "CAD-Check: OK | Zeichnung: ENTWURF (Freigabe ungueltig, Neufreigabe noetig)"
            } else if rel_allowed {
                "CAD-Check: OK | Zeichnung: ENTWURF (Fertigungsfreigabe noch offen)"
            } else {
                "Freigabe: GESPERRT"
            };
            println!("{verdict} — {cmd_label}: {}", sanitize_human_text(part, 72));
            println!(
                "Abmessungen: {dims} | Masse: {} | Werkstoff: {}",
                format_mass_human(p),
                format_material_human(p)
            );
            println!(
                "Pruefpunkte: {passed_c}/{total_c} bestanden ({fail_c} Fehler, {nv_c} offen) | {status_suffix}"
            );
            println!("Gewinde    : {}", format_threads_human(p));
            if exit_code != ExitCode::SUCCESS {
                if let Some(checks) = p.get("checks").and_then(Value::as_array) {
                    if let Some(bad) = checks.iter().find(|c| {
                        matches!(
                            c.get("status").and_then(Value::as_str),
                            Some("FAIL" | "NOT_VERIFIED" | "Fail" | "NotVerified")
                        )
                    }) {
                        let cname = bad.get("name").and_then(Value::as_str).unwrap_or("Check");
                        let cmsg = bad
                            .get("detail")
                            .or_else(|| bad.get("message"))
                            .and_then(Value::as_str)
                            .unwrap_or("");
                        println!(
                            "Ursache    : {} — {}",
                            sanitize_human_text(cname, 40),
                            sanitize_human_text(cmsg, 140)
                        );
                    }
                }
                if let Some(hint) = p
                    .get("remediation_hints")
                    .and_then(Value::as_array)
                    .and_then(|a| a.first())
                    .and_then(Value::as_str)
                {
                    println!("Abhilfe    : {}", sanitize_human_text(hint, 140));
                }
            }
            println!("Hinweis: --json zeigt alle technischen Rohdaten.");
        }
        "dfm" => {
            let grade = p.get("grade").and_then(Value::as_str).unwrap_or("-");
            let score = p.get("dfm_score").and_then(Value::as_u64).unwrap_or(0);
            let part = p
                .get("part_name")
                .and_then(Value::as_str)
                .unwrap_or("Bauteil");
            let rem = p
                .get("material_removal_pct")
                .and_then(Value::as_f64)
                .unwrap_or(0.0);
            let bores = p
                .get("detected_bore_count")
                .and_then(Value::as_u64)
                .unwrap_or(0);
            let wt = p.get("wall_thickness_3d");
            let min_w = wt
                .and_then(|w| w.get("min_thickness_mm"))
                .and_then(Value::as_f64)
                .unwrap_or(0.0);
            let allow_w = wt
                .and_then(|w| w.get("min_allowed_mm"))
                .and_then(Value::as_f64)
                .unwrap_or(0.0);
            println!("{verdict} — {cmd_label}: Note {grade} ({score}/100)");
            println!(
                "Bauteil    : {} | Werkstoff: {} | Zerspanung: {rem:.0}%",
                sanitize_human_text(part, 50),
                format_material_human(p)
            );
            println!(
                "Wandstaerke: min {min_w:.2} mm (Grenze {allow_w:.2} mm) | Bohrungen: {bores} | Gewinde: {}",
                format_threads_human(p)
            );
            if let Some(reason) = p
                .get("blocking_reasons")
                .and_then(Value::as_array)
                .and_then(|a| a.first())
                .and_then(Value::as_str)
            {
                println!("Ursache    : {}", sanitize_human_text(reason, 140));
            }
            println!("Hinweis: --json zeigt alle technischen Rohdaten.");
        }
        "fem" => {
            let status = p.get("status").and_then(Value::as_str).unwrap_or("");
            let mesher_raw = p.get("mesher_used").and_then(Value::as_str).unwrap_or("");
            let mesher_h = format_mesher_human(mesher_raw);
            let vm = p
                .get("max_von_mises_mpa")
                .and_then(Value::as_f64)
                .unwrap_or(0.0);
            let sy = p
                .get("yield_strength_mpa")
                .and_then(Value::as_f64)
                .unwrap_or(0.0);
            let sf = p
                .get("min_safety_factor")
                .and_then(Value::as_f64)
                .unwrap_or(0.0);
            let disp = p
                .get("max_displacement_mm")
                .and_then(Value::as_f64)
                .unwrap_or(0.0);
            let elems = p.get("num_elements").and_then(Value::as_u64).unwrap_or(0);
            let nodes = p.get("num_nodes").and_then(Value::as_u64).unwrap_or(0);
            let first_err = p
                .get("errors")
                .and_then(Value::as_array)
                .and_then(|a| a.first())
                .and_then(Value::as_str);

            if status == "MeshingFailed" || (elems == 0 && first_err.is_some()) {
                let msg = first_err.unwrap_or("Vernetzung fehlgeschlagen");
                println!("{verdict} — {cmd_label}: {}", sanitize_human_text(msg, 150));
                if let Some(rem) = human_error_remedy(msg) {
                    println!("Abhilfe    : {rem}");
                }
            } else {
                let headline = if exit_code == ExitCode::SUCCESS {
                    format!("Sicherheitsfaktor {sf:.2} (Freigabe ok)")
                } else if verdict == "NICHT VERIFIZIERT" {
                    format!("Naeherung (SF ca. {sf:.2}, keine Freigabe)")
                } else if sf > 0.0 && sf < 1.0 {
                    format!("Ueberlast — Sicherheitsfaktor {sf:.2} < 1.0")
                } else {
                    format!("Sicherheitsfaktor {sf:.2} (Freigabe gesperrt)")
                };
                println!("{verdict} — {cmd_label}: {headline}");
                println!(
                    "Spannung   : max {vm:.1} MPa (Streckgrenze {sy:.0} MPa) | Verformung: {disp:.4} mm"
                );
                println!("Vernetzer  : {mesher_h} | {elems} Elemente, {nodes} Knoten");
                if let Some(jc) = p.get("tet10_jacobian_cert").filter(|v| v.is_object()) {
                    let pos = jc
                        .get("certified_positive_elements")
                        .and_then(Value::as_u64)
                        .unwrap_or(0);
                    let tot = jc
                        .get("total_elements")
                        .and_then(Value::as_u64)
                        .unwrap_or(0);
                    let inv = jc
                        .get("certified_inverted_elements")
                        .and_then(Value::as_u64)
                        .unwrap_or(0);
                    println!("Netz-Pruef.: {pos}/{tot} Tet10 positiv ({inv} invertiert)");
                }
                if exit_code != ExitCode::SUCCESS {
                    if verdict == "NICHT VERIFIZIERT" {
                        println!("Abhilfe    : '--mesher auto' oder '--mesher native' fuer verifizierte Tet10-Berechnung nutzen.");
                    } else if sf > 0.0 && sf < 1.0 {
                        println!("Abhilfe    : Last reduzieren, Wandstaerke erhoehen oder festeren Werkstoff waehlen.");
                    } else if let Some(err_txt) = first_err {
                        println!("Ursache    : {}", sanitize_human_text(err_txt, 140));
                    }
                }
            }
            println!("Hinweis: --json zeigt alle technischen Rohdaten.");
        }
        "modal" => {
            let mode_cnt = p.get("mode_count").and_then(Value::as_u64).unwrap_or(0);
            let mesher_h =
                format_mesher_human(p.get("mesher_used").and_then(Value::as_str).unwrap_or(""));
            println!("{verdict} — {cmd_label}: {mode_cnt} Eigenmoden");
            if let Some(modes) = p.get("modes").and_then(Value::as_array) {
                let freqs = modes
                    .iter()
                    .take(4)
                    .filter_map(|m| m.get("frequency_hz").and_then(Value::as_f64))
                    .map(|f| format!("{f:.0} Hz"))
                    .collect::<Vec<_>>()
                    .join(", ");
                if !freqs.is_empty() {
                    println!("Eigenfreq. : {freqs} | Vernetzer: {mesher_h}");
                }
            }
            if let Some(cb) = p.get("campbell_diagram").filter(|v| v.is_object()) {
                let rpm = cb
                    .get("operating_rpm")
                    .and_then(Value::as_f64)
                    .unwrap_or(0.0);
                let rel = cb
                    .get("operational_release_allowed")
                    .and_then(Value::as_bool)
                    .unwrap_or(false);
                println!(
                    "Campbell   : {rpm:.0} rpm | Betriebsfreigabe: {}",
                    if rel { "ja" } else { "nein" }
                );
            }
            println!("Hinweis: --json zeigt alle technischen Rohdaten.");
        }
        "cam" => {
            let ctrl = p
                .get("controller_label")
                .or_else(|| p.get("controller"))
                .and_then(Value::as_str)
                .unwrap_or("CNC");
            let out_p = p
                .get("output_path")
                .or_else(|| p.get("requested_output_path"))
                .and_then(Value::as_str)
                .unwrap_or("(nur Vorschau)");
            let lines = p.get("gcode_lines").and_then(Value::as_u64).unwrap_or(0);
            let bytes = p
                .get("bytes_written")
                .or_else(|| p.get("gcode_bytes"))
                .and_then(Value::as_u64)
                .unwrap_or(0);
            let time_min = p
                .get("estimated_cycle_time_min")
                .and_then(Value::as_f64)
                .unwrap_or(0.0);
            let n_ops = p
                .get("operations")
                .and_then(Value::as_array)
                .map(Vec::len)
                .unwrap_or(0);
            println!("{verdict} — {cmd_label}: {}", sanitize_human_text(ctrl, 60));
            println!(
                "Datei      : {} ({lines} Zeilen, {})",
                sanitize_human_text(out_p, 85),
                format_bytes_human(bytes)
            );
            println!(
                "Laufzeit   : ca. {time_min:.1} min | Operationen: {n_ops} | Gewinde: {}",
                format_threads_human(p)
            );
            if let Some(blk) = p.get("export_blocked_error").and_then(Value::as_str) {
                println!("Ursache    : {}", sanitize_human_text(blk, 140));
            }
            println!("Hinweis: --json zeigt alle technischen Rohdaten.");
        }
        "drawing" => {
            let fmt = p
                .get("format")
                .and_then(Value::as_str)
                .unwrap_or("svg")
                .to_ascii_uppercase();
            let sheet = p.get("sheet_size").and_then(Value::as_str).unwrap_or("A4");
            let scale_label = p
                .get("scale_label")
                .and_then(Value::as_str)
                .map(str::trim)
                .filter(|s| !s.is_empty());
            let out_p = p.get("output_path").and_then(Value::as_str).unwrap_or("");
            let bytes = p.get("bytes_written").and_then(Value::as_u64).unwrap_or(0);
            let views = p.get("view_count").and_then(Value::as_u64).unwrap_or(0);
            let show_ht = p
                .get("show_hole_table")
                .and_then(Value::as_bool)
                .unwrap_or(true);
            let ht_cnt = p
                .get("hole_table_count")
                .and_then(Value::as_u64)
                .unwrap_or(0);
            if let Some(scale) = scale_label {
                println!(
                    "{verdict} — {cmd_label} ({fmt}): Blatt {sheet} | Massstab {}",
                    sanitize_human_text(scale, 24)
                );
            } else {
                println!("{verdict} — {cmd_label} ({fmt}): Blatt {sheet}");
            }
            println!(
                "Datei      : {} ({}) | Ansichten: {views} | Masse: {}",
                sanitize_human_text(out_p, 80),
                format_bytes_human(bytes),
                format_mass_human(p)
            );
            let ht_txt = if show_ht {
                format!("sichtbar ({ht_cnt} Eintraege)")
            } else {
                "ausgeblendet".to_string()
            };
            println!(
                "Bohrungstab: {ht_txt} | Gewinde: {}",
                format_threads_human(p)
            );
            let approval_valid = p
                .get("approval_valid")
                .and_then(Value::as_bool)
                .unwrap_or(false);
            let drw_rel_status = p
                .get("drawing_release_status")
                .and_then(Value::as_str)
                .unwrap_or(if approval_valid {
                    "APPROVED_RELEASED"
                } else {
                    "DRAFT_UNAPPROVED"
                });
            let freigabe_txt = if approval_valid {
                "FREIGEGEBEN (Fertigungszeichnung gueltig)"
            } else if drw_rel_status == "INVALIDATED_STALE" {
                "ENTWURF — Freigabe nach Aenderung ungueltig (Neufreigabe noetig)"
            } else {
                "ENTWURF (keine Fertigungsfreigabe — CAD-Export OK)"
            };
            println!("Freigabe   : {freigabe_txt}");
            println!("Hinweis: --json zeigt alle technischen Rohdaten.");
        }
        "export" => {
            let fmt = p
                .get("format")
                .and_then(Value::as_str)
                .unwrap_or("CAD")
                .to_ascii_uppercase();
            let out_p = p.get("output_path").and_then(Value::as_str).unwrap_or("");
            let bytes = p.get("bytes_written").and_then(Value::as_u64).unwrap_or(0);
            println!(
                "{verdict} — {cmd_label} ({fmt}): {}",
                sanitize_human_text(out_p, 90)
            );
            println!(
                "Groesse    : {} | Werkstoff: {} | Masse: {}",
                format_bytes_human(bytes),
                format_material_human(p),
                format_mass_human(p)
            );
            println!("Hinweis: --json zeigt alle technischen Rohdaten.");
        }
        "render" => {
            let out_p = p.get("output_path").and_then(Value::as_str).unwrap_or("");
            let preset = p.get("preset").and_then(Value::as_str).unwrap_or("quad");
            let w = p.get("width").and_then(Value::as_u64).unwrap_or(0);
            let h = p.get("height").and_then(Value::as_u64).unwrap_or(0);
            let bytes = p.get("png_bytes").and_then(Value::as_u64).unwrap_or(0);
            println!(
                "{verdict} — {cmd_label}: {}",
                sanitize_human_text(out_p, 90)
            );
            println!(
                "Ansicht    : {preset} | Aufloesung: {w}×{h} px | Groesse: {}",
                format_bytes_human(bytes)
            );
            println!("Hinweis: --json zeigt alle technischen Rohdaten.");
        }
        "topology" => {
            let nf = p
                .get("faces")
                .and_then(Value::as_array)
                .map(Vec::len)
                .or_else(|| {
                    p.get("total_faces")
                        .and_then(Value::as_u64)
                        .map(|n| n as usize)
                })
                .unwrap_or(0);
            let ne = p
                .get("edges")
                .and_then(Value::as_array)
                .map(Vec::len)
                .or_else(|| {
                    p.get("total_edges")
                        .and_then(Value::as_u64)
                        .map(|n| n as usize)
                })
                .unwrap_or(0);
            println!("{verdict} — {cmd_label}: {nf} Flaechen, {ne} Kanten");
            println!("Gewinde    : {}", format_threads_human(p));
            println!("Hinweis: --json zeigt alle technischen Rohdaten.");
        }
        "featureworks" => {
            let part = p
                .get("part_name")
                .and_then(Value::as_str)
                .unwrap_or("Bauteil");
            let holes = p.get("hole_count").and_then(Value::as_u64).unwrap_or(0);
            let fillets = p.get("fillet_count").and_then(Value::as_u64).unwrap_or(0);
            let chamfers = p.get("chamfer_count").and_then(Value::as_u64).unwrap_or(0);
            let pockets = p.get("pocket_count").and_then(Value::as_u64).unwrap_or(0);
            println!("{verdict} — {cmd_label}: {}", sanitize_human_text(part, 72));
            println!(
                "Erkannt    : {holes} Bohrungen, {fillets} Verrundungen, {chamfers} Fasen, {pockets} Taschen"
            );
            println!("Gewinde    : {}", format_threads_human(p));
            println!("Hinweis: --json zeigt alle technischen Rohdaten.");
        }
        "assembly" => {
            let name = p
                .get("assembly_name")
                .and_then(Value::as_str)
                .unwrap_or("Baugruppe");
            let comps = p
                .get("component_count")
                .and_then(Value::as_u64)
                .or_else(|| {
                    p.get("bom")
                        .and_then(Value::as_array)
                        .map(|a| a.len() as u64)
                })
                .unwrap_or(0);
            let all_mat = p
                .get("all_materials_verified")
                .and_then(Value::as_bool)
                .unwrap_or(false);
            let collision_count = p
                .get("collision_count")
                .and_then(Value::as_u64)
                .unwrap_or(0);
            let min_clear = p
                .get("min_clearance_mm")
                .and_then(Value::as_f64)
                .filter(|v| v.is_finite());
            println!("{verdict} — {cmd_label}: {}", sanitize_human_text(name, 72));
            println!(
                "Umfang     : {comps} Komponenten | Masse: {} | Werkstoffe verifiziert: {}",
                format_mass_human(p),
                if all_mat { "ja" } else { "nein" }
            );
            if let Some(mc) = min_clear {
                println!("Kollisionen: {collision_count} | Min. Spalt: {mc:.3} mm");
            } else {
                println!("Kollisionen: {collision_count}");
            }
            if collision_count > 0 {
                if let Some(cols) = p.get("collisions").and_then(Value::as_array) {
                    let pairs: Vec<String> = cols
                        .iter()
                        .take(4)
                        .map(|c| {
                            let a = c
                                .get("comp_a_name")
                                .and_then(Value::as_str)
                                .unwrap_or("KompA");
                            let b = c
                                .get("comp_b_name")
                                .and_then(Value::as_str)
                                .unwrap_or("KompB");
                            let vol = c
                                .get("interference_volume_mm3")
                                .and_then(Value::as_f64)
                                .unwrap_or(0.0);
                            format!(
                                "{} <-> {} ({vol:.1} mm3)",
                                sanitize_human_text(a, 28),
                                sanitize_human_text(b, 28)
                            )
                        })
                        .collect();
                    if !pairs.is_empty() {
                        println!("Paare      : {}", pairs.join(", "));
                    }
                }
            }
            println!("Hinweis: --json zeigt alle technischen Rohdaten.");
        }
        "heal" | "direct-edit" => {
            let action = p.get("action").and_then(Value::as_str).unwrap_or(cmd);
            let fb = p.get("faces_before").and_then(Value::as_u64).unwrap_or(0);
            let fa = p.get("faces_after").and_then(Value::as_u64).unwrap_or(0);
            println!("{verdict} — {cmd_label}: {action}");
            println!("Flaechen   : {fb} -> {fa}");
            println!("Hinweis: --json zeigt alle technischen Rohdaten.");
        }
        "batch" => {
            let exec = p.get("steps_executed").and_then(Value::as_u64).unwrap_or(0);
            let tot = p.get("steps_total").and_then(Value::as_u64).unwrap_or(0);
            println!("{verdict} — {cmd_label}: {exec}/{tot} Schritte ausgefuehrt");
            if let Some(results) = p.get("results").and_then(Value::as_array) {
                if let Some(bad) = results
                    .iter()
                    .find(|r| r.get("step_failed").and_then(Value::as_bool) == Some(true))
                {
                    let tool = bad.get("tool").and_then(Value::as_str).unwrap_or("step");
                    let reason = bad
                        .get("failure_reason")
                        .and_then(Value::as_str)
                        .unwrap_or("Fehler");
                    println!("Ursache    : {tool} — {}", sanitize_human_text(reason, 120));
                }
            }
            println!("Hinweis: --json zeigt alle technischen Rohdaten.");
        }
        "solver-info" => print_solver_info_human(p),
        "tolerance-scan" => print_tolerance_scan_human(p, verdict),
        "openfoam" | "cfd" => print_openfoam_human(p, verdict),
        "optimize" => print_optimize_human(p, verdict),
        _ => {
            println!("{verdict} — {cmd_label}");
            println!("Hinweis: --json zeigt alle technischen Rohdaten.");
        }
    }
}

fn emit_command_result(
    cmd: &str,
    res: &ToolResult,
    exit_code: ExitCode,
    mode: CliOutputMode,
) -> ExitCode {
    match mode {
        CliOutputMode::Json => print_json_payload(&res.payload),
        CliOutputMode::Human => print_human_summary(cmd, res, exit_code),
    }
    exit_code
}

fn print_result_with_mode(cmd: &str, res: &ToolResult, mode: CliOutputMode) -> ExitCode {
    let code = evaluate_standard_exit_code(res);
    emit_command_result(cmd, res, code, mode)
}

fn print_verify_result_with_mode(res: &ToolResult, mode: CliOutputMode) -> ExitCode {
    let code = evaluate_verify_exit_code(res);
    emit_command_result("verify", res, code, mode)
}

fn print_cam_result_with_mode(res: &ToolResult, mode: CliOutputMode) -> ExitCode {
    let code = evaluate_cam_exit_code(res);
    emit_command_result("cam", res, code, mode)
}

fn is_cli_fem_modal_verified(res: &ToolResult) -> bool {
    if res.is_error {
        return false;
    }
    if evaluate_solver_tool_exit_code(res) != ExitCode::SUCCESS {
        return false;
    }
    if let Some(v_str) = res.payload.get("overall_verdict").and_then(Value::as_str) {
        if !matches!(
            OverallEngineeringVerdict::from_wire_str(v_str),
            Some(OverallEngineeringVerdict::Pass)
        ) {
            return false;
        }
    } else {
        let is_non_static_multiphysics = res
            .payload
            .get("analysis_type")
            .and_then(Value::as_str)
            .is_some_and(|at| {
                matches!(
                    at,
                    "thermal"
                        | "thermomechanical"
                        | "elastoplastic"
                        | "nlgeom"
                        | "buckling"
                        | "adaptive_convergence"
                )
            });
        if !is_non_static_multiphysics {
            return false;
        }
    }
    if res.payload.get("release_bindable").and_then(Value::as_bool) == Some(false) {
        return false;
    }
    if res
        .payload
        .get("safety_release_allowed")
        .and_then(Value::as_bool)
        == Some(false)
    {
        return false;
    }
    if res
        .payload
        .get("operational_release_allowed")
        .and_then(Value::as_bool)
        == Some(false)
    {
        return false;
    }
    if res.payload.get("passed").and_then(Value::as_bool) == Some(false) {
        return false;
    }
    if let Some(pv_verdict) = res
        .payload
        .get("physical_validity")
        .and_then(|pv| pv.get("verdict"))
        .and_then(Value::as_str)
    {
        if !matches!(
            pv_verdict,
            "VALID_SMALL_STRAIN_WITHIN_YIELD" | "VALID_WITHIN_PHYSICAL_ENVELOPE"
        ) {
            return false;
        }
    }
    let has_combined_verdict = res
        .payload
        .get("combined_verdict")
        .is_some_and(Value::is_object);
    if let Some(cv) = res
        .payload
        .get("combined_verdict")
        .filter(|v| v.is_object())
    {
        let cv_pass = cv
            .get("overall_verdict")
            .and_then(Value::as_str)
            .and_then(OverallEngineeringVerdict::from_wire_str)
            .is_some_and(OverallEngineeringVerdict::is_pass);
        if !cv_pass
            || cv.get("overall_passed").and_then(Value::as_bool) != Some(true)
            || cv
                .get("operational_release_allowed")
                .and_then(Value::as_bool)
                != Some(true)
        {
            return false;
        }
    }
    if let Some(cb) = res
        .payload
        .get("campbell_diagram")
        .filter(|v| v.is_object())
    {
        let cb_pv_ok = cb
            .get("physical_validity")
            .and_then(|pv| pv.get("verdict"))
            .and_then(Value::as_str)
            .is_none_or(|v| v == "VALID_WITHIN_PHYSICAL_ENVELOPE");
        if !cb_pv_ok {
            return false;
        }
        if has_combined_verdict {
            if cb
                .get("within_reduced_1d_operating_envelope")
                .and_then(Value::as_bool)
                == Some(false)
            {
                return false;
            }
        } else {
            let cb_pass = cb
                .get("overall_verdict")
                .and_then(Value::as_str)
                .and_then(OverallEngineeringVerdict::from_wire_str)
                .is_some_and(OverallEngineeringVerdict::is_pass);
            let cb_status_pass = cb
                .get("status")
                .and_then(Value::as_str)
                .is_some_and(|s| s.eq_ignore_ascii_case("pass"));
            if !cb_pass
                || !cb_status_pass
                || cb.get("passed").and_then(Value::as_bool) != Some(true)
                || cb
                    .get("operational_release_allowed")
                    .and_then(Value::as_bool)
                    != Some(true)
            {
                return false;
            }
        }
    }
    if let Some(conv) = res.payload.get("convergence").filter(|v| v.is_object()) {
        if conv.get("converged").and_then(Value::as_bool) != Some(true) {
            return false;
        }
    }
    true
}

fn finalize_cli_fem_modal_result(mut res: ToolResult) -> (ToolResult, ExitCode) {
    if res.is_error {
        if let Some(obj) = res.payload.as_object_mut() {
            obj.insert("ok".into(), json!(false));
            obj.insert("transport_ok".into(), json!(false));
            obj.insert("verified".into(), json!(false));
        }
        return (res, ExitCode::FAILURE);
    }
    let verified = is_cli_fem_modal_verified(&res);
    if let Some(obj) = res.payload.as_object_mut() {
        obj.insert("transport_ok".into(), json!(true));
        obj.insert("verified".into(), json!(verified));
        obj.insert("ok".into(), json!(verified));
    }
    let code = if verified {
        ExitCode::SUCCESS
    } else {
        ExitCode::FAILURE
    };
    (res, code)
}

fn print_fem_modal_result_with_mode(cmd: &str, res: ToolResult, mode: CliOutputMode) -> ExitCode {
    let (finalized, code) = finalize_cli_fem_modal_result(res);
    emit_command_result(cmd, &finalized, code, mode)
}

fn print_dfm_result_with_mode(
    res: &ToolResult,
    report_only: bool,
    mode: CliOutputMode,
) -> ExitCode {
    let code = evaluate_dfm_exit_code(res, report_only);
    emit_command_result("dfm", res, code, mode)
}

fn extract_global_options_with_env(
    raw_args: &[String],
    env_ws: Option<std::ffi::OsString>,
    env_fmt: Option<&str>,
    stdout_is_tty: bool,
) -> Result<(Vec<String>, GlobalCliOptions), GlobalFlagError> {
    let mut filtered = Vec::with_capacity(raw_args.len());
    let mut cli_ws_root: Option<PathBuf> = None;
    let mut cli_json = false;
    let mut cli_human = false;
    let mut end_of_flags = false;
    let mut i = 0;
    while i < raw_args.len() {
        let arg = raw_args[i].as_str();
        if end_of_flags {
            filtered.push(raw_args[i].clone());
            i += 1;
            continue;
        }
        if arg == "--" {
            end_of_flags = true;
            filtered.push(raw_args[i].clone());
            i += 1;
            continue;
        }
        if arg == "--json" {
            if cli_json {
                return Err(GlobalFlagError::UsageConflict(ToolResult::err(
                    "Duplicate global flag '--json'",
                    json!({ "flag": "--json" }),
                )));
            }
            cli_json = true;
            i += 1;
            continue;
        }
        if matches!(arg, "--human" | "--summary" | "--short") {
            if cli_human {
                return Err(GlobalFlagError::UsageConflict(ToolResult::err(
                    format!("Duplicate global output format flag '{arg}'"),
                    json!({ "flag": arg }),
                )));
            }
            cli_human = true;
            i += 1;
            continue;
        }
        if arg.starts_with("--json=")
            || arg.starts_with("--human=")
            || arg.starts_with("--summary=")
            || arg.starts_with("--short=")
        {
            return Err(GlobalFlagError::UsageConflict(ToolResult::err(
                format!("Boolean global flag '{arg}' does not accept a value"),
                json!({ "flag": arg }),
            )));
        }
        if arg == "--workspace-root" {
            if cli_ws_root.is_some() {
                return Err(GlobalFlagError::Standard(ToolResult::err(
                    "Duplicate global flag '--workspace-root'",
                    json!({ "flag": "--workspace-root" }),
                )));
            }
            let Some(next) = raw_args.get(i + 1) else {
                return Err(GlobalFlagError::Standard(ToolResult::err(
                    "Missing directory value for '--workspace-root'",
                    json!({ "flag": "--workspace-root" }),
                )));
            };
            let trimmed = next.trim();
            if trimmed.is_empty() || trimmed.starts_with('-') {
                return Err(GlobalFlagError::Standard(ToolResult::err(
                    format!("Missing or invalid directory value '{next}' for '--workspace-root'"),
                    json!({ "flag": "--workspace-root", "value": next }),
                )));
            }
            cli_ws_root = Some(PathBuf::from(trimmed));
            i += 2;
            continue;
        }
        if let Some(rest) = arg.strip_prefix("--workspace-root=") {
            if cli_ws_root.is_some() {
                return Err(GlobalFlagError::Standard(ToolResult::err(
                    "Duplicate global flag '--workspace-root'",
                    json!({ "flag": "--workspace-root" }),
                )));
            }
            let trimmed = rest.trim();
            if trimmed.is_empty() {
                return Err(GlobalFlagError::Standard(ToolResult::err(
                    "Missing directory value for '--workspace-root='",
                    json!({ "flag": "--workspace-root=" }),
                )));
            }
            cli_ws_root = Some(PathBuf::from(trimmed));
            i += 1;
            continue;
        }
        if arg.starts_with("--workspace-")
            || arg == "--workspace"
            || arg.starts_with("--workspace=")
        {
            return Err(GlobalFlagError::Standard(ToolResult::err(
                format!(
                    "Unknown workspace flag '{arg}' (expected '--workspace-root <DIR>' or '--workspace-root=<DIR>')"
                ),
                json!({ "flag": arg }),
            )));
        }
        filtered.push(raw_args[i].clone());
        i += 1;
    }

    let output_mode = resolve_cli_output_mode(cli_json, cli_human, env_fmt, stdout_is_tty)
        .map_err(|msg| {
            GlobalFlagError::UsageConflict(ToolResult::err(
                msg,
                json!({ "flag": "--json/--human", "env": "HAINBUCH_CLI_FORMAT" }),
            ))
        })?;
    let explicit_output_override =
        cli_json || cli_human || env_fmt.is_some_and(|s| !s.trim().is_empty());

    let ws_root = if let Some(p) = cli_ws_root {
        Some(p)
    } else if let Some(os_val) = env_ws.filter(|v| !v.is_empty()) {
        if let Some(s) = os_val.to_str() {
            let trimmed = s.trim();
            if trimmed.is_empty() {
                return Err(GlobalFlagError::Standard(ToolResult::err(
                    "HAINBUCH_WORKSPACE_ROOT cannot be whitespace-only",
                    json!({ "env": "HAINBUCH_WORKSPACE_ROOT" }),
                )));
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
                return Err(GlobalFlagError::Standard(ToolResult::err(
                    format!("Workspace root '{}' is not a directory", canon.display()),
                    json!({ "workspace_root": root.to_string_lossy() }),
                )));
            }
            Err(e) => {
                return Err(GlobalFlagError::Standard(ToolResult::err(
                    format!(
                        "Workspace root '{}' cannot be resolved: {e}",
                        root.display()
                    ),
                    json!({ "workspace_root": root.to_string_lossy() }),
                )));
            }
        }
    }

    Ok((
        filtered,
        GlobalCliOptions {
            workspace_root: ws_root,
            output_mode,
            explicit_output_override,
        },
    ))
}

#[cfg(test)]
fn extract_global_flags_with_env(
    raw_args: &[String],
    env_ws: Option<std::ffi::OsString>,
) -> Result<(Vec<String>, Option<PathBuf>), ToolResult> {
    extract_global_options_with_env(raw_args, env_ws, None, false)
        .map(|(args, opts)| (args, opts.workspace_root))
        .map_err(|e| match e {
            GlobalFlagError::Standard(r) | GlobalFlagError::UsageConflict(r) => r,
        })
}

fn extract_global_options(
    raw_args: &[String],
) -> Result<(Vec<String>, GlobalCliOptions), GlobalFlagError> {
    let env_fmt = std::env::var("HAINBUCH_CLI_FORMAT").ok();
    let stdout_is_tty = std::io::stdout().is_terminal();
    extract_global_options_with_env(
        raw_args,
        std::env::var_os("HAINBUCH_WORKSPACE_ROOT"),
        env_fmt.as_deref(),
        stdout_is_tty,
    )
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

fn open_session_with_material_and_refresh(
    path: &str,
    material_opt: Option<&str>,
    confirm_linked_source_refresh: bool,
    ws_root: Option<PathBuf>,
) -> Result<AgentSession, ToolResult> {
    if path.to_ascii_lowercase().ends_with(".hcasm") && material_opt.is_some() {
        return Err(ToolResult::err(
            "Flag '--material' cannot assign a single part material to an assembly (.hcasm); use 'hainbuch-cli assembly <file.hcasm> --set-material <COMP_ID>=<MAT>' for per-component source-bound material assignment",
            json!({ "path": path, "flag": "--material" }),
        ));
    }
    if let Some(raw) = material_opt {
        validate_material(raw)?;
    }
    if confirm_linked_source_refresh {
        let mut sess = new_cli_session(ws_root);
        let mut open_args = json!({
            "path": path,
            "confirm_linked_source_refresh": true,
        });
        if let Some(raw) = material_opt {
            open_args["material"] = json!(raw);
        }
        let res = sess.call_tool("cad_open", &open_args);
        return if res.is_error { Err(res) } else { Ok(sess) };
    }
    let parsed_mat = match material_opt {
        Some(raw) => match hainbuch_core::MaterialKind::from_str_alias(raw) {
            Some(m) => Some(m),
            None => {
                return Err(ToolResult::err(
                    format!("Invalid value '{raw}' for '--material'"),
                    json!({ "flag": "--material", "value": raw }),
                ));
            }
        },
        None => None,
    };
    let mut sess = open_session(path, ws_root)?;
    if let Some(mat) = parsed_mat {
        sess.set_material(mat);
    }
    Ok(sess)
}

fn run_batch_with_opts(
    script_path: &str,
    continue_on_error: bool,
    ws_root: Option<PathBuf>,
) -> ToolResult {
    let mut sess = new_cli_session(ws_root);
    // Enforce fail-closed verification/stale-PASS gating for release-controlled artifacts
    // (`cad_save`, `cad_export`, `cad_cam_generate`, `cad_generate_drawing`) once any
    // verification gate runs in the batch (normal draft saves without verify stay allowed).
    sess.set_enforce_verification_gate(true);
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
    let mut saw_verification = false;
    let mut worst_verdict: Option<OverallEngineeringVerdict> = None;

    let merge_verdict = |cur: Option<OverallEngineeringVerdict>,
                         next: OverallEngineeringVerdict|
     -> Option<OverallEngineeringVerdict> {
        let rank = |v: OverallEngineeringVerdict| -> u8 {
            match v {
                OverallEngineeringVerdict::Pass => 0,
                OverallEngineeringVerdict::ReleaseBlocked => 1,
                OverallEngineeringVerdict::NotVerified => 2,
                OverallEngineeringVerdict::Fail => 3,
            }
        };
        match cur {
            None => Some(next),
            Some(prev) => {
                if rank(next) >= rank(prev) {
                    Some(next)
                } else {
                    Some(prev)
                }
            }
        }
    };

    for (idx, step) in steps.iter().enumerate() {
        let Some(step_obj) = step.as_object() else {
            any_err = true;
            worst_verdict = merge_verdict(worst_verdict, OverallEngineeringVerdict::Fail);
            let err_res = ToolResult::err(
                format!("Batch step #{idx} must be a JSON object"),
                json!({ "step": idx }),
            );
            results.push(json!({
                "step": idx,
                "tool": "",
                "is_error": true,
                "step_failed": true,
                "failure_reason": err_res.payload["error"],
                "result": err_res.payload,
            }));
            if !continue_on_error {
                break;
            }
            continue;
        };
        let tool = step_obj.get("tool").and_then(|v| v.as_str()).unwrap_or("");
        let tool_args = match step_obj.get("args") {
            None | Some(Value::Null) => json!({}),
            Some(v) => v.clone(),
        };
        if tool == "cad_verify_engineering" {
            saw_verification = true;
        }
        let res = sess.call_tool(tool, &tool_args);
        let (failure_reason, step_verdict) = evaluate_batch_step_failure(tool, &res);
        let step_failed = failure_reason.is_some();
        if matches!(tool, "cad_dfm_check" | "cad_run_fem" | "cad_modal_analysis") && step_failed {
            saw_verification = true;
            sess.engage_verification_gate_failed(
                failure_reason
                    .clone()
                    .unwrap_or_else(|| format!("{tool} failed")),
            );
        }
        if let Some(v) = step_verdict {
            worst_verdict = merge_verdict(worst_verdict, v);
        }
        if step_failed {
            any_err = true;
        }
        results.push(json!({
            "step": idx,
            "tool": tool,
            "is_error": res.is_error,
            "step_failed": step_failed,
            "failure_reason": failure_reason,
            "result": res.payload,
        }));
        if step_failed && !continue_on_error {
            break;
        }
    }

    let overall_verdict: Option<OverallEngineeringVerdict> = if any_err {
        worst_verdict.or(Some(OverallEngineeringVerdict::Fail))
    } else if saw_verification {
        if sess.is_verification_valid_for_current_model() {
            Some(OverallEngineeringVerdict::Pass)
        } else {
            // Verification ran earlier, then model changed without re-verification; no gated
            // artifact was written, so report NotVerified transparently without claiming PASS.
            Some(OverallEngineeringVerdict::NotVerified)
        }
    } else {
        None
    };

    ToolResult {
        payload: json!({
            "ok": !any_err,
            "overall_verdict": overall_verdict,
            "steps_total": steps.len(),
            "steps_executed": results.len(),
            "stopped_early": results.len() < steps.len(),
            "continue_on_error": continue_on_error,
            "verification_gate_engaged": sess.verification_gate_engaged(),
            "verification_valid_for_current_model": sess.is_verification_valid_for_current_model(),
            "results": results,
        }),
        image_png_base64: None,
        is_error: any_err,
    }
}

#[cfg(test)]
fn run_batch_command(script_path: &str, args: &[String], ws_root: Option<PathBuf>) -> ToolResult {
    let mut tokens = vec![script_path.to_string()];
    let extra = if args.first().map(String::as_str) == Some("batch") {
        args.get(2..).unwrap_or(&[])
    } else {
        args
    };
    tokens.extend(extra.iter().cloned());
    let parsed = match parse_command_args(&SPEC_BATCH, &tokens) {
        Ok(ParseOutcome::Parsed(p)) => p,
        Ok(ParseOutcome::Help) => {
            return ToolResult::ok(json!({ "ok": true, "usage": SPEC_BATCH.usage }))
        }
        Err(e) => return e,
    };
    run_batch_with_opts(script_path, parsed.has("--continue-on-error"), ws_root)
}

fn run_tolerance_scan_parsed(parsed: &ParsedArgs, ws_root: Option<PathBuf>) -> ToolResult {
    let Some(path) = parsed.positionals.first().map(String::as_str) else {
        return ToolResult::err(
            format!(
                "Missing required input file for 'tolerance-scan'. Usage: {}",
                SPEC_TOLERANCE_SCAN.usage
            ),
            json!({
                "command": "tolerance-scan",
                "usage": SPEC_TOLERANCE_SCAN.usage,
            }),
        );
    };

    let rpm = match parsed.f64_non_negative("--rpm") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let draw_force = match parsed.f64_non_negative("--draw-force") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let target_runout = match parsed.f64_positive("--target-runout") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let samples = match parsed.u64_positive("--samples") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let seed = match parsed.u64("--seed") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let grid_res = match parsed.u64_positive("--grid-res") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let timeout_secs = match parsed.u64_positive("--timeout") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let calculix_out = parsed.val("--calculix-out");
    let run_ccx = parsed.has("--run-ccx");
    let single_body = parsed.has("--single-body");
    let explicit_mode = match parsed.val("--mode") {
        Some(raw) => match validate_tolerance_scan_mode(raw) {
            Ok(m) => Some(m),
            Err(e) => return e,
        },
        None => None,
    };
    let mode = match (explicit_mode, run_ccx) {
        (Some("export_calculix"), true) => "run_calculix",
        (Some("scan"), true) => "full",
        (Some("defeature_preview" | "clamping_curve" | "monte_carlo_3d"), true) => {
            return ToolResult::err(
                "Incompatible flags: '--run-ccx' cannot be combined with '--mode defeature_preview|clamping_curve|monte_carlo_3d' (use '--mode full' or '--mode run_calculix')",
                json!({}),
            );
        }
        (Some(m), _) => m,
        (None, true) => "full",
        (None, false) if calculix_out.is_some() => "full",
        (None, false) => "scan",
    };

    let mut sess = match open_session(path, ws_root) {
        Ok(s) => s,
        Err(e) => return e,
    };

    let is_hcasm = path.to_ascii_lowercase().ends_with(".hcasm");
    let mut scan_args = json!({
        "mode": mode,
        "auto_defeature": !parsed.has("--no-defeature"),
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
    if let Some(v) = seed {
        scan_args["halton_seed"] = json!(v);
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
    if parsed.has("--refresh-probe") {
        scan_args["refresh_solver_probe"] = json!(true);
    }

    sess.call_tool("cad_tolerance_scan", &scan_args)
}

#[cfg(test)]
fn run_tolerance_scan_command(args: &[String], ws_root: Option<PathBuf>) -> ToolResult {
    let tokens = args.get(1..).unwrap_or(&[]);
    let parsed = match parse_command_args(&SPEC_TOLERANCE_SCAN, tokens) {
        Ok(ParseOutcome::Parsed(p)) => p,
        Ok(ParseOutcome::Help) => {
            return ToolResult::ok(json!({ "ok": true, "usage": SPEC_TOLERANCE_SCAN.usage }));
        }
        Err(e) => return e,
    };
    run_tolerance_scan_parsed(&parsed, ws_root)
}

fn run_openfoam_parsed(parsed: &ParsedArgs, ws_root: Option<PathBuf>) -> ToolResult {
    let Some(file) = parsed.positionals.first().map(String::as_str) else {
        return ToolResult::err(SPEC_OPENFOAM.usage, json!({}));
    };
    if let Some(fluid) = parsed.val("--fluid") {
        if let Err(e) = validate_openfoam_fluid(fluid) {
            return e;
        }
    }
    let pressure = match parsed.f64_non_negative("--pressure") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let rpm = match parsed.f64_non_negative("--rpm") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let gap_um = match parsed.f64_non_negative("--gap-um") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let seal_len = match parsed.f64_positive("--seal-len") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let bore_count = match parsed.u64("--bore-count") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let bore_dia = match parsed.f64_positive("--bore-dia") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let bore_len = match parsed.f64_positive("--bore-len") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let bore_roughness = match parsed.f64_non_negative("--bore-roughness-um") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let timeout = match parsed.u64_positive("--timeout") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let mut confirmed_passage_faces: Vec<u32> = Vec::new();
    let mut seen_confirm_faces: HashSet<u32> = HashSet::new();
    for raw_face_val in parsed.vals("--confirm-passage-face") {
        for tok in raw_face_val.split(',') {
            let trimmed = tok.trim();
            if trimmed.is_empty() {
                return ToolResult::err(
                    "Flag '--confirm-passage-face' requires a positive integer face ID (>= 1)",
                    json!({ "flag": "--confirm-passage-face", "value": raw_face_val }),
                );
            }
            let fid: u32 = match trimmed.parse::<u32>() {
                Ok(n) if n >= 1 => n,
                _ => {
                    return ToolResult::err(
                        format!(
                            "Invalid face ID '{trimmed}' for '--confirm-passage-face' (expected positive integer >= 1)"
                        ),
                        json!({ "flag": "--confirm-passage-face", "value": trimmed }),
                    );
                }
            };
            if seen_confirm_faces.insert(fid) {
                confirmed_passage_faces.push(fid);
            }
        }
    }
    let expected_brep_sha256 = match parsed.val("--expected-brep-sha256") {
        Some(raw) => {
            let trimmed = raw.trim();
            if trimmed.is_empty() {
                return ToolResult::err(
                    "Flag '--expected-brep-sha256' cannot be empty",
                    json!({ "flag": "--expected-brep-sha256" }),
                );
            }
            Some(trimmed.to_string())
        }
        None => None,
    };
    let confirmed_by = match parsed.val("--confirmed-by") {
        Some(raw) => {
            let trimmed = raw.trim();
            if trimmed.is_empty() {
                return ToolResult::err(
                    "Flag '--confirmed-by' cannot be empty",
                    json!({ "flag": "--confirmed-by" }),
                );
            }
            Some(trimmed.to_string())
        }
        None => None,
    };
    let export_dir = parsed.val("--export-dir");
    let mode = if parsed.has("--run-solver") {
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
        "auto_defeature": !parsed.has("--no-defeature"),
    });
    if let Some(fluid) = parsed.val("--fluid") {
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
    if !confirmed_passage_faces.is_empty() {
        cfd_args["confirmed_passage_face_ids"] = json!(confirmed_passage_faces);
    }
    if let Some(ref sha) = expected_brep_sha256 {
        cfd_args["expected_geometry_brep_sha256"] = json!(sha);
    }
    if let Some(ref who) = confirmed_by {
        cfd_args["confirmed_by"] = json!(who);
    }
    if let Some(v) = timeout {
        cfd_args["timeout_secs"] = json!(v);
    }
    if let Some(dir) = export_dir {
        cfd_args["output_dir"] = json!(dir);
    }

    sess.call_tool("cad_openfoam_cfd", &cfd_args)
}

#[cfg(test)]
fn run_openfoam_command(args: &[String], ws_root: Option<PathBuf>) -> ToolResult {
    let tokens = args.get(1..).unwrap_or(&[]);
    let parsed = match parse_command_args(&SPEC_OPENFOAM, tokens) {
        Ok(ParseOutcome::Parsed(p)) => p,
        Ok(ParseOutcome::Help) => {
            return ToolResult::ok(json!({ "ok": true, "usage": SPEC_OPENFOAM.usage }));
        }
        Err(e) => return e,
    };
    run_openfoam_parsed(&parsed, ws_root)
}

fn print_openfoam_human(payload: &Value, verdict_badge: &str) {
    let root = payload.get("details").unwrap_or(payload);
    let mode = root
        .get("mode")
        .and_then(|v| v.as_str())
        .unwrap_or("analyze");
    let part = root
        .get("part_name")
        .and_then(|v| v.as_str())
        .unwrap_or("Part");
    let report = root
        .get("export_report")
        .filter(|v| v.is_object())
        .unwrap_or(root);
    let quick = report
        .get("quick_analysis")
        .or_else(|| root.get("quick_analysis"))
        .filter(|v| v.is_object())
        .unwrap_or(root);

    let overall_verdict = root
        .get("overall_verdict")
        .or_else(|| quick.get("overall_verdict"))
        .and_then(|v| v.as_str())
        .unwrap_or("NOT_VERIFIED");
    let flushing_verdict = root
        .get("flushing_verdict")
        .or_else(|| quick.get("flushing_verdict"))
        .and_then(|v| v.as_str())
        .unwrap_or("NOT_VERIFIED");
    let estimation = root.get("estimation").or_else(|| quick.get("estimation"));
    let model_validity = root
        .get("model_validity")
        .or_else(|| quick.get("model_validity"));
    let case_suitability = root
        .get("case_suitability")
        .or_else(|| quick.get("case_suitability"));
    let solver_outcome = root
        .get("solver_outcome")
        .or_else(|| quick.get("solver_outcome"))
        .and_then(|v| v.as_str())
        .unwrap_or("NOT_RUN");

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
    let leak = quick
        .get("gap_leakage_ml_min")
        .and_then(|v| v.as_f64())
        .unwrap_or(0.0);
    let wind_w = quick
        .get("windage_power_loss_w")
        .and_then(|v| v.as_f64())
        .unwrap_or(0.0);
    let verified_cfd_score = root
        .get("verified_cfd_score")
        .or_else(|| report.get("verified_cfd_score"))
        .or_else(|| quick.get("verified_cfd_score"))
        .or_else(|| {
            root.get("solve_result")
                .and_then(|s| s.get("verified_cfd_score"))
        })
        .and_then(|v| v.as_f64())
        .filter(|v| v.is_finite());
    let screening_idx = root
        .get("screening_index_0_100")
        .or_else(|| report.get("screening_index_0_100"))
        .or_else(|| quick.get("screening_index_0_100"))
        .or_else(|| quick.get("chip_evacuation_score"))
        .and_then(|v| v.as_f64())
        .filter(|v| v.is_finite())
        .unwrap_or(0.0);

    println!(
        "{verdict_badge} — OpenFOAM CFD ({}, mode={mode})",
        sanitize_human_text(part, 50)
    );
    println!("Verdicts       : overall={overall_verdict} | flushing={flushing_verdict} | solver_outcome={solver_outcome}");
    if let Some(est) = estimation {
        let scope = est
            .get("scope_label")
            .and_then(|v| v.as_str())
            .unwrap_or("1D screening");
        let conf_cnt = est
            .get("confirmed_passage_count")
            .and_then(|v| v.as_u64())
            .unwrap_or(0);
        let cand_cnt = est
            .get("discovered_candidate_count")
            .and_then(|v| v.as_u64())
            .unwrap_or(0);
        println!(
            "Layer 1 (1D)   : {} | confirmed={conf_cnt} / discovered={cand_cnt}",
            sanitize_human_text(scope, 64)
        );
    }
    if let Some(mv) = model_validity {
        let st = mv
            .get("status")
            .and_then(|v| v.as_str())
            .unwrap_or("UNKNOWN");
        let valid = mv
            .get("incompressible_model_valid")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        let ma = mv
            .get("mach_number")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        println!("Layer 2 (Model): status={st} | valid={valid} | Ma={ma:.4}");
    }
    if let Some(cs) = case_suitability {
        let exp_ok = cs
            .get("case_export_allowed")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        let launch_ok = cs
            .get("solver_launch_allowed")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        let geom_ok = cs
            .get("geometry_binding_verified")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        println!("Layer 3 (Case) : export_allowed={exp_ok} | launch_allowed={launch_ok} | geometry_bound={geom_ok}");
    }
    println!(
        "KSS / Spalt    : {} @ {p_bar:.1} bar, {rpm:.0} rpm | v_jet={v_jet:.1} m/s, Q={flow:.1} l/min, Re={re:.0} | Leck={leak:.1} ml/min | Wind={wind_w:.0} W",
        sanitize_human_text(fluid, 24)
    );
    if overall_verdict.eq_ignore_ascii_case("PASS") {
        if let Some(vs) = verified_cfd_score {
            println!("3D-CFD-Score   : {vs:.0}/100 (verifiziert)");
        } else {
            println!("3D-CFD-Score   : N/A | 1D-Screening-Index: {screening_idx:.0}/100 (nur Vorabschaetzung)");
        }
    } else {
        let solver_note = match solver_outcome {
            "FAILED" => "Solver fehlgeschlagen",
            "SOLVER_NOT_INSTALLED" => "Solver nicht installiert",
            "BLOCKED_BEFORE_EXPORT" => "Export gesperrt",
            _ => "Solver nicht gelaufen",
        };
        println!(
            "3D-CFD-Score   : N/A ({solver_note}) | 1D-Screening-Index: {screening_idx:.0}/100 (nur Vorabschaetzung)"
        );
    }
    if let Some(case_dir) = report
        .get("case_dir")
        .or_else(|| root.get("case_dir"))
        .and_then(|v| v.as_str())
    {
        println!(
            "Exported Draft : {} (offline Entwurf, kein 3D-CFD-Nachweis)",
            sanitize_human_text(case_dir, 90)
        );
    }
    let solve = root
        .get("solve_result")
        .filter(|v| v.is_object())
        .unwrap_or(root);
    if let Some(exit_code) = solve.get("exit_code").and_then(|v| v.as_i64()) {
        let converged = solve
            .get("converged")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        println!(
            "Layer 4 (Solve): outcome={solver_outcome} | exit={exit_code} | converged={converged}"
        );
    } else {
        println!("Layer 4 (Solve): outcome={solver_outcome}");
    }
    println!("Hinweis: --json zeigt alle technischen Rohdaten.");
}

fn run_optimize_parsed(parsed: &ParsedArgs, ws_root: Option<PathBuf>) -> ToolResult {
    let (Some(file), Some(raw_action)) = (
        parsed.positionals.first().map(String::as_str),
        parsed.positionals.get(1).map(String::as_str),
    ) else {
        return ToolResult::err(SPEC_OPTIMIZE.usage, json!({}));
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

    if let Some(ax) = parsed.val("--axis") {
        if let Err(e) = validate_axis("--axis", ax) {
            return e;
        }
    }
    if let Some(gr) = parsed.val("--target-grade") {
        if let Err(e) = validate_balancing_grade("--target-grade", gr) {
            return e;
        }
    }
    if let Some(mat) = parsed.val("--material") {
        if let Err(e) = validate_material(mat) {
            return e;
        }
    }

    let rpm = match parsed.f64_non_negative("--rpm") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let count = match parsed.u64_positive("--count") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let dia = match parsed.f64_positive("--dia") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let bcd = match parsed.f64_non_negative("--bcd") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let depth = match parsed.f64_positive("--depth") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let max_dia = match parsed.f64_positive("--max-dia") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let max_depth = match parsed.f64_positive("--max-depth") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let min_wall = match parsed.f64_positive("--min-wall") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let draw_force = match parsed.f64_non_negative("--draw-force") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let samples = match parsed.u64_positive("--samples") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let seed = match parsed.u64("--seed") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let mut confirmed_specs: Vec<String> = Vec::new();
    let mut seen_confirm_specs: HashSet<String> = HashSet::new();
    for raw_spec_id in parsed.vals("--confirm-spec") {
        let trimmed = raw_spec_id.trim();
        if trimmed.is_empty() {
            return ToolResult::err(
                "Flag '--confirm-spec' cannot be empty",
                json!({ "flag": "--confirm-spec" }),
            );
        }
        if !seen_confirm_specs.insert(trimmed.to_string()) {
            return ToolResult::err(
                format!("Duplicate spec_id '{trimmed}' in --confirm-spec flags"),
                json!({ "flag": "--confirm-spec", "spec_id": trimmed }),
            );
        }
        confirmed_specs.push(trimmed.to_string());
    }
    let plan_fingerprint = match parsed.val("--plan-fingerprint") {
        Some(raw_fp) => {
            let trimmed = raw_fp.trim();
            if trimmed.is_empty() {
                return ToolResult::err(
                    "Flag '--plan-fingerprint' cannot be empty",
                    json!({ "flag": "--plan-fingerprint" }),
                );
            }
            Some(trimmed.to_string())
        }
        None => None,
    };
    if plan_fingerprint.is_some() && confirmed_specs.is_empty() && !parsed.has("--dry-run") {
        return ToolResult::err(
            "Flag '--plan-fingerprint' requires at least one '--confirm-spec <SPEC_ID>'",
            json!({ "flag": "--plan-fingerprint" }),
        );
    }
    let operating_rpm = match parsed.f64_non_negative("--operating-rpm") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let max_runout = match parsed.f64_positive("--max-runout") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let min_clamping_kn = match parsed.f64_non_negative("--min-clamping-kn") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let max_mass_kg = match parsed.f64_positive("--max-mass-kg") {
        Ok(v) => v,
        Err(e) => return e,
    };
    let commit_best = parsed.has("--commit-best");
    let dry_run = parsed.has("--dry-run");
    let out_path = parsed.val("--out");

    // Collect repeatable --param NAME=VAL flags (reject duplicate parameter keys!)
    let mut param_map = serde_json::Map::new();
    for spec in parsed.vals("--param") {
        let Some((k, v_str)) = spec.split_once('=') else {
            return ToolResult::err(
                format!("Invalid --param '{spec}' (expected NAME=NUMBER)"),
                json!({ "param": spec }),
            );
        };
        let k = k.trim();
        if k.is_empty() {
            return ToolResult::err("Empty parameter name in --param", json!({ "param": spec }));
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
        if param_map.contains_key(k) {
            return ToolResult::err(
                format!("Duplicate parameter '{k}' in --param flags"),
                json!({ "param": spec, "key": k }),
            );
        }
        param_map.insert(k.to_string(), json!(val));
    }

    let mut sess = match open_session(file, ws_root) {
        Ok(s) => s,
        Err(e) => return e,
    };

    let resolved_input_path = sess.resolve_sandboxed_path(file).ok();
    let canon_input_path = resolved_input_path
        .as_deref()
        .and_then(|p| std::fs::canonicalize(p).ok());
    let input_sha256 = resolved_input_path
        .as_deref()
        .and_then(|p| std::fs::read(p).ok())
        .map(|bytes| hainbuch_core::drawing::sha256_hex(&bytes));

    let resolved_out_path = if let Some(out_p) = out_path {
        match sess.resolve_sandboxed_output_path(out_p) {
            Ok(p) => Some(p),
            Err(e) => return ToolResult::err(e, json!({ "out": out_p })),
        }
    } else {
        None
    };

    if action == "tune_parameters" && !param_map.is_empty() {
        let valid_params: Vec<String> =
            sess.doc.parameters.iter().map(|p| p.name.clone()).collect();
        let unknown: Vec<String> = param_map
            .keys()
            .filter(|k| !sess.doc.parameters.iter().any(|p| p.name == **k))
            .cloned()
            .collect();
        if !unknown.is_empty() {
            return ToolResult::err(
                format!(
                    "Unknown parameter(s) {:?} for 'optimize tune' (valid parameters: {:?})",
                    unknown, valid_params
                ),
                json!({
                    "command": "optimize",
                    "action": "tune_parameters",
                    "unknown_parameters": unknown,
                    "valid_parameters": valid_params,
                    "committed": false,
                    "applied": false,
                }),
            );
        }
    }

    let mut opt_args = json!({
        "action": action,
        "dry_run": dry_run,
    });
    if let Some(v) = rpm {
        opt_args["rpm"] = json!(v);
    }
    if let Some(ax) = parsed.val("--axis") {
        opt_args["axis"] = json!(ax);
    }
    if let Some(gr) = parsed.val("--target-grade") {
        opt_args["target_grade"] = json!(gr);
    }
    if parsed.has("--from-top") {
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
    if let Some(mat) = parsed.val("--material") {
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
    if let Some(v) = seed {
        opt_args["halton_seed"] = json!(v);
    }
    if !confirmed_specs.is_empty() {
        opt_args["confirmed_spec_ids"] = json!(confirmed_specs);
    }
    if let Some(ref fp) = plan_fingerprint {
        opt_args["plan_fingerprint_sha256"] = json!(fp);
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

    let committed = res
        .payload
        .get("committed")
        .and_then(Value::as_bool)
        .unwrap_or(false);
    let res_ok = res
        .payload
        .get("ok")
        .and_then(Value::as_bool)
        .unwrap_or(false);
    let already_balanced = res
        .payload
        .get("already_balanced")
        .and_then(Value::as_bool)
        .unwrap_or(false);
    let balance_verified_ok = if action == "auto_balance" {
        res.payload.get("target_achieved").and_then(Value::as_bool) == Some(true)
            && res.payload.get("verify_clean").and_then(Value::as_bool) == Some(true)
    } else {
        true
    };

    let mut persisted_to_disk = false;
    let mut saved_to: Option<String> = None;
    let mut saved_bytes: Option<u64> = None;
    let mut input_modified_in_place = false;
    let mut content_changed_vs_input: Option<bool> = None;
    let mut output_not_written_reason: Option<String> = None;
    let mut no_op_nothing_saved = false;

    if let Some(out_p) = out_path {
        if !dry_run {
            if committed && res_ok && balance_verified_ok {
                let save_res = sess.call_tool("cad_save", &json!({ "path": out_p }));
                if save_res.is_error {
                    return save_res;
                }
                let verify_path = resolved_out_path
                    .as_deref()
                    .unwrap_or_else(|| Path::new(out_p));
                match std::fs::read(verify_path) {
                    Ok(written_bytes) if !written_bytes.is_empty() => {
                        let written_sha = hainbuch_core::drawing::sha256_hex(&written_bytes);
                        persisted_to_disk = true;
                        saved_to = Some(out_p.to_string());
                        saved_bytes = Some(written_bytes.len() as u64);
                        input_modified_in_place = canon_input_path.is_some()
                            && std::fs::canonicalize(verify_path).ok() == canon_input_path;
                        content_changed_vs_input =
                            input_sha256.as_ref().map(|in_h| in_h != &written_sha);
                    }
                    Ok(_) => {
                        return ToolResult::err(
                            format!("Ausgabedatei '{out_p}' ist nach dem Speichern leer (0 Bytes)"),
                            json!({
                                "action": action,
                                "out": out_p,
                                "persisted_to_disk": false,
                                "saved_to": Value::Null,
                                "saved_bytes": Value::Null,
                                "input_modified_in_place": false,
                                "content_changed_vs_input": Value::Null,
                            }),
                        );
                    }
                    Err(e) => {
                        return ToolResult::err(
                            format!(
                                "Ausgabedatei '{out_p}' konnte nach dem Speichern nicht verifiziert werden: {e}"
                            ),
                            json!({
                                "action": action,
                                "out": out_p,
                                "persisted_to_disk": false,
                                "saved_to": Value::Null,
                                "saved_bytes": Value::Null,
                                "input_modified_in_place": false,
                                "content_changed_vs_input": Value::Null,
                            }),
                        );
                    }
                }
            } else {
                let reason = if action == "apply_tolerances" && confirmed_specs.is_empty() {
                    format!(
                        "Ausgabedatei '{out_p}' wurde NICHT erstellt: Aenderung erfordert '--confirm-spec <SPEC_ID>' (oder '--dry-run' fuer reine Vorschau)"
                    )
                } else if action == "workholding_multifidelity" && !commit_best {
                    format!(
                        "Ausgabedatei '{out_p}' wurde NICHT erstellt: Uebernahme erfordert '--commit-best' (oder '--dry-run' fuer reine Vorschau)"
                    )
                } else if action == "auto_balance" && already_balanced {
                    no_op_nothing_saved = true;
                    format!(
                        "Keine Aenderung erforderlich (Bauteil ist bereits ausgewuchtet) — Ausgabedatei '{out_p}' wurde NICHT erzeugt"
                    )
                } else if action == "snapshot" {
                    format!(
                        "Ausgabedatei '{out_p}' wurde NICHT erstellt: Aktion 'snapshot' ist rein lesend"
                    )
                } else {
                    format!(
                        "Ausgabedatei '{out_p}' wurde NICHT erstellt: Optimierung wurde nicht uebernommen (committed=false)"
                    )
                };
                output_not_written_reason = Some(reason);
            }
        }
    }

    if let Some(obj) = res.payload.as_object_mut() {
        obj.insert("persisted_to_disk".into(), json!(persisted_to_disk));
        obj.insert("saved_to".into(), json!(saved_to));
        obj.insert("saved_bytes".into(), json!(saved_bytes));
        obj.insert(
            "input_modified_in_place".into(),
            json!(input_modified_in_place),
        );
        obj.insert(
            "content_changed_vs_input".into(),
            json!(content_changed_vs_input),
        );
        if no_op_nothing_saved {
            obj.insert("no_op_nothing_saved".into(), json!(true));
        }
        if let Some(ref reason) = output_not_written_reason {
            obj.insert("ok".into(), json!(false));
            obj.insert("output_not_written_reason".into(), json!(reason));
            let has_reasons = obj
                .get("failure_reasons")
                .and_then(Value::as_array)
                .is_some_and(|a| !a.is_empty());
            if !has_reasons {
                obj.insert("failure_reasons".into(), json!([reason]));
            }
        }
    }

    res
}

#[cfg(test)]
fn run_optimize_command(args: &[String], ws_root: Option<PathBuf>) -> ToolResult {
    let tokens = args.get(1..).unwrap_or(&[]);
    let parsed = match parse_command_args(&SPEC_OPTIMIZE, tokens) {
        Ok(ParseOutcome::Parsed(p)) => p,
        Ok(ParseOutcome::Help) => {
            return ToolResult::ok(json!({ "ok": true, "usage": SPEC_OPTIMIZE.usage }));
        }
        Err(e) => return e,
    };
    run_optimize_parsed(&parsed, ws_root)
}

fn print_optimize_human(payload: &Value, verdict_badge: &str) {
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
        println!("{verdict_badge} — Optimierung (Snapshot)");
        println!("Kennwerte  : Masse {mass:.3} kg | Wuchtguete G={g:.3} mm/s ({grade}) | KSS {kss:.1} l/min | PMI GD&T={gdt}");
        if let Some(reason) = payload
            .get("output_not_written_reason")
            .and_then(|v| v.as_str())
        {
            println!("Ursache    : {}", sanitize_human_text(reason, 150));
        }
        println!("Hinweis: --json zeigt alle technischen Rohdaten.");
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
    let committed = payload
        .get("committed")
        .and_then(|v| v.as_bool())
        .unwrap_or(false);
    let already_balanced = payload
        .get("already_balanced")
        .and_then(|v| v.as_bool())
        .unwrap_or(false);
    let persisted = payload
        .get("persisted_to_disk")
        .and_then(|v| v.as_bool())
        .unwrap_or(false);
    let out_reason = payload
        .get("output_not_written_reason")
        .and_then(|v| v.as_str());
    println!(
        "{verdict_badge} — Optimierung: {} (angewendet={applied}, uebernommen={committed}, vorschau={dry_run})",
        sanitize_human_text(name, 48)
    );
    if !summary.is_empty() {
        println!("Ergebnis   : {}", sanitize_human_text(summary, 140));
    }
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
        println!("Aenderung  : Masse {m0:.3} -> {m1:.3} kg | Wucht G={g0:.3} -> {g1:.3} mm/s");
    }
    if let Some(reason) = out_reason.or_else(|| {
        payload
            .get("failure_reasons")
            .and_then(|v| v.as_array())
            .and_then(|a| a.first())
            .and_then(|v| v.as_str())
    }) {
        println!("Ursache    : {}", sanitize_human_text(reason, 150));
    }
    if persisted {
        if let Some(saved) = payload.get("saved_to").and_then(|v| v.as_str()) {
            let bytes = payload
                .get("saved_bytes")
                .and_then(|v| v.as_u64())
                .unwrap_or(0);
            let change_txt = match payload
                .get("content_changed_vs_input")
                .and_then(|v| v.as_bool())
            {
                Some(true) => "Datei geaendert",
                Some(false) => "Inhalt unveraendert",
                None => "geschrieben",
            };
            println!(
                "Gespeichert: {} ({bytes} Bytes, {change_txt})",
                sanitize_human_text(saved, 90)
            );
        }
    } else if out_reason.is_some() {
        println!("Datei      : NICHT erstellt (0 Bytes auf Datentraeger geschrieben)");
    } else if dry_run {
        println!("Datei      : Vorschau (--dry-run) — NICHT auf Datentraeger gespeichert");
    } else if committed {
        println!("Datei      : NICHT auf Datentraeger gespeichert (nur im Arbeitsspeicher — '--out <datei.hcad>' angeben)");
    } else if already_balanced {
        println!("Datei      : Keine Aenderung erforderlich (bereits ausgewuchtet) — NICHT auf Datentraeger gespeichert");
    } else {
        println!("Datei      : NICHT auf Datentraeger gespeichert (keine Aenderung uebernommen)");
    }
    println!("Hinweis: --json zeigt alle technischen Rohdaten.");
}

fn print_tolerance_scan_human(payload: &Value, verdict_badge: &str) {
    let mode = payload
        .get("mode")
        .and_then(|v| v.as_str())
        .unwrap_or("scan");
    let scan_obj = payload.get("scan_report").unwrap_or(payload);
    let name = scan_obj
        .get("assembly_name")
        .or_else(|| payload.get("part_name"))
        .and_then(|v| v.as_str())
        .unwrap_or("Bauteil");
    let n_samples = scan_obj
        .get("sample_count")
        .or_else(|| payload.get("sample_count"))
        .and_then(|v| v.as_u64())
        .unwrap_or(0);
    println!(
        "{verdict_badge} — Toleranz-Scan ({}, Modus={mode}, {n_samples} Stichproben)",
        sanitize_human_text(name, 48)
    );
    if mode == "monte_carlo_3d" {
        let p9973 = payload
            .get("p9973_tir_um")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        let target_um = payload
            .get("target_max_runout_um")
            .or_else(|| payload.get("target_max_tir_um"))
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        let met = payload
            .get("target_runout_met")
            .and_then(|v| v.as_bool())
            .unwrap_or(true);
        let cpk = payload.get("cpk").and_then(|v| v.as_f64()).unwrap_or(0.0);
        let min_cpk = payload
            .get("min_required_cpk")
            .and_then(|v| v.as_f64())
            .unwrap_or(1.33);
        let miss = if !met { " -> ZIEL VERFEHLT" } else { "" };
        println!(
            "Monte-Carlo: Rundlauf P99.73: {p9973:.2} um (Ziel: <= {target_um:.2} um){miss} | Cpk: {cpk:.2} (min {min_cpk:.2})"
        );
    } else if scan_obj.get("items").and_then(|v| v.as_array()).is_some() {
        let f_rad_kn = scan_obj
            .get("effective_radial_clamping_force_n")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0)
            * 1e-3;
        let elastic_p99 = scan_obj
            .get("elastic_p99_runout_um")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        let target_um = scan_obj
            .get("target_max_runout_um")
            .or_else(|| payload.get("target_max_runout_um"))
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        let target_met = scan_obj
            .get("target_runout_met")
            .or_else(|| payload.get("target_runout_met"))
            .and_then(|v| v.as_bool());
        let bolt_sf = scan_obj
            .get("bolt_lift_off_safety_factor")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        let savings = scan_obj
            .get("total_safe_cost_saving_pct")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        if target_met == Some(false) && target_um > 0.0 {
            println!(
                "Spannkraft : {f_rad_kn:.1} kN radial | Rundlauf P99: {elastic_p99:.2} um (Ziel: <= {target_um:.2} um) -> ZIEL VERFEHLT | Schraub-SF: {bolt_sf:.2}"
            );
        } else if target_um > 0.0 {
            println!(
                "Spannkraft : {f_rad_kn:.1} kN radial | Rundlauf P99: {elastic_p99:.2} um (Ziel: <= {target_um:.2} um) | Schraub-SF: {bolt_sf:.2} | Sparpotenzial: {savings:.0}%"
            );
        } else {
            println!(
                "Spannkraft : {f_rad_kn:.1} kN radial | Rundlauf P99: {elastic_p99:.2} um | Schraub-SF: {bolt_sf:.2} | Sparpotenzial: {savings:.0}%"
            );
        }
    }
    if let Some(reason) = scan_obj
        .get("verdict_reason")
        .or_else(|| payload.get("verdict_reason"))
        .and_then(|v| v.as_str())
        .filter(|s| !s.is_empty())
    {
        let target_missed = scan_obj
            .get("target_runout_met")
            .or_else(|| payload.get("target_runout_met"))
            .and_then(|v| v.as_bool())
            == Some(false);
        if verdict_badge != "GEHT (PASS)" || target_missed {
            println!("Ursache    : {}", sanitize_human_text(reason, 160));
        }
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
        let elems = ccx
            .get("element_count")
            .and_then(|v| v.as_u64())
            .unwrap_or(0);
        println!(
            "CalculiX   : {} ({elems} Elemente)",
            sanitize_human_text(out_p, 80)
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
        let conv = sr
            .get("converged")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        let vm = sr
            .get("max_von_mises_mpa")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        let tir = sr
            .get("max_radial_tir_um")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        println!("CCX-Loesung: konvergiert={conv} | VonMises={vm:.1} MPa | TIR={tir:.2} um");
    }
    println!("Hinweis: --json zeigt alle technischen Rohdaten.");
}

fn classify_ccx_resolution_source(resolved_path: Option<&Path>) -> Option<&'static str> {
    let path = resolved_path?;
    if std::env::var_os("HAINBUCH_CCX_BIN").is_some_and(|v| !v.to_string_lossy().trim().is_empty())
    {
        return Some("EnvOverride");
    }
    let canon_parent = path
        .parent()
        .and_then(|d| std::fs::canonicalize(d).ok())
        .or_else(|| path.parent().map(Path::to_path_buf));
    if let (Some(ref target_dir), Ok(exe)) = (&canon_parent, std::env::current_exe()) {
        if let Some(exe_dir) = exe.parent() {
            for rel in [
                exe_dir.to_path_buf(),
                exe_dir.join("bin"),
                exe_dir.join("..").join("bin"),
            ] {
                if let Ok(canon_rel) = std::fs::canonicalize(&rel) {
                    if &canon_rel == target_dir {
                        return Some("BundledExeDir");
                    }
                }
            }
        }
    }
    if let (Some(ref target_dir), Some(path_var)) = (&canon_parent, std::env::var_os("PATH")) {
        for dir in std::env::split_paths(&path_var) {
            if let Ok(canon_dir) = std::fs::canonicalize(&dir) {
                if &canon_dir == target_dir {
                    return Some("SystemPath");
                }
            }
        }
    }
    Some("StandardFallback")
}

fn build_solver_info_payload(refresh_probe: bool) -> Value {
    let gmsh_rep = if refresh_probe {
        resolve_gmsh_solver_report_uncached()
    } else {
        resolve_gmsh_solver_report()
    };
    let ccx_rep = if refresh_probe {
        refresh_calculix_solver_verified()
    } else {
        detect_calculix_solver_verified()
    };

    let gmsh_candidates: Vec<String> = gmsh_rep
        .candidates_checked
        .iter()
        .map(|c| c.path.to_string_lossy().to_string())
        .collect();
    let ccx_resolved_path = ccx_rep
        .executable_path()
        .map(|p| p.to_string_lossy().to_string());
    let ccx_source = classify_ccx_resolution_source(ccx_rep.executable_path());
    let ccx_diagnostic = if ccx_rep.diagnostics.is_empty() {
        format!("{:?}", ccx_rep.status)
    } else {
        ccx_rep.diagnostics.join(" | ")
    };

    json!({
        "ok": true,
        "builtin_tet10": {
            "runnable": true,
            "engine": "Labelle-Shewchuk Isosurface-Stuffing (Built-in Native Tet10)",
            "external_dependency_required": false,
        },
        "gmsh": {
            "runnable": gmsh_rep.is_runnable(),
            "resolved_path": gmsh_rep.resolved_path.as_ref().map(|p| p.to_string_lossy().to_string()),
            "source": gmsh_rep.source.map(|s| s.as_str()),
            "version": gmsh_rep.version_string,
            "version_major": gmsh_rep.version_major,
            "version_minor": gmsh_rep.version_minor,
            "version_patch": gmsh_rep.version_patch,
            "preferred_verified_version": gmsh_rep.preferred_verified_version,
            "version_provenance_note": gmsh_rep.version_provenance_note,
            "candidates_checked": gmsh_candidates,
            "candidate_checks": gmsh_rep.candidates_checked,
            "diagnostic": gmsh_rep.diagnostic,
        },
        "ccx": {
            "runnable": ccx_rep.is_runnable(),
            "resolved_path": ccx_resolved_path,
            "source": ccx_source,
            "version": ccx_rep.version_string,
            "diagnostic": ccx_diagnostic,
        },
    })
}

fn print_solver_info_human(payload: &Value) {
    let gmsh = &payload["gmsh"];
    let ccx = &payload["ccx"];
    let gmsh_ok = gmsh["runnable"].as_bool().unwrap_or(false);
    let ccx_ok = ccx["runnable"].as_bool().unwrap_or(false);
    println!("GEHT (PASS) — Solver-Status: Integrierter Tet10-Vernetzer bereit");
    println!("Integrierter Tet10-Vernetzer : bereit (eingebaut, kein Zusatzprogramm noetig)");
    if gmsh_ok {
        println!(
            "Gmsh (optional)              : bereit (v{}) | {}",
            gmsh["version"].as_str().unwrap_or("?"),
            gmsh["resolved_path"].as_str().unwrap_or("none"),
        );
    } else {
        println!("Gmsh (optional)              : nicht installiert (nicht erforderlich fuer Standard-FEM)");
    }
    if ccx_ok {
        println!(
            "CalculiX (ccx, optional)     : bereit ({}) | {}",
            ccx["version"].as_str().unwrap_or("?"),
            ccx["resolved_path"].as_str().unwrap_or("none"),
        );
    } else {
        println!(
            "CalculiX (ccx, optional)     : nicht installiert (optional fuer Mehrkoerper-Kontakt)"
        );
    }
    println!("Hinweis: --json zeigt alle technischen Rohdaten.");
}

fn run_add_thread_parsed(
    parsed: &ParsedArgs,
    ws_root: Option<PathBuf>,
) -> (ToolResult, Option<ExitCode>) {
    let Some(in_path) = parsed.positionals.first().map(String::as_str) else {
        return (ToolResult::err(SPEC_ADD_THREAD.usage, json!({})), None);
    };
    let Some(raw_thread) = parsed.val("--thread") else {
        return (
            ToolResult::err(
                "Missing required flag '--thread <GEWINDE>' (z.B. --thread M12x1.5)",
                json!({ "command": "add-thread", "flag": "--thread", "file_written": false }),
            ),
            None,
        );
    };
    let trimmed_thread = raw_thread.trim();
    let Some(iso_spec) = lookup_thread_spec(trimmed_thread) else {
        return (
            ToolResult::err(
                format!(
                    "Unbekannte ISO/DIN-Gewindebezeichnung '{trimmed_thread}' (nicht in ISO_THREAD_SPECS)"
                ),
                json!({
                    "command": "add-thread",
                    "flag": "--thread",
                    "value": raw_thread,
                    "file_written": false,
                }),
            ),
            None,
        );
    };
    let left_hand = trimmed_thread.to_ascii_uppercase().contains("LH");
    let full_desig = if left_hand {
        format!("{} LH", iso_spec.designation)
    } else {
        iso_spec.designation.to_string()
    };
    let modeled_3d = parsed.has("--3d");

    let target_out = parsed.val("--out").unwrap_or(in_path);
    let out_ext = Path::new(target_out)
        .extension()
        .and_then(|s| s.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    if !matches!(out_ext.as_str(), "hcad" | "hcproj") {
        return (
            ToolResult::err(
                format!(
                    "Unsupported output extension for 'add-thread' target '{target_out}' (only '.hcad' or '.hcproj' are allowed)"
                ),
                json!({ "command": "add-thread", "output_path": target_out, "file_written": false }),
            ),
            None,
        );
    }

    let feature_id_opt = match parsed.u64_positive("--feature-id") {
        Ok(v) => v,
        Err(e) => return (e, None),
    };
    let bcd_opt = match parsed.f64_positive("--bcd") {
        Ok(v) => v,
        Err(e) => return (e, None),
    };
    let count_opt = match parsed.u64_positive("--count") {
        Ok(v) => v,
        Err(e) => return (e, None),
    };
    let x_opt = match parsed.f64("--x") {
        Ok(v) => v,
        Err(e) => return (e, None),
    };
    let y_opt = match parsed.f64("--y") {
        Ok(v) => v,
        Err(e) => return (e, None),
    };
    let depth_opt = match parsed.f64_positive("--depth") {
        Ok(v) => v,
        Err(e) => return (e, None),
    };
    let through_flag = parsed.has("--through");
    if depth_opt.is_some() && through_flag {
        return (
            ToolResult::err(
                "Konflikt: '--depth' und '--through' koennen nicht kombiniert werden.",
                json!({ "command": "add-thread", "file_written": false }),
            ),
            Some(ExitCode::from(2)),
        );
    }

    let has_fid = feature_id_opt.is_some();
    let has_pattern = bcd_opt.is_some() || count_opt.is_some();
    let has_point = x_opt.is_some() || y_opt.is_some();
    let mode_count = usize::from(has_fid) + usize::from(has_pattern) + usize::from(has_point);
    if mode_count > 1 {
        return (
            ToolResult::err(
                "Konflikt: Bitte genau einen Modus waehlen (--feature-id ODER --bcd/--count ODER --x/--y).",
                json!({ "command": "add-thread", "file_written": false }),
            ),
            Some(ExitCode::from(2)),
        );
    }
    if has_pattern && (bcd_opt.is_none() || count_opt.is_none()) {
        return (
            ToolResult::err(
                "Neuer Gewinde-Lochkreis erfordert sowohl '--bcd <MM>' als auch '--count <N>'.",
                json!({ "command": "add-thread", "file_written": false }),
            ),
            None,
        );
    }

    let mut sess = match open_session(in_path, ws_root) {
        Ok(s) => s,
        Err(e) => return (e, None),
    };
    if let Err(e) = sess.resolve_sandboxed_output_path(target_out) {
        return (
            ToolResult::err(
                e,
                json!({ "output_path": target_out, "file_written": false }),
            ),
            None,
        );
    }

    let through_all = depth_opt.is_none();
    let depth_mm = depth_opt.unwrap_or(20.0);

    let (mode_label, affected_feature_id) = if has_pattern {
        let bcd = bcd_opt.unwrap_or(0.0);
        let count = count_opt.unwrap_or(0);
        let add_res = sess.call_tool(
            "cad_add_feature",
            &json!({
                "type": "circular_hole_pattern",
                "name": format!("Gewinde-Lochkreis ({count}× {full_desig}, TK Ø{bcd:.0})"),
                "bolt_circle_dia_mm": bcd,
                "count": count,
                "hole_dia_mm": iso_spec.core_drill_mm,
                "depth_mm": depth_mm,
                "through_all": through_all,
                "thread_designation": full_desig,
                "modeled_thread_3d": modeled_3d,
                "left_hand": left_hand,
            }),
        );
        if add_res.is_error {
            return (add_res, None);
        }
        let fid = add_res.payload.get("feature_id").and_then(Value::as_u64);
        ("new_circular_hole_pattern", fid)
    } else if has_point {
        let x_mm = x_opt.unwrap_or(0.0);
        let y_mm = y_opt.unwrap_or(0.0);
        let add_res = sess.call_tool(
            "cad_add_feature",
            &json!({
                "type": "hole_wizard",
                "name": format!("Gewindebohrung {full_desig} ({x_mm:.1}, {y_mm:.1})"),
                "x_mm": x_mm,
                "y_mm": y_mm,
                "diameter_mm": iso_spec.core_drill_mm,
                "depth_mm": depth_mm,
                "through_all": through_all,
                "thread_designation": full_desig,
                "modeled_thread_3d": modeled_3d,
            }),
        );
        if add_res.is_error {
            return (add_res, None);
        }
        let fid = add_res.payload.get("feature_id").and_then(Value::as_u64);
        ("new_hole_wizard", fid)
    } else {
        // Attach real ISO thread to an existing CircularHolePattern
        let target_fid: u32 = if let Some(fid_u64) = feature_id_opt {
            let Ok(fid) = u32::try_from(fid_u64) else {
                return (
                    ToolResult::err(
                        format!("Feature-ID #{fid_u64} ausserhalb des gueltigen Bereichs"),
                        json!({ "command": "add-thread", "feature_id": fid_u64, "file_written": false }),
                    ),
                    None,
                );
            };
            match sess.doc.features.iter().find(|f| f.id == fid) {
                Some(f) if matches!(f.kind, FeatureKind::CircularHolePattern { .. }) => fid,
                Some(f) => {
                    return (
                        ToolResult::err(
                            format!(
                                "Feature '{}' (#{fid}) ist kein kreisfoermiges Bohrungsmuster (CircularHolePattern)",
                                f.name
                            ),
                            json!({ "command": "add-thread", "feature_id": fid, "file_written": false }),
                        ),
                        None,
                    );
                }
                None => {
                    return (
                        ToolResult::err(
                            format!("Feature #{fid} nicht gefunden"),
                            json!({ "command": "add-thread", "feature_id": fid, "file_written": false }),
                        ),
                        None,
                    );
                }
            }
        } else {
            let pattern_ids: Vec<u32> = sess
                .doc
                .features
                .iter()
                .filter(|f| {
                    !f.suppressed && matches!(f.kind, FeatureKind::CircularHolePattern { .. })
                })
                .map(|f| f.id)
                .collect();
            match pattern_ids.as_slice() {
                [only_id] => *only_id,
                [] => {
                    return (
                        ToolResult::err(
                            "Kein bestehender Lochkreis (CircularHolePattern) im Bauteil gefunden; bitte '--bcd <MM> --count <N>' oder '--x <MM> --y <MM>' angeben.",
                            json!({ "command": "add-thread", "file_written": false }),
                        ),
                        None,
                    );
                }
                many => {
                    return (
                        ToolResult::err(
                            format!(
                                "Mehrere Lochkreise gefunden ({many:?}); bitte mit '--feature-id <ID>' eindeutig auswaehlen."
                            ),
                            json!({
                                "command": "add-thread",
                                "candidate_feature_ids": many,
                                "file_written": false,
                            }),
                        ),
                        None,
                    );
                }
            }
        };

        if let Some(node) = sess.doc.features.iter_mut().find(|f| f.id == target_fid) {
            if let FeatureKind::CircularHolePattern {
                bolt_circle_dia_mm,
                hole_dia_mm,
                count,
                ..
            } = &mut node.kind
            {
                *hole_dia_mm = iso_spec.core_drill_mm;
                node.name = format!(
                    "Lochkreis ({}× {full_desig}, TK Ø{:.0})",
                    *count, *bolt_circle_dia_mm
                );
            }
        }
        if modeled_3d {
            if let (Some(lk_idx), Some(fil_idx)) = (
                sess.doc.features.iter().position(|f| f.id == target_fid),
                sess.doc.features.iter().position(|f| {
                    matches!(f.kind, FeatureKind::Fillet { ref edge_ids, .. } if edge_ids.is_empty())
                }),
            ) {
                if lk_idx < fil_idx {
                    let fil = sess.doc.features.remove(fil_idx);
                    sess.doc.features.insert(lk_idx, fil);
                }
            }
        }
        if let Err(e) = sess.doc.set_circular_hole_pattern_thread(
            target_fid,
            iso_spec.designation,
            modeled_3d,
            left_hand,
        ) {
            return (
                ToolResult::err(e, json!({ "command": "add-thread", "file_written": false })),
                None,
            );
        }
        sess.rebuild();
        if sess.last_build.has_errors() {
            return (
                ToolResult::err(
                    "Bauteil-Rebuild nach Gewindezuweisung fehlgeschlagen; Ziel-Datei bleibt unveraendert.",
                    json!({ "command": "add-thread", "feature_id": target_fid, "file_written": false }),
                ),
                None,
            );
        }
        ("attach_existing_pattern", Some(u64::from(target_fid)))
    };

    let save_res = sess.call_tool("cad_save", &json!({ "path": target_out }));
    if save_res.is_error {
        return (save_res, None);
    }
    let state_res = sess.call_tool("cad_get_state", &json!({}));
    let saved_path = save_res
        .payload
        .get("path")
        .and_then(Value::as_str)
        .unwrap_or(target_out);
    let auth_count = state_res
        .payload
        .get("authoritative_thread_count")
        .and_then(Value::as_u64)
        .unwrap_or(0);
    let inf_count = state_res
        .payload
        .get("inferred_thread_hint_count")
        .and_then(Value::as_u64)
        .unwrap_or(0);
    (
        ToolResult::ok(json!({
            "ok": true,
            "mode": mode_label,
            "part_name": state_res.payload["part_name"],
            "thread_designation": full_desig,
            "tap_drill_mm": iso_spec.core_drill_mm,
            "modeled_3d": modeled_3d,
            "left_hand": left_hand,
            "feature_id": affected_feature_id,
            "output_path": saved_path,
            "authoritative_thread_count": auth_count,
            "authoritative_threads": state_res.payload["authoritative_threads"],
            "inferred_thread_hint_count": inf_count,
            "inferred_thread_hints": state_res.payload["inferred_thread_hints"],
            "material_label": state_res.payload["material_label"],
            "verified_mass_kg": state_res.payload["verified_mass_kg"],
            "mass_properties": state_res.payload["mass_properties"],
        })),
        None,
    )
}

fn run_assembly_parsed(parsed: &ParsedArgs, ws_root: Option<PathBuf>) -> ToolResult {
    let Some(path) = parsed.positionals.first().map(String::as_str) else {
        return ToolResult::err(SPEC_ASSEMBLY.usage, json!({}));
    };
    let mut asm_args = json!({
        "mode": "open",
        "path": path,
        "lightweight": parsed.has("--lightweight"),
        "run_nbody_contact": parsed.has("--run-nbody-contact"),
    });
    let set_mats = parsed.vals("--set-material");
    if !set_mats.is_empty() {
        let mut overrides = Vec::with_capacity(set_mats.len());
        for raw in set_mats {
            let Some((lhs, rhs)) = raw.split_once('=') else {
                return ToolResult::err(
                    format!(
                        "Invalid '--set-material' specification '{raw}' (expected COMP_ID=MAT or NAME=MAT)"
                    ),
                    json!({ "flag": "--set-material", "value": raw }),
                );
            };
            let target = lhs.trim();
            let mat_val = rhs.trim();
            if target.is_empty() || mat_val.is_empty() {
                return ToolResult::err(
                    format!(
                        "Invalid '--set-material' specification '{raw}': both component and material must be non-empty"
                    ),
                    json!({ "flag": "--set-material", "value": raw }),
                );
            }
            let mut entry = if let Ok(cid) = target.parse::<u32>() {
                json!({ "component_id": cid })
            } else {
                json!({ "name": target })
            };
            if matches!(mat_val.to_ascii_lowercase().as_str(), "clear" | "none") {
                entry["clear"] = json!(true);
            } else {
                if let Err(e) = validate_material(mat_val) {
                    return e;
                }
                entry["material"] = json!(mat_val);
            }
            overrides.push(entry);
        }
        asm_args["component_materials"] = json!(overrides);
    }
    if let Some(p) = parsed.val("--export-step") {
        asm_args["export_step_path"] = json!(p);
    }
    if let Some(p) = parsed.val("--export-stl") {
        asm_args["export_stl_path"] = json!(p);
    }
    if let Some(p) = parsed.val("--export-bom-csv") {
        asm_args["export_bom_csv_path"] = json!(p);
    }
    if let Some(p) = parsed.val("--export-bom-json") {
        asm_args["export_bom_json_path"] = json!(p);
    }
    if let Some(p) = parsed.val("--export-mass-report") {
        asm_args["export_mass_report_path"] = json!(p);
    }
    if let Some(p) = parsed.val("--export-urdf") {
        asm_args["export_urdf_path"] = json!(p);
    }
    if let Some(p) = parsed.val("--save") {
        asm_args["save_path"] = json!(p);
    }
    if let Some(cmode) = parsed.val("--contact-mode") {
        match cmode.trim().to_ascii_lowercase().as_str() {
            "bonded" | "frictionless" | "compression_only" | "frictional" | "coulomb" => {
                asm_args["contact_mode"] = json!(cmode);
            }
            other => {
                return ToolResult::err(
                    format!(
                        "Invalid value '{other}' for '--contact-mode' (expected bonded | frictionless | frictional)"
                    ),
                    json!({ "flag": "--contact-mode", "value": cmode }),
                );
            }
        }
    }
    match parsed.f64_non_negative("--friction-mu") {
        Ok(Some(mu)) => asm_args["friction_mu"] = json!(mu),
        Ok(None) => {}
        Err(e) => return e,
    }
    match parsed.u64("--grid-res") {
        Ok(Some(r)) => asm_args["grid_resolution"] = json!(r),
        Ok(None) => {}
        Err(e) => return e,
    }
    match parsed.u64("--fixed-body") {
        Ok(Some(i)) => asm_args["fixed_body_index"] = json!(i),
        Ok(None) => {}
        Err(e) => return e,
    }
    match parsed.u64("--loaded-body") {
        Ok(Some(i)) => asm_args["loaded_body_index"] = json!(i),
        Ok(None) => {}
        Err(e) => return e,
    }
    let has_force_flag = parsed.val("--fx").is_some()
        || parsed.val("--fy").is_some()
        || parsed.val("--fz").is_some();
    if has_force_flag {
        let fx = match parsed.f64("--fx") {
            Ok(v) => v.unwrap_or(0.0),
            Err(e) => return e,
        };
        let fy = match parsed.f64("--fy") {
            Ok(v) => v.unwrap_or(-10_000.0),
            Err(e) => return e,
        };
        let fz = match parsed.f64("--fz") {
            Ok(v) => v.unwrap_or(0.0),
            Err(e) => return e,
        };
        asm_args["force_n"] = json!([fx, fy, fz]);
    }
    match parsed.f64_non_negative("--pretension") {
        Ok(Some(p)) => asm_args["bolt_pretension_n"] = json!(p),
        Ok(None) => {}
        Err(e) => return e,
    }
    let mut sess = new_cli_session(ws_root);
    sess.call_tool("cad_assembly_run", &asm_args)
}

fn print_usage() {
    println!(
        "hainbuch-cli {} — Human-First & JSON CAD Automation CLI\n\n\
         GLOBAL OPTIONS (accepted before or after subcommand):\n  \
           --human | --summary | --short   Kompakte deutsche Zusammenfassung (GEHT / GEHT NICHT; Standard im Terminal)\n  \
           --json                          Vollstaendige Maschinen-Ausgabe (Standard in Pipes/Skripten; Env: HAINBUCH_CLI_FORMAT)\n  \
           --workspace-root <DIR> | --workspace-root=<DIR>\n  \
           --help | -h | --version | -V\n\n\
         COMMANDS:\n  \
           new <out.hcad|.hcproj> [--template empty|flange|sample_flange] [--thread M12x1.5] [--3d] [--name NAME] [--material 42CrMo4|6061|...]\n  \
           add-thread <file.hcad|.hcproj> --thread <M12x1.5> [--feature-id N | --bcd MM --count N | --x MM --y MM] [--depth MM | --through] [--3d] [--out <out.hcad|.hcproj>]\n  \
           inspect <file.hcad|.hcproj|.hcasm|.step|.iges|.stl|.brep> [--material MAT] [--balancing-rpm RPM] [--axis X|Y|Z] [--balancing-grade G2.5] [--gdt]\n  \
           topology <file.hcad|.hcproj> [--faces|--edges] [--planar] [--cylindrical] [--circular] [--limit N]\n  \
           render <file.hcad|.hcproj> <out.png> [--preset quad|iso|front|top|right|section_z|section_x] [--width 960] [--height 720] [--annotate-ids] [--no-ssaa]\n  \
           export <file.hcad|.hcproj|.hcasm|.step|.iges|.stl|.brep> <out.step|.iges|.stl|.3mf|.brep|.obj|.gltf> [--format FMT] [--ap242] [--material MAT] [--deflection MM]\n  \
           assembly <file.hcasm> [--set-material COMP_ID=MAT]... [--export-step OUT.step] [--export-stl OUT.stl] [--export-bom-csv OUT.csv] [--export-bom-json OUT.json] [--export-mass-report OUT.json] [--export-urdf OUT.urdf] [--save OUT.hcasm] [--lightweight] [--report-only] [--run-nbody-contact] [--contact-mode bonded|frictionless|frictional] [--friction-mu 0.2] [--grid-res 5] [--fixed-body 0] [--loaded-body 1] [--fx 0] [--fy -10000] [--fz 0] [--pretension 0]\n  \
           solver-info [--human|--json] [--refresh-probe]\n  \
           dfm <file.hcad|.hcproj> [--stock-allow 2.0] [--min-wall 1.5] [--min-fillet 0.5] [--report-only]\n  \
           verify <file.hcad|.hcproj|.step|.iges|.stl|.brep> [--material MAT] [--step-roundtrip] [--min-wall 1.0] [--target-vol MM3] [--vol-tol-pct 1.0] [--min-mass-kg KG] [--max-mass-kg KG] [--balancing-rpm RPM] [--balancing-grade G2_5] [--evidence-graph] [--validation-policy concept_design|industrial_release|safety_critical_production|digital_twin_release] [--coupled-scenario FILE_OR_JSON] [--hmac-key-id ID] [--hmac-secret-env VAR] [--no-watertight-mesh] [--max-mesh-vol-err-pct PCT] [--no-gdt]\n  \
           tolerance-scan <file.hcad|file.hcproj|file.hcasm> [--mode scan|defeature_preview|export_calculix|run_calculix|full|clamping_curve|monte_carlo_3d] [--rpm 6000] [--draw-force 40000] [--target-runout 10] [--samples 128] [--seed 0] [--calculix-out out.inp] [--run-ccx] [--single-body] [--timeout 120] [--grid-res 8] [--no-defeature] [--json]\n  \
           openfoam <file.hcad|.hcproj|.step> [--fluid emulsion|oil|air] [--pressure 40] [--rpm 6000] [--gap-um 5] [--seal-len 18] [--bore-count N] [--bore-dia MM] [--bore-len MM] [--bore-roughness-um 3.2] [--confirm-passage-face ID]... [--expected-brep-sha256 SHA256] [--confirmed-by NAME] [--export-dir <dir>] [--run-solver] [--screening-only] [--report-only] [--timeout 300] [--no-defeature] [--json]\n  \
           optimize <file.hcad|.hcproj> <auto-balance|add-kss|apply-tolerances|tune|snapshot|workholding-multifidelity> [--rpm 6000] [--axis Y] [--target-grade G2_5] [--out <out.hcad>] [--count 6] [--dia 5] [--bcd 95] [--depth 25] [--seed 0] [--confirm-spec SPEC_ID] [--material <mat>] [--param K=V] [--from-top] [--commit-best] [--dry-run] [--json]\n  \
           featureworks <file.hcad|.hcproj|.step|.iges|.brep|.stl>\n  \
           cam <file.hcad|.hcproj> [--controller fanuc|siemens_840d|heidenhain] [--out <file.nc|.mpf|.h>] [--stock-allow 2.0] [--stepdown 6.0] [--adaptive-trochoidal]\n  \
           fem <file.hcad|.hcproj> [--mesher auto|native|tet4|tet10|hex8] [--res 10] [--analysis-type static|thermal|buckling|thermomechanical] [--adaptive] [--fixed bottom] [--load top] [--fx 0] [--fy -5000] [--fz 0]\n  \
           modal <file.hcad|.hcproj> [--modes 4] [--mesher auto|native|tet4|tet10|hex8] [--res 8] [--fixed bottom] [--campbell] [--campbell-only] [--operating-rpm 8000] [--damping 0.02] [--anisotropy 1.0] [--unbalance 0]\n  \
           drawing <file.hcad|.hcproj|.hcasm> <out.svg|.pdf|.dxf> [--sheet A4|A3|A2|A1|A0] [--hole-table] [--no-hole-table]\n  \
           heal <file.hcad|.hcproj|.step> [--out <out.hcad|.hcproj>]\n  \
           direct-edit <file.hcad|.hcproj> <delete_face|move_face|split_face|deep_heal> [--face ID] [--faces ID1,ID2] [--offset MM] [--plane right] [--plane-offset MM] [--angle DEG] [--name NAME] [--out <out.hcad|.hcproj>]\n  \
           batch <steps.json> [--continue-on-error]  (JSON array of {{\"tool\": \"cad_...\", \"args\": {{...}}}})",
        hainbuch_core::version::display_version_long()
    );
}

fn print_command_help(spec: &CommandSpec) {
    println!("Usage: {}", spec.usage);
    println!(
        "Global options: --human | --summary | --short | --json | --workspace-root <DIR> | --workspace-root=<DIR>"
    );
}

fn parse_or_help(
    spec: &CommandSpec,
    sub_tokens: &[String],
    out_mode: CliOutputMode,
) -> Result<Option<ParsedArgs>, ExitCode> {
    match parse_command_args(spec, sub_tokens) {
        Ok(ParseOutcome::Help) => {
            print_command_help(spec);
            Ok(None)
        }
        Ok(ParseOutcome::Parsed(p)) => Ok(Some(p)),
        Err(err_res) => Err(print_result_with_mode(spec.name, &err_res, out_mode)),
    }
}

fn main() -> ExitCode {
    let raw_args: Vec<String> = std::env::args().skip(1).collect();
    if raw_args.is_empty() {
        print_usage();
        return ExitCode::SUCCESS;
    }
    let fallback_err_mode = if std::io::stdout().is_terminal() {
        CliOutputMode::Human
    } else {
        CliOutputMode::Json
    };
    let (args, global_opts) = match extract_global_options(&raw_args) {
        Ok(pair) => pair,
        Err(GlobalFlagError::Standard(err_res)) => {
            return print_result_with_mode("cli", &err_res, fallback_err_mode);
        }
        Err(GlobalFlagError::UsageConflict(err_res)) => {
            return emit_command_result("cli", &err_res, ExitCode::from(2), fallback_err_mode);
        }
    };
    let ws_root = global_opts.workspace_root;
    let out_mode = global_opts.output_mode;
    let legacy_human_mode = if global_opts.explicit_output_override {
        out_mode
    } else {
        CliOutputMode::Human
    };

    if args.is_empty() {
        return print_result_with_mode(
            "cli",
            &ToolResult::err("Missing subcommand. Run 'hainbuch-cli --help'.", json!({})),
            out_mode,
        );
    }
    if args[0] == "--help" || args[0] == "-h" {
        if args.len() == 1 {
            print_usage();
            return ExitCode::SUCCESS;
        }
        if args.len() == 2 {
            if let Some(spec) = find_command_spec(&args[1]) {
                print_command_help(spec);
                return ExitCode::SUCCESS;
            }
        }
        return print_result_with_mode(
            "cli",
            &ToolResult::err(
                format!("Unexpected extra argument(s) after '{}'", args[0]),
                json!({ "extra_args": &args[1..] }),
            ),
            out_mode,
        );
    }
    if args[0] == "--version" || args[0] == "-V" {
        if args.len() > 1 {
            return print_result_with_mode(
                "cli",
                &ToolResult::err(
                    format!("Unexpected extra argument(s) after '{}'", args[0]),
                    json!({ "extra_args": &args[1..] }),
                ),
                out_mode,
            );
        }
        println!(
            "hainbuch-cli {}",
            hainbuch_core::version::display_version_long()
        );
        return ExitCode::SUCCESS;
    }

    let sub_tokens = args.get(1..).unwrap_or(&[]);

    match args[0].as_str() {
        "new" => {
            let parsed = match parse_or_help(&SPEC_NEW, sub_tokens, out_mode) {
                Ok(Some(p)) => p,
                Ok(None) => return ExitCode::SUCCESS,
                Err(code) => return code,
            };
            let Some(out_path) = parsed.positionals.first().map(String::as_str) else {
                return print_result_with_mode(
                    "new",
                    &ToolResult::err(SPEC_NEW.usage, json!({})),
                    out_mode,
                );
            };
            let out_ext = std::path::Path::new(out_path)
                .extension()
                .and_then(|s| s.to_str())
                .unwrap_or("")
                .to_ascii_lowercase();
            if !matches!(out_ext.as_str(), "hcad" | "hcproj") {
                return print_result_with_mode(
                    "new",
                    &ToolResult::err(
                        format!(
                            "Unsupported file extension '{}' for 'hainbuch-cli new' target '{}' (only '.hcad' or '.hcproj' are allowed)",
                            if out_ext.is_empty() {
                                "<none>".to_string()
                            } else {
                                format!(".{out_ext}")
                            },
                            out_path
                        ),
                        json!({
                            "command": "new",
                            "path": out_path,
                            "extension": out_ext,
                            "valid_extensions": ["hcad", "hcproj"],
                            "file_written": false,
                        }),
                    ),
                    out_mode,
                );
            }
            let template = parsed.val("--template").unwrap_or("empty");
            if let Err(e) = validate_template(template) {
                return print_result_with_mode("new", &e, out_mode);
            }
            let is_flange_template = matches!(
                template.trim().to_ascii_lowercase().as_str(),
                "sample_flange" | "flange" | "hainbuch_flange"
            );
            let thread_opt = parsed.val("--thread").map(str::trim);
            let modeled_3d = parsed.has("--3d");
            if modeled_3d && thread_opt.is_none() {
                return print_result_with_mode(
                    "new",
                    &ToolResult::err(
                        "Flag '--3d' erfordert '--thread <GEWINDE>' (z.B. --template flange --thread M12x1.5 --3d)",
                        json!({ "command": "new", "flag": "--3d", "file_written": false }),
                    ),
                    out_mode,
                );
            }
            if let Some(raw_th) = thread_opt {
                if raw_th.is_empty() || lookup_thread_spec(raw_th).is_none() {
                    return print_result_with_mode(
                        "new",
                        &ToolResult::err(
                            format!(
                                "Unbekannte ISO/DIN-Gewindebezeichnung '{raw_th}' (nicht in ISO_THREAD_SPECS)"
                            ),
                            json!({
                                "command": "new",
                                "flag": "--thread",
                                "value": raw_th,
                                "file_written": false,
                            }),
                        ),
                        out_mode,
                    );
                }
                if !is_flange_template {
                    return print_result_with_mode(
                        "new",
                        &ToolResult::err(
                            "Flag '--thread' erfordert '--template flange' (bzw. '--template sample_flange')",
                            json!({
                                "command": "new",
                                "flag": "--thread",
                                "template": template,
                                "file_written": false,
                            }),
                        ),
                        out_mode,
                    );
                }
            }
            if let Some(m) = parsed.val("--material") {
                if let Err(e) = validate_material(m) {
                    return print_result_with_mode("new", &e, out_mode);
                }
            }
            let mut sess = new_cli_session(ws_root);
            if let Err(e) = sess.resolve_sandboxed_output_path(out_path) {
                return print_result_with_mode(
                    "new",
                    &ToolResult::err(e, json!({ "path": out_path, "file_written": false })),
                    out_mode,
                );
            }
            let mut new_args = json!({
                "template": template,
            });
            if let Some(n) = parsed.val("--name") {
                new_args["name"] = json!(n);
            } else if !is_flange_template {
                new_args["name"] = json!("Part1");
            }
            if let Some(m) = parsed.val("--material") {
                new_args["material"] = json!(m);
            }
            if let Some(th) = thread_opt {
                new_args["thread_designation"] = json!(th);
                if modeled_3d {
                    new_args["modeled_thread_3d"] = json!(true);
                }
            }
            let r1 = sess.call_tool("cad_new_part", &new_args);
            if r1.is_error {
                return print_result_with_mode("new", &r1, out_mode);
            }
            let mut r2 = sess.call_tool("cad_save", &json!({ "path": out_path }));
            if !r2.is_error {
                if let Some(obj) = r2.payload.as_object_mut() {
                    obj.insert("template".into(), json!(template));
                    for k in [
                        "part_name",
                        "material_label",
                        "material_display_name",
                        "verified_mass_kg",
                        "mass_properties",
                        "authoritative_threads",
                        "authoritative_thread_count",
                        "inferred_thread_hints",
                        "inferred_thread_hint_count",
                    ] {
                        if let Some(v) = r1.payload.get(k) {
                            obj.entry(k.to_string()).or_insert_with(|| v.clone());
                        }
                    }
                }
            }
            print_result_with_mode("new", &r2, out_mode)
        }
        "add-thread" => {
            let parsed = match parse_or_help(&SPEC_ADD_THREAD, sub_tokens, out_mode) {
                Ok(Some(p)) => p,
                Ok(None) => return ExitCode::SUCCESS,
                Err(code) => return code,
            };
            let (res, explicit_code) = run_add_thread_parsed(&parsed, ws_root);
            let code = explicit_code.unwrap_or_else(|| evaluate_standard_exit_code(&res));
            emit_command_result("add-thread", &res, code, out_mode)
        }
        "inspect" => {
            let parsed = match parse_or_help(&SPEC_INSPECT, sub_tokens, out_mode) {
                Ok(Some(p)) => p,
                Ok(None) => return ExitCode::SUCCESS,
                Err(code) => return code,
            };
            let Some(path) = parsed.positionals.first().map(String::as_str) else {
                return print_result_with_mode(
                    "inspect",
                    &ToolResult::err(SPEC_INSPECT.usage, json!({})),
                    out_mode,
                );
            };
            let bal_rpm = match parsed.f64_non_negative("--balancing-rpm") {
                Ok(v) => v,
                Err(e) => return print_result_with_mode("inspect", &e, out_mode),
            };
            if let Some(ax) = parsed.val("--axis") {
                if let Err(e) = validate_axis("--axis", ax) {
                    return print_result_with_mode("inspect", &e, out_mode);
                }
            }
            if let Some(gr) = parsed.val("--balancing-grade") {
                if let Err(e) = validate_balancing_grade("--balancing-grade", gr) {
                    return print_result_with_mode("inspect", &e, out_mode);
                }
            }
            match open_session_with_material_and_refresh(
                path,
                parsed.val("--material"),
                parsed.has("--confirm-linked-source-refresh"),
                ws_root,
            ) {
                Ok(mut s) => {
                    let mut st = s.call_tool("cad_get_state", &json!({}));
                    if !st.is_error {
                        if let Some(rpm) = bal_rpm {
                            let mut m_args = json!({
                                "mode": "mass_inertia_balancing",
                                "rpm": rpm,
                            });
                            if let Some(ax) = parsed.val("--axis") {
                                m_args["axis"] = json!(ax);
                            }
                            if let Some(gr) = parsed.val("--balancing-grade") {
                                m_args["target_grade"] = json!(gr);
                            }
                            let bal_res = s.call_tool("cad_measure", &m_args);
                            if bal_res.is_error {
                                return print_result_with_mode("inspect", &bal_res, out_mode);
                            }
                            if let Some(obj) = st.payload.as_object_mut() {
                                obj.insert(
                                    "balancing_iso1940".into(),
                                    bal_res.payload["balancing_iso1940"].clone(),
                                );
                            }
                        }
                        if parsed.has("--gdt") {
                            let gdt_res =
                                s.call_tool("cad_measure", &json!({ "mode": "gdt_runout" }));
                            if gdt_res.is_error {
                                return print_result_with_mode("inspect", &gdt_res, out_mode);
                            }
                            if let Some(obj) = st.payload.as_object_mut() {
                                obj.insert("gdt_metrology".into(), gdt_res.payload);
                            }
                        }
                    }
                    print_result_with_mode("inspect", &st, out_mode)
                }
                Err(e) => print_result_with_mode("inspect", &e, out_mode),
            }
        }
        "topology" => {
            let parsed = match parse_or_help(&SPEC_TOPOLOGY, sub_tokens, out_mode) {
                Ok(Some(p)) => p,
                Ok(None) => return ExitCode::SUCCESS,
                Err(code) => return code,
            };
            let Some(path) = parsed.positionals.first().map(String::as_str) else {
                return print_result_with_mode(
                    "topology",
                    &ToolResult::err(SPEC_TOPOLOGY.usage, json!({})),
                    out_mode,
                );
            };
            if parsed.has("--faces") && parsed.has("--edges") {
                return print_result_with_mode(
                    "topology",
                    &ToolResult::err(
                        "Incompatible flags: '--faces' and '--edges' are mutually exclusive (omit both to inspect faces and edges)",
                        json!({ "command": "topology" }),
                    ),
                    out_mode,
                );
            }
            let kind = if parsed.has("--faces") {
                "faces"
            } else if parsed.has("--edges") {
                "edges"
            } else {
                "both"
            };
            let limit_opt = match parsed.u64_positive("--limit") {
                Ok(v) => v,
                Err(e) => return print_result_with_mode("topology", &e, out_mode),
            };
            let mut topo_args = json!({
                "kind": kind,
                "planar_only": parsed.has("--planar"),
                "cylindrical_only": parsed.has("--cylindrical"),
                "circular_only": parsed.has("--circular"),
            });
            if let Some(lim) = limit_opt {
                topo_args["limit"] = json!(lim);
            }
            match open_session(path, ws_root) {
                Ok(mut s) => print_result_with_mode(
                    "topology",
                    &s.call_tool("cad_inspect_topology", &topo_args),
                    out_mode,
                ),
                Err(e) => print_result_with_mode("topology", &e, out_mode),
            }
        }
        "render" => {
            let parsed = match parse_or_help(&SPEC_RENDER, sub_tokens, out_mode) {
                Ok(Some(p)) => p,
                Ok(None) => return ExitCode::SUCCESS,
                Err(code) => return code,
            };
            let (Some(path), Some(out_png)) = (
                parsed.positionals.first().map(String::as_str),
                parsed.positionals.get(1).map(String::as_str),
            ) else {
                return print_result_with_mode(
                    "render",
                    &ToolResult::err(SPEC_RENDER.usage, json!({})),
                    out_mode,
                );
            };
            let preset = parsed.val("--preset").unwrap_or("quad");
            if RenderViewPreset::parse(preset).is_none() {
                return print_result_with_mode(
                    "render",
                    &ToolResult::err(
                        format!("Unknown render preset '{preset}'"),
                        json!({
                            "flag": "--preset",
                            "value": preset,
                            "valid": ["quad", "iso", "front", "back", "top", "bottom", "right", "left", "section_z", "section_x"]
                        }),
                    ),
                    out_mode,
                );
            }
            let width: u64 = match parsed.u64_positive("--width") {
                Ok(v) => v.unwrap_or(960),
                Err(e) => return print_result_with_mode("render", &e, out_mode),
            };
            let height: u64 = match parsed.u64_positive("--height") {
                Ok(v) => v.unwrap_or(720),
                Err(e) => return print_result_with_mode("render", &e, out_mode),
            };
            let ssaa = !parsed.has("--no-ssaa");
            let annotate_ids = parsed.has("--annotate-ids");
            match open_session(path, ws_root) {
                Ok(mut s) => print_result_with_mode(
                    "render",
                    &s.call_tool(
                        "cad_render_views",
                        &json!({
                            "preset": preset,
                            "width": width,
                            "height": height,
                            "ssaa": ssaa,
                            "annotate_ids": annotate_ids,
                            "output_path": out_png,
                        }),
                    ),
                    out_mode,
                ),
                Err(e) => print_result_with_mode("render", &e, out_mode),
            }
        }
        "dfm" => {
            let parsed = match parse_or_help(&SPEC_DFM, sub_tokens, out_mode) {
                Ok(Some(p)) => p,
                Ok(None) => return ExitCode::SUCCESS,
                Err(code) => return code,
            };
            let Some(path) = parsed.positionals.first().map(String::as_str) else {
                return print_result_with_mode(
                    "dfm",
                    &ToolResult::err(SPEC_DFM.usage, json!({})),
                    out_mode,
                );
            };
            let stock_allow: f64 = match parsed.f64_non_negative("--stock-allow") {
                Ok(v) => v.unwrap_or(2.0),
                Err(e) => return print_result_with_mode("dfm", &e, out_mode),
            };
            let min_wall: f64 = match parsed.f64_positive("--min-wall") {
                Ok(v) => v.unwrap_or(1.5),
                Err(e) => return print_result_with_mode("dfm", &e, out_mode),
            };
            let min_fillet: f64 = match parsed.f64_positive("--min-fillet") {
                Ok(v) => v.unwrap_or(0.5),
                Err(e) => return print_result_with_mode("dfm", &e, out_mode),
            };
            let report_only = parsed.has("--report-only");
            match open_session(path, ws_root) {
                Ok(mut s) => {
                    let res = s.call_tool(
                        "cad_dfm_check",
                        &json!({
                            "stock_allowance_mm": stock_allow,
                            "min_wall_mm": min_wall,
                            "min_fillet_mm": min_fillet,
                        }),
                    );
                    print_dfm_result_with_mode(&res, report_only, out_mode)
                }
                Err(e) => print_result_with_mode("dfm", &e, out_mode),
            }
        }
        "featureworks" => {
            let parsed = match parse_or_help(&SPEC_FEATUREWORKS, sub_tokens, out_mode) {
                Ok(Some(p)) => p,
                Ok(None) => return ExitCode::SUCCESS,
                Err(code) => return code,
            };
            let Some(path) = parsed.positionals.first().map(String::as_str) else {
                return print_result_with_mode(
                    "featureworks",
                    &ToolResult::err(SPEC_FEATUREWORKS.usage, json!({})),
                    out_mode,
                );
            };
            match open_session(path, ws_root) {
                Ok(mut s) => print_result_with_mode(
                    "featureworks",
                    &s.call_tool("cad_featureworks", &json!({})),
                    out_mode,
                ),
                Err(e) => print_result_with_mode("featureworks", &e, out_mode),
            }
        }
        "modal" => {
            let parsed = match parse_or_help(&SPEC_MODAL, sub_tokens, out_mode) {
                Ok(Some(p)) => p,
                Ok(None) => return ExitCode::SUCCESS,
                Err(code) => return code,
            };
            let Some(path) = parsed.positionals.first().map(String::as_str) else {
                return print_result_with_mode(
                    "modal",
                    &ToolResult::err(SPEC_MODAL.usage, json!({})),
                    out_mode,
                );
            };
            if let Some(mesher) = parsed.val("--mesher") {
                if let Err(e) = validate_mesher(mesher) {
                    return print_result_with_mode("modal", &e, out_mode);
                }
            }
            if let Some(fixed) = parsed.val("--fixed") {
                if let Err(e) = validate_boundary_side("--fixed", fixed) {
                    return print_result_with_mode("modal", &e, out_mode);
                }
            }
            let modes_opt: Option<usize> = match parsed.u64("--modes") {
                Ok(Some(v)) => match usize::try_from(v) {
                    Ok(n) => Some(n),
                    Err(_) => {
                        return print_result_with_mode(
                            "modal",
                            &ToolResult::err(
                                format!("Invalid value '{v}' for '--modes': out of range"),
                                json!({ "flag": "--modes" }),
                            ),
                            out_mode,
                        );
                    }
                },
                Ok(None) => None,
                Err(e) => return print_result_with_mode("modal", &e, out_mode),
            };
            let modes = match validate_opt_modal_num_modes(modes_opt) {
                Ok(n) => n,
                Err(msg) => {
                    return print_result_with_mode(
                        "modal",
                        &ToolResult::err(msg, json!({ "flag": "--modes" })),
                        out_mode,
                    );
                }
            };
            let res_opt: Option<usize> = match parsed.u64("--res") {
                Ok(Some(v)) => match usize::try_from(v) {
                    Ok(n) => Some(n),
                    Err(_) => {
                        return print_result_with_mode(
                            "modal",
                            &ToolResult::err(
                                format!("Invalid value '{v}' for '--res': out of range"),
                                json!({ "flag": "--res" }),
                            ),
                            out_mode,
                        );
                    }
                },
                Ok(None) => None,
                Err(e) => return print_result_with_mode("modal", &e, out_mode),
            };
            let res = match validate_opt_fem_grid_resolution(res_opt) {
                Ok(r) => r,
                Err(msg) => {
                    return print_result_with_mode(
                        "modal",
                        &ToolResult::err(msg, json!({ "flag": "--res" })),
                        out_mode,
                    );
                }
            };
            let op_rpm = match parsed.f64("--operating-rpm") {
                Ok(v) => v,
                Err(e) => return print_result_with_mode("modal", &e, out_mode),
            };
            let max_rpm = match parsed.f64("--max-rpm") {
                Ok(v) => v,
                Err(e) => return print_result_with_mode("modal", &e, out_mode),
            };
            let damping = match parsed.f64_non_negative("--damping") {
                Ok(v) => v,
                Err(e) => return print_result_with_mode("modal", &e, out_mode),
            };
            let anisotropy = match parsed.f64_positive("--anisotropy") {
                Ok(v) => v,
                Err(e) => return print_result_with_mode("modal", &e, out_mode),
            };
            let unbalance = match parsed.f64_non_negative("--unbalance") {
                Ok(v) => v,
                Err(e) => return print_result_with_mode("modal", &e, out_mode),
            };
            let mut modal_args = json!({
                "num_modes": modes,
                "grid_resolution": res,
                "include_campbell": parsed.has("--campbell"),
                "campbell_only": parsed.has("--campbell-only"),
            });
            if let Some(mesher) = parsed.val("--mesher") {
                modal_args["mesher"] = json!(mesher);
            }
            if let Some(fixed) = parsed.val("--fixed") {
                modal_args["fixed_side"] = json!(fixed);
            }
            if let Some(v) = op_rpm {
                modal_args["operating_rpm"] = json!(v);
            }
            if let Some(v) = max_rpm {
                modal_args["campbell_max_rpm"] = json!(v);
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
            match open_session_with_material_and_refresh(
                path,
                parsed.val("--material"),
                parsed.has("--confirm-linked-source-refresh"),
                ws_root,
            ) {
                Ok(mut s) => print_fem_modal_result_with_mode(
                    "modal",
                    s.call_tool("cad_modal_analysis", &modal_args),
                    out_mode,
                ),
                Err(e) => print_fem_modal_result_with_mode("modal", e, out_mode),
            }
        }
        "cam" => {
            let parsed = match parse_or_help(&SPEC_CAM, sub_tokens, out_mode) {
                Ok(Some(p)) => p,
                Ok(None) => return ExitCode::SUCCESS,
                Err(code) => return code,
            };
            let Some(path) = parsed.positionals.first().map(String::as_str) else {
                return print_result_with_mode(
                    "cam",
                    &ToolResult::err(SPEC_CAM.usage, json!({})),
                    out_mode,
                );
            };
            let controller = parsed.val("--controller").unwrap_or("fanuc");
            if let Err(e) = validate_cam_controller(controller) {
                return print_result_with_mode("cam", &e, out_mode);
            }
            let stock_allow: f64 = match parsed.f64_non_negative("--stock-allow") {
                Ok(v) => v.unwrap_or(2.0),
                Err(e) => return print_result_with_mode("cam", &e, out_mode),
            };
            let stepdown: f64 = match parsed.f64_positive("--stepdown") {
                Ok(v) => v.unwrap_or(6.0),
                Err(e) => return print_result_with_mode("cam", &e, out_mode),
            };
            let mut cam_args = json!({
                "controller": controller,
                "stock_allowance_mm": stock_allow,
                "stepdown_mm": stepdown,
                "enable_adaptive_trochoidal": parsed.has("--adaptive-trochoidal"),
            });
            if let Some(out_nc) = parsed.val("--out") {
                cam_args["output_path"] = json!(out_nc);
            }
            match open_session(path, ws_root) {
                Ok(mut s) => print_cam_result_with_mode(
                    &s.call_tool("cad_cam_generate", &cam_args),
                    out_mode,
                ),
                Err(e) => print_result_with_mode("cam", &e, out_mode),
            }
        }
        "export" => {
            let parsed = match parse_or_help(&SPEC_EXPORT, sub_tokens, out_mode) {
                Ok(Some(p)) => p,
                Ok(None) => return ExitCode::SUCCESS,
                Err(code) => return code,
            };
            let (Some(path), Some(out_file)) = (
                parsed.positionals.first().map(String::as_str),
                parsed.positionals.get(1).map(String::as_str),
            ) else {
                return print_result_with_mode(
                    "export",
                    &ToolResult::err(SPEC_EXPORT.usage, json!({})),
                    out_mode,
                );
            };
            let defl = match parsed.f64_positive("--deflection") {
                Ok(v) => v,
                Err(e) => return print_result_with_mode("export", &e, out_mode),
            };
            let is_ap242 = parsed.has("--ap242");
            let explicit_format = parsed
                .val("--format")
                .map(|s| s.trim().to_ascii_lowercase());
            if is_ap242 {
                if let Some(ref fmt) = explicit_format {
                    if !matches!(fmt.as_str(), "step_ap242" | "ap242" | "step-ap242") {
                        return print_result_with_mode(
                            "export",
                            &ToolResult::err(
                                format!(
                                    "Incompatible flags: '--ap242' cannot be combined with '--format {fmt}'"
                                ),
                                json!({ "command": "export", "format": fmt, "file_written": false, "bytes_written": 0 }),
                            ),
                            out_mode,
                        );
                    }
                }
            }
            let mut exp_args = if is_ap242 {
                json!({ "output_path": out_file, "format": "step_ap242" })
            } else if let Some(ref fmt) = explicit_format {
                json!({ "output_path": out_file, "format": fmt })
            } else {
                json!({ "output_path": out_file })
            };
            if let Some(d) = defl {
                exp_args["deflection_mm"] = json!(d);
            }
            match open_session_with_material_and_refresh(
                path,
                parsed.val("--material"),
                parsed.has("--confirm-linked-source-refresh"),
                ws_root,
            ) {
                Ok(mut s) => print_result_with_mode(
                    "export",
                    &s.call_tool("cad_export", &exp_args),
                    out_mode,
                ),
                Err(e) => print_result_with_mode("export", &e, out_mode),
            }
        }
        "fem" => {
            let parsed = match parse_or_help(&SPEC_FEM, sub_tokens, out_mode) {
                Ok(Some(p)) => p,
                Ok(None) => return ExitCode::SUCCESS,
                Err(code) => return code,
            };
            let Some(path) = parsed.positionals.first().map(String::as_str) else {
                return print_result_with_mode(
                    "fem",
                    &ToolResult::err(SPEC_FEM.usage, json!({})),
                    out_mode,
                );
            };
            if let Some(mesher) = parsed.val("--mesher") {
                if let Err(e) = validate_mesher(mesher) {
                    return print_result_with_mode("fem", &e, out_mode);
                }
            }
            if let Some(fixed) = parsed.val("--fixed") {
                if let Err(e) = validate_boundary_side("--fixed", fixed) {
                    return print_result_with_mode("fem", &e, out_mode);
                }
            }
            if let Some(load) = parsed.val("--load") {
                if let Err(e) = validate_boundary_side("--load", load) {
                    return print_result_with_mode("fem", &e, out_mode);
                }
            }
            if let Some(at) = parsed.val("--analysis-type") {
                if let Err(e) = validate_fem_analysis_type(at) {
                    return print_result_with_mode("fem", &e, out_mode);
                }
            }
            let res_opt: Option<usize> = match parsed.u64("--res") {
                Ok(Some(v)) => match usize::try_from(v) {
                    Ok(n) => Some(n),
                    Err(_) => {
                        return print_result_with_mode(
                            "fem",
                            &ToolResult::err(
                                format!("Invalid value '{v}' for '--res': out of range"),
                                json!({ "flag": "--res" }),
                            ),
                            out_mode,
                        );
                    }
                },
                Ok(None) => None,
                Err(e) => return print_result_with_mode("fem", &e, out_mode),
            };
            let res = match validate_opt_fem_grid_resolution(res_opt) {
                Ok(r) => r,
                Err(msg) => {
                    return print_result_with_mode(
                        "fem",
                        &ToolResult::err(msg, json!({ "flag": "--res" })),
                        out_mode,
                    );
                }
            };
            let fx: f64 = match parsed.f64("--fx") {
                Ok(v) => v.unwrap_or(0.0),
                Err(e) => return print_result_with_mode("fem", &e, out_mode),
            };
            let fy: f64 = match parsed.f64("--fy") {
                Ok(v) => v.unwrap_or(-5000.0),
                Err(e) => return print_result_with_mode("fem", &e, out_mode),
            };
            let fz: f64 = match parsed.f64("--fz") {
                Ok(v) => v.unwrap_or(0.0),
                Err(e) => return print_result_with_mode("fem", &e, out_mode),
            };
            let mut fem_args = json!({
                "grid_resolution": res,
                "force_n": [fx, fy, fz],
                "adaptive_convergence": parsed.has("--adaptive"),
            });
            if let Some(mesher) = parsed.val("--mesher") {
                fem_args["mesher"] = json!(mesher);
            }
            if let Some(fixed) = parsed.val("--fixed") {
                fem_args["fixed_side"] = json!(fixed);
            }
            if let Some(load) = parsed.val("--load") {
                fem_args["load_side"] = json!(load);
            }
            if let Some(at) = parsed.val("--analysis-type") {
                fem_args["analysis_type"] = json!(at);
            }
            match open_session_with_material_and_refresh(
                path,
                parsed.val("--material"),
                parsed.has("--confirm-linked-source-refresh"),
                ws_root,
            ) {
                Ok(mut s) => print_fem_modal_result_with_mode(
                    "fem",
                    s.call_tool("cad_run_fem", &fem_args),
                    out_mode,
                ),
                Err(e) => print_fem_modal_result_with_mode("fem", e, out_mode),
            }
        }
        "assembly" => {
            let parsed = match parse_or_help(&SPEC_ASSEMBLY, sub_tokens, out_mode) {
                Ok(Some(p)) => p,
                Ok(None) => return ExitCode::SUCCESS,
                Err(code) => return code,
            };
            let (finalized, code) = finalize_cli_assembly_result(
                run_assembly_parsed(&parsed, ws_root),
                parsed.has("--report-only"),
            );
            emit_command_result("assembly", &finalized, code, out_mode)
        }
        "solver-info" => {
            let parsed = match parse_or_help(&SPEC_SOLVER_INFO, sub_tokens, out_mode) {
                Ok(Some(p)) => p,
                Ok(None) => return ExitCode::SUCCESS,
                Err(code) => return code,
            };
            let payload = build_solver_info_payload(parsed.has("--refresh-probe"));
            let res = ToolResult::ok(payload);
            emit_command_result("solver-info", &res, ExitCode::SUCCESS, legacy_human_mode)
        }
        "drawing" => {
            let parsed = match parse_or_help(&SPEC_DRAWING, sub_tokens, out_mode) {
                Ok(Some(p)) => p,
                Ok(None) => return ExitCode::SUCCESS,
                Err(code) => return code,
            };
            let (Some(path), Some(out_file)) = (
                parsed.positionals.first().map(String::as_str),
                parsed.positionals.get(1).map(String::as_str),
            ) else {
                return print_result_with_mode(
                    "drawing",
                    &ToolResult::err(SPEC_DRAWING.usage, json!({})),
                    out_mode,
                );
            };
            if parsed.has("--hole-table") && parsed.has("--no-hole-table") {
                let err_res = ToolResult::err(
                    "Konflikt: '--hole-table' und '--no-hole-table' koennen nicht gleichzeitig angegeben werden.",
                    json!({ "command": "drawing", "file_written": false }),
                );
                return emit_command_result("drawing", &err_res, ExitCode::from(2), out_mode);
            }
            let show_hole_table = !parsed.has("--no-hole-table");
            let sheet_opt = parsed.val("--sheet");
            if let Some(sheet) = sheet_opt {
                if let Err(e) = validate_sheet_size(sheet) {
                    return print_result_with_mode("drawing", &e, out_mode);
                }
            }
            let ext = std::path::Path::new(out_file)
                .extension()
                .and_then(|s| s.to_str())
                .unwrap_or("svg")
                .to_ascii_lowercase();
            let mut drw_args = json!({
                "format": ext,
                "output_path": out_file,
                "show_hole_table": show_hole_table,
            });
            if let Some(sheet) = sheet_opt {
                drw_args["sheet_size"] = json!(sheet);
            }
            match open_session(path, ws_root) {
                Ok(mut s) => print_result_with_mode(
                    "drawing",
                    &s.call_tool("cad_generate_drawing", &drw_args),
                    out_mode,
                ),
                Err(e) => print_result_with_mode("drawing", &e, out_mode),
            }
        }
        "heal" => {
            let parsed = match parse_or_help(&SPEC_HEAL, sub_tokens, out_mode) {
                Ok(Some(p)) => p,
                Ok(None) => return ExitCode::SUCCESS,
                Err(code) => return code,
            };
            let Some(path) = parsed.positionals.first().map(String::as_str) else {
                return print_result_with_mode(
                    "heal",
                    &ToolResult::err(SPEC_HEAL.usage, json!({})),
                    out_mode,
                );
            };
            let out_opt = parsed.val("--out");
            match open_session(path, ws_root) {
                Ok(mut s) => {
                    if let Some(out_path) = out_opt {
                        if let Err(e) = s.resolve_sandboxed_output_path(out_path) {
                            return print_result_with_mode(
                                "heal",
                                &ToolResult::err(e, json!({ "out": out_path })),
                                out_mode,
                            );
                        }
                    }
                    let res = s.call_tool("cad_direct_edit", &json!({ "action": "deep_heal" }));
                    if res.is_error || res.payload.get("ok").and_then(Value::as_bool) != Some(true)
                    {
                        return print_result_with_mode("heal", &res, out_mode);
                    }
                    if let Some(out_path) = out_opt {
                        let save_res = s.call_tool("cad_save", &json!({ "path": out_path }));
                        if save_res.is_error {
                            return print_result_with_mode("heal", &save_res, out_mode);
                        }
                    }
                    print_result_with_mode("heal", &res, out_mode)
                }
                Err(e) => print_result_with_mode("heal", &e, out_mode),
            }
        }
        "direct-edit" => {
            let parsed = match parse_or_help(&SPEC_DIRECT_EDIT, sub_tokens, out_mode) {
                Ok(Some(p)) => p,
                Ok(None) => return ExitCode::SUCCESS,
                Err(code) => return code,
            };
            let (Some(path), Some(action)) = (
                parsed.positionals.first().map(String::as_str),
                parsed.positionals.get(1).map(String::as_str),
            ) else {
                return print_result_with_mode(
                    "direct-edit",
                    &ToolResult::err(SPEC_DIRECT_EDIT.usage, json!({})),
                    out_mode,
                );
            };
            if !matches!(
                action,
                "delete_face" | "move_face" | "split_face" | "deep_heal"
            ) {
                return print_result_with_mode(
                    "direct-edit",
                    &ToolResult::err(
                        format!(
                            "Unknown direct-edit action '{action}' (expected delete_face | move_face | split_face | deep_heal)"
                        ),
                        json!({
                            "action": action,
                            "valid": ["delete_face", "move_face", "split_face", "deep_heal"]
                        }),
                    ),
                    out_mode,
                );
            }
            if let Some(plane) = parsed.val("--plane") {
                if let Err(e) = validate_base_plane(plane) {
                    return print_result_with_mode("direct-edit", &e, out_mode);
                }
            }
            let mut de_args = json!({ "action": action });
            match parsed.u64("--face") {
                Ok(Some(fid)) => de_args["face_id"] = json!(fid),
                Ok(None) => {}
                Err(e) => return print_result_with_mode("direct-edit", &e, out_mode),
            }
            if let Some(fids_str) = parsed.val("--faces") {
                let mut ids: Vec<u64> = Vec::new();
                for tok in fids_str.split(',') {
                    let t = tok.trim();
                    if t.is_empty() {
                        return print_result_with_mode(
                            "direct-edit",
                            &ToolResult::err(
                                format!("Empty face ID token in --faces '{fids_str}'"),
                                json!({ "flag": "--faces", "value": fids_str }),
                            ),
                            out_mode,
                        );
                    }
                    match t.parse::<u64>() {
                        Ok(id) => ids.push(id),
                        Err(_) => {
                            return print_result_with_mode(
                                "direct-edit",
                                &ToolResult::err(
                                    format!(
                                        "Invalid integer face ID '{t}' in --faces '{fids_str}'"
                                    ),
                                    json!({ "flag": "--faces", "value": fids_str }),
                                ),
                                out_mode,
                            );
                        }
                    }
                }
                if ids.is_empty() {
                    return print_result_with_mode(
                        "direct-edit",
                        &ToolResult::err(
                            "Flag '--faces' requires at least one integer face ID",
                            json!({ "flag": "--faces", "value": fids_str }),
                        ),
                        out_mode,
                    );
                }
                de_args["face_ids"] = json!(ids);
            }
            match parsed.f64("--offset") {
                Ok(Some(off)) => de_args["offset_mm"] = json!(off),
                Ok(None) => {}
                Err(e) => return print_result_with_mode("direct-edit", &e, out_mode),
            }
            if let Some(plane) = parsed.val("--plane") {
                de_args["plane"] = json!(plane);
            }
            match parsed.f64("--plane-offset") {
                Ok(Some(poff)) => de_args["plane_offset_mm"] = json!(poff),
                Ok(None) => {}
                Err(e) => return print_result_with_mode("direct-edit", &e, out_mode),
            }
            match parsed.f64("--angle") {
                Ok(Some(ang)) => de_args["angle_deg"] = json!(ang),
                Ok(None) => {}
                Err(e) => return print_result_with_mode("direct-edit", &e, out_mode),
            }
            if let Some(name) = parsed.val("--name") {
                de_args["name"] = json!(name);
            }
            let out_opt = parsed.val("--out");
            match open_session(path, ws_root) {
                Ok(mut s) => {
                    if let Some(out_path) = out_opt {
                        if let Err(e) = s.resolve_sandboxed_output_path(out_path) {
                            return print_result_with_mode(
                                "direct-edit",
                                &ToolResult::err(e, json!({ "out": out_path })),
                                out_mode,
                            );
                        }
                    }
                    let res = s.call_tool("cad_direct_edit", &de_args);
                    if res.is_error || res.payload.get("ok").and_then(Value::as_bool) != Some(true)
                    {
                        return print_result_with_mode("direct-edit", &res, out_mode);
                    }
                    if let Some(out_path) = out_opt {
                        let save_res = s.call_tool("cad_save", &json!({ "path": out_path }));
                        if save_res.is_error {
                            return print_result_with_mode("direct-edit", &save_res, out_mode);
                        }
                    }
                    print_result_with_mode("direct-edit", &res, out_mode)
                }
                Err(e) => print_result_with_mode("direct-edit", &e, out_mode),
            }
        }
        "batch" => {
            let parsed = match parse_or_help(&SPEC_BATCH, sub_tokens, out_mode) {
                Ok(Some(p)) => p,
                Ok(None) => return ExitCode::SUCCESS,
                Err(code) => return code,
            };
            let Some(script_path) = parsed.positionals.first().map(String::as_str) else {
                return print_result_with_mode(
                    "batch",
                    &ToolResult::err(SPEC_BATCH.usage, json!({})),
                    out_mode,
                );
            };
            let summary =
                run_batch_with_opts(script_path, parsed.has("--continue-on-error"), ws_root);
            print_result_with_mode("batch", &summary, out_mode)
        }
        "verify" => {
            let parsed = match parse_or_help(&SPEC_VERIFY, sub_tokens, out_mode) {
                Ok(Some(p)) => p,
                Ok(None) => return ExitCode::SUCCESS,
                Err(code) => return code,
            };
            let Some(file) = parsed.positionals.first().map(String::as_str) else {
                return print_result_with_mode(
                    "verify",
                    &ToolResult::err(SPEC_VERIFY.usage, json!({})),
                    out_mode,
                );
            };
            let min_wall = match parsed.f64_positive("--min-wall") {
                Ok(v) => v,
                Err(e) => return print_result_with_mode("verify", &e, out_mode),
            };
            let target_vol = match parsed.f64_positive("--target-vol") {
                Ok(v) => v,
                Err(e) => return print_result_with_mode("verify", &e, out_mode),
            };
            let vol_tol = match parsed.f64_non_negative("--vol-tol-pct") {
                Ok(v) => v,
                Err(e) => return print_result_with_mode("verify", &e, out_mode),
            };
            let min_mass = match parsed.f64_non_negative("--min-mass-kg") {
                Ok(v) => v,
                Err(e) => return print_result_with_mode("verify", &e, out_mode),
            };
            let max_mass = match parsed.f64_positive("--max-mass-kg") {
                Ok(v) => v,
                Err(e) => return print_result_with_mode("verify", &e, out_mode),
            };
            let balancing_rpm = match parsed.f64_non_negative("--balancing-rpm") {
                Ok(v) => v,
                Err(e) => return print_result_with_mode("verify", &e, out_mode),
            };
            let max_mesh_vol_err = match parsed.f64_non_negative("--max-mesh-vol-err-pct") {
                Ok(v) => v,
                Err(e) => return print_result_with_mode("verify", &e, out_mode),
            };
            if let Some(grade) = parsed.val("--balancing-grade") {
                if let Err(e) = validate_balancing_grade("--balancing-grade", grade) {
                    return print_result_with_mode("verify", &e, out_mode);
                }
            }
            if let Some(vp) = parsed.val("--validation-policy") {
                if let Err(e) = validate_validation_policy(vp) {
                    return print_result_with_mode("verify", &e, out_mode);
                }
            }
            let pmi_scope = match parsed.val("--pmi-verification-scope") {
                Some(raw) => match validate_pmi_verification_scope(raw) {
                    Ok(s) => Some(s),
                    Err(e) => return print_result_with_mode("verify", &e, out_mode),
                },
                None => None,
            };
            if parsed.has("--no-gdt") && parsed.has("--require-pmi-gdt") {
                return print_result_with_mode(
                    "verify",
                    &ToolResult::err(
                        "Incompatible flags: '--no-gdt' and '--require-pmi-gdt' cannot be combined",
                        json!({ "command": "verify" }),
                    ),
                    out_mode,
                );
            }
            let mut sess = match open_session_with_material_and_refresh(
                file,
                parsed.val("--material"),
                parsed.has("--confirm-linked-source-refresh"),
                ws_root,
            ) {
                Ok(s) => s,
                Err(e) => return print_result_with_mode("verify", &e, out_mode),
            };
            let mut v_args = json!({
                "verify_step_roundtrip": parsed.has("--step-roundtrip"),
                "require_watertight_mesh": !parsed.has("--no-watertight-mesh"),
                "verify_pmi_gdt": !parsed.has("--no-gdt"),
            });
            if parsed.has("--require-pmi-gdt") {
                v_args["require_pmi_gdt_present"] = json!(true);
            }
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
            if let Some(grade) = parsed.val("--balancing-grade") {
                v_args["target_balancing_grade"] = json!(grade);
            }
            if let Some(me) = max_mesh_vol_err {
                v_args["max_mesh_volume_error_pct"] = json!(me);
            }
            if parsed.has("--evidence-graph") {
                v_args["build_evidence_graph"] = json!(true);
            }
            if let Some(vp) = parsed.val("--validation-policy") {
                v_args["validation_policy"] = json!(vp);
            }
            if let Some(scope) = pmi_scope {
                v_args["pmi_verification_scope"] = json!(scope);
            }
            if let Some(kid) = parsed.val("--hmac-key-id") {
                if kid.trim().is_empty() {
                    return print_result_with_mode(
                        "verify",
                        &ToolResult::err(
                            "Flag '--hmac-key-id' cannot be empty",
                            json!({
                                "command": "verify",
                                "overall_verdict": OverallEngineeringVerdict::Fail,
                            }),
                        ),
                        out_mode,
                    );
                }
                if parsed.val("--hmac-secret-env").is_none() {
                    return print_result_with_mode(
                        "verify",
                        &ToolResult::err(
                            "Flag '--hmac-key-id' requires '--hmac-secret-env <ENV_VAR>' referencing a non-empty (>= 16 byte) signing secret",
                            json!({
                                "command": "verify",
                                "hmac_key_id": kid,
                                "hmac_secret_env": Value::Null,
                                "overall_verdict": OverallEngineeringVerdict::Fail,
                            }),
                        ),
                        out_mode,
                    );
                }
                v_args["hmac_key_id"] = json!(kid);
            }
            if let Some(senv) = parsed.val("--hmac-secret-env") {
                v_args["hmac_secret_env"] = json!(senv);
            }
            if let Some(sc_raw) = parsed.val("--coupled-scenario") {
                let sc_json_str = if sc_raw.trim_start().starts_with('{') {
                    sc_raw.to_string()
                } else {
                    let resolved = match sess.resolve_sandboxed_path(sc_raw) {
                        Ok(p) => p,
                        Err(e) => {
                            return print_result_with_mode(
                                "verify",
                                &ToolResult::err(e, json!({ "coupled_scenario": sc_raw })),
                                out_mode,
                            );
                        }
                    };
                    match std::fs::read_to_string(&resolved) {
                        Ok(s) => s,
                        Err(e) => {
                            return print_result_with_mode(
                                "verify",
                                &ToolResult::err(
                                    format!("Failed to read coupled_scenario file '{sc_raw}': {e}"),
                                    json!({ "coupled_scenario": sc_raw }),
                                ),
                                out_mode,
                            );
                        }
                    }
                };
                match serde_json::from_str::<Value>(&sc_json_str) {
                    Ok(v) => v_args["coupled_scenario"] = v,
                    Err(e) => {
                        return print_result_with_mode(
                            "verify",
                            &ToolResult::err(
                                format!("Invalid coupled_scenario JSON: {e}"),
                                json!({}),
                            ),
                            out_mode,
                        );
                    }
                }
            }
            let res = sess.call_tool("cad_verify_engineering", &v_args);
            print_verify_result_with_mode(&res, out_mode)
        }
        "tolerance-scan" => {
            let parsed = match parse_or_help(&SPEC_TOLERANCE_SCAN, sub_tokens, out_mode) {
                Ok(Some(p)) => p,
                Ok(None) => return ExitCode::SUCCESS,
                Err(code) => return code,
            };
            let res = run_tolerance_scan_parsed(&parsed, ws_root);
            let code = evaluate_solver_tool_exit_code(&res);
            let mode = if res.is_error {
                out_mode
            } else {
                legacy_human_mode
            };
            emit_command_result("tolerance-scan", &res, code, mode)
        }
        "openfoam" | "cfd" => {
            let parsed = match parse_or_help(&SPEC_OPENFOAM, sub_tokens, out_mode) {
                Ok(Some(p)) => p,
                Ok(None) => return ExitCode::SUCCESS,
                Err(code) => return code,
            };
            let screening_only = parsed.has("--screening-only") || parsed.has("--report-only");
            let (finalized, code) =
                finalize_cli_openfoam_result(run_openfoam_parsed(&parsed, ws_root), screening_only);
            let mode = if finalized.is_error {
                out_mode
            } else {
                legacy_human_mode
            };
            emit_command_result("openfoam", &finalized, code, mode)
        }
        "optimize" => {
            let parsed = match parse_or_help(&SPEC_OPTIMIZE, sub_tokens, out_mode) {
                Ok(Some(p)) => p,
                Ok(None) => return ExitCode::SUCCESS,
                Err(code) => return code,
            };
            let res = run_optimize_parsed(&parsed, ws_root);
            let code = evaluate_standard_exit_code(&res);
            let mode = if res.is_error {
                out_mode
            } else {
                legacy_human_mode
            };
            emit_command_result("optimize", &res, code, mode)
        }
        other => print_result_with_mode(
            "cli",
            &ToolResult::err(
                format!("Unknown subcommand '{other}'. Run 'hainbuch-cli --help'."),
                json!({ "subcommand": other }),
            ),
            out_mode,
        ),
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

        let flange = hainbuch_core::PartDocument::sample_hainbuch_flange();
        flange.save_to_file(&ws.join("flange.hcad")).unwrap();

        // 0. Calling tolerance-scan WITHOUT a file MUST fail closed (never fabricate sample flange!)
        let missing_file = run_tolerance_scan_command(&svec(&["tolerance-scan"]), Some(ws.clone()));
        assert!(
            missing_file.is_error,
            "tolerance-scan without input file must fail closed: {}",
            missing_file.payload
        );

        // 1. Default scan + CalculiX export inside workspace with explicit file
        let ok_res = run_tolerance_scan_command(
            &svec(&[
                "tolerance-scan",
                "flange.hcad",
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
                "flange.hcad",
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
                    "flange.hcad",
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

        // 1. openfoam analyze on DN110 bolt-hole-only flange MUST fail closed (0 confirmed KSS passages!)
        let cfd_dn110 = run_openfoam_command(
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
            !cfd_dn110.is_error,
            "CLI openfoam analyze should return structured fail-closed payload: {}",
            cfd_dn110.payload
        );
        assert_eq!(cfd_dn110.payload["ok"], false);
        assert_eq!(cfd_dn110.payload["overall_verdict"], "NOT_VERIFIED");
        assert_eq!(cfd_dn110.payload["chip_evacuation_score"], 0.0);
        assert_eq!(cfd_dn110.payload["jet_velocity_m_s"], 0.0);
        assert_eq!(
            cfd_dn110.payload["case_suitability"]["case_export_allowed"],
            false
        );
        assert_eq!(
            cfd_dn110.payload["confirmed_passages"]
                .as_array()
                .map(|a| a.len()),
            Some(0)
        );
        assert!(
            cfd_dn110.payload["discovered_candidates"]
                .as_array()
                .is_some_and(|a| !a.is_empty()
                    && a.iter()
                        .all(|c| c["role"] == "BOLT_OR_FASTENER_HOLE_EXCLUDED")),
            "DN110 bolt holes must be excluded as BOLT_OR_FASTENER_HOLE_EXCLUDED: {}",
            cfd_dn110.payload["discovered_candidates"]
        );
        assert_eq!(
            evaluate_solver_tool_exit_code(&cfd_dn110),
            ExitCode::FAILURE
        );

        let cfd_dn110_exp = run_openfoam_command(
            &svec(&[
                "openfoam",
                "flange.hcad",
                "--export-dir",
                "cfd_blocked_dn110",
                "--json",
            ]),
            Some(ws.clone()),
        );
        assert!(
            cfd_dn110_exp.is_error,
            "DN110 export without confirmed KSS passages must fail closed"
        );
        assert_eq!(
            cfd_dn110_exp.payload["details"]["solver_outcome"],
            "BLOCKED_BEFORE_EXPORT"
        );
        assert!(!ws.join("cfd_blocked_dn110").exists());

        // 2. optimize add-kss -> produces explicit KSS passages, then openfoam analyze & export succeed honestly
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

        // 3. openfoam analyze + export on explicit-KSS part (positive control) + traversal rejection
        let cfd_kss_an = run_openfoam_command(
            &svec(&[
                "openfoam",
                "flange_kss.hcad",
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
            !cfd_kss_an.is_error && cfd_kss_an.payload["ok"] == true,
            "CLI openfoam analyze on explicit-KSS part failed: {}",
            cfd_kss_an.payload
        );
        assert_eq!(cfd_kss_an.payload["overall_verdict"], "NOT_VERIFIED");
        assert_eq!(
            cfd_kss_an.payload["case_suitability"]["case_export_allowed"],
            true
        );
        assert!(
            cfd_kss_an.payload["jet_velocity_m_s"]
                .as_f64()
                .unwrap_or(0.0)
                > 10.0
        );
        assert!(cfd_kss_an.payload["verified_cfd_score"].is_null());
        let (cfd_default_res, cfd_default_code) =
            finalize_cli_openfoam_result(cfd_kss_an.clone(), false);
        assert_eq!(cfd_default_code, ExitCode::FAILURE);
        assert_eq!(cfd_default_res.payload["ok"], false);
        let (cfd_screen_res, cfd_screen_code) = finalize_cli_openfoam_result(cfd_kss_an, true);
        assert_eq!(cfd_screen_code, ExitCode::SUCCESS);
        assert_eq!(cfd_screen_res.payload["overall_verdict"], "NOT_VERIFIED");

        let cfd_exp = run_openfoam_command(
            &svec(&[
                "openfoam",
                "flange_kss.hcad",
                "--export-dir",
                "cfd_case",
                "--json",
            ]),
            Some(ws.clone()),
        );
        assert!(
            !cfd_exp.is_error && cfd_exp.payload["ok"] == true,
            "CLI openfoam export on explicit-KSS part failed: {}",
            cfd_exp.payload
        );
        assert_eq!(cfd_exp.payload["overall_verdict"], "NOT_VERIFIED");
        assert_eq!(cfd_exp.payload["offline_case_draft_only"], true);
        assert!(ws.join("cfd_case/Allrun").is_file());
        assert!(ws.join("cfd_case/system/controlDict").is_file());
        assert!(ws.join("cfd_case/hainbuch_case_manifest.json").is_file());

        let cfd_bad = run_openfoam_command(
            &svec(&[
                "openfoam",
                "flange_kss.hcad",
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

        // 4. optimize apply-tolerances (read-only preview by default, 0 sentinel overwrite) & tune
        let sentinel_tol = ws.join("flange_tol_sentinel.hcad");
        std::fs::write(&sentinel_tol, b"TOL_SENTINEL_UNTOUCHED").unwrap();
        let opt_tol = run_optimize_command(
            &svec(&[
                "optimize",
                "flange.hcad",
                "apply-tolerances",
                "--rpm",
                "6000",
                "--out",
                "flange_tol_sentinel.hcad",
                "--json",
            ]),
            Some(ws.clone()),
        );
        assert!(
            !opt_tol.is_error,
            "CLI optimize apply-tolerances unconfirmed --out should return structured payload: {}",
            opt_tol.payload
        );
        assert_eq!(opt_tol.payload["ok"], false);
        assert_eq!(opt_tol.payload["applied"], false);
        assert_eq!(opt_tol.payload["committed"], false);
        assert_eq!(opt_tol.payload["persisted_to_disk"], false);
        assert!(opt_tol.payload["saved_to"].is_null());
        assert_eq!(opt_tol.payload["read_only_preview"], true);
        assert!(opt_tol.payload["plan_fingerprint_sha256"]
            .as_str()
            .is_some_and(|s| s.len() == 64));
        assert_eq!(
            std::fs::read(&sentinel_tol).unwrap(),
            b"TOL_SENTINEL_UNTOUCHED",
            "unconfirmed apply-tolerances must NOT overwrite --out sentinel"
        );

        let opt_tune_unknown = run_optimize_command(
            &svec(&[
                "optimize",
                "flange.hcad",
                "tune",
                "--material",
                "Ti6Al4V",
                "--param",
                "kss_pressure=60",
                "--out",
                "flange_never_unknown.hcad",
                "--json",
            ]),
            Some(ws.clone()),
        );
        assert!(
            opt_tune_unknown.is_error,
            "CLI optimize tune must reject unknown parameter 'kss_pressure': {}",
            opt_tune_unknown.payload
        );
        assert!(!ws.join("flange_never_unknown.hcad").exists());

        let opt_tune = run_optimize_command(
            &svec(&[
                "optimize",
                "flange.hcad",
                "tune",
                "--material",
                "Ti6Al4V",
                "--param",
                "Flansch_H=20",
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

    #[test]
    fn cli_extract_global_flags_rejects_duplicate_workspace_root() {
        let dir = std::env::temp_dir().join(format!(
            "hainbuch_cli_dup_ws_{}_{}",
            std::process::id(),
            hainbuch_core::live_sync::now_unix_ms()
        ));
        std::fs::create_dir_all(&dir).unwrap();
        let dir_str = dir.to_string_lossy().to_string();
        let eq_flag = format!("--workspace-root={dir_str}");

        for dup in [
            svec(&[
                "--workspace-root",
                &dir_str,
                "--workspace-root",
                &dir_str,
                "dfm",
                "part.hcad",
            ]),
            svec(&["dfm", "part.hcad", &eq_flag, &eq_flag]),
            svec(&["--workspace-root", &dir_str, "dfm", "part.hcad", &eq_flag]),
            svec(&[&eq_flag, "dfm", "part.hcad", "--workspace-root", &dir_str]),
        ] {
            let err = extract_global_flags_with_env(&dup, None)
                .expect_err("duplicate --workspace-root must be rejected");
            assert!(
                err.payload["error"]
                    .as_str()
                    .unwrap_or("")
                    .contains("Duplicate"),
                "expected duplicate error, got: {}",
                err.payload
            );
        }

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn cli_dfm_and_verdict_exit_contracts_fail_closed() {
        // DFM pass
        let dfm_pass = ToolResult::ok(json!({ "ok": true, "passed": true, "dfm_score": 94 }));
        assert_eq!(evaluate_dfm_exit_code(&dfm_pass, false), ExitCode::SUCCESS);
        assert_eq!(evaluate_dfm_exit_code(&dfm_pass, true), ExitCode::SUCCESS);

        // DFM engineering fail (transport ok=true, passed=false)
        let dfm_fail = ToolResult::ok(json!({ "ok": true, "passed": false, "dfm_score": 64 }));
        assert_eq!(evaluate_dfm_exit_code(&dfm_fail, false), ExitCode::FAILURE);
        assert_eq!(evaluate_dfm_exit_code(&dfm_fail, true), ExitCode::SUCCESS);

        // DFM fail-closed when `passed` is missing or non-boolean
        let dfm_missing = ToolResult::ok(json!({ "ok": true, "dfm_score": 94 }));
        assert_eq!(
            evaluate_dfm_exit_code(&dfm_missing, false),
            ExitCode::FAILURE
        );
        let dfm_non_bool = ToolResult::ok(json!({ "ok": true, "passed": "true" }));
        assert_eq!(
            evaluate_dfm_exit_code(&dfm_non_bool, false),
            ExitCode::FAILURE
        );
        let dfm_null = ToolResult::ok(json!({ "ok": true, "passed": null }));
        assert_eq!(evaluate_dfm_exit_code(&dfm_null, false), ExitCode::FAILURE);

        // Transport/tool error MUST remain non-zero even with --report-only
        let transport_err = ToolResult::err("file missing", json!({}));
        assert_eq!(
            evaluate_dfm_exit_code(&transport_err, false),
            ExitCode::FAILURE
        );
        assert_eq!(
            evaluate_dfm_exit_code(&transport_err, true),
            ExitCode::FAILURE
        );
        let ok_false = ToolResult::ok(json!({ "ok": false, "passed": true }));
        assert_eq!(evaluate_dfm_exit_code(&ok_false, true), ExitCode::FAILURE);

        // Standard and solver exit contracts fail closed on ok!=true or solver failure
        assert_eq!(
            evaluate_standard_exit_code(&ToolResult::ok(json!({ "ok": true }))),
            ExitCode::SUCCESS
        );
        assert_eq!(
            evaluate_standard_exit_code(&ToolResult::ok(json!({ "ok": false }))),
            ExitCode::FAILURE
        );
        assert_eq!(
            evaluate_standard_exit_code(&ToolResult::ok(json!({}))),
            ExitCode::FAILURE
        );
        assert_eq!(
            evaluate_solver_tool_exit_code(&ToolResult::ok(
                json!({ "ok": true, "deck_valid": false })
            )),
            ExitCode::FAILURE
        );
        assert_eq!(
            evaluate_solver_tool_exit_code(&ToolResult::ok(json!({
                "ok": true,
                "solve_result": { "converged": false, "exit_code": 0 }
            }))),
            ExitCode::FAILURE
        );
        assert_eq!(
            evaluate_solver_tool_exit_code(&ToolResult::ok(json!({
                "ok": true,
                "solve_result": { "converged": true, "exit_code": 2 }
            }))),
            ExitCode::FAILURE
        );
        assert_eq!(
            evaluate_solver_tool_exit_code(&ToolResult::ok(json!({
                "ok": true,
                "solve_result": { "converged": true, "exit_code": 0 }
            }))),
            ExitCode::SUCCESS
        );
    }

    #[test]
    fn cli_strict_command_parser_rejects_malformed_and_preserves_legit_forms() {
        // 1. Unknown / typo / duplicate / missing value / stray positional rejected on dfm
        for bad in [
            svec(&["part.hcad", "--bogus-flag"]),
            svec(&["part.hcad", "--min-wal", "1000"]),
            svec(&["part.hcad", "--min-wall", "1.5", "--min-wall", "2.0"]),
            svec(&["part.hcad", "--min-wall=1.5", "--min-wall", "2.0"]),
            svec(&["part.hcad", "--report-only", "--report-only"]),
            svec(&["part.hcad", "--report-only=true"]),
            svec(&["part.hcad", "--min-wall"]),
            svec(&["part.hcad", "--min-wall="]),
            svec(&["part.hcad", "--min-wall", "--stock-allow", "2.0"]),
            svec(&["part.hcad", "--min-wall", "--help"]),
            svec(&["part.hcad", "extra_positional"]),
            svec(&["part.hcad", "-x"]),
            svec(&[]),
        ] {
            assert!(
                parse_command_args(&SPEC_DFM, &bad).is_err(),
                "expected strict parse error for dfm args {bad:?}"
            );
        }

        // 2. Valid negative numeric values & signed sides accepted on fem and direct-edit
        let fem_ok = match parse_command_args(
            &SPEC_FEM,
            &svec(&[
                "part.hcad",
                "--fx",
                "-125.5",
                "--fy",
                "-5000",
                "--fz",
                "-0.1",
                "--fixed",
                "-y",
                "--load",
                "+y",
            ]),
        )
        .expect("valid negative numbers on fem")
        {
            ParseOutcome::Parsed(p) => p,
            ParseOutcome::Help => panic!("unexpected Help"),
        };
        assert_eq!(fem_ok.f64("--fx").unwrap(), Some(-125.5));
        assert_eq!(fem_ok.f64("--fy").unwrap(), Some(-5000.0));
        assert_eq!(fem_ok.f64("--fz").unwrap(), Some(-0.1));
        assert_eq!(fem_ok.val("--fixed"), Some("-y"));
        assert_eq!(fem_ok.val("--load"), Some("+y"));

        let de_ok = match parse_command_args(
            &SPEC_DIRECT_EDIT,
            &svec(&[
                "part.hcad",
                "move_face",
                "--face",
                "1",
                "--offset",
                "-2.5",
                "--plane-offset",
                "-0.1",
            ]),
        )
        .expect("valid negative offset on direct-edit")
        {
            ParseOutcome::Parsed(p) => p,
            ParseOutcome::Help => panic!("unexpected Help"),
        };
        assert_eq!(de_ok.f64("--offset").unwrap(), Some(-2.5));
        assert_eq!(de_ok.f64("--plane-offset").unwrap(), Some(-0.1));

        // 3. Non-finite floats rejected
        let nan_parsed =
            match parse_command_args(&SPEC_DFM, &svec(&["part.hcad", "--min-wall", "NaN"]))
                .expect("NaN parses as token")
            {
                ParseOutcome::Parsed(p) => p,
                ParseOutcome::Help => panic!("unexpected Help"),
            };
        assert!(nan_parsed.f64_positive("--min-wall").is_err());

        let inf_parsed =
            match parse_command_args(&SPEC_DFM, &svec(&["part.hcad", "--min-wall", "inf"]))
                .expect("inf parses as token")
            {
                ParseOutcome::Parsed(p) => p,
                ParseOutcome::Help => panic!("unexpected Help"),
            };
        assert!(inf_parsed.f64_positive("--min-wall").is_err());

        // 4. Repeatable --param works on optimize
        let opt_ok = match parse_command_args(
            &SPEC_OPTIMIZE,
            &svec(&["part.hcad", "tune", "--param", "A=1.5", "--param=B=-2.5"]),
        )
        .expect("repeatable --param")
        {
            ParseOutcome::Parsed(p) => p,
            ParseOutcome::Help => panic!("unexpected Help"),
        };
        assert_eq!(opt_ok.vals("--param"), &["A=1.5", "B=-2.5"]);

        // 5. Subcommand --help / -h returns Help cleanly (even without positionals)
        assert!(matches!(
            parse_command_args(&SPEC_DFM, &svec(&["--help"])),
            Ok(ParseOutcome::Help)
        ));
        assert!(matches!(
            parse_command_args(&SPEC_DFM, &svec(&["-h"])),
            Ok(ParseOutcome::Help)
        ));
        // But --bogus-flag --help still fails!
        assert!(parse_command_args(&SPEC_DFM, &svec(&["--bogus-flag", "--help"])).is_err());
    }

    #[test]
    fn cli_fem_and_modal_verdict_contract_rejects_unverified_and_accepts_pass() {
        // 1. Unverified coarse Hex8 FEM (`overall_verdict=NOT_VERIFIED`, `safety_release_allowed=false`):
        //    MUST rewrite `ok` to `false`, emit `transport_ok=true`, `verified=false`, and return FAILURE!
        let (unv_fem, code_unv_fem) = finalize_cli_fem_modal_result(ToolResult::ok(json!({
            "ok": true,
            "status": "Valid",
            "overall_verdict": "NOT_VERIFIED",
            "safety_release_allowed": false,
            "physical_validity": { "verdict": "NOT_VERIFIED_COARSE_OR_UNCONVERGED_MESH" }
        })));
        assert_eq!(code_unv_fem, ExitCode::FAILURE);
        assert_eq!(unv_fem.payload["ok"], false);
        assert_eq!(unv_fem.payload["transport_ok"], true);
        assert_eq!(unv_fem.payload["verified"], false);
        assert_eq!(unv_fem.payload["overall_verdict"], "NOT_VERIFIED");

        // 2. Unverified single-mesh Modal + Campbell (`overall_verdict=NOT_VERIFIED`, `release_bindable=false`):
        let (unv_modal, code_unv_modal) = finalize_cli_fem_modal_result(ToolResult::ok(json!({
            "ok": true,
            "status": "Valid",
            "overall_verdict": "NOT_VERIFIED",
            "release_bindable": false,
            "operational_release_allowed": false,
            "convergence": { "status": "SINGLE_MESH_UNVERIFIED", "converged": false }
        })));
        assert_eq!(code_unv_modal, ExitCode::FAILURE);
        assert_eq!(unv_modal.payload["ok"], false);
        assert_eq!(unv_modal.payload["transport_ok"], true);
        assert_eq!(unv_modal.payload["verified"], false);

        // 3. Verified PASS static Tet10 FEM:
        let (pass_fem, code_pass_fem) = finalize_cli_fem_modal_result(ToolResult::ok(json!({
            "ok": true,
            "status": "Valid",
            "overall_verdict": "PASS",
            "safety_release_allowed": true,
            "physical_validity": { "verdict": "VALID_SMALL_STRAIN_WITHIN_YIELD" }
        })));
        assert_eq!(code_pass_fem, ExitCode::SUCCESS);
        assert_eq!(pass_fem.payload["ok"], true);
        assert_eq!(pass_fem.payload["transport_ok"], true);
        assert_eq!(pass_fem.payload["verified"], true);

        // 4. Standalone unvalidated reduced-1D Campbell-only -> NOT_VERIFIED, ok=false, FAILURE!
        let (unv_cb, code_unv_cb) = finalize_cli_fem_modal_result(ToolResult::ok(json!({
            "ok": false,
            "mode": "campbell_rotordynamics",
            "passed": false,
            "overall_verdict": "NOT_VERIFIED",
            "within_reduced_1d_operating_envelope": true,
            "operational_release_allowed": false,
            "physical_validity": { "verdict": "VALID_WITHIN_PHYSICAL_ENVELOPE" },
            "campbell_diagram": {
                "status": "NotVerified",
                "passed": false,
                "overall_verdict": "NOT_VERIFIED",
                "within_reduced_1d_operating_envelope": true,
                "operational_release_allowed": false,
                "physical_validity": { "verdict": "VALID_WITHIN_PHYSICAL_ENVELOPE" }
            }
        })));
        assert_eq!(code_unv_cb, ExitCode::FAILURE);
        assert_eq!(unv_cb.payload["ok"], false);
        assert_eq!(unv_cb.payload["transport_ok"], true);
        assert_eq!(unv_cb.payload["verified"], false);
        assert_eq!(unv_cb.payload["within_reduced_1d_operating_envelope"], true);

        // 4b. Combined converged 3D Modal + 1D Campbell (`combined_verdict=PASS`, `operational_release_allowed=true`):
        let (pass_comb, code_pass_comb) = finalize_cli_fem_modal_result(ToolResult::ok(json!({
            "ok": true,
            "status": "Valid",
            "overall_verdict": "PASS",
            "release_bindable": true,
            "operational_release_allowed": true,
            "combined_verdict": {
                "overall_verdict": "PASS",
                "overall_passed": true,
                "operational_release_allowed": true
            },
            "campbell_diagram": {
                "status": "NotVerified",
                "passed": false,
                "overall_verdict": "NOT_VERIFIED",
                "within_reduced_1d_operating_envelope": true,
                "operational_release_allowed": false,
                "physical_validity": { "verdict": "VALID_WITHIN_PHYSICAL_ENVELOPE" }
            }
        })));
        assert_eq!(code_pass_comb, ExitCode::SUCCESS);
        assert_eq!(pass_comb.payload["ok"], true);
        assert_eq!(pass_comb.payload["transport_ok"], true);
        assert_eq!(pass_comb.payload["verified"], true);

        // 5. Transport error -> `ok=false`, `transport_ok=false`, `verified=false`, FAILURE
        let (err_res, code_err) =
            finalize_cli_fem_modal_result(ToolResult::err("missing solid", json!({})));
        assert_eq!(code_err, ExitCode::FAILURE);
        assert_eq!(err_res.payload["ok"], false);
        assert_eq!(err_res.payload["transport_ok"], false);
        assert_eq!(err_res.payload["verified"], false);
    }

    #[test]
    fn cli_output_mode_resolution_and_global_flags_contract() {
        // 1. Pure TTY vs piped default (no flag, no env)
        assert_eq!(
            resolve_cli_output_mode(false, false, None, true).unwrap(),
            CliOutputMode::Human
        );
        assert_eq!(
            resolve_cli_output_mode(false, false, None, false).unwrap(),
            CliOutputMode::Json
        );
        assert_eq!(
            resolve_cli_output_mode(false, false, Some("   "), true).unwrap(),
            CliOutputMode::Human
        );

        // 2. Explicit CLI flags override TTY and env
        assert_eq!(
            resolve_cli_output_mode(true, false, Some("human"), true).unwrap(),
            CliOutputMode::Json
        );
        assert_eq!(
            resolve_cli_output_mode(false, true, Some("json"), false).unwrap(),
            CliOutputMode::Human
        );

        // 3. Env HAINBUCH_CLI_FORMAT overrides TTY when no CLI flag
        for val in ["human", "HUMAN", "summary", "short"] {
            assert_eq!(
                resolve_cli_output_mode(false, false, Some(val), false).unwrap(),
                CliOutputMode::Human
            );
        }
        assert_eq!(
            resolve_cli_output_mode(false, false, Some("json"), true).unwrap(),
            CliOutputMode::Json
        );
        assert!(resolve_cli_output_mode(false, false, Some("xml"), false).is_err());

        // 4. Conflicting --json + --human fails closed
        assert!(resolve_cli_output_mode(true, true, None, false).is_err());

        // 5. Global extraction accepts --human/--summary/--short/--json before OR after subcommand
        for args in [
            svec(&["--human", "verify", "flansch.hcad"]),
            svec(&["verify", "flansch.hcad", "--human"]),
            svec(&["--summary", "verify", "flansch.hcad"]),
            svec(&["verify", "flansch.hcad", "--short"]),
        ] {
            let (filtered, opts) =
                extract_global_options_with_env(&args, None, None, false).unwrap();
            assert_eq!(filtered, svec(&["verify", "flansch.hcad"]));
            assert_eq!(opts.output_mode, CliOutputMode::Human);
            assert!(opts.explicit_output_override);
        }

        let (filtered_json, opts_json) = extract_global_options_with_env(
            &svec(&["verify", "flansch.hcad", "--json"]),
            None,
            None,
            true,
        )
        .unwrap();
        assert_eq!(filtered_json, svec(&["verify", "flansch.hcad"]));
        assert_eq!(opts_json.output_mode, CliOutputMode::Json);
        assert!(opts_json.explicit_output_override);

        // 6. Conflicting --json + --human / --summary / --short rejected as UsageConflict
        for bad in [
            svec(&["verify", "flansch.hcad", "--json", "--human"]),
            svec(&["--human", "verify", "flansch.hcad", "--json"]),
            svec(&["verify", "flansch.hcad", "--json", "--summary"]),
            svec(&["verify", "flansch.hcad", "--json", "--short"]),
            svec(&["verify", "flansch.hcad", "--human=true"]),
        ] {
            let err = extract_global_options_with_env(&bad, None, None, false)
                .expect_err("conflict must fail closed");
            assert!(
                matches!(err, GlobalFlagError::UsageConflict(_)),
                "expected UsageConflict for {bad:?}, got {err:?}"
            );
        }
    }
}
