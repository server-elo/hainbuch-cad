#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]
//! `hainbuch-mcp`: Official Model Context Protocol (MCP 2024-11-05) stdio server for Hainbuch CAD.
//!
//! Usage:
//!   hainbuch-mcp                             # starts with empty part
//!   hainbuch-mcp --sample                    # starts with Hainbuch clamping flange template
//!   hainbuch-mcp --open part.hcad            # preloads an existing .hcad or .hcproj file
//!   hainbuch-mcp --connect [PATH]            # attaches live to running Hainbuch CAD.app (real-time 3D sync)
//!   hainbuch-mcp --workspace-root <DIR>      # sandboxes all file tools inside <DIR> (or HAINBUCH_WORKSPACE_ROOT)
//!
//! Protocol notes:
//! - Strictly reads newline-delimited JSON-RPC 2.0 messages from `stdin` and writes responses to `stdout`.
//! - All diagnostics/startup messages go exclusively to `stderr` so MCP clients never see corrupted framing.

use hainbuch_agent::{AgentSession, McpServer};
use hainbuch_core::live_sync;
use serde_json::{json, Value};
use std::io::{self, BufRead, Read, Write};
use std::path::PathBuf;

/// Maximum JSON-RPC request frame size accepted on stdin (64 MiB) to prevent OOM on unbounded lines.
const MAX_RPC_LINE_BYTES: usize = 64 * 1024 * 1024;

#[derive(Debug, Clone, PartialEq, Eq)]
struct McpCliConfig {
    use_sample: bool,
    open_path: Option<String>,
    enable_live_sync: bool,
    custom_live_sync_path: Option<PathBuf>,
    workspace_root: Option<PathBuf>,
    show_version: bool,
    show_help: bool,
}

impl Default for McpCliConfig {
    fn default() -> Self {
        Self {
            use_sample: false,
            open_path: None,
            enable_live_sync: true,
            custom_live_sync_path: None,
            workspace_root: None,
            show_version: false,
            show_help: false,
        }
    }
}

fn require_flag_value<'a>(
    args: &'a [String],
    i: &mut usize,
    flag: &str,
) -> Result<&'a str, String> {
    match args.get(*i + 1) {
        Some(v) if !v.trim().is_empty() && !v.starts_with('-') => {
            *i += 1;
            Ok(v.trim())
        }
        Some(v) if v.starts_with('-') => Err(format!(
            "Missing value for '{flag}' (found flag '{v}' instead)"
        )),
        _ => Err(format!("Missing value for '{flag}'")),
    }
}

fn parse_mcp_cli_args(args: &[String]) -> Result<McpCliConfig, String> {
    let mut cfg = McpCliConfig::default();
    let mut i = 0;
    while i < args.len() {
        let arg = args[i].as_str();
        if arg == "--sample" {
            cfg.use_sample = true;
        } else if arg == "--open" {
            let val = require_flag_value(args, &mut i, "--open")?;
            cfg.open_path = Some(val.to_string());
        } else if let Some(val) = arg.strip_prefix("--open=") {
            if val.is_empty() {
                return Err("Missing value for '--open='".to_string());
            }
            cfg.open_path = Some(val.to_string());
        } else if arg == "--workspace-root" {
            let val = require_flag_value(args, &mut i, "--workspace-root")?;
            cfg.workspace_root = Some(PathBuf::from(val));
        } else if let Some(val) = arg.strip_prefix("--workspace-root=") {
            let trimmed = val.trim();
            if trimmed.is_empty() {
                return Err("Missing value for '--workspace-root='".to_string());
            }
            cfg.workspace_root = Some(PathBuf::from(trimmed));
        } else if arg == "--no-live-sync" {
            cfg.enable_live_sync = false;
        } else if arg == "--connect" {
            cfg.enable_live_sync = true;
            if let Some(next) = args.get(i + 1) {
                if !next.is_empty() && !next.starts_with('-') {
                    cfg.custom_live_sync_path = Some(PathBuf::from(next));
                    i += 1;
                }
            }
        } else if let Some(val) = arg.strip_prefix("--connect=") {
            if val.is_empty() {
                return Err("Missing value for '--connect='".to_string());
            }
            cfg.custom_live_sync_path = Some(PathBuf::from(val));
            cfg.enable_live_sync = true;
        } else if arg == "--live-sync" {
            let val = require_flag_value(args, &mut i, "--live-sync")?;
            cfg.custom_live_sync_path = Some(PathBuf::from(val));
            cfg.enable_live_sync = true;
        } else if let Some(val) = arg.strip_prefix("--live-sync=") {
            if val.is_empty() {
                return Err("Missing value for '--live-sync='".to_string());
            }
            cfg.custom_live_sync_path = Some(PathBuf::from(val));
            cfg.enable_live_sync = true;
        } else if arg == "--version" || arg == "-V" {
            cfg.show_version = true;
        } else if arg == "--help" || arg == "-h" {
            cfg.show_help = true;
        } else {
            return Err(format!(
                "Unknown CLI argument '{arg}'. Run `hainbuch-mcp --help` for valid options."
            ));
        }
        i += 1;
    }
    Ok(cfg)
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let cfg = match parse_mcp_cli_args(&args) {
        Ok(c) => c,
        Err(err) => {
            eprintln!("[hainbuch-mcp] Error: {err}");
            std::process::exit(2);
        }
    };

    if cfg.show_version {
        println!("hainbuch-mcp {}", env!("CARGO_PKG_VERSION"));
        return;
    }
    if cfg.show_help {
        eprintln!(
            "hainbuch-mcp {} — Model Context Protocol (MCP 2024-11-05 / 2025-03-26 / 2025-06-18) CAD server over stdio\n\n\
             OPTIONS:\n  \
               --sample                 Start with Hainbuch sample flange\n  \
               --open <FILE>            Preload .hcad or .hcproj file\n  \
               --workspace-root <DIR>   Restrict file tools to <DIR> (env: HAINBUCH_WORKSPACE_ROOT)\n  \
               --connect [PATH]         Attach live to running Hainbuch CAD desktop viewport (default live-sync channel or custom PATH)\n  \
               --live-sync <PATH>       Use a custom live GUI sync bridge path\n  \
               --no-live-sync           Disable live sync with Hainbuch CAD desktop GUI\n  \
               --version                Print version\n",
            env!("CARGO_PKG_VERSION")
        );
        return;
    }

    let use_sample = cfg.use_sample;
    let open_path = cfg.open_path;
    let enable_live_sync = cfg.enable_live_sync;
    let custom_live_sync_path = cfg.custom_live_sync_path;
    let workspace_root = cfg.workspace_root.or_else(|| {
        std::env::var_os("HAINBUCH_WORKSPACE_ROOT")
            .filter(|v| !v.is_empty())
            .map(PathBuf::from)
    });

    let mut session = if use_sample {
        AgentSession::new_sample_flange()
    } else {
        AgentSession::default()
    };
    let mut preloaded_explicit = use_sample;

    if let Some(ref root) = workspace_root {
        eprintln!(
            "[hainbuch-mcp] Workspace sandbox enabled: {}",
            root.display()
        );
        session.set_workspace_root(Some(root.clone()));
    }

    if let Some(ref p) = open_path {
        let res = session.call_tool("cad_open", &json!({ "path": p }));
        if res.is_error {
            eprintln!(
                "[hainbuch-mcp] Warning: failed to preload '{p}': {}",
                res.payload
            );
        } else {
            preloaded_explicit = true;
        }
    }

    let mut server = McpServer::new(session);
    if enable_live_sync {
        let sync_path = custom_live_sync_path.unwrap_or_else(live_sync::live_sync_path);
        eprintln!(
            "[hainbuch-mcp] Live GUI sync enabled: {}",
            sync_path.display()
        );
        server = server.with_live_sync(sync_path, !preloaded_explicit);
    }

    eprintln!(
        "[hainbuch-mcp] Ready (MCP {}, version {}, part='{}')",
        hainbuch_agent::MCP_PROTOCOL_VERSION,
        env!("CARGO_PKG_VERSION"),
        server.session.doc.name
    );

    let stdin = io::stdin();
    let mut reader = stdin.lock();
    let mut stdout = io::stdout().lock();
    let mut line_buf: Vec<u8> = Vec::with_capacity(4096);

    loop {
        line_buf.clear();
        let n = {
            let mut limited = reader.by_ref().take((MAX_RPC_LINE_BYTES + 1) as u64);
            match limited.read_until(b'\n', &mut line_buf) {
                Ok(0) => break,
                Ok(n) => n,
                Err(_) => break,
            }
        };
        if n > MAX_RPC_LINE_BYTES && !line_buf.ends_with(b"\n") {
            // Drain remainder of oversized line up to '\n' or EOF so subsequent frames stay aligned
            loop {
                match reader.fill_buf() {
                    Ok([]) | Err(_) => break,
                    Ok(avail) => {
                        if let Some(pos) = avail.iter().position(|&b| b == b'\n') {
                            let consume_len = pos + 1;
                            reader.consume(consume_len);
                            break;
                        } else {
                            let consume_len = avail.len();
                            reader.consume(consume_len);
                        }
                    }
                }
            }
            let resp = json!({
                "jsonrpc": "2.0",
                "id": Value::Null,
                "error": {
                    "code": -32700,
                    "message": format!("Parse error: JSON-RPC line exceeds maximum size of {} bytes", MAX_RPC_LINE_BYTES)
                }
            });
            if let Ok(text) = serde_json::to_string(&resp) {
                if writeln!(stdout, "{text}").is_err() || stdout.flush().is_err() {
                    break;
                }
            }
            continue;
        }
        let line = match std::str::from_utf8(&line_buf) {
            Ok(s) => s,
            Err(e) => {
                let resp = json!({
                    "jsonrpc": "2.0",
                    "id": Value::Null,
                    "error": {
                        "code": -32700,
                        "message": format!("Parse error: invalid UTF-8: {e}")
                    }
                });
                if let Ok(text) = serde_json::to_string(&resp) {
                    if writeln!(stdout, "{text}").is_err() || stdout.flush().is_err() {
                        break;
                    }
                }
                continue;
            }
        };
        let trimmed = line.trim();
        if trimmed.is_empty() {
            continue;
        }
        let response_opt = match serde_json::from_str::<Value>(trimmed) {
            Ok(msg) => server.handle_message(&msg),
            Err(e) => Some(json!({
                "jsonrpc": "2.0",
                "id": Value::Null,
                "error": {
                    "code": -32700,
                    "message": format!("Parse error: {e}")
                }
            })),
        };
        if let Some(resp) = response_opt {
            if let Ok(text) = serde_json::to_string(&resp) {
                if writeln!(stdout, "{text}").is_err() || stdout.flush().is_err() {
                    break;
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn to_args(slice: &[&str]) -> Vec<String> {
        slice.iter().map(|s| (*s).to_string()).collect()
    }

    #[test]
    fn parse_mcp_cli_args_accepts_valid_options() {
        let cfg = parse_mcp_cli_args(&to_args(&[
            "--sample",
            "--workspace-root",
            "/tmp/cad-sandbox",
            "--open",
            "part.hcad",
            "--no-live-sync",
        ]))
        .expect("valid CLI flags should parse");
        assert!(cfg.use_sample);
        assert_eq!(cfg.workspace_root, Some(PathBuf::from("/tmp/cad-sandbox")));
        assert_eq!(cfg.open_path.as_deref(), Some("part.hcad"));
        assert!(!cfg.enable_live_sync);
        assert!(!cfg.show_help);
        assert!(!cfg.show_version);

        let eq_cfg = parse_mcp_cli_args(&to_args(&[
            "--workspace-root=/tmp/ws",
            "--open=flange.hcproj",
            "--live-sync=/tmp/sync.json",
        ]))
        .expect("equals-form CLI flags should parse");
        assert_eq!(eq_cfg.workspace_root, Some(PathBuf::from("/tmp/ws")));
        assert_eq!(eq_cfg.open_path.as_deref(), Some("flange.hcproj"));
        assert_eq!(
            eq_cfg.custom_live_sync_path,
            Some(PathBuf::from("/tmp/sync.json"))
        );
        assert!(eq_cfg.enable_live_sync);
    }

    #[test]
    fn parse_mcp_cli_args_rejects_unknown_flags_and_typos() {
        let err = parse_mcp_cli_args(&to_args(&["--workspace_root", "/tmp/cad"]))
            .expect_err("underscore typo --workspace_root must be rejected");
        assert!(
            err.contains("--workspace_root"),
            "error should mention offending flag, got: {err}"
        );

        let err2 = parse_mcp_cli_args(&to_args(&["--unknown-flag"]))
            .expect_err("unknown flag must be rejected");
        assert!(err2.contains("--unknown-flag"));

        let err3 = parse_mcp_cli_args(&to_args(&["unexpected_positional"]))
            .expect_err("unexpected positional argument must be rejected");
        assert!(err3.contains("unexpected_positional"));
    }

    #[test]
    fn parse_mcp_cli_args_rejects_missing_flag_values() {
        let err_ws = parse_mcp_cli_args(&to_args(&["--workspace-root"]))
            .expect_err("missing --workspace-root value must be rejected");
        assert!(err_ws.contains("--workspace-root"));

        let err_ws_next_flag = parse_mcp_cli_args(&to_args(&["--workspace-root", "--sample"]))
            .expect_err("--workspace-root followed by another flag must be rejected");
        assert!(err_ws_next_flag.contains("--workspace-root"));

        let err_ws_eq = parse_mcp_cli_args(&to_args(&["--workspace-root="]))
            .expect_err("empty --workspace-root= value must be rejected");
        assert!(err_ws_eq.contains("--workspace-root"));

        let err_open = parse_mcp_cli_args(&to_args(&["--open"]))
            .expect_err("missing --open value must be rejected");
        assert!(err_open.contains("--open"));

        let err_open_next_flag = parse_mcp_cli_args(&to_args(&["--open", "--no-live-sync"]))
            .expect_err("--open followed by another flag must be rejected");
        assert!(err_open_next_flag.contains("--open"));

        let err_live = parse_mcp_cli_args(&to_args(&["--live-sync"]))
            .expect_err("missing --live-sync value must be rejected");
        assert!(err_live.contains("--live-sync"));
    }

    #[test]
    fn parse_mcp_cli_args_supports_live_connect_flag() {
        let bare = parse_mcp_cli_args(&to_args(&["--connect"]))
            .expect("--connect without path should attach to default live-sync channel");
        assert!(bare.enable_live_sync);
        assert_eq!(bare.custom_live_sync_path, None);

        let with_path = parse_mcp_cli_args(&to_args(&["--connect", "/tmp/live_gui.json"]))
            .expect("--connect <PATH> should parse custom live-sync path");
        assert!(with_path.enable_live_sync);
        assert_eq!(
            with_path.custom_live_sync_path,
            Some(PathBuf::from("/tmp/live_gui.json"))
        );

        let with_eq = parse_mcp_cli_args(&to_args(&["--connect=/tmp/eq_gui.json", "--sample"]))
            .expect("--connect=<PATH> should parse cleanly");
        assert!(with_eq.enable_live_sync);
        assert!(with_eq.use_sample);
        assert_eq!(
            with_eq.custom_live_sync_path,
            Some(PathBuf::from("/tmp/eq_gui.json"))
        );
    }
}
