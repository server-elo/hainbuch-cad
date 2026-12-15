//! `hainbuch-mcp`: Official Model Context Protocol (MCP 2024-11-05) stdio server for Hainbuch CAD.
//!
//! Usage:
//!   hainbuch-mcp                  # starts with empty part
//!   hainbuch-mcp --sample         # starts with Hainbuch clamping flange template
//!   hainbuch-mcp --open part.hcad # preloads an existing .hcad or .hcproj file
//!
//! Protocol notes:
//! - Strictly reads newline-delimited JSON-RPC 2.0 messages from `stdin` and writes responses to `stdout`.
//! - All diagnostics/startup messages go exclusively to `stderr` so MCP clients never see corrupted framing.

use hainbuch_agent::{AgentSession, McpServer};
use hainbuch_core::live_sync;
use serde_json::{json, Value};
use std::io::{self, BufRead, Write};
use std::path::PathBuf;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut session = AgentSession::default();
    let mut preloaded_explicit = false;
    let mut enable_live_sync = true;
    let mut custom_live_sync_path: Option<PathBuf> = None;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--sample" => {
                session = AgentSession::new_sample_flange();
                preloaded_explicit = true;
            }
            "--open" => {
                if let Some(p) = args.get(i + 1) {
                    let res = session.call_tool("cad_open", &json!({ "path": p }));
                    if res.is_error {
                        eprintln!("[hainbuch-mcp] Warning: failed to preload '{p}': {}", res.payload);
                    } else {
                        preloaded_explicit = true;
                    }
                    i += 1;
                }
            }
            "--no-live-sync" => {
                enable_live_sync = false;
            }
            "--live-sync" => {
                if let Some(p) = args.get(i + 1) {
                    custom_live_sync_path = Some(PathBuf::from(p));
                    enable_live_sync = true;
                    i += 1;
                }
            }
            "--version" | "-V" => {
                println!("hainbuch-mcp {}", env!("CARGO_PKG_VERSION"));
                return;
            }
            "--help" | "-h" => {
                eprintln!(
                    "hainbuch-mcp {} — Model Context Protocol (MCP 2024-11-05) CAD server over stdio\n\n\
                     OPTIONS:\n  \
                       --sample              Start with Hainbuch sample flange\n  \
                       --open <FILE>         Preload .hcad or .hcproj file\n  \
                       --live-sync <PATH>    Use a custom live GUI sync bridge path\n  \
                       --no-live-sync        Disable live sync with Hainbuch CAD desktop GUI\n  \
                       --version             Print version\n",
                    env!("CARGO_PKG_VERSION")
                );
                return;
            }
            _ => {}
        }
        i += 1;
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
    let mut stdout = io::stdout().lock();

    for line_res in stdin.lock().lines() {
        let Ok(line) = line_res else {
            break;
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
