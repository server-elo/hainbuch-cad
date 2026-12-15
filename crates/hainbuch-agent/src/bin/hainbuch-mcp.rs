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
use serde_json::{json, Value};
use std::io::{self, BufRead, Write};

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut session = AgentSession::default();

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--sample" => {
                session = AgentSession::new_sample_flange();
            }
            "--open" => {
                if let Some(p) = args.get(i + 1) {
                    let res = session.call_tool("cad_open", &json!({ "path": p }));
                    if res.is_error {
                        eprintln!("[hainbuch-mcp] Warning: failed to preload '{p}': {}", res.payload);
                    }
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
                       --sample           Start with Hainbuch sample flange\n  \
                       --open <FILE>      Preload .hcad or .hcproj file\n  \
                       --version          Print version\n",
                    env!("CARGO_PKG_VERSION")
                );
                return;
            }
            _ => {}
        }
        i += 1;
    }

    eprintln!(
        "[hainbuch-mcp] Ready (MCP {}, version {}, part='{}')",
        hainbuch_agent::MCP_PROTOCOL_VERSION,
        env!("CARGO_PKG_VERSION"),
        session.doc.name
    );

    let mut server = McpServer::new(session);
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
