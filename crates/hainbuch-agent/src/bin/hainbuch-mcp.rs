//! `hainbuch-mcp`: Official Model Context Protocol (MCP 2024-11-05) stdio server for Hainbuch CAD.
//!
//! Usage:
//!   hainbuch-mcp                             # starts with empty part
//!   hainbuch-mcp --sample                    # starts with Hainbuch clamping flange template
//!   hainbuch-mcp --open part.hcad            # preloads an existing .hcad or .hcproj file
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

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut use_sample = false;
    let mut open_path: Option<String> = None;
    let mut enable_live_sync = true;
    let mut custom_live_sync_path: Option<PathBuf> = None;
    let mut workspace_root: Option<PathBuf> = std::env::var_os("HAINBUCH_WORKSPACE_ROOT")
        .filter(|v| !v.is_empty())
        .map(PathBuf::from);

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--sample" => {
                use_sample = true;
            }
            "--open" => {
                if let Some(p) = args.get(i + 1) {
                    open_path = Some(p.clone());
                    i += 1;
                }
            }
            "--workspace-root" => {
                if let Some(p) = args.get(i + 1) {
                    workspace_root = Some(PathBuf::from(p));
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
                    "hainbuch-mcp {} — Model Context Protocol (MCP 2024-11-05 / 2025-03-26 / 2025-06-18) CAD server over stdio\n\n\
                     OPTIONS:\n  \
                       --sample                 Start with Hainbuch sample flange\n  \
                       --open <FILE>            Preload .hcad or .hcproj file\n  \
                       --workspace-root <DIR>   Restrict file tools to <DIR> (env: HAINBUCH_WORKSPACE_ROOT)\n  \
                       --live-sync <PATH>       Use a custom live GUI sync bridge path\n  \
                       --no-live-sync           Disable live sync with Hainbuch CAD desktop GUI\n  \
                       --version                Print version\n",
                    env!("CARGO_PKG_VERSION")
                );
                return;
            }
            _ => {}
        }
        i += 1;
    }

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
