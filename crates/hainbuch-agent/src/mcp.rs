//! Model Context Protocol (MCP `2024-11-05`) JSON-RPC 2.0 server over stdio.
//!
//! Designed for multimodal AI coding & engineering agents (Antigravity, Claude Code/Desktop,
//! Cursor, Codex, OpenCode): exposes 36 full-lifecycle typed CAD/Blech/Normteile/DFM/Verify/Metrology/Tolerance-Scan/OpenFOAM-CFD/Optimizer/Feature-Erkennung/FEM/Modal/CAM/Assembly/Motion/Drawing tools,
//! live resources, transactional dry-run/auto-rollback safety, and compressed inline `image/png`
//! rendered 3D viewport feedback with optional Face ID visual badges.

use crate::session::AgentSession;
use hainbuch_core::live_sync::{self, LiveSyncSource};
use hainbuch_core::RebuildCache;
use serde_json::{json, Value};
use std::path::PathBuf;

pub const MCP_PROTOCOL_VERSION: &str = "2024-11-05";
pub const MCP_SUPPORTED_PROTOCOL_VERSIONS: &[&str] = &["2024-11-05", "2025-03-26", "2025-06-18"];

fn negotiate_protocol_version(params: &Value) -> &'static str {
    if let Some(requested) = params.get("protocolVersion").and_then(|v| v.as_str()) {
        for &supported in MCP_SUPPORTED_PROTOCOL_VERSIONS {
            if requested == supported {
                return supported;
            }
        }
    }
    MCP_PROTOCOL_VERSION
}

const AGENT_GUIDE_TEXT: &str = r#"# Hainbuch CAD MCP Agent Quick Guide

## Coordinate System & 6 Standard Reference Planes (Right-Handed, mm)
- `front`  (Vorne)  : XY plane, normal = [0, 0, +1], U=+X, V=+Y
- `back`   (Hinten) : XY plane, normal = [0, 0, -1], U=-X, V=+Y
- `top`    (Oben)   : XZ plane, normal = [0, +1, 0], U=+X, V=-Z
- `bottom` (Unten)  : XZ plane, normal = [0, -1, 0], U=+X, V=+Z
- `right`  (Rechts) : YZ plane, normal = [+1, 0, 0], U=-Z, V=+Y
- `left`   (Links)  : YZ plane, normal = [-1, 0, 0], U=+Z, V=+Y

## Recommended Iterative CAD Workflow
1. Start with `cad_new_part` (empty or `sample_flange`) or `cad_open`.
2. Build geometry parametrically: `cad_add_sketch` / `cad_edit_sketch` -> `cad_add_feature(extrude_boss|extrude_cut|revolve_boss)`.
3. Before referencing faces/edges (for `SketchOnFace`, `parallel_to_face`, `shell`, `fillet`, `chamfer`, `cad_measure`),
   ALWAYS call `cad_inspect_topology` with geometric filters (`planar_only`, `normal_hint`, `circular_only`)
   or render with `cad_render_views(annotate_ids: true)` to see exact face IDs directly on the 3D PNG.
4. Use `dry_run: true` to test risky features (`fillet`, `shell`, `draft`, sketch edits) before committing.
   By default `auto_rollback_on_error: true` guarantees a failed feature never corrupts the solid.
   Use `cad_edit_sketch(auto_repair: true)` for Skizzen-Diagnose repair and `convert_face_id` for Convert Entities.
   Use `cad_add_feature(type: "library_item", item_id: "...")` for DIN/ISO norm features.
5. Verify dimensions, metrology, balancing, CFD & dynamics with `cad_measure` (inertia/ISO 1940-1 balancing, mesh quality, GD&T runout, ISO 2768, tolerance stack-up), `cad_verify_engineering`, `cad_tolerance_scan` (360° elastic Angst-Toleranzen scan, auto-defeaturing, multi-body CalculiX `.inp` export & live `ccx` solver), `cad_openfoam_cfd` (KSS coolant jet, gap leakage, windage & OpenFOAM case export/solve), `cad_optimize_part` (closed-loop ISO 1940-1 auto-balance, PMI GD&T tolerance loosening, KSS channels & parameter tuning), `cad_dfm_check`, `cad_featureworks`, `cad_run_fem`, `cad_modal_analysis`, and `cad_cam_generate`.
6. Manage variant families via `cad_design_table` (CSV export/import/activate), build & verify multi-part assemblies via `cad_assembly_run`, and sweep collisions with `cad_motion_study`.
7. Annotate engineering drawings via `cad_drawing_annotate`, export SVG/PDF/DXF via `cad_generate_drawing`,
   and save/export manufacturing files via `cad_save` (`.hcproj`) & `cad_export` (`.step`/`.iges`/`.stl`/`.brep`/`.obj`/`.gltf`).
"#;

pub struct McpServer {
    pub session: AgentSession,
    live_sync_path: Option<PathBuf>,
    last_live_seq: u64,
}

impl Default for McpServer {
    fn default() -> Self {
        Self::new(AgentSession::default())
    }
}

impl McpServer {
    pub fn new(session: AgentSession) -> Self {
        Self {
            session,
            live_sync_path: None,
            last_live_seq: 0,
        }
    }

    /// Enables bidirectional live synchronization with the native `Hainbuch CAD.app` desktop GUI.
    ///
    /// - When `pull_initial` is true and a live GUI document already exists at `path`, the MCP
    ///   session immediately adopts that document so the agent works on the part currently open
    ///   in the GUI.
    /// - When `pull_initial` is false (e.g., `--sample` or `--open` was explicitly requested),
    ///   the preloaded MCP document is pushed immediately to `path` so the GUI reflects it.
    pub fn with_live_sync(mut self, path: PathBuf, pull_initial: bool) -> Self {
        if pull_initial {
            if let Some(mut env) = live_sync::read_from(&path) {
                let doc_ok = self
                    .session
                    .canonicalize_part_paths_in_place(&mut env.doc, None);
                let asm_ok = match env.assembly.as_mut() {
                    Some(asm) => self.session.canonicalize_assembly_paths_in_place(asm, None),
                    None => Ok(()),
                };
                match (doc_ok, asm_ok) {
                    (Ok(()), Ok(())) => {
                        self.session.doc = env.doc;
                        self.session.history = hainbuch_core::UndoHistory::default();
                        self.session.clear_auxiliary_session_caches();
                        if let Some(asm) = env.assembly {
                            self.session.last_assembly = Some(asm);
                        }
                        self.session.cache = RebuildCache::default();
                        self.session.rebuild();
                        self.last_live_seq = env.seq;
                        eprintln!(
                            "[hainbuch-mcp] Synced initial part '{}' from live GUI bridge (seq={})",
                            self.session.doc.name, env.seq
                        );
                    }
                    (Err(e), _) | (_, Err(e)) => {
                        eprintln!(
                            "[hainbuch-mcp] Ignored initial live GUI sync due to workspace sandbox violation: {e}"
                        );
                    }
                }
            }
        } else {
            let publish_res = if let Some(ref asm) = self.session.last_assembly {
                live_sync::publish_assembly_to(
                    &path,
                    LiveSyncSource::Mcp,
                    "mcp_preload",
                    true,
                    &self.session.doc,
                    asm,
                    0,
                )
            } else {
                live_sync::publish_to(
                    &path,
                    LiveSyncSource::Mcp,
                    "mcp_preload",
                    true,
                    &self.session.doc,
                    0,
                )
            };
            if let Ok(seq) = publish_res {
                self.last_live_seq = seq;
            }
        }
        self.live_sync_path = Some(path);
        self
    }

    fn pull_live_sync_if_newer(&mut self) {
        let Some(ref path) = self.live_sync_path else {
            return;
        };
        let Some(mut env) = live_sync::read_from(path) else {
            return;
        };
        // Only pull edits originating from the desktop GUI so concurrent MCP processes do not fight each other
        let from_gui = env.source == LiveSyncSource::Gui;
        if from_gui && env.seq > self.last_live_seq {
            if let Err(e) = self
                .session
                .canonicalize_part_paths_in_place(&mut env.doc, None)
            {
                eprintln!(
                    "[hainbuch-mcp] Ignored live GUI part sync due to workspace sandbox violation: {e}"
                );
                self.last_live_seq = env.seq;
                return;
            }
            if let Some(ref mut asm) = env.assembly {
                if let Err(e) = self.session.canonicalize_assembly_paths_in_place(asm, None) {
                    eprintln!(
                        "[hainbuch-mcp] Ignored live GUI assembly sync due to workspace sandbox violation: {e}"
                    );
                    self.last_live_seq = env.seq;
                    return;
                }
            }
            self.session.doc = env.doc;
            self.session.history = hainbuch_core::UndoHistory::default();
            self.session.clear_auxiliary_session_caches();
            if let Some(asm) = env.assembly {
                self.session.last_assembly = Some(asm);
            }
            self.session.cache = RebuildCache::default();
            self.session.rebuild();
            self.last_live_seq = env.seq;
        }
    }

    fn publish_live_sync_after_tool(
        &mut self,
        tool_name: &str,
        arguments: &Value,
        payload: &Value,
        is_error: bool,
        had_assembly_before: bool,
    ) {
        let Some(ref path) = self.live_sync_path else {
            return;
        };
        if is_error {
            return;
        }
        if arguments
            .get("dry_run")
            .and_then(|v| v.as_bool())
            .unwrap_or(false)
        {
            return;
        }
        let open_path_lower = if tool_name == "cad_open" {
            arguments
                .get("path")
                .and_then(|v| v.as_str())
                .map(|p| p.to_ascii_lowercase())
        } else {
            None
        };
        let opened_with_assembly = tool_name == "cad_open" && self.session.last_assembly.is_some();
        let toolbox_assembly_add = tool_name == "cad_toolbox"
            && arguments
                .get("action")
                .and_then(|v| v.as_str())
                .is_some_and(|a| a.eq_ignore_ascii_case("add_to_assembly"));
        let motion_study_mutated = tool_name == "cad_motion_study" && {
            let explicit_mode = arguments
                .get("mode")
                .and_then(|v| v.as_str())
                .map(|s| s.to_ascii_lowercase());
            match explicit_mode.as_deref() {
                Some("active" | "inspect") => false,
                Some(_) => true,
                None => arguments.get("components").is_some() || !had_assembly_before,
            }
        };
        if tool_name == "cad_assembly_run"
            || opened_with_assembly
            || toolbox_assembly_add
            || motion_study_mutated
        {
            if let Some(ref asm) = self.session.last_assembly {
                let event_label = if opened_with_assembly {
                    if open_path_lower
                        .as_deref()
                        .is_some_and(|p| p.ends_with(".hcasm"))
                    {
                        "cad_open:hcasm".to_string()
                    } else if open_path_lower
                        .as_deref()
                        .is_some_and(|p| p.ends_with(".hcproj"))
                    {
                        "cad_open:hcproj".to_string()
                    } else {
                        "cad_open:assembly".to_string()
                    }
                } else if toolbox_assembly_add {
                    "cad_toolbox:add_to_assembly".to_string()
                } else if let Some(mode) = arguments.get("mode").and_then(|v| v.as_str()) {
                    format!("{tool_name}:{mode}")
                } else {
                    tool_name.to_string()
                };
                match live_sync::publish_assembly_to(
                    path,
                    LiveSyncSource::Mcp,
                    event_label,
                    true,
                    &self.session.doc,
                    asm,
                    self.last_live_seq,
                ) {
                    Ok(seq) => {
                        self.last_live_seq = seq;
                    }
                    Err(e) => {
                        eprintln!("[hainbuch-mcp] Live sync assembly publish warning: {e}");
                    }
                }
            }
            return;
        }
        let toolbox_create_part = tool_name == "cad_toolbox"
            && arguments
                .get("action")
                .and_then(|v| v.as_str())
                .map(|a| a.eq_ignore_ascii_case("create_part"))
                .unwrap_or(false);
        let optimize_part_committed = tool_name == "cad_optimize_part"
            && !arguments
                .get("action")
                .and_then(|v| v.as_str())
                .is_some_and(|a| a.eq_ignore_ascii_case("snapshot"))
            && payload
                .get("committed")
                .and_then(|v| v.as_bool())
                .unwrap_or(false);
        let mutates_doc = matches!(
            tool_name,
            "cad_new_part"
                | "cad_open"
                | "cad_add_ref_plane"
                | "cad_add_sketch"
                | "cad_edit_sketch"
                | "cad_add_feature"
                | "cad_edit_feature"
                | "cad_direct_edit"
                | "cad_sheet_metal"
                | "cad_convert_sheet_metal"
                | "cad_set_parameter"
                | "cad_undo_redo"
        ) || toolbox_create_part
            || optimize_part_committed
            || (tool_name == "cad_design_table"
                && matches!(
                    arguments.get("action").and_then(|v| v.as_str()),
                    Some("import_csv" | "activate")
                ));
        if !mutates_doc {
            return;
        }
        let fit_camera = matches!(tool_name, "cad_new_part" | "cad_open") || toolbox_create_part;
        let event_label = if let Some(kind) = arguments.get("type").and_then(|v| v.as_str()) {
            format!("{tool_name}:{kind}")
        } else if let Some(action) = arguments.get("action").and_then(|v| v.as_str()) {
            format!("{tool_name}:{action}")
        } else {
            tool_name.to_string()
        };
        match live_sync::publish_to(
            path,
            LiveSyncSource::Mcp,
            event_label,
            fit_camera,
            &self.session.doc,
            self.last_live_seq,
        ) {
            Ok(seq) => {
                self.last_live_seq = seq;
            }
            Err(e) => {
                eprintln!("[hainbuch-mcp] Live sync publish warning: {e}");
            }
        }
    }

    /// Processes a single JSON-RPC 2.0 request line.
    /// Returns `None` for valid notifications (requests without `"id"`).
    pub fn handle_message(&mut self, msg: &Value) -> Option<Value> {
        if !msg.is_object() {
            return Some(json!({
                "jsonrpc": "2.0",
                "id": Value::Null,
                "error": {
                    "code": -32600,
                    "message": "Invalid Request: expected JSON-RPC object"
                }
            }));
        }
        let id = msg.get("id").cloned();
        if msg.get("jsonrpc").and_then(|v| v.as_str()) != Some("2.0") {
            return Some(json!({
                "jsonrpc": "2.0",
                "id": id.unwrap_or(Value::Null),
                "error": {
                    "code": -32600,
                    "message": "Invalid Request: 'jsonrpc' must be \"2.0\""
                }
            }));
        }
        let Some(method) = msg
            .get("method")
            .and_then(|v| v.as_str())
            .filter(|s| !s.is_empty())
        else {
            return Some(json!({
                "jsonrpc": "2.0",
                "id": id.unwrap_or(Value::Null),
                "error": {
                    "code": -32600,
                    "message": "Invalid Request: missing or non-string 'method'"
                }
            }));
        };

        // JSON-RPC notifications have no `id` and expect no reply
        let id_val = id?;

        let params = match msg.get("params") {
            None | Some(Value::Null) => json!({}),
            Some(v) if v.is_object() => v.clone(),
            Some(_) => {
                return Some(json!({
                    "jsonrpc": "2.0",
                    "id": id_val,
                    "error": {
                        "code": -32602,
                        "message": "Invalid Params: 'params' must be a JSON object"
                    }
                }));
            }
        };

        match method {
            "initialize" => Some(json!({
                "jsonrpc": "2.0",
                "id": id_val,
                "result": {
                    "protocolVersion": negotiate_protocol_version(&params),
                    "capabilities": {
                        "tools": { "listChanged": false },
                        "resources": { "subscribe": false, "listChanged": false }
                    },
                    "serverInfo": {
                        "name": "hainbuch-cad-mcp",
                        "version": env!("CARGO_PKG_VERSION")
                    },
                    "instructions": AGENT_GUIDE_TEXT
                }
            })),
            "ping" => Some(json!({
                "jsonrpc": "2.0",
                "id": id_val,
                "result": {}
            })),
            "tools/list" => Some(json!({
                "jsonrpc": "2.0",
                "id": id_val,
                "result": {
                    "tools": tool_definitions()
                }
            })),
            "tools/call" => {
                let Some(tool_name) = params
                    .get("name")
                    .and_then(|v| v.as_str())
                    .filter(|s| !s.is_empty())
                else {
                    return Some(json!({
                        "jsonrpc": "2.0",
                        "id": id_val,
                        "error": {
                            "code": -32602,
                            "message": "Invalid Params: missing or non-string tool 'name'"
                        }
                    }));
                };
                if !AgentSession::is_known_tool(tool_name) {
                    return Some(json!({
                        "jsonrpc": "2.0",
                        "id": id_val,
                        "error": {
                            "code": -32602,
                            "message": format!("Invalid Params: unknown tool '{tool_name}'")
                        }
                    }));
                }
                let arguments = match params.get("arguments") {
                    None | Some(Value::Null) => json!({}),
                    Some(v) if v.is_object() => v.clone(),
                    Some(_) => {
                        return Some(json!({
                            "jsonrpc": "2.0",
                            "id": id_val,
                            "error": {
                                "code": -32602,
                                "message": "Invalid Params: 'arguments' must be a JSON object"
                            }
                        }));
                    }
                };
                let skip_live_pull = matches!(tool_name, "cad_new_part" | "cad_open")
                    || (tool_name == "cad_toolbox"
                        && arguments
                            .get("action")
                            .and_then(|v| v.as_str())
                            .is_some_and(|a| a.eq_ignore_ascii_case("create_part")))
                    || (matches!(tool_name, "cad_assembly_run" | "cad_motion_study")
                        && matches!(
                            arguments.get("mode").and_then(|v| v.as_str()),
                            Some("open" | "sample_chuck" | "sample" | "chuck" | "custom")
                        ))
                    || (tool_name == "cad_assembly_run"
                        && arguments.get("mode").is_none()
                        && (arguments.get("path").is_some()
                            || arguments.get("components").is_some()))
                    || (tool_name == "cad_motion_study"
                        && arguments.get("mode").is_none()
                        && arguments.get("components").is_some());
                if !skip_live_pull {
                    self.pull_live_sync_if_newer();
                }
                let had_assembly_before = self.session.last_assembly.is_some();
                let res = self.session.call_tool(tool_name, &arguments);
                self.publish_live_sync_after_tool(
                    tool_name,
                    &arguments,
                    &res.payload,
                    res.is_error,
                    had_assembly_before,
                );
                let mut content = vec![json!({
                    "type": "text",
                    "text": serde_json::to_string_pretty(&res.payload).unwrap_or_else(|_| "{}".into()),
                })];
                if let Some(b64) = res.image_png_base64 {
                    content.push(json!({
                        "type": "image",
                        "data": b64,
                        "mimeType": "image/png",
                    }));
                }
                Some(json!({
                    "jsonrpc": "2.0",
                    "id": id_val,
                    "result": {
                        "content": content,
                        "isError": res.is_error,
                    }
                }))
            }
            "resources/list" => Some(json!({
                "jsonrpc": "2.0",
                "id": id_val,
                "result": {
                    "resources": [
                        {
                            "uri": "hainbuch://guide",
                            "name": "Hainbuch CAD AI-Agent Modeling Guide",
                            "description": "Coordinate frames, 6 standard planes, topological query & safe modeling workflow",
                            "mimeType": "text/markdown"
                        },
                        {
                            "uri": "hainbuch://part/state",
                            "name": "Active CAD Part State",
                            "description": "Live JSON snapshot of features, mass properties, planes, parameters & diagnostics",
                            "mimeType": "application/json"
                        }
                    ]
                }
            })),
            "resources/read" => {
                let uri = params.get("uri").and_then(|v| v.as_str()).unwrap_or("");
                match uri {
                    "hainbuch://guide" => Some(json!({
                        "jsonrpc": "2.0",
                        "id": id_val,
                        "result": {
                            "contents": [{
                                "uri": uri,
                                "mimeType": "text/markdown",
                                "text": AGENT_GUIDE_TEXT
                            }]
                        }
                    })),
                    "hainbuch://part/state" => {
                        self.pull_live_sync_if_newer();
                        let st = self.session.call_tool("cad_get_state", &json!({}));
                        Some(json!({
                            "jsonrpc": "2.0",
                            "id": id_val,
                            "result": {
                                "contents": [{
                                    "uri": uri,
                                    "mimeType": "application/json",
                                    "text": serde_json::to_string_pretty(&st.payload).unwrap_or_else(|_| "{}".into())
                                }]
                            }
                        }))
                    }
                    _ => Some(json!({
                        "jsonrpc": "2.0",
                        "id": id_val,
                        "error": {
                            "code": -32602,
                            "message": format!("Unknown resource URI '{uri}'")
                        }
                    })),
                }
            }
            _ => Some(json!({
                "jsonrpc": "2.0",
                "id": id_val,
                "error": {
                    "code": -32601,
                    "message": format!("Method not found: '{method}'")
                }
            })),
        }
    }
}

fn add_feature_schema_properties() -> Value {
    let mut props = serde_json::Map::new();
    let core_props = json!({
        "type": {
            "type": "string",
            "enum": [
                "extrude_boss",
                "extrude_cut",
                "revolve_boss",
                "revolve_cut",
                "sweep_profile",
                "hole_wizard",
                "circular_hole_pattern",
                "fillet",
                "chamfer",
                "asymmetric_chamfer",
                "shell",
                "loft_conic",
                "multi_sketch_loft",
                "mirror_body",
                "mirror",
                "sweep_pipe",
                "sketch_3d",
                "draft",
                "linear_pattern",
                "circular_body_pattern",
                "rib",
                "ref_axis",
                "ref_point",
                "boolean_combine",
                "import_step",
                "thread",
                "knurl",
                "groove",
                "text_engrave",
                "thicken_surface",
                "fill_patch",
                "surface_knit",
                "knit_surface",
                "ruled_surface",
                "surface_trim",
                "surface_extend",
                "boundary_patch_g2",
                "g2_patch",
                "guide_loft",
                "curve_driven_pattern",
                "weldment_frame",
                "weldment",
                "pipe_routing",
                "pipe_route",
                "sheet_base_flange",
                "sheet_edge_flange",
                "sheet_unfold",
                "library_item"
            ],
            "description": "3D CAD feature kind to append to the active part"
        },
        "name": { "type": "string" },
        "sketch_id": { "type": "integer" },
        "sketch_ids": { "type": "array", "items": { "type": "integer" }, "minItems": 2, "description": "Ordered 2D sketch feature IDs (>= 2) for type='multi_sketch_loft'" },
        "face_id": { "type": "integer", "description": "Target 1-based B-Rep face ID for thread, knurl, groove, text_engrave, thicken_surface, surface_extend, or library_item" },
        "item_id": { "type": "string", "description": "DIN/ISO Design Library template ID for type='library_item' (din6885_keyway, din3771_oring_groove, din76_thread_undercut, iso4762_m8_cbore, iso4762_m10_cbore, bolt_circle_6x_m8, din82_knurl_rge08)" },
        "path": { "type": "string", "description": "Sandbox-validated CAD file path (.step/.stp/.iges/.brep/.stl) for type='import_step'" },
        "depth_mm": { "type": "number" },
        "angle_deg": { "type": "number" },
        "radius_mm": { "type": "number" },
        "radius_end_mm": { "type": "number", "description": "Optional end radius for variable-radius fillet (radius_mm -> radius_end_mm)" },
        "distance_mm": { "type": "number", "description": "Chamfer distance in mm for type='chamfer' or extension length in mm for type='surface_extend'" },
        "dist1_mm": { "type": "number", "description": "First chamfer distance in mm for type='asymmetric_chamfer' (alias: d1_mm)" },
        "dist2_mm": { "type": "number", "description": "Second chamfer distance in mm for type='asymmetric_chamfer' (alias: d2_mm)" },
        "d1_mm": { "type": "number", "description": "Alias for dist1_mm in type='asymmetric_chamfer'" },
        "d2_mm": { "type": "number", "description": "Alias for dist2_mm in type='asymmetric_chamfer'" },
        "thickness_mm": { "type": "number" },
        "face_thickness_overrides": { "type": "array", "items": { "type": "object", "properties": { "face_id": { "type": "integer" }, "thickness_mm": { "type": "number" } }, "required": ["face_id", "thickness_mm"] }, "description": "Optional per-face wall thickness overrides for Multi-Thickness Shell" },
        "diameter_mm": { "type": "number" },
        "x_mm": { "type": "number", "description": "Local X center coordinate in mm for hole_wizard or thread" },
        "y_mm": { "type": "number", "description": "Local Y center coordinate in mm for hole_wizard or thread" },
        "counterbore_dia_mm": { "type": "number", "description": "Optional counterbore diameter in mm for hole_wizard" },
        "counterbore_depth_mm": { "type": "number", "description": "Optional counterbore depth in mm for hole_wizard" },
        "bolt_circle_dia_mm": { "type": "number", "description": "Pitch circle diameter (Lochkreis) in mm for type='circular_hole_pattern'" },
        "hole_dia_mm": { "type": "number", "description": "Hole diameter in mm for type='circular_hole_pattern'" },
        "start_angle_deg": { "type": "number", "default": 0.0, "description": "Start angle in degrees for type='circular_hole_pattern'" },
        "bottom_dia_mm": { "type": "number", "description": "Bottom diameter in mm for type='loft_conic'" },
        "mid_dia_mm": { "type": "number", "description": "Middle diameter in mm for type='loft_conic'" },
        "top_dia_mm": { "type": "number", "description": "Top diameter in mm for type='loft_conic'" },
        "ruled": { "type": "boolean", "default": false, "description": "Use straight ruled transitions for type='loft_conic' or 'multi_sketch_loft'" },
        "edge_ids": { "type": "array", "items": { "type": "integer" } },
        "remove_face_ids": { "type": "array", "items": { "type": "integer" } },
        "spine_points": { "type": "array", "items": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 } },
        "spine_sketch_3d_id": { "type": "integer", "description": "Optional Sketch3D feature ID for smooth C2 B-Spline 3D sweep_pipe or sweep_profile" },
        "outer_dia_mm": { "type": "number", "description": "Outer pipe/wire diameter in mm for sweep_pipe" },
        "wall_mm": { "type": "number", "description": "Optional hollow wall thickness in mm for sweep_pipe" },
        "lines": {
            "type": "array",
            "description": "3D line segments { start: [x,y,z], end: [x,y,z], construction? } for type='sketch_3d'",
            "items": {
                "type": "object",
                "properties": {
                    "start": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 },
                    "end": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 },
                    "construction": { "type": "boolean", "default": false }
                }
            }
        },
        "splines": {
            "type": "array",
            "description": "3D splines { points: [[x,y,z], ...], closed?, construction? } for type='sketch_3d'",
            "items": {
                "type": "object",
                "properties": {
                    "points": { "type": "array", "items": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 } },
                    "closed": { "type": "boolean", "default": false },
                    "construction": { "type": "boolean", "default": false }
                }
            }
        },
        "helices": {
            "type": "array",
            "description": "3D helices { origin?, axis?, radius_mm, pitch_mm, turns, right_hand? } for type='sketch_3d'",
            "items": {
                "type": "object",
                "properties": {
                    "origin": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 },
                    "axis": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 },
                    "radius_mm": { "type": "number" },
                    "pitch_mm": { "type": "number" },
                    "turns": { "type": "number" },
                    "right_hand": { "type": "boolean", "default": true }
                }
            }
        },
        "cut": { "type": "boolean" },
        "plane": { "description": "Reference plane ('front'|'back'|'top'|'bottom'|'right'|'left') or { base, offset_mm?, angle_deg? }" },
        "mirror_plane": { "description": "Mirror symmetry plane ('front'|'back'|'top'|'bottom'|'right'|'left') for type='mirror_body'|'mirror' (alias: plane)" },
        "fuse": { "type": "boolean", "default": true, "description": "Fuse mirrored half with original body for type='mirror_body'|'mirror'" },
        "neutral_plane": { "type": "string", "enum": ["front", "back", "top", "bottom", "right", "left"], "description": "Neutral reference plane for type='draft'" },
        "count_x": { "type": "integer", "default": 2, "description": "First-direction (+X) instance count for type='linear_pattern'" },
        "spacing_x_mm": { "type": "number", "default": 30.0, "description": "First-direction (+X) spacing in mm for type='linear_pattern'" },
        "count_z": { "type": "integer", "default": 1, "description": "Second-direction (+Z) instance count for type='linear_pattern' (aliases: count_y, count_2)" },
        "spacing_z_mm": { "type": "number", "default": 30.0, "description": "Second-direction (+Z) spacing in mm for type='linear_pattern' (aliases: spacing_y_mm, spacing_2_mm)" },
        "count_y": { "type": "integer", "description": "Alias for second-direction count_z in type='linear_pattern'" },
        "spacing_y_mm": { "type": "number", "description": "Alias for second-direction spacing_z_mm in type='linear_pattern'" },
        "count_2": { "type": "integer", "description": "Alias for second-direction count_z in type='linear_pattern'" },
        "spacing_2_mm": { "type": "number", "description": "Alias for second-direction spacing_z_mm in type='linear_pattern'" },
        "axis_plane": { "type": "string", "enum": ["front", "back", "top", "bottom", "right", "left"], "description": "Plane whose normal defines the rotation axis for type='circular_body_pattern'" },
        "axis_ref": { "type": "integer", "description": "Optional RefAxis feature ID for type='circular_body_pattern'" },
        "total_angle_deg": { "type": "number", "default": 360.0, "description": "Total angular span in degrees for type='circular_body_pattern'" },
        "x1_mm": { "type": "number", "description": "Rib start X coordinate in mm for type='rib'" },
        "y1_mm": { "type": "number", "description": "Rib start Y coordinate in mm for type='rib'" },
        "x2_mm": { "type": "number", "description": "Rib end X coordinate in mm for type='rib'" },
        "y2_mm": { "type": "number", "description": "Rib end Y coordinate in mm for type='rib'" },
        "origin": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3, "description": "3D axis origin [x,y,z] in mm for type='ref_axis'" },
        "direction": { "description": "3D axis direction [dx,dy,dz] for type='ref_axis', or bend direction ('up'|'down') for type='sheet_edge_flange'" },
        "position": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3, "description": "3D point coordinates [x,y,z] in mm for type='ref_point'" },
        "op": { "type": "string", "enum": ["fuse", "cut", "common"], "default": "fuse", "description": "Boolean operation for type='boolean_combine' (alias: operation)" },
        "operation": { "type": "string", "enum": ["fuse", "cut", "common"], "description": "Alias for op in type='boolean_combine'" },
        "secondary_sketch_id": { "type": "integer", "description": "Secondary 2D sketch feature ID extruded and combined in type='boolean_combine'" },
        "symmetric": { "type": "boolean" },
        "reverse": { "type": "boolean" },
        "through_all": { "type": "boolean" },
        "dry_run": { "type": "boolean", "default": false },
        "auto_rollback_on_error": { "type": "boolean", "default": true }
    });
    let thread_knurl_props = json!({
        "designation": { "type": "string", "description": "ISO/DIN thread designation (e.g. 'M8', 'M10x1.25', 'G1/4')" },
        "nominal_dia_mm": { "type": "number" },
        "pitch_mm": { "type": "number" },
        "length_mm": { "type": "number", "description": "Length in mm for thread, knurl, or sheet_edge_flange" },
        "offset_mm": { "type": "number" },
        "width_mm": { "type": "number" },
        "pattern": { "type": "string", "enum": ["RAA", "RGE", "RBL", "RBR"], "description": "DIN 82 knurling pattern" },
        "is_internal": { "type": "boolean" },
        "left_hand": { "type": "boolean" },
        "modeled_3d": { "type": "boolean" },
        "add_chamfer_lead": { "type": "boolean" },
        "thread_designation": { "type": "string", "description": "Optional ISO thread designation for hole_wizard (e.g. 'M8')" },
        "countersink_dia_mm": { "type": "number", "description": "Optional conical countersink diameter for hole_wizard" },
        "countersink_angle_deg": { "type": "number", "default": 90.0 },
        "modeled_thread_3d": { "type": "boolean", "default": false },
        "text": { "type": "string", "description": "Engraving/embossing text string for type='text_engrave' (A-Z, 0-9, -, _, ., /, +, :, Ø)" },
        "height_mm": { "type": "number", "description": "Height in mm for text_engrave, loft_conic, or rib" },
        "spacing_mm": { "type": "number", "description": "Character spacing in mm for type='text_engrave'" },
        "emboss": { "type": "boolean", "default": false, "description": "true = raised 3D emboss, false = cut 3D engrave" },
        "plane_feature_id": { "type": "integer", "description": "Optional RefPlane feature ID for type='text_engrave'" },
        "both_sides": { "type": "boolean", "default": false, "description": "Symmetric thickening on both sides for type='thicken_surface'" },
        "boundary_3d": { "type": "array", "items": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 }, "description": "Closed 3D boundary loop points [[x,y,z], ...] for type='fill_patch' or 'boundary_patch_g2'" },
        "interior_guides_3d": { "type": "array", "items": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 }, "description": "Optional interior 3D guide points [[x,y,z], ...] for type='boundary_patch_g2'" },
        "support_face_id": { "type": "integer", "description": "Optional 1-based B-Rep support face ID for G1 tangent continuity in type='boundary_patch_g2'" },
        "plane_origin_mm": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3, "description": "Trimming plane origin [x,y,z] in mm for type='surface_trim'" },
        "plane_normal": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3, "description": "Trimming plane normal [nx,ny,nz] for type='surface_trim'" },
        "tolerance_mm": { "type": "number", "default": 0.001, "description": "Sewing tolerance in mm for type='surface_knit'" },
        "loop_a_3d": { "type": "array", "items": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 }, "description": "First closed 3D profile loop [[x,y,z], ...] for type='ruled_surface'" },
        "loop_b_3d": { "type": "array", "items": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 }, "description": "Second closed 3D profile loop [[x,y,z], ...] for type='ruled_surface'" },
        "start_loop_3d": { "type": "array", "items": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 }, "description": "Start closed 3D profile loop [[x,y,z], ...] for type='guide_loft'" },
        "end_loop_3d": { "type": "array", "items": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 }, "description": "End closed 3D profile loop [[x,y,z], ...] for type='guide_loft'" },
        "guide_curve_3d": { "type": "array", "items": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 }, "description": "3D guide rail points [[x,y,z], ...] for type='guide_loft'" },
        "num_sections": { "type": "integer", "default": 8, "description": "Number of interpolated loft sections (3..=24) for type='guide_loft'" },
        "twist_deg": { "type": "number", "default": 0.0, "description": "Axial twist angle in degrees for type='guide_loft'" },
        "curve_3d": { "type": "array", "items": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 }, "description": "3D path curve points [[x,y,z], ...] for type='curve_driven_pattern'" },
        "count": { "type": "integer", "description": "Instance count (e.g. for circular_hole_pattern, circular_body_pattern, or curve_driven_pattern)" },
        "align_tangent": { "type": "boolean", "default": true, "description": "Align pattern instances to 3D curve tangent for type='curve_driven_pattern'" },
        "profile": { "type": "string", "description": "DIN/EN steel profile code for type='weldment_frame' (IPE80, IPE100, IPE120, HEA100, SHS40x40x3, SHS60x60x4, RHS80x40x3, L50x50x5, RoundTube48x3)" },
        "members": {
            "type": "array",
            "description": "Structural frame members [{ start_mm: [x,y,z], end_mm: [x,y,z], roll_deg? }] for type='weldment_frame' (alias: segments)",
            "items": {
                "type": "object",
                "properties": {
                    "start_mm": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 },
                    "end_mm": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 },
                    "roll_deg": { "type": "number", "default": 0.0 }
                }
            }
        },
        "segments": {
            "type": "array",
            "description": "Alias for members in type='weldment_frame': accepts [{ start_mm|start: [x,y,z], end_mm|end: [x,y,z], roll_deg? }] or [[x1,y1,z1], [x2,y2,z2]]",
            "items": {}
        },
        "miter_corners": { "type": "boolean", "default": true, "description": "Trim intersecting members with bisector miter joints for type='weldment_frame'" },
        "schedule": { "type": "string", "description": "DIN 2605 / EN 10255 pipe schedule (DN15..DN100) for type='pipe_routing'" },
        "waypoints_mm": { "type": "array", "items": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 }, "description": "3D pipe route centerline waypoints [[x,y,z], ...] in mm for type='pipe_routing'" },
        "bend_radius_mm": { "type": "number", "description": "Custom bend radius in mm for type='pipe_routing', 'sheet_base_flange', or 'sheet_edge_flange'" },
        "base_width_mm": { "type": "number", "default": 100.0, "description": "Base sheet width in mm for type='sheet_base_flange'" },
        "base_depth_mm": { "type": "number", "default": 60.0, "description": "Base sheet depth in mm for type='sheet_base_flange'" },
        "k_factor": { "type": "number", "default": 0.44, "description": "Neutral-axis K-factor (0.05..0.95) for type='sheet_base_flange'" },
        "relief_width_mm": { "type": "number", "description": "Bend relief width in mm for type='sheet_base_flange' or 'sheet_edge_flange'" },
        "relief_depth_mm": { "type": "number", "description": "Bend relief depth in mm for type='sheet_base_flange' or 'sheet_edge_flange'" },
        "edge": { "type": "string", "enum": ["pos_x", "neg_x", "pos_z", "neg_z"], "description": "Target base edge for type='sheet_edge_flange'" },
        "unfolded": { "type": "boolean", "default": true, "description": "Unfold/refold toggle state for type='sheet_unfold'" }
    });
    if let Value::Object(m) = core_props {
        props.extend(m);
    }
    if let Value::Object(m) = thread_knurl_props {
        props.extend(m);
    }
    Value::Object(props)
}

/// Complete JSON Schema catalog for all 36 Hainbuch CAD MCP tools.
pub fn tool_definitions() -> Value {
    Value::Array(vec![
        json!({
            "name": "cad_new_part",
            "description": "Create a fresh CAD part document (empty or sample_flange template) with optional name and engineering material.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "name": { "type": "string", "description": "Part name (default: 'AgentPart')" },
                    "template": { "type": "string", "enum": ["empty", "sample_flange"], "default": "empty" },
                    "material": { "type": "string", "enum": ["42CrMo4", "6061", "304", "Ti6Al4V", "Brass", "POM", "CFRP", "Inconel718", "AZ91D", "CCMR", "Rubber"] }
                }
            }
        }),
        json!({
            "name": "cad_open",
            "description": "Open an existing Hainbuch CAD file (.hcad JSON, .hcproj portable ZIP package, .hcasm assembly, or .step/.stp/.iges/.igs/.brep/.stl CAD geometry), rebuild its OpenCASCADE B-Rep solid, and reconcile external linked CAD source provenance.",
            "inputSchema": {
                "type": "object",
                "required": ["path"],
                "properties": {
                    "path": { "type": "string", "description": "Absolute or relative file path (.hcad, .hcproj, .hcasm, .step, .iges, .brep, or .stl)" },
                    "confirm_linked_source_refresh": { "type": "boolean", "default": false, "description": "Explicitly confirm and re-bind refreshed external linked CAD source(s) on open (fails closed if source is missing, lacks verified material without explicit 'material', or has a tampered sidecar)" },
                    "material": { "type": "string", "description": "Optional explicit engineering material assignment or override (e.g. '6061', '42CrMo4', 'Ti6Al4V') bound to live linked source bytes & geometry" }
                }
            }
        }),
        json!({
            "name": "cad_save",
            "description": "Save the active CAD part to a .hcad JSON file or self-contained .hcproj ZIP archive with SHA-256 manifest.",
            "inputSchema": {
                "type": "object",
                "required": ["path"],
                "properties": {
                    "path": { "type": "string", "description": "Output file path ending in .hcad or .hcproj" }
                }
            }
        }),
        json!({
            "name": "cad_get_state",
            "description": "Inspect the full active part state: mass properties, compact tessellated mesh quality audit (mesh_quality), analytical mass inertia tensor & principal radii of gyration (inertia_kg_mm2), bounding box, SHA-256 geometry fingerprint, feature tree with dependencies, per-feature rebuild profiler timings (feature_timings), B-Rep geometry quality audit (geometry_audit), configurations, 6+ reference planes, parameters, auto-recognized/explicit ISO threads (detected_threads), DIN 82 knurls (detected_knurls), and diagnostics.",
            "inputSchema": {
                "type": "object",
                "properties": {}
            }
        }),
        json!({
            "name": "cad_inspect_topology",
            "description": "Query exact 3D OpenCASCADE B-Rep faces and edges with geometric filters (planar, cylindrical, circular, normal vector, Y range) plus detected_threads and detected_knurls so agents can select face/edge IDs deterministically.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "kind": { "type": "string", "enum": ["both", "faces", "edges"], "default": "both" },
                    "planar_only": { "type": "boolean" },
                    "cylindrical_only": { "type": "boolean" },
                    "circular_only": { "type": "boolean" },
                    "normal_hint": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 },
                    "normal_dot_min": { "type": "number", "default": 0.7 },
                    "min_y": { "type": "number" },
                    "max_y": { "type": "number" },
                    "limit": { "type": "integer", "default": 64 }
                }
            }
        }),
        json!({
            "name": "cad_add_ref_plane",
            "description": "Create a parametric 3D reference plane (offset_angle with 2-axis tilt, parallel_to_face, midplane_between_faces, tangent_to_cylinder, or through_three_points).",
            "inputSchema": {
                "type": "object",
                "required": ["mode"],
                "properties": {
                    "name": { "type": "string" },
                    "mode": { "type": "string", "enum": ["offset_angle", "parallel_to_face", "midplane_between_faces", "tangent_to_cylinder", "through_three_points"] },
                    "base_plane": { "type": "string", "enum": ["front", "back", "top", "bottom", "right", "left"] },
                    "parent_plane_id": { "type": "integer" },
                    "offset_mm": { "type": "number" },
                    "angle_deg": { "type": "number" },
                    "angle_v_deg": { "type": "number" },
                    "face_id": { "type": "integer" },
                    "face1_id": { "type": "integer" },
                    "face2_id": { "type": "integer" },
                    "p1": { "type": "array", "items": { "type": "number" } },
                    "p2": { "type": "array", "items": { "type": "number" } },
                    "p3": { "type": "array", "items": { "type": "number" } },
                    "visible": { "type": "boolean", "default": true },
                    "dry_run": { "type": "boolean", "default": false },
                    "auto_rollback_on_error": { "type": "boolean", "default": true }
                }
            }
        }),
        json!({
            "name": "cad_add_sketch",
            "description": "Create a 2D parametric sketch on one of the 6 standard planes, a user RefPlane (plane_feature_id), or a 3D planar face (face_id). Supports circles, ellipses, B-splines (spline), rectangles, constrained_rect, slots, polygons, closed polylines, lines, 3-point arcs, and geometric/dimensional constraints. Returns the solver DOF report.",
            "inputSchema": {
                "type": "object",
                "required": ["entities"],
                "properties": {
                    "name": { "type": "string" },
                    "plane": { "type": "string", "enum": ["front", "back", "top", "bottom", "right", "left"], "default": "top" },
                    "offset_mm": { "type": "number", "default": 0.0 },
                    "plane_feature_id": { "type": "integer", "description": "Bind sketch permanently to a RefPlane feature ID" },
                    "face_id": { "type": "integer", "description": "Create SketchOnFace on an existing planar 3D face ID (from cad_inspect_topology)" },
                    "entities": { "type": "array", "items": { "type": "object" } },
                    "constraints": { "type": "array", "items": { "type": "object" } },
                    "auto_infer_relations": { "type": "boolean", "default": false },
                    "dry_run": { "type": "boolean", "default": false },
                    "auto_rollback_on_error": { "type": "boolean", "default": true }
                }
            }
        }),
        json!({
            "name": "cad_edit_sketch",
            "description": "Edit an existing Sketch or SketchOnFace feature in-place (add_entities, add_constraints, remove_entity_ids, set_circle_radius, set_rect_dims, auto_infer_relations, Skizzen-Diagnose auto_repair, and 3D Convert Entities convert_face_id) with transactional dry-run and auto-rollback support.",
            "inputSchema": {
                "type": "object",
                "required": ["feature_id"],
                "properties": {
                    "feature_id": { "type": "integer", "description": "ID of an existing Sketch or SketchOnFace feature" },
                    "add_entities": { "type": "array", "items": { "type": "object" } },
                    "add_constraints": { "type": "array", "items": { "type": "object" } },
                    "remove_entity_ids": { "type": "array", "items": { "type": "integer" } },
                    "set_circle_radius": {
                        "description": "Object or array of { entity_id?, radius|diameter } to resize existing circles"
                    },
                    "set_rect_dims": {
                        "description": "Object or array of { entity_id?, width?, height?, cx?, cy? } to resize existing rectangles"
                    },
                    "auto_infer_relations": { "type": "boolean", "default": false },
                    "auto_repair": { "type": "boolean", "default": false, "description": "Run Skizzen-Diagnose auto_repair() to resolve OverDefined/Inconsistent constraints" },
                    "convert_face_id": { "type": "integer", "description": "Convert Entities: project all boundary edges of this 1-based 3D face ID into the sketch" },
                    "convert_construction": { "type": "boolean", "default": false },
                    "convert_fix_points": { "type": "boolean", "default": false },
                    "branch_policy": {
                        "type": "string",
                        "enum": ["preserve", "allow_explicit_flip", "explore_alternatives"],
                        "description": "Solution-branch preservation policy during sketch solve (preserve rejects accidental mirror flips and rolls back)"
                    },
                    "dry_run": { "type": "boolean", "default": false },
                    "auto_rollback_on_error": { "type": "boolean", "default": true }
                }
            }
        }),
        json!({
            "name": "cad_add_feature",
            "description": "Add a 3D modeling feature (extrude_boss, extrude_cut, revolve_boss, revolve_cut, sweep_profile [supports spine_points or spine_sketch_3d_id], hole_wizard [supports thread_designation, countersink_dia_mm, countersink_angle_deg, modeled_thread_3d], circular_hole_pattern, fillet, chamfer, asymmetric_chamfer [dist1_mm/dist2_mm or d1_mm/d2_mm], shell, loft_conic, multi_sketch_loft, mirror_body / mirror [mirror_plane or plane], sweep_pipe [supports spine_points or spine_sketch_3d_id], sketch_3d [lines, splines, helices], draft, linear_pattern [count_x/spacing_x_mm + 2nd direction count_z/spacing_z_mm], circular_body_pattern [axis_plane, axis_ref, count, total_angle_deg], rib, ref_axis, ref_point, boolean_combine, import_step [path], thread [ISO/DIN external & internal cosmetic or 3D helical], knurl [DIN 82 RAA/RGE/RBL/RBR], groove [DIN 76 relief / DIN 3771 O-Ring undercut], text_engrave [3D stroke engraving/embossing on plane or planar face], thicken_surface [thicken planar or curved face], fill_patch [fill 3D boundary loop into thickened solid], surface_knit [BRepBuilderAPI_Sewing watertight stitch], ruled_surface [developable ruled solid/shell between two 3D loops], surface_trim [trim solid/surface against 3D plane], surface_extend [extend selected face outward], boundary_patch_g2 [G2/G1 curvature-guided boundary patch solid], guide_loft [3D guide-rail loft with twist_deg], curve_driven_pattern [replicate body along 3D curve], weldment_frame [DIN/EN steel frame with profile, members/segments & mitered corners], pipe_routing [DIN 2605 3D pipe route with tangent-arc bends & YBC schedule], sheet_base_flange, sheet_edge_flange, sheet_unfold, library_item [DIN/ISO norm template by item_id]). Automatically captures topological signatures and supports dry_run & auto_rollback_on_error.",
            "inputSchema": {
                "type": "object",
                "required": ["type"],
                "properties": add_feature_schema_properties(),
                "additionalProperties": true
            }
        }),
        json!({
            "name": "cad_edit_feature",
            "description": "Modify an existing feature in the feature tree: suppress, unsuppress, rename, DAG-checked move, DAG-checked delete, update parameters (set_fields, including thread, knurl, groove, and hole_wizard fields), or apply a provenance-verified transactional geometry-fit repair (repair_fit).",
            "inputSchema": {
                "type": "object",
                "required": ["feature_id", "action"],
                "properties": {
                    "feature_id": { "type": "integer" },
                    "action": { "type": "string", "enum": ["suppress", "unsuppress", "rename", "move", "delete", "set_fields", "repair_fit"] },
                    "name": { "type": "string" },
                    "target_index": { "type": "integer" },
                    "fields": { "type": "object" },
                    "fit": { "type": "object", "description": "Optional GeometryFit override for action='repair_fit' (defaults to latest diagnostic failure_report.fit on feature_id)." },
                    "provenance": { "type": "object", "description": "Optional RepairProvenance override for action='repair_fit' (defaults to latest diagnostic failure_report.provenance on feature_id)." },
                    "dry_run": { "type": "boolean", "default": false },
                    "auto_rollback_on_error": { "type": "boolean", "default": true }
                }
            }
        }),
        json!({
            "name": "cad_set_parameter",
            "description": "Create or update a global parametric equation/variable and bind feature fields to expressions (e.g. 'H = 40', bind feature #2 depth_mm to 'H * 1.5').",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "name": { "type": "string" },
                    "expr": { "type": "string" },
                    "unit": { "type": "string", "default": "mm" },
                    "comment": { "type": "string" },
                    "material": { "type": "string", "description": "Optional explicit engineering material assignment (e.g. '6061', '42CrMo4', 'Ti6Al4V') transitioning UnassignedUnknown -> ExplicitUserAssigned (bound to current live linked source bytes & geometry when linked CAD sources exist)" },
                    "confirm_linked_source_refresh": { "type": "boolean", "default": false, "description": "Explicitly confirm and re-bind refreshed external linked CAD source(s) against live disk bytes (adopts verified STEP/sidecar material or optional explicit 'material' override; fails closed if missing/unverified/tampered sidecar)" },
                    "bindings": {
                        "type": "array",
                        "items": {
                            "type": "object",
                            "required": ["feature_id", "field", "expr"],
                            "properties": {
                                "feature_id": { "type": "integer" },
                                "field": { "type": "string" },
                                "expr": { "type": "string" }
                            }
                        }
                    },
                    "dry_run": { "type": "boolean", "default": false },
                    "auto_rollback_on_error": { "type": "boolean", "default": true }
                }
            }
        }),
        json!({
            "name": "cad_undo_redo",
            "description": "Undo or redo the last committed CAD document mutation and rebuild the 3D solid.",
            "inputSchema": {
                "type": "object",
                "required": ["action"],
                "properties": {
                    "action": { "type": "string", "enum": ["undo", "redo"] }
                }
            }
        }),
        json!({
            "name": "cad_measure",
            "description": "Measure distance, delta, planar normal angle, parallel plane spacing, cylinder radius/diameter, and axis separation between two B-Rep faces or edges (or inspect a single face/edge), OR run industrial metrology queries via mode: 'mass_inertia_balancing' (exact inertia tensor + ISO 1940-1 dynamic rotor balancing), 'mesh_quality' (full watertightness/triangle/volume audit), 'gdt_runout' (3D B-Rep ISO 1101 GD&T & TIR inspection), 'iso2768' (ISO 2768-1/2 general tolerance lookup), or 'tolerance_stackup' (1D Worst-Case + RSS 3-sigma + Cpk stack-up).",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "mode": {
                        "type": "string",
                        "enum": [
                            "face_to_face",
                            "edge_to_edge",
                            "face_to_edge",
                            "single_face",
                            "single_edge",
                            "mass_inertia_balancing",
                            "mesh_quality",
                            "gdt_runout",
                            "iso2768",
                            "tolerance_stackup",
                            "wall_thickness",
                            "cmm_compare",
                            "monte_carlo_3d"
                        ],
                        "description": "Optional explicit measurement/metrology mode (auto-inferred when omitted; includes v15 'wall_thickness' 3D ligament map, 'cmm_compare' Kabsch/Point-to-Plane ICP point-cloud vs CAD deviation, and 'monte_carlo_3d' 3D TIR sensitivity simulation)"
                    },
                    "min_wall_mm": { "type": "number", "default": 2.0, "description": "Minimum allowed 3D local wall thickness in mm for mode='wall_thickness'" },
                    "points_xyz": { "type": "array", "items": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 }, "description": "Measured 3D CMM point cloud [[x,y,z], ...] in mm for mode='cmm_compare'" },
                    "points_csv": { "type": "string", "description": "ASCII XYZ/CSV measured CMM points in mm for mode='cmm_compare'" },
                    "profile_tolerance_mm": { "type": "number", "default": 0.05, "description": "ISO 1101 bilateral surface profile tolerance width T (±T/2) in mm for mode='cmm_compare'" },
                    "probe_uncertainty_um": { "type": "number", "default": 2.0, "description": "Expanded CMM probing uncertainty U (k=2) in µm for ISO 14253-1 guard-band conformance in mode='cmm_compare'" },
                    "uncertainty_config": { "type": "object", "description": "Optional full GUM/ISO 14253-1 CmmUncertaintyConfig { probe_uncertainty_um, thermal_delta_k_uncertainty, thermal_expansion_per_k, characteristic_length_mm, registration_uncertainty_floor_um } for mode='cmm_compare'" },
                    "datum_frame": { "type": "object", "description": "Optional ISO 5459 Datum A/B frame alignment spec for mode='cmm_compare'" },
                    "align_best_fit": { "type": "boolean", "default": true, "description": "Run rigid SO(3) Kabsch + Point-to-Plane ICP alignment before measuring deviations in mode='cmm_compare'" },
                    "max_icp_iters": { "type": "integer", "default": 25, "description": "Maximum ICP alignment iterations for mode='cmm_compare'" },
                    "sources": { "type": "array", "items": { "type": "object" }, "description": "Optional 3D tolerance source list for mode='monte_carlo_3d'" },
                    "eval_overhang_mm": { "type": "number", "description": "Evaluation axial overhang in mm for mode='monte_carlo_3d'" },
                    "target_max_tir_um": { "type": "number", "description": "Target maximum TIR specification in µm for mode='monte_carlo_3d'" },
                    "min_required_cpk": { "type": "number", "description": "Minimum required statistical Cpk for mode='monte_carlo_3d'" },
                    "sample_count": { "type": "integer", "description": "Monte-Carlo sample count for mode='monte_carlo_3d'" },
                    "seed": { "type": "integer", "description": "Deterministic PRNG seed for mode='monte_carlo_3d'" },
                    "face_a": { "type": "integer", "description": "First face ID (from cad_inspect_topology or annotated render)" },
                    "face_b": { "type": "integer", "description": "Second face ID" },
                    "edge_a": { "type": "integer", "description": "First edge ID" },
                    "edge_b": { "type": "integer", "description": "Second edge ID" },
                    "rpm": { "type": "number", "default": 6000.0, "description": "Spin speed in RPM for mode='mass_inertia_balancing'" },
                    "axis": { "type": "string", "enum": ["X", "Y", "Z"], "default": "Y", "description": "Principal spin axis for mode='mass_inertia_balancing'" },
                    "axis_origin_mm": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3, "description": "Optional spin axis origin [x,y,z] in mm for mode='mass_inertia_balancing'" },
                    "target_grade": { "type": "string", "enum": ["G0_4", "G1_0", "G2_5", "G6_3", "G16", "G40"], "default": "G2_5", "description": "ISO 1940-1 target balance grade (also accepts 'G0.4', 'G1.0', 'G2.5', 'G6.3', 'G16', 'G40')" },
                    "correction_radius_mm": { "type": "number", "description": "Optional counter-balance correction radius in mm for mode='mass_inertia_balancing'" },
                    "datum_axis_face_id": { "type": "integer", "description": "Optional 1-based cylindrical/conical face ID to use as primary datum axis A for mode='gdt_runout'" },
                    "nominal_mm": { "type": "number", "description": "Nominal dimension in mm for mode='iso2768'" },
                    "linear_class": { "type": "string", "enum": ["f", "m", "c", "v"], "default": "m", "description": "ISO 2768-1 linear tolerance class for mode='iso2768'" },
                    "geom_class": { "type": "string", "enum": ["H", "K", "L"], "default": "K", "description": "ISO 2768-2 geometrical tolerance class for mode='iso2768'" },
                    "links": {
                        "type": "array",
                        "description": "1D tolerance chain links for mode='tolerance_stackup'",
                        "items": {
                            "type": "object",
                            "required": ["name", "nominal_mm", "plus_tol_mm", "minus_tol_mm", "sign"],
                            "properties": {
                                "name": { "type": "string" },
                                "nominal_mm": { "type": "number" },
                                "plus_tol_mm": { "type": "number" },
                                "minus_tol_mm": { "type": "number" },
                                "sign": { "type": "integer", "enum": [-1, 1] },
                                "process_cpk": { "type": "number", "default": 1.0 }
                            }
                        }
                    },
                    "target_min_mm": { "type": "number", "description": "Optional lower specification limit in mm for mode='tolerance_stackup'" },
                    "target_max_mm": { "type": "number", "description": "Optional upper specification limit in mm for mode='tolerance_stackup'" }
                }
            }
        }),
        json!({
            "name": "cad_dfm_check",
            "description": "Run an automated Design-for-Manufacturability (DFM) audit on the active solid: stock vs bounding box, buy-to-fly ratio, detected cylindrical bores, auto-recognized/explicit ISO threads (detected_threads), DIN 82 knurls (detected_knurls), thin feature/small fillet risk flags, mass in grams, and actionable engineering recommendations.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "stock_allowance_mm": { "type": "number", "default": 2.0 },
                    "min_wall_mm": { "type": "number", "default": 1.5 },
                    "min_fillet_mm": { "type": "number", "default": 0.5 },
                    "max_hole_aspect_ratio": { "type": "number", "default": 6.0 }
                }
            }
        }),
        json!({
            "name": "cad_render_views",
            "description": "Render the active 3D B-Rep solid headlessly (zero-GPU 2x SSAA software rasterizer + DEFLATE-compressed PNG) and return BOTH metadata JSON and an inline PNG image. Enable annotate_ids to draw compact F1/F2/... face ID badges directly on visible faces.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "preset": { "type": "string", "enum": ["quad", "iso", "front", "back", "top", "bottom", "right", "left", "section_z", "section_x"], "default": "quad" },
                    "width": { "type": "integer", "default": 960 },
                    "height": { "type": "integer", "default": 720 },
                    "ssaa": { "type": "boolean", "default": true, "description": "Enable 2x super-sampled anti-aliasing" },
                    "annotate_ids": { "type": "boolean", "default": false, "description": "Draw compact numbered face ID badges (F1, F2, ...) on visible faces" },
                    "output_path": { "type": "string", "description": "Optional file path to also save the rendered PNG on disk" }
                }
            }
        }),
        json!({
            "name": "cad_run_fem",
            "description": "Run 3D Finite Element Analysis: linear-static (Conformal Tet4/Tet10 via Gmsh or Voxel Hex8), steady-state 3D thermal conduction (analysis_type='thermal'), coupled 3D thermo-mechanical thermal expansion & thermal stress (analysis_type='thermomechanical'), nonlinear J2 von Mises elastoplasticity with Newton-Raphson (analysis_type='elastoplastic'), geometrically nonlinear large-deformation Total-Lagrangian Green-Lagrange solver (analysis_type='nlgeom'), or linear eigenvalue buckling (analysis_type='buckling'), with optional explicit B-Rep face boundary conditions (fixed_face_ids, load_face_ids).",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "analysis_type": { "type": "string", "enum": ["static", "adaptive_convergence", "thermal", "thermomechanical", "elastoplastic", "nlgeom", "buckling"], "default": "static", "description": "FEM physics mode: 'static', 'adaptive_convergence' (automatic mesh refinement + strain energy & sharp-corner stress-singularity detection), 'thermal', 'thermomechanical', 'elastoplastic', 'nlgeom', or 'buckling'" },
                    "adaptive_convergence": { "type": "boolean", "default": false, "description": "Run automatic multi-step adaptive mesh convergence study with strain energy & stress-singularity detection" },
                    "target_disp_pct": { "type": "number", "default": 2.0, "description": "Target relative displacement convergence tolerance (%) for adaptive_convergence" },
                    "target_stress_pct": { "type": "number", "default": 5.0, "description": "Target relative von Mises stress convergence tolerance (%) for adaptive_convergence" },
                    "require_3grid_richardson": { "type": "boolean", "default": true, "description": "Require >= 3 refined grids with verified Richardson/GCI discretization estimate before emitting Converged" },
                    "max_gci_disp_pct": { "type": "number", "description": "Optional explicit maximum allowable fine-grid displacement GCI (%) for adaptive_convergence (defaults to max(2*target_disp_pct, 0.5%))" },
                    "max_gci_energy_pct": { "type": "number", "description": "Optional explicit maximum allowable fine-grid strain-energy GCI (%) for adaptive_convergence (defaults to max(2*target_energy_pct, 0.5%))" },
                    "probe_points_mm": { "type": "array", "items": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 }, "description": "Optional 3D stress probe coordinates [[x,y,z], ...] away from singularities for adaptive_convergence (missing/out-of-domain probes yield NotVerified)" },
                    "max_dofs": { "type": "integer", "default": 60000, "description": "Pre-solve DOF budget cap for adaptive_convergence (checked BEFORE invoking solver)" },
                    "max_memory_mb": { "type": "integer", "default": 512, "description": "Pre-solve RAM budget cap in MiB for adaptive_convergence (checked BEFORE invoking solver)" },
                    "fixed_refs": { "type": "array", "items": { "type": "object" }, "description": "Optional persistent TNP BoundaryReference objects binding fixed supports across geometry edits" },
                    "load_refs": { "type": "array", "items": { "type": "object" }, "description": "Optional persistent TNP BoundaryReference objects binding loads across geometry edits" },
                    "timeout_secs": { "type": "number", "description": "Optional cooperative wall-clock cancellation deadline in seconds" },
                    "mesher": { "type": "string", "enum": ["auto", "tet4", "tet10", "hex8"], "default": "auto" },
                    "grid_resolution": { "type": "integer", "default": 10 },
                    "fixed_side": { "type": "string", "enum": ["bottom", "top", "left", "right", "back", "front"], "default": "bottom" },
                    "load_side": { "type": "string", "enum": ["bottom", "top", "left", "right", "back", "front"], "default": "top" },
                    "fixed_face_ids": { "type": "array", "items": { "type": "integer" }, "description": "Optional explicit 1-based B-Rep face IDs for fixed Dirichlet supports (or cold boundary in thermal/thermomechanical mode)" },
                    "load_face_ids": { "type": "array", "items": { "type": "integer" }, "description": "Optional explicit 1-based B-Rep face IDs for surface traction loads (or hot boundary in thermal/thermomechanical mode)" },
                    "force_n": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 },
                    "hot_temp_c": { "type": "number", "default": 100.0, "description": "Hot-side Dirichlet temperature in degC (analysis_type='thermal'|'thermomechanical')" },
                    "cold_temp_c": { "type": "number", "default": 20.0, "description": "Cold-side Dirichlet temperature in degC (analysis_type='thermal'|'thermomechanical')" },
                    "ref_temp_c": { "type": "number", "default": 20.0, "description": "Stress-free reference temperature in degC (analysis_type='thermomechanical')" },
                    "conductivity_w_mk": { "type": "number", "description": "Isotropic thermal conductivity in W/(m*K); defaults to active material conductivity" },
                    "alpha_per_k": { "type": "number", "description": "Isotropic linear thermal expansion coefficient in 1/K (analysis_type='thermomechanical'); defaults to active material alpha" },
                    "tangent_modulus_ratio": { "type": "number", "default": 0.05, "description": "Post-yield bilinear tangent modulus ratio E_t / E (analysis_type='elastoplastic', default 0.05)" },
                    "tangent_modulus_mpa": { "type": "number", "description": "Optional explicit post-yield tangent modulus E_t in MPa (overrides tangent_modulus_ratio)" },
                    "num_load_steps": { "type": "integer", "default": 6, "minimum": 1, "maximum": 20, "description": "Number of incremental Newton-Raphson load steps (analysis_type='elastoplastic'|'nlgeom')" },
                    "load_steps": { "type": "integer", "minimum": 1, "maximum": 20, "description": "Alias for num_load_steps in nonlinear 'elastoplastic' and 'nlgeom' analyses" },
                    "max_newton_iters": { "type": "integer", "default": 25, "minimum": 2, "maximum": 100, "description": "Maximum Newton-Raphson equilibrium iterations per load step (analysis_type='elastoplastic'|'nlgeom')" },
                    "num_modes": { "type": "integer", "default": 2, "minimum": 1, "maximum": 6, "description": "Number of buckling eigenmodes to extract (analysis_type='buckling')" }
                }
            }
        }),
        json!({
            "name": "cad_assembly_run",
            "description": "Build or inspect a multi-part 3D assembly (sample_chuck, custom components+mates+in_context_links, open .hcasm, or inspect active), resolve Top-Down In-Context cross-part links, run the 6-DOF Levenberg-Marquardt mate solver (full B-Rep or SHA-256 disk-cached Lightweight LDR mode) + OCCT collision check + optional N-body Coulomb frictional contact FEM + GPU-instancing deduplication + BOM + mass/CoG, and optionally save .hcasm or export compound STEP / URDF.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "mode": { "type": "string", "enum": ["sample_chuck", "custom", "open", "inspect"] },
                    "name": { "type": "string" },
                    "path": { "type": "string", "description": "Path to .hcasm file when mode='open'" },
                    "components": { "type": "array", "items": { "type": "object" } },
                    "mates": { "type": "array", "items": { "type": "object" } },
                    "in_context_links": {
                        "type": "array",
                        "description": "Top-Down In-Context cross-part parametric links resolved in topological order before rebuilding dependent components",
                        "items": {
                            "type": "object",
                            "required": ["source_comp_id", "target_comp_id", "target_param"],
                            "properties": {
                                "name": { "type": "string" },
                                "source_comp_id": { "type": "integer" },
                                "source_kind": { "type": "string", "enum": ["global_param", "feature_dimension", "bbox_size_x", "bbox_size_y", "bbox_size_z", "bbox_min_x", "bbox_min_y", "bbox_min_z", "bbox_max_x", "bbox_max_y", "bbox_max_z"], "default": "global_param" },
                                "source_param": { "type": "string" },
                                "feature_name": { "type": "string" },
                                "target_comp_id": { "type": "integer" },
                                "target_param": { "type": "string" },
                                "scale": { "type": "number", "default": 1.0 },
                                "offset_mm": { "type": "number", "default": 0.0 }
                            }
                        }
                    },
                    "exploded_factor": { "type": "number", "default": 0.0 },
                    "save_configuration": { "type": "string", "description": "Optional name to snapshot current assembly suppression/mate/exploded state" },
                    "activate_configuration": { "type": "string", "description": "Optional saved assembly configuration name to activate before solving" },
                    "pick_mate_faces": {
                        "type": "object",
                        "description": "Infer and add a geometric mate directly from two picked 3D B-Rep faces on two components",
                        "properties": {
                            "comp_a": { "type": "integer" },
                            "face_a_id": { "type": "integer" },
                            "comp_b": { "type": "integer" },
                            "face_b_id": { "type": "integer" }
                        }
                    },
                    "lightweight": { "type": "boolean", "default": false, "description": "Enable Lightweight Large-Design-Review (LDR) assembly build backed by persistent SHA-256 disk mesh cache" },
                    "use_disk_cache": { "type": "boolean", "default": false, "description": "Alias for lightweight: use persistent SHA-256 disk mesh cache for instant LDR assembly builds" },
                    "run_nbody_contact": { "type": "boolean", "default": false, "description": "Run N-body multi-component assembly contact FEM (bonded, frictionless compression-only, or Coulomb frictional)" },
                    "contact_mode": { "type": "string", "enum": ["bonded", "frictionless", "frictional"], "default": "bonded", "description": "Multi-body contact law when run_nbody_contact=true" },
                    "friction_mu": { "type": "number", "default": 0.2, "description": "Coulomb friction coefficient mu when contact_mode='frictional'" },
                    "fixed_body_index": { "type": "integer", "default": 0, "description": "0-based component body index for fixed support in N-body contact FEM" },
                    "loaded_body_index": { "type": "integer", "description": "0-based component body index receiving external force_n in N-body contact FEM" },
                    "force_n": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3, "description": "External 3D load vector [Fx, Fy, Fz] in Newtons when run_nbody_contact=true" },
                    "bolt_pretension_n": { "type": "number", "default": 0.0, "description": "Optional axial bolt preload in Newtons when run_nbody_contact=true" },
                    "grid_resolution": { "type": "integer", "default": 5, "minimum": 4, "maximum": 12, "description": "Mesh grid resolution per body when run_nbody_contact=true" },
                    "deflection": { "type": "number", "default": 0.28 },
                    "component_materials": {
                        "type": "array",
                        "description": "Optional explicit per-component material overrides bound to current source SHA-256 via assign_component_material_explicit (or clear: true to clear override)",
                        "items": {
                            "type": "object",
                            "properties": {
                                "component_id": { "type": "integer" },
                                "name": { "type": "string" },
                                "material": { "type": ["string", "null"] },
                                "clear": { "type": "boolean" }
                            }
                        }
                    },
                    "save_path": { "type": "string", "description": "Optional path to save .hcasm JSON" },
                    "export_step_path": { "type": "string", "description": "Optional path to export compound STEP (geometry-only; allowed even when component materials are unverified)" },
                    "export_stl_path": { "type": "string", "description": "Optional path to export compound STL (geometry-only; allowed even when component materials are unverified)" },
                    "export_bom_csv_path": { "type": "string", "description": "Optional path to export fail-closed verified BOM CSV (fails closed with 0 bytes written when any component material is unverified or drifted)" },
                    "export_bom_json_path": { "type": "string", "description": "Optional path to export fail-closed verified BOM + per-leaf mass provenance JSON" },
                    "export_mass_report_path": { "type": "string", "description": "Optional path to export fail-closed offline assembly mass/CoG/BOM JSON report" },
                    "export_urdf_path": { "type": "string", "description": "Optional path to export ROS/MuJoCo/Isaac URDF XML + companion STL link meshes (SI m/kg; fails closed when any component material is unverified or drifted)" }
                }
            }
        }),
        json!({
            "name": "cad_cam_generate",
            "description": "Generate 2.5D/3-axis/3+2 CAM toolpaths and controller-specific NC G-code (Fanuc, Siemens 840D, Heidenhain TNC) on the active solid with swept-capsule safety verification and unverified-draft status flag.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "controller": { "type": "string", "enum": ["fanuc", "siemens_840d", "heidenhain"], "default": "fanuc" },
                    "output_path": { "type": "string", "description": "Optional output file path for generated G-code (.nc/.mpf/.h)" },
                    "stock_allowance_mm": { "type": "number", "default": 2.0 },
                    "stepdown_mm": { "type": "number", "default": 6.0 },
                    "stepover_ratio": { "type": "number", "default": 0.55 },
                    "safe_z_mm": { "type": "number", "default": 15.0 },
                    "enable_facing": { "type": "boolean", "default": true },
                    "enable_contour_25d": { "type": "boolean", "default": true },
                    "enable_drilling": { "type": "boolean", "default": true },
                    "enable_3axis_surface": { "type": "boolean", "default": true },
                    "enable_5axis_indexed": { "type": "boolean", "default": true },
                    "enable_adaptive_trochoidal": { "type": "boolean", "default": false, "description": "Enable CAM 2.0 constant-engagement adaptive trochoidal pocket clearing, corner rest-machining, and volumetric Tri-Dexel verification" },
                    "include_gcode_preview": { "type": "boolean", "default": false }
                }
            }
        }),
        json!({
            "name": "cad_drawing_annotate",
            "description": "Configure ISO 216 sheet format (A4..A0, landscape/portrait), automatic hole table, detail views, auxiliary views, manual manufacturing dimensions, ISO datum tags, and all 12 ISO-GPS GD&T feature-control callouts on the active DrawingDocument and inspect SHA-256 fingerprint & approval status before exporting SVG/PDF/DXF.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "clear_existing": { "type": "boolean", "default": false },
                    "title": { "type": "string" },
                    "part_number": { "type": "string" },
                    "revision": { "type": "string" },
                    "surface_finish": { "type": "string" },
                    "general_tolerance": { "type": "string" },
                    "sheet_size": { "type": "string", "enum": ["A4", "A3", "A2", "A1", "A0"] },
                    "orientation": { "type": "string", "enum": ["landscape", "portrait"] },
                    "show_hole_table": { "type": "boolean" },
                    "show_centerlines": { "type": "boolean", "default": true, "description": "Automatically draw ISO 128 centermarks and bolt-circle pitch circles (Lochkreise)" },
                    "detail_views": {
                        "type": "array",
                        "items": {
                            "type": "object",
                            "required": ["center_u_mm", "center_v_mm", "radius_mm"],
                            "properties": {
                                "label": { "type": "string" },
                                "source_view": { "type": "string", "default": "Front" },
                                "center_u_mm": { "type": "number" },
                                "center_v_mm": { "type": "number" },
                                "radius_mm": { "type": "number" },
                                "zoom_scale": { "type": "number", "default": 2.0 }
                            }
                        }
                    },
                    "auxiliary_views": {
                        "type": "array",
                        "items": {
                            "type": "object",
                            "required": ["direction"],
                            "properties": {
                                "label": { "type": "string" },
                                "direction": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 }
                            }
                        }
                    },
                    "offset_sections": {
                        "type": "array",
                        "description": "Stepped Offset Section views (STUFENSCHNITT) sliced across multiple parallel cutting-plane offsets",
                        "items": {
                            "type": "object",
                            "required": ["step_offsets_mm"],
                            "properties": {
                                "label": { "type": "string" },
                                "axis": { "type": "string", "enum": ["X", "Y", "Z"], "default": "Z" },
                                "step_offsets_mm": { "type": "array", "items": { "type": "number" }, "minItems": 1 }
                            }
                        }
                    },
                    "broken_views": {
                        "type": "array",
                        "description": "Broken Views (BRUCHANSICHT) compressing long spans with ISO 128 zig-zag break lines",
                        "items": {
                            "type": "object",
                            "required": ["break_start_mm", "break_end_mm"],
                            "properties": {
                                "view_name": { "type": "string", "default": "front" },
                                "axis": { "type": "string", "enum": ["X", "Y"], "default": "X" },
                                "break_start_mm": { "type": "number" },
                                "break_end_mm": { "type": "number" },
                                "visual_gap_mm": { "type": "number", "default": 6.0 }
                            }
                        }
                    },
                    "manual_dimensions": {
                        "type": "array",
                        "items": {
                            "type": "object",
                            "required": ["x1_mm", "y1_mm", "x2_mm", "y2_mm"],
                            "properties": {
                                "kind": { "type": "string", "enum": ["linear", "diameter", "radius", "angle"], "default": "linear" },
                                "x1_mm": { "type": "number" },
                                "y1_mm": { "type": "number" },
                                "x2_mm": { "type": "number" },
                                "y2_mm": { "type": "number" },
                                "text_x_mm": { "type": "number" },
                                "text_y_mm": { "type": "number" },
                                "value_text": { "type": "string" },
                                "tolerance_fit": { "type": "string" },
                                "associative": {
                                    "type": "object",
                                    "description": "Optional 3D-associative target automatically re-computed on model edits",
                                    "properties": {
                                        "kind": { "type": "string", "enum": ["bbox_span", "cylinder_diameter", "face_to_face"] },
                                        "view_name": { "type": "string", "default": "front" },
                                        "axis": { "type": "string", "enum": ["X", "Y", "Z"] },
                                        "face_id": { "type": "integer" },
                                        "face_a_id": { "type": "integer" },
                                        "face_b_id": { "type": "integer" }
                                    }
                                }
                            }
                        }
                    },
                    "weld_symbols": {
                        "type": "array",
                        "description": "ISO 2553 welding symbol callouts (Fillet, VGroove, Bevel, UGroove, PlugSlot, Seam)",
                        "items": {
                            "type": "object",
                            "properties": {
                                "kind": { "type": "string", "enum": ["fillet", "v_groove", "bevel", "u_groove", "plug_slot", "seam"], "default": "fillet" },
                                "size_mm": { "type": "number", "default": 4.0 },
                                "size_prefix": { "type": "string", "enum": ["a", "z"], "default": "a" },
                                "length_mm": { "type": "number" },
                                "all_around": { "type": "boolean", "default": false },
                                "field_weld": { "type": "boolean", "default": false },
                                "other_side": { "type": "boolean", "default": false },
                                "process_iso4063": { "type": "string" },
                                "arrow_x_mm": { "type": "number" },
                                "arrow_y_mm": { "type": "number" },
                                "ref_x_mm": { "type": "number" },
                                "ref_y_mm": { "type": "number" }
                            }
                        }
                    },
                    "datum_tags": {
                        "type": "array",
                        "items": {
                            "type": "object",
                            "required": ["letter", "x_mm", "y_mm"],
                            "properties": {
                                "letter": { "type": "string" },
                                "x_mm": { "type": "number" },
                                "y_mm": { "type": "number" },
                                "face_id": { "type": "integer", "minimum": 1, "description": "Optional explicit 1-based B-Rep face ID bound to this datum (auto-captures persistent TNP key)" }
                            }
                        }
                    },
                    "gdt_callouts": {
                        "type": "array",
                        "items": {
                            "type": "object",
                            "required": ["symbol", "tolerance_mm"],
                            "properties": {
                                "symbol": {
                                    "type": "string",
                                    "enum": [
                                        "straightness", "flatness", "circularity", "cylindricity",
                                        "profile_line", "profile_surface", "parallelism",
                                        "perpendicularity", "angularity", "position",
                                        "concentricity", "runout"
                                    ]
                                },
                                "tolerance_mm": { "type": "number" },
                                "datum": { "type": "string" },
                                "note": { "type": "string" },
                                "face_id": { "type": "integer", "minimum": 1, "description": "Optional explicit 1-based B-Rep face ID bound to this GD&T callout (auto-captures persistent TNP key)" }
                            }
                        }
                    }
                }
            }
        }),
        json!({
            "name": "cad_generate_drawing",
            "description": "Generate a 2D HLR engineering drawing (ISO A4..A0 landscape/portrait, front/top/right/iso, optional OCCT section view, detail views, auxiliary views, automatic DIN hole table) and export to SVG, PDF, or DXF.",
            "inputSchema": {
                "type": "object",
                "required": ["output_path"],
                "properties": {
                    "format": { "type": "string", "enum": ["svg", "pdf", "dxf"], "default": "svg" },
                    "output_path": { "type": "string" },
                    "target": { "type": "string", "enum": ["part", "assembly"], "description": "Optional explicit drawing target ('part' or 'assembly'); defaults to the active session target" },
                    "exploded": { "type": "boolean", "default": false, "description": "Optional exploded view flag when generating an assembly drawing" },
                    "title": { "type": "string" },
                    "part_number": { "type": "string" },
                    "revision": { "type": "string" },
                    "sheet_size": { "type": "string", "enum": ["A4", "A3", "A2", "A1", "A0"], "default": "A4" },
                    "orientation": { "type": "string", "enum": ["landscape", "portrait"], "default": "landscape" },
                    "include_section_view": { "type": "boolean", "default": true },
                    "show_hidden_lines": { "type": "boolean", "default": true },
                    "show_hole_table": { "type": "boolean", "default": false },
                    "detail_views": {
                        "type": "array",
                        "items": {
                            "type": "object",
                            "required": ["center_u_mm", "center_v_mm", "radius_mm"],
                            "properties": {
                                "label": { "type": "string" },
                                "source_view": { "type": "string", "default": "Front" },
                                "center_u_mm": { "type": "number" },
                                "center_v_mm": { "type": "number" },
                                "radius_mm": { "type": "number" },
                                "zoom_scale": { "type": "number", "default": 2.0 }
                            }
                        }
                    },
                    "auxiliary_views": {
                        "type": "array",
                        "items": {
                            "type": "object",
                            "required": ["direction"],
                            "properties": {
                                "label": { "type": "string" },
                                "direction": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 }
                            }
                        }
                    }
                }
            }
        }),
        json!({
            "name": "cad_export",
            "description": "Export the active 3D B-Rep solid to STEP AP214, STEP AP242 with ISO 16792 PMI sidecar ('step_ap242'), IGES, STL, standards-compliant 3MF ('3mf'), native OpenCASCADE BREP, Wavefront OBJ, or self-contained glTF 2.0 along with its SHA-256 geometry fingerprint.",
            "inputSchema": {
                "type": "object",
                "required": ["output_path"],
                "properties": {
                    "format": { "type": "string", "enum": ["step", "step_ap242", "iges", "stl", "3mf", "brep", "obj", "gltf"] },
                    "output_path": { "type": "string" },
                    "deflection": { "type": "number", "default": 0.1 },
                    "deflection_mm": { "type": "number", "description": "Optional linear chordal tessellation deflection in mm for STL/3MF/OBJ/glTF export (OBJ/glTF clamped to 0.005..2.0 mm)" },
                    "strict_pmi_bindings": { "type": "boolean", "default": false, "description": "For 'step_ap242': require every Datum and GD&T callout to carry a verified explicit TNP or compatible B-Rep face binding; abort if any entity is unbound or surface-incompatible" }
                }
            }
        }),
        json!({
            "name": "cad_featureworks",
            "description": "Run automatic STEP / B-Rep Feature-Erkennung and full OpenCASCADE geometry quality audit (validate_geometry_report) on the active solid, returning recognized holes, threads, fillets, chamfers, pockets/slots, geometry audit metrics, and German engineering summary.",
            "inputSchema": {
                "type": "object",
                "properties": {}
            }
        }),
        json!({
            "name": "cad_design_table",
            "description": "Manage CSV configuration design tables on the active part: export_csv, import_csv (validating parameter expressions, $MATERIAL, and $SUPPRESS:<FeatureName> columns), activate a configuration by config_name, or list configurations.",
            "inputSchema": {
                "type": "object",
                "required": ["action"],
                "properties": {
                    "action": { "type": "string", "enum": ["export_csv", "import_csv", "activate", "list"] },
                    "csv": { "type": "string", "description": "CSV content for action='import_csv'" },
                    "config_name": { "type": "string", "description": "Configuration name for action='activate' (alias: name)" },
                    "name": { "type": "string", "description": "Alias for config_name when action='activate'" }
                }
            }
        }),
        json!({
            "name": "cad_modal_analysis",
            "description": "Run 3D linear elastic modal / natural frequency analysis (K u = omega^2 M u) on the active solid, returning ordered natural frequencies (frequency_hz, omega_rad_s), solver status, and mesh statistics.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "num_modes": { "type": "integer", "default": 4, "minimum": 1, "maximum": 6 },
                    "mesher": { "type": "string", "enum": ["auto", "tet4", "tet10", "hex8"], "default": "auto" },
                    "grid_resolution": { "type": "integer", "default": 8 },
                    "fixed_side": { "type": "string", "enum": ["bottom", "top", "left", "right", "back", "front"], "default": "bottom" },
                    "fixed_face_ids": { "type": "array", "items": { "type": "integer" }, "description": "Optional explicit 1-based B-Rep face IDs for fixed Dirichlet supports" },
                    "include_campbell": { "type": "boolean", "default": false, "description": "Also compute speed-dependent 4-DOF gyroscopic Campbell diagram (Forward/Backward whirl & critical speeds)" },
                    "campbell_only": { "type": "boolean", "default": false, "description": "Compute only the speed-dependent gyroscopic Campbell diagram without full 3D modal meshing" },
                    "operating_rpm": { "type": "number", "default": 8000.0, "description": "Target operating spindle speed in RPM for Campbell separation margin" },
                    "campbell_max_rpm": { "type": "number", "default": 24000.0, "description": "Maximum RPM sweep for Campbell diagram" },
                    "bearing_stiffness_n_mm": { "type": "number", "default": 250000.0, "description": "Spindle nose radial bearing stiffness in N/mm" },
                    "bearing_span_mm": { "type": "number", "default": 90.0, "description": "Spindle front-to-rear bearing support span in mm" },
                    "overhang_mm": { "type": "number", "default": 55.0, "description": "Rotor CoM axial overhang from front spindle nose bearing in mm" },
                    "harmonic_order": { "type": "integer", "default": 0, "description": "Optional cutter-flute / jaw-lobe harmonic excitation order" },
                    "min_separation_margin_pct": { "type": "number", "default": 20.0, "description": "Minimum required API 610 speed separation margin (%) from critical speeds" },
                    "spin_axis": { "type": "string", "enum": ["X", "Y", "Z"], "default": "Y", "description": "Principal spin axis for Campbell diagram inertia projection" },
                    "bearing_damping_ratio": { "type": "number", "default": 0.02, "description": "Modal bearing damping ratio zeta (0..0.5) for damped complex eigenvalue & orbit amplitude calculation" },
                    "bearing_anisotropy_ratio": { "type": "number", "default": 1.0, "description": "Orthogonal bearing stiffness anisotropy ratio k_min/k_max (0.1..1.0) for coupled 4-DOF split-whirl Campbell analysis" },
                    "residual_unbalance_g_mm": { "type": "number", "default": 0.0, "description": "Optional residual unbalance in g·mm for synchronous orbit amplitude & resonance amplification calculation" }
                }
            }
        }),
        json!({
            "name": "cad_motion_study",
            "description": "Run a multi-frame kinematic motion study sweeping an assembly component (translation or rotation about a 3D axis) across N frames with exact OCCT collision & minimum clearance checks at every frame.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "mode": { "type": "string", "enum": ["sample_chuck", "custom", "active"], "default": "sample_chuck" },
                    "name": { "type": "string" },
                    "components": { "type": "array", "items": { "type": "object" } },
                    "mates": { "type": "array", "items": { "type": "object" } },
                    "component_id": { "type": "string", "description": "Target component ID, name, or part number to sweep" },
                    "axis_origin": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 },
                    "axis_dir": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 },
                    "motion_kind": { "type": "string", "enum": ["rotate_deg", "translate_mm"], "default": "translate_mm" },
                    "start_val": { "type": "number", "default": 0.0 },
                    "end_val": { "type": "number", "default": 20.0 },
                    "steps": { "type": "integer", "default": 5, "minimum": 1, "maximum": 60 }
                }
            }
        }),
        json!({
            "name": "cad_direct_edit",
            "description": "Perform atomic fail-closed parametric direct editing and B-Rep geometry healing on the active Hainbuch CAD part: delete_face (per-face verified removal of holes/fillets/pockets with zero partial commit on unremovable faces), move_face (offset planar, coaxial conical/tapered, or cylindrical faces with exact frustum continuation and zero stepped cylinders), split_face (split a face along a plane while preserving a single watertight solid), or deep_heal (multi-stage B-Rep healing pipeline returning a DeepHealReport).",
            "inputSchema": {
                "type": "object",
                "required": ["action"],
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": ["delete_face", "move_face", "split_face", "deep_heal"],
                        "description": "Direct-editing or healing operation to append to the active part."
                    },
                    "face_ids": {
                        "type": "array",
                        "items": { "type": "integer" },
                        "description": "1-based B-Rep face IDs for delete_face."
                    },
                    "face_id": {
                        "type": "integer",
                        "description": "1-based B-Rep face ID for move_face, split_face, or single-face delete_face."
                    },
                    "offset_mm": {
                        "type": "number",
                        "description": "Offset distance in mm for move_face (positive pushes outward along material normal; negative pulls inward) or plane offset for split_face."
                    },
                    "plane": {
                        "description": "Reference plane for split_face: either a standard plane name ('front'|'back'|'top'|'bottom'|'right'|'left') or an object { base, offset_mm?, angle_deg? }."
                    },
                    "plane_offset_mm": {
                        "type": "number",
                        "description": "Optional offset in mm when 'plane' is given as a plane name string."
                    },
                    "angle_deg": {
                        "type": "number",
                        "description": "Optional tilt angle in degrees around local U axis for split_face."
                    },
                    "plane_feature_id": {
                        "type": "integer",
                        "description": "Optional RefPlane feature ID for split_face."
                    },
                    "name": {
                        "type": "string",
                        "description": "Optional display name for the created feature."
                    },
                    "dry_run": { "type": "boolean", "default": false },
                    "auto_rollback_on_error": { "type": "boolean", "default": true }
                }
            }
        }),
        json!({
            "name": "cad_sheet_metal",
            "description": "Create or add a parametric DIN 6935 sheet-metal part (Blechbauteil) with true 3D bent edge flanges, 180-degree folded safety Hems (Umschlag), Z-step Jogs (Abkroepfung), and laser-cut holes, compute its exact 2D FlatPattern2D unfolding (bend allowance/deduction, bend lines, blank area), and optionally export industrial Laser-DXF (CUT_OUTER, CUT_HOLES, BEND_UP, BEND_DOWN, BEND_TEXT) and SVG.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "name": { "type": "string", "default": "Blechbauteil" },
                    "sample_bracket": { "type": "boolean", "default": false, "description": "Initialize from 100x60x2 mm steel U-bracket sample before applying overrides" },
                    "base_width_mm": { "type": "number", "default": 100.0 },
                    "base_depth_mm": { "type": "number", "default": 60.0 },
                    "thickness_mm": { "type": "number", "default": 2.0 },
                    "bend_radius_mm": { "type": "number", "default": 2.0 },
                    "k_factor": { "type": "number", "default": 0.44, "minimum": 0.05, "maximum": 0.95 },
                    "relief_width_mm": { "type": "number", "default": 2.0 },
                    "relief_depth_mm": { "type": "number", "default": 2.0 },
                    "flanges": {
                        "type": "array",
                        "items": {
                            "type": "object",
                            "required": ["edge", "length_mm"],
                            "properties": {
                                "edge": { "type": "string", "enum": ["pos_x", "neg_x", "pos_z", "neg_z"] },
                                "length_mm": { "type": "number" },
                                "angle_deg": { "type": "number", "default": 90.0 },
                                "direction": { "type": "string", "enum": ["up", "down"], "default": "up" },
                                "bend_radius_mm": { "type": "number" },
                                "relief_width_mm": { "type": "number" },
                                "relief_depth_mm": { "type": "number" }
                            }
                        }
                    },
                    "holes": {
                        "type": "array",
                        "items": {
                            "type": "object",
                            "required": ["x_mm", "z_mm", "diameter_mm"],
                            "properties": {
                                "x_mm": { "type": "number" },
                                "z_mm": { "type": "number" },
                                "diameter_mm": { "type": "number" }
                            }
                        }
                    },
                    "hems": {
                        "type": "array",
                        "description": "180-degree folded safety Hems (Umschlaege) along free base edges",
                        "items": {
                            "type": "object",
                            "required": ["edge", "leg_length_mm"],
                            "properties": {
                                "edge": { "type": "string", "enum": ["pos_x", "neg_x", "pos_z", "neg_z"] },
                                "leg_length_mm": { "type": "number" },
                                "gap_mm": { "type": "number", "default": 0.0 },
                                "direction": { "type": "string", "enum": ["up", "down"], "default": "up" }
                            }
                        }
                    },
                    "jogs": {
                        "type": "array",
                        "description": "Z-step offset Jogs (Abkroepfungen) along free base edges",
                        "items": {
                            "type": "object",
                            "required": ["edge", "offset_mm", "run_mm"],
                            "properties": {
                                "edge": { "type": "string", "enum": ["pos_x", "neg_x", "pos_z", "neg_z"] },
                                "offset_mm": { "type": "number" },
                                "run_mm": { "type": "number" },
                                "angle_deg": { "type": "number", "default": 45.0 },
                                "direction": { "type": "string", "enum": ["up", "down"], "default": "up" }
                            }
                        }
                    },
                    "dxf_out_path": { "type": "string", "description": "Optional sandbox-checked output path for Laser-DXF flat pattern (alias: export_dxf_path)" },
                    "export_dxf_path": { "type": "string", "description": "Alias for dxf_out_path: sandbox-checked output path for Laser-DXF flat pattern" },
                    "svg_out_path": { "type": "string", "description": "Optional sandbox-checked output path for SVG flat pattern (alias: export_svg_path)" },
                    "export_svg_path": { "type": "string", "description": "Alias for svg_out_path: sandbox-checked output path for SVG flat pattern" },
                    "dry_run": { "type": "boolean", "default": false },
                    "auto_rollback_on_error": { "type": "boolean", "default": true }
                }
            }
        }),
        json!({
            "name": "cad_toolbox",
            "description": "Parametric DIN/ISO Standard Parts Toolbox (Normteile): list the catalog or generate editable 3D parts / assembly components for DIN 912 (socket screw), DIN 933 (hex bolt), DIN 934 (hex nut), DIN 125 (washer), DIN 7 (dowel pin), and DIN 625 (deep groove ball bearing).",
            "inputSchema": {
                "type": "object",
                "required": ["action"],
                "properties": {
                    "action": { "type": "string", "enum": ["list", "create_part", "add_to_assembly"] },
                    "family": { "type": "string", "enum": ["din912", "din933", "din934", "din125", "din7", "din625"] },
                    "metric_size": { "description": "Metric nominal size for DIN 912/933/934/125 (3..24 or 'M8')" },
                    "length_mm": { "type": "number", "description": "Length in mm for DIN 912, DIN 933, or DIN 7" },
                    "diameter_mm": { "type": "number", "description": "Pin diameter in mm for DIN 7" },
                    "code": { "type": "string", "description": "Bearing code for DIN 625 (608..6210)" },
                    "name": { "type": "string", "description": "Optional custom part or component name" },
                    "part_number": { "type": "string", "description": "Optional BOM part number for add_to_assembly" },
                    "material": { "type": "string" },
                    "translation_mm": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 },
                    "rotation_deg": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 },
                    "fixed": { "type": "boolean", "default": false }
                }
            }
        }),
        json!({
            "name": "cad_iso286_fit",
            "description": "ISO 286-1 / ISO 286-2 Limits & Fits calculator: evaluates upper/lower limit deviations in um/mm for any hole (H7, G6, JS7, P7...) or shaft (g6, h6, k6, p6...) zone, or classifies a mating hole/shaft fit pair (Spielpassung / Uebergangspassung / Presspassung).",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "nominal_mm": { "type": "number", "description": "Nominal diameter in mm (0 < d <= 500; alias: nominal_dia_mm)" },
                    "nominal_dia_mm": { "type": "number", "description": "Alias for nominal_mm: nominal diameter in mm (0 < d <= 500)" },
                    "zone": { "type": "string", "description": "Single ISO 286 tolerance zone (e.g. 'H7', 'g6')" },
                    "hole_zone": { "type": "string", "description": "Hole tolerance zone (e.g. 'H7')" },
                    "shaft_zone": { "type": "string", "description": "Shaft tolerance zone (e.g. 'g6', 'k6', 'p6')" }
                }
            }
        }),
        json!({
            "name": "cad_diff_models",
            "description": "Deterministic 3D CAD Revision Diff: compares the current active PartDocument against another .hcad file or inline PartDocument JSON, reporting parametric feature/equation deltas plus exact rebuilt 3D B-Rep volume, mass, surface area, bounding-box, and topology diffs.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "compare_path": { "type": "string", "description": "Path to a saved .hcad revision file to diff against" },
                    "compare_doc": { "type": "object", "description": "Inline PartDocument JSON to diff against" }
                }
            }
        }),
        json!({
            "name": "cad_convert_sheet_metal",
            "description": "Converts the active 3D B-Rep solid (including imported STEP/IGES plates) into a parametric DIN 6935 SheetMetalPart in the active document by auto-detecting uniform wall thickness, base footprint, and through-holes, with optional 2D Laser-DXF / SVG export.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "name": { "type": "string" },
                    "dxf_out_path": { "type": "string", "description": "Optional sandbox-checked path to write the unfolded 2D Laser-DXF flat pattern (alias: export_dxf_path)" },
                    "export_dxf_path": { "type": "string", "description": "Alias for dxf_out_path: sandbox-checked output path for unfolded 2D Laser-DXF" },
                    "svg_out_path": { "type": "string", "description": "Optional sandbox-checked path to write the unfolded 2D SVG flat pattern (alias: export_svg_path)" },
                    "export_svg_path": { "type": "string", "description": "Alias for svg_out_path: sandbox-checked output path for unfolded 2D SVG" },
                    "dry_run": { "type": "boolean", "default": false },
                    "auto_rollback_on_error": { "type": "boolean", "default": true }
                }
            }
        }),
        json!({
            "name": "cad_plan_engineering_design",
            "description": "Deterministic mechanical engineering planner: validates design requirements (flange, shaft, bracket, housing, enclosure, or custom), flags missing or conflicting specifications, computes DIN/ISO engineering parameters (bolt circles, ISO 286 fits, DIN 6935 bend defaults, estimated mass/volume), and emits an ordered modeling plan plus a ready-to-use EngineeringSpec for cad_verify_engineering.",
            "inputSchema": {
                "type": "object",
                "required": ["part_name", "part_type"],
                "properties": {
                    "part_name": { "type": "string" },
                    "part_type": { "type": "string", "enum": ["flange", "shaft", "bracket", "housing", "enclosure", "custom"] },
                    "material": { "type": "string", "description": "Optional material alias (e.g. '42CrMo4', '6061', '304', 'Ti6Al4V')" },
                    "outer_dia_mm": { "type": "number" },
                    "bore_dia_mm": { "type": "number" },
                    "length_or_thickness_mm": { "type": "number" },
                    "width_mm": { "type": "number" },
                    "depth_mm": { "type": "number" },
                    "wall_thickness_mm": { "type": "number" },
                    "bolt_count": { "type": "integer" },
                    "bolt_circle_dia_mm": { "type": "number" },
                    "bolt_hole_dia_mm": { "type": "number" },
                    "fit_hole_zone": { "type": "string", "description": "Optional ISO 286 hole tolerance zone (e.g. 'H7')" },
                    "fit_shaft_zone": { "type": "string", "description": "Optional ISO 286 shaft tolerance zone (e.g. 'g6')" },
                    "max_mass_kg": { "type": "number" },
                    "axial_load_n": { "type": "number" },
                    "target_safety_factor": { "type": "number", "default": 1.5 }
                }
            }
        }),
        json!({
            "name": "cad_verify_engineering",
            "description": "Independent, deterministic engineering verification audit of the active PartDocument: rebuilds from scratch, computes SHA-256 content fingerprint, validates B-Rep topology & watertightness (zero slivers), audits tessellated mesh watertightness & volume fidelity, computes exact analytical inertia tensor, runs optional ISO 1940-1 dynamic rotor balancing & ISO 1101 PMI GD&T metrology, checks volume/mass/bounding-box tolerances, DFM wall/hole rules, optional STEP AP214 round-trip fidelity, ISO 286 fits, and optional static/thermal/buckling FEM acceptance criteria. Returns a PASS/WARN/FAIL certificate with remediation hints.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "spec": { "type": "object", "description": "Optional full EngineeringSpec JSON object (e.g. directly from cad_plan_engineering_design.verification_spec)" },
                    "target_volume_mm3": { "type": "number" },
                    "volume_tolerance_pct": { "type": "number", "default": 1.0 },
                    "min_volume_mm3": { "type": "number" },
                    "max_volume_mm3": { "type": "number" },
                    "min_mass_kg": { "type": "number" },
                    "max_mass_kg": { "type": "number" },
                    "expected_bbox_size_mm": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 },
                    "bbox_tolerance_mm": { "type": "number", "default": 0.5 },
                    "min_wall_thickness_mm": { "type": "number", "default": 1.0 },
                    "require_watertight_mesh": { "type": "boolean", "default": true, "description": "Require closed manifold tessellated mesh (zero boundary and non-manifold edges)" },
                    "max_mesh_volume_error_pct": { "type": "number", "default": 1.0, "description": "Maximum allowed percentage volume error between tessellated mesh and exact B-Rep solid" },
                    "balancing_rpm": { "type": "number", "description": "Optional spindle speed in RPM to evaluate ISO 1940-1 dynamic rotor balancing" },
                    "target_balancing_grade": { "type": "string", "enum": ["G0_4", "G1_0", "G2_5", "G6_3", "G16", "G40"], "default": "G2_5", "description": "Target ISO 1940-1 balance quality grade (also accepts 'G0.4', 'G1.0', 'G2.5', 'G6.3', 'G16', 'G40')" },
                    "verify_pmi_gdt": { "type": "boolean", "default": true, "description": "Audit all PMI ISO 1101 GD&T feature control frames against 3D B-Rep face metrology" },
                    "pmi_verification_scope": { "type": "string", "enum": ["model_and_drawing_annotations", "model_pmi_only_concept"], "default": "model_and_drawing_annotations", "description": "Controls handling of unverified DrawingOnly GD&T annotations alongside persistent 3D Model-PMI ('model_and_drawing_annotations' fail-closed demotes to NOT_VERIFIED; 'model_pmi_only_concept' keeps concept-only scope while still blocking drawing_release_allowed/release_allowed)" },
                    "verify_step_roundtrip": { "type": "boolean", "default": false },
                    "step_volume_tolerance_pct": { "type": "number", "default": 0.5 },
                    "iso286_fit": { "type": "object", "description": "{ nominal_dia_mm, hole_zone, shaft_zone, expected_fit_kind? }" },
                    "fem_static": { "type": "object", "description": "{ fixed_side? (bottom|top|left|right|back|front or BottomY|TopY|LeftX|RightX|BackZ|FrontZ), load_side?, force_n, min_safety_factor?, max_displacement_mm?, grid_resolution? }" },
                    "fem_thermal": { "type": "object", "description": "{ cold_side? (bottom|top|left|right|back|front or PascalCase), hot_side?, cold_temp_c, hot_temp_c, conductivity_w_mk?, max_allowed_heat_flux_w_m2?, grid_resolution? }" },
                    "fem_buckling": { "type": "object", "description": "{ fixed_side? (bottom|top|left|right|back|front or PascalCase), load_side?, force_n, min_critical_load_factor?, num_modes?, grid_resolution? }" },
                    "coupled_scenario": { "type": "object", "description": "Optional unified EngineeringScenario JSON synchronizing RPM, manufacturer_max_rpm, manufacturer_spec, delta_temp_k, draw force, cutting torque, min_wall, overhang, and target_max_tir_um across Clamping, B-Rep Wall Thickness, Campbell Rotordynamics, and 3D TIR Monte-Carlo" },
                    "build_evidence_graph": { "type": "boolean", "default": false, "description": "Build and attach the full EngineeringEvidenceGraph (SHA-256 per-node provenance, dependency DAG, ValidationLevel, UncertaintyBudget, ModelAssumptions, documented limitations & graph_certificate_sha256)" },
                    "validation_policy": { "type": "string", "enum": ["concept_design", "industrial_release", "safety_critical_production", "digital_twin_release"], "description": "Optional strict release validation policy evaluated on the EngineeringEvidenceGraph (auto-enables build_evidence_graph)" },
                    "physical_validations": {
                        "type": "array",
                        "description": "Optional list of calibrated physical test-rig records to attach to Evidence Graph nodes (append-only hash-chained history, never erases solver_verdict)",
                        "items": {
                            "type": "object",
                            "required": ["node_id", "test_report_ref", "passed_physical_test"],
                            "properties": {
                                "node_id": { "type": "string" },
                                "test_report_ref": { "type": "string" },
                                "passed_physical_test": { "type": "boolean" },
                                "measured_uncertainty": { "type": "number" },
                                "unit": { "type": "string" }
                            }
                        }
                    },
                    "hmac_key_id": { "type": "string", "description": "Optional key identifier for RFC 2104 HMAC-SHA256 certificate signing/verification when paired with hmac_secret_env" },
                    "hmac_secret_env": { "type": "string", "description": "Optional environment variable name holding the >=16-byte HMAC signing secret (secret is read from env and never echoed)" }
                }
            }
        }),
        json!({
            "name": "cad_tolerance_scan",
            "description": "360° elastic vs. rigid assembly tolerance sensitivity ('Angst-Toleranzen') scanner, automatic simulation defeaturing preview, single-part & multi-body CalculiX (.inp) nonlinear contact + bolt pretension FEM deck exporter with syntax validation, and live CalculiX (`ccx`) solver execution. Quantifies elastic averaging under draw force, cone bearing & wear work, bolted-joint lift-off ('Klaffen'), static overconstraint ('Doppelpassung') relief, and traffic-light cost-saving recommendations.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "mode": {
                        "type": "string",
                        "enum": ["scan", "defeature_preview", "export_calculix", "run_calculix", "full", "clamping_curve", "monte_carlo_3d"],
                        "default": "scan",
                        "description": "'scan' (360° Angst-Toleranzen sensitivity scan), 'defeature_preview', 'export_calculix', 'run_calculix', 'full', 'clamping_curve' (nonlinear clamping force RPM speed-curve + Lamé hollow workpiece crush + thermal shift), or 'monte_carlo_3d' (3D statistical TIR Monte-Carlo with sensitivity ranking)"
                    },
                    "workpiece_od_mm": { "type": "number", "description": "Clamped workpiece outer diameter in mm for mode='clamping_curve'" },
                    "workpiece_id_mm": { "type": "number", "default": 0.0, "description": "Optional hollow workpiece inner bore diameter in mm for Lamé collapse in mode='clamping_curve'" },
                    "workpiece_material": { "type": "string", "description": "Optional workpiece material alias (e.g. '6061', '42CrMo4') for mode='clamping_curve'" },
                    "cutting_torque_nm": { "type": "number", "default": 180.0, "description": "Peak cutting torque in Nm for mode='clamping_curve'" },
                    "delta_temp_c": { "type": "number", "default": 0.0, "description": "Operating temperature delta in K for differential thermal clamping shift in mode='clamping_curve'" },
                    "manufacturer_max_rpm": { "type": "number", "description": "Optional manufacturer nameplate maximum permissible chuck speed in RPM (strictly blocks PASS when exceeded)" },
                    "friction_uncertainty_pct": { "type": "number", "default": 15.0, "description": "Relative +/- uncertainty (%) on workpiece clamping friction coefficient mu_wp" },
                    "measured_rpm_force_n": { "type": "array", "items": { "type": "array", "items": { "type": "number" }, "minItems": 2, "maxItems": 2 }, "description": "Optional DIN 6386 measured [rpm, radial_force_n] data pairs to calibrate friction & centrifugal clamping model in mode='clamping_curve'" },
                    "max_rpm": { "type": "number", "default": 12000.0, "description": "Upper RPM sweep limit for mode='clamping_curve'" },
                    "assembly_path": { "type": "string", "description": "Optional sandbox-validated .hcasm assembly file path from which to infer geometry & bolt ring parameters (and export multi-body CalculiX decks)" },
                    "multi_body": { "type": "boolean", "default": true, "description": "When an assembly (assembly_path or active assembly) is present, export a full multi-body surface-to-surface CalculiX .inp deck (default: true; set false to force single-part export)" },
                    "run_solver": { "type": "boolean", "default": false, "description": "In mode='full', also execute the live CalculiX (ccx) solver after exporting and validating the .inp deck" },
                    "refresh_solver_probe": { "type": "boolean", "default": false, "description": "Force a fresh execution-verified CalculiX (ccx) minimal-solve probe instead of using cached content-fingerprinted probe status" },
                    "timeout_secs": { "type": "integer", "default": 120, "minimum": 10, "maximum": 300, "description": "Wall-clock timeout in seconds for live CalculiX (ccx) solver execution (clamped 10..300)" },
                    "axial_draw_force_n": { "type": "number", "default": 40000.0, "description": "Axial draw-tube clamping force in N" },
                    "spindle_rpm": { "type": "number", "default": 6000.0, "description": "Spindle rotation speed in RPM" },
                    "cone_half_angle_deg": { "type": "number", "default": 6.8428, "description": "Clamping cone half-angle in degrees" },
                    "cone_friction_mu": { "type": "number", "default": 0.12, "description": "Cone friction coefficient mu" },
                    "radial_cutting_force_n": { "type": "number", "default": 2500.0, "description": "Radial cutting load in N" },
                    "axial_cutting_force_n": { "type": "number", "default": 1200.0, "description": "Axial cutting load in N" },
                    "cutting_overhang_mm": { "type": "number", "default": 65.0, "description": "Workpiece cutting overhang from nose face in mm" },
                    "workpiece_dia_mm": { "type": "number", "default": 40.0, "description": "Clamped workpiece outer diameter in mm" },
                    "cone_contact_length_mm": { "type": "number", "default": 45.0, "description": "Axial clamping cone contact length in mm" },
                    "segment_mass_kg": { "type": "number", "default": 0.36, "description": "Individual clamping segment mass in kg for centrifugal loss" },
                    "segment_cg_radius_mm": { "type": "number", "default": 42.0, "description": "Clamping segment center-of-gravity radius in mm" },
                    "target_max_runout_um": { "type": "number", "default": 10.0, "description": "Target maximum P99 workpiece TIR runout in um" },
                    "max_allowed_gap_um": { "type": "number", "default": 5.0, "description": "Maximum allowed bolted flange joint gap opening ('Klaffen') in um" },
                    "sample_count": { "type": "integer", "default": 128, "minimum": 32, "maximum": 512, "description": "Halton quasi-Monte-Carlo sample count (clamped 32..512)" },
                    "custom_tolerances": {
                        "type": "array",
                        "description": "Optional custom list of ToleranceParameterSpec objects overriding the 6 default clamping-chuck tolerance specs",
                        "items": {
                            "type": "object",
                            "required": ["name", "category", "unit", "current_tol", "candidate_wider_tol", "current_machining_process", "candidate_machining_process", "estimated_cost_saving_pct"],
                            "properties": {
                                "name": { "type": "string" },
                                "category": { "type": "string", "enum": ["ConeAnglePairing", "EndstopFlatness", "PistonGuideClearance", "SegmentWallThickness", "ElastomerSlotWidth", "NonFunctionalPocket"] },
                                "unit": { "type": "string" },
                                "current_tol": { "type": "number" },
                                "candidate_wider_tol": { "type": "number" },
                                "current_machining_process": { "type": "string" },
                                "candidate_machining_process": { "type": "string" },
                                "estimated_cost_saving_pct": { "type": "number" }
                            }
                        }
                    },
                    "auto_defeature": { "type": "boolean", "default": true, "description": "Automatically suppress cosmetic engravings, threads, knurls, and small chamfers/fillets before CalculiX meshing" },
                    "suppress_engravings": { "type": "boolean", "default": true, "description": "Suppress TextEngrave features during auto-defeaturing" },
                    "suppress_threads": { "type": "boolean", "default": true, "description": "Suppress Thread/3D helical thread features during auto-defeaturing" },
                    "suppress_knurls": { "type": "boolean", "default": true, "description": "Suppress Knurl features during auto-defeaturing" },
                    "max_chamfer_fillet_mm": { "type": "number", "default": 1.5, "description": "Maximum non-functional chamfer/fillet size in mm suppressed during auto-defeaturing" },
                    "grid_resolution": { "type": "integer", "default": 8, "minimum": 4, "maximum": 20, "description": "3D tetrahedral mesh resolution for CalculiX .inp export (clamped 4..20)" },
                    "include_bolt_pretension": { "type": "boolean", "default": true, "description": "Include *PRE-TENSION SECTION cards in CalculiX .inp export" },
                    "include_contact_pair": { "type": "boolean", "default": true, "description": "Include nonlinear frictional *CONTACT PAIR in CalculiX .inp export" },
                    "include_centrifugal": { "type": "boolean", "default": true, "description": "Include *DLOAD CENTRIF rotational inertia load step in CalculiX .inp export" },
                    "output_path": { "type": "string", "description": "Sandbox-validated output .inp file path for CalculiX export (required for mode='export_calculix', optional for mode='run_calculix', 'full', or 'scan')" }
                }
            }
        }),
        json!({
            "name": "cad_openfoam_cfd",
            "description": "High-speed rotating chuck KSS coolant jet, annular flange gap leakage (Poiseuille h^3), and aerodynamic windage CFD analyzer, complete OpenFOAM (v2312 / OpenFOAM-11) steady-state simpleFoam + MRF + snappyHexMesh case exporter with binary STL geometry, and live OpenFOAM solver runner.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "mode": {
                        "type": "string",
                        "enum": ["analyze", "export_case", "run_solver"],
                        "default": "analyze",
                        "description": "'analyze' (instant KSS pipe flow, gap leakage & windage physics from active part geometry), 'export_case' (export full OpenFOAM case tree + binary STL to sandboxed output_dir), or 'run_solver' (export case & execute OpenFOAM Allrun when installed)"
                    },
                    "fluid": {
                        "type": "string",
                        "enum": ["emulsion", "oil", "air"],
                        "default": "emulsion",
                        "description": "Working fluid: 'emulsion' (5% CNC cooling emulsion), 'oil' (neat cutting oil), or 'air' (compressed air purge)"
                    },
                    "supply_pressure_bar": { "type": "number", "default": 40.0, "description": "KSS coolant supply pressure in bar" },
                    "spindle_rpm": { "type": "number", "default": 6000.0, "description": "Spindle rotational speed in RPM" },
                    "flush_bore_count": { "type": "integer", "minimum": 0, "maximum": 256, "description": "Override number of internal KSS flushing bores (validated against confirmed live passages for case export; 0 fails closed)" },
                    "flush_bore_dia_mm": { "type": "number", "description": "Override KSS flushing bore diameter in mm" },
                    "flush_bore_length_mm": { "type": "number", "description": "Override KSS flushing bore length in mm" },
                    "bore_roughness_um": { "type": "number", "default": 3.2, "description": "Internal KSS bore surface roughness Ra/epsilon in µm for Colebrook/Haaland friction factor" },
                    "confirmed_passage_face_ids": {
                        "type": "array",
                        "items": { "type": "integer", "minimum": 1 },
                        "description": "Explicit live 1-based B-Rep bore face IDs confirmed by the user as coolant passages (bolt/fastener holes are never auto-promoted)"
                    },
                    "confirmed_by": { "type": "string", "description": "Optional author/reviewer identifier recorded on user-confirmed coolant passage bindings" },
                    "expected_geometry_brep_sha256": { "type": "string", "description": "Optional expected canonical B-Rep SHA-256 of the live solid; fails closed before export/solve if geometry drifted" },
                    "joint_gap_um": { "type": "number", "default": 5.0, "description": "Bolted flange / clamping joint gap opening in micrometers" },
                    "gap_seal_length_mm": { "type": "number", "default": 18.0, "description": "Radial sealing land length along flange joint in mm" },
                    "case_name": { "type": "string", "description": "Optional OpenFOAM case / STL identifier" },
                    "domain_padding_factor": { "type": "number", "default": 1.6, "description": "CFD far-field bounding box padding factor (1.15..5.0)" },
                    "end_time_iters": { "type": "integer", "default": 300, "minimum": 10, "maximum": 50000, "description": "Steady-state SIMPLE solver iteration count" },
                    "auto_defeature": { "type": "boolean", "default": true, "description": "Suppress cosmetic engravings/threads before STL export" },
                    "timeout_secs": { "type": "integer", "default": 300, "minimum": 10, "maximum": 3600, "description": "Wall-clock timeout in seconds for mode='run_solver'" },
                    "output_dir": { "type": "string", "description": "Sandbox-validated target directory for OpenFOAM case tree export (required for mode='export_case', optional for mode='run_solver')" }
                }
            }
        }),
        json!({
            "name": "cad_optimize_part",
            "description": "Closed-loop parametric CAD part optimizer with full transactional safety (dry_run preview, auto_rollback_on_error, Undo history, Live-Sync publish): capture multi-physics engineering snapshots, insert empirically calibrated ISO 1940-1 dynamic balance holes, apply 360° Angst-Toleranzen PMI GD&T improvements, add symmetric KSS flushing channels, or tune material & global parameters with Before/After quantification.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "action": {
                        "type": "string",
                        "enum": ["snapshot", "auto_balance", "apply_tolerances", "add_kss_channels", "tune_parameters", "workholding_multifidelity"],
                        "default": "snapshot",
                        "description": "'snapshot' (quantified multi-physics scorecard without mutation), 'auto_balance' (closed-loop ISO 1940-1 balancing hole insertion), 'apply_tolerances' (apply GreenLoosen/RedOverconstrained 360° scan findings to doc.pmi_gdt), 'add_kss_channels' (insert symmetric KSS circular flushing hole pattern), 'tune_parameters' (update material and/or global parameters), or 'workholding_multifidelity' (3-stage multi-fidelity precision workholding screening + 3D B-Rep Engineering Evidence Graph verification)"
                    },
                    "workholding_requirements": { "type": "object", "description": "Optional WorkholdingRequirements JSON for action='workholding_multifidelity'" },
                    "commit_best_candidate": { "type": "boolean", "default": false, "description": "When true (and dry_run=false) in action='workholding_multifidelity', load the top Evidence-Graph-verified workholding chuck as the active PartDocument with Undo support" },
                    "operating_rpm": { "type": "number", "description": "Target operating speed in RPM for action='workholding_multifidelity'" },
                    "manufacturer_max_rpm": { "type": "number", "description": "Manufacturer nameplate max speed limit in RPM for action='workholding_multifidelity'" },
                    "max_runout_um": { "type": "number", "description": "Maximum permissible TIR runout in um for action='workholding_multifidelity'" },
                    "min_clamping_force_kn": { "type": "number", "description": "Minimum required radial clamping force in kN for action='workholding_multifidelity'" },
                    "min_wall_thickness_mm": { "type": "number", "description": "Minimum permissible wall thickness in mm for action='workholding_multifidelity'" },
                    "max_mass_kg": { "type": "number", "description": "Maximum permissible chuck body mass in kg for action='workholding_multifidelity'" },
                    "max_brep_finalists": { "type": "integer", "default": 3, "minimum": 1, "maximum": 6, "description": "Number of top Pareto finalists promoted to Stage-3 3D OCCT B-Rep + Evidence Graph verification" },
                    "dry_run": { "type": "boolean", "default": false, "description": "Evaluate optimization and return exact Before/After engineering scorecard without mutating the active document" },
                    "auto_rollback_on_error": { "type": "boolean", "default": true, "description": "Automatically roll back document if rebuilt part produces CAD errors (default: true)" },
                    "rpm": { "type": "number", "default": 6000.0, "description": "Operating spindle speed in RPM for ISO 1940-1 balancing & KSS windage evaluation" },
                    "axis": { "type": "string", "enum": ["X", "Y", "Z"], "default": "Y", "description": "Spin axis for ISO 1940-1 dynamic balancing" },
                    "target_grade": { "type": "string", "enum": ["G0_4", "G1_0", "G2_5", "G6_3", "G16", "G40"], "default": "G2_5", "description": "ISO 1940-1 target balance quality grade" },
                    "drill_from_top": { "type": "boolean", "default": false, "description": "Drill balance hole or KSS channels from top face (-Y) instead of bottom spindle face (+Y)" },
                    "max_hole_dia_mm": { "type": "number", "default": 16.0, "description": "Maximum allowed balancing hole diameter in mm (action='auto_balance')" },
                    "max_hole_depth_mm": { "type": "number", "default": 30.0, "description": "Maximum allowed balancing hole depth in mm (action='auto_balance')" },
                    "min_wall_margin_mm": { "type": "number", "default": 6.0, "description": "Minimum radial wall margin around balancing hole in mm (action='auto_balance')" },
                    "count": { "type": "integer", "default": 6, "minimum": 1, "maximum": 64, "description": "Number of symmetric KSS flushing bores (action='add_kss_channels')" },
                    "dia_mm": { "type": "number", "default": 5.0, "description": "KSS flushing bore diameter in mm (action='add_kss_channels')" },
                    "bcd_mm": { "type": "number", "description": "Bolt circle diameter in mm for KSS flushing bores (action='add_kss_channels'; auto-inferred when omitted)" },
                    "depth_mm": { "type": "number", "default": 25.0, "description": "KSS flushing bore depth in mm (action='add_kss_channels')" },
                    "material": { "type": "string", "description": "Target engineering material alias (e.g. '42CrMo4', '6061', 'Ti6Al4V') for action='tune_parameters'" },
                    "parameters": {
                        "type": "object",
                        "description": "Map of global parameter name -> finite numeric value for action='tune_parameters'",
                        "additionalProperties": { "type": "number" }
                    },
                    "assembly_path": { "type": "string", "description": "Optional sandbox-validated .hcasm file for action='apply_tolerances'" },
                    "axial_draw_force_n": { "type": "number", "description": "Optional axial draw force override in N for action='apply_tolerances'" },
                    "cone_half_angle_deg": { "type": "number", "description": "Optional clamping cone half-angle in degrees for action='apply_tolerances'" },
                    "cone_friction_mu": { "type": "number", "description": "Optional cone friction coefficient mu for action='apply_tolerances'" },
                    "radial_cutting_force_n": { "type": "number", "description": "Optional radial cutting force in N for action='apply_tolerances'" },
                    "axial_cutting_force_n": { "type": "number", "description": "Optional axial cutting force in N for action='apply_tolerances'" },
                    "cutting_overhang_mm": { "type": "number", "description": "Optional workpiece cutting overhang in mm for action='apply_tolerances'" },
                    "target_max_runout_um": { "type": "number", "description": "Optional target P99 TIR limit in um for action='apply_tolerances'" },
                    "max_allowed_gap_um": { "type": "number", "description": "Optional maximum allowed bolted-joint gap opening in um for action='apply_tolerances'" },
                    "sample_count": { "type": "integer", "default": 128, "minimum": 32, "maximum": 512, "description": "Halton QMC sample count for action='apply_tolerances'" },
                    "confirmed_spec_ids": { "type": "array", "items": { "type": "string" }, "description": "Explicit non-empty list of CAD-bound spec_ids confirmed for persistence in action='apply_tolerances' (omitting keeps apply_tolerances strictly read-only)" },
                    "plan_fingerprint_sha256": { "type": "string", "description": "Optional 64-char SHA-256 plan_fingerprint_sha256 from a prior read-only preview plan to bind confirmation strictly against the live B-Rep/document/PMI/policy state" }
                }
            }
        }),
    ])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mcp_e2e_agent_workflow_modeling_topology_rollback_render_and_step_export() {
        let mut srv = McpServer::default();

        // 1. Initialize handshake + tools/list
        let init = srv
            .handle_message(&json!({
                "jsonrpc": "2.0",
                "id": 1,
                "method": "initialize",
                "params": {}
            }))
            .expect("init reply");
        assert_eq!(init["result"]["protocolVersion"], MCP_PROTOCOL_VERSION);

        let list = srv
            .handle_message(&json!({
                "jsonrpc": "2.0",
                "id": 2,
                "method": "tools/list",
                "params": {}
            }))
            .expect("tools/list");
        assert_eq!(list["result"]["tools"].as_array().unwrap().len(), 36);

        // 2. Create new empty part
        let r = srv
            .handle_message(&json!({
                "jsonrpc": "2.0",
                "id": 3,
                "method": "tools/call",
                "params": {
                    "name": "cad_new_part",
                    "arguments": { "name": "AgentBracket", "material": "42CrMo4" }
                }
            }))
            .unwrap();
        assert_eq!(r["result"]["isError"], false);

        // 3. Add sketch on Top plane (60x40 rectangle)
        let r_sk = srv
            .handle_message(&json!({
                "jsonrpc": "2.0",
                "id": 4,
                "method": "tools/call",
                "params": {
                    "name": "cad_add_sketch",
                    "arguments": {
                        "name": "BaseSketch",
                        "plane": "top",
                        "entities": [
                            { "type": "rectangle", "cx": 0.0, "cy": 0.0, "width": 60.0, "height": 40.0 }
                        ]
                    }
                }
            }))
            .unwrap();
        assert_eq!(r_sk["result"]["isError"], false);
        let sk_payload: Value =
            serde_json::from_str(r_sk["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
        let sketch_id = sk_payload["feature_id"].as_u64().unwrap();

        // 4. Extrude boss 20 mm -> volume must be 60 * 40 * 20 = 48,000 mm^3
        let r_ext = srv
            .handle_message(&json!({
                "jsonrpc": "2.0",
                "id": 5,
                "method": "tools/call",
                "params": {
                    "name": "cad_add_feature",
                    "arguments": {
                        "type": "extrude_boss",
                        "name": "BasePlate",
                        "sketch_id": sketch_id,
                        "depth_mm": 20.0
                    }
                }
            }))
            .unwrap();
        assert_eq!(r_ext["result"]["isError"], false);
        let ext_payload: Value =
            serde_json::from_str(r_ext["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
        let vol = ext_payload["mass_properties"]["volume_mm3"]
            .as_f64()
            .unwrap();
        assert!(
            (vol - 48_000.0).abs() < 10.0,
            "expected 48000 mm^3, got {vol}"
        );

        // 5. Inspect topology: find top planar face (+Y normal)
        let r_topo = srv
            .handle_message(&json!({
                "jsonrpc": "2.0",
                "id": 6,
                "method": "tools/call",
                "params": {
                    "name": "cad_inspect_topology",
                    "arguments": {
                        "kind": "faces",
                        "planar_only": true,
                        "normal_hint": [0.0, 1.0, 0.0]
                    }
                }
            }))
            .unwrap();
        let topo_payload: Value =
            serde_json::from_str(r_topo["result"]["content"][0]["text"].as_str().unwrap()).unwrap();
        let top_face_id = topo_payload["faces"][0]["id"].as_u64().unwrap();

        // 6. Add ParallelToFace reference plane +10 mm above top face
        let r_rp = srv
            .handle_message(&json!({
                "jsonrpc": "2.0",
                "id": 7,
                "method": "tools/call",
                "params": {
                    "name": "cad_add_ref_plane",
                    "arguments": {
                        "name": "TopOffset10",
                        "mode": "parallel_to_face",
                        "face_id": top_face_id,
                        "offset_mm": 10.0
                    }
                }
            }))
            .unwrap();
        assert_eq!(r_rp["result"]["isError"], false);

        // 7. Dry-run a fillet (must NOT commit to document!)
        let feat_count_before = srv.session.doc.features.len();
        let r_dry = srv
            .handle_message(&json!({
                "jsonrpc": "2.0",
                "id": 8,
                "method": "tools/call",
                "params": {
                    "name": "cad_add_feature",
                    "arguments": {
                        "type": "fillet",
                        "radius_mm": 2.0,
                        "dry_run": true
                    }
                }
            }))
            .unwrap();
        assert_eq!(r_dry["result"]["isError"], false);
        assert_eq!(
            srv.session.doc.features.len(),
            feat_count_before,
            "dry_run must not mutate doc"
        );

        // 8. Auto-rollback safety: attempt invalid negative depth extrude -> must roll back & preserve solid!
        let r_bad = srv
            .handle_message(&json!({
                "jsonrpc": "2.0",
                "id": 9,
                "method": "tools/call",
                "params": {
                    "name": "cad_add_feature",
                    "arguments": {
                        "type": "extrude_boss",
                        "sketch_id": sketch_id,
                        "depth_mm": -5.0,
                        "auto_rollback_on_error": true
                    }
                }
            }))
            .unwrap();
        assert_eq!(r_bad["result"]["isError"], true);
        assert_eq!(
            srv.session.doc.features.len(),
            feat_count_before,
            "failed feature must auto-rollback without polluting feature tree"
        );
        assert!(srv.session.last_build.solid.is_some());

        // 9. Render visual quad PNG via MCP -> must return inline `image/png` block!
        let r_img = srv
            .handle_message(&json!({
                "jsonrpc": "2.0",
                "id": 10,
                "method": "tools/call",
                "params": {
                    "name": "cad_render_views",
                    "arguments": { "preset": "quad", "width": 480, "height": 360 }
                }
            }))
            .unwrap();
        assert_eq!(r_img["result"]["isError"], false);
        let content_arr = r_img["result"]["content"].as_array().unwrap();
        assert_eq!(
            content_arr.len(),
            2,
            "render must return text JSON + inline PNG image block"
        );
        assert_eq!(content_arr[1]["type"], "image");
        assert_eq!(content_arr[1]["mimeType"], "image/png");
        assert!(content_arr[1]["data"]
            .as_str()
            .unwrap()
            .starts_with("iVBORw0KGgo"));

        // 10. Export STEP file
        let step_path = std::env::temp_dir().join("hainbuch_mcp_e2e_bracket.step");
        let _ = std::fs::remove_file(&step_path);
        let r_exp = srv
            .handle_message(&json!({
                "jsonrpc": "2.0",
                "id": 11,
                "method": "tools/call",
                "params": {
                    "name": "cad_export",
                    "arguments": {
                        "format": "step",
                        "output_path": step_path.to_string_lossy()
                    }
                }
            }))
            .unwrap();
        assert_eq!(r_exp["result"]["isError"], false);
        assert!(step_path.exists());
        assert!(std::fs::metadata(&step_path).unwrap().len() > 200);
        let _ = std::fs::remove_file(&step_path);
    }

    fn call_json(srv: &mut McpServer, id: u64, name: &str, arguments: Value) -> (Value, Value) {
        let resp = srv
            .handle_message(&json!({
                "jsonrpc": "2.0",
                "id": id,
                "method": "tools/call",
                "params": { "name": name, "arguments": arguments }
            }))
            .expect("tool reply");
        let text = resp["result"]["content"][0]["text"]
            .as_str()
            .unwrap_or("{}");
        let payload: Value = serde_json::from_str(text).unwrap_or_else(|_| json!({}));
        (resp, payload)
    }

    #[test]
    fn mcp_e2e_wave1_tools_sketch_edit_measure_dfm_assembly_cam_drawing_and_annotated_render() {
        let mut srv = McpServer::default();

        // 1. Verify all 36 unique tools in tools/list
        let list = srv
            .handle_message(&json!({
                "jsonrpc": "2.0",
                "id": 1,
                "method": "tools/list",
                "params": {}
            }))
            .unwrap();
        let tools = list["result"]["tools"].as_array().unwrap();
        assert_eq!(tools.len(), 36);
        let names: std::collections::HashSet<&str> =
            tools.iter().map(|t| t["name"].as_str().unwrap()).collect();
        assert_eq!(names.len(), 36, "all 36 tool names must be unique");
        for expected in [
            "cad_edit_sketch",
            "cad_measure",
            "cad_dfm_check",
            "cad_assembly_run",
            "cad_cam_generate",
            "cad_drawing_annotate",
        ] {
            assert!(names.contains(expected), "missing tool {expected}");
        }

        // 2. Build a 50x40x20 plate, then use cad_edit_sketch to resize to 80x40x20 & test dry_run/rollback
        let (r, _) = call_json(
            &mut srv,
            2,
            "cad_new_part",
            json!({ "name": "Wave1Plate", "material": "6061" }),
        );
        assert_eq!(r["result"]["isError"], false);

        let (r, sk_p) = call_json(
            &mut srv,
            3,
            "cad_add_sketch",
            json!({
                "name": "MainSketch",
                "plane": "top",
                "entities": [
                    { "type": "rectangle", "cx": 0.0, "cy": 0.0, "width": 50.0, "height": 40.0 }
                ]
            }),
        );
        assert_eq!(r["result"]["isError"], false);
        let sk_id = sk_p["feature_id"].as_u64().unwrap();
        let rect_eid = sk_p["extra"]["entities"][0]["id"].as_u64().unwrap();

        let (r, ext_p) = call_json(
            &mut srv,
            4,
            "cad_add_feature",
            json!({ "type": "extrude_boss", "sketch_id": sk_id, "depth_mm": 20.0 }),
        );
        assert_eq!(r["result"]["isError"], false);
        assert!((ext_p["mass_properties"]["volume_mm3"].as_f64().unwrap() - 40_000.0).abs() < 10.0);

        // 2a. Dry-run sketch edit -> must NOT change committed volume
        let (r, dry_p) = call_json(
            &mut srv,
            5,
            "cad_edit_sketch",
            json!({
                "feature_id": sk_id,
                "set_rect_dims": { "entity_id": rect_eid, "width": 100.0, "height": 40.0 },
                "dry_run": true
            }),
        );
        assert_eq!(r["result"]["isError"], false);
        assert_eq!(dry_p["dry_run"], true);
        assert!((dry_p["mass_properties"]["volume_mm3"].as_f64().unwrap() - 80_000.0).abs() < 10.0);
        assert!((srv.session.last_build.mass_props.volume_mm3 - 40_000.0).abs() < 10.0);

        // 2b. Commit sketch edit: resize rect to 80x40 -> 80*40*20 = 64,000 mm^3
        let (r, edit_p) = call_json(
            &mut srv,
            6,
            "cad_edit_sketch",
            json!({
                "feature_id": sk_id,
                "set_rect_dims": { "entity_id": rect_eid, "width": 80.0, "height": 40.0 },
                "auto_infer_relations": true
            }),
        );
        assert_eq!(r["result"]["isError"], false);
        assert!(
            (edit_p["mass_properties"]["volume_mm3"].as_f64().unwrap() - 64_000.0).abs() < 10.0
        );

        // 2c. Invalid sketch edit (negative radius) -> must auto-rollback & preserve 64,000 mm^3 solid
        let (r, _) = call_json(
            &mut srv,
            7,
            "cad_edit_sketch",
            json!({
                "feature_id": sk_id,
                "add_entities": [{ "type": "circle", "cx": 0.0, "cy": 0.0, "radius": -5.0 }],
                "auto_rollback_on_error": true
            }),
        );
        assert_eq!(r["result"]["isError"], true);
        assert!((srv.session.last_build.mass_props.volume_mm3 - 64_000.0).abs() < 10.0);

        // 2d. Add a circle, resize it with set_circle_radius, then remove it with remove_entity_ids
        let (r, add_c) = call_json(
            &mut srv,
            8,
            "cad_edit_sketch",
            json!({
                "feature_id": sk_id,
                "add_entities": [{ "type": "circle", "cx": 0.0, "cy": 0.0, "radius": 8.0, "construction": true }]
            }),
        );
        assert_eq!(r["result"]["isError"], false);
        let circ_eid = add_c["extra"]["added_entities"][0]["id"].as_u64().unwrap();
        let (r, _) = call_json(
            &mut srv,
            9,
            "cad_edit_sketch",
            json!({
                "feature_id": sk_id,
                "set_circle_radius": { "entity_id": circ_eid, "radius": 12.0 }
            }),
        );
        assert_eq!(r["result"]["isError"], false);
        let (r, rem_p) = call_json(
            &mut srv,
            10,
            "cad_edit_sketch",
            json!({
                "feature_id": sk_id,
                "remove_entity_ids": [circ_eid]
            }),
        );
        assert_eq!(r["result"]["isError"], false);
        assert!(rem_p["extra"]["removed_entity_ids"]
            .as_array()
            .unwrap()
            .iter()
            .any(|v| v.as_u64() == Some(circ_eid)));

        // 3. cad_measure on parallel +Y and -Y faces (must measure exact 20.0 mm separation & 180 deg)
        let (_, top_f) = call_json(
            &mut srv,
            11,
            "cad_inspect_topology",
            json!({ "kind": "faces", "planar_only": true, "normal_hint": [0.0, 1.0, 0.0] }),
        );
        let (_, bot_f) = call_json(
            &mut srv,
            12,
            "cad_inspect_topology",
            json!({ "kind": "faces", "planar_only": true, "normal_hint": [0.0, -1.0, 0.0] }),
        );
        let fid_top = top_f["faces"][0]["id"].as_u64().unwrap();
        let fid_bot = bot_f["faces"][0]["id"].as_u64().unwrap();
        let (r, meas_p) = call_json(
            &mut srv,
            13,
            "cad_measure",
            json!({ "face_a": fid_top, "face_b": fid_bot }),
        );
        assert_eq!(r["result"]["isError"], false);
        assert_eq!(meas_p["are_parallel"], true);
        assert!(
            (meas_p["parallel_plane_distance_mm"].as_f64().unwrap() - 20.0).abs() < 0.05,
            "expected 20mm parallel plane distance, got {meas_p}"
        );
        assert!((meas_p["planar_normal_angle_deg"].as_f64().unwrap() - 180.0).abs() < 0.5);

        // 4. Switch to sample_flange to test cylindrical measure, DFM, CAM, annotated render & drawing annotate
        let (r, _) = call_json(
            &mut srv,
            14,
            "cad_new_part",
            json!({ "template": "sample_flange" }),
        );
        assert_eq!(r["result"]["isError"], false);

        // 4a. Measure two cylindrical faces (bore + outer cylinder)
        let (_, cyl_topo) = call_json(
            &mut srv,
            15,
            "cad_inspect_topology",
            json!({ "kind": "faces", "cylindrical_only": true }),
        );
        let cyl_faces = cyl_topo["faces"].as_array().unwrap();
        assert!(cyl_faces.len() >= 2);
        let (r, cyl_meas) = call_json(
            &mut srv,
            16,
            "cad_measure",
            json!({
                "face_a": cyl_faces[0]["id"],
                "face_b": cyl_faces[1]["id"]
            }),
        );
        assert_eq!(r["result"]["isError"], false);
        assert!(cyl_meas["face_a"]["diameter_mm"].as_f64().unwrap() > 0.0);
        assert!(cyl_meas["axis_separation_mm"].as_f64().is_some());

        // 4b. cad_dfm_check
        let (r, dfm_p) = call_json(&mut srv, 17, "cad_dfm_check", json!({}));
        assert_eq!(r["result"]["isError"], false);
        assert!(dfm_p["buy_to_fly_stock_ratio"].as_f64().unwrap() > 1.0);
        assert!(dfm_p["mass_grams"].as_f64().unwrap() > 100.0);
        assert!(dfm_p["detected_bore_count"].as_u64().unwrap() >= 1);
        assert!(dfm_p["recommendations"].is_array());

        // 4c. cad_render_views(annotate_ids=true, ssaa=true)
        let (r, ren_p) = call_json(
            &mut srv,
            18,
            "cad_render_views",
            json!({
                "preset": "iso",
                "width": 480,
                "height": 360,
                "ssaa": true,
                "annotate_ids": true
            }),
        );
        assert_eq!(r["result"]["isError"], false);
        assert_eq!(ren_p["annotate_ids"], true);
        assert_eq!(ren_p["ssaa"], true);
        let png_len = ren_p["png_bytes"].as_u64().unwrap() as usize;
        assert!(
            png_len * 4 < 480 * 360 * 3,
            "compressed PNG should be >=4x smaller than raw RGB, got {png_len}"
        );
        let content_arr = r["result"]["content"].as_array().unwrap();
        assert_eq!(content_arr.len(), 2);
        assert!(content_arr[1]["data"]
            .as_str()
            .unwrap()
            .starts_with("iVBORw0KGgo"));

        // 4d. cad_cam_generate (Siemens 840D + write to file)
        let nc_path = std::env::temp_dir().join("hainbuch_mcp_e2e_flange.mpf");
        let _ = std::fs::remove_file(&nc_path);
        let (r, cam_p) = call_json(
            &mut srv,
            19,
            "cad_cam_generate",
            json!({
                "controller": "siemens_840d",
                "output_path": nc_path.to_string_lossy()
            }),
        );
        assert_eq!(r["result"]["isError"], false);
        assert_eq!(cam_p["is_unverified_draft"], true);
        assert!(cam_p["estimated_cycle_time_min"].as_f64().unwrap() > 0.0);
        assert!(!cam_p["operations"].as_array().unwrap().is_empty());
        assert!(nc_path.exists());
        let nc_text = std::fs::read_to_string(&nc_path).unwrap();
        assert!(nc_text.contains("G54") && nc_text.contains("M30"));
        let _ = std::fs::remove_file(&nc_path);

        // 4e. cad_drawing_annotate + cad_generate_drawing
        let (r, ann_p) = call_json(
            &mut srv,
            20,
            "cad_drawing_annotate",
            json!({
                "title": "Flansch DN110 Fertigung",
                "part_number": "HB-1001-REV-B",
                "revision": "B",
                "manual_dimensions": [
                    {
                        "kind": "diameter",
                        "x1_mm": 40.0,
                        "y1_mm": 60.0,
                        "x2_mm": 120.0,
                        "y2_mm": 60.0,
                        "value_text": "110.0",
                        "tolerance_fit": "h6"
                    }
                ],
                "datum_tags": [
                    { "letter": "A", "x_mm": 80.0, "y_mm": 140.0 }
                ],
                "gdt_callouts": [
                    { "symbol": "runout", "tolerance_mm": 0.01, "datum": "A", "note": "Spannkegel" }
                ]
            }),
        );
        assert_eq!(r["result"]["isError"], false);
        assert_eq!(ann_p["manual_dimensions_count"], 1);
        assert_eq!(ann_p["datum_tags_count"], 1);
        assert_eq!(ann_p["gdt_callouts_count"], 1);
        assert_eq!(ann_p["is_draft_unapproved"], true);
        assert_eq!(
            ann_p["drawing_fingerprint_sha256"].as_str().unwrap().len(),
            64
        );

        let svg_path = std::env::temp_dir().join("hainbuch_mcp_e2e_annotated.svg");
        let _ = std::fs::remove_file(&svg_path);
        let (r, drw_p) = call_json(
            &mut srv,
            21,
            "cad_generate_drawing",
            json!({
                "format": "svg",
                "output_path": svg_path.to_string_lossy()
            }),
        );
        assert_eq!(r["result"]["isError"], false);
        assert_eq!(drw_p["manual_dimensions_count"], 1);
        assert_eq!(drw_p["datum_tags_count"], 1);
        assert_eq!(drw_p["gdt_callouts_count"], 1);
        assert!(svg_path.exists());
        let _ = std::fs::remove_file(&svg_path);

        // 5. cad_assembly_run (sample_chuck + save .hcasm + export compound STEP)
        let hcasm_path = std::env::temp_dir().join("hainbuch_mcp_e2e_chuck.hcasm");
        let asm_step_path = std::env::temp_dir().join("hainbuch_mcp_e2e_chuck.step");
        let _ = std::fs::remove_file(&hcasm_path);
        let _ = std::fs::remove_file(&asm_step_path);
        let (r, asm_p) = call_json(
            &mut srv,
            22,
            "cad_assembly_run",
            json!({
                "mode": "sample_chuck",
                "save_path": hcasm_path.to_string_lossy(),
                "export_step_path": asm_step_path.to_string_lossy()
            }),
        );
        assert_eq!(r["result"]["isError"], false);
        assert_eq!(asm_p["component_count"], 4);
        assert_eq!(asm_p["collision_count"], 0);
        assert!(asm_p["total_mass_grams"].as_f64().unwrap() > 1000.0);
        assert!(!asm_p["bom"].as_array().unwrap().is_empty());
        assert!(hcasm_path.exists());
        assert!(asm_step_path.exists());
        let _ = std::fs::remove_file(&hcasm_path);
        let _ = std::fs::remove_file(&asm_step_path);

        // 5b. Custom 2-part assembly with Concentric + Distance mates
        let (r, custom_asm) = call_json(
            &mut srv,
            23,
            "cad_assembly_run",
            json!({
                "mode": "custom",
                "name": "CustomBoxCylinder",
                "components": [
                    { "name": "BasePlate", "source": "box", "size_mm": [60.0, 15.0, 60.0], "fixed": true },
                    { "name": "TopPin", "source": "cylinder", "diameter_mm": 20.0, "height_mm": 30.0, "translation_mm": [10.0, 25.0, -5.0], "fixed": false }
                ],
                "mates": [
                    { "name": "AlignAxis", "comp_a": 1, "comp_b": 2, "type": "concentric", "axis": "y" },
                    { "name": "SeatHeight", "comp_a": 1, "comp_b": 2, "type": "distance", "axis": "y", "distance_mm": 16.0 }
                ]
            }),
        );
        assert_eq!(r["result"]["isError"], false);
        assert_eq!(custom_asm["component_count"], 2);
        assert_eq!(custom_asm["collision_count"], 0);
        assert!(custom_asm["mate_residual_mm"].as_f64().unwrap() < 0.05);

        // 6. Test Heidenhain & Fanuc CAM controllers as well
        for ctrl in ["fanuc", "heidenhain"] {
            let (r, c_p) = call_json(
                &mut srv,
                24,
                "cad_cam_generate",
                json!({ "controller": ctrl, "include_gcode_preview": true }),
            );
            assert_eq!(r["result"]["isError"], false, "CAM failed for {ctrl}");
            assert_eq!(c_p["is_unverified_draft"], true);
            assert!(c_p["gcode_lines"].as_u64().unwrap() > 10);
        }
    }

    #[test]
    fn mcp_e2e_wave3_revolve_cut_sweep_profile_and_fem_tet10_face_bcs() {
        let mut srv = McpServer::default();

        // 1. RevolveCut: create solid cylinder (R=30, H=40) then cut an inner annular groove via revolve_cut
        let (r, _) = call_json(
            &mut srv,
            1,
            "cad_new_part",
            json!({ "name": "RevolveCutTest", "material": "42CrMo4" }),
        );
        assert_eq!(r["result"]["isError"], false);

        let (r, sk1) = call_json(
            &mut srv,
            2,
            "cad_add_sketch",
            json!({
                "name": "BaseCyl",
                "plane": "top",
                "entities": [{ "type": "circle", "cx": 0.0, "cy": 0.0, "radius": 30.0 }]
            }),
        );
        assert_eq!(r["result"]["isError"], false);
        let sk1_id = sk1["feature_id"].as_u64().unwrap();

        let (r, ext) = call_json(
            &mut srv,
            3,
            "cad_add_feature",
            json!({ "type": "extrude_boss", "sketch_id": sk1_id, "depth_mm": 40.0 }),
        );
        assert_eq!(r["result"]["isError"], false);
        let vol_before_cut = ext["mass_properties"]["volume_mm3"].as_f64().unwrap();

        let (r, sk_cut) = call_json(
            &mut srv,
            4,
            "cad_add_sketch",
            json!({
                "name": "GrooveProfile",
                "plane": "front",
                "entities": [
                    { "type": "rectangle", "cx": 27.0, "cy": 20.0, "width": 10.0, "height": 8.0 }
                ]
            }),
        );
        assert_eq!(r["result"]["isError"], false);
        let sk_cut_id = sk_cut["feature_id"].as_u64().unwrap();

        let (r, rc_p) = call_json(
            &mut srv,
            5,
            "cad_add_feature",
            json!({
                "type": "revolve_cut",
                "name": "OuterGroove",
                "sketch_id": sk_cut_id,
                "angle_deg": 360.0
            }),
        );
        assert_eq!(r["result"]["isError"], false, "revolve_cut failed: {rc_p}");
        let rc_fid = rc_p["feature_id"].as_u64().unwrap();
        let vol_after_360 = rc_p["mass_properties"]["volume_mm3"].as_f64().unwrap();
        assert!(
            vol_after_360 < vol_before_cut - 1000.0,
            "revolve_cut must reduce solid volume ({vol_after_360} vs {vol_before_cut})"
        );

        // Edit revolve_cut angle_deg to 180.0 -> volume should increase back halfway
        let (r, rc_edit) = call_json(
            &mut srv,
            6,
            "cad_edit_feature",
            json!({
                "feature_id": rc_fid,
                "action": "set_fields",
                "fields": { "angle_deg": 180.0 }
            }),
        );
        assert_eq!(
            r["result"]["isError"], false,
            "edit revolve_cut failed: {rc_edit}"
        );
        let vol_after_180 = rc_edit["mass_properties"]["volume_mm3"].as_f64().unwrap();
        assert!(
            vol_after_180 > vol_after_360 + 500.0 && vol_after_180 < vol_before_cut - 500.0,
            "180-deg revolve_cut volume {vol_after_180} should be between {vol_after_360} and {vol_before_cut}"
        );

        // 2. SweepProfile: create fresh part and sweep a 10x10 square profile along a 3D spine
        let (r, _) = call_json(
            &mut srv,
            7,
            "cad_new_part",
            json!({ "name": "SweepProfileTest", "material": "6061" }),
        );
        assert_eq!(r["result"]["isError"], false);

        let (r, sk_sw) = call_json(
            &mut srv,
            8,
            "cad_add_sketch",
            json!({
                "name": "SquareSec",
                "plane": "top",
                "entities": [{ "type": "rectangle", "cx": 0.0, "cy": 0.0, "width": 10.0, "height": 10.0 }]
            }),
        );
        assert_eq!(r["result"]["isError"], false);
        let sk_sw_id = sk_sw["feature_id"].as_u64().unwrap();

        let (r, sw_p) = call_json(
            &mut srv,
            9,
            "cad_add_feature",
            json!({
                "type": "sweep_profile",
                "name": "RailSweep",
                "sketch_id": sk_sw_id,
                "spine_points": [[0.0, 0.0, 0.0], [0.0, 40.0, 0.0], [30.0, 60.0, 0.0]],
                "cut": false
            }),
        );
        assert_eq!(
            r["result"]["isError"], false,
            "sweep_profile failed: {sw_p}"
        );
        let sw_fid = sw_p["feature_id"].as_u64().unwrap();
        let sw_vol = sw_p["mass_properties"]["volume_mm3"].as_f64().unwrap();
        assert!(
            sw_vol > 5000.0,
            "expected solid sweep volume > 5000 mm^3, got {sw_vol}"
        );

        // Edit sweep_profile spine_points to make it longer
        let (r, sw_edit) = call_json(
            &mut srv,
            10,
            "cad_edit_feature",
            json!({
                "feature_id": sw_fid,
                "action": "set_fields",
                "fields": {
                    "spine_points": [[0.0, 0.0, 0.0], [0.0, 60.0, 0.0], [40.0, 90.0, 0.0]]
                }
            }),
        );
        assert_eq!(
            r["result"]["isError"], false,
            "edit sweep_profile failed: {sw_edit}"
        );
        let sw_vol2 = sw_edit["mass_properties"]["volume_mm3"].as_f64().unwrap();
        assert!(
            sw_vol2 > sw_vol + 1000.0,
            "longer spine must increase volume ({sw_vol2} vs {sw_vol})"
        );

        // 3. FEM with explicit B-Rep face BCs (fixed_face_ids & load_face_ids) + Tet10 mesher routing
        let (r, _) = call_json(
            &mut srv,
            11,
            "cad_new_part",
            json!({ "name": "FemBlock", "material": "42CrMo4" }),
        );
        assert_eq!(r["result"]["isError"], false);
        let (_, sk_b) = call_json(
            &mut srv,
            12,
            "cad_add_sketch",
            json!({
                "plane": "top",
                "entities": [{ "type": "rectangle", "cx": 0.0, "cy": 0.0, "width": 40.0, "height": 20.0 }]
            }),
        );
        let (_, _) = call_json(
            &mut srv,
            13,
            "cad_add_feature",
            json!({ "type": "extrude_boss", "sketch_id": sk_b["feature_id"], "depth_mm": 20.0 }),
        );
        let (_, bot_f) = call_json(
            &mut srv,
            14,
            "cad_inspect_topology",
            json!({ "kind": "faces", "planar_only": true, "normal_hint": [0.0, -1.0, 0.0] }),
        );
        let (_, top_f) = call_json(
            &mut srv,
            15,
            "cad_inspect_topology",
            json!({ "kind": "faces", "planar_only": true, "normal_hint": [0.0, 1.0, 0.0] }),
        );
        let fid_bot = bot_f["faces"][0]["id"].as_u64().unwrap();
        let fid_top = top_f["faces"][0]["id"].as_u64().unwrap();

        let (r, fem_hex) = call_json(
            &mut srv,
            16,
            "cad_run_fem",
            json!({
                "mesher": "hex8",
                "grid_resolution": 6,
                "fixed_face_ids": [fid_bot],
                "load_face_ids": [fid_top],
                "force_n": [0.0, -2000.0, 0.0]
            }),
        );
        assert_eq!(r["result"]["isError"], false);
        assert_eq!(fem_hex["ok"], true, "Hex8 face-BC FEM failed: {fem_hex}");
        assert_eq!(fem_hex["fixed_face_ids"], json!([fid_bot]));
        assert_eq!(fem_hex["load_face_ids"], json!([fid_top]));
        assert!(fem_hex["max_von_mises_mpa"].as_f64().unwrap() > 0.0);

        // Also test tet10 mesher routing (succeeds with Tet10 when Gmsh is installed, or reports MeshingFailed cleanly)
        let (r, fem_t10) = call_json(
            &mut srv,
            17,
            "cad_run_fem",
            json!({
                "mesher": "tet10",
                "grid_resolution": 6,
                "fixed_face_ids": [fid_bot],
                "load_face_ids": [fid_top],
                "force_n": [0.0, -2000.0, 0.0]
            }),
        );
        assert_eq!(r["result"]["isError"], false);
        let status_str = fem_t10["status"].as_str().unwrap_or("");
        assert!(
            status_str == "Valid" || status_str == "MeshingFailed",
            "unexpected tet10 FEM status: {fem_t10}"
        );
        if status_str == "Valid" {
            assert!(
                fem_t10["mesher_used"]
                    .as_str()
                    .unwrap_or("")
                    .contains("Tet10"),
                "expected Tet10 mesher label, got: {fem_t10}"
            );
        }
    }

    #[test]
    fn mcp_live_sync_publishes_mutations_and_pulls_gui_edits() {
        let dir = std::env::temp_dir().join(format!(
            "hainbuch_mcp_sync_test_{}_{}",
            std::process::id(),
            live_sync::now_unix_ms()
        ));
        let sync_path = dir.join("live_sync.json");

        // 1. Simulate GUI already open with sample flange
        let gui_doc = hainbuch_core::PartDocument::sample_hainbuch_flange();
        let gui_seq = live_sync::publish_to(
            &sync_path,
            LiveSyncSource::Gui,
            "gui_init",
            true,
            &gui_doc,
            0,
        )
        .expect("gui publish");
        assert_eq!(gui_seq, 1);

        // 2. MCP starts with live sync enabled -> adopts GUI document automatically
        let mut srv = McpServer::default().with_live_sync(sync_path.clone(), true);
        let (_, st) = call_json(&mut srv, 1, "cad_get_state", json!({}));
        assert_eq!(st["part_name"], gui_doc.name);

        // 3. Dry-run mutation must NOT publish to live_sync.json
        let (_, dry) = call_json(
            &mut srv,
            2,
            "cad_set_parameter",
            json!({ "name": "TestDry", "expression": "42", "dry_run": true }),
        );
        assert_eq!(dry["dry_run"], true);
        assert_eq!(live_sync::read_from(&sync_path).unwrap().seq, 1);

        // 4. Committed MCP mutation publishes to live_sync.json with source=mcp
        let (r_new, _) = call_json(
            &mut srv,
            3,
            "cad_new_part",
            json!({ "name": "LiveMcpBlock", "material": "6061" }),
        );
        assert_eq!(r_new["result"]["isError"], false);
        let env_after_mcp = live_sync::read_from(&sync_path).expect("env after mcp");
        assert_eq!(env_after_mcp.source, LiveSyncSource::Mcp);
        assert_eq!(env_after_mcp.seq, 2);
        assert!(env_after_mcp.fit_camera);
        assert_eq!(env_after_mcp.doc.name, "LiveMcpBlock");

        // 5. Subsequent GUI edit is pulled automatically before next MCP read
        let mut edited_in_gui = env_after_mcp.doc.clone();
        edited_in_gui.name = "RenamedInMacApp".into();
        let seq3 = live_sync::publish_to(
            &sync_path,
            LiveSyncSource::Gui,
            "gui_edit",
            false,
            &edited_in_gui,
            env_after_mcp.seq,
        )
        .expect("gui edit publish");
        assert_eq!(seq3, 3);

        let (_, st2) = call_json(&mut srv, 4, "cad_get_state", json!({}));
        assert_eq!(st2["part_name"], "RenamedInMacApp");

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn mcp_e2e_auto_m8_thread_recognition_and_3d_thread_knurl_groove() {
        let mut srv = McpServer::default();

        // Part A: 30x30x30 block with horizontal Ø6.8 mm Z-axis bore -> auto-recognizes M8
        let (r, _) = call_json(
            &mut srv,
            1,
            "cad_new_part",
            json!({ "name": "M8Block", "material": "42CrMo4" }),
        );
        assert_eq!(r["result"]["isError"], false);

        let (r, sk) = call_json(
            &mut srv,
            2,
            "cad_add_sketch",
            json!({
                "name": "BlockSk",
                "plane": "front",
                "entities": [{ "type": "rectangle", "cx": 0.0, "cy": 0.0, "width": 30.0, "height": 30.0 }]
            }),
        );
        assert_eq!(r["result"]["isError"], false);
        let sk_id = sk["feature_id"].as_u64().unwrap();

        let (r, _) = call_json(
            &mut srv,
            3,
            "cad_add_feature",
            json!({
                "type": "extrude_boss",
                "name": "Block30",
                "sketch_id": sk_id,
                "depth_mm": 30.0,
                "symmetric": true
            }),
        );
        assert_eq!(r["result"]["isError"], false);

        let (r, _) = call_json(
            &mut srv,
            4,
            "cad_add_feature",
            json!({
                "type": "hole_wizard",
                "name": "HorizontalM8Core",
                "plane": "front",
                "x_mm": 0.0,
                "y_mm": 0.0,
                "diameter_mm": 6.8,
                "through_all": true
            }),
        );
        assert_eq!(r["result"]["isError"], false);

        // Verify cad_get_state, cad_inspect_topology, and cad_dfm_check all report M8!
        let (_, st) = call_json(&mut srv, 5, "cad_get_state", json!({}));
        let threads = st["detected_threads"]
            .as_array()
            .expect("detected_threads array");
        let m8 = threads
            .iter()
            .find(|t| t["designation"] == "M8" && t["is_internal"] == true)
            .expect("horizontal Ø6.8 bore must auto-recognize as internal M8");
        assert!((m8["pitch_mm"].as_f64().unwrap() - 1.25).abs() < 1e-6);
        let bore_face_id = m8["face_id"].as_u64().unwrap();
        assert!(bore_face_id > 0);

        let (_, topo) = call_json(
            &mut srv,
            6,
            "cad_inspect_topology",
            json!({ "kind": "faces", "cylindrical_only": true }),
        );
        assert!(topo["detected_threads"]
            .as_array()
            .unwrap()
            .iter()
            .any(|t| t["designation"] == "M8"));

        let (_, dfm) = call_json(&mut srv, 7, "cad_dfm_check", json!({}));
        assert!(dfm["detected_threads"]
            .as_array()
            .unwrap()
            .iter()
            .any(|t| t["designation"] == "M8"));

        // Add explicit 3D internal M8 thread on the bore face via cad_add_feature
        let (r_ith, ith) = call_json(
            &mut srv,
            8,
            "cad_add_feature",
            json!({
                "type": "thread",
                "name": "Innengewinde_M8_3D",
                "face_id": bore_face_id,
                "designation": "M8",
                "length_mm": 12.0,
                "is_internal": true,
                "modeled_3d": true
            }),
        );
        assert_eq!(
            r_ith["result"]["isError"], false,
            "internal 3D thread failed: {ith}"
        );
        assert_eq!(ith["mass_properties"]["has_solid"], true);

        // Part B: External Ø8 mm stud with explicit 3D external M8 thread
        let (r, _) = call_json(&mut srv, 9, "cad_new_part", json!({ "name": "M8Stud" }));
        assert_eq!(r["result"]["isError"], false);
        let (_, sk_stud) = call_json(
            &mut srv,
            10,
            "cad_add_sketch",
            json!({
                "plane": "front",
                "entities": [{ "type": "circle", "cx": 0.0, "cy": 0.0, "radius": 4.0 }]
            }),
        );
        let (r, _) = call_json(
            &mut srv,
            11,
            "cad_add_feature",
            json!({
                "type": "extrude_boss",
                "sketch_id": sk_stud["feature_id"],
                "depth_mm": 16.0
            }),
        );
        assert_eq!(r["result"]["isError"], false);
        let (_, topo_stud) = call_json(
            &mut srv,
            12,
            "cad_inspect_topology",
            json!({ "kind": "faces", "cylindrical_only": true }),
        );
        let stud_fid = topo_stud["faces"][0]["id"].as_u64().unwrap();
        let (r_eth, eth) = call_json(
            &mut srv,
            13,
            "cad_add_feature",
            json!({
                "type": "thread",
                "name": "Aussengewinde_M8_3D",
                "face_id": stud_fid,
                "designation": "M8",
                "length_mm": 10.0,
                "is_internal": false,
                "modeled_3d": true
            }),
        );
        assert_eq!(
            r_eth["result"]["isError"], false,
            "external 3D thread failed: {eth}"
        );
        assert_eq!(eth["mass_properties"]["has_solid"], true);

        // Part C: Ø20 mm shaft with DIN 82 RGE 3D knurl + revolved groove
        let (r, _) = call_json(
            &mut srv,
            14,
            "cad_new_part",
            json!({ "name": "KnurlGrooveShaft" }),
        );
        assert_eq!(r["result"]["isError"], false);
        let (_, sk_sh) = call_json(
            &mut srv,
            15,
            "cad_add_sketch",
            json!({
                "plane": "front",
                "entities": [{ "type": "circle", "cx": 0.0, "cy": 0.0, "radius": 10.0 }]
            }),
        );
        let (r, _) = call_json(
            &mut srv,
            16,
            "cad_add_feature",
            json!({
                "type": "extrude_boss",
                "sketch_id": sk_sh["feature_id"],
                "depth_mm": 30.0
            }),
        );
        assert_eq!(r["result"]["isError"], false);
        let (_, topo_sh) = call_json(
            &mut srv,
            17,
            "cad_inspect_topology",
            json!({ "kind": "faces", "cylindrical_only": true }),
        );
        let sh_fid = topo_sh["faces"][0]["id"].as_u64().unwrap();
        let (r_kn, kn) = call_json(
            &mut srv,
            18,
            "cad_add_feature",
            json!({
                "type": "knurl",
                "name": "Raendel_RGE",
                "face_id": sh_fid,
                "pattern": "RGE",
                "pitch_mm": 1.0,
                "length_mm": 12.0,
                "offset_mm": 2.0,
                "depth_mm": 0.35,
                "modeled_3d": true
            }),
        );
        assert_eq!(r_kn["result"]["isError"], false, "knurl failed: {kn}");
        assert_eq!(kn["mass_properties"]["has_solid"], true);

        let (_, topo_after_knurl) = call_json(
            &mut srv,
            19,
            "cad_inspect_topology",
            json!({ "kind": "faces", "cylindrical_only": true }),
        );
        let gr_fid = topo_after_knurl["faces"]
            .as_array()
            .unwrap()
            .iter()
            .find(|f| f["is_internal"] == false && f["radius_mm"].as_f64().unwrap_or(0.0) > 9.5)
            .expect("remaining shaft cylinder after knurl")["id"]
            .as_u64()
            .unwrap();

        let (r_gr, gr) = call_json(
            &mut srv,
            20,
            "cad_add_feature",
            json!({
                "type": "groove",
                "name": "Freistich_DIN76",
                "face_id": gr_fid,
                "offset_mm": 0.0,
                "width_mm": 3.0,
                "depth_mm": 1.5
            }),
        );
        assert_eq!(r_gr["result"]["isError"], false, "groove failed: {gr}");
        assert_eq!(gr["mass_properties"]["has_solid"], true);

        let (_, st_sh) = call_json(&mut srv, 21, "cad_get_state", json!({}));
        let knurls = st_sh["detected_knurls"]
            .as_array()
            .expect("detected_knurls array");
        assert_eq!(knurls.len(), 1);
        assert_eq!(knurls[0]["callout"], "RGE 1,0 DIN 82");
    }

    #[test]
    fn mcp_live_sync_publishes_assembly_and_switches_back_to_part() {
        let dir = std::env::temp_dir().join(format!(
            "hainbuch_mcp_asm_sync_{}_{}",
            std::process::id(),
            live_sync::now_unix_ms()
        ));
        let path = dir.join("live_sync.json");

        let mut srv = McpServer::default().with_live_sync(path.clone(), false);
        let init_env = live_sync::read_from(&path).expect("initial preload envelope");
        assert!(init_env.assembly.is_none());

        // 1. cad_assembly_run publishes assembly payload with component colors
        let r_asm = srv
            .handle_message(&json!({
                "jsonrpc": "2.0",
                "id": 100,
                "method": "tools/call",
                "params": {
                    "name": "cad_assembly_run",
                    "arguments": { "mode": "sample_chuck", "exploded_factor": 0.25 }
                }
            }))
            .expect("assembly reply");
        assert_eq!(r_asm["result"]["isError"], false);

        let asm_env = live_sync::read_from(&path).expect("assembly live_sync envelope");
        assert!(asm_env.seq > init_env.seq);
        assert_eq!(asm_env.event, "cad_assembly_run:sample_chuck");
        let asm = asm_env.assembly.expect("expected assembly in live_sync");
        assert!(!asm.components.is_empty());
        assert!((asm.exploded_factor - 0.25).abs() < 1e-9);

        // 2. cad_new_part switches live_sync back to Part mode (assembly: None)
        let r_part = srv
            .handle_message(&json!({
                "jsonrpc": "2.0",
                "id": 101,
                "method": "tools/call",
                "params": {
                    "name": "cad_new_part",
                    "arguments": { "name": "BackToPart", "material": "6061" }
                }
            }))
            .expect("new_part reply");
        assert_eq!(r_part["result"]["isError"], false);

        let part_env = live_sync::read_from(&path).expect("part live_sync envelope");
        assert!(part_env.seq > asm_env.seq);
        assert!(part_env.assembly.is_none());
        assert_eq!(part_env.doc.name, "BackToPart");

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn mcp_rejects_non_object_json_rpc_payloads_with_invalid_request() {
        let mut srv = McpServer::default();
        for invalid in [json!(42), json!("hello"), json!([1, 2, 3]), Value::Null] {
            let resp = srv
                .handle_message(&invalid)
                .expect("non-object JSON-RPC payload must return -32600 error");
            assert_eq!(resp["error"]["code"], -32600);
            assert_eq!(resp["id"], Value::Null);
        }
    }

    #[test]
    fn mcp_live_sync_ignores_peer_mcp_and_pulls_only_gui_edits() {
        let dir = std::env::temp_dir().join(format!(
            "hainbuch_mcp_src_filter_{}_{}",
            std::process::id(),
            live_sync::now_unix_ms()
        ));
        let path = dir.join("live_sync.json");

        let mut srv = McpServer::default().with_live_sync(path.clone(), false);
        let base_seq = live_sync::read_from(&path).unwrap().seq;

        // Publish from another MCP source (simulate concurrent MCP process)
        let mcp_doc = hainbuch_core::PartDocument::empty("OtherMcpPart");
        let seq_mcp = live_sync::publish_to(
            &path,
            live_sync::LiveSyncSource::Mcp,
            "other_mcp",
            false,
            &mcp_doc,
            base_seq,
        )
        .unwrap();

        let _ = srv.handle_message(&json!({
            "jsonrpc": "2.0",
            "id": 1,
            "method": "tools/call",
            "params": { "name": "cad_get_state", "arguments": {} }
        }));
        assert_ne!(
            srv.session.doc.name, "OtherMcpPart",
            "MCP server must not pull another MCP process's live_sync envelope"
        );

        // Publish from GUI source -> must be pulled
        let gui_doc = hainbuch_core::PartDocument::empty("GuiEditedPart");
        let _seq_gui = live_sync::publish_to(
            &path,
            live_sync::LiveSyncSource::Gui,
            "gui_edit",
            false,
            &gui_doc,
            seq_mcp,
        )
        .unwrap();

        let _ = srv.handle_message(&json!({
            "jsonrpc": "2.0",
            "id": 2,
            "method": "tools/call",
            "params": { "name": "cad_get_state", "arguments": {} }
        }));
        assert_eq!(
            srv.session.doc.name, "GuiEditedPart",
            "MCP server must pull newer GUI live_sync edits"
        );

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn mcp_e2e_v42_featureworks_design_table_modal_motion_sketchxpert_and_library() {
        let mut srv = McpServer::default();

        // 0. Confirm tools/list exposes all 36 tools including v5/v6/v12/v13 engineering tools
        let list = srv
            .handle_message(&json!({
                "jsonrpc": "2.0",
                "id": 1,
                "method": "tools/list",
                "params": {}
            }))
            .expect("tools/list");
        let tools = list["result"]["tools"].as_array().unwrap();
        assert_eq!(tools.len(), 36);
        for req_name in [
            "cad_featureworks",
            "cad_design_table",
            "cad_modal_analysis",
            "cad_motion_study",
            "cad_direct_edit",
            "cad_iso286_fit",
            "cad_diff_models",
            "cad_convert_sheet_metal",
            "cad_plan_engineering_design",
            "cad_verify_engineering",
        ] {
            assert!(
                tools.iter().any(|t| t["name"] == req_name),
                "missing tool {req_name}"
            );
        }

        // 1. Load sample_flange -> verify cad_get_state exposes feature_timings & geometry_audit
        let (r, st) = call_json(
            &mut srv,
            2,
            "cad_new_part",
            json!({ "template": "sample_flange" }),
        );
        assert_eq!(r["result"]["isError"], false);
        assert!(!st["feature_timings"].as_array().unwrap().is_empty());
        assert_eq!(st["geometry_audit"]["is_valid"], true);

        // 2. cad_featureworks on sample_flange
        let (r, fw) = call_json(&mut srv, 3, "cad_featureworks", json!({}));
        assert_eq!(r["result"]["isError"], false, "featureworks failed: {fw}");
        assert_eq!(fw["ok"], true);
        assert!(fw["hole_count"].as_u64().unwrap() >= 7);
        assert!(fw["fillet_count"].as_u64().unwrap() >= 1);
        assert_eq!(fw["geometry_audit"]["is_valid"], true);

        // 3. cad_design_table: export_csv -> import_csv -> list -> activate -> verify volume changes
        let (r, exp) = call_json(
            &mut srv,
            4,
            "cad_design_table",
            json!({ "action": "export_csv" }),
        );
        assert_eq!(r["result"]["isError"], false);
        let base_csv = exp["csv"].as_str().unwrap();
        assert!(base_csv.contains("ConfigName,"));
        assert!(base_csv.contains("Flansch_D"));

        let custom_csv = "\
ConfigName,Flansch_D,Flansch_H,$MATERIAL
DN110_Std,110,18,42CrMo4
DN140_Big,140,24,Aluminum6061
";
        let (r, imp) = call_json(
            &mut srv,
            5,
            "cad_design_table",
            json!({ "action": "import_csv", "csv": custom_csv }),
        );
        assert_eq!(r["result"]["isError"], false, "import_csv failed: {imp}");
        assert_eq!(imp["configs_imported"], 2);

        let (r, act1) = call_json(
            &mut srv,
            6,
            "cad_design_table",
            json!({ "action": "activate", "config_name": "DN110_Std" }),
        );
        assert_eq!(r["result"]["isError"], false);
        let vol_std = act1["mass_properties"]["volume_mm3"].as_f64().unwrap();

        let (r, act2) = call_json(
            &mut srv,
            7,
            "cad_design_table",
            json!({ "action": "activate", "config_name": "DN140_Big" }),
        );
        assert_eq!(r["result"]["isError"], false);
        let vol_big = act2["mass_properties"]["volume_mm3"].as_f64().unwrap();
        assert!(
            vol_big > vol_std * 1.4,
            "DN140_Big ({vol_big}) must be significantly larger than DN110_Std ({vol_std})"
        );
        assert_eq!(act2["material"], "Aluminum6061");

        // 4. cad_add_feature(type="library_item") + cad_edit_sketch(convert_face_id)
        let (r, _) = call_json(
            &mut srv,
            8,
            "cad_new_part",
            json!({ "name": "LibraryAndModalPart", "material": "42CrMo4" }),
        );
        assert_eq!(r["result"]["isError"], false);
        let (_, sk_disc) = call_json(
            &mut srv,
            9,
            "cad_add_sketch",
            json!({
                "plane": "top",
                "entities": [{ "type": "circle", "cx": 0.0, "cy": 0.0, "radius": 45.0 }]
            }),
        );
        let (r, disc_ext) = call_json(
            &mut srv,
            10,
            "cad_add_feature",
            json!({
                "type": "extrude_boss",
                "sketch_id": sk_disc["feature_id"],
                "depth_mm": 20.0
            }),
        );
        assert_eq!(r["result"]["isError"], false);
        let v_before_lib = disc_ext["mass_properties"]["volume_mm3"].as_f64().unwrap();

        let (r, lib_res) = call_json(
            &mut srv,
            11,
            "cad_add_feature",
            json!({
                "type": "library_item",
                "item_id": "bolt_circle_6x_m8",
                "plane": "top"
            }),
        );
        assert_eq!(
            r["result"]["isError"], false,
            "library_item failed: {lib_res}"
        );
        let v_after_lib = lib_res["mass_properties"]["volume_mm3"].as_f64().unwrap();
        assert!(v_after_lib < v_before_lib - 5_000.0);

        // Convert Entities on top planar face into a new sketch
        let (_, topo_top) = call_json(
            &mut srv,
            12,
            "cad_inspect_topology",
            json!({ "kind": "faces", "planar_only": true, "normal_hint": [0.0, 1.0, 0.0], "min_y": 19.0 }),
        );
        let top_fid = topo_top["faces"][0]["id"].as_u64().unwrap();
        let (r, sk_conv) = call_json(
            &mut srv,
            13,
            "cad_add_sketch",
            json!({
                "name": "ConvertTarget",
                "plane": "top",
                "offset_mm": 20.0,
                "entities": []
            }),
        );
        assert_eq!(r["result"]["isError"], false);
        let (r, conv_res) = call_json(
            &mut srv,
            14,
            "cad_edit_sketch",
            json!({
                "feature_id": sk_conv["feature_id"],
                "convert_face_id": top_fid
            }),
        );
        assert_eq!(
            r["result"]["isError"], false,
            "convert_face_id failed: {conv_res}"
        );
        assert!(
            conv_res["extra"]["converted_entity_ids"]
                .as_array()
                .unwrap()
                .len()
                >= 7,
            "expected outer circle + 6 bolt holes projected: {conv_res}"
        );

        // 5. Skizzen-Diagnose auto_repair via cad_edit_sketch(auto_repair=true)
        let (r, sk_over) = call_json(
            &mut srv,
            15,
            "cad_add_sketch",
            json!({
                "name": "OverDefinedSketch",
                "plane": "front",
                "entities": [
                    { "type": "point", "x": 0.0, "y": 0.0, "fixed": true },
                    { "type": "point", "x": 20.0, "y": 0.0, "fixed": false }
                ],
                "constraints": [
                    { "type": "horizontal", "a": 1, "b": 2 },
                    { "type": "distance", "a": 1, "b": 2, "value": 20.0 },
                    { "type": "horizontal_distance", "a": 1, "b": 2, "value": 20.0 }
                ]
            }),
        );
        assert_eq!(
            r["result"]["isError"], false,
            "overdefined sketch failed: {sk_over}"
        );
        assert_eq!(sk_over["solve_report"]["status"], "OverDefined");

        let (r, repaired) = call_json(
            &mut srv,
            16,
            "cad_edit_sketch",
            json!({
                "feature_id": sk_over["feature_id"],
                "auto_repair": true
            }),
        );
        assert_eq!(
            r["result"]["isError"], false,
            "auto_repair failed: {repaired}"
        );
        assert_eq!(repaired["solve_report"]["status"], "FullyDefined");
        assert!(
            !repaired["extra"]["applied_repair"].is_null(),
            "expected applied_repair report: {repaired}"
        );

        // 6. cad_modal_analysis on a clean bar
        let (r, _) = call_json(
            &mut srv,
            17,
            "cad_new_part",
            json!({ "name": "ModalBar", "material": "42CrMo4" }),
        );
        assert_eq!(r["result"]["isError"], false);
        let (_, sk_bar) = call_json(
            &mut srv,
            18,
            "cad_add_sketch",
            json!({
                "plane": "front",
                "entities": [{ "type": "rectangle", "cx": 50.0, "cy": 0.0, "width": 100.0, "height": 15.0 }]
            }),
        );
        let (r, _) = call_json(
            &mut srv,
            19,
            "cad_add_feature",
            json!({
                "type": "extrude_boss",
                "sketch_id": sk_bar["feature_id"],
                "depth_mm": 15.0
            }),
        );
        assert_eq!(r["result"]["isError"], false);

        let (r, modal) = call_json(
            &mut srv,
            20,
            "cad_modal_analysis",
            json!({
                "num_modes": 3,
                "mesher": "hex8",
                "grid_resolution": 6,
                "fixed_side": "left"
            }),
        );
        assert_eq!(
            r["result"]["isError"], false,
            "modal analysis failed: {modal}"
        );
        assert_eq!(modal["ok"], true, "modal analysis not ok: {modal}");
        assert_eq!(modal["status"], "Valid");
        let modes = modal["modes"].as_array().unwrap();
        assert_eq!(modes.len(), 3);
        let f1 = modes[0]["frequency_hz"].as_f64().unwrap();
        let f2 = modes[1]["frequency_hz"].as_f64().unwrap();
        let f3 = modes[2]["frequency_hz"].as_f64().unwrap();
        assert!(f1 > 0.0 && f1 <= f2 + 1e-6 && f2 <= f3 + 1e-6);

        // 7. cad_motion_study: sweep a moving block into a fixed block -> detects collision transition
        let (r, motion) = call_json(
            &mut srv,
            21,
            "cad_motion_study",
            json!({
                "mode": "custom",
                "name": "MotionSweepTest",
                "components": [
                    { "name": "Base", "source": "box", "size_mm": [20.0, 20.0, 20.0], "translation_mm": [0.0, 0.0, 0.0], "fixed": true },
                    { "name": "Slider", "source": "box", "size_mm": [20.0, 20.0, 20.0], "translation_mm": [30.0, 0.0, 0.0], "fixed": false }
                ],
                "component_id": "Slider",
                "axis_origin": [0.0, 0.0, 0.0],
                "axis_dir": [-1.0, 0.0, 0.0],
                "motion_kind": "translate_mm",
                "start_val": 0.0,
                "end_val": 20.0,
                "steps": 5
            }),
        );
        assert_eq!(
            r["result"]["isError"], false,
            "motion study failed: {motion}"
        );
        assert_eq!(motion["ok"], true);
        assert_eq!(motion["frames"].as_array().unwrap().len(), 5);
        assert_eq!(motion["any_collision"], true);
        assert_eq!(motion["frames"][0]["has_collision"], false);
        assert_eq!(motion["frames"][4]["has_collision"], true);
    }

    #[test]
    fn mcp_v44_direct_edit_move_split_delete_and_deep_heal() {
        let mut srv = McpServer::default();

        // Verify 36 MCP tools including cad_direct_edit
        let list = srv
            .handle_message(&json!({
                "jsonrpc": "2.0",
                "id": 1,
                "method": "tools/list",
                "params": {}
            }))
            .expect("tools/list");
        let tools = list["result"]["tools"].as_array().unwrap();
        assert_eq!(tools.len(), 36);
        assert!(tools.iter().any(|t| t["name"] == "cad_direct_edit"));

        // 1. Build 40x40x20 box + offset Ø8 through-hole at (10, 0)
        let (r, _) = call_json(
            &mut srv,
            2,
            "cad_new_part",
            json!({ "template": "empty", "name": "DirectEditMcpPart" }),
        );
        assert_eq!(r["result"]["isError"], false);

        let (r, sk) = call_json(
            &mut srv,
            3,
            "cad_add_sketch",
            json!({
                "plane": "top",
                "entities": [
                    { "type": "rectangle", "cx": 0.0, "cy": 0.0, "width": 40.0, "height": 40.0 }
                ]
            }),
        );
        assert_eq!(r["result"]["isError"], false);
        let sk_id = sk["feature_id"].as_u64().unwrap();

        let (r, _) = call_json(
            &mut srv,
            4,
            "cad_add_feature",
            json!({ "type": "extrude_boss", "sketch_id": sk_id, "depth_mm": 20.0 }),
        );
        assert_eq!(r["result"]["isError"], false);

        let (r, _) = call_json(
            &mut srv,
            5,
            "cad_add_feature",
            json!({
                "type": "hole_wizard",
                "plane": "top",
                "offset_mm": 20.0,
                "x_mm": 10.0,
                "y_mm": 0.0,
                "diameter_mm": 8.0,
                "depth_mm": 20.0,
                "through_all": true
            }),
        );
        assert_eq!(r["result"]["isError"], false);

        // 2. Inspect planar faces and find top face (+Y)
        let (r, topo) = call_json(
            &mut srv,
            6,
            "cad_inspect_topology",
            json!({ "kind": "faces", "planar_only": true }),
        );
        assert_eq!(r["result"]["isError"], false);
        let top_face_id = topo["faces"]
            .as_array()
            .unwrap()
            .iter()
            .find(|f| {
                f["normal"][1].as_f64().unwrap_or(0.0) > 0.9
                    && f["centroid_mm"][1].as_f64().unwrap_or(0.0) > 19.0
            })
            .expect("top face")["id"]
            .as_u64()
            .unwrap();

        // 3. cad_direct_edit: move_face (+5 mm)
        let (r, mv) = call_json(
            &mut srv,
            7,
            "cad_direct_edit",
            json!({
                "action": "move_face",
                "face_id": top_face_id,
                "offset_mm": 5.0,
                "name": "TopMove5"
            }),
        );
        assert_eq!(r["result"]["isError"], false, "move_face failed: {mv}");
        assert_eq!(mv["ok"], true);
        assert!(mv["feature_id"].as_u64().is_some());
        let expected_moved_vol = 40.0 * 40.0 * 25.0 - std::f64::consts::PI * 16.0 * 25.0;
        let mv_vol = mv["volume_mm3"].as_f64().unwrap();
        assert!(
            (mv_vol - expected_moved_vol).abs() < 25.0,
            "move_face volume mismatch: got {mv_vol}, expected {expected_moved_vol}"
        );

        // 4. cad_direct_edit: split_face on moved top face along Right plane
        let (r, topo2) = call_json(
            &mut srv,
            8,
            "cad_inspect_topology",
            json!({ "kind": "faces", "planar_only": true }),
        );
        assert_eq!(r["result"]["isError"], false);
        let moved_top_id = topo2["faces"]
            .as_array()
            .unwrap()
            .iter()
            .find(|f| {
                f["normal"][1].as_f64().unwrap_or(0.0) > 0.9
                    && f["centroid_mm"][1].as_f64().unwrap_or(0.0) > 24.0
            })
            .expect("moved top face")["id"]
            .as_u64()
            .unwrap();

        let (r, sp) = call_json(
            &mut srv,
            9,
            "cad_direct_edit",
            json!({
                "action": "split_face",
                "face_id": moved_top_id,
                "plane": "right",
                "name": "SplitTopRight"
            }),
        );
        assert_eq!(r["result"]["isError"], false, "split_face failed: {sp}");
        assert_eq!(sp["ok"], true);
        assert_eq!(
            sp["faces_after"].as_u64().unwrap(),
            sp["faces_before"].as_u64().unwrap() + 1
        );
        assert!((sp["volume_mm3"].as_f64().unwrap() - mv_vol).abs() < 5.0);

        // 5. cad_direct_edit: delete_face on internal hole cylinder face(s)
        let (r, topo3) = call_json(
            &mut srv,
            10,
            "cad_inspect_topology",
            json!({ "kind": "faces", "cylindrical_only": true }),
        );
        assert_eq!(r["result"]["isError"], false);
        let hole_ids: Vec<u64> = topo3["faces"]
            .as_array()
            .unwrap()
            .iter()
            .filter(|f| f["is_internal"].as_bool().unwrap_or(false))
            .map(|f| f["id"].as_u64().unwrap())
            .collect();
        assert!(!hole_ids.is_empty(), "hole cylinder face(s) must exist");

        let (r, del) = call_json(
            &mut srv,
            11,
            "cad_direct_edit",
            json!({
                "action": "delete_face",
                "face_ids": hole_ids,
                "name": "RemoveHole"
            }),
        );
        assert_eq!(r["result"]["isError"], false, "delete_face failed: {del}");
        assert_eq!(del["ok"], true);
        let del_vol = del["volume_mm3"].as_f64().unwrap();
        assert!(
            (del_vol - 40_000.0).abs() < 25.0,
            "delete_face must restore full 40000 mm^3 volume, got {del_vol}"
        );

        // 6. cad_direct_edit: deep_heal
        let (r, heal) = call_json(
            &mut srv,
            12,
            "cad_direct_edit",
            json!({
                "action": "deep_heal",
                "name": "HealPart"
            }),
        );
        assert_eq!(r["result"]["isError"], false, "deep_heal failed: {heal}");
        assert_eq!(heal["ok"], true);
        assert_eq!(heal["heal_report"]["is_valid_after"], true);
        assert!((heal["volume_mm3"].as_f64().unwrap() - 40_000.0).abs() < 25.0);
    }

    #[test]
    fn mcp_v45_export_obj_gltf_and_brep_formats() {
        let mut srv = McpServer::default();
        let (r, _) = call_json(
            &mut srv,
            1,
            "cad_new_part",
            json!({ "name": "ExportTestV45", "template": "sample_flange" }),
        );
        assert_eq!(r["result"]["isError"], false);

        let obj_path = std::env::temp_dir().join("hainbuch_mcp_v45_test.obj");
        let gltf_path = std::env::temp_dir().join("hainbuch_mcp_v45_test.gltf");
        let brep_path = std::env::temp_dir().join("hainbuch_mcp_v45_test.brep");

        let (r, obj_res) = call_json(
            &mut srv,
            2,
            "cad_export",
            json!({ "format": "obj", "output_path": obj_path.to_string_lossy() }),
        );
        assert_eq!(
            r["result"]["isError"], false,
            "obj export failed: {obj_res}"
        );
        assert_eq!(obj_res["ok"], true);
        assert!(obj_res["bytes_written"].as_u64().unwrap() > 100);
        let obj_text = std::fs::read_to_string(&obj_path).expect("read obj");
        assert!(obj_text.starts_with("# Hainbuch CAD OBJ Export"));

        let (r, gltf_res) = call_json(
            &mut srv,
            3,
            "cad_export",
            json!({ "format": "gltf", "output_path": gltf_path.to_string_lossy() }),
        );
        assert_eq!(
            r["result"]["isError"], false,
            "gltf export failed: {gltf_res}"
        );
        assert_eq!(gltf_res["ok"], true);
        assert!(gltf_res["bytes_written"].as_u64().unwrap() > 200);
        let gltf_val: Value =
            serde_json::from_str(&std::fs::read_to_string(&gltf_path).expect("read gltf"))
                .expect("valid glTF JSON");
        assert_eq!(gltf_val["asset"]["version"], "2.0");

        let (r, brep_res) = call_json(
            &mut srv,
            4,
            "cad_export",
            json!({ "format": "brep", "output_path": brep_path.to_string_lossy() }),
        );
        assert_eq!(
            r["result"]["isError"], false,
            "brep export failed: {brep_res}"
        );
        assert_eq!(brep_res["ok"], true);
        assert!(brep_res["bytes_written"].as_u64().unwrap() > 100);

        // Re-open exported BREP via cad_open to confirm multi-format import works via MCP too
        let (r, open_res) = call_json(
            &mut srv,
            5,
            "cad_open",
            json!({ "path": brep_path.to_string_lossy() }),
        );
        assert_eq!(
            r["result"]["isError"], false,
            "brep open failed: {open_res}"
        );
        assert!(open_res["mass_properties"]["volume_mm3"].as_f64().unwrap() > 10_000.0);

        let _ = std::fs::remove_file(&obj_path);
        let _ = std::fs::remove_file(&gltf_path);
        let _ = std::fs::remove_file(&brep_path);
    }

    #[test]
    fn mcp_initialize_negotiates_supported_protocol_versions_and_falls_back() {
        let mut srv = McpServer::default();

        // Supported version 2025-03-26 is echoed back
        let r1 = srv
            .handle_message(&json!({
                "jsonrpc": "2.0",
                "id": 1,
                "method": "initialize",
                "params": { "protocolVersion": "2025-03-26" }
            }))
            .expect("initialize response");
        assert_eq!(r1["result"]["protocolVersion"], "2025-03-26");

        // Supported version 2025-06-18 is echoed back
        let r2 = srv
            .handle_message(&json!({
                "jsonrpc": "2.0",
                "id": 2,
                "method": "initialize",
                "params": { "protocolVersion": "2025-06-18" }
            }))
            .expect("initialize response");
        assert_eq!(r2["result"]["protocolVersion"], "2025-06-18");

        // Unknown / future version falls back to 2024-11-05
        let r3 = srv
            .handle_message(&json!({
                "jsonrpc": "2.0",
                "id": 3,
                "method": "initialize",
                "params": { "protocolVersion": "2099-01-01" }
            }))
            .expect("initialize response");
        assert_eq!(r3["result"]["protocolVersion"], "2024-11-05");

        // Missing protocolVersion falls back to 2024-11-05
        let r4 = srv
            .handle_message(&json!({
                "jsonrpc": "2.0",
                "id": 4,
                "method": "initialize",
                "params": {}
            }))
            .expect("initialize response");
        assert_eq!(r4["result"]["protocolVersion"], "2024-11-05");
    }

    #[test]
    fn mcp_strict_jsonrpc_validation_returns_32600_and_32602() {
        let mut srv = McpServer::default();

        // Invalid jsonrpc version -> -32600
        let bad_ver = srv
            .handle_message(&json!({
                "jsonrpc": "1.0",
                "id": 10,
                "method": "ping"
            }))
            .expect("error response");
        assert_eq!(bad_ver["error"]["code"], -32600);
        assert_eq!(bad_ver["id"], 10);

        // Missing jsonrpc field -> -32600
        let no_ver = srv
            .handle_message(&json!({
                "id": 11,
                "method": "ping"
            }))
            .expect("error response");
        assert_eq!(no_ver["error"]["code"], -32600);

        // Missing method -> -32600
        let no_method = srv
            .handle_message(&json!({
                "jsonrpc": "2.0",
                "id": 12
            }))
            .expect("error response");
        assert_eq!(no_method["error"]["code"], -32600);

        // Non-string method -> -32600
        let bad_method = srv
            .handle_message(&json!({
                "jsonrpc": "2.0",
                "id": 13,
                "method": 42
            }))
            .expect("error response");
        assert_eq!(bad_method["error"]["code"], -32600);

        // Unknown tool name -> -32602
        let unknown_tool = srv
            .handle_message(&json!({
                "jsonrpc": "2.0",
                "id": 14,
                "method": "tools/call",
                "params": { "name": "cad_does_not_exist", "arguments": {} }
            }))
            .expect("error response");
        assert_eq!(unknown_tool["error"]["code"], -32602);
        assert_eq!(unknown_tool["id"], 14);

        // Non-object arguments (array) -> -32602
        let bad_args = srv
            .handle_message(&json!({
                "jsonrpc": "2.0",
                "id": 15,
                "method": "tools/call",
                "params": { "name": "cad_get_state", "arguments": ["bad"] }
            }))
            .expect("error response");
        assert_eq!(bad_args["error"]["code"], -32602);

        // Null or omitted arguments are allowed on tools/call
        let null_args = srv
            .handle_message(&json!({
                "jsonrpc": "2.0",
                "id": 16,
                "method": "tools/call",
                "params": { "name": "cad_get_state", "arguments": Value::Null }
            }))
            .expect("ok response");
        assert_eq!(null_args["result"]["isError"], false);

        // Valid JSON-RPC 2.0 notification returns None
        let notif = srv.handle_message(&json!({
            "jsonrpc": "2.0",
            "method": "notifications/initialized"
        }));
        assert!(notif.is_none());
    }

    #[test]
    fn mcp_workspace_root_rejects_path_traversal() {
        let ws = std::env::temp_dir().join(format!("hainbuch_mcp_ws_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&ws);
        std::fs::create_dir_all(&ws).unwrap();

        let sess = AgentSession::new_sample_flange().with_workspace_root(Some(ws.clone()));
        let mut srv = McpServer::new(sess);

        let (r_bad, payload_bad) = call_json(
            &mut srv,
            1,
            "cad_export",
            json!({ "format": "step", "output_path": "../escaped.step" }),
        );
        assert_eq!(r_bad["result"]["isError"], true);
        assert!(
            payload_bad["error"]
                .as_str()
                .is_some_and(|e| e.contains("workspace root")),
            "expected workspace root error, got {payload_bad}"
        );

        let (r_ok, payload_ok) =
            call_json(&mut srv, 2, "cad_save", json!({ "path": "inside.hcad" }));
        assert_eq!(
            r_ok["result"]["isError"], false,
            "in-workspace save failed: {payload_ok}"
        );
        assert!(ws.join("inside.hcad").is_file());

        let _ = std::fs::remove_dir_all(&ws);
    }

    #[test]
    fn mcp_e2e_v500_ellipse_bspline_and_sketch3d_helix_sweep() {
        let mut srv = McpServer::default();

        // 1. Ellipse extrusion via cad_add_sketch ("ellipse") + cad_add_feature ("extrude_boss")
        let (r_new1, p_new1) = call_json(
            &mut srv,
            1,
            "cad_new_part",
            json!({ "name": "V500_EllipseMcp", "template": "empty", "material": "6061" }),
        );
        assert_eq!(r_new1["result"]["isError"], false, "{p_new1}");

        let (r_sk1, p_sk1) = call_json(
            &mut srv,
            2,
            "cad_add_sketch",
            json!({
                "name": "EllipseSketch",
                "plane": "top",
                "entities": [
                    { "type": "ellipse", "cx": 0.0, "cy": 0.0, "rx": 20.0, "ry": 12.0, "rotation_deg": 25.0 }
                ]
            }),
        );
        assert_eq!(
            r_sk1["result"]["isError"], false,
            "ellipse sketch failed: {p_sk1}"
        );
        let sk1_id = p_sk1["feature_id"].as_u64().expect("sketch id");

        let (r_ext1, p_ext1) = call_json(
            &mut srv,
            3,
            "cad_add_feature",
            json!({
                "type": "extrude_boss",
                "name": "EllipseBoss",
                "sketch_id": sk1_id,
                "depth_mm": 15.0
            }),
        );
        assert_eq!(
            r_ext1["result"]["isError"], false,
            "ellipse extrude failed: {p_ext1}"
        );
        let el_vol = p_ext1["mass_properties"]["volume_mm3"]
            .as_f64()
            .expect("ellipse volume");
        let expected_el_vol = std::f64::consts::PI * 20.0 * 12.0 * 15.0;
        assert!(
            (el_vol - expected_el_vol).abs() / expected_el_vol < 1e-3,
            "MCP ellipse volume {el_vol:.2} vs exact {expected_el_vol:.2}"
        );

        // 2. Closed B-Spline extrusion via cad_add_sketch + cad_edit_sketch ("spline")
        let (r_new2, p_new2) = call_json(
            &mut srv,
            4,
            "cad_new_part",
            json!({ "name": "V500_BSplineMcp", "template": "empty", "material": "42CrMo4" }),
        );
        assert_eq!(r_new2["result"]["isError"], false, "{p_new2}");

        let (r_sk2, p_sk2) = call_json(
            &mut srv,
            5,
            "cad_add_sketch",
            json!({
                "name": "BSplineSketch",
                "plane": "top",
                "entities": [
                    {
                        "type": "spline",
                        "closed": true,
                        "points": [[18.0, 0.0], [8.0, 16.0], [-12.0, 12.0], [-16.0, -6.0], [4.0, -14.0]]
                    }
                ]
            }),
        );
        assert_eq!(
            r_sk2["result"]["isError"], false,
            "spline sketch failed: {p_sk2}"
        );
        let sk2_id = p_sk2["feature_id"].as_u64().expect("spline sketch id");

        // Also test cad_edit_sketch adding a construction ellipse into the existing sketch
        let (r_ed2, p_ed2) = call_json(
            &mut srv,
            6,
            "cad_edit_sketch",
            json!({
                "feature_id": sk2_id,
                "add_entities": [
                    { "type": "ellipse", "cx": 0.0, "cy": 0.0, "rx": 25.0, "ry": 20.0, "rotation_deg": 0.0, "construction": true }
                ]
            }),
        );
        assert_eq!(
            r_ed2["result"]["isError"], false,
            "edit_sketch ellipse failed: {p_ed2}"
        );

        let (r_ext2, p_ext2) = call_json(
            &mut srv,
            7,
            "cad_add_feature",
            json!({
                "type": "extrude_boss",
                "name": "BSplineBoss",
                "sketch_id": sk2_id,
                "depth_mm": 12.0
            }),
        );
        assert_eq!(
            r_ext2["result"]["isError"], false,
            "bspline extrude failed: {p_ext2}"
        );
        let sp_vol = p_ext2["mass_properties"]["volume_mm3"]
            .as_f64()
            .expect("bspline volume");
        assert!(
            sp_vol > 4_000.0,
            "expected solid bspline volume, got {sp_vol}"
        );

        // 3. Sketch3D helical spring swept via sweep_pipe (spine_sketch_3d_id)
        let (r_new3, p_new3) = call_json(
            &mut srv,
            8,
            "cad_new_part",
            json!({ "name": "V500_HelixSpringMcp", "template": "empty", "material": "42CrMo4" }),
        );
        assert_eq!(r_new3["result"]["isError"], false, "{p_new3}");

        let (r_s3d, p_s3d) = call_json(
            &mut srv,
            9,
            "cad_add_feature",
            json!({
                "type": "sketch_3d",
                "name": "HelixSpine3D",
                "helices": [
                    {
                        "origin": [0.0, 0.0, 0.0],
                        "axis": [0.0, 1.0, 0.0],
                        "radius_mm": 10.0,
                        "pitch_mm": 7.0,
                        "turns": 2.0,
                        "right_hand": true
                    }
                ]
            }),
        );
        assert_eq!(
            r_s3d["result"]["isError"], false,
            "sketch_3d failed: {p_s3d}"
        );
        let s3d_id = p_s3d["feature_id"].as_u64().expect("sketch_3d feature_id");

        let (r_sw, p_sw) = call_json(
            &mut srv,
            10,
            "cad_add_feature",
            json!({
                "type": "sweep_pipe",
                "name": "HelixSpringBody",
                "spine_sketch_3d_id": s3d_id,
                "outer_dia_mm": 2.5,
                "wall_mm": 0.0,
                "cut": false
            }),
        );
        assert_eq!(
            r_sw["result"]["isError"], false,
            "sweep_pipe helix failed: {p_sw}"
        );
        let spring_vol = p_sw["mass_properties"]["volume_mm3"]
            .as_f64()
            .expect("spring volume");
        assert!(
            spring_vol > 400.0 && spring_vol < 1_000.0,
            "unexpected helical spring volume: {spring_vol}"
        );
    }

    #[test]
    fn mcp_e2e_v500_wave_a_sheet_metal_toolbox_text_engrave_and_28_tools() {
        let mut srv = McpServer::default();
        let tmp_dir =
            std::env::temp_dir().join(format!("hainbuch_mcp_v500_wave_a_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp_dir);
        std::fs::create_dir_all(&tmp_dir).unwrap();
        srv.session.set_workspace_root(Some(tmp_dir.clone()));

        // 1. Verify all 36 unique MCP tools including v12/v13 engineering tools
        let list = srv
            .handle_message(&json!({
                "jsonrpc": "2.0",
                "id": 1,
                "method": "tools/list",
                "params": {}
            }))
            .expect("tools/list");
        let tools = list["result"]["tools"].as_array().unwrap();
        assert_eq!(tools.len(), 36);
        let names: std::collections::HashSet<&str> =
            tools.iter().map(|t| t["name"].as_str().unwrap()).collect();
        assert_eq!(names.len(), 36);
        assert!(names.contains("cad_sheet_metal"));
        assert!(names.contains("cad_toolbox"));
        assert!(names.contains("cad_iso286_fit"));
        assert!(names.contains("cad_diff_models"));
        assert!(names.contains("cad_convert_sheet_metal"));
        assert!(names.contains("cad_plan_engineering_design"));
        assert!(names.contains("cad_verify_engineering"));
        assert!(names.contains("cad_tolerance_scan"));
        assert!(names.contains("cad_openfoam_cfd"));
        assert!(names.contains("cad_optimize_part"));

        // 2. cad_sheet_metal with 2 flanges, 2 holes, and Laser-DXF export inside workspace sandbox
        let dxf_path = tmp_dir.join("bracket_flat.dxf");
        let (r_sm, p_sm) = call_json(
            &mut srv,
            2,
            "cad_sheet_metal",
            json!({
                "name": "Hainbuch-Blechwinkel",
                "base_width_mm": 100.0,
                "base_depth_mm": 60.0,
                "thickness_mm": 2.0,
                "bend_radius_mm": 2.0,
                "k_factor": 0.44,
                "flanges": [
                    { "edge": "pos_x", "length_mm": 30.0, "angle_deg": 90.0, "direction": "up" },
                    { "edge": "neg_x", "length_mm": 30.0, "angle_deg": 90.0, "direction": "up" }
                ],
                "holes": [
                    { "x_mm": -25.0, "z_mm": 0.0, "diameter_mm": 6.5 },
                    { "x_mm": 25.0, "z_mm": 0.0, "diameter_mm": 6.5 }
                ],
                "dxf_out_path": "bracket_flat.dxf"
            }),
        );
        assert_eq!(
            r_sm["result"]["isError"], false,
            "cad_sheet_metal failed: {p_sm}"
        );
        assert!(p_sm["feature_id"].as_u64().is_some());
        assert!(p_sm["flat_width_mm"].as_f64().unwrap() > 140.0);
        assert!((p_sm["flat_height_mm"].as_f64().unwrap() - 60.0).abs() < 1e-6);
        assert!(p_sm["blank_area_mm2"].as_f64().unwrap() > 8_000.0);
        assert_eq!(p_sm["bend_lines"].as_array().unwrap().len(), 2);
        assert!(p_sm["volume_mm3"].as_f64().unwrap() > 15_000.0);
        assert!(dxf_path.exists(), "Laser-DXF must be written to disk");
        let dxf_txt = std::fs::read_to_string(&dxf_path).unwrap();
        assert!(dxf_txt.contains("CUT_OUTER"));
        assert!(dxf_txt.contains("CUT_HOLES"));
        assert!(dxf_txt.contains("BEND_UP"));

        // 3. cad_toolbox: list catalog + create DIN 912 M8x25 + add DIN 625 6204 to assembly
        let (r_tb_list, p_tb_list) =
            call_json(&mut srv, 3, "cad_toolbox", json!({ "action": "list" }));
        assert_eq!(r_tb_list["result"]["isError"], false);
        assert_eq!(p_tb_list["count"].as_u64(), Some(6));

        let (r_tb_part, p_tb_part) = call_json(
            &mut srv,
            4,
            "cad_toolbox",
            json!({
                "action": "create_part",
                "family": "din912",
                "metric_size": 8,
                "length_mm": 25.0
            }),
        );
        assert_eq!(
            r_tb_part["result"]["isError"], false,
            "cad_toolbox create_part DIN 912 M8x25 failed: {p_tb_part}"
        );
        let screw_vol = p_tb_part["volume_mm3"].as_f64().unwrap();
        assert!(
            screw_vol > 1_800.0 && screw_vol < 2_500.0,
            "unexpected DIN 912 M8x25 volume: {screw_vol}"
        );

        let (r_tb_asm, p_tb_asm) = call_json(
            &mut srv,
            5,
            "cad_toolbox",
            json!({
                "action": "add_to_assembly",
                "family": "din625",
                "code": "6204",
                "translation_mm": [30.0, 0.0, 0.0]
            }),
        );
        assert_eq!(
            r_tb_asm["result"]["isError"], false,
            "cad_toolbox add_to_assembly failed: {p_tb_asm}"
        );
        assert_eq!(p_tb_asm["component_count"].as_u64(), Some(1));

        // 4. text_engrave + Drawing 2.0 (A2 portrait + hole table + 12 GD&T symbols + detail & aux views)
        let (r_np, _) = call_json(
            &mut srv,
            6,
            "cad_new_part",
            json!({ "name": "GravurPlatte", "template": "empty" }),
        );
        assert_eq!(r_np["result"]["isError"], false);
        let (_, p_sk) = call_json(
            &mut srv,
            7,
            "cad_add_sketch",
            json!({
                "plane": "top",
                "entities": [{ "type": "rectangle", "cx": 0.0, "cy": 0.0, "width": 110.0, "height": 40.0 }]
            }),
        );
        let sk_id = p_sk["feature_id"].as_u64().unwrap();
        let (r_ext, p_ext) = call_json(
            &mut srv,
            8,
            "cad_add_feature",
            json!({ "type": "extrude_boss", "sketch_id": sk_id, "depth_mm": 10.0 }),
        );
        assert_eq!(r_ext["result"]["isError"], false);
        let base_vol = p_ext["mass_properties"]["volume_mm3"].as_f64().unwrap();

        let (r_tx, p_tx) = call_json(
            &mut srv,
            9,
            "cad_add_feature",
            json!({
                "type": "text_engrave",
                "name": "Typenschild",
                "text": "HAINBUCH-5",
                "plane": "top",
                "offset_mm": 10.0,
                "height_mm": 8.0,
                "depth_mm": 1.2,
                "spacing_mm": 1.2,
                "emboss": true
            }),
        );
        assert_eq!(
            r_tx["result"]["isError"], false,
            "text_engrave failed: {p_tx}"
        );
        let emb_vol = p_tx["mass_properties"]["volume_mm3"].as_f64().unwrap();
        assert!(
            emb_vol > base_vol + 5.0,
            "text_engrave emboss must increase volume: base={base_vol}, emb={emb_vol}"
        );

        let (r_ann, p_ann) = call_json(
            &mut srv,
            10,
            "cad_drawing_annotate",
            json!({
                "sheet_size": "A2",
                "orientation": "portrait",
                "show_hole_table": true,
                "detail_views": [
                    { "label": "A", "source_view": "Front", "center_u_mm": 0.0, "center_v_mm": 5.0, "radius_mm": 12.0, "zoom_scale": 2.5 }
                ],
                "auxiliary_views": [
                    { "label": "B", "direction": [1.0, 1.0, 0.0] }
                ],
                "gdt_callouts": [
                    { "symbol": "straightness", "tolerance_mm": 0.02, "datum": "A" },
                    { "symbol": "cylindricity", "tolerance_mm": 0.015 },
                    { "symbol": "profile_surface", "tolerance_mm": 0.05, "datum": "A" }
                ]
            }),
        );
        assert_eq!(
            r_ann["result"]["isError"], false,
            "cad_drawing_annotate failed: {p_ann}"
        );
        assert_eq!(p_ann["sheet_size_code"], "A2");
        assert_eq!(p_ann["orientation"], "portrait");
        assert_eq!(p_ann["show_hole_table"], true);
        assert_eq!(p_ann["gdt_callouts_count"].as_u64(), Some(3));

        let (r_drw, p_drw) = call_json(
            &mut srv,
            11,
            "cad_generate_drawing",
            json!({
                "format": "svg",
                "output_path": "v5_drawing_a2.svg",
                "sheet_size": "A2",
                "orientation": "portrait",
                "show_hole_table": true
            }),
        );
        assert_eq!(
            r_drw["result"]["isError"], false,
            "cad_generate_drawing failed: {p_drw}"
        );
        assert_eq!(p_drw["sheet_size"], "A2");
        assert_eq!(p_drw["orientation"], "portrait");
        assert!(tmp_dir.join("v5_drawing_a2.svg").exists());

        let _ = std::fs::remove_dir_all(&tmp_dir);
    }

    #[test]
    fn mcp_live_sync_pulls_both_doc_and_assembly_resets_undo_history_and_publishes_hcproj_assembly()
    {
        let dir = std::env::temp_dir().join(format!(
            "hainbuch_mcp_livesync_hcproj_{}_{}",
            std::process::id(),
            live_sync::now_unix_ms()
        ));
        std::fs::create_dir_all(&dir).unwrap();
        let sync_path = dir.join("live_sync.json");

        let mut srv = McpServer::default().with_live_sync(sync_path.clone(), false);

        // 1. Perform an MCP edit so undo history has a pre-sync snapshot ("AgentPart")
        let (r_np, _) = call_json(
            &mut srv,
            1,
            "cad_new_part",
            json!({ "name": "PreSyncMcpPart", "template": "empty" }),
        );
        assert_eq!(r_np["result"]["isError"], false);
        assert!(srv.session.history.can_undo());

        // 2. Simulate GUI publishing an envelope containing BOTH a new PartDocument AND an AssemblyDocument
        let gui_doc = hainbuch_core::PartDocument::sample_hainbuch_flange();
        let gui_asm = hainbuch_core::assembly::AssemblyDocument::sample_hainbuch_chuck_assembly();
        let cur_seq = live_sync::read_from(&sync_path).unwrap().seq;
        let gui_seq = live_sync::publish_assembly_to(
            &sync_path,
            live_sync::LiveSyncSource::Gui,
            "gui_hcproj_edit",
            true,
            &gui_doc,
            &gui_asm,
            cur_seq,
        )
        .unwrap();

        // 3. Read state -> MCP must pull BOTH doc AND assembly, and reset stale pre-sync undo history
        let (r_st, st_payload) = call_json(&mut srv, 2, "cad_get_state", json!({}));
        assert_eq!(r_st["result"]["isError"], false);
        assert_eq!(srv.session.doc.name, gui_doc.name);
        assert_eq!(
            st_payload["part_name"].as_str(),
            Some(gui_doc.name.as_str())
        );
        assert!(
            srv.session.last_assembly.is_some(),
            "GUI live-sync must populate last_assembly alongside doc"
        );
        assert_eq!(
            srv.session.last_assembly.as_ref().unwrap().components.len(),
            gui_asm.components.len()
        );
        assert!(
            !srv.session.history.can_undo(),
            "pulling GUI live-sync must reset stale pre-sync undo history"
        );

        // Calling cad_undo_redo immediately after GUI sync must NOT clobber GUI edits with stale PreSyncMcpPart
        let (r_undo, _) = call_json(&mut srv, 3, "cad_undo_redo", json!({ "action": "undo" }));
        assert_eq!(r_undo["result"]["isError"], true);
        assert_eq!(srv.session.doc.name, gui_doc.name);

        // 4. Save .hcproj containing both part and assembly, switch to empty part, then cad_open(.hcproj)
        let hcproj_path = dir.join("combined.hcproj");
        let (r_save, _) = call_json(
            &mut srv,
            4,
            "cad_save",
            json!({ "path": hcproj_path.to_string_lossy() }),
        );
        assert_eq!(r_save["result"]["isError"], false);

        let _ = call_json(
            &mut srv,
            5,
            "cad_new_part",
            json!({ "name": "TempEmpty", "template": "empty" }),
        );
        assert!(live_sync::read_from(&sync_path).unwrap().assembly.is_none());

        let (r_open, _) = call_json(
            &mut srv,
            6,
            "cad_open",
            json!({ "path": hcproj_path.to_string_lossy() }),
        );
        assert_eq!(r_open["result"]["isError"], false);
        let after_open_env = live_sync::read_from(&sync_path).unwrap();
        assert!(after_open_env.seq > gui_seq);
        assert_eq!(after_open_env.event, "cad_open:hcproj");
        assert!(
            after_open_env.assembly.is_some(),
            "cad_open(.hcproj) with embedded assembly must publish assembly envelope to live_sync"
        );

        // 5. Read-only cad_motion_study(mode="active") must NOT bump live_sync seq, while mode="custom" DOES publish
        let seq_before_ro_motion = after_open_env.seq;
        let (r_ro_mot, _) = call_json(
            &mut srv,
            7,
            "cad_motion_study",
            json!({ "mode": "active", "steps": 2 }),
        );
        assert_eq!(r_ro_mot["result"]["isError"], false);
        assert_eq!(
            live_sync::read_from(&sync_path).unwrap().seq,
            seq_before_ro_motion,
            "read-only cad_motion_study(active) must not rewrite live_sync"
        );

        let (r_mut_mot, _) = call_json(
            &mut srv,
            8,
            "cad_motion_study",
            json!({
                "mode": "custom",
                "name": "MotionSyncedAsm",
                "components": [
                    { "name": "Base", "source": "box", "size_mm": [20.0, 20.0, 20.0], "fixed": true },
                    { "name": "Slider", "source": "box", "size_mm": [10.0, 10.0, 10.0], "translation_mm": [30.0, 0.0, 0.0], "fixed": false }
                ],
                "steps": 2
            }),
        );
        assert_eq!(r_mut_mot["result"]["isError"], false);
        let after_mot_env = live_sync::read_from(&sync_path).unwrap();
        assert!(after_mot_env.seq > seq_before_ro_motion);
        assert_eq!(
            after_mot_env.assembly.as_ref().map(|a| a.name.as_str()),
            Some("MotionSyncedAsm")
        );

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn mcp_v13_optimize_part_publishes_live_sync_only_on_commit() {
        let dir = std::env::temp_dir().join(format!(
            "hainbuch_mcp_v13_opt_sync_{}_{}",
            std::process::id(),
            live_sync::now_unix_ms()
        ));
        std::fs::create_dir_all(&dir).unwrap();
        let sync_path = dir.join("live.json");

        let mut srv = McpServer::new(AgentSession::new_sample_flange())
            .with_live_sync(sync_path.clone(), false);
        let seq_initial = live_sync::read_from(&sync_path).unwrap().seq;

        // 1. snapshot must NOT publish live_sync
        let (r_snap, _) = call_json(
            &mut srv,
            1,
            "cad_optimize_part",
            json!({ "action": "snapshot", "rpm": 6000.0 }),
        );
        assert_eq!(r_snap["result"]["isError"], false);
        assert_eq!(live_sync::read_from(&sync_path).unwrap().seq, seq_initial);

        // 2. dry_run: true must NOT publish live_sync
        let (r_dry, _) = call_json(
            &mut srv,
            2,
            "cad_optimize_part",
            json!({ "action": "apply_tolerances", "dry_run": true, "sample_count": 48 }),
        );
        assert_eq!(r_dry["result"]["isError"], false);
        assert_eq!(live_sync::read_from(&sync_path).unwrap().seq, seq_initial);

        // 2b. Unconfirmed apply_tolerances (no confirmed_spec_ids) MUST stay read-only and NOT publish live_sync
        let (r_unconf, p_unconf) = call_json(
            &mut srv,
            3,
            "cad_optimize_part",
            json!({ "action": "apply_tolerances", "dry_run": false, "sample_count": 48 }),
        );
        assert_eq!(r_unconf["result"]["isError"], false);
        assert_eq!(p_unconf["committed"], false);
        assert_eq!(p_unconf["applied"], false);
        assert_eq!(p_unconf["read_only_preview"], true);
        assert_eq!(live_sync::read_from(&sync_path).unwrap().seq, seq_initial);

        // 3. Explicitly confirmed plan-bound optimization MUST commit & publish live_sync
        let target_face = srv
            .session
            .last_build
            .mesh
            .faces
            .iter()
            .find(|f| f.is_planar)
            .expect("planar face on sample_hainbuch_flange");
        let target_fid = target_face.id;
        let target_tnp = srv
            .session
            .last_build
            .tnp_registry
            .face_id_to_key
            .get(&target_fid)
            .cloned();
        let target_sig = Some(hainbuch_core::FaceSignature::from(target_face));
        srv.session.doc.bind_pmi_dimension_tolerance(
            "spec:mcp_live_sync_pocket",
            Some("case:mcp_live_sync".into()),
            "Freistasche Breite",
            hainbuch_core::tolerance_scan::ToleranceCategory::NonFunctionalPocket,
            18.0,
            -0.005,
            0.005,
            Some(0.020),
            None,
            Some(2),
            Some(target_fid),
            target_tnp,
            target_sig,
            "Bound PMI tolerance for confirmed live_sync test",
        );
        let (r_prev, p_prev) = call_json(
            &mut srv,
            4,
            "cad_optimize_part",
            json!({ "action": "apply_tolerances", "dry_run": true, "sample_count": 48, "halton_seed": 7 }),
        );
        assert_eq!(r_prev["result"]["isError"], false);
        assert_eq!(p_prev["committed"], false);
        let plan_fp = p_prev["plan_fingerprint_sha256"]
            .as_str()
            .expect("64-char plan fingerprint")
            .to_string();
        assert_eq!(plan_fp.len(), 64);

        let (r_live, p_live) = call_json(
            &mut srv,
            5,
            "cad_optimize_part",
            json!({
                "action": "apply_tolerances",
                "dry_run": false,
                "sample_count": 48,
                "halton_seed": 7,
                "confirmed_spec_ids": ["spec:mcp_live_sync_pocket"],
                "plan_fingerprint_sha256": plan_fp
            }),
        );
        assert_eq!(
            r_live["result"]["isError"], false,
            "confirmed apply failed: {p_live}"
        );
        assert_eq!(p_live["committed"], true);
        assert_eq!(p_live["applied"], true);
        let env_after = live_sync::read_from(&sync_path).unwrap();
        assert!(env_after.seq > seq_initial);
        assert_eq!(env_after.event, "cad_optimize_part:apply_tolerances");

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn mcp_v15_industrial_reliability_and_precision_engines_within_36_tools() {
        let mut srv = McpServer::new(AgentSession::new_sample_flange());
        // Strict architectural guard: zero MCP tool bloat (stays at exactly 36 tools)
        let list = srv
            .handle_message(&json!({ "jsonrpc": "2.0", "id": 1, "method": "tools/list" }))
            .unwrap();
        assert_eq!(list["result"]["tools"].as_array().unwrap().len(), 36);

        // 1. cad_tolerance_scan mode='clamping_curve'
        let (r_cl, p_cl) = call_json(
            &mut srv,
            2,
            "cad_tolerance_scan",
            json!({
                "mode": "clamping_curve",
                "axial_draw_force_n": 40000.0,
                "workpiece_od_mm": 40.0,
                "workpiece_id_mm": 20.0,
                "workpiece_friction_mu": 0.22,
                "cutting_torque_nm": 100.0,
                "operating_rpm": 6000.0,
                "max_rpm": 12000.0
            }),
        );
        assert_eq!(r_cl["result"]["isError"], false);
        assert_eq!(p_cl["passed"], true);
        assert!(p_cl["estimated_grip_limit_rpm"].as_f64().unwrap() > 6000.0);
        assert_eq!(p_cl["operating_envelope"]["has_valid_window"], true);

        // 2. cad_tolerance_scan mode='monte_carlo_3d'
        let (r_mc, p_mc) = call_json(
            &mut srv,
            3,
            "cad_tolerance_scan",
            json!({
                "mode": "monte_carlo_3d",
                "eval_overhang_mm": 60.0,
                "target_max_tir_um": 20.0,
                "sample_count": 2000
            }),
        );
        assert_eq!(r_mc["result"]["isError"], false);
        assert!(p_mc["sensitivity_ranking"].as_array().unwrap().len() >= 4);

        // 3. cad_modal_analysis campbell_only=true
        let (r_cb, p_cb) = call_json(
            &mut srv,
            4,
            "cad_modal_analysis",
            json!({
                "campbell_only": true,
                "operating_rpm": 8000.0,
                "campbell_max_rpm": 24000.0,
                "bearing_stiffness_n_mm": 220000.0,
                "overhang_mm": 50.0
            }),
        );
        assert_eq!(r_cb["result"]["isError"], false);
        assert!(p_cb["campbell_diagram"]["rotor_mass_kg"].as_f64().unwrap() > 0.1);
        assert!(
            p_cb["campbell_diagram"]["operating_point"]["mode1_forward_hz"]
                .as_f64()
                .unwrap()
                >= p_cb["campbell_diagram"]["operating_point"]["mode1_backward_hz"]
                    .as_f64()
                    .unwrap()
        );

        // 4. cad_measure mode='wall_thickness' & cad_dfm_check wall_thickness_3d
        let (r_wt, p_wt) = call_json(
            &mut srv,
            5,
            "cad_measure",
            json!({ "mode": "wall_thickness", "min_wall_mm": 1.5 }),
        );
        assert_eq!(r_wt["result"]["isError"], false);
        assert_eq!(p_wt["passed"], true, "{p_wt}");
        assert!(p_wt["min_thickness_mm"].as_f64().unwrap() > 1.5);

        let (r_dfm, p_dfm) = call_json(&mut srv, 6, "cad_dfm_check", json!({ "min_wall_mm": 1.5 }));
        assert_eq!(r_dfm["result"]["isError"], false);
        assert_eq!(p_dfm["wall_thickness_3d"]["passed"], true);

        // 5. cad_measure mode='cmm_compare' on sampled surface points from the active flange (+0.2 mm rigid shift)
        let positions = &srv.session.last_build.mesh.positions;
        let step = (positions.len() / 16).max(1);
        let mut csv_buf = String::from("X,Y,Z\n");
        for p in positions.iter().step_by(step).take(16) {
            csv_buf.push_str(&format!(
                "{:.4},{:.4},{:.4}\n",
                p[0] as f64 + 0.2,
                p[1] as f64 - 0.1,
                p[2] as f64 + 0.15
            ));
        }
        let (r_cmm, p_cmm) = call_json(
            &mut srv,
            7,
            "cad_measure",
            json!({
                "mode": "cmm_compare",
                "points_csv": csv_buf,
                "profile_tolerance_mm": 0.1,
                "align_best_fit": true
            }),
        );
        assert_eq!(r_cmm["result"]["isError"], false);
        assert_eq!(p_cmm["passed"], true, "{p_cmm}");

        // 6. cad_run_fem adaptive_convergence=true with Hex8
        let (r_fem, p_fem) = call_json(
            &mut srv,
            8,
            "cad_run_fem",
            json!({
                "adaptive_convergence": true,
                "mesher": "hex8",
                "min_resolution": 5,
                "max_resolution": 7,
                "max_steps": 2,
                "force_n": [0.0, -500.0, 0.0],
                "timeout_secs": 30.0
            }),
        );
        assert_eq!(r_fem["result"]["isError"], false);
        assert!(p_fem["steps"].as_array().unwrap().len() == 2);
    }

    #[test]
    fn mcp_v16_evidence_graph_and_multifidelity_workholding_within_36_tools() {
        let mut srv = McpServer::new(AgentSession::new_sample_flange());
        let list = srv
            .handle_message(&json!({ "jsonrpc": "2.0", "id": 1, "method": "tools/list" }))
            .unwrap();
        assert_eq!(list["result"]["tools"].as_array().unwrap().len(), 36);

        // 1. Multi-fidelity precision workholding optimization + commit top verified B-Rep chuck
        let (r_opt, p_opt) = call_json(
            &mut srv,
            2,
            "cad_optimize_part",
            json!({
                "action": "workholding_multifidelity",
                "operating_rpm": 8000.0,
                "manufacturer_max_rpm": 10000.0,
                "min_clamping_force_kn": 25.0,
                "max_mass_kg": 4.5,
                "max_runout_um": 14.0,
                "max_brep_finalists": 2,
                "commit_best_candidate": true
            }),
        );
        assert_eq!(r_opt["result"]["isError"], false);
        assert_eq!(p_opt["ok"], true, "{p_opt}");
        assert_eq!(p_opt["committed"], true);
        assert!(p_opt["stage3_verified_count"].as_u64().unwrap() >= 1);

        // 2. Verify committed winning workholding chuck with full Engineering Evidence Graph
        let (r_ver, p_ver) = call_json(
            &mut srv,
            3,
            "cad_verify_engineering",
            json!({
                "build_evidence_graph": true,
                "coupled_scenario": {
                    "operating_rpm": 8000.0,
                    "manufacturer_max_rpm": 10000.0,
                    "delta_temp_k": 20.0,
                    "axial_draw_force": 44000.0,
                    "cutting_torque": 100.0,
                    "axial_cutting_force": 2000.0,
                    "workpiece_od": 40.0,
                    "workpiece_id": 20.0,
                    "workpiece_material": "AlloySteel42CrMo4",
                    "workpiece_friction_mu": 0.22,
                    "min_wall": 2.5,
                    "target_max_tir_um": 14.0,
                    "overhang": 40.0,
                    "bearing_stiffness_n_mm": 240000.0,
                    "spin_axis": "Y"
                }
            }),
        );
        assert_eq!(r_ver["result"]["isError"], false);
        assert_eq!(p_ver["evidence_graph"]["release_allowed"], true, "{p_ver}");
        assert_eq!(
            p_ver["evidence_graph"]["graph_certificate_sha256"]
                .as_str()
                .unwrap()
                .len(),
            64
        );
    }

    #[test]
    fn dfm_ignores_90deg_concave_fillet_as_deep_bore_on_haltewinkel_m8() {
        let mut srv = McpServer::new(AgentSession::new_sample_flange());
        let path = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/haltewinkel_m8.hcad");
        let (r_open, _) = call_json(
            &mut srv,
            1,
            "cad_open",
            json!({ "path": path.to_string_lossy() }),
        );
        assert_eq!(r_open["result"]["isError"], false);

        let (r_dfm, p_dfm) = call_json(&mut srv, 2, "cad_dfm_check", json!({}));
        assert_eq!(r_dfm["result"]["isError"], false);
        assert_eq!(
            p_dfm["detected_bore_count"].as_u64().unwrap(),
            3,
            "expected exactly 3 real bores (2x Ø8.4 + 1x M8 Ø6.8), excluding R4 L-fillet: {p_dfm}"
        );
        assert_eq!(
            p_dfm["dfm_score"].as_i64().unwrap(),
            100,
            "haltewinkel_m8 with R4 fillet and 0.8 mm chamfers must score 100/A: {p_dfm}"
        );
        assert!(
            p_dfm["risk_flags"].as_array().unwrap().is_empty(),
            "concave fillet must not emit DEEP_HOLE_ASPECT_RATIO: {p_dfm}"
        );
    }

    #[test]
    fn mcp_v17_4_wiring_cam2_digital_twin_and_telemetry_within_36_tools() {
        let mut srv = McpServer::new(AgentSession::new_sample_flange());
        let list = srv
            .handle_message(&json!({ "jsonrpc": "2.0", "id": 1, "method": "tools/list" }))
            .unwrap();
        assert_eq!(list["result"]["tools"].as_array().unwrap().len(), 36);

        // 1. cad_get_state exposes live OCCT/RSS memory_telemetry + occt_mutex + stale-geometry state
        let (r_st, p_st) = call_json(&mut srv, 2, "cad_get_state", json!({}));
        assert_eq!(r_st["result"]["isError"], false);
        assert!(
            p_st["memory_telemetry"]["memory_budget_bytes"]
                .as_u64()
                .unwrap()
                > 0
        );
        assert!(
            p_st["memory_telemetry"]["occt_mutex"]["acquisitions"]
                .as_u64()
                .unwrap()
                > 0
        );
        assert_eq!(p_st["geometry_stale"], false);
        assert!(p_st["blocked_feature_ids"].as_array().unwrap().is_empty());

        // 2. cad_inspect_topology exposes persistent tnp_key per face + split_ancestry
        let (r_top, p_top) = call_json(&mut srv, 3, "cad_inspect_topology", json!({}));
        assert_eq!(r_top["result"]["isError"], false);
        assert!(p_top["faces"][0]["tnp_key"].is_object());
        assert!(p_top["split_ancestry"].is_array());

        // 3. cad_cam_generate wires CAM 2.0 adaptive trochoidal + NC syntax + 5-axis kinematics + Tri-Dexel
        let (r_cam, p_cam) = call_json(
            &mut srv,
            4,
            "cad_cam_generate",
            json!({
                "controller": "fanuc",
                "enable_adaptive_trochoidal": true
            }),
        );
        assert_eq!(r_cam["result"]["isError"], false);
        assert!(
            p_cam["safety_report"]["nc_syntax_verified_blocks"]
                .as_u64()
                .unwrap()
                > 10
        );
        assert_eq!(p_cam["safety_report"]["kinematics_5axis"]["passed"], true);
        assert_eq!(
            p_cam["safety_report"]["tridexel_verification"]["safe_for_simulation"],
            true
        );

        // 4. cad_measure cmm_compare accepts full GUM uncertainty_config & defaults probe_uncertainty_um to 2.0
        let positions = &srv.session.last_build.mesh.positions;
        let step = (positions.len() / 12).max(1);
        let pts: Vec<[f64; 3]> = positions
            .iter()
            .step_by(step)
            .take(12)
            .map(|p| [p[0] as f64, p[1] as f64, p[2] as f64])
            .collect();
        let (r_cmm, p_cmm) = call_json(
            &mut srv,
            5,
            "cad_measure",
            json!({
                "mode": "cmm_compare",
                "points_xyz": pts,
                "profile_tolerance_mm": 0.1,
                "align_best_fit": false,
                "uncertainty_config": {
                    "probe_uncertainty_um": 2.0,
                    "thermal_delta_k_uncertainty": 2.0,
                    "thermal_expansion_per_k": 11.5e-6,
                    "characteristic_length_mm": 100.0,
                    "registration_uncertainty_floor_um": 0.5
                }
            }),
        );
        assert_eq!(r_cmm["result"]["isError"], false);
        assert!(
            p_cmm["uncertainty_budget"]["thermal_uncertainty_um"]
                .as_f64()
                .unwrap()
                > 2.0
        );

        // 5. cad_verify_engineering wires digital_twin_release + physical_validations + HMAC env signing
        let env_key = "HAINBUCH_TEST_V17_4_HMAC_KEY";
        std::env::set_var(env_key, "hainbuch-v17-4-test-secret-key-2026");
        let (r_ver, p_ver) = call_json(
            &mut srv,
            6,
            "cad_verify_engineering",
            json!({
                "validation_policy": "digital_twin_release",
                "hmac_key_id": "QA-V17-4",
                "hmac_secret_env": env_key,
                "physical_validations": [
                    {
                        "node_id": "analysis.clamping_envelope",
                        "test_report_ref": "DIN6386-2026-001",
                        "passed_physical_test": true,
                        "measured_uncertainty": 50.0,
                        "unit": "N"
                    }
                ]
            }),
        );
        std::env::remove_var(env_key);
        assert_eq!(r_ver["result"]["isError"], false);
        assert_eq!(p_ver["evidence_graph"]["signature_key_id"], "QA-V17-4");
        assert_eq!(
            p_ver["evidence_graph"]["certificate_hmac_sha256"]
                .as_str()
                .unwrap()
                .len(),
            64
        );
        assert_eq!(
            p_ver["evidence_graph"]["nodes"]["analysis.clamping_envelope"]
                ["physical_validation_history"]
                .as_array()
                .unwrap()
                .len(),
            1
        );

        // 6. V17.5: unknown workpiece_material MUST be explicitly rejected (never silently defaulted)
        let (r_bad_mat, _) = call_json(
            &mut srv,
            7,
            "cad_tolerance_scan",
            json!({
                "mode": "clamping_curve",
                "workpiece_material": "Unobtainium999"
            }),
        );
        assert_eq!(
            r_bad_mat["result"]["isError"], true,
            "Unknown workpiece_material must fail explicitly instead of defaulting to steel"
        );

        // 7. V17.5: cad_run_fem honors require_3grid_richardson=true on 2-grid run (never false Converged)
        let (r_fem2, p_fem2) = call_json(
            &mut srv,
            8,
            "cad_run_fem",
            json!({
                "adaptive_convergence": true,
                "mesher": "hex8",
                "start_resolution": 5,
                "max_resolution": 7,
                "resolution_step": 2,
                "target_disp_pct": 20.0,
                "target_stress_pct": 30.0,
                "require_3grid_richardson": true,
                "max_gci_disp_pct": 1.0
            }),
        );
        assert_eq!(r_fem2["result"]["isError"], false);
        assert_ne!(
            p_fem2["verdict"], "Converged",
            "2-grid adaptive FEM with require_3grid_richardson=true must not report Converged"
        );
    }

    #[test]
    fn mcp_v19_2_exposes_failure_report_repair_fit_dry_run_cascade_and_step_gvp_status() {
        let mut srv = McpServer::new(AgentSession::new_empty("McpV19_2Repair"));
        let (_, _) = call_json(
            &mut srv,
            1,
            "cad_add_sketch",
            json!({
                "name": "BaseSk",
                "plane": "top",
                "entities": [
                    { "type": "rectangle", "x": -10.0, "y": -10.0, "width": 20.0, "height": 20.0 }
                ]
            }),
        );
        let (_, p_ext) = call_json(
            &mut srv,
            2,
            "cad_add_feature",
            json!({
                "type": "extrude_boss",
                "name": "BaseBox",
                "sketch_id": 1,
                "depth_mm": 20.0
            }),
        );
        assert_eq!(p_ext["ok"], true);
        let (_, p_topo) = call_json(&mut srv, 3, "cad_inspect_topology", json!({}));
        let edge_id = p_topo["edges"][0]["id"].as_u64().expect("edge id");

        // 1. Add oversized fillet with auto_rollback_on_error=false -> diagnostics MUST expose failure_report!
        let (_, p_bad) = call_json(
            &mut srv,
            4,
            "cad_add_feature",
            json!({
                "type": "fillet",
                "name": "BigFillet",
                "edge_ids": [edge_id],
                "radius_mm": 40.0,
                "auto_rollback_on_error": false
            }),
        );
        let fillet_fid = p_bad["feature_id"].as_u64().expect("fillet fid");
        let diag_has_report = p_bad["diagnostics"].as_array().is_some_and(|arr| {
            arr.iter().any(|d| {
                d["feature_id"].as_u64() == Some(fillet_fid) && d["failure_report"].is_object()
            })
        });
        assert!(
            diag_has_report,
            "MCP diagnostics_json MUST include structured failure_report for AI agents"
        );

        // 2. Dry-run suppress on BaseSk (fid 1) MUST compute cascaded_feature_ids!
        let (r_dry, p_dry) = call_json(
            &mut srv,
            5,
            "cad_edit_feature",
            json!({
                "feature_id": 1,
                "action": "suppress",
                "dry_run": true
            }),
        );
        assert_eq!(r_dry["result"]["isError"], false);
        assert_eq!(p_dry["dry_run"], true);
        assert!(
            !p_dry["extra"]["cascaded_feature_ids"]
                .as_array()
                .expect("cascaded array")
                .is_empty(),
            "dry_run suppress MUST populate cascaded_feature_ids"
        );

        // 3. Repair oversized fillet via cad_edit_feature(action='repair_fit') -> GeometricallyVerified!
        let (r_rep, p_rep) = call_json(
            &mut srv,
            6,
            "cad_edit_feature",
            json!({
                "feature_id": fillet_fid,
                "action": "repair_fit"
            }),
        );
        assert_eq!(r_rep["result"]["isError"], false);
        assert_eq!(p_rep["ok"], true);
        assert_eq!(p_rep["committed"], true);
        assert!(
            p_rep["command_receipt"]["repair_verification"]["GeometricallyVerified"].is_object(),
            "repair_fit must return GeometricallyVerified receipt: {p_rep:?}"
        );

        // 4. cad_export(format='step') MUST transparently report caxif_gvp_injected == true!
        let tmp = std::env::temp_dir().join("hainbuch_mcp_v19_2_gvp.step");
        let (r_exp, p_exp) = call_json(
            &mut srv,
            7,
            "cad_export",
            json!({
                "format": "step",
                "path": tmp.to_string_lossy()
            }),
        );
        let _ = std::fs::remove_file(&tmp);
        assert_eq!(r_exp["result"]["isError"], false);
        assert_eq!(p_exp["caxif_gvp_injected"], true);
    }
}
