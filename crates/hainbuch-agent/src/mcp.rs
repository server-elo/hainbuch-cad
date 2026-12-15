//! Model Context Protocol (MCP `2024-11-05`) JSON-RPC 2.0 server over stdio.
//!
//! Designed for multimodal AI coding & engineering agents (Antigravity, Claude Code/Desktop,
//! Cursor, Codex, OpenCode): exposes 15 typed CAD tools, live resources, transactional
//! dry-run/auto-rollback safety, and inline `image/png` rendered 3D viewport feedback.

use crate::session::AgentSession;
use serde_json::{json, Value};

pub const MCP_PROTOCOL_VERSION: &str = "2024-11-05";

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
2. Build geometry parametrically: `cad_add_sketch` -> `cad_add_feature(extrude_boss|extrude_cut|revolve_boss)`.
3. Before referencing faces/edges (for `SketchOnFace`, `parallel_to_face`, `shell`, `fillet`, `chamfer`),
   ALWAYS call `cad_inspect_topology` with geometric filters (`planar_only`, `normal_hint`, `circular_only`)
   instead of guessing numeric IDs.
4. Use `dry_run: true` to test risky features (`fillet`, `shell`, `draft`) before committing.
   By default `auto_rollback_on_error: true` guarantees a failed feature never corrupts the solid.
5. After major steps, call `cad_render_views` (`preset: "quad"` or `"section_z"`) to visually inspect
   the 3D B-Rep geometry directly via the returned inline PNG image.
6. Verify engineering integrity with `cad_run_fem`, export drawings with `cad_generate_drawing`,
   and save/export manufacturing files via `cad_save` (`.hcproj`) & `cad_export` (`.step`/`.stl`/`.iges`).
"#;

pub struct McpServer {
    pub session: AgentSession,
}

impl Default for McpServer {
    fn default() -> Self {
        Self::new(AgentSession::default())
    }
}

impl McpServer {
    pub fn new(session: AgentSession) -> Self {
        Self { session }
    }

    /// Processes a single JSON-RPC 2.0 request line.
    /// Returns `None` for notifications (requests without `"id"`).
    pub fn handle_message(&mut self, msg: &Value) -> Option<Value> {
        let id = msg.get("id").cloned();
        let method = msg.get("method").and_then(|v| v.as_str()).unwrap_or("");
        let params = msg.get("params").cloned().unwrap_or_else(|| json!({}));

        // JSON-RPC notifications have no `id` and expect no reply
        if id.is_none() {
            return None;
        }
        let id_val = id.unwrap();

        match method {
            "initialize" => Some(json!({
                "jsonrpc": "2.0",
                "id": id_val,
                "result": {
                    "protocolVersion": MCP_PROTOCOL_VERSION,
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
                let tool_name = params
                    .get("name")
                    .and_then(|v| v.as_str())
                    .unwrap_or("");
                let arguments = params
                    .get("arguments")
                    .cloned()
                    .unwrap_or_else(|| json!({}));
                let res = self.session.call_tool(tool_name, &arguments);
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

/// Complete JSON Schema catalog for all 15 Hainbuch CAD MCP tools.
pub fn tool_definitions() -> Value {
    json!([
        {
            "name": "cad_new_part",
            "description": "Create a fresh CAD part document (empty or sample_flange template) with optional name and engineering material.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "name": { "type": "string", "description": "Part name (default: 'AgentPart')" },
                    "template": { "type": "string", "enum": ["empty", "sample_flange"], "default": "empty" },
                    "material": { "type": "string", "enum": ["42CrMo4", "6061", "304", "Ti6Al4V", "Brass", "POM"] }
                }
            }
        },
        {
            "name": "cad_open",
            "description": "Open an existing Hainbuch CAD file (.hcad JSON or .hcproj portable ZIP package) and rebuild its OpenCASCADE B-Rep solid.",
            "inputSchema": {
                "type": "object",
                "required": ["path"],
                "properties": {
                    "path": { "type": "string", "description": "Absolute or relative file path (.hcad or .hcproj)" }
                }
            }
        },
        {
            "name": "cad_save",
            "description": "Save the active CAD part to a .hcad JSON file or self-contained .hcproj ZIP archive with SHA-256 manifest.",
            "inputSchema": {
                "type": "object",
                "required": ["path"],
                "properties": {
                    "path": { "type": "string", "description": "Output file path ending in .hcad or .hcproj" }
                }
            }
        },
        {
            "name": "cad_get_state",
            "description": "Inspect the full active part state: mass properties, bounding box, SHA-256 geometry fingerprint, feature tree with dependencies, 6+ reference planes, parameters, and diagnostics.",
            "inputSchema": {
                "type": "object",
                "properties": {}
            }
        },
        {
            "name": "cad_inspect_topology",
            "description": "Query exact 3D OpenCASCADE B-Rep faces and edges with geometric filters (planar, cylindrical, circular, normal vector, Y range) so agents can select face/edge IDs deterministically.",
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
        },
        {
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
        },
        {
            "name": "cad_add_sketch",
            "description": "Create a 2D parametric sketch on one of the 6 standard planes, a user RefPlane (plane_feature_id), or a 3D planar face (face_id). Supports circles, rectangles, constrained_rect, slots, polygons, closed polylines, lines, 3-point arcs, and geometric/dimensional constraints. Returns the solver DOF report.",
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
        },
        {
            "name": "cad_add_feature",
            "description": "Add a 3D modeling feature (extrude_boss, extrude_cut, revolve_boss, hole_wizard, circular_hole_pattern, fillet, chamfer, asymmetric_chamfer, shell, loft_conic, multi_sketch_loft, mirror_body, sweep_pipe, draft, linear_pattern, circular_body_pattern, rib, ref_axis, ref_point, boolean_combine, import_step). Automatically captures topological signatures and supports dry_run & auto_rollback_on_error.",
            "inputSchema": {
                "type": "object",
                "required": ["type"],
                "properties": {
                    "type": { "type": "string" },
                    "name": { "type": "string" },
                    "sketch_id": { "type": "integer" },
                    "depth_mm": { "type": "number" },
                    "radius_mm": { "type": "number" },
                    "distance_mm": { "type": "number" },
                    "dist1_mm": { "type": "number" },
                    "dist2_mm": { "type": "number" },
                    "thickness_mm": { "type": "number" },
                    "diameter_mm": { "type": "number" },
                    "edge_ids": { "type": "array", "items": { "type": "integer" } },
                    "remove_face_ids": { "type": "array", "items": { "type": "integer" } },
                    "plane": { "type": "string" },
                    "symmetric": { "type": "boolean" },
                    "reverse": { "type": "boolean" },
                    "through_all": { "type": "boolean" },
                    "dry_run": { "type": "boolean", "default": false },
                    "auto_rollback_on_error": { "type": "boolean", "default": true }
                },
                "additionalProperties": true
            }
        },
        {
            "name": "cad_edit_feature",
            "description": "Modify an existing feature in the feature tree: suppress, unsuppress, rename, DAG-checked move, DAG-checked delete, or update parameters (set_fields).",
            "inputSchema": {
                "type": "object",
                "required": ["feature_id", "action"],
                "properties": {
                    "feature_id": { "type": "integer" },
                    "action": { "type": "string", "enum": ["suppress", "unsuppress", "rename", "move", "delete", "set_fields"] },
                    "name": { "type": "string" },
                    "target_index": { "type": "integer" },
                    "fields": { "type": "object" },
                    "dry_run": { "type": "boolean", "default": false },
                    "auto_rollback_on_error": { "type": "boolean", "default": true }
                }
            }
        },
        {
            "name": "cad_set_parameter",
            "description": "Create or update a global parametric equation/variable and bind feature fields to expressions (e.g. 'H = 40', bind feature #2 depth_mm to 'H * 1.5').",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "name": { "type": "string" },
                    "expr": { "type": "string" },
                    "unit": { "type": "string", "default": "mm" },
                    "comment": { "type": "string" },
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
        },
        {
            "name": "cad_undo_redo",
            "description": "Undo or redo the last committed CAD document mutation and rebuild the 3D solid.",
            "inputSchema": {
                "type": "object",
                "required": ["action"],
                "properties": {
                    "action": { "type": "string", "enum": ["undo", "redo"] }
                }
            }
        },
        {
            "name": "cad_render_views",
            "description": "Render the active 3D B-Rep solid headlessly (zero-GPU software rasterizer) and return BOTH metadata JSON and an inline PNG image (quad 4-view engineering sheet, single orthographic/isometric view, or true OpenCASCADE half-section).",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "preset": { "type": "string", "enum": ["quad", "iso", "front", "back", "top", "bottom", "right", "left", "section_z", "section_x"], "default": "quad" },
                    "width": { "type": "integer", "default": 960 },
                    "height": { "type": "integer", "default": 720 },
                    "output_path": { "type": "string", "description": "Optional file path to also save the rendered PNG on disk" }
                }
            }
        },
        {
            "name": "cad_run_fem",
            "description": "Run linear-static 3D Finite Element Analysis (Conformal Tet4 via Gmsh or Voxel Hex8) and return von Mises stress, displacement, safety factor, and convergence warnings.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "mesher": { "type": "string", "enum": ["auto", "tet4", "hex8"], "default": "auto" },
                    "grid_resolution": { "type": "integer", "default": 10 },
                    "fixed_side": { "type": "string", "enum": ["bottom", "top", "left", "right", "back", "front"], "default": "bottom" },
                    "load_side": { "type": "string", "enum": ["bottom", "top", "left", "right", "back", "front"], "default": "top" },
                    "force_n": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 }
                }
            }
        },
        {
            "name": "cad_generate_drawing",
            "description": "Generate a 2D HLR engineering drawing (front, top, right, iso, optional OCCT section view) and export to SVG, PDF, or DXF.",
            "inputSchema": {
                "type": "object",
                "required": ["output_path"],
                "properties": {
                    "format": { "type": "string", "enum": ["svg", "pdf", "dxf"], "default": "svg" },
                    "output_path": { "type": "string" },
                    "title": { "type": "string" },
                    "part_number": { "type": "string" },
                    "revision": { "type": "string" },
                    "sheet_size": { "type": "string", "enum": ["A4", "A3"], "default": "A4" },
                    "include_section_view": { "type": "boolean", "default": true },
                    "show_hidden_lines": { "type": "boolean", "default": true }
                }
            }
        },
        {
            "name": "cad_export",
            "description": "Export the active 3D B-Rep solid to STEP (ISO 10303), STL mesh, IGES, or native OpenCASCADE BREP along with its SHA-256 geometry fingerprint.",
            "inputSchema": {
                "type": "object",
                "required": ["output_path"],
                "properties": {
                    "format": { "type": "string", "enum": ["step", "stl", "iges", "brep"] },
                    "output_path": { "type": "string" },
                    "deflection": { "type": "number", "default": 0.1 }
                }
            }
        }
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
        assert_eq!(list["result"]["tools"].as_array().unwrap().len(), 15);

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
        let vol = ext_payload["mass_properties"]["volume_mm3"].as_f64().unwrap();
        assert!((vol - 48_000.0).abs() < 10.0, "expected 48000 mm^3, got {vol}");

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
        assert_eq!(srv.session.doc.features.len(), feat_count_before, "dry_run must not mutate doc");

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
        assert_eq!(content_arr.len(), 2, "render must return text JSON + inline PNG image block");
        assert_eq!(content_arr[1]["type"], "image");
        assert_eq!(content_arr[1]["mimeType"], "image/png");
        assert!(content_arr[1]["data"].as_str().unwrap().starts_with("iVBORw0KGgo"));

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
}
