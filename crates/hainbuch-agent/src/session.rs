//! Stateful transactional CAD session providing 15 typed, schema-driven tools for AI agents
//! (via MCP `hainbuch-mcp` or headless JSON CLI `hainbuch-cli`).

use crate::render::{encode_base64, render_part_png, RenderViewPreset};
use hainbuch_core::drawing::{
    compute_part_model_fingerprint, export_drawing_dxf, export_drawing_pdf, generate_drawing,
    render_drawing_svg, DrawingDocument, SheetSize,
};
use hainbuch_core::fem::{run_fem_analysis, BoundarySide, FemConfig, FemMesherKind};
use hainbuch_core::project::ProjectPackage;
use hainbuch_core::{
    BasePlane, BooleanOp, DependencyGraph, EdgeSignature, FaceSignature, FeatureId, FeatureKind,
    MaterialKind, PartDocument, PlaneRef, RebuildCache, RebuildOutput, RefPlaneDef, Severity,
    UndoHistory,
};
use hainbuch_sketch::{EntityId, Sketch2D, SketchConstraint};
use serde_json::{json, Value};
use std::path::PathBuf;

/// Structured outcome of a single agent tool call.
#[derive(Debug, Clone)]
pub struct ToolResult {
    pub payload: Value,
    pub image_png_base64: Option<String>,
    pub is_error: bool,
}

impl ToolResult {
    pub fn ok(payload: Value) -> Self {
        Self {
            payload,
            image_png_base64: None,
            is_error: false,
        }
    }

    pub fn ok_with_image(payload: Value, png_base64: String) -> Self {
        Self {
            payload,
            image_png_base64: Some(png_base64),
            is_error: false,
        }
    }

    pub fn err(message: impl Into<String>, details: Value) -> Self {
        Self {
            payload: json!({
                "ok": false,
                "error": message.into(),
                "details": details,
            }),
            image_png_base64: None,
            is_error: true,
        }
    }
}

/// Active headless CAD session for one agent conversation or CLI invocation.
pub struct AgentSession {
    pub doc: PartDocument,
    pub cache: RebuildCache,
    pub history: UndoHistory,
    pub last_build: RebuildOutput,
    pub deflection: f64,
    pub last_drawing: Option<DrawingDocument>,
}

impl Default for AgentSession {
    fn default() -> Self {
        Self::new_empty("AgentPart")
    }
}

impl AgentSession {
    pub fn new_empty(name: impl Into<String>) -> Self {
        let doc = PartDocument::empty(name);
        let mut cache = RebuildCache::default();
        let last_build = doc.rebuild_incremental(&mut cache, 0.22);
        Self {
            doc,
            cache,
            history: UndoHistory::default(),
            last_build,
            deflection: 0.22,
            last_drawing: None,
        }
    }

    pub fn new_sample_flange() -> Self {
        let doc = PartDocument::sample_hainbuch_flange();
        let mut cache = RebuildCache::default();
        let last_build = doc.rebuild_incremental(&mut cache, 0.22);
        Self {
            doc,
            cache,
            history: UndoHistory::default(),
            last_build,
            deflection: 0.22,
            last_drawing: None,
        }
    }

    pub fn rebuild(&mut self) {
        self.last_build = self
            .doc
            .rebuild_incremental(&mut self.cache, self.deflection);
    }

    /// Dispatches any of the 15 official Hainbuch CAD agent tools by name.
    pub fn call_tool(&mut self, name: &str, args: &Value) -> ToolResult {
        match name {
            "cad_new_part" => self.tool_new_part(args),
            "cad_open" => self.tool_open(args),
            "cad_save" => self.tool_save(args),
            "cad_get_state" => self.tool_get_state(),
            "cad_inspect_topology" => self.tool_inspect_topology(args),
            "cad_add_ref_plane" => self.tool_add_ref_plane(args),
            "cad_add_sketch" => self.tool_add_sketch(args),
            "cad_add_feature" => self.tool_add_feature(args),
            "cad_edit_feature" => self.tool_edit_feature(args),
            "cad_set_parameter" => self.tool_set_parameter(args),
            "cad_undo_redo" => self.tool_undo_redo(args),
            "cad_render_views" => self.tool_render_views(args),
            "cad_run_fem" => self.tool_run_fem(args),
            "cad_generate_drawing" => self.tool_generate_drawing(args),
            "cad_export" => self.tool_export(args),
            _ => ToolResult::err(format!("Unknown CAD tool '{name}'"), json!({})),
        }
    }

    fn model_fingerprint(&self) -> Option<String> {
        self.last_build.solid.as_ref().map(|s| {
            compute_part_model_fingerprint(
                &self.doc,
                Some(s),
                &self.last_build.mass_props,
                &self.last_build.mesh,
            )
        })
    }

    fn diagnostics_json(out: &RebuildOutput) -> Value {
        Value::Array(
            out.diagnostics
                .iter()
                .map(|d| {
                    json!({
                        "feature_id": d.feature_id,
                        "severity": format!("{:?}", d.severity),
                        "code": format!("{:?}", d.code),
                        "kernel_code": d.kernel_code.map(|k| format!("{k:?}")),
                        "message": d.message,
                    })
                })
                .collect(),
        )
    }

    fn mass_props_json(out: &RebuildOutput) -> Value {
        let mp = &out.mass_props;
        json!({
            "has_solid": out.solid.is_some(),
            "volume_mm3": mp.volume_mm3,
            "surface_area_mm2": mp.surface_area_mm2,
            "mass_grams": out.mass_grams,
            "center_of_mass_mm": mp.center_of_mass,
            "bbox_min_mm": mp.bbox_min,
            "bbox_max_mm": mp.bbox_max,
            "bbox_size_mm": [
                mp.bbox_max[0] - mp.bbox_min[0],
                mp.bbox_max[1] - mp.bbox_min[1],
                mp.bbox_max[2] - mp.bbox_min[2],
            ],
            "face_count": out.mesh.faces.len(),
            "edge_count": out.mesh.edges.len(),
            "triangle_count": out.mesh.indices.len() / 3,
        })
    }

    fn state_summary_json(&self) -> Value {
        let dag = DependencyGraph::build(&self.doc.features);
        let features: Vec<Value> = self
            .doc
            .features
            .iter()
            .enumerate()
            .map(|(idx, f)| {
                let deps: Vec<FeatureId> = dag.parents_of(f.id).to_vec();
                let sk_report = self.last_build.sketch_reports.get(&f.id).map(|r| {
                    json!({
                        "status": format!("{:?}", r.status),
                        "dof": r.degrees_of_freedom,
                        "max_residual": r.max_residual,
                        "conflicting_constraints": r.conflicting_constraints,
                        "redundant_constraints": r.redundant_constraints,
                    })
                });
                json!({
                    "index": idx,
                    "id": f.id,
                    "name": f.name,
                    "badge": f.icon(),
                    "suppressed": f.suppressed,
                    "explicit_deps": deps,
                    "sketch_report": sk_report,
                })
            })
            .collect();

        let planes: Vec<Value> = self
            .last_build
            .resolved_planes
            .iter()
            .map(|p| {
                json!({
                    "name": p.name,
                    "is_standard": p.is_standard,
                    "feature_id": p.feature_id,
                    "base_plane": p.base_plane.map(|b| format!("{b:?}")),
                    "origin": p.frame.origin,
                    "u_axis": p.frame.u_axis,
                    "v_axis": p.frame.v_axis,
                    "normal": p.frame.normal,
                    "visible": p.visible,
                })
            })
            .collect();

        let params: Vec<Value> = self
            .doc
            .parameters
            .iter()
            .map(|p| {
                json!({
                    "name": p.name,
                    "expr": p.expr,
                    "value": self.last_build.resolved_parameters.get(&p.name).copied(),
                    "unit": p.unit,
                    "comment": p.comment,
                })
            })
            .collect();

        let bindings: Vec<Value> = self
            .doc
            .parameter_bindings
            .iter()
            .map(|b| {
                json!({
                    "feature_id": b.feature_id,
                    "field": b.field,
                    "expr": b.expr,
                })
            })
            .collect();

        json!({
            "ok": !self.last_build.has_errors(),
            "part_name": self.doc.name,
            "material": format!("{:?}", self.doc.material),
            "material_label": self.doc.material.name(),
            "model_fingerprint_sha256": self.model_fingerprint(),
            "mass_properties": Self::mass_props_json(&self.last_build),
            "features": features,
            "reference_planes": planes,
            "parameters": params,
            "parameter_bindings": bindings,
            "diagnostics": Self::diagnostics_json(&self.last_build),
            "can_undo": self.history.can_undo(),
            "can_redo": self.history.can_redo(),
        })
    }

    /// Helper: executes a transactional mutation on `self.doc` supporting both `dry_run`
    /// and `auto_rollback_on_error` (default `true`).
    fn run_transactional<F>(
        &mut self,
        dry_run: bool,
        auto_rollback: bool,
        mutate: F,
    ) -> Result<(Option<FeatureId>, Value), ToolResult>
    where
        F: FnOnce(&mut PartDocument) -> Result<(Option<FeatureId>, Value), String>,
    {
        let prev_doc = self.doc.clone();
        let prev_err_count = self
            .last_build
            .diagnostics
            .iter()
            .filter(|d| d.severity == Severity::Error)
            .count();

        let mut working = self.doc.clone();
        let (created_id, extra) = match mutate(&mut working) {
            Ok(v) => v,
            Err(msg) => {
                return Err(ToolResult::err(msg, json!({ "rolled_back": true })));
            }
        };

        let test_out = if dry_run {
            let mut dry_cache = RebuildCache::default();
            working.rebuild_incremental(&mut dry_cache, self.deflection)
        } else {
            working.rebuild_incremental(&mut self.cache, self.deflection)
        };
        let new_err_count = test_out
            .diagnostics
            .iter()
            .filter(|d| d.severity == Severity::Error)
            .count();
        let new_feature_failed = created_id
            .map(|fid| {
                test_out
                    .diagnostics
                    .iter()
                    .any(|d| d.feature_id == fid && d.severity == Severity::Error)
            })
            .unwrap_or(false);
        let failed = new_feature_failed || new_err_count > prev_err_count;

        if dry_run {
            return Ok((
                created_id,
                json!({
                    "ok": !failed,
                    "dry_run": true,
                    "committed": false,
                    "feature_id": created_id,
                    "extra": extra,
                    "mass_properties": Self::mass_props_json(&test_out),
                    "diagnostics": Self::diagnostics_json(&test_out),
                }),
            ));
        }

        if failed && auto_rollback {
            // Preserve valid solid & history untouched; clear cache so next rebuild re-seeds cleanly
            self.cache.clear();
            return Err(ToolResult::err(
                "Operation produced CAD errors and was automatically rolled back",
                json!({
                    "rolled_back": true,
                    "attempted_feature_id": created_id,
                    "diagnostics": Self::diagnostics_json(&test_out),
                }),
            ));
        }

        self.history.push(prev_doc);
        self.doc = working;
        self.last_build = test_out;

        Ok((
            created_id,
            json!({
                "ok": !failed,
                "dry_run": false,
                "committed": true,
                "rolled_back": false,
                "feature_id": created_id,
                "extra": extra,
                "mass_properties": Self::mass_props_json(&self.last_build),
                "diagnostics": Self::diagnostics_json(&self.last_build),
            }),
        ))
    }

    // -------------------------------------------------------------------------
    // Tool 1: cad_new_part
    // -------------------------------------------------------------------------
    fn tool_new_part(&mut self, args: &Value) -> ToolResult {
        let template = args
            .get("template")
            .and_then(|v| v.as_str())
            .unwrap_or("empty");
        let name = args
            .get("name")
            .and_then(|v| v.as_str())
            .unwrap_or("AgentPart");

        self.history.push(self.doc.clone());
        self.doc = match template.to_ascii_lowercase().as_str() {
            "sample_flange" | "flange" | "hainbuch_flange" => {
                let mut d = PartDocument::sample_hainbuch_flange();
                if args.get("name").is_some() {
                    d.name = name.to_string();
                }
                d
            }
            _ => PartDocument::empty(name),
        };
        if let Some(mat_str) = args.get("material").and_then(|v| v.as_str()) {
            if let Some(m) = parse_material(mat_str) {
                self.doc.material = m;
            } else {
                return ToolResult::err(
                    format!("Unknown material '{mat_str}'"),
                    json!({ "valid": ["42CrMo4", "6061", "304", "Ti6Al4V", "Brass", "POM"] }),
                );
            }
        }
        self.cache = RebuildCache::default();
        self.rebuild();
        ToolResult::ok(self.state_summary_json())
    }

    // -------------------------------------------------------------------------
    // Tool 2: cad_open
    // -------------------------------------------------------------------------
    fn tool_open(&mut self, args: &Value) -> ToolResult {
        let Some(path_str) = args.get("path").and_then(|v| v.as_str()) else {
            return ToolResult::err("Missing required 'path' string", json!({}));
        };
        let path = PathBuf::from(path_str);
        let ext = path
            .extension()
            .and_then(|s| s.to_str())
            .unwrap_or("")
            .to_ascii_lowercase();

        let loaded = if ext == "hcproj" {
            let extract_dir = std::env::temp_dir().join("hainbuch_agent_hcproj");
            match ProjectPackage::open_hcproj(&path, &extract_dir) {
                Ok(pkg) => {
                    self.last_drawing = pkg.drawing;
                    pkg.part
                }
                Err(e) => return ToolResult::err(format!("Failed to open .hcproj: {e}"), json!({})),
            }
        } else {
            match PartDocument::load_from_file(&path) {
                Ok(doc) => doc,
                Err(e) => return ToolResult::err(format!("Failed to open .hcad: {e}"), json!({})),
            }
        };

        self.history.push(self.doc.clone());
        self.doc = loaded;
        self.cache = RebuildCache::default();
        self.rebuild();
        ToolResult::ok(self.state_summary_json())
    }

    // -------------------------------------------------------------------------
    // Tool 3: cad_save
    // -------------------------------------------------------------------------
    fn tool_save(&self, args: &Value) -> ToolResult {
        let Some(path_str) = args.get("path").and_then(|v| v.as_str()) else {
            return ToolResult::err("Missing required 'path' string", json!({}));
        };
        let path = PathBuf::from(path_str);
        if let Some(parent) = path.parent() {
            if !parent.as_os_str().is_empty() {
                let _ = std::fs::create_dir_all(parent);
            }
        }
        let ext = path
            .extension()
            .and_then(|s| s.to_str())
            .unwrap_or("")
            .to_ascii_lowercase();

        if ext == "hcproj" {
            let pkg = ProjectPackage::from_part(self.doc.clone(), self.last_drawing.clone(), None);
            match pkg.save_hcproj(&path) {
                Ok(manifest) => ToolResult::ok(json!({
                    "ok": true,
                    "format": "hcproj",
                    "path": path.to_string_lossy(),
                    "model_fingerprint_sha256": self.model_fingerprint(),
                    "manifest_entries": manifest.sha256_inventory.len(),
                })),
                Err(e) => ToolResult::err(format!("Failed to save .hcproj: {e}"), json!({})),
            }
        } else {
            match self.doc.save_to_file(&path) {
                Ok(()) => ToolResult::ok(json!({
                    "ok": true,
                    "format": "hcad",
                    "path": path.to_string_lossy(),
                    "model_fingerprint_sha256": self.model_fingerprint(),
                })),
                Err(e) => ToolResult::err(format!("Failed to save .hcad: {e}"), json!({})),
            }
        }
    }

    // -------------------------------------------------------------------------
    // Tool 4: cad_get_state
    // -------------------------------------------------------------------------
    fn tool_get_state(&self) -> ToolResult {
        ToolResult::ok(self.state_summary_json())
    }

    // -------------------------------------------------------------------------
    // Tool 5: cad_inspect_topology
    // -------------------------------------------------------------------------
    fn tool_inspect_topology(&self, args: &Value) -> ToolResult {
        let kind = args.get("kind").and_then(|v| v.as_str()).unwrap_or("both");
        let planar_only = args
            .get("planar_only")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        let cylindrical_only = args
            .get("cylindrical_only")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        let circular_only = args
            .get("circular_only")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        let normal_hint = parse_vec3_opt(args.get("normal_hint"));
        let normal_dot_min = args
            .get("normal_dot_min")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.7);
        let min_y = args.get("min_y").and_then(|v| v.as_f64());
        let max_y = args.get("max_y").and_then(|v| v.as_f64());
        let limit = args.get("limit").and_then(|v| v.as_u64()).unwrap_or(64) as usize;

        let include_faces = matches!(kind, "both" | "faces" | "face");
        let include_edges = matches!(kind, "both" | "edges" | "edge");

        let faces: Vec<Value> = if include_faces {
            self.last_build
                .mesh
                .faces
                .iter()
                .filter(|f| {
                    if planar_only && !f.is_planar {
                        return false;
                    }
                    if cylindrical_only && !f.is_cylindrical {
                        return false;
                    }
                    if let Some(nh) = normal_hint {
                        let nlen = (nh[0] * nh[0] + nh[1] * nh[1] + nh[2] * nh[2]).sqrt();
                        if nlen > 1e-6 {
                            let dot = (f.normal[0] as f64 * nh[0]
                                + f.normal[1] as f64 * nh[1]
                                + f.normal[2] as f64 * nh[2])
                                / nlen;
                            if dot < normal_dot_min {
                                return false;
                            }
                        }
                    }
                    if let Some(lo) = min_y {
                        if (f.centroid[1] as f64) < lo {
                            return false;
                        }
                    }
                    if let Some(hi) = max_y {
                        if (f.centroid[1] as f64) > hi {
                            return false;
                        }
                    }
                    true
                })
                .take(limit)
                .map(|f| {
                    json!({
                        "id": f.id,
                        "surface_type": format!("{:?}", f.surface_type),
                        "is_planar": f.is_planar,
                        "is_cylindrical": f.is_cylindrical,
                        "radius_mm": f.radius_mm,
                        "area_mm2": f.area_mm2,
                        "centroid_mm": f.centroid,
                        "normal": f.normal,
                        "bbox_min_mm": f.bbox_min,
                        "bbox_max_mm": f.bbox_max,
                    })
                })
                .collect()
        } else {
            Vec::new()
        };

        let edges: Vec<Value> = if include_edges {
            self.last_build
                .mesh
                .edges
                .iter()
                .filter(|e| {
                    if circular_only && !e.is_circular {
                        return false;
                    }
                    if let Some(lo) = min_y {
                        if (e.midpoint[1] as f64) < lo {
                            return false;
                        }
                    }
                    if let Some(hi) = max_y {
                        if (e.midpoint[1] as f64) > hi {
                            return false;
                        }
                    }
                    true
                })
                .take(limit)
                .map(|e| {
                    json!({
                        "id": e.id,
                        "curve_type": format!("{:?}", e.curve_type),
                        "is_circular": e.is_circular,
                        "radius_mm": e.radius_mm,
                        "length_mm": e.length_mm,
                        "midpoint_mm": e.midpoint,
                        "tangent": e.tangent,
                        "face_ids": e.face_ids,
                        "bbox_min_mm": e.bbox_min,
                        "bbox_max_mm": e.bbox_max,
                    })
                })
                .collect()
        } else {
            Vec::new()
        };

        ToolResult::ok(json!({
            "ok": true,
            "has_solid": self.last_build.solid.is_some(),
            "total_faces": self.last_build.mesh.faces.len(),
            "total_edges": self.last_build.mesh.edges.len(),
            "matched_faces": faces.len(),
            "matched_edges": edges.len(),
            "faces": faces,
            "edges": edges,
        }))
    }

    // -------------------------------------------------------------------------
    // Tool 6: cad_add_ref_plane
    // -------------------------------------------------------------------------
    fn tool_add_ref_plane(&mut self, args: &Value) -> ToolResult {
        let name = args
            .get("name")
            .and_then(|v| v.as_str())
            .unwrap_or("Ebene")
            .to_string();
        let mode = args
            .get("mode")
            .and_then(|v| v.as_str())
            .unwrap_or("offset_angle");
        let visible = args
            .get("visible")
            .and_then(|v| v.as_bool())
            .unwrap_or(true);
        let dry_run = args
            .get("dry_run")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        let auto_rollback = args
            .get("auto_rollback_on_error")
            .and_then(|v| v.as_bool())
            .unwrap_or(true);

        let (plane_ref, def) = match mode {
            "offset_angle" => {
                let base = parse_base_plane(
                    args.get("base_plane")
                        .and_then(|v| v.as_str())
                        .unwrap_or("top"),
                )
                .unwrap_or(BasePlane::Top);
                let parent_plane_id = args
                    .get("parent_plane_id")
                    .and_then(|v| v.as_u64())
                    .map(|v| v as FeatureId);
                let offset_mm = args.get("offset_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
                let angle_deg = args.get("angle_deg").and_then(|v| v.as_f64()).unwrap_or(0.0);
                let angle_v_deg = args
                    .get("angle_v_deg")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(0.0);
                (
                    PlaneRef::with_angle(base, offset_mm, angle_deg),
                    RefPlaneDef::OffsetAngle {
                        parent_plane_id,
                        base,
                        offset_mm,
                        angle_deg,
                        angle_v_deg,
                    },
                )
            }
            "parallel_to_face" => {
                let Some(fid) = args.get("face_id").and_then(|v| v.as_u64()).map(|v| v as u32) else {
                    return ToolResult::err("parallel_to_face requires integer 'face_id'", json!({}));
                };
                let Some(fi) = self.last_build.mesh.faces.iter().find(|f| f.id == fid) else {
                    return ToolResult::err(
                        format!("Face #{fid} not found in active solid"),
                        json!({}),
                    );
                };
                let offset_mm = args.get("offset_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
                (
                    PlaneRef::new(BasePlane::Top, offset_mm),
                    RefPlaneDef::ParallelToFace {
                        face_id: fid,
                        face_signature: FaceSignature::from(fi),
                        offset_mm,
                    },
                )
            }
            "midplane_between_faces" => {
                let (Some(f1), Some(f2)) = (
                    args.get("face1_id").and_then(|v| v.as_u64()).map(|v| v as u32),
                    args.get("face2_id").and_then(|v| v.as_u64()).map(|v| v as u32),
                ) else {
                    return ToolResult::err(
                        "midplane_between_faces requires 'face1_id' and 'face2_id'",
                        json!({}),
                    );
                };
                let (Some(fi1), Some(fi2)) = (
                    self.last_build.mesh.faces.iter().find(|f| f.id == f1),
                    self.last_build.mesh.faces.iter().find(|f| f.id == f2),
                ) else {
                    return ToolResult::err("One or both face IDs not found in active solid", json!({}));
                };
                (
                    PlaneRef::new(BasePlane::Top, 0.0),
                    RefPlaneDef::MidplaneBetweenFaces {
                        face1_id: f1,
                        face1_signature: FaceSignature::from(fi1),
                        face2_id: f2,
                        face2_signature: FaceSignature::from(fi2),
                    },
                )
            }
            "tangent_to_cylinder" => {
                let Some(fid) = args.get("face_id").and_then(|v| v.as_u64()).map(|v| v as u32) else {
                    return ToolResult::err("tangent_to_cylinder requires cylindrical 'face_id'", json!({}));
                };
                let Some(fi) = self.last_build.mesh.faces.iter().find(|f| f.id == fid) else {
                    return ToolResult::err(format!("Face #{fid} not found in active solid"), json!({}));
                };
                let angle_deg = args.get("angle_deg").and_then(|v| v.as_f64()).unwrap_or(0.0);
                (
                    PlaneRef::new(BasePlane::Right, 0.0),
                    RefPlaneDef::TangentToCylinder {
                        face_id: fid,
                        face_signature: FaceSignature::from(fi),
                        angle_deg,
                    },
                )
            }
            "through_three_points" => {
                let (Some(p1), Some(p2), Some(p3)) = (
                    parse_vec3_opt(args.get("p1")),
                    parse_vec3_opt(args.get("p2")),
                    parse_vec3_opt(args.get("p3")),
                ) else {
                    return ToolResult::err(
                        "through_three_points requires 3D arrays 'p1', 'p2', 'p3'",
                        json!({}),
                    );
                };
                (
                    PlaneRef::new(BasePlane::Top, 0.0),
                    RefPlaneDef::ThroughThreePoints { p1, p2, p3 },
                )
            }
            other => {
                return ToolResult::err(
                    format!("Unknown ref plane mode '{other}'"),
                    json!({ "valid": ["offset_angle", "parallel_to_face", "midplane_between_faces", "tangent_to_cylinder", "through_three_points"] }),
                );
            }
        };

        let kind = FeatureKind::RefPlane {
            plane: plane_ref,
            definition: Some(def),
            visible,
        };
        match self.run_transactional(dry_run, auto_rollback, |doc| {
            let fid = doc.push_feature(name, kind);
            Ok((Some(fid), json!({ "mode": mode })))
        }) {
            Ok((_fid, payload)) => ToolResult::ok(payload),
            Err(err_res) => err_res,
        }
    }

    // -------------------------------------------------------------------------
    // Tool 7: cad_add_sketch
    // -------------------------------------------------------------------------
    fn tool_add_sketch(&mut self, args: &Value) -> ToolResult {
        let name = args
            .get("name")
            .and_then(|v| v.as_str())
            .unwrap_or("Skizze")
            .to_string();
        let dry_run = args
            .get("dry_run")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        let auto_rollback = args
            .get("auto_rollback_on_error")
            .and_then(|v| v.as_bool())
            .unwrap_or(true);

        let mut sketch = Sketch2D::new();
        let mut created_entities: Vec<Value> = Vec::new();

        if let Some(ents) = args.get("entities").and_then(|v| v.as_array()) {
            for (idx, item) in ents.iter().enumerate() {
                let kind = item
                    .get("type")
                    .and_then(|v| v.as_str())
                    .unwrap_or("");
                let construction = item
                    .get("construction")
                    .and_then(|v| v.as_bool())
                    .unwrap_or(false);
                match kind {
                    "circle" => {
                        let cx = item.get("cx").and_then(|v| v.as_f64()).unwrap_or(0.0);
                        let cy = item.get("cy").and_then(|v| v.as_f64()).unwrap_or(0.0);
                        let radius = match item.get("radius").and_then(|v| v.as_f64()) {
                            Some(r) => r,
                            None => match item.get("diameter").and_then(|v| v.as_f64()) {
                                Some(d) => d * 0.5,
                                None => {
                                    return ToolResult::err(
                                        format!("Entity #{idx} (circle) requires 'radius' or 'diameter'"),
                                        json!({}),
                                    );
                                }
                            },
                        };
                        if !radius.is_finite() || radius <= 0.0 {
                            return ToolResult::err(
                                format!("Entity #{idx} (circle): radius must be finite and > 0"),
                                json!({}),
                            );
                        }
                        let eid = sketch.add_circle(cx, cy, radius, construction);
                        created_entities.push(json!({ "index": idx, "type": "circle", "id": eid }));
                    }
                    "rectangle" => {
                        let cx = item.get("cx").and_then(|v| v.as_f64()).unwrap_or(0.0);
                        let cy = item.get("cy").and_then(|v| v.as_f64()).unwrap_or(0.0);
                        let Some(width) = item.get("width").and_then(|v| v.as_f64()) else {
                            return ToolResult::err(format!("Entity #{idx} (rectangle) requires 'width'"), json!({}));
                        };
                        let Some(height) = item.get("height").and_then(|v| v.as_f64()) else {
                            return ToolResult::err(format!("Entity #{idx} (rectangle) requires 'height'"), json!({}));
                        };
                        if !width.is_finite() || !height.is_finite() || width <= 0.0 || height <= 0.0 {
                            return ToolResult::err(format!("Entity #{idx} (rectangle): width and height must be > 0"), json!({}));
                        }
                        let eid = sketch.add_rectangle(cx, cy, width, height, construction);
                        created_entities.push(json!({ "index": idx, "type": "rectangle", "id": eid }));
                    }
                    "constrained_rect" => {
                        let x0 = item.get("x0").and_then(|v| v.as_f64()).unwrap_or(0.0);
                        let y0 = item.get("y0").and_then(|v| v.as_f64()).unwrap_or(0.0);
                        let Some(width) = item.get("width").and_then(|v| v.as_f64()) else {
                            return ToolResult::err(format!("Entity #{idx} (constrained_rect) requires 'width'"), json!({}));
                        };
                        let Some(height) = item.get("height").and_then(|v| v.as_f64()) else {
                            return ToolResult::err(format!("Entity #{idx} (constrained_rect) requires 'height'"), json!({}));
                        };
                        let ids = sketch.add_constrained_rect(x0, y0, width, height);
                        created_entities.push(json!({ "index": idx, "type": "constrained_rect", "line_ids": ids }));
                    }
                    "slot" => {
                        let x1 = item.get("x1").and_then(|v| v.as_f64()).unwrap_or(-10.0);
                        let y1 = item.get("y1").and_then(|v| v.as_f64()).unwrap_or(0.0);
                        let x2 = item.get("x2").and_then(|v| v.as_f64()).unwrap_or(10.0);
                        let y2 = item.get("y2").and_then(|v| v.as_f64()).unwrap_or(0.0);
                        let width = item.get("width").and_then(|v| v.as_f64()).unwrap_or(8.0);
                        if !width.is_finite() || width <= 0.0 {
                            return ToolResult::err(format!("Entity #{idx} (slot): width must be > 0"), json!({}));
                        }
                        let eid = sketch.add_slot(x1, y1, x2, y2, width, construction);
                        created_entities.push(json!({ "index": idx, "type": "slot", "id": eid }));
                    }
                    "polygon" => {
                        let cx = item.get("cx").and_then(|v| v.as_f64()).unwrap_or(0.0);
                        let cy = item.get("cy").and_then(|v| v.as_f64()).unwrap_or(0.0);
                        let radius = item
                            .get("radius")
                            .and_then(|v| v.as_f64())
                            .unwrap_or(20.0);
                        let sides = item.get("sides").and_then(|v| v.as_u64()).unwrap_or(6) as usize;
                        let ids = sketch.add_polygon(cx, cy, radius, sides, construction);
                        created_entities.push(json!({ "index": idx, "type": "polygon", "line_ids": ids }));
                    }
                    "point" => {
                        let x = item.get("x").and_then(|v| v.as_f64()).unwrap_or(0.0);
                        let y = item.get("y").and_then(|v| v.as_f64()).unwrap_or(0.0);
                        let fixed = item.get("fixed").and_then(|v| v.as_bool()).unwrap_or(false);
                        let eid = sketch.add_point(x, y, fixed);
                        created_entities.push(json!({ "index": idx, "type": "point", "id": eid }));
                    }
                    "line" => {
                        let (p1, p2) = if let (Some(a), Some(b)) = (
                            item.get("start_id").and_then(|v| v.as_u64()),
                            item.get("end_id").and_then(|v| v.as_u64()),
                        ) {
                            (a as EntityId, b as EntityId)
                        } else {
                            let x1 = item.get("x1").and_then(|v| v.as_f64()).unwrap_or(0.0);
                            let y1 = item.get("y1").and_then(|v| v.as_f64()).unwrap_or(0.0);
                            let x2 = item.get("x2").and_then(|v| v.as_f64()).unwrap_or(10.0);
                            let y2 = item.get("y2").and_then(|v| v.as_f64()).unwrap_or(0.0);
                            (sketch.add_point(x1, y1, false), sketch.add_point(x2, y2, false))
                        };
                        let eid = sketch.add_line(p1, p2, construction);
                        created_entities.push(json!({
                            "index": idx, "type": "line", "id": eid, "start_id": p1, "end_id": p2
                        }));
                    }
                    "polyline_closed" => {
                        let Some(pts_arr) = item.get("points").and_then(|v| v.as_array()) else {
                            return ToolResult::err(
                                format!("Entity #{idx} (polyline_closed) requires 'points': [[x,y], ...]"),
                                json!({}),
                            );
                        };
                        if pts_arr.len() < 3 {
                            return ToolResult::err(
                                format!("Entity #{idx} (polyline_closed) requires >= 3 points"),
                                json!({}),
                            );
                        }
                        let mut pt_ids = Vec::with_capacity(pts_arr.len());
                        for p in pts_arr {
                            let Some(pair) = p.as_array() else {
                                return ToolResult::err("Each point must be [x, y]", json!({}));
                            };
                            if pair.len() != 2 {
                                return ToolResult::err("Each point must have 2 coordinates", json!({}));
                            }
                            let (Some(x), Some(y)) = (pair[0].as_f64(), pair[1].as_f64()) else {
                                return ToolResult::err("Point coordinates must be numbers", json!({}));
                            };
                            pt_ids.push(sketch.add_point(x, y, false));
                        }
                        let mut line_ids = Vec::with_capacity(pt_ids.len());
                        for i in 0..pt_ids.len() {
                            line_ids.push(sketch.add_line(
                                pt_ids[i],
                                pt_ids[(i + 1) % pt_ids.len()],
                                construction,
                            ));
                        }
                        created_entities.push(json!({
                            "index": idx, "type": "polyline_closed", "point_ids": pt_ids, "line_ids": line_ids
                        }));
                    }
                    "arc_3pt" => {
                        let x1 = item.get("x1").and_then(|v| v.as_f64()).unwrap_or(0.0);
                        let y1 = item.get("y1").and_then(|v| v.as_f64()).unwrap_or(0.0);
                        let xm = item.get("xm").and_then(|v| v.as_f64()).unwrap_or(5.0);
                        let ym = item.get("ym").and_then(|v| v.as_f64()).unwrap_or(5.0);
                        let x2 = item.get("x2").and_then(|v| v.as_f64()).unwrap_or(10.0);
                        let y2 = item.get("y2").and_then(|v| v.as_f64()).unwrap_or(0.0);
                        match sketch.add_arc_3pt(x1, y1, xm, ym, x2, y2, construction) {
                            Some(eid) => {
                                created_entities.push(json!({ "index": idx, "type": "arc_3pt", "id": eid }));
                            }
                            None => {
                                return ToolResult::err(
                                    format!("Entity #{idx} (arc_3pt): 3 points are collinear or invalid"),
                                    json!({}),
                                );
                            }
                        }
                    }
                    other => {
                        return ToolResult::err(
                            format!("Unknown sketch entity type '{other}'"),
                            json!({ "valid": ["circle", "rectangle", "constrained_rect", "slot", "polygon", "point", "line", "polyline_closed", "arc_3pt"] }),
                        );
                    }
                }
            }
        }

        if let Some(cons) = args.get("constraints").and_then(|v| v.as_array()) {
            for (idx, c) in cons.iter().enumerate() {
                if let Err(msg) = add_sketch_constraint_from_json(&mut sketch, c) {
                    return ToolResult::err(format!("Constraint #{idx}: {msg}"), json!({}));
                }
            }
        }

        if args
            .get("auto_infer_relations")
            .and_then(|v| v.as_bool())
            .unwrap_or(false)
        {
            sketch.infer_relations(0.5, 2.0);
        }

        let validation_errs = sketch.validate_inputs();
        if !validation_errs.is_empty() {
            return ToolResult::err(
                "Sketch input validation failed",
                json!({ "errors": validation_errs }),
            );
        }

        // Determine sketch support: 3D face_id (SketchOnFace), RefPlane feature_id, or standard plane
        let kind = if let Some(fid) = args.get("face_id").and_then(|v| v.as_u64()).map(|v| v as u32) {
            let Some(fi) = self.last_build.mesh.faces.iter().find(|f| f.id == fid) else {
                return ToolResult::err(
                    format!("Face #{fid} not found in active solid for SketchOnFace"),
                    json!({}),
                );
            };
            if !fi.is_planar {
                return ToolResult::err(
                    format!("Face #{fid} is not planar — SketchOnFace requires a planar face"),
                    json!({}),
                );
            }
            FeatureKind::SketchOnFace {
                face_id: fid,
                face_signature: FaceSignature::from(fi),
                fallback_plane: PlaneRef::new(BasePlane::Top, 0.0),
                sketch,
            }
        } else {
            let base = parse_base_plane(
                args.get("plane")
                    .and_then(|v| v.as_str())
                    .unwrap_or("top"),
            )
            .unwrap_or(BasePlane::Top);
            let offset_mm = args.get("offset_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
            let plane_feature_id = args
                .get("plane_feature_id")
                .and_then(|v| v.as_u64())
                .map(|v| v as FeatureId);
            FeatureKind::Sketch {
                plane: PlaneRef::new(base, offset_mm),
                plane_feature_id,
                sketch,
            }
        };

        let result = self.run_transactional(dry_run, auto_rollback, |doc| {
            let fid = doc.push_feature(name, kind);
            Ok((Some(fid), json!({ "entities": created_entities })))
        });
        match result {
            Ok((fid, mut payload)) => {
                if let Some(id) = fid {
                    if let Some(rep) = self.last_build.sketch_reports.get(&id) {
                        payload["solve_report"] = json!({
                            "status": format!("{:?}", rep.status),
                            "degrees_of_freedom": rep.degrees_of_freedom,
                            "max_residual": rep.max_residual,
                            "conflicting_constraints": rep.conflicting_constraints,
                            "redundant_constraints": rep.redundant_constraints,
                        });
                    }
                }
                ToolResult::ok(payload)
            }
            Err(err_res) => err_res,
        }
    }

    // -------------------------------------------------------------------------
    // Tool 8: cad_add_feature
    // -------------------------------------------------------------------------
    fn tool_add_feature(&mut self, args: &Value) -> ToolResult {
        let Some(ftype) = args.get("type").and_then(|v| v.as_str()) else {
            return ToolResult::err("Missing required 'type' field", json!({}));
        };
        let name = args
            .get("name")
            .and_then(|v| v.as_str())
            .unwrap_or(ftype)
            .to_string();
        let dry_run = args
            .get("dry_run")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        let auto_rollback = args
            .get("auto_rollback_on_error")
            .and_then(|v| v.as_bool())
            .unwrap_or(true);

        let kind = match self.build_feature_kind_from_json(ftype, args) {
            Ok(k) => k,
            Err(msg) => return ToolResult::err(msg, json!({ "type": ftype })),
        };

        match self.run_transactional(dry_run, auto_rollback, |doc| {
            let fid = doc.push_feature(name, kind);
            Ok((Some(fid), json!({ "type": ftype })))
        }) {
            Ok((_fid, payload)) => ToolResult::ok(payload),
            Err(err_res) => err_res,
        }
    }

    fn build_feature_kind_from_json(
        &self,
        ftype: &str,
        args: &Value,
    ) -> Result<FeatureKind, String> {
        let mesh = &self.last_build.mesh;
        let last_sketch_id = || -> Option<FeatureId> {
            self.doc
                .features
                .iter()
                .rev()
                .find(|f| {
                    matches!(
                        f.kind,
                        FeatureKind::Sketch { .. } | FeatureKind::SketchOnFace { .. }
                    )
                })
                .map(|f| f.id)
        };
        let get_plane_ref = |key: &str| -> PlaneRef {
            let base = parse_base_plane(args.get(key).and_then(|v| v.as_str()).unwrap_or("top"))
                .unwrap_or(BasePlane::Top);
            let offset = args
                .get("offset_mm")
                .and_then(|v| v.as_f64())
                .unwrap_or(0.0);
            PlaneRef::new(base, offset)
        };
        let collect_edge_sigs = |ids: &[u32]| -> Vec<EdgeSignature> {
            ids.iter()
                .filter_map(|&id| mesh.edges.iter().find(|e| e.id == id).map(EdgeSignature::from))
                .collect()
        };
        let collect_face_sigs = |ids: &[u32]| -> Vec<FaceSignature> {
            ids.iter()
                .filter_map(|&id| mesh.faces.iter().find(|f| f.id == id).map(FaceSignature::from))
                .collect()
        };

        match ftype {
            "extrude_boss" => {
                let sketch_id = args
                    .get("sketch_id")
                    .and_then(|v| v.as_u64())
                    .map(|v| v as FeatureId)
                    .or_else(last_sketch_id)
                    .ok_or("extrude_boss requires 'sketch_id' (no sketch in document)")?;
                let depth_mm = args
                    .get("depth_mm")
                    .and_then(|v| v.as_f64())
                    .ok_or("extrude_boss requires 'depth_mm'")?;
                Ok(FeatureKind::ExtrudeBoss {
                    sketch_id,
                    depth_mm,
                    symmetric: args.get("symmetric").and_then(|v| v.as_bool()).unwrap_or(false),
                    reverse: args.get("reverse").and_then(|v| v.as_bool()).unwrap_or(false),
                })
            }
            "extrude_cut" => {
                let sketch_id = args
                    .get("sketch_id")
                    .and_then(|v| v.as_u64())
                    .map(|v| v as FeatureId)
                    .or_else(last_sketch_id)
                    .ok_or("extrude_cut requires 'sketch_id'")?;
                let through_all = args
                    .get("through_all")
                    .and_then(|v| v.as_bool())
                    .unwrap_or(false);
                let depth_mm = args
                    .get("depth_mm")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(if through_all { 100.0 } else { 0.0 });
                Ok(FeatureKind::ExtrudeCut {
                    sketch_id,
                    depth_mm,
                    through_all,
                    symmetric: args.get("symmetric").and_then(|v| v.as_bool()).unwrap_or(false),
                    reverse: args.get("reverse").and_then(|v| v.as_bool()).unwrap_or(false),
                })
            }
            "revolve_boss" => {
                let sketch_id = args
                    .get("sketch_id")
                    .and_then(|v| v.as_u64())
                    .map(|v| v as FeatureId)
                    .or_else(last_sketch_id)
                    .ok_or("revolve_boss requires 'sketch_id'")?;
                let angle_deg = args
                    .get("angle_deg")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(360.0);
                Ok(FeatureKind::RevolveBoss {
                    sketch_id,
                    angle_deg,
                })
            }
            "hole_wizard" => Ok(FeatureKind::HoleWizard {
                plane: get_plane_ref("plane"),
                x_mm: args.get("x_mm").and_then(|v| v.as_f64()).unwrap_or(0.0),
                y_mm: args.get("y_mm").and_then(|v| v.as_f64()).unwrap_or(0.0),
                diameter_mm: args
                    .get("diameter_mm")
                    .and_then(|v| v.as_f64())
                    .ok_or("hole_wizard requires 'diameter_mm'")?,
                depth_mm: args.get("depth_mm").and_then(|v| v.as_f64()).unwrap_or(20.0),
                through_all: args
                    .get("through_all")
                    .and_then(|v| v.as_bool())
                    .unwrap_or(true),
                counterbore_dia_mm: args
                    .get("counterbore_dia_mm")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(0.0),
                counterbore_depth_mm: args
                    .get("counterbore_depth_mm")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(0.0),
            }),
            "circular_hole_pattern" => Ok(FeatureKind::CircularHolePattern {
                plane: get_plane_ref("plane"),
                bolt_circle_dia_mm: args
                    .get("bolt_circle_dia_mm")
                    .and_then(|v| v.as_f64())
                    .ok_or("circular_hole_pattern requires 'bolt_circle_dia_mm'")?,
                hole_dia_mm: args
                    .get("hole_dia_mm")
                    .and_then(|v| v.as_f64())
                    .ok_or("circular_hole_pattern requires 'hole_dia_mm'")?,
                count: args
                    .get("count")
                    .and_then(|v| v.as_u64())
                    .ok_or("circular_hole_pattern requires 'count'")? as u32,
                start_angle_deg: args
                    .get("start_angle_deg")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(0.0),
                depth_mm: args.get("depth_mm").and_then(|v| v.as_f64()).unwrap_or(20.0),
                through_all: args
                    .get("through_all")
                    .and_then(|v| v.as_bool())
                    .unwrap_or(true),
            }),
            "fillet" => {
                let edge_ids = parse_u32_vec(args.get("edge_ids"));
                let edge_signatures = collect_edge_sigs(&edge_ids);
                let radius_mm = args
                    .get("radius_mm")
                    .and_then(|v| v.as_f64())
                    .ok_or("fillet requires 'radius_mm'")?;
                Ok(FeatureKind::Fillet {
                    edge_ids,
                    edge_signatures,
                    radius_mm,
                })
            }
            "chamfer" => {
                let edge_ids = parse_u32_vec(args.get("edge_ids"));
                let edge_signatures = collect_edge_sigs(&edge_ids);
                let distance_mm = args
                    .get("distance_mm")
                    .and_then(|v| v.as_f64())
                    .ok_or("chamfer requires 'distance_mm'")?;
                Ok(FeatureKind::Chamfer {
                    edge_ids,
                    edge_signatures,
                    distance_mm,
                })
            }
            "asymmetric_chamfer" => {
                let edge_ids = parse_u32_vec(args.get("edge_ids"));
                let edge_signatures = collect_edge_sigs(&edge_ids);
                let dist1_mm = args
                    .get("dist1_mm")
                    .and_then(|v| v.as_f64())
                    .ok_or("asymmetric_chamfer requires 'dist1_mm'")?;
                let dist2_mm = args
                    .get("dist2_mm")
                    .and_then(|v| v.as_f64())
                    .ok_or("asymmetric_chamfer requires 'dist2_mm'")?;
                Ok(FeatureKind::AsymmetricChamfer {
                    edge_ids,
                    edge_signatures,
                    dist1_mm,
                    dist2_mm,
                })
            }
            "shell" => {
                let remove_face_ids = parse_u32_vec(args.get("remove_face_ids"));
                if remove_face_ids.is_empty() {
                    return Err(
                        "shell requires non-empty 'remove_face_ids' (use cad_inspect_topology first)"
                            .into(),
                    );
                }
                let face_signatures = collect_face_sigs(&remove_face_ids);
                let thickness_mm = args
                    .get("thickness_mm")
                    .and_then(|v| v.as_f64())
                    .ok_or("shell requires 'thickness_mm'")?;
                Ok(FeatureKind::Shell {
                    remove_face_ids,
                    face_signatures,
                    thickness_mm,
                })
            }
            "loft_conic" => Ok(FeatureKind::LoftConic {
                plane: get_plane_ref("plane"),
                bottom_dia_mm: args
                    .get("bottom_dia_mm")
                    .and_then(|v| v.as_f64())
                    .ok_or("loft_conic requires 'bottom_dia_mm'")?,
                mid_dia_mm: args
                    .get("mid_dia_mm")
                    .and_then(|v| v.as_f64())
                    .ok_or("loft_conic requires 'mid_dia_mm'")?,
                top_dia_mm: args
                    .get("top_dia_mm")
                    .and_then(|v| v.as_f64())
                    .ok_or("loft_conic requires 'top_dia_mm'")?,
                height_mm: args
                    .get("height_mm")
                    .and_then(|v| v.as_f64())
                    .ok_or("loft_conic requires 'height_mm'")?,
                ruled: args.get("ruled").and_then(|v| v.as_bool()).unwrap_or(false),
            }),
            "multi_sketch_loft" => {
                let sketch_ids = parse_u32_vec(args.get("sketch_ids"));
                if sketch_ids.len() < 2 {
                    return Err("multi_sketch_loft requires at least 2 'sketch_ids'".into());
                }
                Ok(FeatureKind::MultiSketchLoft {
                    sketch_ids,
                    ruled: args.get("ruled").and_then(|v| v.as_bool()).unwrap_or(false),
                })
            }
            "mirror_body" => Ok(FeatureKind::MirrorBody {
                plane: get_plane_ref("plane"),
                fuse: args.get("fuse").and_then(|v| v.as_bool()).unwrap_or(true),
            }),
            "sweep_pipe" => {
                let Some(arr) = args.get("spine_points").and_then(|v| v.as_array()) else {
                    return Err("sweep_pipe requires 'spine_points': [[x,y,z], ...]".into());
                };
                let mut pts = Vec::with_capacity(arr.len());
                for p in arr {
                    let v = parse_vec3_opt(Some(p))
                        .ok_or("Every spine point must be a [x, y, z] triple")?;
                    pts.push(v);
                }
                Ok(FeatureKind::SweepPipe {
                    spine_points: pts,
                    outer_dia_mm: args
                        .get("outer_dia_mm")
                        .and_then(|v| v.as_f64())
                        .ok_or("sweep_pipe requires 'outer_dia_mm'")?,
                    wall_mm: args.get("wall_mm").and_then(|v| v.as_f64()).unwrap_or(0.0),
                    cut: args.get("cut").and_then(|v| v.as_bool()).unwrap_or(false),
                })
            }
            "draft" => Ok(FeatureKind::Draft {
                neutral_plane: get_plane_ref("neutral_plane"),
                angle_deg: args
                    .get("angle_deg")
                    .and_then(|v| v.as_f64())
                    .ok_or("draft requires 'angle_deg'")?,
            }),
            "linear_pattern" => Ok(FeatureKind::LinearPattern {
                count_x: args.get("count_x").and_then(|v| v.as_u64()).unwrap_or(2) as u32,
                spacing_x_mm: args
                    .get("spacing_x_mm")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(30.0),
                count_z: args.get("count_z").and_then(|v| v.as_u64()).unwrap_or(1) as u32,
                spacing_z_mm: args
                    .get("spacing_z_mm")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(30.0),
            }),
            "circular_body_pattern" => Ok(FeatureKind::CircularBodyPattern {
                axis_plane: get_plane_ref("axis_plane"),
                axis_ref: args
                    .get("axis_ref")
                    .and_then(|v| v.as_u64())
                    .map(|v| v as FeatureId),
                count: args
                    .get("count")
                    .and_then(|v| v.as_u64())
                    .ok_or("circular_body_pattern requires 'count'")? as u32,
                total_angle_deg: args
                    .get("total_angle_deg")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(360.0),
            }),
            "rib" => Ok(FeatureKind::Rib {
                plane: get_plane_ref("plane"),
                x1_mm: args.get("x1_mm").and_then(|v| v.as_f64()).unwrap_or(-20.0),
                y1_mm: args.get("y1_mm").and_then(|v| v.as_f64()).unwrap_or(0.0),
                x2_mm: args.get("x2_mm").and_then(|v| v.as_f64()).unwrap_or(20.0),
                y2_mm: args.get("y2_mm").and_then(|v| v.as_f64()).unwrap_or(0.0),
                thickness_mm: args
                    .get("thickness_mm")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(5.0),
                height_mm: args
                    .get("height_mm")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(15.0),
            }),
            "ref_axis" => Ok(FeatureKind::RefAxis {
                origin: parse_vec3_opt(args.get("origin")).unwrap_or([0.0, 0.0, 0.0]),
                direction: parse_vec3_opt(args.get("direction")).unwrap_or([0.0, 1.0, 0.0]),
            }),
            "ref_point" => Ok(FeatureKind::RefPoint {
                position: parse_vec3_opt(args.get("position"))
                    .ok_or("ref_point requires 'position': [x, y, z]")?,
            }),
            "boolean_combine" => {
                let op = match args
                    .get("op")
                    .and_then(|v| v.as_str())
                    .unwrap_or("fuse")
                    .to_ascii_lowercase()
                    .as_str()
                {
                    "fuse" | "union" => BooleanOp::Fuse,
                    "cut" | "subtract" => BooleanOp::Cut,
                    "common" | "intersect" => BooleanOp::Common,
                    other => return Err(format!("Unknown boolean op '{other}' (fuse|cut|common)")),
                };
                let secondary_sketch_id = args
                    .get("secondary_sketch_id")
                    .or_else(|| args.get("sketch_id"))
                    .and_then(|v| v.as_u64())
                    .map(|v| v as FeatureId)
                    .ok_or("boolean_combine requires 'secondary_sketch_id'")?;
                let depth_mm = args
                    .get("depth_mm")
                    .and_then(|v| v.as_f64())
                    .ok_or("boolean_combine requires 'depth_mm'")?;
                Ok(FeatureKind::BooleanCombine {
                    op,
                    secondary_sketch_id,
                    depth_mm,
                    symmetric: args.get("symmetric").and_then(|v| v.as_bool()).unwrap_or(false),
                })
            }
            "import_step" => {
                let p = args
                    .get("path")
                    .and_then(|v| v.as_str())
                    .ok_or("import_step requires 'path'")?;
                Ok(FeatureKind::ImportedStep {
                    path: PathBuf::from(p),
                })
            }
            other => Err(format!(
                "Unknown feature type '{other}'. Supported: extrude_boss, extrude_cut, revolve_boss, hole_wizard, circular_hole_pattern, fillet, chamfer, asymmetric_chamfer, shell, loft_conic, multi_sketch_loft, mirror_body, sweep_pipe, draft, linear_pattern, circular_body_pattern, rib, ref_axis, ref_point, boolean_combine, import_step"
            )),
        }
    }

    // -------------------------------------------------------------------------
    // Tool 9: cad_edit_feature
    // -------------------------------------------------------------------------
    fn tool_edit_feature(&mut self, args: &Value) -> ToolResult {
        let Some(fid) = args
            .get("feature_id")
            .and_then(|v| v.as_u64())
            .map(|v| v as FeatureId)
        else {
            return ToolResult::err("Missing required 'feature_id'", json!({}));
        };
        let Some(action) = args.get("action").and_then(|v| v.as_str()) else {
            return ToolResult::err(
                "Missing required 'action' (suppress|unsuppress|rename|move|delete|set_fields)",
                json!({}),
            );
        };
        let dry_run = args
            .get("dry_run")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        let auto_rollback = args
            .get("auto_rollback_on_error")
            .and_then(|v| v.as_bool())
            .unwrap_or(true);
        let args_cloned = args.clone();
        let action_str = action.to_string();

        match self.run_transactional(dry_run, auto_rollback, move |doc| {
            match action_str.as_str() {
                "suppress" => {
                    let f = doc
                        .feature_mut(fid)
                        .ok_or_else(|| format!("Feature #{fid} not found"))?;
                    f.suppressed = true;
                }
                "unsuppress" => {
                    let f = doc
                        .feature_mut(fid)
                        .ok_or_else(|| format!("Feature #{fid} not found"))?;
                    f.suppressed = false;
                }
                "rename" => {
                    let new_name = args_cloned
                        .get("name")
                        .and_then(|v| v.as_str())
                        .ok_or("rename requires 'name'")?;
                    let f = doc
                        .feature_mut(fid)
                        .ok_or_else(|| format!("Feature #{fid} not found"))?;
                    f.name = new_name.to_string();
                }
                "move" => {
                    let target_index = args_cloned
                        .get("target_index")
                        .and_then(|v| v.as_u64())
                        .ok_or("move requires 'target_index'")? as usize;
                    doc.move_feature_checked(fid, target_index)?;
                }
                "delete" => {
                    doc.delete_feature_checked(fid)?;
                }
                "set_fields" => {
                    let fields = args_cloned
                        .get("fields")
                        .and_then(|v| v.as_object())
                        .ok_or("set_fields requires 'fields' JSON object")?;
                    let f = doc
                        .feature_mut(fid)
                        .ok_or_else(|| format!("Feature #{fid} not found"))?;
                    for (k, v) in fields {
                        apply_edit_field(&mut f.kind, k, v)?;
                    }
                }
                other => {
                    return Err(format!(
                        "Unknown edit action '{other}' (suppress|unsuppress|rename|move|delete|set_fields)"
                    ));
                }
            }
            Ok((Some(fid), json!({ "action": action_str })))
        }) {
            Ok((_fid, payload)) => ToolResult::ok(payload),
            Err(err_res) => err_res,
        }
    }

    // -------------------------------------------------------------------------
    // Tool 10: cad_set_parameter
    // -------------------------------------------------------------------------
    fn tool_set_parameter(&mut self, args: &Value) -> ToolResult {
        let dry_run = args
            .get("dry_run")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        let auto_rollback = args
            .get("auto_rollback_on_error")
            .and_then(|v| v.as_bool())
            .unwrap_or(true);
        let args_cloned = args.clone();

        match self.run_transactional(dry_run, auto_rollback, move |doc| {
            if let (Some(name), Some(expr)) = (
                args_cloned.get("name").and_then(|v| v.as_str()),
                args_cloned.get("expr").and_then(|v| v.as_str()),
            ) {
                let unit = args_cloned
                    .get("unit")
                    .and_then(|v| v.as_str())
                    .unwrap_or("mm");
                let comment = args_cloned
                    .get("comment")
                    .and_then(|v| v.as_str())
                    .unwrap_or("");
                doc.set_parameter(name, expr, unit, comment);
            }
            if let Some(binds) = args_cloned.get("bindings").and_then(|v| v.as_array()) {
                for b in binds {
                    let fid = b
                        .get("feature_id")
                        .and_then(|v| v.as_u64())
                        .ok_or("binding requires 'feature_id'")? as FeatureId;
                    let field = b
                        .get("field")
                        .and_then(|v| v.as_str())
                        .ok_or("binding requires 'field'")?;
                    let expr = b
                        .get("expr")
                        .and_then(|v| v.as_str())
                        .ok_or("binding requires 'expr'")?;
                    doc.bind_parameter(fid, field, expr);
                }
            }
            Ok((None, json!({ "parameter_count": doc.parameters.len() })))
        }) {
            Ok((_, mut payload)) => {
                payload["evaluated_parameters"] = json!(self.last_build.resolved_parameters);
                ToolResult::ok(payload)
            }
            Err(err_res) => err_res,
        }
    }

    // -------------------------------------------------------------------------
    // Tool 11: cad_undo_redo
    // -------------------------------------------------------------------------
    fn tool_undo_redo(&mut self, args: &Value) -> ToolResult {
        let action = args
            .get("action")
            .and_then(|v| v.as_str())
            .unwrap_or("undo");
        let switched = match action {
            "undo" => self.history.undo(self.doc.clone()),
            "redo" => self.history.redo(self.doc.clone()),
            other => {
                return ToolResult::err(
                    format!("Unknown undo/redo action '{other}' (expected 'undo' or 'redo')"),
                    json!({}),
                );
            }
        };
        let Some(new_doc) = switched else {
            return ToolResult::err(
                format!("Nothing to {action}"),
                json!({
                    "can_undo": self.history.can_undo(),
                    "can_redo": self.history.can_redo(),
                }),
            );
        };
        self.doc = new_doc;
        self.rebuild();
        ToolResult::ok(self.state_summary_json())
    }

    // -------------------------------------------------------------------------
    // Tool 12: cad_render_views
    // -------------------------------------------------------------------------
    fn tool_render_views(&self, args: &Value) -> ToolResult {
        let preset_str = args
            .get("preset")
            .and_then(|v| v.as_str())
            .unwrap_or("quad");
        let Some(preset) = RenderViewPreset::parse(preset_str) else {
            return ToolResult::err(
                format!("Unknown render preset '{preset_str}'"),
                json!({ "valid": ["quad", "iso", "front", "back", "top", "bottom", "right", "left", "section_z", "section_x"] }),
            );
        };
        let width = (args.get("width").and_then(|v| v.as_u64()).unwrap_or(960) as u32).clamp(160, 2048);
        let height = (args.get("height").and_then(|v| v.as_u64()).unwrap_or(720) as u32).clamp(120, 2048);

        let png_bytes = render_part_png(
            self.last_build.solid.as_ref(),
            &self.last_build.mesh,
            &self.last_build.mass_props,
            self.doc.material.base_color(),
            preset,
            width,
            height,
        );

        let saved_path = if let Some(out_path) = args.get("output_path").and_then(|v| v.as_str()) {
            let p = PathBuf::from(out_path);
            if let Some(parent) = p.parent() {
                if !parent.as_os_str().is_empty() {
                    let _ = std::fs::create_dir_all(parent);
                }
            }
            if let Err(e) = std::fs::write(&p, &png_bytes) {
                return ToolResult::err(format!("Failed to write PNG: {e}"), json!({}));
            }
            Some(p.to_string_lossy().to_string())
        } else {
            None
        };

        let b64 = encode_base64(&png_bytes);
        ToolResult::ok_with_image(
            json!({
                "ok": true,
                "preset": preset_str,
                "width": width,
                "height": height,
                "png_bytes": png_bytes.len(),
                "output_path": saved_path,
                "mass_properties": Self::mass_props_json(&self.last_build),
            }),
            b64,
        )
    }

    // -------------------------------------------------------------------------
    // Tool 13: cad_run_fem
    // -------------------------------------------------------------------------
    fn tool_run_fem(&self, args: &Value) -> ToolResult {
        let Some(ref solid) = self.last_build.solid else {
            return ToolResult::err("No valid 3D solid available for FEM analysis", json!({}));
        };
        let mut cfg = FemConfig::default();
        cfg.material = self.doc.material;
        if let Some(res) = args.get("grid_resolution").and_then(|v| v.as_u64()) {
            cfg.grid_resolution = (res as usize).clamp(4, 24);
        }
        if let Some(m) = args.get("mesher").and_then(|v| v.as_str()) {
            cfg.mesher = match m.to_ascii_lowercase().as_str() {
                "tet4" | "gmsh" | "conformal" => FemMesherKind::ConformalTet4Gmsh,
                "hex8" | "voxel" => FemMesherKind::VoxelHex8,
                _ => FemMesherKind::AutoConformalTet4,
            };
        }
        if let Some(fs) = args.get("fixed_side").and_then(|v| v.as_str()) {
            if let Some(side) = parse_boundary_side(fs) {
                cfg.fixed_side = side;
            }
        }
        if let Some(ls) = args.get("load_side").and_then(|v| v.as_str()) {
            if let Some(side) = parse_boundary_side(ls) {
                cfg.load_side = side;
            }
        }
        if let Some(fvec) = parse_vec3_opt(args.get("force_n")) {
            cfg.force_n = fvec;
        }

        let res = run_fem_analysis(
            solid,
            &self.last_build.mesh,
            &self.last_build.mass_props,
            &cfg,
        );
        ToolResult::ok(json!({
            "ok": res.converged && matches!(res.status, hainbuch_core::fem::FemStatus::Valid),
            "status": format!("{:?}", res.status),
            "mesher_used": res.mesher_used,
            "num_elements": res.num_elements,
            "num_nodes": res.num_nodes,
            "num_dofs": res.num_dofs,
            "cg_iterations": res.cg_iterations,
            "converged": res.converged,
            "youngs_modulus_mpa": res.youngs_modulus_mpa,
            "poissons_ratio": res.poissons_ratio,
            "yield_strength_mpa": res.yield_strength_mpa,
            "max_displacement_mm": res.max_displacement_mm,
            "max_von_mises_mpa": res.max_von_mises_mpa,
            "min_safety_factor": res.min_safety_factor,
            "reaction_force_n": res.reaction_force_n,
            "equilibrium_error_rel": res.equilibrium_error_rel,
            "errors": res.errors,
            "warnings": res.warnings,
            "elapsed_ms": res.elapsed_ms,
        }))
    }

    // -------------------------------------------------------------------------
    // Tool 14: cad_generate_drawing
    // -------------------------------------------------------------------------
    fn tool_generate_drawing(&mut self, args: &Value) -> ToolResult {
        let Some(ref solid) = self.last_build.solid else {
            return ToolResult::err("No valid 3D solid available for technical drawing", json!({}));
        };
        let format = args
            .get("format")
            .and_then(|v| v.as_str())
            .unwrap_or("svg")
            .to_ascii_lowercase();
        let Some(out_path) = args.get("output_path").and_then(|v| v.as_str()) else {
            return ToolResult::err("Missing required 'output_path'", json!({}));
        };

        let mut drw_cfg = DrawingDocument::default();
        drw_cfg.title = args
            .get("title")
            .and_then(|v| v.as_str())
            .unwrap_or(&self.doc.name)
            .to_string();
        if let Some(pn) = args.get("part_number").and_then(|v| v.as_str()) {
            drw_cfg.part_number = pn.to_string();
        }
        if let Some(rev) = args.get("revision").and_then(|v| v.as_str()) {
            drw_cfg.revision = rev.to_string();
        }
        if let Some(sz) = args.get("sheet_size").and_then(|v| v.as_str()) {
            drw_cfg.sheet_size = match sz.to_ascii_uppercase().as_str() {
                "A3" | "A3LANDSCAPE" => SheetSize::A3Landscape,
                _ => SheetSize::A4Landscape,
            };
        }
        if let Some(sec) = args.get("include_section_view").and_then(|v| v.as_bool()) {
            drw_cfg.include_section_view = sec;
        }
        if let Some(hid) = args.get("show_hidden_lines").and_then(|v| v.as_bool()) {
            drw_cfg.show_hidden_lines = hid;
        }

        let drw_out = generate_drawing(
            &self.doc,
            solid,
            &self.last_build.mesh,
            &self.last_build.mass_props,
            self.last_build.mass_grams,
            &drw_cfg,
        );
        self.last_drawing = Some(drw_cfg);

        let p = PathBuf::from(out_path);
        if let Some(parent) = p.parent() {
            if !parent.as_os_str().is_empty() {
                let _ = std::fs::create_dir_all(parent);
            }
        }
        let bytes_written = match format.as_str() {
            "svg" => {
                let svg = render_drawing_svg(&drw_out);
                if let Err(e) = std::fs::write(&p, svg.as_bytes()) {
                    return ToolResult::err(format!("Failed to write SVG: {e}"), json!({}));
                }
                svg.len()
            }
            "pdf" => {
                let pdf = export_drawing_pdf(&drw_out);
                if let Err(e) = std::fs::write(&p, &pdf) {
                    return ToolResult::err(format!("Failed to write PDF: {e}"), json!({}));
                }
                pdf.len()
            }
            "dxf" => {
                let dxf = export_drawing_dxf(&drw_out);
                if let Err(e) = std::fs::write(&p, dxf.as_bytes()) {
                    return ToolResult::err(format!("Failed to write DXF: {e}"), json!({}));
                }
                dxf.len()
            }
            other => {
                return ToolResult::err(
                    format!("Unsupported drawing format '{other}' (svg|pdf|dxf)"),
                    json!({}),
                );
            }
        };

        ToolResult::ok(json!({
            "ok": true,
            "format": format,
            "output_path": p.to_string_lossy(),
            "bytes_written": bytes_written,
            "view_count": drw_out.views.len(),
            "auto_dimensions_count": drw_out.dimensions.len(),
            "model_fingerprint_sha256": self.model_fingerprint(),
            "is_draft_unapproved": true,
        }))
    }

    // -------------------------------------------------------------------------
    // Tool 15: cad_export
    // -------------------------------------------------------------------------
    fn tool_export(&self, args: &Value) -> ToolResult {
        let Some(ref solid) = self.last_build.solid else {
            return ToolResult::err("No valid 3D solid available to export", json!({}));
        };
        let Some(out_path) = args.get("output_path").and_then(|v| v.as_str()) else {
            return ToolResult::err("Missing required 'output_path'", json!({}));
        };
        let p = PathBuf::from(out_path);
        if let Some(parent) = p.parent() {
            if !parent.as_os_str().is_empty() {
                let _ = std::fs::create_dir_all(parent);
            }
        }
        let format = args
            .get("format")
            .and_then(|v| v.as_str())
            .map(|s| s.to_ascii_lowercase())
            .unwrap_or_else(|| {
                p.extension()
                    .and_then(|s| s.to_str())
                    .unwrap_or("step")
                    .to_ascii_lowercase()
            });

        let res = match format.as_str() {
            "step" | "stp" => solid.export_step(&p),
            "stl" => {
                let defl = args
                    .get("deflection")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(0.1)
                    .clamp(0.005, 5.0);
                solid.export_stl(&p, defl)
            }
            "iges" | "igs" => solid.export_iges(&p),
            "brep" => solid.export_brep(&p),
            other => {
                return ToolResult::err(
                    format!("Unsupported export format '{other}' (step|stl|iges|brep)"),
                    json!({}),
                );
            }
        };

        match res {
            Ok(()) => {
                let size = std::fs::metadata(&p).map(|m| m.len()).unwrap_or(0);
                ToolResult::ok(json!({
                    "ok": true,
                    "format": format,
                    "output_path": p.to_string_lossy(),
                    "bytes_written": size,
                    "model_fingerprint_sha256": self.model_fingerprint(),
                    "mass_properties": Self::mass_props_json(&self.last_build),
                }))
            }
            Err(e) => ToolResult::err(format!("Export failed: {e}"), json!({})),
        }
    }
}

// =============================================================================
// Parsing Helpers
// =============================================================================

fn parse_base_plane(s: &str) -> Option<BasePlane> {
    match s.trim().to_ascii_lowercase().as_str() {
        "front" | "vorne" | "xy" => Some(BasePlane::Front),
        "back" | "hinten" => Some(BasePlane::Back),
        "top" | "oben" | "xz" => Some(BasePlane::Top),
        "bottom" | "unten" => Some(BasePlane::Bottom),
        "right" | "rechts" | "yz" => Some(BasePlane::Right),
        "left" | "links" => Some(BasePlane::Left),
        _ => None,
    }
}

fn parse_material(s: &str) -> Option<MaterialKind> {
    match s.trim().to_ascii_lowercase().as_str() {
        "42crmo4" | "steel" | "alloysteel42crmo4" => Some(MaterialKind::AlloySteel42CrMo4),
        "6061" | "alu" | "aluminum" | "aluminum6061" => Some(MaterialKind::Aluminum6061),
        "304" | "stainless" | "stainless304" => Some(MaterialKind::Stainless304),
        "ti6al4v" | "titanium" | "titaniumti6al4v" => Some(MaterialKind::TitaniumTi6Al4V),
        "brass" | "cuzn39pb3" | "brasscuzn39pb3" => Some(MaterialKind::BrassCuZn39Pb3),
        "pom" | "delrin" | "pomdelrin" => Some(MaterialKind::PomDelrin),
        _ => None,
    }
}

fn parse_boundary_side(s: &str) -> Option<BoundarySide> {
    match s.trim().to_ascii_lowercase().as_str() {
        "bottom" | "bottom_y" | "-y" => Some(BoundarySide::BottomY),
        "top" | "top_y" | "+y" => Some(BoundarySide::TopY),
        "left" | "left_x" | "-x" => Some(BoundarySide::LeftX),
        "right" | "right_x" | "+x" => Some(BoundarySide::RightX),
        "back" | "back_z" | "-z" => Some(BoundarySide::BackZ),
        "front" | "front_z" | "+z" => Some(BoundarySide::FrontZ),
        _ => None,
    }
}

fn parse_vec3_opt(v: Option<&Value>) -> Option<[f64; 3]> {
    let arr = v?.as_array()?;
    if arr.len() != 3 {
        return None;
    }
    Some([arr[0].as_f64()?, arr[1].as_f64()?, arr[2].as_f64()?])
}

fn parse_u32_vec(v: Option<&Value>) -> Vec<u32> {
    v.and_then(|x| x.as_array())
        .map(|arr| {
            arr.iter()
                .filter_map(|e| e.as_u64().map(|n| n as u32))
                .collect()
        })
        .unwrap_or_default()
}

fn add_sketch_constraint_from_json(sk: &mut Sketch2D, c: &Value) -> Result<(), String> {
    let kind = c
        .get("type")
        .and_then(|v| v.as_str())
        .ok_or("missing constraint 'type'")?;
    let u32_req = |k: &str| -> Result<EntityId, String> {
        c.get(k)
            .and_then(|v| v.as_u64())
            .map(|v| v as EntityId)
            .ok_or_else(|| format!("constraint '{kind}' requires '{k}'"))
    };
    let f64_req = |k: &str| -> Result<f64, String> {
        c.get(k)
            .and_then(|v| v.as_f64())
            .ok_or_else(|| format!("constraint '{kind}' requires numeric '{k}'"))
    };

    let constraint = match kind {
        "fixed" => SketchConstraint::Fixed {
            id: 0,
            point: u32_req("point")?,
            x: f64_req("x")?,
            y: f64_req("y")?,
        },
        "coincident" => SketchConstraint::Coincident {
            id: 0,
            a: u32_req("a")?,
            b: u32_req("b")?,
        },
        "horizontal" => SketchConstraint::Horizontal {
            id: 0,
            a: u32_req("a")?,
            b: u32_req("b")?,
        },
        "vertical" => SketchConstraint::Vertical {
            id: 0,
            a: u32_req("a")?,
            b: u32_req("b")?,
        },
        "distance" => SketchConstraint::Distance {
            id: 0,
            a: u32_req("a")?,
            b: u32_req("b")?,
            value: f64_req("value")?,
        },
        "horizontal_distance" => SketchConstraint::HorizontalDistance {
            id: 0,
            a: u32_req("a")?,
            b: u32_req("b")?,
            value: f64_req("value")?,
        },
        "vertical_distance" => SketchConstraint::VerticalDistance {
            id: 0,
            a: u32_req("a")?,
            b: u32_req("b")?,
            value: f64_req("value")?,
        },
        "radius" => SketchConstraint::Radius {
            id: 0,
            circle: u32_req("circle")?,
            value: f64_req("value")?,
        },
        "parallel" => SketchConstraint::Parallel {
            id: 0,
            line_a: u32_req("line_a")?,
            line_b: u32_req("line_b")?,
        },
        "perpendicular" => SketchConstraint::Perpendicular {
            id: 0,
            line_a: u32_req("line_a")?,
            line_b: u32_req("line_b")?,
        },
        "equal_length" => SketchConstraint::EqualLength {
            id: 0,
            line_a: u32_req("line_a")?,
            line_b: u32_req("line_b")?,
        },
        "equal_radius" => SketchConstraint::EqualRadius {
            id: 0,
            circle_a: u32_req("circle_a")?,
            circle_b: u32_req("circle_b")?,
        },
        "concentric" => SketchConstraint::Concentric {
            id: 0,
            circle_a: u32_req("circle_a")?,
            circle_b: u32_req("circle_b")?,
        },
        "tangent_line_circle" => SketchConstraint::TangentLineCircle {
            id: 0,
            line: u32_req("line")?,
            circle: u32_req("circle")?,
        },
        "symmetric" => SketchConstraint::Symmetric {
            id: 0,
            a: u32_req("a")?,
            b: u32_req("b")?,
            axis_line: u32_req("axis_line")?,
        },
        "angle" => SketchConstraint::Angle {
            id: 0,
            line_a: u32_req("line_a")?,
            line_b: u32_req("line_b")?,
            angle_deg: f64_req("angle_deg")?,
        },
        other => return Err(format!("unknown constraint type '{other}'")),
    };
    sk.add_constraint(constraint);
    Ok(())
}

fn apply_edit_field(kind: &mut FeatureKind, field: &str, val: &Value) -> Result<(), String> {
    let as_f64 = || {
        val.as_f64()
            .ok_or_else(|| format!("Field '{field}' expects a number"))
    };
    let as_u32 = || {
        val.as_u64()
            .map(|n| n as u32)
            .ok_or_else(|| format!("Field '{field}' expects a positive integer"))
    };
    let as_bool = || {
        val.as_bool()
            .ok_or_else(|| format!("Field '{field}' expects a boolean"))
    };

    match (kind, field) {
        (FeatureKind::ExtrudeBoss { depth_mm, .. }, "depth_mm") => *depth_mm = as_f64()?,
        (FeatureKind::ExtrudeBoss { symmetric, .. }, "symmetric") => *symmetric = as_bool()?,
        (FeatureKind::ExtrudeBoss { reverse, .. }, "reverse") => *reverse = as_bool()?,
        (FeatureKind::ExtrudeCut { depth_mm, .. }, "depth_mm") => *depth_mm = as_f64()?,
        (FeatureKind::ExtrudeCut { through_all, .. }, "through_all") => *through_all = as_bool()?,
        (FeatureKind::ExtrudeCut { symmetric, .. }, "symmetric") => *symmetric = as_bool()?,
        (FeatureKind::ExtrudeCut { reverse, .. }, "reverse") => *reverse = as_bool()?,
        (FeatureKind::HoleWizard { diameter_mm, .. }, "diameter_mm") => *diameter_mm = as_f64()?,
        (FeatureKind::HoleWizard { depth_mm, .. }, "depth_mm") => *depth_mm = as_f64()?,
        (FeatureKind::HoleWizard { x_mm, .. }, "x_mm") => *x_mm = as_f64()?,
        (FeatureKind::HoleWizard { y_mm, .. }, "y_mm") => *y_mm = as_f64()?,
        (FeatureKind::HoleWizard { through_all, .. }, "through_all") => *through_all = as_bool()?,
        (FeatureKind::CircularHolePattern { bolt_circle_dia_mm, .. }, "bolt_circle_dia_mm") => {
            *bolt_circle_dia_mm = as_f64()?;
        }
        (FeatureKind::CircularHolePattern { hole_dia_mm, .. }, "hole_dia_mm") => {
            *hole_dia_mm = as_f64()?;
        }
        (FeatureKind::CircularHolePattern { count, .. }, "count") => *count = as_u32()?,
        (FeatureKind::Fillet { radius_mm, .. }, "radius_mm") => *radius_mm = as_f64()?,
        (FeatureKind::Chamfer { distance_mm, .. }, "distance_mm") => *distance_mm = as_f64()?,
        (FeatureKind::AsymmetricChamfer { dist1_mm, .. }, "dist1_mm") => *dist1_mm = as_f64()?,
        (FeatureKind::AsymmetricChamfer { dist2_mm, .. }, "dist2_mm") => *dist2_mm = as_f64()?,
        (FeatureKind::Shell { thickness_mm, .. }, "thickness_mm") => *thickness_mm = as_f64()?,
        (FeatureKind::LoftConic { bottom_dia_mm, .. }, "bottom_dia_mm") => *bottom_dia_mm = as_f64()?,
        (FeatureKind::LoftConic { mid_dia_mm, .. }, "mid_dia_mm") => *mid_dia_mm = as_f64()?,
        (FeatureKind::LoftConic { top_dia_mm, .. }, "top_dia_mm") => *top_dia_mm = as_f64()?,
        (FeatureKind::LoftConic { height_mm, .. }, "height_mm") => *height_mm = as_f64()?,
        (FeatureKind::RevolveBoss { angle_deg, .. }, "angle_deg") => *angle_deg = as_f64()?,
        (FeatureKind::Draft { angle_deg, .. }, "angle_deg") => *angle_deg = as_f64()?,
        (FeatureKind::LinearPattern { count_x, .. }, "count_x") => *count_x = as_u32()?,
        (FeatureKind::LinearPattern { count_z, .. }, "count_z") => *count_z = as_u32()?,
        (FeatureKind::LinearPattern { spacing_x_mm, .. }, "spacing_x_mm") => *spacing_x_mm = as_f64()?,
        (FeatureKind::LinearPattern { spacing_z_mm, .. }, "spacing_z_mm") => *spacing_z_mm = as_f64()?,
        (FeatureKind::CircularBodyPattern { count, .. }, "count") => *count = as_u32()?,
        (FeatureKind::CircularBodyPattern { total_angle_deg, .. }, "total_angle_deg") => {
            *total_angle_deg = as_f64()?;
        }
        (FeatureKind::RefPlane { visible, .. }, "visible") => *visible = as_bool()?,
        (
            FeatureKind::RefPlane {
                definition: Some(RefPlaneDef::OffsetAngle { offset_mm, .. }),
                ..
            },
            "offset_mm",
        ) => *offset_mm = as_f64()?,
        (
            FeatureKind::RefPlane {
                definition: Some(RefPlaneDef::OffsetAngle { angle_deg, .. }),
                ..
            },
            "angle_deg",
        ) => *angle_deg = as_f64()?,
        (
            FeatureKind::RefPlane {
                definition: Some(RefPlaneDef::OffsetAngle { angle_v_deg, .. }),
                ..
            },
            "angle_v_deg",
        ) => *angle_v_deg = as_f64()?,
        (FeatureKind::Rib { thickness_mm, .. }, "thickness_mm") => *thickness_mm = as_f64()?,
        (FeatureKind::Rib { height_mm, .. }, "height_mm") => *height_mm = as_f64()?,
        (FeatureKind::BooleanCombine { depth_mm, .. }, "depth_mm") => *depth_mm = as_f64()?,
        _ => {
            return Err(format!(
                "Field '{field}' is not editable on this feature kind"
            ));
        }
    }
    Ok(())
}
