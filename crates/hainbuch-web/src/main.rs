use hainbuch_core::{
    assembly::{bom_to_csv, AssemblyBuildOutput, AssemblyCollision, AssemblyDocument, BomItem, ComponentRenderData},
    cam::{generate_cam_program, CamConfig, CamResult},
    drawing::{export_drawing_dxf, export_drawing_pdf, generate_drawing, DrawingDocument, DrawingOutput},
    fem::{run_fem_analysis, FemConfig},
    BasePlane, CoreError, CurveKind, EdgeSignature, FeatureDiagnostic, FeatureId, FeatureKind,
    MaterialKind, PartDocument, PlaneRef, RebuildCache, RebuildOutput, RefGeometry,
};
use hainbuch_kernel::{BrepSolid, RenderMesh};
use hainbuch_sketch::{Sketch2D, SolveReport};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::io::{BufRead, BufReader, Read, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::atomic::{AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread;
use std::time::Duration;

const VERSION: &str = env!("CARGO_PKG_VERSION");
const INDEX_HTML: &str = include_str!("../web/index.html");
const THREE_MODULE_JS: &str = include_str!("../web/vendor/three/three.module.js");
const ORBIT_CONTROLS_JS: &str =
    include_str!("../web/vendor/three/addons/controls/OrbitControls.js");
const ROOM_ENVIRONMENT_JS: &str =
    include_str!("../web/vendor/three/addons/environments/RoomEnvironment.js");
const MAX_BODY_BYTES: usize = 4 * 1024 * 1024;
const MAX_LINE_BYTES: u64 = 8192;
const MAX_HEADERS: usize = 100;
const MAX_ACTIVE_CONNS: usize = 64;
const MAX_ACTIVE_FEM: usize = 2;

static ACTIVE_CONNS: AtomicUsize = AtomicUsize::new(0);
static ACTIVE_FEM: AtomicUsize = AtomicUsize::new(0);
static EXPORT_COUNTER: AtomicU64 = AtomicU64::new(1);

struct FemGuard;

impl FemGuard {
    fn try_enter() -> Option<Self> {
        let prev = ACTIVE_FEM.fetch_add(1, Ordering::AcqRel);
        if prev >= MAX_ACTIVE_FEM {
            ACTIVE_FEM.fetch_sub(1, Ordering::AcqRel);
            None
        } else {
            Some(Self)
        }
    }
}

impl Drop for FemGuard {
    fn drop(&mut self) {
        ACTIVE_FEM.fetch_sub(1, Ordering::AcqRel);
    }
}

fn is_allowed_local_origin(origin: &str, port: u16) -> bool {
    let trimmed = origin.trim().trim_end_matches('/');
    trimmed.eq_ignore_ascii_case(&format!("http://127.0.0.1:{port}"))
        || trimmed.eq_ignore_ascii_case(&format!("http://localhost:{port}"))
        || trimmed.eq_ignore_ascii_case(&format!("http://[::1]:{port}"))
}

fn sanitize_fem_config(cfg: &mut FemConfig) -> Result<(), &'static str> {
    cfg.grid_resolution = cfg.grid_resolution.clamp(4, 24);
    if !cfg.force_n.iter().all(|v| v.is_finite()) {
        return Err("force_n enthaelt ungueltige nicht-endliche Werte (NaN/Inf)");
    }
    Ok(())
}

struct ConnGuard;

impl ConnGuard {
    fn try_enter() -> Option<Self> {
        let prev = ACTIVE_CONNS.fetch_add(1, Ordering::AcqRel);
        if prev >= MAX_ACTIVE_CONNS {
            ACTIVE_CONNS.fetch_sub(1, Ordering::AcqRel);
            None
        } else {
            Some(Self)
        }
    }
}

impl Drop for ConnGuard {
    fn drop(&mut self) {
        ACTIVE_CONNS.fetch_sub(1, Ordering::AcqRel);
    }
}

fn lock_state(state: &Mutex<ServerState>) -> MutexGuard<'_, ServerState> {
    state.lock().unwrap_or_else(|p| p.into_inner())
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
struct SectionConfig {
    enabled: bool,
    /// "Z", "X", or "Y"
    axis: char,
    offset_mm: f64,
}

impl Default for SectionConfig {
    fn default() -> Self {
        Self {
            enabled: false,
            axis: 'Z',
            offset_mm: 0.0,
        }
    }
}

struct ServerState {
    doc: PartDocument,
    last_build: RebuildOutput,
    cache: RebuildCache,
    section: SectionConfig,
    section_mesh: Option<RenderMesh>,
    request_seq: u64,
    doc_revision: u64,
    asm_seq: u64,
    asm_revision: u64,
    assembly: AssemblyDocument,
    last_assembly: Option<AssemblyBuildOutput>,
    last_drawing: Option<DrawingOutput>,
    last_cam: Option<CamResult>,
}

#[derive(Serialize)]
struct AssemblyApiResponse<'a> {
    doc: &'a AssemblyDocument,
    components: &'a [ComponentRenderData],
    collisions: &'a [AssemblyCollision],
    bom: &'a [BomItem],
    total_mass_grams: f64,
    diagnostics: &'a [String],
    elapsed_ms: f64,
}

fn serialize_assembly(doc: &AssemblyDocument, out: &AssemblyBuildOutput) -> Vec<u8> {
    let payload = AssemblyApiResponse {
        doc,
        components: &out.components,
        collisions: &out.collisions,
        bom: &out.bom,
        total_mass_grams: out.total_mass_grams,
        diagnostics: &out.diagnostics,
        elapsed_ms: out.elapsed_ms,
    };
    serde_json::to_vec(&payload).unwrap_or_else(|_| b"{}".to_vec())
}

fn ensure_assembly_built(state: &Arc<Mutex<ServerState>>) -> Vec<u8> {
    let asm_opt = {
        let guard = lock_state(state);
        if let Some(ref out) = guard.last_assembly {
            return serialize_assembly(&guard.assembly, out);
        }
        guard.assembly.clone()
    };
    let built = asm_opt.solve_and_build(0.24);
    let mut guard = lock_state(state);
    let json = serialize_assembly(&guard.assembly, &built);
    guard.last_assembly = Some(built);
    json
}

fn ensure_drawing_built(state: &Arc<Mutex<ServerState>>, custom_cfg: Option<DrawingDocument>) -> Result<DrawingOutput, String> {
    let (doc, solid_opt, mesh, mp, mass_g) = {
        let guard = lock_state(state);
        let copy = guard.last_build.solid.as_ref().and_then(|s| s.deep_copy().ok());
        (
            guard.doc.clone(),
            copy,
            guard.last_build.mesh.clone(),
            guard.last_build.mass_props,
            guard.last_build.mass_grams,
        )
    };
    let Some(solid) = solid_opt else {
        return Err("Kein gültiges 3D-Bauteil für Zeichnungsableitung vorhanden".into());
    };
    let cfg = custom_cfg.unwrap_or_else(|| DrawingDocument::for_part(&doc));
    let drw = generate_drawing(&doc, &solid, &mesh, &mp, mass_g, &cfg);
    let mut guard = lock_state(state);
    guard.last_drawing = Some(drw.clone());
    Ok(drw)
}

#[derive(Serialize)]
struct ApiMesh<'a> {
    positions: &'a [[f32; 3]],
    normals: &'a [[f32; 3]],
    vert_face_ids: &'a [u32],
    indices: &'a [u32],
    edge_positions: &'a [[f32; 3]],
    edge_segment_ids: &'a [u32],
    faces: &'a [hainbuch_kernel::FaceInfo],
    edges: &'a [hainbuch_kernel::EdgeInfo],
}

#[derive(Deserialize)]
struct SketchOpRequest {
    sketch: Sketch2D,
    op: String,
    #[serde(default)]
    value: f64,
    #[serde(default)]
    entity_id: u32,
}

#[derive(Serialize)]
struct SketchSolveResponse {
    sketch: Sketch2D,
    report: hainbuch_sketch::SolveReport,
}

#[derive(Serialize)]
struct ApiState<'a> {
    version: &'static str,
    revision: u64,
    doc: &'a PartDocument,
    section: SectionConfig,
    material_color: [f32; 3],
    material_name: &'static str,
    mass_grams: f64,
    mass_props: hainbuch_kernel::MassProperties,
    rebuild_ms: f64,
    reused_features: usize,
    evaluated_features: usize,
    diagnostics: &'a [FeatureDiagnostic],
    sketch_reports: &'a HashMap<FeatureId, SolveReport>,
    reference_geometry: &'a [RefGeometry],
    mesh: ApiMesh<'a>,
}

fn compute_section_mesh(solid: Option<&BrepSolid>, sec: SectionConfig) -> Option<RenderMesh> {
    if !sec.enabled || !sec.offset_mm.is_finite() {
        return None;
    }
    let base = solid?;
    let normal = match sec.axis {
        'X' | 'x' => [1.0, 0.0, 0.0],
        'Y' | 'y' => [0.0, 1.0, 0.0],
        _ => [0.0, 0.0, 1.0],
    };
    let sliced = base.section_half_space(normal, sec.offset_mm).ok()?;
    Some(sliced.tessellate(0.18, 0.25))
}

fn sample_hainbuch_bracket() -> PartDocument {
    let mut doc = PartDocument::empty("Hainbuch_Spannbock_120x80");
    doc.material = MaterialKind::Aluminum6061;

    let mut sk1 = Sketch2D::new();
    sk1.add_rectangle(0.0, 0.0, 120.0, 80.0, false);
    let s1 = doc.push_feature(
        "Skizze1 (Grundplatte 120×80)",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk1,
        },
    );
    doc.push_feature(
        "Austragen1 (Grundplatte)",
        FeatureKind::ExtrudeBoss {
            sketch_id: s1,
            depth_mm: 16.0,
            symmetric: false,
            reverse: false,
        },
    );

    let mut sk2 = Sketch2D::new();
    sk2.add_rectangle(0.0, -31.0, 120.0, 18.0, false);
    let s2 = doc.push_feature(
        "Skizze2 (Stehwand)",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 16.0),
            plane_feature_id: None,
            sketch: sk2,
        },
    );
    doc.push_feature(
        "Austragen2 (Stehwand)",
        FeatureKind::ExtrudeBoss {
            sketch_id: s2,
            depth_mm: 64.0,
            symmetric: false,
            reverse: false,
        },
    );

    doc.push_feature(
        "Bohrung1 (Lagerbohrung Ø32)",
        FeatureKind::HoleWizard {
            plane: PlaneRef::new(BasePlane::Front, 0.0),
            x_mm: 0.0,
            y_mm: 48.0,
            diameter_mm: 32.0,
            depth_mm: 100.0,
            through_all: true,
            counterbore_dia_mm: 0.0,
            counterbore_depth_mm: 0.0,
            thread_designation: None,
            countersink_dia_mm: 0.0,
            countersink_angle_deg: 90.0,
            modeled_thread_3d: false,
        },
    );

    for (idx, (hx, hy)) in [
        (-44.0, 22.0),
        (44.0, 22.0),
        (-44.0, -8.0),
        (44.0, -8.0),
    ]
    .into_iter()
    .enumerate()
    {
        doc.push_feature(
            format!("Befestigungsbohrung{} (M8)", idx + 1),
            FeatureKind::HoleWizard {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                x_mm: hx,
                y_mm: hy,
                diameter_mm: 9.0,
                depth_mm: 24.0,
                through_all: true,
                counterbore_dia_mm: 0.0,
                counterbore_depth_mm: 0.0,
                thread_designation: None,
                countersink_dia_mm: 0.0,
                countersink_angle_deg: 90.0,
                modeled_thread_3d: false,
            },
        );
    }

    let sig = |x: f32| EdgeSignature {
        midpoint: [x, 8.0, -40.0],
        length_mm: 16.0,
        is_circular: false,
        radius_mm: 0.0,
        curve_type: Some(CurveKind::Line),
        tangent: Some([0.0, 1.0, 0.0]),
        ..Default::default()
    };
    doc.push_feature(
        "Verrundung1 (R5,0 mm Plattenecken)",
        FeatureKind::Fillet {
            edge_ids: Vec::new(),
            edge_signatures: vec![sig(60.0), sig(-60.0)],
            radius_mm: 5.0,
        },
    );

    doc
}

fn serialize_state(st: &ServerState) -> Vec<u8> {
    let active_mesh = st.section_mesh.as_ref().unwrap_or(&st.last_build.mesh);
    let payload = ApiState {
        version: VERSION,
        revision: st.doc_revision,
        doc: &st.doc,
        section: st.section,
        material_color: st.doc.material.base_color(),
        material_name: st.doc.material.name(),
        mass_grams: st.last_build.mass_grams,
        mass_props: st.last_build.mass_props,
        rebuild_ms: st.last_build.elapsed_ms,
        reused_features: st.last_build.reused_features,
        evaluated_features: st.last_build.evaluated_features,
        diagnostics: &st.last_build.diagnostics,
        sketch_reports: &st.last_build.sketch_reports,
        reference_geometry: &st.last_build.reference_geometry,
        mesh: ApiMesh {
            positions: &active_mesh.positions,
            normals: &active_mesh.normals,
            vert_face_ids: &active_mesh.vert_face_ids,
            indices: &active_mesh.indices,
            edge_positions: &active_mesh.edge_positions,
            edge_segment_ids: &active_mesh.edge_segment_ids,
            faces: &active_mesh.faces,
            edges: &active_mesh.edges,
        },
    };
    serde_json::to_vec(&payload).unwrap_or_else(|_| b"{}".to_vec())
}

fn json_error(stream: &mut TcpStream, cors_origin: &str, status: &str, code: &str, msg: &str) {
    let payload = serde_json::json!({
        "error": msg,
        "code": code,
    });
    let bytes = serde_json::to_vec(&payload).unwrap_or_else(|_| b"{}".to_vec());
    send_response(stream, cors_origin, status, "application/json", "", &bytes);
}

fn reserve_build_slot(state: &Mutex<ServerState>, take_cache: bool) -> (u64, SectionConfig, RebuildCache) {
    let mut guard = lock_state(state);
    guard.request_seq += 1;
    let cache = if take_cache {
        std::mem::take(&mut guard.cache)
    } else {
        RebuildCache::default()
    };
    (guard.request_seq, guard.section, cache)
}

#[allow(clippy::too_many_arguments)]
fn apply_build(
    stream: &mut TcpStream,
    cors_origin: &str,
    state: &Mutex<ServerState>,
    seq: u64,
    doc: PartDocument,
    rebuilt: RebuildOutput,
    cache: RebuildCache,
    sec_mesh: Option<RenderMesh>,
    reset_section: Option<SectionConfig>,
) {
    let (json, stale) = {
        let mut guard = lock_state(state);
        let stale = seq <= guard.doc_revision;
        if !stale {
            if let Some(sec) = reset_section {
                guard.section = sec;
            }
            guard.doc_revision = seq;
            guard.doc = doc;
            guard.last_build = rebuilt;
            guard.cache = cache;
            guard.section_mesh = sec_mesh;
            // Invalidate derived caches so exports never serve stale drawings or G-code for a prior part
            guard.last_drawing = None;
            guard.last_cam = None;
        } else if guard.cache.is_empty() {
            guard.cache = cache;
        }
        (serialize_state(&guard), stale)
    };
    let extra = if stale {
        "X-Hainbuch-Stale: 1\r\n"
    } else {
        ""
    };
    send_response(stream, cors_origin, "200 OK", "application/json", extra, &json);
}

fn preset_collet() -> PartDocument {
    let mut doc = PartDocument::empty("Hainbuch_Spannkopf_SK65");
    doc.material = MaterialKind::AlloySteel42CrMo4;
    doc.push_feature(
        "Ausformung1 (Spannkonus SK65)",
        FeatureKind::LoftConic {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            bottom_dia_mm: 78.0,
            mid_dia_mm: 66.0,
            top_dia_mm: 52.0,
            height_mm: 58.0,
            ruled: false,
        },
    );
    doc.push_feature(
        "Bohrung1 (Spannbohrung Ø30)",
        FeatureKind::HoleWizard {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            x_mm: 0.0,
            y_mm: 0.0,
            diameter_mm: 30.0,
            depth_mm: 80.0,
            through_all: true,
            counterbore_dia_mm: 38.0,
            counterbore_depth_mm: 12.0,
            thread_designation: None,
            countersink_dia_mm: 0.0,
            countersink_angle_deg: 90.0,
            modeled_thread_3d: false,
        },
    );
    let mut sk_slot = Sketch2D::new();
    sk_slot.add_rectangle(0.0, 22.0, 4.0, 44.0, false);
    let s_slot = doc.push_feature(
        "Skizze1 (Spannschlitz)",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 14.0),
            plane_feature_id: None,
            sketch: sk_slot,
        },
    );
    doc.push_feature(
        "Schnitt1 (Spannschlitz)",
        FeatureKind::ExtrudeCut {
            sketch_id: s_slot,
            depth_mm: 50.0,
            through_all: false,
            symmetric: false,
            reverse: false,
        },
    );
    doc
}

fn preset_manifold() -> PartDocument {
    let mut doc = PartDocument::empty("Hainbuch_Kuehlblock_M3");
    doc.material = MaterialKind::Aluminum6061;
    let mut sk = Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 100.0, 66.0, false);
    let s1 = doc.push_feature(
        "Skizze1 (Gusskörper 100×66)",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "Austragen1 (Körper 32 mm)",
        FeatureKind::ExtrudeBoss {
            sketch_id: s1,
            depth_mm: 32.0,
            symmetric: false,
            reverse: false,
        },
    );
    doc.push_feature(
        "Formschräge1 (5° Entformung)",
        FeatureKind::Draft {
            neutral_plane: PlaneRef::new(BasePlane::Top, 0.0),
            angle_deg: 5.0,
        },
    );
    doc.push_feature(
        "Rippe1 (Verstärkungsrippe)",
        FeatureKind::Rib {
            plane: PlaneRef::new(BasePlane::Top, 32.0),
            x1_mm: -34.0,
            y1_mm: 0.0,
            x2_mm: 34.0,
            y2_mm: 0.0,
            thickness_mm: 8.0,
            height_mm: 14.0,
        },
    );
    doc.push_feature(
        "Sweep1 (3D-Kühlkanal Ø12)",
        FeatureKind::SweepPipe {
            spine_points: vec![[-62.0, 15.0, -10.0], [0.0, 15.0, 14.0], [62.0, 15.0, -10.0]],
            outer_dia_mm: 12.0,
            wall_mm: 0.0,
            cut: true,
        },
    );
    doc
}

fn handle_export(stream: &mut TcpStream, cors_origin: &str, state: &Mutex<ServerState>, kind: &str) {
    let (solid_copy, safe_name) = {
        let guard = lock_state(state);
        let safe_name: String = guard
            .doc
            .name
            .chars()
            .map(|c| {
                if c.is_alphanumeric() || c == '_' || c == '-' {
                    c
                } else {
                    '_'
                }
            })
            .collect();
        let copy = guard
            .last_build
            .solid
            .as_ref()
            .map(|s| s.deep_copy());
        (copy, safe_name)
    };

    let solid = match solid_copy {
        Some(Ok(s)) => s,
        Some(Err(e)) => {
            json_error(stream, cors_origin, "500 Internal Server Error", "export_copy_failed", &e.to_string());
            return;
        }
        None => {
            json_error(stream, cors_origin, "400 Bad Request", "no_solid", "Kein Volumenkörper für Export vorhanden");
            return;
        }
    };

    let (ext, mime) = match kind {
        "step" => ("step", "application/step"),
        "stl" => ("stl", "model/stl"),
        "iges" => ("igs", "application/iges"),
        "brep" => ("brep", "application/octet-stream"),
        _ => {
            json_error(stream, cors_origin, "404 Not Found", "unknown_export", "Unbekanntes Exportformat");
            return;
        }
    };

    let seq = EXPORT_COUNTER.fetch_add(1, Ordering::Relaxed);
    let pid = std::process::id();
    let tmp = std::env::temp_dir().join(format!("{safe_name}_{pid}_{seq}.{ext}"));

    let res = match kind {
        "step" => solid.export_step(&tmp),
        "stl" => solid.export_stl(&tmp, 0.1),
        "iges" => solid.export_iges(&tmp),
        "brep" => solid.export_brep(&tmp),
        _ => unreachable!(),
    };

    match res {
        Ok(()) => {
            let read_res = std::fs::read(&tmp);
            let _ = std::fs::remove_file(&tmp);
            match read_res {
                Ok(bytes) => {
                    let disp = format!("Content-Disposition: attachment; filename=\"{safe_name}.{ext}\"\r\n");
                    send_response(stream, cors_origin, "200 OK", mime, &disp, &bytes);
                }
                Err(e) => {
                    json_error(
                        stream,
                        cors_origin,
                        "500 Internal Server Error",
                        "export_read_failed",
                        &format!("Exportdatei konnte nicht gelesen werden: {e}"),
                    );
                }
            }
        }
        Err(e) => {
            let _ = std::fs::remove_file(&tmp);
            json_error(stream, cors_origin, "500 Internal Server Error", "export_failed", &e.to_string());
        }
    }
}

fn send_response(
    stream: &mut TcpStream,
    cors_origin: &str,
    status: &str,
    content_type: &str,
    extra_headers: &str,
    body: &[u8],
) {
    let cors_header = if cors_origin.is_empty() {
        String::new()
    } else {
        format!("Access-Control-Allow-Origin: {cors_origin}\r\nVary: Origin\r\n")
    };
    let header = format!(
        "HTTP/1.1 {status}\r\n\
         Content-Type: {content_type}\r\n\
         Content-Length: {}\r\n\
         {cors_header}\
         Cache-Control: no-store\r\n\
         Connection: close\r\n\
         {extra_headers}\r\n",
        body.len()
    );
    let mut out = Vec::with_capacity(header.len() + body.len());
    out.extend_from_slice(header.as_bytes());
    out.extend_from_slice(body);
    let _ = stream.write_all(&out);
    let _ = stream.flush();
    let _ = stream.shutdown(std::net::Shutdown::Write);
    // Drain any already-buffered unread request bytes before close to avoid spurious TCP RST on early rejections
    if stream.set_nonblocking(true).is_ok() {
        let mut drain = [0u8; 4096];
        let mut drained = 0usize;
        while drained < 65_536 {
            match stream.read(&mut drain) {
                Ok(0) | Err(_) => break,
                Ok(n) => drained += n,
            }
        }
    }
}

fn read_bounded_line(reader: &mut BufReader<TcpStream>, out: &mut String) -> Result<usize, &'static str> {
    out.clear();
    let n = reader
        .by_ref()
        .take(MAX_LINE_BYTES + 1)
        .read_line(out)
        .map_err(|_| "read_error")?;
    if out.len() as u64 > MAX_LINE_BYTES {
        return Err("line_too_long");
    }
    Ok(n)
}

fn handle_client(
    mut stream: TcpStream,
    state: Arc<Mutex<ServerState>>,
    port: u16,
    _conn_guard: ConnGuard,
) {
    let _ = stream.set_read_timeout(Some(Duration::from_secs(15)));
    let _ = stream.set_write_timeout(Some(Duration::from_secs(30)));
    let default_origin = format!("http://127.0.0.1:{port}");

    let mut reader = BufReader::new(match stream.try_clone() {
        Ok(s) => s,
        Err(_) => return,
    });

    let mut req_line = String::new();
    match read_bounded_line(&mut reader, &mut req_line) {
        Ok(0) => return,
        Ok(_) => {}
        Err("line_too_long") => {
            json_error(&mut stream, &default_origin, "431 Request Header Fields Too Large", "line_too_long", "Anfragezeile zu lang");
            return;
        }
        Err(_) => return,
    }

    let mut parts = req_line.split_whitespace();
    let method = parts.next().unwrap_or("GET").to_string();
    let raw_path = parts.next().unwrap_or("/").to_string();
    let path = raw_path.split('?').next().unwrap_or("/");

    let mut content_length: usize = 0;
    let mut saw_content_length = false;
    let mut is_chunked = false;
    let mut req_origin: Option<String> = None;
    let mut header_count: usize = 0;
    loop {
        let mut line = String::new();
        match read_bounded_line(&mut reader, &mut line) {
            Ok(0) => break,
            Ok(_) => {}
            Err("line_too_long") => {
                json_error(&mut stream, &default_origin, "431 Request Header Fields Too Large", "header_too_long", "HTTP-Headerzeile zu lang");
                return;
            }
            Err(_) => return,
        }
        let trimmed = line.trim();
        if trimmed.is_empty() {
            break;
        }
        header_count += 1;
        if header_count > MAX_HEADERS {
            json_error(&mut stream, &default_origin, "431 Request Header Fields Too Large", "too_many_headers", "Zu viele HTTP-Header");
            return;
        }
        if let Some((k, v)) = trimmed.split_once(':') {
            if k.eq_ignore_ascii_case("Content-Length") {
                if saw_content_length {
                    json_error(&mut stream, &default_origin, "400 Bad Request", "duplicate_content_length", "Doppelter Content-Length-Header");
                    return;
                }
                saw_content_length = true;
                match v.trim().parse::<usize>() {
                    Ok(len) => content_length = len,
                    Err(_) => {
                        json_error(&mut stream, &default_origin, "400 Bad Request", "invalid_content_length", "Ungültige Content-Length");
                        return;
                    }
                }
            } else if k.eq_ignore_ascii_case("Transfer-Encoding")
                && v.to_ascii_lowercase().contains("chunked")
            {
                is_chunked = true;
            } else if k.eq_ignore_ascii_case("Origin") {
                req_origin = Some(v.trim().to_string());
            }
        }
    }

    // Enforce strict localhost-only CORS: reject cross-origin POST / preflight from non-local origins
    let cors_origin = match req_origin.as_deref() {
        Some(orig) if is_allowed_local_origin(orig, port) => orig.to_string(),
        Some(_) => {
            if method == "POST" || method == "OPTIONS" {
                json_error(
                    &mut stream,
                    "",
                    "403 Forbidden",
                    "forbidden_origin",
                    "Cross-Origin-Anfragen sind nur von localhost erlaubt",
                );
                return;
            }
            String::new()
        }
        None => default_origin.clone(),
    };

    if is_chunked {
        json_error(
            &mut stream,
            &cors_origin,
            "411 Length Required",
            "chunked_unsupported",
            "Transfer-Encoding: chunked wird nicht unterstuetzt",
        );
        return;
    }

    if content_length > MAX_BODY_BYTES {
        json_error(
            &mut stream,
            &cors_origin,
            "413 Payload Too Large",
            "payload_too_large",
            "Anfragekörper überschreitet das 4-MiB-Limit",
        );
        return;
    }

    let mut body = vec![0u8; content_length];
    if content_length > 0 && reader.read_exact(&mut body).is_err() {
        json_error(
            &mut stream,
            &cors_origin,
            "400 Bad Request",
            "incomplete_body",
            "Anfragekörper konnte nicht vollständig gelesen werden",
        );
        return;
    }

    let co = cors_origin.as_str();
    match (method.as_str(), path) {
        ("GET", "/") | ("GET", "/index.html") => {
            send_response(
                &mut stream,
                co,
                "200 OK",
                "text/html; charset=utf-8",
                "",
                INDEX_HTML.as_bytes(),
            );
        }
        ("GET", "/vendor/three/three.module.js") => {
            send_response(
                &mut stream,
                co,
                "200 OK",
                "application/javascript; charset=utf-8",
                "",
                THREE_MODULE_JS.as_bytes(),
            );
        }
        ("GET", "/vendor/three/addons/controls/OrbitControls.js") => {
            send_response(
                &mut stream,
                co,
                "200 OK",
                "application/javascript; charset=utf-8",
                "",
                ORBIT_CONTROLS_JS.as_bytes(),
            );
        }
        ("GET", "/vendor/three/addons/environments/RoomEnvironment.js") => {
            send_response(
                &mut stream,
                co,
                "200 OK",
                "application/javascript; charset=utf-8",
                "",
                ROOM_ENVIRONMENT_JS.as_bytes(),
            );
        }
        ("GET", "/api/health") => {
            let payload = serde_json::json!({
                "status": "ok",
                "version": VERSION,
                "engine": "Hainbuch CAD + OpenCASCADE 7.9",
                "offline": true,
            });
            let json = serde_json::to_vec(&payload).unwrap_or_else(|_| b"{}".to_vec());
            send_response(&mut stream, co, "200 OK", "application/json", "", &json);
        }
        ("GET", "/api/state") => {
            let json = {
                let guard = lock_state(&state);
                serialize_state(&guard)
            };
            send_response(&mut stream, co, "200 OK", "application/json", "", &json);
        }
        ("GET", "/api/mesh") => {
            let json = {
                let guard = lock_state(&state);
                let active_mesh = guard.section_mesh.as_ref().unwrap_or(&guard.last_build.mesh);
                let payload = ApiMesh {
                    positions: &active_mesh.positions,
                    normals: &active_mesh.normals,
                    vert_face_ids: &active_mesh.vert_face_ids,
                    indices: &active_mesh.indices,
                    edge_positions: &active_mesh.edge_positions,
                    edge_segment_ids: &active_mesh.edge_segment_ids,
                    faces: &active_mesh.faces,
                    edges: &active_mesh.edges,
                };
                serde_json::to_vec(&payload).unwrap_or_else(|_| b"{}".to_vec())
            };
            send_response(&mut stream, co, "200 OK", "application/json", "", &json);
        }
        ("POST", "/api/sketch/solve") => match serde_json::from_slice::<Sketch2D>(&body) {
            Ok(mut sk) => {
                let report = sk.solve();
                let resp = SketchSolveResponse { sketch: sk, report };
                let json = serde_json::to_vec(&resp).unwrap_or_else(|_| b"{}".to_vec());
                send_response(&mut stream, co, "200 OK", "application/json", "", &json);
            }
            Err(e) => {
                json_error(&mut stream, co, "400 Bad Request", "invalid_sketch", &e.to_string());
            }
        },
        ("POST", "/api/sketch/op") => match serde_json::from_slice::<SketchOpRequest>(&body) {
            Ok(mut req) => {
                match req.op.as_str() {
                    "offset" => {
                        let d = if req.value.abs() < 1e-4 { 5.0 } else { req.value };
                        req.sketch.offset_all(d);
                    }
                    "mirror_y" => {
                        req.sketch.mirror_all(true);
                    }
                    "mirror_x" => {
                        req.sketch.mirror_all(false);
                    }
                    "trim" => {
                        if req.entity_id > 0 {
                            req.sketch.trim_entity(req.entity_id);
                        }
                    }
                    "auto_relations" => {
                        let tol = if req.value > 0.0 { req.value } else { 1.0 };
                        req.sketch.infer_relations(tol, 3.0);
                    }
                    _ => {}
                }
                let report = req.sketch.solve();
                let resp = SketchSolveResponse {
                    sketch: req.sketch,
                    report,
                };
                let json = serde_json::to_vec(&resp).unwrap_or_else(|_| b"{}".to_vec());
                send_response(&mut stream, co, "200 OK", "application/json", "", &json);
            }
            Err(e) => {
                json_error(&mut stream, co, "400 Bad Request", "invalid_sketch_op", &e.to_string());
            }
        },
        ("POST", "/api/section") => match serde_json::from_slice::<SectionConfig>(&body) {
            Ok(sec) => {
                let (rev, solid_copy) = {
                    let mut guard = lock_state(&state);
                    guard.section = sec;
                    let copy = if sec.enabled {
                        guard
                            .last_build
                            .solid
                            .as_ref()
                            .and_then(|s| s.deep_copy().ok())
                    } else {
                        None
                    };
                    (guard.doc_revision, copy)
                };
                let sec_mesh = compute_section_mesh(solid_copy.as_ref(), sec);
                let json = {
                    let mut guard = lock_state(&state);
                    if guard.doc_revision == rev {
                        guard.section_mesh = sec_mesh;
                    }
                    serialize_state(&guard)
                };
                send_response(&mut stream, co, "200 OK", "application/json", "", &json);
            }
            Err(e) => {
                json_error(&mut stream, co, "400 Bad Request", "invalid_section", &e.to_string());
            }
        },
        ("POST", "/api/doc") => match PartDocument::from_json_slice(&body) {
            Ok(new_doc) => {
                let (seq, sec, mut cache) = reserve_build_slot(&state, true);
                let rebuilt = new_doc.rebuild_incremental(&mut cache, 0.18);
                let sec_mesh = compute_section_mesh(rebuilt.solid.as_ref(), sec);
                apply_build(&mut stream, co, &state, seq, new_doc, rebuilt, cache, sec_mesh, None);
            }
            Err(err @ CoreError::UnsupportedVersion { .. }) => {
                json_error(&mut stream, co, "400 Bad Request", "unsupported_version", &err.to_string());
            }
            Err(e) => {
                json_error(&mut stream, co, "400 Bad Request", "invalid_document", &e.to_string());
            }
        },
        ("POST", "/api/preset/empty") => {
            let (seq, mut sec, mut cache) = reserve_build_slot(&state, false);
            sec.enabled = false;
            let doc = PartDocument::empty("Neues_Bauteil");
            let rebuilt = doc.rebuild_incremental(&mut cache, 0.18);
            apply_build(&mut stream, co, &state, seq, doc, rebuilt, cache, None, Some(sec));
        }
        ("POST", "/api/preset/flange") => {
            let (seq, sec, mut cache) = reserve_build_slot(&state, false);
            let doc = PartDocument::sample_hainbuch_flange();
            let rebuilt = doc.rebuild_incremental(&mut cache, 0.18);
            let sec_mesh = compute_section_mesh(rebuilt.solid.as_ref(), sec);
            apply_build(&mut stream, co, &state, seq, doc, rebuilt, cache, sec_mesh, None);
        }
        ("POST", "/api/preset/collet") => {
            let (seq, sec, mut cache) = reserve_build_slot(&state, false);
            let doc = preset_collet();
            let rebuilt = doc.rebuild_incremental(&mut cache, 0.18);
            let sec_mesh = compute_section_mesh(rebuilt.solid.as_ref(), sec);
            apply_build(&mut stream, co, &state, seq, doc, rebuilt, cache, sec_mesh, None);
        }
        ("POST", "/api/preset/manifold") => {
            let (seq, sec, mut cache) = reserve_build_slot(&state, false);
            let doc = preset_manifold();
            let rebuilt = doc.rebuild_incremental(&mut cache, 0.18);
            let sec_mesh = compute_section_mesh(rebuilt.solid.as_ref(), sec);
            apply_build(&mut stream, co, &state, seq, doc, rebuilt, cache, sec_mesh, None);
        }
        ("POST", "/api/preset/bracket") => {
            let (seq, sec, mut cache) = reserve_build_slot(&state, false);
            let doc = sample_hainbuch_bracket();
            let rebuilt = doc.rebuild_incremental(&mut cache, 0.18);
            let sec_mesh = compute_section_mesh(rebuilt.solid.as_ref(), sec);
            apply_build(&mut stream, co, &state, seq, doc, rebuilt, cache, sec_mesh, None);
        }
        ("GET", "/api/export/step") => handle_export(&mut stream, co, &state, "step"),
        ("GET", "/api/export/stl") => handle_export(&mut stream, co, &state, "stl"),
        ("GET", "/api/export/iges") => handle_export(&mut stream, co, &state, "iges"),
        ("GET", "/api/export/brep") => handle_export(&mut stream, co, &state, "brep"),
        // ===== Phase 4: Assembly (Baugruppen .hcasm) =====
        ("GET", "/api/assembly") => {
            let json = ensure_assembly_built(&state);
            send_response(&mut stream, co, "200 OK", "application/json", "", &json);
        }
        ("POST", "/api/assembly") => match serde_json::from_slice::<AssemblyDocument>(&body) {
            Ok(asm) => {
                let seq = {
                    let mut guard = lock_state(&state);
                    guard.asm_seq += 1;
                    guard.asm_seq
                };
                let built = asm.solve_and_build(0.24);
                let json = {
                    let mut guard = lock_state(&state);
                    if seq > guard.asm_revision {
                        guard.asm_revision = seq;
                        guard.assembly = asm;
                        guard.last_assembly = Some(built);
                    }
                    let out = guard.last_assembly.as_ref().unwrap();
                    serialize_assembly(&guard.assembly, out)
                };
                send_response(&mut stream, co, "200 OK", "application/json", "", &json);
            }
            Err(e) => {
                json_error(&mut stream, co, "400 Bad Request", "invalid_assembly", &e.to_string());
            }
        },
        ("POST", "/api/assembly/preset/chuck") => {
            let seq = {
                let mut guard = lock_state(&state);
                guard.asm_seq += 1;
                guard.asm_seq
            };
            let asm = AssemblyDocument::sample_hainbuch_chuck_assembly();
            let built = asm.solve_and_build(0.24);
            let json = {
                let mut guard = lock_state(&state);
                if seq > guard.asm_revision {
                    guard.asm_revision = seq;
                    guard.assembly = asm;
                    guard.last_assembly = Some(built);
                }
                let out = guard.last_assembly.as_ref().unwrap();
                serialize_assembly(&guard.assembly, out)
            };
            send_response(&mut stream, co, "200 OK", "application/json", "", &json);
        }
        ("POST", "/api/assembly/add-current-part") => {
            let (seq, mut asm) = {
                let mut guard = lock_state(&state);
                guard.asm_seq += 1;
                let mut a = guard.assembly.clone();
                let part = guard.doc.clone();
                let offset_x = (a.components.len() as f64) * 35.0;
                let nm = part.name.clone();
                let pn = format!("HB-PART-{}", a.components.len() + 1);
                let col = part.material.base_color();
                a.add_part_component(nm, pn, part, [offset_x, 0.0, 0.0], [0.0, 0.0, 0.0], false, col);
                (guard.asm_seq, a)
            };
            asm.exploded_factor = asm.exploded_factor.clamp(0.0, 2.5);
            let built = asm.solve_and_build(0.24);
            let json = {
                let mut guard = lock_state(&state);
                if seq > guard.asm_revision {
                    guard.asm_revision = seq;
                    guard.assembly = asm;
                    guard.last_assembly = Some(built);
                }
                let out = guard.last_assembly.as_ref().unwrap();
                serialize_assembly(&guard.assembly, out)
            };
            send_response(&mut stream, co, "200 OK", "application/json", "", &json);
        }
        ("GET", "/api/assembly/export/step") => {
            let _ = ensure_assembly_built(&state);
            let (name, copied_parts, fallback_solid) = {
                let guard = lock_state(&state);
                let mut parts: Vec<(String, [f32; 4], hainbuch_kernel::BrepSolid)> = Vec::new();
                if let Some(ref asm_out) = guard.last_assembly {
                    for p in &asm_out.component_parts {
                        if let Ok(sc) = p.solid.deep_copy() {
                            let label = if !p.name.trim().is_empty() {
                                p.name.clone()
                            } else {
                                p.part_number.clone()
                            };
                            parts.push((label, [p.color[0], p.color[1], p.color[2], 1.0], sc));
                        }
                    }
                }
                let s = if parts.is_empty() {
                    guard
                        .last_assembly
                        .as_ref()
                        .and_then(|a| a.compound_solid.as_ref())
                        .and_then(|c| c.deep_copy().ok())
                } else {
                    None
                };
                (guard.assembly.name.clone(), parts, s)
            };
            if copied_parts.is_empty() && fallback_solid.is_none() {
                json_error(&mut stream, co, "400 Bad Request", "empty_assembly", "Keine Baugruppen-Geometrie vorhanden");
                return;
            }
            let safe: String = name.chars().map(|c| if c.is_ascii_alphanumeric() || c == '_' || c == '-' { c } else { '_' }).collect();
            let seq = EXPORT_COUNTER.fetch_add(1, Ordering::Relaxed);
            let tmp = std::env::temp_dir().join(format!("{safe}_asm_{}_{seq}.step", std::process::id()));
            let export_res = if !copied_parts.is_empty() {
                let step_parts: Vec<hainbuch_kernel::AssemblyStepPart<'_>> = copied_parts
                    .iter()
                    .map(|(pname, rgba, solid)| hainbuch_kernel::AssemblyStepPart {
                        solid,
                        name: pname.clone(),
                        rgba: *rgba,
                    })
                    .collect();
                hainbuch_kernel::BrepSolid::export_assembly_step(&tmp, &name, &step_parts)
            } else {
                fallback_solid.as_ref().unwrap().export_step(&tmp)
            };
            match export_res {
                Ok(()) => {
                    let read_res = std::fs::read(&tmp);
                    let _ = std::fs::remove_file(&tmp);
                    match read_res {
                        Ok(bytes) => {
                            let disp = format!("Content-Disposition: attachment; filename=\"{safe}.step\"\r\n");
                            send_response(&mut stream, co, "200 OK", "application/step", &disp, &bytes);
                        }
                        Err(e) => {
                            json_error(
                                &mut stream,
                                co,
                                "500 Internal Server Error",
                                "export_read_failed",
                                &format!("Assembly-STEP konnte nicht gelesen werden: {e}"),
                            );
                        }
                    }
                }
                Err(e) => {
                    let _ = std::fs::remove_file(&tmp);
                    json_error(&mut stream, co, "500 Internal Server Error", "export_failed", &e.to_string());
                }
            }
        }
        ("GET", "/api/assembly/export/bom.csv") => {
            let _ = ensure_assembly_built(&state);
            let (name, csv) = {
                let guard = lock_state(&state);
                let bom = guard.last_assembly.as_ref().map(|a| a.bom.as_slice()).unwrap_or(&[]);
                (guard.assembly.name.clone(), bom_to_csv(bom))
            };
            let safe: String = name.chars().map(|c| if c.is_ascii_alphanumeric() || c == '_' || c == '-' { c } else { '_' }).collect();
            let disp = format!("Content-Disposition: attachment; filename=\"{safe}_BOM.csv\"\r\n");
            send_response(&mut stream, co, "200 OK", "text/csv; charset=utf-8", &disp, csv.as_bytes());
        }
        ("GET", "/api/assembly/export/hcasm") => {
            let (name, bytes) = {
                let guard = lock_state(&state);
                (guard.assembly.name.clone(), serde_json::to_vec_pretty(&guard.assembly).unwrap_or_default())
            };
            let safe: String = name.chars().map(|c| if c.is_ascii_alphanumeric() || c == '_' || c == '-' { c } else { '_' }).collect();
            let disp = format!("Content-Disposition: attachment; filename=\"{safe}.hcasm\"\r\n");
            send_response(&mut stream, co, "200 OK", "application/json", &disp, &bytes);
        }
        // ===== Phase 5a: 2D Technical Drawings (.hcdrw / SVG / PDF / DXF) =====
        ("POST", "/api/drawing/generate") => {
            let cfg_opt = if body.is_empty() {
                None
            } else {
                match serde_json::from_slice::<DrawingDocument>(&body) {
                    Ok(c) => Some(c),
                    Err(e) => {
                        json_error(&mut stream, co, "400 Bad Request", "invalid_drawing", &e.to_string());
                        return;
                    }
                }
            };
            match ensure_drawing_built(&state, cfg_opt) {
                Ok(drw) => {
                    let json = serde_json::to_vec(&drw).unwrap_or_else(|_| b"{}".to_vec());
                    send_response(&mut stream, co, "200 OK", "application/json", "", &json);
                }
                Err(msg) => json_error(&mut stream, co, "400 Bad Request", "drawing_failed", &msg),
            }
        }
        ("GET", "/api/drawing/export/svg") => {
            let drw_res = {
                let guard = lock_state(&state);
                guard.last_drawing.clone()
            };
            let drw = match drw_res {
                Some(d) => d,
                None => match ensure_drawing_built(&state, None) {
                    Ok(d) => d,
                    Err(msg) => { json_error(&mut stream, co, "400 Bad Request", "drawing_failed", &msg); return; }
                },
            };
            let disp = "Content-Disposition: attachment; filename=\"hainbuch_zeichnung.svg\"\r\n";
            send_response(&mut stream, co, "200 OK", "image/svg+xml; charset=utf-8", disp, drw.svg.as_bytes());
        }
        ("GET", "/api/drawing/export/pdf") => {
            let drw_res = {
                let guard = lock_state(&state);
                guard.last_drawing.clone()
            };
            let drw = match drw_res {
                Some(d) => d,
                None => match ensure_drawing_built(&state, None) {
                    Ok(d) => d,
                    Err(msg) => { json_error(&mut stream, co, "400 Bad Request", "drawing_failed", &msg); return; }
                },
            };
            let pdf = export_drawing_pdf(&drw);
            let disp = "Content-Disposition: attachment; filename=\"hainbuch_zeichnung.pdf\"\r\n";
            send_response(&mut stream, co, "200 OK", "application/pdf", disp, &pdf);
        }
        ("GET", "/api/drawing/export/dxf") => {
            let drw_res = {
                let guard = lock_state(&state);
                guard.last_drawing.clone()
            };
            let drw = match drw_res {
                Some(d) => d,
                None => match ensure_drawing_built(&state, None) {
                    Ok(d) => d,
                    Err(msg) => { json_error(&mut stream, co, "400 Bad Request", "drawing_failed", &msg); return; }
                },
            };
            let dxf = export_drawing_dxf(&drw);
            let disp = "Content-Disposition: attachment; filename=\"hainbuch_zeichnung.dxf\"\r\n";
            send_response(&mut stream, co, "200 OK", "application/dxf", disp, dxf.as_bytes());
        }
        ("GET", "/api/drawing/export/hcdrw") => {
            let drw_res = {
                let guard = lock_state(&state);
                guard.last_drawing.clone()
            };
            let drw = match drw_res {
                Some(d) => d,
                None => match ensure_drawing_built(&state, None) {
                    Ok(d) => d,
                    Err(msg) => { json_error(&mut stream, co, "400 Bad Request", "drawing_failed", &msg); return; }
                },
            };
            let bytes = serde_json::to_vec_pretty(&drw.config).unwrap_or_default();
            let disp = "Content-Disposition: attachment; filename=\"hainbuch_zeichnung.hcdrw\"\r\n";
            send_response(&mut stream, co, "200 OK", "application/json", disp, &bytes);
        }
        // ===== Phase 5b: 3D FEM Structural Simulation =====
        ("POST", "/api/fem/run") => {
            let Some(_fem_guard) = FemGuard::try_enter() else {
                json_error(
                    &mut stream,
                    co,
                    "429 Too Many Requests",
                    "fem_busy",
                    "Zu viele gleichzeitige FEM-Berechnungen aktiv",
                );
                return;
            };
            let mut cfg: FemConfig = if body.is_empty() {
                FemConfig::default()
            } else {
                match serde_json::from_slice(&body) {
                    Ok(c) => c,
                    Err(e) => {
                        json_error(&mut stream, co, "400 Bad Request", "invalid_fem_config", &e.to_string());
                        return;
                    }
                }
            };
            if let Err(msg) = sanitize_fem_config(&mut cfg) {
                json_error(&mut stream, co, "400 Bad Request", "invalid_fem_config", msg);
                return;
            }
            let (solid_opt, mesh, mp) = {
                let guard = lock_state(&state);
                (
                    guard.last_build.solid.as_ref().and_then(|s| s.deep_copy().ok()),
                    guard.last_build.mesh.clone(),
                    guard.last_build.mass_props,
                )
            };
            let Some(solid) = solid_opt else {
                json_error(&mut stream, co, "400 Bad Request", "empty_solid", "Kein 3D-Bauteil für FEM-Analyse vorhanden");
                return;
            };
            let res = run_fem_analysis(&solid, &mesh, &mp, &cfg);
            let json = serde_json::to_vec(&res).unwrap_or_else(|_| b"{}".to_vec());
            send_response(&mut stream, co, "200 OK", "application/json", "", &json);
        }
        // ===== Phase 5c: CAM & CNC G-Code =====
        ("POST", "/api/cam/generate") => {
            let cfg: CamConfig = if body.is_empty() {
                CamConfig::default()
            } else {
                match serde_json::from_slice(&body) {
                    Ok(c) => c,
                    Err(e) => {
                        json_error(&mut stream, co, "400 Bad Request", "invalid_cam_config", &e.to_string());
                        return;
                    }
                }
            };
            let (doc, mesh, mp) = {
                let guard = lock_state(&state);
                (guard.doc.clone(), guard.last_build.mesh.clone(), guard.last_build.mass_props)
            };
            let res = generate_cam_program(&doc, &mesh, &mp, &cfg);
            let json = serde_json::to_vec(&res).unwrap_or_else(|_| b"{}".to_vec());
            let mut guard = lock_state(&state);
            guard.last_cam = Some(res);
            send_response(&mut stream, co, "200 OK", "application/json", "", &json);
        }
        ("GET", "/api/cam/export/gcode") => {
            let cam_opt = {
                let guard = lock_state(&state);
                guard.last_cam.clone()
            };
            let cam = match cam_opt {
                Some(c) => c,
                None => {
                    let (doc, mesh, mp) = {
                        let guard = lock_state(&state);
                        (guard.doc.clone(), guard.last_build.mesh.clone(), guard.last_build.mass_props)
                    };
                    let res = generate_cam_program(&doc, &mesh, &mp, &CamConfig::default());
                    let mut guard = lock_state(&state);
                    guard.last_cam = Some(res.clone());
                    res
                }
            };
            let disp = "Content-Disposition: attachment; filename=\"hainbuch_cnc.nc\"\r\n";
            send_response(&mut stream, co, "200 OK", "text/plain; charset=utf-8", disp, cam.gcode.as_bytes());
        }
        ("OPTIONS", _) => {
            send_response(
                &mut stream,
                co,
                "204 No Content",
                "text/plain",
                "Access-Control-Allow-Methods: GET, POST, OPTIONS\r\nAccess-Control-Allow-Headers: Content-Type\r\n",
                b"",
            );
        }
        _ => {
            json_error(&mut stream, co, "404 Not Found", "not_found", "Endpunkt nicht gefunden");
        }
    }
}

fn build_initial_state() -> ServerState {
    let doc = PartDocument::sample_hainbuch_flange();
    let mut cache = RebuildCache::default();
    let last_build = doc.rebuild_incremental(&mut cache, 0.18);
    ServerState {
        doc,
        last_build,
        cache,
        section: SectionConfig::default(),
        section_mesh: None,
        request_seq: 0,
        doc_revision: 0,
        asm_seq: 0,
        asm_revision: 0,
        assembly: AssemblyDocument::sample_hainbuch_chuck_assembly(),
        last_assembly: None,
        last_drawing: None,
        last_cam: None,
    }
}

fn main() {
    let port: u16 = std::env::var("HAINBUCH_PORT")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(8095);
    let addr = format!("127.0.0.1:{port}");

    let initial = build_initial_state();
    println!(
        "Hainbuch CAD v{VERSION} Web Server ready on http://{addr} (initial rebuild {:.1} ms, {} faces, {:.3} kg)",
        initial.last_build.elapsed_ms,
        initial.last_build.mass_props.num_faces,
        initial.last_build.mass_grams / 1000.0
    );

    let state = Arc::new(Mutex::new(initial));
    let listener = TcpListener::bind(&addr).expect("bind web server port");

    for mut conn in listener.incoming().flatten() {
        let Some(guard) = ConnGuard::try_enter() else {
            json_error(
                &mut conn,
                "",
                "503 Service Unavailable",
                "server_busy",
                "Zu viele gleichzeitige Verbindungen",
            );
            continue;
        };
        let st = Arc::clone(&state);
        thread::spawn(move || handle_client(conn, st, port, guard));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::OnceLock;

    struct TestHttpResponse {
        status_line: String,
        headers: HashMap<String, String>,
        body: Vec<u8>,
    }

    fn shared_test_state() -> Arc<Mutex<ServerState>> {
        static STATE: OnceLock<Arc<Mutex<ServerState>>> = OnceLock::new();
        Arc::clone(STATE.get_or_init(|| Arc::new(Mutex::new(build_initial_state()))))
    }

    fn send_http(
        state: &Arc<Mutex<ServerState>>,
        method: &str,
        path: &str,
        extra_headers: impl FnOnce(u16) -> String,
        body: &[u8],
    ) -> TestHttpResponse {
        let listener = TcpListener::bind("127.0.0.1:0").expect("bind ephemeral test port");
        let port = listener.local_addr().expect("local_addr").port();
        let st = Arc::clone(state);

        let handle = thread::spawn(move || {
            let (conn, _) = listener.accept().expect("accept test connection");
            let guard = ConnGuard::try_enter().expect("test connection guard");
            handle_client(conn, st, port, guard);
        });

        let mut client = TcpStream::connect(("127.0.0.1", port)).expect("connect test server");
        let extra = extra_headers(port);
        let req_head = if body.is_empty() {
            format!("{method} {path} HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\n{extra}\r\n")
        } else {
            format!(
                "{method} {path} HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\nContent-Length: {}\r\n{extra}\r\n",
                body.len()
            )
        };
        let mut req_bytes = Vec::with_capacity(req_head.len() + body.len());
        req_bytes.extend_from_slice(req_head.as_bytes());
        req_bytes.extend_from_slice(body);
        client.write_all(&req_bytes).expect("write request");
        client.flush().expect("flush request");

        let mut raw = Vec::new();
        let mut buf = [0u8; 8192];
        loop {
            match client.read(&mut buf) {
                Ok(0) => break,
                Ok(n) => raw.extend_from_slice(&buf[..n]),
                Err(e) if e.kind() == std::io::ErrorKind::ConnectionReset && !raw.is_empty() => {
                    break;
                }
                Err(e) => panic!("read response: {e:?}"),
            }
        }
        handle.join().expect("server thread finished cleanly");

        let split = raw
            .windows(4)
            .position(|w| w == b"\r\n\r\n")
            .expect("HTTP response must contain header/body separator");
        let head_str = String::from_utf8_lossy(&raw[..split]);
        let mut lines = head_str.split("\r\n");
        let status_line = lines.next().unwrap_or_default().to_string();
        let mut headers = HashMap::new();
        for line in lines {
            if let Some((k, v)) = line.split_once(':') {
                headers.insert(k.trim().to_ascii_lowercase(), v.trim().to_string());
            }
        }
        let resp_body = raw[split + 4..].to_vec();
        TestHttpResponse {
            status_line,
            headers,
            body: resp_body,
        }
    }

    fn http_get(path: &str) -> TestHttpResponse {
        let st = shared_test_state();
        send_http(&st, "GET", path, |_| String::new(), b"")
    }

    #[test]
    fn cors_allows_only_exact_localhost_origins_for_port() {
        assert!(is_allowed_local_origin("http://127.0.0.1:8095", 8095));
        assert!(is_allowed_local_origin("http://localhost:8095/", 8095));
        assert!(is_allowed_local_origin("http://[::1]:8095", 8095));
        assert!(!is_allowed_local_origin("https://evil.example", 8095));
        assert!(!is_allowed_local_origin("http://127.0.0.1:9999", 8095));
        assert!(!is_allowed_local_origin("http://localhost.evil.com:8095", 8095));
    }

    #[test]
    fn fem_config_sanitization_clamps_resolution_and_rejects_nan_force() {
        let mut cfg = FemConfig {
            grid_resolution: 500,
            force_n: [0.0, -5000.0, 0.0],
            ..Default::default()
        };
        assert!(sanitize_fem_config(&mut cfg).is_ok());
        assert_eq!(cfg.grid_resolution, 24);

        cfg.grid_resolution = 1;
        assert!(sanitize_fem_config(&mut cfg).is_ok());
        assert_eq!(cfg.grid_resolution, 4);

        cfg.force_n = [f64::NAN, 0.0, 0.0];
        assert!(sanitize_fem_config(&mut cfg).is_err());

        cfg.force_n = [0.0, f64::INFINITY, 0.0];
        assert!(sanitize_fem_config(&mut cfg).is_err());
    }

    #[test]
    fn http_get_root_serves_offline_hainbuch_html() {
        let resp = http_get("/");
        assert_eq!(resp.status_line, "HTTP/1.1 200 OK");
        assert!(
            resp.headers
                .get("content-type")
                .is_some_and(|ct| ct.starts_with("text/html")),
            "expected text/html content-type, got {:?}",
            resp.headers.get("content-type")
        );
        let html = String::from_utf8(resp.body).expect("valid utf-8 html");
        assert!(html.contains("Hainbuch CAD"), "missing Hainbuch CAD branding");
        assert!(
            html.contains("/vendor/three/three.module.js"),
            "missing local vendored three.module.js importmap"
        );
        assert!(
            html.contains("/vendor/three/addons/"),
            "missing local vendored three addons importmap"
        );
        let lower = html.to_ascii_lowercase();
        for forbidden in ["unpkg.com", "jsdelivr", "cdnjs", "solidworks", "autocad"] {
            assert!(
                !lower.contains(forbidden),
                "index.html must not contain forbidden external/third-party reference: {forbidden}"
            );
        }
    }

    #[test]
    fn http_get_vendor_three_module_js_returns_javascript() {
        let resp = http_get("/vendor/three/three.module.js");
        assert_eq!(resp.status_line, "HTTP/1.1 200 OK");
        assert!(
            resp.headers
                .get("content-type")
                .is_some_and(|ct| ct.starts_with("application/javascript")),
            "expected application/javascript, got {:?}",
            resp.headers.get("content-type")
        );
        let js = String::from_utf8(resp.body).expect("valid utf-8 js");
        assert!(js.len() > 100_000, "three.module.js unexpectedly small");
        assert!(js.contains("REVISION = '168'"), "expected Three.js r168");
        assert!(js.contains("WebGLRenderer"), "expected WebGLRenderer export");
    }

    #[test]
    fn http_get_vendor_orbit_controls_js_returns_javascript() {
        let resp = http_get("/vendor/three/addons/controls/OrbitControls.js");
        assert_eq!(resp.status_line, "HTTP/1.1 200 OK");
        assert!(
            resp.headers
                .get("content-type")
                .is_some_and(|ct| ct.starts_with("application/javascript")),
            "expected application/javascript, got {:?}",
            resp.headers.get("content-type")
        );
        let js = String::from_utf8(resp.body).expect("valid utf-8 js");
        assert!(js.contains("class OrbitControls"), "expected OrbitControls class");
    }

    #[test]
    fn http_get_vendor_room_environment_js_returns_javascript() {
        let resp = http_get("/vendor/three/addons/environments/RoomEnvironment.js");
        assert_eq!(resp.status_line, "HTTP/1.1 200 OK");
        assert!(
            resp.headers
                .get("content-type")
                .is_some_and(|ct| ct.starts_with("application/javascript")),
            "expected application/javascript, got {:?}",
            resp.headers.get("content-type")
        );
        let js = String::from_utf8(resp.body).expect("valid utf-8 js");
        assert!(js.contains("class RoomEnvironment"), "expected RoomEnvironment class");
    }

    #[test]
    fn http_get_api_health_reports_dynamic_cargo_version() {
        let resp = http_get("/api/health");
        assert_eq!(resp.status_line, "HTTP/1.1 200 OK");
        assert_eq!(
            resp.headers.get("content-type").map(String::as_str),
            Some("application/json")
        );
        let v: serde_json::Value = serde_json::from_slice(&resp.body).expect("valid json");
        assert_eq!(v["status"], "ok");
        assert_eq!(v["version"], env!("CARGO_PKG_VERSION"));
        assert_eq!(v["offline"], true);
        assert!(
            v["engine"].as_str().is_some_and(|e| e.contains("Hainbuch CAD")),
            "expected Hainbuch CAD in engine field"
        );
    }

    #[test]
    fn http_get_api_state_returns_part_name_and_features() {
        let resp = http_get("/api/state");
        assert_eq!(resp.status_line, "HTTP/1.1 200 OK");
        assert_eq!(
            resp.headers.get("content-type").map(String::as_str),
            Some("application/json")
        );
        let v: serde_json::Value = serde_json::from_slice(&resp.body).expect("valid json");
        assert_eq!(v["version"], env!("CARGO_PKG_VERSION"));
        let name = v["doc"]["name"].as_str().expect("doc.name string");
        assert!(!name.is_empty(), "part name should be non-empty");
        let features = v["doc"]["features"].as_array().expect("doc.features array");
        assert!(!features.is_empty(), "default part should have features");
        assert!(
            v["mesh"]["positions"].as_array().is_some_and(|a| !a.is_empty()),
            "state mesh should include vertices"
        );
    }

    #[test]
    fn http_get_api_mesh_returns_non_empty_tessellation() {
        let resp = http_get("/api/mesh");
        assert_eq!(resp.status_line, "HTTP/1.1 200 OK");
        assert_eq!(
            resp.headers.get("content-type").map(String::as_str),
            Some("application/json")
        );
        let v: serde_json::Value = serde_json::from_slice(&resp.body).expect("valid json");
        assert!(
            v["positions"].as_array().is_some_and(|a| !a.is_empty()),
            "mesh positions must be non-empty"
        );
        assert!(
            v["normals"].as_array().is_some_and(|a| !a.is_empty()),
            "mesh normals must be non-empty"
        );
        assert!(
            v["indices"].as_array().is_some_and(|a| !a.is_empty()),
            "mesh indices must be non-empty"
        );
        assert!(
            v["faces"].as_array().is_some_and(|a| !a.is_empty()),
            "mesh faces must be non-empty"
        );
    }

    #[test]
    fn http_get_api_export_step_returns_valid_step_payload() {
        let resp = http_get("/api/export/step");
        assert_eq!(resp.status_line, "HTTP/1.1 200 OK");
        assert_eq!(
            resp.headers.get("content-type").map(String::as_str),
            Some("application/step")
        );
        assert!(
            resp.headers
                .get("content-disposition")
                .is_some_and(|d| d.contains(".step")),
            "expected .step attachment header"
        );
        let text = String::from_utf8_lossy(&resp.body);
        assert!(text.contains("ISO-10303-21;"), "missing STEP header");
        assert!(text.contains("END-ISO-10303-21;"), "missing STEP footer");
    }

    #[test]
    fn http_get_api_export_stl_returns_non_empty_stl_payload() {
        let resp = http_get("/api/export/stl");
        assert_eq!(resp.status_line, "HTTP/1.1 200 OK");
        assert_eq!(
            resp.headers.get("content-type").map(String::as_str),
            Some("model/stl")
        );
        assert!(
            resp.headers
                .get("content-disposition")
                .is_some_and(|d| d.contains(".stl")),
            "expected .stl attachment header"
        );
        assert!(
            resp.body.len() > 84,
            "STL export payload unexpectedly small: {} bytes",
            resp.body.len()
        );
    }

    #[test]
    fn http_unknown_api_route_returns_404_json() {
        let resp = http_get("/api/does-not-exist");
        assert_eq!(resp.status_line, "HTTP/1.1 404 Not Found");
        assert_eq!(
            resp.headers.get("content-type").map(String::as_str),
            Some("application/json")
        );
        let v: serde_json::Value = serde_json::from_slice(&resp.body).expect("valid error json");
        assert_eq!(v["code"], "not_found");
    }

    #[test]
    fn http_enforces_cors_on_post_and_options() {
        let st = shared_test_state();
        let denied = send_http(
            &st,
            "POST",
            "/api/section",
            |_| "Origin: https://evil.example\r\n".to_string(),
            br#"{"enabled":false,"axis":"Z","offset_mm":0.0}"#,
        );
        assert_eq!(denied.status_line, "HTTP/1.1 403 Forbidden");
        let v: serde_json::Value = serde_json::from_slice(&denied.body).expect("valid error json");
        assert_eq!(v["code"], "forbidden_origin");

        let preflight = send_http(
            &st,
            "OPTIONS",
            "/api/state",
            |port| format!("Origin: http://127.0.0.1:{port}\r\n"),
            b"",
        );
        assert_eq!(preflight.status_line, "HTTP/1.1 204 No Content");
        assert!(
            preflight
                .headers
                .get("access-control-allow-origin")
                .is_some_and(|o| o.starts_with("http://127.0.0.1:")),
            "expected matching localhost CORS header"
        );
    }
}
