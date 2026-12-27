#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]

mod security;
use security::{
    collect_assembly_external_paths, collect_part_external_paths, validate_assembly_dos_caps,
    validate_assembly_external_paths, validate_drawing_dos_caps, validate_part_dos_caps,
    validate_part_external_paths, validate_sketch2d_dos_caps,
};

use hainbuch_core::{
    assembly::{
        bom_to_csv, AssemblyBuildOutput, AssemblyCollision, AssemblyDocument, BomItem,
        ComponentRenderData,
    },
    cam::{generate_cam_program, CamConfig, CamResult},
    drawing::{
        export_drawing_dxf, export_drawing_pdf, generate_drawing, DrawingDocument, DrawingOutput,
    },
    fem::{run_fem_analysis_on_snapshot, run_fem_analysis_with_tnp, FemConfig, FemSolveSnapshot},
    import_cad_file, BasePlane, CoreError, CurveKind, DependencyGraph, EdgeSignature,
    FeatureDiagnostic, FeatureId, FeatureKind, MaterialKind, PartDocument, PlaneRef, RebuildCache,
    RebuildOutput, RefGeometry, RefPlaneDef,
};
use hainbuch_kernel::{BrepSolid, RenderMesh};
use hainbuch_sketch::{Sketch2D, SolveReport};
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};
use std::io::{BufRead, BufReader, Read, Write};
use std::net::{TcpListener, TcpStream};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

const VERSION: &str = env!("CARGO_PKG_VERSION");
const INDEX_HTML: &str = include_str!("../web/index.html");
const FAVICON_ICO: &[u8] = include_bytes!("../../../assets/HainbuchCAD.ico");
const APP_ICON_PNG: &[u8] = include_bytes!("../../../assets/HainbuchCAD.png");
const THREE_MODULE_JS: &str = include_str!("../web/vendor/three/three.module.js");
const ORBIT_CONTROLS_JS: &str =
    include_str!("../web/vendor/three/addons/controls/OrbitControls.js");
const ROOM_ENVIRONMENT_JS: &str =
    include_str!("../web/vendor/three/addons/environments/RoomEnvironment.js");
const MAX_BODY_BYTES: usize = 4 * 1024 * 1024;
const BODY_READ_CHUNK_BYTES: usize = 16 * 1024;
const REQUEST_READ_TIMEOUT: Duration = Duration::from_secs(15);
const MAX_LINE_BYTES: u64 = 8192;
const MAX_HEADERS: usize = 100;
const MAX_ACTIVE_CONNS: usize = 64;
const MAX_ACTIVE_FEM: usize = 2;
const MAX_ACTIVE_CAM: usize = 2;
const MAX_SERVER_UNDO: usize = 50;

static ACTIVE_CONNS: AtomicUsize = AtomicUsize::new(0);
static ACTIVE_FEM: AtomicUsize = AtomicUsize::new(0);
static ACTIVE_CAM: AtomicUsize = AtomicUsize::new(0);
static EXPORT_COUNTER: AtomicU64 = AtomicU64::new(1);

/// RAII private (`0o700` on Unix) temporary directory removed automatically on drop.
struct PrivateTempDir {
    path: PathBuf,
}

impl PrivateTempDir {
    fn new(prefix: &str) -> std::io::Result<Self> {
        let base = std::env::temp_dir();
        let pid = std::process::id();
        for _ in 0..64 {
            let seq = EXPORT_COUNTER.fetch_add(1, Ordering::Relaxed);
            let nanos = SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .map(|d| d.subsec_nanos())
                .unwrap_or(0);
            let candidate = base.join(format!("hainbuch_{prefix}_{pid}_{seq}_{nanos:09}"));
            #[cfg(unix)]
            {
                use std::os::unix::fs::DirBuilderExt;
                let mut builder = std::fs::DirBuilder::new();
                builder.mode(0o700);
                match builder.create(&candidate) {
                    Ok(()) => return Ok(Self { path: candidate }),
                    Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => continue,
                    Err(e) => return Err(e),
                }
            }
            #[cfg(not(unix))]
            {
                match std::fs::create_dir(&candidate) {
                    Ok(()) => return Ok(Self { path: candidate }),
                    Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => continue,
                    Err(e) => return Err(e),
                }
            }
        }
        Err(std::io::Error::new(
            std::io::ErrorKind::AlreadyExists,
            "Konnte kein eindeutiges privates Temp-Verzeichnis anlegen",
        ))
    }

    fn path(&self) -> &Path {
        &self.path
    }
}

impl Drop for PrivateTempDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.path);
    }
}

fn sanitize_ascii_filename(raw: &str, fallback: &str) -> String {
    let sanitized: String = raw
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '_' || c == '-' {
                c
            } else {
                '_'
            }
        })
        .collect();
    let trimmed = sanitized.trim_matches('_');
    if trimmed.is_empty() {
        fallback.to_string()
    } else {
        trimmed.chars().take(96).collect()
    }
}

/// Validates HTTP `Host` headers to prevent DNS-rebinding attacks against loopback servers.
/// Allows only `localhost`, `127.0.0.1`, or `[::1]` with an optional valid `:port`.
fn is_allowed_local_host(host: &str) -> bool {
    let trimmed = host.trim();
    if trimmed.is_empty() {
        return false;
    }
    if let Some(rest) = trimmed.strip_prefix("[::1]") {
        if rest.is_empty() {
            return true;
        }
        return rest.strip_prefix(':').is_some_and(|p| {
            !p.is_empty() && p.bytes().all(|b| b.is_ascii_digit()) && p.parse::<u16>().is_ok()
        });
    }
    if trimmed.starts_with('[') {
        return false;
    }
    let (hostname, port_opt) = match trimmed.rsplit_once(':') {
        Some((h, p)) => (h, Some(p)),
        None => (trimmed, None),
    };
    let host_ok = hostname.eq_ignore_ascii_case("localhost") || hostname == "127.0.0.1";
    if !host_ok {
        return false;
    }
    match port_opt {
        None => true,
        Some(p) => {
            !p.is_empty() && p.bytes().all(|b| b.is_ascii_digit()) && p.parse::<u16>().is_ok()
        }
    }
}

fn decode_base64(input: &str) -> Result<Vec<u8>, &'static str> {
    fn val(b: u8) -> Option<u8> {
        match b {
            b'A'..=b'Z' => Some(b - b'A'),
            b'a'..=b'z' => Some(b - b'a' + 26),
            b'0'..=b'9' => Some(b - b'0' + 52),
            b'+' => Some(62),
            b'/' => Some(63),
            _ => None,
        }
    }
    let filtered: Vec<u8> = input.bytes().filter(|b| !b.is_ascii_whitespace()).collect();
    if filtered.is_empty() || !filtered.len().is_multiple_of(4) {
        return Err("Ungültige Base64-Länge");
    }
    let mut out = Vec::with_capacity((filtered.len() / 4) * 3);
    for (idx, chunk) in filtered.as_chunks::<4>().0.iter().enumerate() {
        let is_last = idx + 1 == filtered.len() / 4;
        let a = val(chunk[0]).ok_or("Ungültiges Base64-Zeichen")?;
        let b = val(chunk[1]).ok_or("Ungültiges Base64-Zeichen")?;
        let pad_c = chunk[2] == b'=';
        let pad_d = chunk[3] == b'=';
        if (pad_c || pad_d) && !is_last {
            return Err("Base64-Padding nur am Ende zulässig");
        }
        if pad_c && !pad_d {
            return Err("Ungültiges Base64-Padding");
        }
        out.push((a << 2) | (b >> 4));
        if !pad_c {
            let c = val(chunk[2]).ok_or("Ungültiges Base64-Zeichen")?;
            out.push((b << 4) | (c >> 2));
            if !pad_d {
                let d = val(chunk[3]).ok_or("Ungültiges Base64-Zeichen")?;
                out.push((c << 6) | d);
            }
        }
    }
    Ok(out)
}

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

struct CamGuard;

impl CamGuard {
    fn try_enter() -> Option<Self> {
        let prev = ACTIVE_CAM.fetch_add(1, Ordering::AcqRel);
        if prev >= MAX_ACTIVE_CAM {
            ACTIVE_CAM.fetch_sub(1, Ordering::AcqRel);
            None
        } else {
            Some(Self)
        }
    }
}

impl Drop for CamGuard {
    fn drop(&mut self) {
        ACTIVE_CAM.fetch_sub(1, Ordering::AcqRel);
    }
}

fn is_allowed_local_origin(origin: &str, port: u16) -> bool {
    let trimmed = origin.trim().trim_end_matches('/');
    trimmed.eq_ignore_ascii_case(&format!("http://127.0.0.1:{port}"))
        || trimmed.eq_ignore_ascii_case(&format!("http://localhost:{port}"))
        || trimmed.eq_ignore_ascii_case(&format!("http://[::1]:{port}"))
}

fn constant_time_eq(a: &[u8], b: &[u8]) -> bool {
    if a.len() != b.len() {
        return false;
    }
    let mut diff = 0u8;
    for (&x, &y) in a.iter().zip(b.iter()) {
        diff |= x ^ y;
    }
    diff == 0
}

fn is_valid_host_token(host: &str) -> bool {
    let h = host.trim();
    !h.is_empty()
        && h.len() <= 253
        && h.bytes()
            .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'.' | b'-' | b':' | b'[' | b']'))
}

fn is_xfp_https(xfp: Option<&str>) -> bool {
    xfp.and_then(|s| s.split(',').next())
        .is_some_and(|proto| proto.trim().eq_ignore_ascii_case("https"))
}

fn is_same_host_origin(origin: &str, host: &str, require_https: bool) -> bool {
    let trimmed = origin.trim().trim_end_matches('/');
    let https_rest = trimmed
        .strip_prefix("https://")
        .or_else(|| trimmed.strip_prefix("HTTPS://"));
    if let Some(orig_host) = https_rest {
        return orig_host.eq_ignore_ascii_case(host.trim());
    }
    if require_https {
        return false;
    }
    let http_rest = trimmed
        .strip_prefix("http://")
        .or_else(|| trimmed.strip_prefix("HTTP://"));
    match http_rest {
        Some(orig_host) => orig_host.eq_ignore_ascii_case(host.trim()),
        None => false,
    }
}

fn build_scrubbed_root_location(raw_path: &str) -> String {
    let remaining: Vec<&str> = raw_path
        .split_once('?')
        .map(|(_, q)| {
            q.split('&')
                .filter(|pair| {
                    !pair.is_empty()
                        && !pair.bytes().any(|b| b <= 0x20 || b == 0x7f)
                        && pair.split_once('=').map(|(k, _)| k) != Some("token")
                        && *pair != "token"
                })
                .collect()
        })
        .unwrap_or_default();
    if remaining.is_empty() {
        "/".to_string()
    } else {
        format!("/?{}", remaining.join("&"))
    }
}

fn extract_query_token(raw_path: &str) -> Option<&str> {
    let (_, query) = raw_path.split_once('?')?;
    for pair in query.split('&') {
        if let Some((k, v)) = pair.split_once('=') {
            if k == "token" && !v.is_empty() {
                return Some(v);
            }
        }
    }
    None
}

fn extract_cookie_token(cookie_hdr: &str) -> Option<&str> {
    for part in cookie_hdr.split(';') {
        if let Some((k, v)) = part.trim().split_once('=') {
            if k.trim() == "hb_auth" && !v.trim().is_empty() {
                return Some(v.trim());
            }
        }
    }
    None
}

fn extract_bearer_token(auth_hdr: &str) -> Option<&str> {
    let trimmed = auth_hdr.trim();
    let rest = trimmed
        .strip_prefix("Bearer ")
        .or_else(|| trimmed.strip_prefix("bearer "))?;
    let tok = rest.trim();
    if tok.is_empty() {
        None
    } else {
        Some(tok)
    }
}

fn sanitize_fem_config(cfg: &mut FemConfig) -> Result<(), &'static str> {
    cfg.grid_resolution = cfg.grid_resolution.clamp(4, 24);
    if !cfg.force_n.iter().all(|v| v.is_finite()) {
        return Err("force_n enthaelt ungueltige nicht-endliche Werte (NaN/Inf)");
    }
    Ok(())
}

fn sanitize_cam_config(cfg: &mut CamConfig) -> Result<(), &'static str> {
    if !cfg.stock_allowance_mm.is_finite()
        || !cfg.stepdown_mm.is_finite()
        || !cfg.stepover_ratio.is_finite()
        || !cfg.safe_z_mm.is_finite()
    {
        return Err("CAM-Konfiguration enthaelt nicht-endliche Werte (NaN/Inf)");
    }
    cfg.stock_allowance_mm = cfg.stock_allowance_mm.clamp(0.0, 50.0);
    cfg.stepdown_mm = cfg.stepdown_mm.clamp(0.1, 50.0);
    cfg.stepover_ratio = cfg.stepover_ratio.clamp(0.05, 0.95);
    cfg.safe_z_mm = cfg.safe_z_mm.clamp(5.0, 500.0);
    if cfg.fixtures.len() > 64 {
        return Err("Maximal 64 Spannmittel-Fixtures pro CAM-Anfrage zulaessig");
    }
    for f in &cfg.fixtures {
        if !f.min_cad.iter().all(|v| v.is_finite()) || !f.max_cad.iter().all(|v| v.is_finite()) {
            return Err("Fixture-Koordinaten muessen endlich sein");
        }
    }
    let env = &cfg.machine_envelope;
    if ![
        env.x_min, env.x_max, env.y_min, env.y_max, env.z_min, env.z_max,
    ]
    .iter()
    .all(|v| v.is_finite())
        || env.x_min >= env.x_max
        || env.y_min >= env.y_max
        || env.z_min >= env.z_max
    {
        return Err("Ungueltiger Maschinen-Arbeitsraum in CamConfig");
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
    undo_stack: Vec<PartDocument>,
    redo_stack: Vec<PartDocument>,
    last_build: RebuildOutput,
    cache: RebuildCache,
    section: SectionConfig,
    section_mesh: Option<RenderMesh>,
    request_seq: u64,
    doc_revision: u64,
    section_seq: u64,
    drawing_seq: u64,
    cam_seq: u64,
    asm_seq: u64,
    asm_revision: u64,
    assembly: AssemblyDocument,
    last_assembly: Option<AssemblyBuildOutput>,
    last_drawing: Option<DrawingOutput>,
    last_cam: Option<CamResult>,
    import_temp_dirs: Vec<PrivateTempDir>,
}

impl ServerState {
    fn push_undo_snapshot(&mut self, snapshot: PartDocument) {
        self.undo_stack.push(snapshot);
        if self.undo_stack.len() > MAX_SERVER_UNDO {
            self.undo_stack.remove(0);
        }
        self.redo_stack.clear();
    }

    fn clear_undo_history(&mut self) {
        self.undo_stack.clear();
        self.redo_stack.clear();
    }
}

fn send_forbidden_step_path(stream: &mut TcpStream, cors_origin: &str) {
    let payload = serde_json::json!({
        "error": "forbidden_step_path",
        "code": "forbidden_step_path",
        "message": "Externe CAD-Dateipfade außerhalb der Server-Importsitzung sind nicht erlaubt",
    });
    let bytes = serde_json::to_vec(&payload).unwrap_or_else(|_| b"{}".to_vec());
    send_response(
        stream,
        cors_origin,
        "403 Forbidden",
        "application/json",
        "",
        &bytes,
    );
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
    let (asm_rev, asm_opt) = {
        let guard = lock_state(state);
        if let Some(ref out) = guard.last_assembly {
            return serialize_assembly(&guard.assembly, out);
        }
        (guard.asm_revision, guard.assembly.clone())
    };
    let built = asm_opt.solve_and_build(0.24);
    let mut guard = lock_state(state);
    if guard.asm_revision == asm_rev {
        let out_json = serialize_assembly(&guard.assembly, &built);
        guard.last_assembly = Some(built);
        out_json
    } else if let Some(ref out) = guard.last_assembly {
        serialize_assembly(&guard.assembly, out)
    } else {
        serialize_assembly(&asm_opt, &built)
    }
}

fn ensure_drawing_built(
    state: &Arc<Mutex<ServerState>>,
    custom_cfg: Option<DrawingDocument>,
) -> Result<DrawingOutput, String> {
    let (rev, base_drw_seq, doc, solid_opt, mesh, mp, mass_g) = {
        let guard = lock_state(state);
        let copy = guard
            .last_build
            .solid
            .as_ref()
            .and_then(|s| s.deep_copy().ok());
        (
            guard.doc_revision,
            guard.drawing_seq,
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
    if guard.doc_revision == rev && guard.drawing_seq == base_drw_seq {
        guard.drawing_seq += 1;
        guard.last_drawing = Some(drw.clone());
    }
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
    #[serde(default)]
    branch_policy: Option<hainbuch_sketch::BranchPolicy>,
}

#[derive(Deserialize)]
#[serde(untagged)]
enum SketchSolveRequest {
    WithPolicy {
        sketch: Sketch2D,
        #[serde(default)]
        branch_policy: hainbuch_sketch::BranchPolicy,
    },
    Plain(Sketch2D),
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
    undo_depth: usize,
    redo_depth: usize,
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

    for (idx, (hx, hy)) in [(-44.0, 22.0), (44.0, 22.0), (-44.0, -8.0), (44.0, -8.0)]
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
            radius_end_mm: None,
        },
    );

    doc
}

fn serialize_state(st: &ServerState) -> Vec<u8> {
    let active_mesh = st.section_mesh.as_ref().unwrap_or(&st.last_build.mesh);
    let payload = ApiState {
        version: VERSION,
        revision: st.doc_revision,
        undo_depth: st.undo_stack.len(),
        redo_depth: st.redo_stack.len(),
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

fn snapshot_build_context(
    state: &Mutex<ServerState>,
) -> (
    u64,
    SectionConfig,
    u64,
    hainbuch_core::evidence::ContentHash,
) {
    let guard = lock_state(state);
    (
        guard.doc_revision,
        guard.section,
        guard.section_seq,
        hainbuch_core::evidence::ContentHash::from_json(&guard.doc),
    )
}

fn validate_part_document_dag_and_refs(doc: &PartDocument) -> Result<(), (&'static str, String)> {
    let mut pos_map: HashMap<FeatureId, usize> = HashMap::with_capacity(doc.features.len());
    for (idx, feat) in doc.features.iter().enumerate() {
        if feat.id == 0 || feat.id == u32::MAX {
            return Err((
                "invalid_document",
                format!(
                    "Feature '{}' besitzt ungültige Feature-ID {}",
                    feat.name, feat.id
                ),
            ));
        }
        if pos_map.insert(feat.id, idx).is_some() {
            return Err((
                "invalid_document",
                format!("Doppelte Feature-ID {} im Bauteil '{}'", feat.id, doc.name),
            ));
        }
    }

    let mut has_active_solid = false;
    let mut has_any_solid = false;
    for (idx, feat) in doc.features.iter().enumerate() {
        let direct_refs: Vec<FeatureId> = match &feat.kind {
            FeatureKind::Sketch {
                plane_feature_id, ..
            }
            | FeatureKind::SplitFace {
                plane_feature_id, ..
            }
            | FeatureKind::TextEngrave {
                plane_feature_id, ..
            } => plane_feature_id.iter().copied().collect(),
            FeatureKind::RefPlane {
                definition:
                    Some(RefPlaneDef::OffsetAngle {
                        parent_plane_id: Some(pid),
                        ..
                    }),
                ..
            } => vec![*pid],
            FeatureKind::ExtrudeBoss { sketch_id, .. }
            | FeatureKind::ExtrudeCut { sketch_id, .. }
            | FeatureKind::RevolveBoss { sketch_id, .. }
            | FeatureKind::RevolveCut { sketch_id, .. } => vec![*sketch_id],
            FeatureKind::SweepPipe {
                spine_sketch_3d_id, ..
            } => spine_sketch_3d_id.iter().copied().collect(),
            FeatureKind::SweepProfile {
                sketch_id,
                spine_sketch_3d_id,
                ..
            } => {
                let mut refs = vec![*sketch_id];
                if let Some(s3d_id) = spine_sketch_3d_id {
                    refs.push(*s3d_id);
                }
                refs
            }
            FeatureKind::MultiSketchLoft { sketch_ids, .. } => sketch_ids.clone(),
            FeatureKind::BooleanCombine {
                secondary_sketch_id,
                ..
            } => vec![*secondary_sketch_id],
            FeatureKind::CircularBodyPattern { axis_ref, .. } => axis_ref.iter().copied().collect(),
            _ => Vec::new(),
        };
        for r in direct_refs {
            match pos_map.get(&r) {
                None => {
                    return Err((
                        "invalid_reference",
                        format!(
                            "Feature '{}' (#{}) referenziert nicht existierendes Feature #{r}",
                            feat.name, feat.id
                        ),
                    ));
                }
                Some(&ref_pos) if ref_pos >= idx => {
                    return Err((
                        "dag_violation",
                        format!(
                            "DAG-Verletzung: '{}' (#{}) darf nicht vor seiner Referenz #{r} stehen",
                            feat.name, feat.id
                        ),
                    ));
                }
                Some(_) => {}
            }
        }

        if DependencyGraph::requires_base_body(&feat.kind) {
            if !feat.suppressed && !has_active_solid {
                return Err((
                    "dag_violation",
                    format!(
                        "DAG-Verletzung: '{}' (#{}) benötigt einen aktiven Grundkörper davor",
                        feat.name, feat.id
                    ),
                ));
            }
            if feat.suppressed && !has_any_solid {
                return Err((
                    "dag_violation",
                    format!(
                        "DAG-Verletzung: unterdrücktes Feature '{}' (#{}) benötigt einen Grundkörper davor",
                        feat.name, feat.id
                    ),
                ));
            }
        }
        if DependencyGraph::creates_base_solid(&feat.kind) {
            has_any_solid = true;
            if !feat.suppressed {
                has_active_solid = true;
            }
        }
    }

    for (&owner_fid, keys) in &doc.tnp_face_refs {
        if let Some(&owner_pos) = pos_map.get(&owner_fid) {
            for k in keys {
                if k.feature_id != 0 {
                    match pos_map.get(&k.feature_id) {
                        None => {
                            return Err((
                                "invalid_reference",
                                format!(
                                    "TNP-Flächenreferenz von Feature #{owner_fid} zeigt auf fehlendes Feature #{}",
                                    k.feature_id
                                ),
                            ));
                        }
                        Some(&p_pos) if p_pos >= owner_pos => {
                            return Err((
                                "dag_violation",
                                format!(
                                    "TNP-DAG-Verletzung: Feature #{owner_fid} referenziert nicht-vorgelagertes Feature #{}",
                                    k.feature_id
                                ),
                            ));
                        }
                        Some(_) => {}
                    }
                }
            }
        }
    }
    for (&owner_fid, keys) in &doc.tnp_edge_refs {
        if let Some(&owner_pos) = pos_map.get(&owner_fid) {
            for k in keys {
                for efid in [k.face_a.feature_id, k.face_b.feature_id] {
                    if efid != 0 {
                        match pos_map.get(&efid) {
                            None => {
                                return Err((
                                    "invalid_reference",
                                    format!(
                                        "TNP-Kantenreferenz von Feature #{owner_fid} zeigt auf fehlendes Feature #{efid}"
                                    ),
                                ));
                            }
                            Some(&p_pos) if p_pos >= owner_pos => {
                                return Err((
                                    "dag_violation",
                                    format!(
                                        "TNP-DAG-Verletzung: Feature #{owner_fid} referenziert nicht-vorgelagertes Feature #{efid}"
                                    ),
                                ));
                            }
                            Some(_) => {}
                        }
                    }
                }
            }
        }
    }

    let dag =
        DependencyGraph::build_with_tnp(&doc.features, &doc.tnp_face_refs, &doc.tnp_edge_refs);
    let cycles = dag.detect_cycles();
    if !cycles.is_empty() {
        return Err((
            "dag_violation",
            format!("Zyklische Feature-Abhängigkeit erkannt: {:?}", cycles[0]),
        ));
    }

    let (resolved, param_errs) = hainbuch_core::params::resolve_parameters(&doc.parameters);
    if !param_errs.is_empty() {
        let msg = param_errs
            .into_iter()
            .map(|(k, e)| format!("{k}: {e:?}"))
            .collect::<Vec<_>>()
            .join("; ");
        return Err((
            "invalid_parameters",
            format!("Ungültige Parameter-Ausdrücke: {msg}"),
        ));
    }
    if let Some((bad_k, _)) = resolved.iter().find(|(_, v)| !v.is_finite()) {
        return Err((
            "invalid_parameters",
            format!("Parameter '{bad_k}' liefert nicht-endlichen Wert"),
        ));
    }

    Ok(())
}

fn clamp_rollback_count(doc: &mut PartDocument) {
    if let Some(rc) = doc.rollback_count {
        doc.rollback_count = Some(rc.min(doc.features.len()));
    }
}

#[allow(clippy::too_many_arguments)]
fn apply_build(
    stream: &mut TcpStream,
    cors_origin: &str,
    state: &Mutex<ServerState>,
    base_rev: u64,
    sec_seq: u64,
    mut doc: PartDocument,
    rebuilt: RebuildOutput,
    cache: RebuildCache,
    sec_mesh: Option<RenderMesh>,
    reset_section: Option<SectionConfig>,
    purge_unreferenced_imports: bool,
    record_undo: bool,
    new_import_temp_dir: Option<PrivateTempDir>,
) {
    clamp_rollback_count(&mut doc);
    let after_hash = hainbuch_core::evidence::ContentHash::from_json(&doc);
    let (json, stale) = {
        let mut guard = lock_state(state);
        let stale = guard.doc_revision != base_rev;
        if !stale {
            let before_hash = hainbuch_core::evidence::ContentHash::from_json(&guard.doc);
            if let Some(dir) = new_import_temp_dir {
                guard.import_temp_dirs.push(dir);
            }
            if let Some(sec) = reset_section {
                guard.section = sec;
                guard.section_seq += 1;
            }
            let prev_doc = std::mem::replace(&mut guard.doc, doc);
            if record_undo {
                if before_hash != after_hash {
                    guard.push_undo_snapshot(prev_doc);
                }
            } else {
                guard.clear_undo_history();
            }
            guard.request_seq += 1;
            guard.doc_revision = guard.request_seq;
            if reset_section.is_some() || guard.section_seq == sec_seq {
                guard.section_mesh = sec_mesh;
            } else {
                guard.section_mesh = compute_section_mesh(rebuilt.solid.as_ref(), guard.section);
            }
            guard.last_build = rebuilt;
            guard.cache = cache;
            // Invalidate derived caches so exports never serve stale drawings or G-code for a prior part
            guard.last_drawing = None;
            guard.last_cam = None;
            if purge_unreferenced_imports {
                // Drop any private import temp dirs no longer referenced by active part or assembly paths
                let mut referenced = HashSet::new();
                collect_part_external_paths(&guard.doc, &mut referenced);
                collect_assembly_external_paths(&guard.assembly, &mut referenced);
                guard.import_temp_dirs.retain(|dir| {
                    let canon_dir = std::fs::canonicalize(dir.path()).ok();
                    referenced.iter().any(|p| {
                        p.starts_with(dir.path())
                            || canon_dir.as_ref().is_some_and(|cd| {
                                std::fs::canonicalize(p).is_ok_and(|cp| cp.starts_with(cd))
                            })
                    })
                });
            } else {
                const MAX_SESSION_IMPORT_DIRS: usize = 16;
                while guard.import_temp_dirs.len() > MAX_SESSION_IMPORT_DIRS {
                    guard.import_temp_dirs.remove(0);
                }
            }
        } else if guard.cache.is_empty() {
            guard.cache = cache;
        }
        (serialize_state(&guard), stale)
    };
    let extra = if stale { "X-Hainbuch-Stale: 1\r\n" } else { "" };
    send_response(
        stream,
        cors_origin,
        "200 OK",
        "application/json",
        extra,
        &json,
    );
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
            spine_sketch_3d_id: None,
            outer_dia_mm: 12.0,
            wall_mm: 0.0,
            cut: true,
        },
    );
    doc
}

fn handle_export(
    stream: &mut TcpStream,
    cors_origin: &str,
    extra_headers: &str,
    state: &Mutex<ServerState>,
    kind: &str,
) {
    let (solid_copy, safe_name) = {
        let guard = lock_state(state);
        let safe_name = sanitize_ascii_filename(&guard.doc.name, "hainbuch_part");
        let copy = guard.last_build.solid.as_ref().map(|s| s.deep_copy());
        (copy, safe_name)
    };

    let solid = match solid_copy {
        Some(Ok(s)) => s,
        Some(Err(e)) => {
            json_error(
                stream,
                cors_origin,
                "500 Internal Server Error",
                "export_copy_failed",
                &e.to_string(),
            );
            return;
        }
        None => {
            json_error(
                stream,
                cors_origin,
                "400 Bad Request",
                "no_solid",
                "Kein Volumenkörper für Export vorhanden",
            );
            return;
        }
    };

    let (ext, mime) = match kind {
        "step" => ("step", "application/step"),
        "stl" => ("stl", "model/stl"),
        "iges" => ("igs", "application/iges"),
        "brep" => ("brep", "application/octet-stream"),
        "obj" => ("obj", "text/plain; charset=utf-8"),
        "gltf" => ("gltf", "model/gltf+json"),
        _ => {
            json_error(
                stream,
                cors_origin,
                "404 Not Found",
                "unknown_export",
                "Unbekanntes Exportformat",
            );
            return;
        }
    };

    let tmp_dir = match PrivateTempDir::new("export") {
        Ok(d) => d,
        Err(e) => {
            json_error(
                stream,
                cors_origin,
                "500 Internal Server Error",
                "temp_dir_failed",
                &format!("Privates Temp-Verzeichnis konnte nicht erstellt werden: {e}"),
            );
            return;
        }
    };
    let tmp = tmp_dir.path().join(format!("{safe_name}.{ext}"));

    let res = match kind {
        "step" => solid.export_step(&tmp),
        "stl" => solid.export_stl(&tmp, 0.1),
        "iges" => solid.export_iges(&tmp),
        "brep" => solid.export_brep(&tmp),
        "obj" => solid.export_obj(&tmp),
        "gltf" => solid.export_gltf(&tmp),
        _ => unreachable!(),
    };

    match res {
        Ok(()) => match std::fs::read(&tmp) {
            Ok(bytes) => {
                let disp = format!(
                    "Content-Disposition: attachment; filename=\"{safe_name}.{ext}\"\r\n{extra_headers}"
                );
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
        },
        Err(e) => {
            json_error(
                stream,
                cors_origin,
                "500 Internal Server Error",
                "export_failed",
                &e.to_string(),
            );
        }
    }
}

#[derive(Deserialize)]
struct ImportJsonRequest {
    filename: String,
    content_base64: String,
}

fn percent_decode_lossy(input: &str) -> String {
    let bytes = input.as_bytes();
    let mut out = Vec::with_capacity(bytes.len());
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] == b'%' && i + 2 < bytes.len() {
            let hi = (bytes[i + 1] as char).to_digit(16);
            let lo = (bytes[i + 2] as char).to_digit(16);
            if let (Some(h), Some(l)) = (hi, lo) {
                out.push(((h << 4) | l) as u8);
                i += 3;
                continue;
            }
        }
        out.push(bytes[i]);
        i += 1;
    }
    String::from_utf8_lossy(&out).into_owned()
}

fn handle_import(
    stream: &mut TcpStream,
    cors_origin: &str,
    state: &Mutex<ServerState>,
    content_type: Option<&str>,
    x_filename: Option<&str>,
    body: &[u8],
) {
    let is_json_ct = content_type
        .map(|ct| ct.to_ascii_lowercase().contains("application/json"))
        .unwrap_or(false);

    let (raw_filename, payload_bytes) = if let (Some(fname), false) = (x_filename, is_json_ct) {
        (percent_decode_lossy(fname), body.to_vec())
    } else if let Ok(req) = serde_json::from_slice::<ImportJsonRequest>(body) {
        match decode_base64(&req.content_base64) {
            Ok(decoded) => (req.filename, decoded),
            Err(msg) => {
                json_error(
                    stream,
                    cors_origin,
                    "400 Bad Request",
                    "invalid_base64",
                    msg,
                );
                return;
            }
        }
    } else if let Some(fname) = x_filename {
        (percent_decode_lossy(fname), body.to_vec())
    } else {
        json_error(
            stream,
            cors_origin,
            "400 Bad Request",
            "invalid_import_request",
            "Erwartet JSON {filename, content_base64} oder Rohdaten mit X-Filename-Header",
        );
        return;
    };

    if payload_bytes.is_empty() {
        json_error(
            stream,
            cors_origin,
            "400 Bad Request",
            "empty_import",
            "Importdatei ist leer",
        );
        return;
    }
    if payload_bytes.len() > MAX_BODY_BYTES {
        json_error(
            stream,
            cors_origin,
            "413 Payload Too Large",
            "payload_too_large",
            "Importdatei überschreitet das 4-MiB-Limit",
        );
        return;
    }

    let base_name = Path::new(&raw_filename)
        .file_name()
        .and_then(|s| s.to_str())
        .unwrap_or("");
    let ext = Path::new(base_name)
        .extension()
        .and_then(|s| s.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    if !matches!(
        ext.as_str(),
        "step" | "stp" | "iges" | "igs" | "brep" | "brp" | "stl"
    ) {
        json_error(
            stream,
            cors_origin,
            "400 Bad Request",
            "unsupported_import_format",
            "Unterstützte Importformate: .step, .stp, .iges, .igs, .brep, .brp, .stl",
        );
        return;
    }

    let raw_stem = Path::new(base_name)
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("imported_part");
    let safe_stem = sanitize_ascii_filename(raw_stem, "imported_part");

    let tmp_dir = match PrivateTempDir::new("import") {
        Ok(d) => d,
        Err(e) => {
            json_error(
                stream,
                cors_origin,
                "500 Internal Server Error",
                "temp_dir_failed",
                &format!("Privates Temp-Verzeichnis konnte nicht erstellt werden: {e}"),
            );
            return;
        }
    };
    let tmp_file = tmp_dir.path().join(format!("{safe_stem}.{ext}"));
    if let Err(e) = std::fs::write(&tmp_file, &payload_bytes) {
        json_error(
            stream,
            cors_origin,
            "500 Internal Server Error",
            "import_write_failed",
            &format!("Temporäre Importdatei konnte nicht geschrieben werden: {e}"),
        );
        return;
    }

    // Validate CAD payload via import_cad_file before mutating document state
    if let Err(e) = import_cad_file(&tmp_file) {
        json_error(
            stream,
            cors_origin,
            "400 Bad Request",
            "import_failed",
            &e.to_string(),
        );
        return;
    }

    let (base_rev, sec, sec_seq, _) = snapshot_build_context(state);
    let mut cache = RebuildCache::default();
    let mut doc = PartDocument::empty(&safe_stem);
    doc.push_feature(
        format!("CAD_Import_{safe_stem}"),
        FeatureKind::ImportedStep { path: tmp_file },
    );
    let rebuilt = doc.rebuild_incremental(&mut cache, 0.18);
    if rebuilt.solid.is_none() {
        json_error(
            stream,
            cors_origin,
            "400 Bad Request",
            "import_failed",
            "Importierte CAD-Datei ergab keinen gültigen Volumenkörper",
        );
        return;
    }
    let sec_mesh = compute_section_mesh(rebuilt.solid.as_ref(), sec);
    apply_build(
        stream,
        cors_origin,
        state,
        base_rev,
        sec_seq,
        doc,
        rebuilt,
        cache,
        sec_mesh,
        None,
        true,
        false,
        Some(tmp_dir),
    );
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

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ReadErr {
    Timeout,
    LineTooLong,
    UnexpectedEof,
    Io,
}

fn remaining_read_timeout(deadline: Instant) -> Result<Duration, ReadErr> {
    match deadline.checked_duration_since(Instant::now()) {
        Some(rem) if !rem.is_zero() => Ok(rem),
        _ => Err(ReadErr::Timeout),
    }
}

fn read_bounded_line(
    reader: &mut BufReader<TcpStream>,
    out: &mut String,
    deadline: Instant,
) -> Result<usize, ReadErr> {
    out.clear();
    loop {
        let rem = remaining_read_timeout(deadline)?;
        let _ = reader.get_ref().set_read_timeout(Some(rem));
        match reader.by_ref().take(MAX_LINE_BYTES + 1).read_line(out) {
            Ok(n) => {
                if out.len() as u64 > MAX_LINE_BYTES {
                    return Err(ReadErr::LineTooLong);
                }
                return Ok(n);
            }
            Err(e) if e.kind() == std::io::ErrorKind::Interrupted => continue,
            Err(e)
                if matches!(
                    e.kind(),
                    std::io::ErrorKind::TimedOut | std::io::ErrorKind::WouldBlock
                ) =>
            {
                return Err(ReadErr::Timeout);
            }
            Err(_) => return Err(ReadErr::Io),
        }
    }
}

fn read_bounded_body(
    reader: &mut BufReader<TcpStream>,
    content_length: usize,
    deadline: Instant,
) -> Result<Vec<u8>, ReadErr> {
    let mut body = Vec::with_capacity(content_length.min(BODY_READ_CHUNK_BYTES));
    let mut chunk = [0u8; BODY_READ_CHUNK_BYTES];
    let mut remaining_bytes = content_length;
    while remaining_bytes > 0 {
        let rem_time = remaining_read_timeout(deadline)?;
        let _ = reader.get_ref().set_read_timeout(Some(rem_time));
        let to_read = remaining_bytes.min(chunk.len());
        match reader.read(&mut chunk[..to_read]) {
            Ok(0) => return Err(ReadErr::UnexpectedEof),
            Ok(n) => {
                body.extend_from_slice(&chunk[..n]);
                remaining_bytes -= n;
            }
            Err(e) if e.kind() == std::io::ErrorKind::Interrupted => continue,
            Err(e)
                if matches!(
                    e.kind(),
                    std::io::ErrorKind::TimedOut | std::io::ErrorKind::WouldBlock
                ) =>
            {
                return Err(ReadErr::Timeout);
            }
            Err(_) => return Err(ReadErr::Io),
        }
    }
    Ok(body)
}

fn handle_client(
    stream: TcpStream,
    state: Arc<Mutex<ServerState>>,
    port: u16,
    conn_guard: ConnGuard,
    remote_token: Option<Arc<String>>,
) {
    handle_client_with_timeout_and_token(
        stream,
        state,
        port,
        conn_guard,
        REQUEST_READ_TIMEOUT,
        remote_token.as_deref().map(String::as_str),
    );
}

#[cfg(test)]
fn handle_client_with_timeout(
    stream: TcpStream,
    state: Arc<Mutex<ServerState>>,
    port: u16,
    conn_guard: ConnGuard,
    read_timeout: Duration,
) {
    handle_client_with_timeout_and_token(stream, state, port, conn_guard, read_timeout, None);
}

fn handle_client_with_timeout_and_token(
    mut stream: TcpStream,
    state: Arc<Mutex<ServerState>>,
    port: u16,
    _conn_guard: ConnGuard,
    read_timeout: Duration,
    remote_token: Option<&str>,
) {
    let deadline = Instant::now() + read_timeout;
    let _ = stream.set_read_timeout(Some(read_timeout));
    let _ = stream.set_write_timeout(Some(Duration::from_secs(30)));
    let default_origin = format!("http://127.0.0.1:{port}");

    let mut reader = BufReader::new(match stream.try_clone() {
        Ok(s) => s,
        Err(_) => return,
    });

    let mut req_line = String::new();
    match read_bounded_line(&mut reader, &mut req_line, deadline) {
        Ok(0) => return,
        Ok(_) => {}
        Err(ReadErr::LineTooLong) => {
            json_error(
                &mut stream,
                &default_origin,
                "431 Request Header Fields Too Large",
                "line_too_long",
                "Anfragezeile zu lang",
            );
            return;
        }
        Err(ReadErr::Timeout) => {
            json_error(
                &mut stream,
                "",
                "408 Request Timeout",
                "request_timeout",
                "Zeitüberschreitung beim Lesen der HTTP-Anfrage",
            );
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
    let mut req_host: Option<String> = None;
    let mut duplicate_host = false;
    let mut req_content_type: Option<String> = None;
    let mut req_x_filename: Option<String> = None;
    let mut req_cookie: Option<String> = None;
    let mut req_authorization: Option<String> = None;
    let mut req_xfp: Option<String> = None;
    let mut req_sec_fetch_site: Option<String> = None;
    let mut header_count: usize = 0;
    loop {
        let mut line = String::new();
        match read_bounded_line(&mut reader, &mut line, deadline) {
            Ok(0) => break,
            Ok(_) => {}
            Err(ReadErr::LineTooLong) => {
                json_error(
                    &mut stream,
                    &default_origin,
                    "431 Request Header Fields Too Large",
                    "header_too_long",
                    "HTTP-Headerzeile zu lang",
                );
                return;
            }
            Err(ReadErr::Timeout) => {
                json_error(
                    &mut stream,
                    "",
                    "408 Request Timeout",
                    "request_timeout",
                    "Zeitüberschreitung beim Lesen der HTTP-Header",
                );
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
            json_error(
                &mut stream,
                &default_origin,
                "431 Request Header Fields Too Large",
                "too_many_headers",
                "Zu viele HTTP-Header",
            );
            return;
        }
        if let Some((k, v)) = trimmed.split_once(':') {
            if k.eq_ignore_ascii_case("Content-Length") {
                if saw_content_length {
                    json_error(
                        &mut stream,
                        &default_origin,
                        "400 Bad Request",
                        "duplicate_content_length",
                        "Doppelter Content-Length-Header",
                    );
                    return;
                }
                saw_content_length = true;
                match v.trim().parse::<usize>() {
                    Ok(len) => content_length = len,
                    Err(_) => {
                        json_error(
                            &mut stream,
                            &default_origin,
                            "400 Bad Request",
                            "invalid_content_length",
                            "Ungültige Content-Length",
                        );
                        return;
                    }
                }
            } else if k.eq_ignore_ascii_case("Transfer-Encoding")
                && v.to_ascii_lowercase().contains("chunked")
            {
                is_chunked = true;
            } else if k.eq_ignore_ascii_case("Origin") {
                req_origin = Some(v.trim().to_string());
            } else if k.eq_ignore_ascii_case("Host") {
                if req_host.is_some() {
                    duplicate_host = true;
                } else {
                    req_host = Some(v.trim().to_string());
                }
            } else if k.eq_ignore_ascii_case("Content-Type") {
                req_content_type = Some(v.trim().to_string());
            } else if k.eq_ignore_ascii_case("X-Filename") {
                req_x_filename = Some(v.trim().to_string());
            } else if k.eq_ignore_ascii_case("Cookie") {
                let piece = v.trim();
                if !piece.is_empty() {
                    match &mut req_cookie {
                        Some(existing) => {
                            existing.push_str("; ");
                            existing.push_str(piece);
                        }
                        None => req_cookie = Some(piece.to_string()),
                    }
                }
            } else if k.eq_ignore_ascii_case("Authorization") {
                req_authorization = Some(v.trim().to_string());
            } else if k.eq_ignore_ascii_case("X-Forwarded-Proto") {
                req_xfp = Some(v.trim().to_string());
            } else if k.eq_ignore_ascii_case("Sec-Fetch-Site") {
                req_sec_fetch_site = Some(v.trim().to_string());
            }
        }
    }

    let mut set_auth_cookie_header = String::new();
    let mut query_ok_on_get = false;
    let cors_origin = if let Some(expected_tok) = remote_token {
        if duplicate_host || !req_host.as_deref().is_some_and(is_valid_host_token) {
            json_error(
                &mut stream,
                "",
                "403 Forbidden",
                "forbidden_host",
                "Ungueltiger Host-Header",
            );
            return;
        }
        let xfp_https = is_xfp_https(req_xfp.as_deref());
        let host_str = req_host.as_deref().unwrap_or("");
        let resolved_cors = match req_origin.as_deref() {
            Some(orig)
                if (!xfp_https && is_allowed_local_origin(orig, port))
                    || is_same_host_origin(orig, host_str, xfp_https) =>
            {
                orig.to_string()
            }
            Some(_) => {
                if method == "POST" || method == "OPTIONS" {
                    json_error(
                        &mut stream,
                        "",
                        "403 Forbidden",
                        "forbidden_origin",
                        "Cross-Origin-Anfrage abgelehnt",
                    );
                    return;
                }
                String::new()
            }
            None => String::new(),
        };

        if method != "OPTIONS" {
            let query_tok = extract_query_token(&raw_path);
            let cookie_tok = req_cookie.as_deref().and_then(extract_cookie_token);
            let bearer_tok = req_authorization.as_deref().and_then(extract_bearer_token);
            let exp_bytes = expected_tok.as_bytes();
            let query_ok = query_tok.is_some_and(|t| constant_time_eq(t.as_bytes(), exp_bytes));
            let cookie_ok = cookie_tok.is_some_and(|t| constant_time_eq(t.as_bytes(), exp_bytes));
            let bearer_ok = bearer_tok.is_some_and(|t| constant_time_eq(t.as_bytes(), exp_bytes));
            if !(query_ok || cookie_ok || bearer_ok) {
                json_error(
                    &mut stream,
                    "",
                    "401 Unauthorized",
                    "unauthorized",
                    "Gueltiger Zugangs-Token erforderlich (?token=...)",
                );
                return;
            }
            if method == "POST" && req_origin.is_none() && !bearer_ok {
                let sfs_ok = req_sec_fetch_site.as_deref().is_some_and(|s| {
                    s.eq_ignore_ascii_case("same-origin") || s.eq_ignore_ascii_case("none")
                });
                let ct_ok = req_content_type.as_deref().is_some_and(|ct| {
                    let lower = ct.trim().to_ascii_lowercase();
                    lower.starts_with("application/json")
                        || lower.starts_with("application/octet-stream")
                });
                if !(sfs_ok && ct_ok) {
                    json_error(
                        &mut stream,
                        "",
                        "403 Forbidden",
                        "forbidden_csrf",
                        "Fehlender Origin-Header bei zustandsaendernder POST-Anfrage abgelehnt",
                    );
                    return;
                }
            }
            if query_ok && method == "GET" {
                query_ok_on_get = true;
                let secure_attr = if xfp_https { "; Secure" } else { "" };
                set_auth_cookie_header = format!(
                    "Set-Cookie: hb_auth={expected_tok}; Path=/; HttpOnly; SameSite=Lax{secure_attr}\r\n"
                );
            }
        }
        resolved_cors
    } else {
        // DNS-rebinding protection: require a single valid loopback Host header
        if duplicate_host || !req_host.as_deref().is_some_and(is_allowed_local_host) {
            json_error(
                &mut stream,
                "",
                "403 Forbidden",
                "forbidden_host",
                "Ungültiger Host-Header (nur localhost, 127.0.0.1 oder [::1] erlaubt)",
            );
            return;
        }

        // Enforce strict localhost-only CORS: reject cross-origin POST / preflight from non-local origins
        match req_origin.as_deref() {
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
        }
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

    let body = if content_length > 0 {
        match read_bounded_body(&mut reader, content_length, deadline) {
            Ok(b) => b,
            Err(ReadErr::Timeout) => {
                json_error(
                    &mut stream,
                    &cors_origin,
                    "408 Request Timeout",
                    "request_timeout",
                    "Zeitüberschreitung beim Lesen des Anfragekörpers",
                );
                return;
            }
            Err(_) => {
                json_error(
                    &mut stream,
                    &cors_origin,
                    "400 Bad Request",
                    "incomplete_body",
                    "Anfragekörper konnte nicht vollständig gelesen werden",
                );
                return;
            }
        }
    } else {
        Vec::new()
    };

    let co = cors_origin.as_str();
    let cookie_extra = set_auth_cookie_header.as_str();
    match (method.as_str(), path) {
        ("GET", "/") | ("GET", "/index.html") => {
            if query_ok_on_get {
                let loc = build_scrubbed_root_location(&raw_path);
                let extra = format!("Location: {loc}\r\n{set_auth_cookie_header}");
                send_response(
                    &mut stream,
                    co,
                    "303 See Other",
                    "text/plain; charset=utf-8",
                    &extra,
                    b"",
                );
            } else {
                send_response(
                    &mut stream,
                    co,
                    "200 OK",
                    "text/html; charset=utf-8",
                    cookie_extra,
                    INDEX_HTML.as_bytes(),
                );
            }
        }
        ("GET", "/favicon.ico") => {
            send_response(
                &mut stream,
                co,
                "200 OK",
                "image/x-icon",
                cookie_extra,
                FAVICON_ICO,
            );
        }
        ("GET", "/icon.png") => {
            send_response(
                &mut stream,
                co,
                "200 OK",
                "image/png",
                cookie_extra,
                APP_ICON_PNG,
            );
        }
        ("GET", "/vendor/three/three.module.js") => {
            send_response(
                &mut stream,
                co,
                "200 OK",
                "application/javascript; charset=utf-8",
                cookie_extra,
                THREE_MODULE_JS.as_bytes(),
            );
        }
        ("GET", "/vendor/three/addons/controls/OrbitControls.js") => {
            send_response(
                &mut stream,
                co,
                "200 OK",
                "application/javascript; charset=utf-8",
                cookie_extra,
                ORBIT_CONTROLS_JS.as_bytes(),
            );
        }
        ("GET", "/vendor/three/addons/environments/RoomEnvironment.js") => {
            send_response(
                &mut stream,
                co,
                "200 OK",
                "application/javascript; charset=utf-8",
                cookie_extra,
                ROOM_ENVIRONMENT_JS.as_bytes(),
            );
        }
        ("GET", "/api/health") => {
            let cstats = hainbuch_core::cache::cache_stats();
            let occt_mtx = hainbuch_kernel::occt_mutex_profile();
            let payload = serde_json::json!({
                "status": "ok",
                "version": VERSION,
                "engine": "Hainbuch CAD + OpenCASCADE 7.9",
                "offline": true,
                "memory_telemetry": {
                    "cache_entries": cstats.entries,
                    "memory_bytes": cstats.memory_bytes,
                    "native_occt_bytes": cstats.native_occt_bytes,
                    "memory_budget_bytes": cstats.memory_budget_bytes,
                    "evicted_pinned_count": cstats.evicted_pinned_count,
                    "evicted_pinned_bytes": cstats.evicted_pinned_bytes,
                    "process_rss_bytes": cstats.process_rss_bytes,
                    "cache_hits": cstats.hits,
                    "cache_misses": cstats.misses,
                    "occt_mutex": {
                        "acquisitions": occt_mtx.acquisitions,
                        "contended": occt_mtx.contended,
                        "total_wait_ns": occt_mtx.total_wait_ns,
                        "max_wait_ns": occt_mtx.max_wait_ns,
                    },
                },
            });
            let json = serde_json::to_vec(&payload).unwrap_or_else(|_| b"{}".to_vec());
            send_response(
                &mut stream,
                co,
                "200 OK",
                "application/json",
                cookie_extra,
                &json,
            );
        }
        ("GET", "/api/state") => {
            let json = {
                let guard = lock_state(&state);
                serialize_state(&guard)
            };
            send_response(
                &mut stream,
                co,
                "200 OK",
                "application/json",
                cookie_extra,
                &json,
            );
        }
        ("GET", "/api/mesh") => {
            let json = {
                let guard = lock_state(&state);
                let active_mesh = guard
                    .section_mesh
                    .as_ref()
                    .unwrap_or(&guard.last_build.mesh);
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
            send_response(
                &mut stream,
                co,
                "200 OK",
                "application/json",
                cookie_extra,
                &json,
            );
        }
        ("POST", "/api/sketch/solve") => {
            match serde_json::from_slice::<SketchSolveRequest>(&body) {
                Ok(req) => {
                    let (mut sk, policy) = match req {
                        SketchSolveRequest::WithPolicy {
                            sketch,
                            branch_policy,
                        } => (sketch, Some(branch_policy)),
                        SketchSolveRequest::Plain(sketch) => (sketch, None),
                    };
                    if let Err(msg) = validate_sketch2d_dos_caps(&sk) {
                        json_error(&mut stream, co, "400 Bad Request", "limit_exceeded", &msg);
                        return;
                    }
                    let report = if let Some(pol) = policy {
                        match sk.solve_with_policy(pol) {
                            Ok(r) => r,
                            Err(r) => *r,
                        }
                    } else {
                        sk.solve()
                    };
                    let resp = SketchSolveResponse { sketch: sk, report };
                    let json = serde_json::to_vec(&resp).unwrap_or_else(|_| b"{}".to_vec());
                    send_response(&mut stream, co, "200 OK", "application/json", "", &json);
                }
                Err(e) => {
                    json_error(
                        &mut stream,
                        co,
                        "400 Bad Request",
                        "invalid_sketch",
                        &e.to_string(),
                    );
                }
            }
        }
        ("POST", "/api/sketch/op") => match serde_json::from_slice::<SketchOpRequest>(&body) {
            Ok(mut req) => {
                if let Err(msg) = validate_sketch2d_dos_caps(&req.sketch) {
                    json_error(&mut stream, co, "400 Bad Request", "limit_exceeded", &msg);
                    return;
                }
                match req.op.as_str() {
                    "offset" => {
                        if !req.value.is_finite() {
                            json_error(
                                &mut stream,
                                co,
                                "400 Bad Request",
                                "invalid_sketch_op",
                                "Offset value must be finite",
                            );
                            return;
                        }
                        let d = if req.value.abs() < 1e-4 {
                            5.0
                        } else {
                            req.value.clamp(-5_000.0, 5_000.0)
                        };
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
                        let tol = if req.value.is_finite() && req.value > 0.0 {
                            req.value.clamp(1e-4, 25.0)
                        } else {
                            1.0
                        };
                        req.sketch.infer_relations(tol, 3.0);
                    }
                    _ => {}
                }
                if let Err(msg) = validate_sketch2d_dos_caps(&req.sketch) {
                    json_error(&mut stream, co, "400 Bad Request", "limit_exceeded", &msg);
                    return;
                }
                let default_policy = if matches!(req.op.as_str(), "mirror_x" | "mirror_y") {
                    hainbuch_sketch::BranchPolicy::AllowExplicitFlip
                } else {
                    hainbuch_sketch::BranchPolicy::Preserve
                };
                let policy = req.branch_policy.unwrap_or(default_policy);
                let report = match req.sketch.solve_with_policy(policy) {
                    Ok(r) => r,
                    Err(r) => *r,
                };
                let resp = SketchSolveResponse {
                    sketch: req.sketch,
                    report,
                };
                let json = serde_json::to_vec(&resp).unwrap_or_else(|_| b"{}".to_vec());
                send_response(&mut stream, co, "200 OK", "application/json", "", &json);
            }
            Err(e) => {
                json_error(
                    &mut stream,
                    co,
                    "400 Bad Request",
                    "invalid_sketch_op",
                    &e.to_string(),
                );
            }
        },
        ("POST", "/api/section") => match serde_json::from_slice::<SectionConfig>(&body) {
            Ok(mut sec) => {
                if !matches!(sec.axis, 'X' | 'x' | 'Y' | 'y' | 'Z' | 'z')
                    || !sec.offset_mm.is_finite()
                {
                    json_error(
                        &mut stream,
                        co,
                        "400 Bad Request",
                        "invalid_section",
                        "Ungültige Schnitt-Achse (erlaubt: X, Y, Z) oder nicht-endlicher Versatz",
                    );
                    return;
                }
                sec.axis = sec.axis.to_ascii_uppercase();
                let (rev, base_sec_seq, solid_copy) = {
                    let guard = lock_state(&state);
                    let copy = if sec.enabled {
                        guard
                            .last_build
                            .solid
                            .as_ref()
                            .and_then(|s| s.deep_copy().ok())
                    } else {
                        None
                    };
                    (guard.doc_revision, guard.section_seq, copy)
                };
                let sec_mesh = if sec.enabled {
                    compute_section_mesh(solid_copy.as_ref(), sec)
                } else {
                    None
                };
                let json = {
                    let mut guard = lock_state(&state);
                    if guard.doc_revision == rev && guard.section_seq == base_sec_seq {
                        guard.section_seq += 1;
                        guard.section = sec;
                        guard.section_mesh = sec_mesh;
                    }
                    serialize_state(&guard)
                };
                send_response(&mut stream, co, "200 OK", "application/json", "", &json);
            }
            Err(e) => {
                json_error(
                    &mut stream,
                    co,
                    "400 Bad Request",
                    "invalid_section",
                    &e.to_string(),
                );
            }
        },
        ("POST", "/api/undo") => {
            let staged_opt = {
                let guard = lock_state(&state);
                guard.undo_stack.last().cloned().map(|target_doc| {
                    (
                        guard.doc_revision,
                        guard.section,
                        guard.section_seq,
                        target_doc,
                    )
                })
            };
            let Some((base_rev, sec, sec_seq, target_doc)) = staged_opt else {
                json_error(
                    &mut stream,
                    co,
                    "400 Bad Request",
                    "nothing_to_undo",
                    "Keine Rückgängig-Schritte vorhanden",
                );
                return;
            };
            let mut stage_cache = RebuildCache::default();
            let rebuilt = target_doc.rebuild_incremental(&mut stage_cache, 0.18);
            let sec_mesh = compute_section_mesh(rebuilt.solid.as_ref(), sec);
            let (json, stale) = {
                let mut guard = lock_state(&state);
                let is_stale = guard.doc_revision != base_rev;
                if !is_stale {
                    let _ = guard.undo_stack.pop();
                    let cur = std::mem::replace(&mut guard.doc, target_doc);
                    guard.redo_stack.push(cur);
                    if guard.redo_stack.len() > MAX_SERVER_UNDO {
                        guard.redo_stack.remove(0);
                    }
                    guard.request_seq += 1;
                    guard.doc_revision = guard.request_seq;
                    if guard.section_seq == sec_seq {
                        guard.section_mesh = sec_mesh;
                    } else {
                        guard.section_mesh =
                            compute_section_mesh(rebuilt.solid.as_ref(), guard.section);
                    }
                    guard.last_build = rebuilt;
                    guard.cache = stage_cache;
                    guard.last_drawing = None;
                    guard.last_cam = None;
                }
                (serialize_state(&guard), is_stale)
            };
            let extra = if stale {
                format!("{cookie_extra}X-Hainbuch-Stale: 1\r\n")
            } else {
                cookie_extra.to_string()
            };
            send_response(&mut stream, co, "200 OK", "application/json", &extra, &json);
        }
        ("POST", "/api/redo") => {
            let staged_opt = {
                let guard = lock_state(&state);
                guard.redo_stack.last().cloned().map(|target_doc| {
                    (
                        guard.doc_revision,
                        guard.section,
                        guard.section_seq,
                        target_doc,
                    )
                })
            };
            let Some((base_rev, sec, sec_seq, target_doc)) = staged_opt else {
                json_error(
                    &mut stream,
                    co,
                    "400 Bad Request",
                    "nothing_to_redo",
                    "Keine Wiederholen-Schritte vorhanden",
                );
                return;
            };
            let mut stage_cache = RebuildCache::default();
            let rebuilt = target_doc.rebuild_incremental(&mut stage_cache, 0.18);
            let sec_mesh = compute_section_mesh(rebuilt.solid.as_ref(), sec);
            let (json, stale) = {
                let mut guard = lock_state(&state);
                let is_stale = guard.doc_revision != base_rev;
                if !is_stale {
                    let _ = guard.redo_stack.pop();
                    let cur = std::mem::replace(&mut guard.doc, target_doc);
                    guard.undo_stack.push(cur);
                    if guard.undo_stack.len() > MAX_SERVER_UNDO {
                        guard.undo_stack.remove(0);
                    }
                    guard.request_seq += 1;
                    guard.doc_revision = guard.request_seq;
                    if guard.section_seq == sec_seq {
                        guard.section_mesh = sec_mesh;
                    } else {
                        guard.section_mesh =
                            compute_section_mesh(rebuilt.solid.as_ref(), guard.section);
                    }
                    guard.last_build = rebuilt;
                    guard.cache = stage_cache;
                    guard.last_drawing = None;
                    guard.last_cam = None;
                }
                (serialize_state(&guard), is_stale)
            };
            let extra = if stale {
                format!("{cookie_extra}X-Hainbuch-Stale: 1\r\n")
            } else {
                cookie_extra.to_string()
            };
            send_response(&mut stream, co, "200 OK", "application/json", &extra, &json);
        }
        ("POST", "/api/command") => {
            #[derive(Deserialize)]
            struct ApiCommandRequest {
                command: hainbuch_core::command_engine::DomainCommand,
                #[serde(default)]
                dry_run: bool,
                #[serde(default = "default_true_bool")]
                auto_rollback_on_error: bool,
            }
            fn default_true_bool() -> bool {
                true
            }
            match serde_json::from_slice::<ApiCommandRequest>(&body) {
                Ok(req) => {
                    let opts = hainbuch_core::command_engine::CommandExecutionOptions {
                        dry_run: req.dry_run,
                        auto_rollback_on_error: req.auto_rollback_on_error,
                        deflection_mm: 0.18,
                    };
                    if req.dry_run {
                        let mut doc_copy = lock_state(&state).doc.clone();
                        let mut scratch_cache = RebuildCache::default();
                        match hainbuch_core::command_engine::execute_domain_command_with_cache(
                            &mut doc_copy,
                            &mut scratch_cache,
                            &req.command,
                            &opts,
                        ) {
                            Ok((receipt, _)) => {
                                let payload = serde_json::json!({
                                    "ok": true,
                                    "stale": false,
                                    "receipt": receipt,
                                });
                                let json =
                                    serde_json::to_vec(&payload).unwrap_or_else(|_| b"{}".to_vec());
                                send_response(
                                    &mut stream,
                                    co,
                                    "200 OK",
                                    "application/json",
                                    cookie_extra,
                                    &json,
                                );
                            }
                            Err(cmd_err) => {
                                json_error(
                                    &mut stream,
                                    co,
                                    "400 Bad Request",
                                    "command_error",
                                    &cmd_err.to_string(),
                                );
                            }
                        }
                    } else {
                        // Stage strictly off-lock with ZERO mutation to ServerState (including
                        // `request_seq`, `doc_revision`, `undo_stack`, `redo_stack`, `cache`, and
                        // `section_mesh`) until execution succeeds!
                        let (base_rev, sec, sec_seq, mut doc_copy) = {
                            let guard = lock_state(&state);
                            (
                                guard.doc_revision,
                                guard.section,
                                guard.section_seq,
                                guard.doc.clone(),
                            )
                        };
                        let mut stage_cache = RebuildCache::default();
                        match hainbuch_core::command_engine::execute_domain_command_with_cache(
                            &mut doc_copy,
                            &mut stage_cache,
                            &req.command,
                            &opts,
                        ) {
                            Ok((mut receipt, rebuilt)) => {
                                let sec_mesh = compute_section_mesh(rebuilt.solid.as_ref(), sec);
                                let (stale, state_val): (bool, serde_json::Value) = {
                                    let mut guard = lock_state(&state);
                                    let is_stale = guard.doc_revision != base_rev;
                                    if !is_stale {
                                        if receipt.committed
                                            && receipt.before_doc_hash != receipt.after_doc_hash
                                        {
                                            let prev_doc =
                                                std::mem::replace(&mut guard.doc, doc_copy);
                                            guard.push_undo_snapshot(prev_doc);
                                            guard.request_seq += 1;
                                            guard.doc_revision = guard.request_seq;
                                            if guard.section_seq == sec_seq {
                                                guard.section_mesh = sec_mesh;
                                            } else {
                                                guard.section_mesh = compute_section_mesh(
                                                    rebuilt.solid.as_ref(),
                                                    guard.section,
                                                );
                                            }
                                            guard.last_build = rebuilt;
                                            guard.cache = stage_cache;
                                            guard.last_drawing = None;
                                            guard.last_cam = None;
                                        }
                                    } else {
                                        receipt.committed = false;
                                    }
                                    (
                                        is_stale,
                                        serde_json::from_slice(&serialize_state(&guard))
                                            .unwrap_or_default(),
                                    )
                                };
                                let payload = serde_json::json!({
                                    "ok": !stale,
                                    "stale": stale,
                                    "receipt": receipt,
                                    "state": state_val,
                                });
                                let json =
                                    serde_json::to_vec(&payload).unwrap_or_else(|_| b"{}".to_vec());
                                let extra_hdr = if stale {
                                    format!("{cookie_extra}X-Hainbuch-Stale: 1\r\n")
                                } else {
                                    cookie_extra.to_string()
                                };
                                send_response(
                                    &mut stream,
                                    co,
                                    "200 OK",
                                    "application/json",
                                    &extra_hdr,
                                    &json,
                                );
                            }
                            Err(cmd_err) => {
                                json_error(
                                    &mut stream,
                                    co,
                                    "400 Bad Request",
                                    "command_error",
                                    &cmd_err.to_string(),
                                );
                            }
                        }
                    }
                }
                Err(e) => {
                    json_error(
                        &mut stream,
                        co,
                        "400 Bad Request",
                        "invalid_command",
                        &e.to_string(),
                    );
                }
            }
        }
        ("POST", "/api/doc") => match PartDocument::from_json_slice(&body) {
            Ok(mut new_doc) => {
                if let Err(msg) = validate_part_dos_caps(&new_doc) {
                    json_error(&mut stream, co, "400 Bad Request", "limit_exceeded", &msg);
                    return;
                }
                let slot = {
                    let guard = lock_state(&state);
                    if validate_part_external_paths(&new_doc, &guard).is_err() {
                        None
                    } else {
                        Some((guard.doc_revision, guard.section, guard.section_seq))
                    }
                };
                let Some((base_rev, sec, sec_seq)) = slot else {
                    send_forbidden_step_path(&mut stream, co);
                    return;
                };
                if let Err((code, msg)) = validate_part_document_dag_and_refs(&new_doc) {
                    json_error(&mut stream, co, "400 Bad Request", code, &msg);
                    return;
                }
                clamp_rollback_count(&mut new_doc);
                let mut cache = RebuildCache::default();
                let rebuilt = new_doc.rebuild_incremental(&mut cache, 0.18);
                let sec_mesh = compute_section_mesh(rebuilt.solid.as_ref(), sec);
                apply_build(
                    &mut stream,
                    co,
                    &state,
                    base_rev,
                    sec_seq,
                    new_doc,
                    rebuilt,
                    cache,
                    sec_mesh,
                    None,
                    false,
                    true,
                    None,
                );
            }
            Err(err @ CoreError::UnsupportedVersion { .. }) => {
                json_error(
                    &mut stream,
                    co,
                    "400 Bad Request",
                    "unsupported_version",
                    &err.to_string(),
                );
            }
            Err(e) => {
                json_error(
                    &mut stream,
                    co,
                    "400 Bad Request",
                    "invalid_document",
                    &e.to_string(),
                );
            }
        },
        ("POST", "/api/preset/empty") => {
            let (base_rev, mut sec, sec_seq, _) = snapshot_build_context(&state);
            let mut cache = RebuildCache::default();
            sec.enabled = false;
            let doc = PartDocument::empty("Neues_Bauteil");
            let rebuilt = doc.rebuild_incremental(&mut cache, 0.18);
            apply_build(
                &mut stream,
                co,
                &state,
                base_rev,
                sec_seq,
                doc,
                rebuilt,
                cache,
                None,
                Some(sec),
                true,
                false,
                None,
            );
        }
        ("POST", "/api/preset/flange") => {
            let (base_rev, sec, sec_seq, _) = snapshot_build_context(&state);
            let mut cache = RebuildCache::default();
            let doc = PartDocument::sample_hainbuch_flange();
            let rebuilt = doc.rebuild_incremental(&mut cache, 0.18);
            let sec_mesh = compute_section_mesh(rebuilt.solid.as_ref(), sec);
            apply_build(
                &mut stream,
                co,
                &state,
                base_rev,
                sec_seq,
                doc,
                rebuilt,
                cache,
                sec_mesh,
                None,
                true,
                false,
                None,
            );
        }
        ("POST", "/api/preset/collet") => {
            let (base_rev, sec, sec_seq, _) = snapshot_build_context(&state);
            let mut cache = RebuildCache::default();
            let doc = preset_collet();
            let rebuilt = doc.rebuild_incremental(&mut cache, 0.18);
            let sec_mesh = compute_section_mesh(rebuilt.solid.as_ref(), sec);
            apply_build(
                &mut stream,
                co,
                &state,
                base_rev,
                sec_seq,
                doc,
                rebuilt,
                cache,
                sec_mesh,
                None,
                true,
                false,
                None,
            );
        }
        ("POST", "/api/preset/manifold") => {
            let (base_rev, sec, sec_seq, _) = snapshot_build_context(&state);
            let mut cache = RebuildCache::default();
            let doc = preset_manifold();
            let rebuilt = doc.rebuild_incremental(&mut cache, 0.18);
            let sec_mesh = compute_section_mesh(rebuilt.solid.as_ref(), sec);
            apply_build(
                &mut stream,
                co,
                &state,
                base_rev,
                sec_seq,
                doc,
                rebuilt,
                cache,
                sec_mesh,
                None,
                true,
                false,
                None,
            );
        }
        ("POST", "/api/preset/bracket") => {
            let (base_rev, sec, sec_seq, _) = snapshot_build_context(&state);
            let mut cache = RebuildCache::default();
            let doc = sample_hainbuch_bracket();
            let rebuilt = doc.rebuild_incremental(&mut cache, 0.18);
            let sec_mesh = compute_section_mesh(rebuilt.solid.as_ref(), sec);
            apply_build(
                &mut stream,
                co,
                &state,
                base_rev,
                sec_seq,
                doc,
                rebuilt,
                cache,
                sec_mesh,
                None,
                true,
                false,
                None,
            );
        }
        ("GET", "/api/export/step") => handle_export(&mut stream, co, cookie_extra, &state, "step"),
        ("GET", "/api/export/stl") => handle_export(&mut stream, co, cookie_extra, &state, "stl"),
        ("GET", "/api/export/iges") => handle_export(&mut stream, co, cookie_extra, &state, "iges"),
        ("GET", "/api/export/brep") => handle_export(&mut stream, co, cookie_extra, &state, "brep"),
        ("GET", "/api/export/obj") => handle_export(&mut stream, co, cookie_extra, &state, "obj"),
        ("GET", "/api/export/gltf") => handle_export(&mut stream, co, cookie_extra, &state, "gltf"),
        ("POST", "/api/import") => handle_import(
            &mut stream,
            co,
            &state,
            req_content_type.as_deref(),
            req_x_filename.as_deref(),
            &body,
        ),
        // ===== Phase 4: Assembly (Baugruppen .hcasm) =====
        ("GET", "/api/assembly") => {
            let json = ensure_assembly_built(&state);
            send_response(
                &mut stream,
                co,
                "200 OK",
                "application/json",
                cookie_extra,
                &json,
            );
        }
        ("POST", "/api/assembly") => match serde_json::from_slice::<AssemblyDocument>(&body) {
            Ok(asm) => {
                if let Err(msg) = validate_assembly_dos_caps(&asm) {
                    json_error(&mut stream, co, "400 Bad Request", "limit_exceeded", &msg);
                    return;
                }
                let base_asm_opt = {
                    let guard = lock_state(&state);
                    if validate_assembly_external_paths(&asm, &guard).is_err() {
                        None
                    } else {
                        Some(guard.asm_revision)
                    }
                };
                let Some(base_asm_rev) = base_asm_opt else {
                    send_forbidden_step_path(&mut stream, co);
                    return;
                };
                if let Err(err) = asm.validate() {
                    json_error(
                        &mut stream,
                        co,
                        "400 Bad Request",
                        "invalid_assembly",
                        &err.to_string(),
                    );
                    return;
                }
                let built = asm.solve_and_build(0.24);
                let json = {
                    let mut guard = lock_state(&state);
                    if guard.asm_revision == base_asm_rev {
                        guard.asm_seq += 1;
                        guard.asm_revision = guard.asm_seq;
                        guard.assembly = asm;
                        let out_json = serialize_assembly(&guard.assembly, &built);
                        guard.last_assembly = Some(built);
                        out_json
                    } else if let Some(ref out) = guard.last_assembly {
                        serialize_assembly(&guard.assembly, out)
                    } else {
                        serialize_assembly(&guard.assembly, &built)
                    }
                };
                send_response(&mut stream, co, "200 OK", "application/json", "", &json);
            }
            Err(e) => {
                json_error(
                    &mut stream,
                    co,
                    "400 Bad Request",
                    "invalid_assembly",
                    &e.to_string(),
                );
            }
        },
        ("POST", "/api/assembly/preset/chuck") => {
            let base_asm_rev = lock_state(&state).asm_revision;
            let asm = AssemblyDocument::sample_hainbuch_chuck_assembly();
            let built = asm.solve_and_build(0.24);
            let json = {
                let mut guard = lock_state(&state);
                if guard.asm_revision == base_asm_rev {
                    guard.asm_seq += 1;
                    guard.asm_revision = guard.asm_seq;
                    guard.assembly = asm;
                    let out_json = serialize_assembly(&guard.assembly, &built);
                    guard.last_assembly = Some(built);
                    out_json
                } else if let Some(ref out) = guard.last_assembly {
                    serialize_assembly(&guard.assembly, out)
                } else {
                    serialize_assembly(&guard.assembly, &built)
                }
            };
            send_response(&mut stream, co, "200 OK", "application/json", "", &json);
        }
        ("POST", "/api/assembly/add-current-part") => {
            let candidate = {
                let guard = lock_state(&state);
                let mut a = guard.assembly.clone();
                let part = guard.doc.clone();
                let offset_x = (a.components.len() as f64) * 35.0;
                let nm = part.name.clone();
                let pn = format!("HB-PART-{}", a.components.len() + 1);
                let col = part.material.base_color();
                a.add_part_component(
                    nm,
                    pn,
                    part,
                    [offset_x, 0.0, 0.0],
                    [0.0, 0.0, 0.0],
                    false,
                    col,
                );
                if let Err(msg) = validate_assembly_dos_caps(&a) {
                    Err(msg)
                } else {
                    Ok((guard.asm_revision, a))
                }
            };
            let (base_asm_rev, mut asm) = match candidate {
                Ok(v) => v,
                Err(msg) => {
                    json_error(&mut stream, co, "400 Bad Request", "limit_exceeded", &msg);
                    return;
                }
            };
            asm.exploded_factor = asm.exploded_factor.clamp(0.0, 2.5);
            let built = asm.solve_and_build(0.24);
            let json = {
                let mut guard = lock_state(&state);
                if guard.asm_revision == base_asm_rev {
                    guard.asm_seq += 1;
                    guard.asm_revision = guard.asm_seq;
                    guard.assembly = asm;
                    let out_json = serialize_assembly(&guard.assembly, &built);
                    guard.last_assembly = Some(built);
                    out_json
                } else if let Some(ref out) = guard.last_assembly {
                    serialize_assembly(&guard.assembly, out)
                } else {
                    serialize_assembly(&guard.assembly, &built)
                }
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
                json_error(
                    &mut stream,
                    co,
                    "400 Bad Request",
                    "empty_assembly",
                    "Keine Baugruppen-Geometrie vorhanden",
                );
                return;
            }
            let safe = sanitize_ascii_filename(&name, "hainbuch_assembly");
            let tmp_dir = match PrivateTempDir::new("asm_export") {
                Ok(d) => d,
                Err(e) => {
                    json_error(
                        &mut stream,
                        co,
                        "500 Internal Server Error",
                        "temp_dir_failed",
                        &format!("Privates Temp-Verzeichnis konnte nicht erstellt werden: {e}"),
                    );
                    return;
                }
            };
            let tmp = tmp_dir.path().join(format!("{safe}.step"));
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
            } else if let Some(ref fb) = fallback_solid {
                fb.export_step(&tmp)
            } else {
                json_error(
                    &mut stream,
                    co,
                    "400 Bad Request",
                    "empty_assembly",
                    "Keine Baugruppen-Geometrie vorhanden",
                );
                return;
            };
            match export_res {
                Ok(()) => match std::fs::read(&tmp) {
                    Ok(bytes) => {
                        let disp = format!(
                            "Content-Disposition: attachment; filename=\"{safe}.step\"\r\n{cookie_extra}"
                        );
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
                },
                Err(e) => {
                    json_error(
                        &mut stream,
                        co,
                        "500 Internal Server Error",
                        "export_failed",
                        &e.to_string(),
                    );
                }
            }
        }
        ("GET", "/api/assembly/export/bom.csv") => {
            let _ = ensure_assembly_built(&state);
            let (name, csv) = {
                let guard = lock_state(&state);
                let bom = guard
                    .last_assembly
                    .as_ref()
                    .map(|a| a.bom.as_slice())
                    .unwrap_or(&[]);
                (guard.assembly.name.clone(), bom_to_csv(bom))
            };
            let safe = sanitize_ascii_filename(&name, "hainbuch_assembly");
            let disp = format!(
                "Content-Disposition: attachment; filename=\"{safe}_BOM.csv\"\r\n{cookie_extra}"
            );
            send_response(
                &mut stream,
                co,
                "200 OK",
                "text/csv; charset=utf-8",
                &disp,
                csv.as_bytes(),
            );
        }
        ("GET", "/api/assembly/export/hcasm") => {
            let (name, bytes) = {
                let guard = lock_state(&state);
                (
                    guard.assembly.name.clone(),
                    serde_json::to_vec_pretty(&guard.assembly).unwrap_or_default(),
                )
            };
            let safe = sanitize_ascii_filename(&name, "hainbuch_assembly");
            let disp = format!(
                "Content-Disposition: attachment; filename=\"{safe}.hcasm\"\r\n{cookie_extra}"
            );
            send_response(&mut stream, co, "200 OK", "application/json", &disp, &bytes);
        }
        // ===== Phase 5a: 2D Technical Drawings (.hcdrw / SVG / PDF / DXF) =====
        ("POST", "/api/drawing/generate") => {
            let cfg_opt = if body.is_empty() {
                None
            } else {
                match serde_json::from_slice::<DrawingDocument>(&body) {
                    Ok(c) => {
                        if let Err(msg) = validate_drawing_dos_caps(&c) {
                            json_error(&mut stream, co, "400 Bad Request", "limit_exceeded", &msg);
                            return;
                        }
                        Some(c)
                    }
                    Err(e) => {
                        json_error(
                            &mut stream,
                            co,
                            "400 Bad Request",
                            "invalid_drawing",
                            &e.to_string(),
                        );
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
                    Err(msg) => {
                        json_error(&mut stream, co, "400 Bad Request", "drawing_failed", &msg);
                        return;
                    }
                },
            };
            let disp = format!(
                "Content-Disposition: attachment; filename=\"hainbuch_zeichnung.svg\"\r\n{cookie_extra}"
            );
            send_response(
                &mut stream,
                co,
                "200 OK",
                "image/svg+xml; charset=utf-8",
                &disp,
                drw.svg.as_bytes(),
            );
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
                    Err(msg) => {
                        json_error(&mut stream, co, "400 Bad Request", "drawing_failed", &msg);
                        return;
                    }
                },
            };
            let pdf = export_drawing_pdf(&drw);
            let disp = format!(
                "Content-Disposition: attachment; filename=\"hainbuch_zeichnung.pdf\"\r\n{cookie_extra}"
            );
            send_response(&mut stream, co, "200 OK", "application/pdf", &disp, &pdf);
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
                    Err(msg) => {
                        json_error(&mut stream, co, "400 Bad Request", "drawing_failed", &msg);
                        return;
                    }
                },
            };
            let dxf = export_drawing_dxf(&drw);
            let disp = format!(
                "Content-Disposition: attachment; filename=\"hainbuch_zeichnung.dxf\"\r\n{cookie_extra}"
            );
            send_response(
                &mut stream,
                co,
                "200 OK",
                "application/dxf",
                &disp,
                dxf.as_bytes(),
            );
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
                    Err(msg) => {
                        json_error(&mut stream, co, "400 Bad Request", "drawing_failed", &msg);
                        return;
                    }
                },
            };
            let bytes = serde_json::to_vec_pretty(&drw.config).unwrap_or_default();
            let disp = format!(
                "Content-Disposition: attachment; filename=\"hainbuch_zeichnung.hcdrw\"\r\n{cookie_extra}"
            );
            send_response(&mut stream, co, "200 OK", "application/json", &disp, &bytes);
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
                        json_error(
                            &mut stream,
                            co,
                            "400 Bad Request",
                            "invalid_fem_config",
                            &e.to_string(),
                        );
                        return;
                    }
                }
            };
            if let Err(msg) = sanitize_fem_config(&mut cfg) {
                json_error(
                    &mut stream,
                    co,
                    "400 Bad Request",
                    "invalid_fem_config",
                    msg,
                );
                return;
            }
            enum WebFemInput {
                Bound(FemSolveSnapshot),
                Exploratory {
                    solid: BrepSolid,
                    mesh: RenderMesh,
                    mp: hainbuch_kernel::MassProperties,
                    tnp_reg: hainbuch_core::tnp::TnpRegistry,
                },
            }
            let input_opt = {
                let guard = lock_state(&state);
                if cfg.material == guard.doc.material {
                    if let Ok(snap) = FemSolveSnapshot::capture(&guard.doc, &guard.last_build) {
                        Some(WebFemInput::Bound(snap))
                    } else {
                        guard
                            .last_build
                            .solid
                            .as_ref()
                            .and_then(|s| s.deep_copy().ok())
                            .map(|solid| WebFemInput::Exploratory {
                                solid,
                                mesh: guard.last_build.mesh.clone(),
                                mp: guard.last_build.mass_props,
                                tnp_reg: guard.last_build.tnp_registry.clone(),
                            })
                    }
                } else {
                    guard
                        .last_build
                        .solid
                        .as_ref()
                        .and_then(|s| s.deep_copy().ok())
                        .map(|solid| WebFemInput::Exploratory {
                            solid,
                            mesh: guard.last_build.mesh.clone(),
                            mp: guard.last_build.mass_props,
                            tnp_reg: guard.last_build.tnp_registry.clone(),
                        })
                }
            };
            let Some(fem_input) = input_opt else {
                json_error(
                    &mut stream,
                    co,
                    "400 Bad Request",
                    "empty_solid",
                    "Kein 3D-Bauteil für FEM-Analyse vorhanden",
                );
                return;
            };
            let job_ctx = hainbuch_core::job::JobContext::new();
            let res = match fem_input {
                WebFemInput::Bound(snap) => {
                    match run_fem_analysis_on_snapshot(&snap, &cfg, &job_ctx) {
                        Ok(r) => r,
                        Err(msg) => {
                            json_error(
                                &mut stream,
                                co,
                                "400 Bad Request",
                                "fem_binding_error",
                                &msg,
                            );
                            return;
                        }
                    }
                }
                WebFemInput::Exploratory {
                    solid,
                    mesh,
                    mp,
                    tnp_reg,
                } => run_fem_analysis_with_tnp(&solid, &mesh, &mp, &cfg, Some(&tnp_reg), &job_ctx),
            };
            let json = serde_json::to_vec(&res).unwrap_or_else(|_| b"{}".to_vec());
            send_response(&mut stream, co, "200 OK", "application/json", "", &json);
        }
        // ===== Phase 5c: CAM & CNC G-Code =====
        ("POST", "/api/cam/generate") => {
            let Some(_cam_guard) = CamGuard::try_enter() else {
                json_error(
                    &mut stream,
                    co,
                    "429 Too Many Requests",
                    "cam_busy",
                    "Zu viele gleichzeitige CAM-Berechnungen aktiv",
                );
                return;
            };
            let mut cfg: CamConfig = if body.is_empty() {
                CamConfig::default()
            } else {
                match serde_json::from_slice(&body) {
                    Ok(c) => c,
                    Err(e) => {
                        json_error(
                            &mut stream,
                            co,
                            "400 Bad Request",
                            "invalid_cam_config",
                            &e.to_string(),
                        );
                        return;
                    }
                }
            };
            if let Err(msg) = sanitize_cam_config(&mut cfg) {
                json_error(
                    &mut stream,
                    co,
                    "400 Bad Request",
                    "invalid_cam_config",
                    msg,
                );
                return;
            }
            let (rev, cam_seq, doc, mesh, mp) = {
                let mut guard = lock_state(&state);
                guard.cam_seq += 1;
                (
                    guard.doc_revision,
                    guard.cam_seq,
                    guard.doc.clone(),
                    guard.last_build.mesh.clone(),
                    guard.last_build.mass_props,
                )
            };
            let res = generate_cam_program(&doc, &mesh, &mp, &cfg);
            let json = serde_json::to_vec(&res).unwrap_or_else(|_| b"{}".to_vec());
            {
                let mut guard = lock_state(&state);
                if guard.doc_revision == rev && guard.cam_seq == cam_seq {
                    guard.last_cam = Some(res);
                }
            }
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
                    let (rev, cam_seq, doc, mesh, mp) = {
                        let mut guard = lock_state(&state);
                        guard.cam_seq += 1;
                        (
                            guard.doc_revision,
                            guard.cam_seq,
                            guard.doc.clone(),
                            guard.last_build.mesh.clone(),
                            guard.last_build.mass_props,
                        )
                    };
                    let res = generate_cam_program(&doc, &mesh, &mp, &CamConfig::default());
                    let mut guard = lock_state(&state);
                    if guard.doc_revision == rev && guard.cam_seq == cam_seq {
                        guard.last_cam = Some(res.clone());
                    }
                    res
                }
            };
            let disp = format!(
                "Content-Disposition: attachment; filename=\"hainbuch_cnc.nc\"\r\n{cookie_extra}"
            );
            send_response(
                &mut stream,
                co,
                "200 OK",
                "text/plain; charset=utf-8",
                &disp,
                cam.gcode.as_bytes(),
            );
        }
        ("OPTIONS", _) => {
            send_response(
                &mut stream,
                co,
                "204 No Content",
                "text/plain",
                "Access-Control-Allow-Methods: GET, POST, OPTIONS\r\nAccess-Control-Allow-Headers: Content-Type, X-Filename, Authorization\r\n",
                b"",
            );
        }
        _ => {
            json_error(
                &mut stream,
                co,
                "404 Not Found",
                "not_found",
                "Endpunkt nicht gefunden",
            );
        }
    }
}

fn build_initial_state() -> ServerState {
    let doc = std::env::var("HAINBUCH_INITIAL_DOC")
        .ok()
        .filter(|s| !s.trim().is_empty())
        .and_then(|p| match PartDocument::load_from_file(Path::new(&p)) {
            Ok(d) => Some(d),
            Err(e) => {
                eprintln!("Warnung: Konnte HAINBUCH_INITIAL_DOC '{p}' nicht laden: {e}");
                None
            }
        })
        .unwrap_or_else(PartDocument::sample_hainbuch_flange);
    let mut cache = RebuildCache::default();
    let last_build = doc.rebuild_incremental(&mut cache, 0.18);
    ServerState {
        doc,
        undo_stack: Vec::new(),
        redo_stack: Vec::new(),
        last_build,
        cache,
        section: SectionConfig::default(),
        section_mesh: None,
        request_seq: 0,
        doc_revision: 0,
        section_seq: 0,
        drawing_seq: 0,
        cam_seq: 0,
        asm_seq: 0,
        asm_revision: 0,
        assembly: AssemblyDocument::sample_hainbuch_chuck_assembly(),
        last_assembly: None,
        last_drawing: None,
        last_cam: None,
        import_temp_dirs: Vec::new(),
    }
}

fn main() {
    let port: u16 = std::env::var("HAINBUCH_PORT")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(8095);
    let addr = format!("127.0.0.1:{port}");
    let remote_token = std::env::var("HAINBUCH_REMOTE_TOKEN")
        .ok()
        .map(|s| s.trim().to_string())
        .filter(|s| !s.is_empty())
        .map(|tok| {
            assert!(
                tok.len() >= 16 && tok.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'-' || b == b'_'),
                "HAINBUCH_REMOTE_TOKEN muss mindestens 16 ASCII-Zeichen (A-Z, a-z, 0-9, -, _) lang sein"
            );
            Arc::new(tok)
        });

    let initial = build_initial_state();
    println!(
        "Hainbuch CAD v{VERSION} Web Server ready on http://{addr} (remote_token={}, initial rebuild {:.1} ms, {} faces, {:.3} kg)",
        remote_token.is_some(),
        initial.last_build.elapsed_ms,
        initial.last_build.mass_props.num_faces,
        initial.last_build.mass_grams / 1000.0
    );

    let state = Arc::new(Mutex::new(initial));
    let listener = match TcpListener::bind(&addr) {
        Ok(l) => l,
        Err(e) => {
            eprintln!("Fehler beim Binden des Webservers an {addr}: {e}");
            std::process::exit(1);
        }
    };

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
        let tok = remote_token.clone();
        thread::spawn(move || handle_client(conn, st, port, guard, tok));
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
            handle_client(conn, st, port, guard, None);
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
        assert!(!is_allowed_local_origin(
            "http://localhost.evil.com:8095",
            8095
        ));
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
        assert!(
            html.contains("Hainbuch CAD"),
            "missing Hainbuch CAD branding"
        );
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
        assert!(
            js.contains("WebGLRenderer"),
            "expected WebGLRenderer export"
        );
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
        assert!(
            js.contains("class OrbitControls"),
            "expected OrbitControls class"
        );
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
        assert!(
            js.contains("class RoomEnvironment"),
            "expected RoomEnvironment class"
        );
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
            v["engine"]
                .as_str()
                .is_some_and(|e| e.contains("Hainbuch CAD")),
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
            v["mesh"]["positions"]
                .as_array()
                .is_some_and(|a| !a.is_empty()),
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

    fn send_raw_http_with_timeout(
        state: &Arc<Mutex<ServerState>>,
        raw_request: &[u8],
        timeout: Duration,
    ) -> TestHttpResponse {
        let listener = TcpListener::bind("127.0.0.1:0").expect("bind ephemeral test port");
        let port = listener.local_addr().expect("local_addr").port();
        let st = Arc::clone(state);

        let handle = thread::spawn(move || {
            let (conn, _) = listener.accept().expect("accept test connection");
            let guard = ConnGuard::try_enter().expect("test connection guard");
            handle_client_with_timeout(conn, st, port, guard, timeout);
        });

        let mut client = TcpStream::connect(("127.0.0.1", port)).expect("connect test server");
        if !raw_request.is_empty() {
            client.write_all(raw_request).expect("write raw request");
            client.flush().expect("flush raw request");
        }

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

    fn encode_base64_for_test(input: &[u8]) -> String {
        const TABLE: &[u8; 64] =
            b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
        let mut out = String::with_capacity(input.len().div_ceil(3) * 4);
        for chunk in input.chunks(3) {
            let b0 = chunk[0] as u32;
            let b1 = if chunk.len() > 1 { chunk[1] as u32 } else { 0 };
            let b2 = if chunk.len() > 2 { chunk[2] as u32 } else { 0 };
            let triple = (b0 << 16) | (b1 << 8) | b2;
            out.push(TABLE[((triple >> 18) & 0x3f) as usize] as char);
            out.push(TABLE[((triple >> 12) & 0x3f) as usize] as char);
            if chunk.len() > 1 {
                out.push(TABLE[((triple >> 6) & 0x3f) as usize] as char);
            } else {
                out.push('=');
            }
            if chunk.len() > 2 {
                out.push(TABLE[(triple & 0x3f) as usize] as char);
            } else {
                out.push('=');
            }
        }
        out
    }

    #[test]
    fn host_validation_allows_only_loopback_hosts() {
        assert!(is_allowed_local_host("localhost"));
        assert!(is_allowed_local_host("LOCALHOST:8095"));
        assert!(is_allowed_local_host("127.0.0.1"));
        assert!(is_allowed_local_host("127.0.0.1:8095"));
        assert!(is_allowed_local_host("[::1]"));
        assert!(is_allowed_local_host("[::1]:8095"));

        assert!(!is_allowed_local_host(""));
        assert!(!is_allowed_local_host("evil.example"));
        assert!(!is_allowed_local_host("evil.example:8095"));
        assert!(!is_allowed_local_host("localhost.evil.example:8095"));
        assert!(!is_allowed_local_host("127.0.0.1.evil.example:8095"));
        assert!(!is_allowed_local_host("127.0.0.2:8095"));
        assert!(!is_allowed_local_host("localhost:notaport"));
        assert!(!is_allowed_local_host("[::1]:99999"));
        assert!(!is_allowed_local_host("[::2]:8095"));
    }

    #[test]
    fn http_rejects_dns_rebinding_host_with_403() {
        let st = shared_test_state();
        let resp = send_raw_http_with_timeout(
            &st,
            b"GET /api/health HTTP/1.1\r\nHost: attacker.example:8095\r\n\r\n",
            REQUEST_READ_TIMEOUT,
        );
        assert_eq!(resp.status_line, "HTTP/1.1 403 Forbidden");
        let v: serde_json::Value = serde_json::from_slice(&resp.body).expect("valid error json");
        assert_eq!(v["code"], "forbidden_host");

        // Missing Host header must also be rejected
        let missing = send_raw_http_with_timeout(
            &st,
            b"GET /api/health HTTP/1.1\r\n\r\n",
            REQUEST_READ_TIMEOUT,
        );
        assert_eq!(missing.status_line, "HTTP/1.1 403 Forbidden");
        let vm: serde_json::Value =
            serde_json::from_slice(&missing.body).expect("valid error json");
        assert_eq!(vm["code"], "forbidden_host");
    }

    #[test]
    fn http_enforces_slowloris_deadline_with_408() {
        let st = shared_test_state();
        // Send incomplete body (promises 1024 bytes, sends only 4) and wait for deadline
        let resp = send_raw_http_with_timeout(
            &st,
            b"POST /api/section HTTP/1.1\r\nHost: 127.0.0.1:8095\r\nContent-Length: 1024\r\n\r\n{\"a\"",
            Duration::from_millis(120),
        );
        assert_eq!(resp.status_line, "HTTP/1.1 408 Request Timeout");
        let v: serde_json::Value = serde_json::from_slice(&resp.body).expect("valid timeout json");
        assert_eq!(v["code"], "request_timeout");
    }

    #[test]
    fn http_get_api_export_obj_returns_valid_wavefront_obj() {
        let resp = http_get("/api/export/obj");
        assert_eq!(resp.status_line, "HTTP/1.1 200 OK");
        assert_eq!(
            resp.headers.get("content-type").map(String::as_str),
            Some("text/plain; charset=utf-8")
        );
        assert!(
            resp.headers
                .get("content-disposition")
                .is_some_and(|d| d.contains(".obj")),
            "expected .obj Content-Disposition, got {:?}",
            resp.headers.get("content-disposition")
        );
        let text = String::from_utf8(resp.body).expect("valid utf-8 obj");
        assert!(
            text.contains("# Hainbuch CAD OBJ Export"),
            "missing OBJ header"
        );
        assert!(text.contains("\nv "), "missing OBJ vertices");
        assert!(text.contains("\nf "), "missing OBJ faces");
    }

    #[test]
    fn http_get_api_export_gltf_returns_valid_gltf2_json() {
        let resp = http_get("/api/export/gltf");
        assert_eq!(resp.status_line, "HTTP/1.1 200 OK");
        assert_eq!(
            resp.headers.get("content-type").map(String::as_str),
            Some("model/gltf+json")
        );
        assert!(
            resp.headers
                .get("content-disposition")
                .is_some_and(|d| d.contains(".gltf")),
            "expected .gltf Content-Disposition, got {:?}",
            resp.headers.get("content-disposition")
        );
        let v: serde_json::Value = serde_json::from_slice(&resp.body).expect("valid glTF JSON");
        assert_eq!(v["asset"]["version"], "2.0");
        assert!(
            v["meshes"].as_array().is_some_and(|m| !m.is_empty()),
            "glTF must contain at least one mesh"
        );
    }

    #[test]
    fn http_post_api_import_accepts_base64_json_and_raw_x_filename() {
        // Use a dedicated isolated state so we don't mutate shared_test_state()
        let isolated = Arc::new(Mutex::new(build_initial_state()));

        // Export valid BREP and STEP payloads from the server itself
        let brep_resp = send_http(&isolated, "GET", "/api/export/brep", |_| String::new(), b"");
        assert_eq!(brep_resp.status_line, "HTTP/1.1 200 OK");
        assert!(!brep_resp.body.is_empty());

        let step_resp = send_http(&isolated, "GET", "/api/export/step", |_| String::new(), b"");
        assert_eq!(step_resp.status_line, "HTTP/1.1 200 OK");
        assert!(!step_resp.body.is_empty());

        // 1. JSON { filename, content_base64 } with .brep payload (also verifies path traversal stripped)
        let json_payload = serde_json::json!({
            "filename": "../../Spannflansch_Test.brep",
            "content_base64": encode_base64_for_test(&brep_resp.body),
        });
        let json_bytes = serde_json::to_vec(&json_payload).unwrap();
        let imp1 = send_http(
            &isolated,
            "POST",
            "/api/import",
            |_| "Content-Type: application/json\r\n".to_string(),
            &json_bytes,
        );
        assert_eq!(imp1.status_line, "HTTP/1.1 200 OK");
        let st1: serde_json::Value = serde_json::from_slice(&imp1.body).expect("valid state json");
        assert_eq!(st1["doc"]["name"], "Spannflansch_Test");
        assert!(
            st1["mass_props"]["volume_mm3"].as_f64().unwrap_or(0.0) > 10_000.0,
            "imported BREP must have positive solid volume"
        );
        assert!(
            st1["mesh"]["positions"]
                .as_array()
                .is_some_and(|a| !a.is_empty()),
            "imported BREP must produce render mesh"
        );

        // 2. Raw binary body with X-Filename header for .step payload
        let imp2 = send_http(
            &isolated,
            "POST",
            "/api/import",
            |_| {
                "Content-Type: application/octet-stream\r\nX-Filename: raw_upload.step\r\n"
                    .to_string()
            },
            &step_resp.body,
        );
        assert_eq!(imp2.status_line, "HTTP/1.1 200 OK");
        let st2: serde_json::Value = serde_json::from_slice(&imp2.body).expect("valid state json");
        assert_eq!(st2["doc"]["name"], "raw_upload");
        assert!(
            st2["mass_props"]["volume_mm3"].as_f64().unwrap_or(0.0) > 10_000.0,
            "imported STEP must have positive solid volume"
        );

        // Verify previous import temp dir was cleaned up when replaced by imp2
        let active_dirs = {
            let guard = lock_state(&isolated);
            assert_eq!(guard.import_temp_dirs.len(), 1);
            guard.import_temp_dirs[0].path().to_path_buf()
        };
        assert!(active_dirs.exists());
        drop(isolated);
        assert!(
            !active_dirs.exists(),
            "RAII PrivateTempDir must clean up on drop"
        );
    }

    #[test]
    fn private_temp_dir_sets_0700_permissions_and_cleans_up_on_drop() {
        let dir_path = {
            let tmp = PrivateTempDir::new("unit").expect("create private temp dir");
            let p = tmp.path().to_path_buf();
            assert!(p.is_dir());
            #[cfg(unix)]
            {
                use std::os::unix::fs::PermissionsExt;
                let mode = std::fs::metadata(&p).unwrap().permissions().mode() & 0o777;
                assert_eq!(mode, 0o700, "expected private 0o700 temp dir permissions");
            }
            p
        };
        assert!(!dir_path.exists(), "PrivateTempDir must remove dir on Drop");
    }

    #[test]
    fn index_html_includes_xss_escaping_and_svg_sanitization() {
        assert!(INDEX_HTML.contains("function escapeHtmlGlobal("));
        assert!(INDEX_HTML.contains("function sanitizeSvgPreview("));
        assert!(INDEX_HTML.contains("function parseMultiDim("));
        assert!(INDEX_HTML.contains("function clampRollbackCount("));
        assert!(INDEX_HTML.contains("function featureKindKey("));
        assert!(INDEX_HTML.contains("(el.localName || el.tagName || '').toLowerCase()"));
        assert!(INDEX_HTML.contains("DeepHeal:'Geometrie heilen'"));
        assert!(INDEX_HTML.contains("camReqSeq"));
        assert!(INDEX_HTML.contains("presetReqSeq"));
        assert!(INDEX_HTML.contains("sectionReqSeq"));
        assert!(INDEX_HTML.contains("femReqSeq"));
        assert!(INDEX_HTML.contains("/api/export/obj"));
        assert!(INDEX_HTML.contains("/api/export/gltf"));
        assert!(INDEX_HTML.contains("/api/import"));
        assert!(INDEX_HTML.contains("hb-clamp-mask"));
        assert!(INDEX_HTML.contains("/favicon.ico"));
        assert!(INDEX_HTML.contains("/icon.png"));
        assert!(!INDEX_HTML.contains(".top-right { display: none; }"));
        assert!(INDEX_HTML.contains("LONG_PRESS_MS = 450"));
        assert!(INDEX_HTML.contains("Spline fertig"));
        assert!(INDEX_HTML.contains("vpActivePointers"));
        assert!(INDEX_HTML.contains("skActivePointers"));
        assert!(INDEX_HTML.contains("pointercancel"));
        assert!(INDEX_HTML.contains("function addCheckboxControl("));
        assert!(INDEX_HTML.contains("if (ny < 0) { base = 'Bottom';"));
        assert!(INDEX_HTML.contains("if (nz < 0) { base = 'Back';"));
        assert!(INDEX_HTML.contains("if (nx < 0) { base = 'Left';"));
    }

    #[test]
    fn http_get_favicon_ico_and_icon_png_serve_hainbuch_clamp_icons() {
        let ico_resp = http_get("/favicon.ico");
        assert_eq!(ico_resp.status_line, "HTTP/1.1 200 OK");
        assert_eq!(
            ico_resp.headers.get("content-type").map(String::as_str),
            Some("image/x-icon")
        );
        assert!(ico_resp.body.len() > 10_000);
        // ICO magic header: 00 00 01 00 and 7 multi-size entries
        assert_eq!(&ico_resp.body[..6], &[0, 0, 1, 0, 7, 0]);

        let png_resp = http_get("/icon.png");
        assert_eq!(png_resp.status_line, "HTTP/1.1 200 OK");
        assert_eq!(
            png_resp.headers.get("content-type").map(String::as_str),
            Some("image/png")
        );
        assert_eq!(
            &png_resp.body[..8],
            &[0x89, b'P', b'N', b'G', 0x0D, 0x0A, 0x1A, 0x0A]
        );
    }

    #[test]
    fn http_post_api_doc_rejects_arbitrary_host_imported_step_path_with_403() {
        let isolated = Arc::new(Mutex::new(build_initial_state()));
        let orig_name = lock_state(&isolated).doc.name.clone();
        let orig_rev = lock_state(&isolated).doc_revision;

        // Also create an actual file on disk outside the server's PrivateTempDir
        let outside_dir = PrivateTempDir::new("outside_attacker").expect("create attacker dir");
        let outside_step = outside_dir.path().join("secret.step");
        std::fs::write(&outside_step, b"ISO-10303-21;\nEND-ISO-10303-21;\n").unwrap();

        for (case_name, path, suppressed) in [
            ("etc_passwd", PathBuf::from("/etc/passwd"), false),
            ("traversal", PathBuf::from("../../etc/passwd"), false),
            ("outside_real_step", outside_step.clone(), false),
            ("suppressed_etc_passwd", PathBuf::from("/etc/passwd"), true),
        ] {
            let mut doc = PartDocument::empty(format!("Evil_{case_name}"));
            let fid = doc.push_feature("InjectedStep", FeatureKind::ImportedStep { path });
            if suppressed {
                doc.features
                    .iter_mut()
                    .find(|f| f.id == fid)
                    .unwrap()
                    .suppressed = true;
            }
            let payload = serde_json::to_vec(&doc).expect("serialize evil doc");
            let resp = send_http(
                &isolated,
                "POST",
                "/api/doc",
                |_| "Content-Type: application/json\r\n".to_string(),
                &payload,
            );
            assert_eq!(
                resp.status_line, "HTTP/1.1 403 Forbidden",
                "case {case_name} must be rejected with 403"
            );
            let v: serde_json::Value =
                serde_json::from_slice(&resp.body).expect("valid error json");
            assert_eq!(v["error"], "forbidden_step_path", "case {case_name}");
            assert_eq!(v["code"], "forbidden_step_path", "case {case_name}");
        }

        // Verify server state was never mutated
        let guard = lock_state(&isolated);
        assert_eq!(guard.doc.name, orig_name);
        assert_eq!(guard.doc_revision, orig_rev);
    }

    #[test]
    fn http_post_api_assembly_rejects_arbitrary_host_step_path_with_403() {
        let isolated = Arc::new(Mutex::new(build_initial_state()));
        let orig_name = lock_state(&isolated).assembly.name.clone();
        let orig_rev = lock_state(&isolated).asm_revision;

        // 1. Direct ComponentSource::StepFile
        let mut asm_direct = AssemblyDocument::empty("EvilDirectAsm");
        asm_direct.add_step_component(
            "Secret",
            "HB-EVIL-1",
            PathBuf::from("/etc/passwd"),
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            true,
            [0.5, 0.5, 0.5],
        );

        // 2. Recursive ComponentSource::SubAssembly containing StepFile
        let mut sub_asm = AssemblyDocument::empty("NestedSubAsm");
        sub_asm.add_step_component(
            "NestedSecret",
            "HB-EVIL-2",
            PathBuf::from("../secret.step"),
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            true,
            [0.5, 0.5, 0.5],
        );
        let mut asm_nested = AssemblyDocument::empty("EvilNestedAsm");
        asm_nested.add_subassembly_component(
            "Sub",
            "HB-SUB-1",
            sub_asm,
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            true,
            [0.5, 0.5, 0.5],
        );

        // 3. EmbeddedPart containing FeatureKind::ImportedStep
        let mut evil_part = PartDocument::empty("EvilEmbeddedPart");
        evil_part.push_feature(
            "Injected",
            FeatureKind::ImportedStep {
                path: PathBuf::from("/etc/hosts"),
            },
        );
        let mut asm_embedded = AssemblyDocument::empty("EvilEmbeddedAsm");
        asm_embedded.add_part_component(
            "Part",
            "HB-EVIL-3",
            evil_part,
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            true,
            [0.5, 0.5, 0.5],
        );

        for (case_name, asm) in [
            ("direct_step_file", asm_direct),
            ("nested_subassembly_step_file", asm_nested),
            ("embedded_part_imported_step", asm_embedded),
        ] {
            let payload = serde_json::to_vec(&asm).expect("serialize evil asm");
            let resp = send_http(
                &isolated,
                "POST",
                "/api/assembly",
                |_| "Content-Type: application/json\r\n".to_string(),
                &payload,
            );
            assert_eq!(
                resp.status_line, "HTTP/1.1 403 Forbidden",
                "assembly case {case_name} must be rejected with 403"
            );
            let v: serde_json::Value =
                serde_json::from_slice(&resp.body).expect("valid error json");
            assert_eq!(v["error"], "forbidden_step_path", "case {case_name}");
            assert_eq!(v["code"], "forbidden_step_path", "case {case_name}");
        }

        // Verify assembly state was never mutated
        let guard = lock_state(&isolated);
        assert_eq!(guard.assembly.name, orig_name);
        assert_eq!(guard.asm_revision, orig_rev);
    }

    #[test]
    fn http_post_api_import_followed_by_post_api_doc_keeping_imported_path_succeeds() {
        let isolated = Arc::new(Mutex::new(build_initial_state()));

        // Export a valid STEP payload from the initial part
        let step_resp = send_http(&isolated, "GET", "/api/export/step", |_| String::new(), b"");
        assert_eq!(step_resp.status_line, "HTTP/1.1 200 OK");
        assert!(!step_resp.body.is_empty());

        // Import it via POST /api/import (creates a server-owned PrivateTempDir)
        let imp = send_http(
            &isolated,
            "POST",
            "/api/import",
            |_| {
                "Content-Type: application/octet-stream\r\nX-Filename: allowed_part.step\r\n"
                    .to_string()
            },
            &step_resp.body,
        );
        assert_eq!(imp.status_line, "HTTP/1.1 200 OK");
        let st1: serde_json::Value = serde_json::from_slice(&imp.body).expect("valid state json");
        let mut imported_doc: PartDocument =
            serde_json::from_value(st1["doc"].clone()).expect("deserialize imported doc");

        // Extract the server-managed ImportedStep path
        let imported_path = imported_doc
            .features
            .iter()
            .find_map(|f| match &f.kind {
                FeatureKind::ImportedStep { path } => Some(path.clone()),
                _ => None,
            })
            .expect("imported doc must contain ImportedStep feature");

        // Mutate document metadata while keeping the server's imported path and POST /api/doc
        imported_doc.name = "Allowed_Edited_Import".to_string();
        let doc_payload = serde_json::to_vec(&imported_doc).expect("serialize updated doc");
        let doc_resp = send_http(
            &isolated,
            "POST",
            "/api/doc",
            |_| "Content-Type: application/json\r\n".to_string(),
            &doc_payload,
        );
        assert_eq!(doc_resp.status_line, "HTTP/1.1 200 OK");
        let st2: serde_json::Value =
            serde_json::from_slice(&doc_resp.body).expect("valid updated state json");
        assert_eq!(st2["doc"]["name"], "Allowed_Edited_Import");
        assert!(
            st2["mass_props"]["volume_mm3"].as_f64().unwrap_or(0.0) > 10_000.0,
            "updated imported doc must preserve valid solid volume"
        );

        // Using the same server-owned temp path in POST /api/assembly must also succeed (200 OK)
        let mut asm = AssemblyDocument::empty("AllowedImportAsm");
        asm.add_step_component(
            "ImportedComp",
            "HB-IMP-1",
            imported_path,
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            true,
            [0.7, 0.7, 0.7],
        );
        let asm_payload = serde_json::to_vec(&asm).expect("serialize assembly");
        let asm_resp = send_http(
            &isolated,
            "POST",
            "/api/assembly",
            |_| "Content-Type: application/json\r\n".to_string(),
            &asm_payload,
        );
        assert_eq!(asm_resp.status_line, "HTTP/1.1 200 OK");
    }

    #[test]
    fn rollback_count_clamping_unit_and_http_post_doc() {
        // 1. Direct helper checks
        let mut doc = PartDocument::sample_hainbuch_flange();
        let total = doc.features.len();
        assert!(total >= 2);

        doc.rollback_count = Some(total + 50);
        clamp_rollback_count(&mut doc);
        assert_eq!(doc.rollback_count, Some(total));

        doc.rollback_count = Some(1);
        clamp_rollback_count(&mut doc);
        assert_eq!(doc.rollback_count, Some(1));

        doc.rollback_count = None;
        clamp_rollback_count(&mut doc);
        assert_eq!(doc.rollback_count, None);

        let mut empty_doc = PartDocument::empty("EmptyClamped");
        empty_doc.rollback_count = Some(5);
        clamp_rollback_count(&mut empty_doc);
        assert_eq!(empty_doc.rollback_count, Some(0));

        // 2. HTTP POST /api/doc clamps out-of-bounds rollback_count (e.g. after deleting features while rolled back)
        let isolated = Arc::new(Mutex::new(build_initial_state()));
        let mut truncated = PartDocument::sample_hainbuch_flange();
        truncated.features.truncate(2);
        truncated.rollback_count = Some(99);
        let payload = serde_json::to_vec(&truncated).expect("serialize doc");

        let resp = send_http(
            &isolated,
            "POST",
            "/api/doc",
            |_| "Content-Type: application/json\r\n".to_string(),
            &payload,
        );
        assert_eq!(resp.status_line, "HTTP/1.1 200 OK");
        let st: serde_json::Value = serde_json::from_slice(&resp.body).expect("valid state json");
        assert_eq!(st["doc"]["features"].as_array().unwrap().len(), 2);
        assert_eq!(
            st["doc"]["rollback_count"], 2,
            "POST /api/doc must clamp rollback_count to <= features.len()"
        );

        let stored_rc = {
            let guard = lock_state(&isolated);
            guard.doc.rollback_count
        };
        assert_eq!(stored_rc, Some(2));
    }

    #[test]
    fn http_post_doc_and_assembly_return_400_on_curve_driven_and_assembly_pattern_dos_caps() {
        use hainbuch_core::assembly::AssemblyPattern;

        let isolated = Arc::new(Mutex::new(build_initial_state()));

        // 1. POST /api/doc with chained CurveDrivenPattern exceeding global instance budget -> 400
        let mut bad_doc = PartDocument::sample_hainbuch_flange();
        let curve = vec![[0.0, 0.0, 0.0], [40.0, 0.0, 0.0], [80.0, 0.0, 0.0]];
        bad_doc.push_feature(
            "CDP_A",
            FeatureKind::CurveDrivenPattern {
                curve_3d: curve.clone(),
                count: 40,
                align_tangent: false,
            },
        );
        bad_doc.push_feature(
            "CDP_B",
            FeatureKind::CurveDrivenPattern {
                curve_3d: curve,
                count: 40, // 40 * 40 = 1600 > 1024
                align_tangent: false,
            },
        );
        let doc_payload = serde_json::to_vec(&bad_doc).expect("serialize bad_doc");
        let doc_resp = send_http(
            &isolated,
            "POST",
            "/api/doc",
            |_| "Content-Type: application/json\r\n".to_string(),
            &doc_payload,
        );
        assert_eq!(
            doc_resp.status_line,
            "HTTP/1.1 400 Bad Request",
            "CurveDrivenPattern DoS cap breach must return 400, body={}",
            String::from_utf8_lossy(&doc_resp.body)
        );

        // 2. POST /api/assembly with asm.patterns exceeding global instance budget -> 400
        let mut bad_asm = AssemblyDocument::sample_hainbuch_chuck_assembly();
        for pid in 1..=10 {
            bad_asm.patterns.push(AssemblyPattern::Linear {
                id: 100 + pid,
                name: format!("BoltGrid{pid}"),
                source_component_id: 1,
                dir_1: [1.0, 0.0, 0.0],
                step_1_mm: 15.0,
                count_1: 12,
                dir_2: [0.0, 0.0, 1.0],
                step_2_mm: 15.0,
                count_2: 10, // 120 per pattern * 10 = 1200 > 1024
            });
        }
        let asm_payload = serde_json::to_vec(&bad_asm).expect("serialize bad_asm");
        let asm_resp = send_http(
            &isolated,
            "POST",
            "/api/assembly",
            |_| "Content-Type: application/json\r\n".to_string(),
            &asm_payload,
        );
        assert_eq!(
            asm_resp.status_line,
            "HTTP/1.1 400 Bad Request",
            "asm.patterns DoS cap breach must return 400, body={}",
            String::from_utf8_lossy(&asm_resp.body)
        );
    }

    #[test]
    fn remote_token_mode_enforces_401_cookie_auth_and_csrf_same_origin() {
        let state = shared_test_state();
        let secret = "hb_secret_token_9f8e7d6c5b4a3210";

        let send_remote = |method: &str,
                           path: &str,
                           host: &str,
                           extra: &str,
                           body: &[u8]|
         -> TestHttpResponse {
            let listener = TcpListener::bind("127.0.0.1:0").expect("bind ephemeral test port");
            let port = listener.local_addr().expect("local_addr").port();
            let st = Arc::clone(&state);
            let tok = Some(Arc::new(secret.to_string()));
            let handle = thread::spawn(move || {
                let (conn, _) = listener.accept().expect("accept");
                let guard = ConnGuard::try_enter().expect("guard");
                handle_client(conn, st, port, guard, tok);
            });
            let mut client = TcpStream::connect(("127.0.0.1", port)).expect("connect");
            let head = if body.is_empty() {
                format!("{method} {path} HTTP/1.1\r\nHost: {host}\r\n{extra}\r\n")
            } else {
                let cl = body.len();
                format!("{method} {path} HTTP/1.1\r\nHost: {host}\r\nContent-Length: {cl}\r\n{extra}\r\n")
            };
            let mut req = Vec::with_capacity(head.len() + body.len());
            req.extend_from_slice(head.as_bytes());
            req.extend_from_slice(body);
            client.write_all(&req).expect("write");
            client.flush().expect("flush");
            let mut raw = Vec::new();
            let mut buf = [0u8; 8192];
            while let Ok(n) = client.read(&mut buf) {
                if n == 0 {
                    break;
                }
                raw.extend_from_slice(&buf[..n]);
            }
            handle.join().expect("join");
            let split = raw.windows(4).position(|w| w == b"\r\n\r\n").unwrap();
            let head_str = String::from_utf8_lossy(&raw[..split]);
            let mut lines = head_str.split("\r\n");
            let status_line = lines.next().unwrap_or_default().to_string();
            let mut headers = HashMap::new();
            for line in lines {
                if let Some((k, v)) = line.split_once(':') {
                    headers.insert(k.trim().to_ascii_lowercase(), v.trim().to_string());
                }
            }
            TestHttpResponse {
                status_line,
                headers,
                body: raw[split + 4..].to_vec(),
            }
        };

        // 1. Unauthenticated request on remote tunnel host -> 401
        let unauth = send_remote("GET", "/api/state", "demo-cad.trycloudflare.com", "", b"");
        assert_eq!(unauth.status_line, "HTTP/1.1 401 Unauthorized");

        // 2. Query token on GET / -> 303 See Other scrubbing ?token=... + HttpOnly session cookie
        //    (and Secure flag when X-Forwarded-Proto: https is present!)
        let login_https = send_remote(
            "GET",
            &format!("/?token={secret}"),
            "demo-cad.trycloudflare.com",
            "X-Forwarded-Proto: https\r\n",
            b"",
        );
        assert_eq!(login_https.status_line, "HTTP/1.1 303 See Other");
        assert_eq!(
            login_https.headers.get("location").map(String::as_str),
            Some("/")
        );
        assert!(login_https.headers.get("set-cookie").is_some_and(|c| {
            c.contains(&format!("hb_auth={secret}"))
                && c.contains("HttpOnly")
                && c.contains("SameSite=Lax")
                && c.contains("; Secure")
        }));

        // 2b. Query token on GET /index.html with extra query params preserves non-token params
        let login_http = send_remote(
            "GET",
            &format!("/index.html?view=iso&token={secret}&tab=fem"),
            "demo-cad.trycloudflare.com",
            "",
            b"",
        );
        assert_eq!(login_http.status_line, "HTTP/1.1 303 See Other");
        assert_eq!(
            login_http.headers.get("location").map(String::as_str),
            Some("/?view=iso&tab=fem")
        );
        assert!(login_http
            .headers
            .get("set-cookie")
            .is_some_and(|c| !c.contains("Secure")));

        // 2c. Direct 1-click download GET /api/export/step?token=... still serves 200 OK + Set-Cookie directly!
        let direct_dl = send_remote(
            "GET",
            &format!("/api/export/step?token={secret}"),
            "demo-cad.trycloudflare.com",
            "X-Forwarded-Proto: https\r\n",
            b"",
        );
        assert_eq!(direct_dl.status_line, "HTTP/1.1 200 OK");
        assert!(direct_dl
            .headers
            .get("set-cookie")
            .is_some_and(|c| c.contains(&format!("hb_auth={secret}")) && c.contains("; Secure")));
        assert!(String::from_utf8_lossy(&direct_dl.body).contains("ISO-10303-21;"));

        // 3. HTTP/2 split Cookie headers must be merged with "; " instead of overwriting req_cookie!
        let multi_cookie = send_remote(
            "GET",
            "/api/health",
            "demo-cad.trycloudflare.com",
            &format!(
                "Cookie: cf_clearance=xyz\r\nCookie: hb_auth={secret}\r\nCookie: theme=dark\r\n"
            ),
            b"",
        );
        assert_eq!(multi_cookie.status_line, "HTTP/1.1 200 OK");

        // 4. Cross-site CSRF POST from foreign Origin even with cookie -> 403 Forbidden
        let csrf_foreign = send_remote(
            "POST",
            "/api/section",
            "demo-cad.trycloudflare.com",
            &format!("Cookie: hb_auth={secret}\r\nOrigin: https://evil.example.com\r\nContent-Type: application/json\r\n"),
            br#"{"enabled":false,"axis":"Z","offset_mm":0.0}"#,
        );
        assert_eq!(csrf_foreign.status_line, "HTTP/1.1 403 Forbidden");

        // 5. Scheme-downgrade Origin (http:// when X-Forwarded-Proto: https) -> 403 Forbidden
        let downgrade = send_remote(
            "POST",
            "/api/section",
            "demo-cad.trycloudflare.com",
            &format!(
                "Cookie: hb_auth={secret}\r\nX-Forwarded-Proto: https\r\nOrigin: http://demo-cad.trycloudflare.com\r\nContent-Type: application/json\r\n"
            ),
            br#"{"enabled":false,"axis":"Z","offset_mm":0.0}"#,
        );
        assert_eq!(downgrade.status_line, "HTTP/1.1 403 Forbidden");

        // Same-scheme https:// Origin succeeds -> 200 OK
        let same_https = send_remote(
            "POST",
            "/api/section",
            "demo-cad.trycloudflare.com",
            &format!(
                "Cookie: hb_auth={secret}\r\nX-Forwarded-Proto: https\r\nOrigin: https://demo-cad.trycloudflare.com\r\nContent-Type: application/json\r\n"
            ),
            br#"{"enabled":false,"axis":"Z","offset_mm":0.0}"#,
        );
        assert_eq!(same_https.status_line, "HTTP/1.1 200 OK");

        // 6. OPTIONS preflight works without Cookie for same-scheme+same-host, rejects downgrade
        let preflight_ok = send_remote(
            "OPTIONS",
            "/api/section",
            "demo-cad.trycloudflare.com",
            "X-Forwarded-Proto: https\r\nOrigin: https://demo-cad.trycloudflare.com\r\n",
            b"",
        );
        assert_eq!(preflight_ok.status_line, "HTTP/1.1 204 No Content");
        let preflight_bad = send_remote(
            "OPTIONS",
            "/api/section",
            "demo-cad.trycloudflare.com",
            "X-Forwarded-Proto: https\r\nOrigin: http://demo-cad.trycloudflare.com\r\n",
            b"",
        );
        assert_eq!(preflight_bad.status_line, "HTTP/1.1 403 Forbidden");

        // 7. Missing-Origin POST CSRF guard:
        //    - HTML <form> POST omitting Origin (or Sec-Fetch-Site: cross-site / form Content-Type) -> 403
        let form_csrf_no_origin = send_remote(
            "POST",
            "/api/section",
            "demo-cad.trycloudflare.com",
            &format!(
                "Cookie: hb_auth={secret}\r\nContent-Type: application/x-www-form-urlencoded\r\n"
            ),
            br#"{"enabled":false,"axis":"Z","offset_mm":0.0}"#,
        );
        assert_eq!(form_csrf_no_origin.status_line, "HTTP/1.1 403 Forbidden");

        let cross_site_sfs = send_remote(
            "POST",
            "/api/section",
            "demo-cad.trycloudflare.com",
            &format!(
                "Cookie: hb_auth={secret}\r\nSec-Fetch-Site: cross-site\r\nContent-Type: application/json\r\n"
            ),
            br#"{"enabled":false,"axis":"Z","offset_mm":0.0}"#,
        );
        assert_eq!(cross_site_sfs.status_line, "HTTP/1.1 403 Forbidden");

        //    - Missing Origin with Sec-Fetch-Site: same-origin + application/json -> 200 OK
        let sfs_same_origin = send_remote(
            "POST",
            "/api/section",
            "demo-cad.trycloudflare.com",
            &format!(
                "Cookie: hb_auth={secret}\r\nSec-Fetch-Site: same-origin\r\nContent-Type: application/json; charset=utf-8\r\n"
            ),
            br#"{"enabled":false,"axis":"Z","offset_mm":0.0}"#,
        );
        assert_eq!(sfs_same_origin.status_line, "HTTP/1.1 200 OK");

        //    - Missing Origin with Authorization: Bearer <token> (CLI/API client) -> 200 OK
        let bearer_no_origin = send_remote(
            "POST",
            "/api/section",
            "demo-cad.trycloudflare.com",
            &format!("Authorization: Bearer {secret}\r\nContent-Type: application/json\r\n"),
            br#"{"enabled":false,"axis":"Z","offset_mm":0.0}"#,
        );
        assert_eq!(bearer_no_origin.status_line, "HTTP/1.1 200 OK");
    }

    #[test]
    fn http_post_drawing_generate_enforces_hlr_dos_caps_with_400() {
        use hainbuch_core::drawing::AuxiliaryViewSpec;

        let st = shared_test_state();
        let mut oversized = DrawingDocument::default();
        for i in 0..17 {
            oversized.auxiliary_views.push(AuxiliaryViewSpec {
                label: format!("Aux{i}"),
                direction: [1.0, 0.5, 0.25],
            });
        }
        let body = serde_json::to_vec(&oversized).expect("serialize oversized drawing");
        let resp = send_http(
            &st,
            "POST",
            "/api/drawing/generate",
            |_| "Content-Type: application/json\r\n".to_string(),
            &body,
        );
        assert_eq!(resp.status_line, "HTTP/1.1 400 Bad Request");
        let v: serde_json::Value = serde_json::from_slice(&resp.body).expect("error json");
        assert_eq!(v["code"], "limit_exceeded");
    }

    #[test]
    fn http_post_api_command_executes_validates_dry_run_and_rolls_back() {
        let st = shared_test_state();
        let orig_mat = { lock_state(&st).doc.material };

        // 1. Dry-run evaluates cleanly without modifying server state
        let dry_body =
            br#"{"command":{"type":"set_material","material":"TitaniumTi6Al4V"},"dry_run":true}"#;
        let dry_resp = send_http(
            &st,
            "POST",
            "/api/command",
            |_| "Content-Type: application/json\r\n".to_string(),
            dry_body,
        );
        assert_eq!(dry_resp.status_line, "HTTP/1.1 200 OK");
        let dry_v: serde_json::Value = serde_json::from_slice(&dry_resp.body).expect("dry json");
        assert_eq!(dry_v["ok"], true);
        assert_eq!(dry_v["receipt"]["dry_run"], true);
        assert_eq!(dry_v["receipt"]["committed"], false);
        assert_eq!(lock_state(&st).doc.material, orig_mat);

        // 2. Invalid command (empty parameter expression / missing feature) -> 400 command_error
        let bad_body = br#"{"command":{"type":"delete_feature","feature_id":999999}}"#;
        let bad_resp = send_http(
            &st,
            "POST",
            "/api/command",
            |_| "Content-Type: application/json\r\n".to_string(),
            bad_body,
        );
        assert_eq!(bad_resp.status_line, "HTTP/1.1 400 Bad Request");
        let bad_v: serde_json::Value = serde_json::from_slice(&bad_resp.body).expect("bad json");
        assert_eq!(bad_v["code"], "command_error");

        // 3. Committed atomic Batch updates material + parameter cleanly on live ServerState
        let commit_body = br#"{"command":{"type":"batch","commands":[{"type":"set_material","material":"Aluminum6061"},{"type":"set_global_parameter","name":"Web_P1","expression":"12.5","unit":"mm"}]}}"#;
        let ok_resp = send_http(
            &st,
            "POST",
            "/api/command",
            |_| "Content-Type: application/json\r\n".to_string(),
            commit_body,
        );
        assert_eq!(ok_resp.status_line, "HTTP/1.1 200 OK");
        let ok_v: serde_json::Value = serde_json::from_slice(&ok_resp.body).expect("ok json");
        assert_eq!(ok_v["ok"], true);
        assert_eq!(ok_v["receipt"]["committed"], true);
        assert_eq!(
            lock_state(&st).doc.material,
            hainbuch_core::MaterialKind::Aluminum6061
        );
        assert!(lock_state(&st)
            .doc
            .parameters
            .iter()
            .any(|p| p.name == "Web_P1"));
    }

    #[test]
    fn http_web_cad_surfaces_failure_report_and_repairs_via_command_engine() {
        use hainbuch_core::{BasePlane, FeatureKind, PartDocument, PlaneRef};
        use hainbuch_sketch::Sketch2D;

        let isolated = Arc::new(Mutex::new(build_initial_state()));

        // 1. Verify Web CAD frontend HTML exposes the unified failure repair card & command
        let html_resp = send_http(&isolated, "GET", "/", |_| String::new(), b"");
        assert_eq!(html_resp.status_line, "HTTP/1.1 200 OK");
        let html = String::from_utf8(html_resp.body).expect("utf-8 html");
        assert!(html.contains("renderFailureReportCard"));
        assert!(html.contains("repair_feature_geometry_fit"));
        assert!(html.contains(r#"html[data-theme="dark"]"#));
        assert!(html.contains(r#"html[data-theme="high-contrast"]"#));
        assert!(html.contains("btn-cmd-palette"));
        assert!(html.contains("btn-theme-toggle"));
        assert!(html.contains("WEB_COMMAND_CATALOG"));
        assert!(html.contains("Vorschau (Dry-Run)"));
        assert!(html.contains("updateWebPaletteActiveRow"));
        assert!(html.contains("foldGermanAscii"));
        assert!(html.contains("var(--vp-bg-top)"));
        assert!(!html.contains("#eef1f5 68%, #e2e7ee"));

        // 2. Upload a PartDocument with an oversized Fillet -> verify structured failure_report in /api/doc
        let mut doc = PartDocument::empty("WebFitRepairPart");
        let mut sk = Sketch2D::new();
        sk.add_rectangle(-10.0, -10.0, 20.0, 20.0, false);
        let sk_id = doc.push_feature(
            "Sk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "Block",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );
        let base_out = doc.rebuild(0.25);
        let eid = base_out.mesh.edges[0].id;
        let fillet_fid = doc.push_feature(
            "BadFillet",
            FeatureKind::Fillet {
                edge_ids: vec![eid],
                edge_signatures: Vec::new(),
                radius_mm: 25.0,
                radius_end_mm: None,
            },
        );
        let doc_bytes = serde_json::to_vec(&doc).expect("doc json");
        let post_doc = send_http(
            &isolated,
            "POST",
            "/api/doc",
            |_| "Content-Type: application/json\r\n".to_string(),
            &doc_bytes,
        );
        assert_eq!(post_doc.status_line, "HTTP/1.1 200 OK");
        let st_v: serde_json::Value = serde_json::from_slice(&post_doc.body).expect("state json");
        let diags = st_v["diagnostics"].as_array().expect("diagnostics array");
        let fail_diag = diags
            .iter()
            .find(|d| d["feature_id"] == fillet_fid && d["failure_report"].is_object())
            .expect("API must expose structured failure_report for oversized fillet");
        assert_eq!(fail_diag["failure_report"]["code"]["class"], "Refusal");
        let fit_json = fail_diag["failure_report"]["fit"].clone();
        let prov_json = fail_diag["failure_report"]["provenance"].clone();
        assert!(fit_json["size"].as_f64().unwrap_or(0.0) > 0.0);
        assert!(
            prov_json.is_object() && prov_json["doc_hash"].is_string(),
            "API must expose stamped RepairProvenance"
        );

        // 3a. Dry-run repair preview via POST /api/command succeeds without mutating live doc
        let dry_body = serde_json::to_vec(&serde_json::json!({
            "dry_run": true,
            "command": {
                "type": "repair_feature_geometry_fit",
                "feature_id": fillet_fid,
                "fit": fit_json,
                "provenance": prov_json,
            }
        }))
        .expect("dry json");
        let dry_resp = send_http(
            &isolated,
            "POST",
            "/api/command",
            |_| "Content-Type: application/json\r\n".to_string(),
            &dry_body,
        );
        assert_eq!(dry_resp.status_line, "HTTP/1.1 200 OK");
        let dry_v: serde_json::Value = serde_json::from_slice(&dry_resp.body).expect("dry json");
        assert_eq!(dry_v["ok"], true);
        assert_eq!(dry_v["receipt"]["dry_run"], true);
        assert_eq!(dry_v["receipt"]["committed"], false);

        // 3b. Stale provenance hash must be rejected with 400 command_error
        let mut stale_prov = prov_json.clone();
        stale_prov["doc_hash"] =
            serde_json::json!("0000000000000000000000000000000000000000000000000000000000000000");
        let stale_body = serde_json::to_vec(&serde_json::json!({
            "command": {
                "type": "repair_feature_geometry_fit",
                "feature_id": fillet_fid,
                "fit": fit_json,
                "provenance": stale_prov,
            }
        }))
        .expect("stale json");
        let stale_resp = send_http(
            &isolated,
            "POST",
            "/api/command",
            |_| "Content-Type: application/json\r\n".to_string(),
            &stale_body,
        );
        assert_eq!(stale_resp.status_line, "HTTP/1.1 400 Bad Request");

        // 3c. Execute unified transactional repair command with valid provenance via POST /api/command
        let cmd_body = serde_json::to_vec(&serde_json::json!({
            "command": {
                "type": "repair_feature_geometry_fit",
                "feature_id": fillet_fid,
                "fit": fit_json,
                "provenance": prov_json,
            }
        }))
        .expect("cmd json");
        let rep_resp = send_http(
            &isolated,
            "POST",
            "/api/command",
            |_| "Content-Type: application/json\r\n".to_string(),
            &cmd_body,
        );
        assert_eq!(rep_resp.status_line, "HTTP/1.1 200 OK");
        let rep_v: serde_json::Value = serde_json::from_slice(&rep_resp.body).expect("repair json");
        assert_eq!(rep_v["ok"], true);
        assert_eq!(rep_v["receipt"]["committed"], true);
        assert_eq!(
            rep_v["state"]["diagnostics"]
                .as_array()
                .map(Vec::len)
                .unwrap_or(99),
            0,
            "repaired Web CAD part must rebuild with 0 diagnostics"
        );
    }

    #[test]
    fn http_4xx_mutations_guarantee_zero_state_undo_revision_and_preview_mutation() {
        let isolated = Arc::new(Mutex::new(build_initial_state()));

        // Helper to snapshot full observable HTTP /api/state AND internal server counters
        let snapshot = |st: &Arc<Mutex<ServerState>>| {
            let resp = send_http(st, "GET", "/api/state", |_| String::new(), b"");
            assert_eq!(resp.status_line, "HTTP/1.1 200 OK");
            let state_json: serde_json::Value =
                serde_json::from_slice(&resp.body).expect("valid /api/state json");
            let guard = lock_state(st);
            let doc_bytes = serde_json::to_vec(&guard.doc).expect("serialize doc");
            let asm_bytes = serde_json::to_vec(&guard.assembly).expect("serialize assembly");
            let sec_mesh_verts = guard.section_mesh.as_ref().map(|m| m.positions.len());
            (
                resp.body,
                state_json,
                doc_bytes,
                asm_bytes,
                guard.doc_revision,
                guard.request_seq,
                guard.section_seq,
                guard.drawing_seq,
                guard.asm_revision,
                guard.asm_seq,
                sec_mesh_verts,
            )
        };

        // 1. Real multi-step HTTP edit sequence:
        //    Step A: Rename feature via POST /api/command
        let first_fid = { lock_state(&isolated).doc.features[0].id };
        let rename_body = serde_json::to_vec(&serde_json::json!({
            "command": {
                "type": "rename_feature",
                "feature_id": first_fid,
                "new_name": "BasisSkizze_Rev1"
            }
        }))
        .expect("rename json");
        let r1 = send_http(
            &isolated,
            "POST",
            "/api/command",
            |_| "Content-Type: application/json\r\n".to_string(),
            &rename_body,
        );
        assert_eq!(r1.status_line, "HTTP/1.1 200 OK");
        let r1_v: serde_json::Value = serde_json::from_slice(&r1.body).expect("r1 json");
        let rev_after_rename = r1_v["state"]["revision"].as_u64().expect("revision");
        assert_eq!(rev_after_rename, 1);

        //    Step B: Set material via POST /api/command
        let mat_body = br#"{"command":{"type":"set_material","material":"TitaniumTi6Al4V"}}"#;
        let r2 = send_http(
            &isolated,
            "POST",
            "/api/command",
            |_| "Content-Type: application/json\r\n".to_string(),
            mat_body,
        );
        assert_eq!(r2.status_line, "HTTP/1.1 200 OK");
        let r2_v: serde_json::Value = serde_json::from_slice(&r2.body).expect("r2 json");
        assert_eq!(r2_v["state"]["revision"].as_u64(), Some(2));

        //    Step C: Enable section preview so preview state is non-trivial
        let sec_ok = send_http(
            &isolated,
            "POST",
            "/api/section",
            |_| "Content-Type: application/json\r\n".to_string(),
            br#"{"enabled":true,"axis":"Z","offset_mm":0.0}"#,
        );
        assert_eq!(sec_ok.status_line, "HTTP/1.1 200 OK");

        //    Step C2: Dry-run preview via POST /api/command must NOT mutate doc/revision/undo
        let pre_dry = snapshot(&isolated);
        let dry_ok = send_http(
            &isolated,
            "POST",
            "/api/command",
            |_| "Content-Type: application/json\r\n".to_string(),
            br#"{"command":{"type":"set_material","material":"Aluminum6061"},"dry_run":true}"#,
        );
        assert_eq!(dry_ok.status_line, "HTTP/1.1 200 OK");
        let post_dry = snapshot(&isolated);
        assert_eq!(post_dry.0, pre_dry.0);
        assert_eq!(post_dry.4, pre_dry.4);
        assert_eq!(post_dry.5, pre_dry.5);

        //    Step D: Undo ONE step via POST /api/undo so BOTH undo_depth > 0 AND redo_depth > 0!
        let undo_resp = send_http(
            &isolated,
            "POST",
            "/api/undo",
            |_| "Content-Type: application/json\r\n".to_string(),
            b"",
        );
        assert_eq!(
            undo_resp.status_line, "HTTP/1.1 200 OK",
            "POST /api/undo must succeed when undo history is non-empty"
        );
        let undo_v: serde_json::Value = serde_json::from_slice(&undo_resp.body).expect("undo json");
        assert_eq!(undo_v["undo_depth"].as_u64(), Some(1));
        assert_eq!(undo_v["redo_depth"].as_u64(), Some(1));

        // Capture full authoritative pre-4xx baseline snapshot
        let pre = snapshot(&isolated);
        let live_doc: PartDocument =
            serde_json::from_value(pre.1["doc"].clone()).expect("live doc");
        let boss_idx = live_doc
            .features
            .iter()
            .position(|f| matches!(f.kind, FeatureKind::ExtrudeBoss { .. }))
            .expect("flange ExtrudeBoss");
        let boss_id = live_doc.features[boss_idx].id;
        let sketch_id = match live_doc.features[boss_idx].kind {
            FeatureKind::ExtrudeBoss { sketch_id, .. } => sketch_id,
            _ => unreachable!(),
        };

        // 2. Adversarial 4xx mutations across EVERY endpoint:
        // 2a. POST /api/command: DAG violation (move ExtrudeBoss above its parent Sketch) -> 400
        let bad_move = serde_json::to_vec(&serde_json::json!({
            "command": { "type": "move_feature", "feature_id": boss_id, "target_index": 0 }
        }))
        .expect("bad move json");
        let resp = send_http(
            &isolated,
            "POST",
            "/api/command",
            |_| "Content-Type: application/json\r\n".to_string(),
            &bad_move,
        );
        assert_eq!(resp.status_line, "HTTP/1.1 400 Bad Request");

        // 2b. POST /api/command: DAG violation (delete parent Sketch referenced by ExtrudeBoss) -> 400
        let bad_del = serde_json::to_vec(&serde_json::json!({
            "command": { "type": "delete_feature", "feature_id": sketch_id }
        }))
        .expect("bad del json");
        let resp = send_http(
            &isolated,
            "POST",
            "/api/command",
            |_| "Content-Type: application/json\r\n".to_string(),
            &bad_del,
        );
        assert_eq!(resp.status_line, "HTTP/1.1 400 Bad Request");

        // 2c. POST /api/command: Broken TNP reference repair (non-existent face/edge ID) -> 400
        let bad_tnp = serde_json::to_vec(&serde_json::json!({
            "command": {
                "type": "repair_tnp_reference",
                "feature_id": boss_id,
                "replacement_face_ids": [999_999],
                "replacement_edge_ids": []
            }
        }))
        .expect("bad tnp json");
        let resp = send_http(
            &isolated,
            "POST",
            "/api/command",
            |_| "Content-Type: application/json\r\n".to_string(),
            &bad_tnp,
        );
        assert_eq!(resp.status_line, "HTTP/1.1 400 Bad Request");

        // 2d. POST /api/command: Invalid global parameter expression (NaN / syntax error) & invalid JSON -> 400
        let bad_param = br#"{"command":{"type":"set_global_parameter","name":"BadP","expression":"NaN","unit":"mm"}}"#;
        let resp = send_http(
            &isolated,
            "POST",
            "/api/command",
            |_| "Content-Type: application/json\r\n".to_string(),
            bad_param,
        );
        assert_eq!(resp.status_line, "HTTP/1.1 400 Bad Request");

        let bad_json = send_http(
            &isolated,
            "POST",
            "/api/command",
            |_| "Content-Type: application/json\r\n".to_string(),
            b"{not-valid-json",
        );
        assert_eq!(bad_json.status_line, "HTTP/1.1 400 Bad Request");

        // 2e. POST /api/doc: DAG ordering violation (move ExtrudeBoss BEFORE its parent Sketch) -> 400
        let mut dag_broken = live_doc.clone();
        let moved_boss = dag_broken.features.remove(boss_idx);
        dag_broken.features.insert(0, moved_boss);
        let resp = send_http(
            &isolated,
            "POST",
            "/api/doc",
            |_| "Content-Type: application/json\r\n".to_string(),
            &serde_json::to_vec(&dag_broken).expect("dag_broken json"),
        );
        assert_eq!(
            resp.status_line, "HTTP/1.1 400 Bad Request",
            "POST /api/doc with ExtrudeBoss placed before parent Sketch must return 400"
        );

        // 2f. POST /api/doc: Broken parent reference (ExtrudeBoss pointing to missing sketch_id 999999) -> 400
        let mut ref_broken = live_doc.clone();
        if let FeatureKind::ExtrudeBoss {
            ref mut sketch_id, ..
        } = ref_broken.features[boss_idx].kind
        {
            *sketch_id = 999_999;
        }
        let resp = send_http(
            &isolated,
            "POST",
            "/api/doc",
            |_| "Content-Type: application/json\r\n".to_string(),
            &serde_json::to_vec(&ref_broken).expect("ref_broken json"),
        );
        assert_eq!(
            resp.status_line, "HTTP/1.1 400 Bad Request",
            "POST /api/doc with broken sketch_id reference must return 400"
        );

        // 2g. POST /api/doc: Duplicate feature ID -> 400
        let mut dup_id_doc = live_doc.clone();
        dup_id_doc.features[1].id = dup_id_doc.features[0].id;
        let resp = send_http(
            &isolated,
            "POST",
            "/api/doc",
            |_| "Content-Type: application/json\r\n".to_string(),
            &serde_json::to_vec(&dup_id_doc).expect("dup_id json"),
        );
        assert_eq!(
            resp.status_line, "HTTP/1.1 400 Bad Request",
            "POST /api/doc with duplicate feature ID must return 400"
        );

        // 2h. POST /api/doc: Cyclic parameter definition & broken TNP reference & malformed JSON -> 400
        let mut cyc_param_doc = live_doc.clone();
        cyc_param_doc.set_parameter("P_A", "P_B + 1", "mm", "");
        cyc_param_doc.set_parameter("P_B", "P_A + 1", "mm", "");
        let resp = send_http(
            &isolated,
            "POST",
            "/api/doc",
            |_| "Content-Type: application/json\r\n".to_string(),
            &serde_json::to_vec(&cyc_param_doc).expect("cyc_param json"),
        );
        assert_eq!(
            resp.status_line, "HTTP/1.1 400 Bad Request",
            "POST /api/doc with cyclic parameters must return 400"
        );

        let mut broken_tnp_doc = live_doc.clone();
        let last_fid = broken_tnp_doc.features.last().expect("last feature").id;
        broken_tnp_doc.tnp_face_refs.insert(
            boss_id,
            vec![hainbuch_core::tnp::TnpFaceKey {
                feature_id: last_fid, // downstream reference -> TNP DAG violation!
                role: hainbuch_core::tnp::TnpRole::CapTop,
                local_index: 0,
                split_index: 0,
            }],
        );
        let resp = send_http(
            &isolated,
            "POST",
            "/api/doc",
            |_| "Content-Type: application/json\r\n".to_string(),
            &serde_json::to_vec(&broken_tnp_doc).expect("broken_tnp json"),
        );
        assert_eq!(
            resp.status_line, "HTTP/1.1 400 Bad Request",
            "POST /api/doc with downstream TNP reference must return 400"
        );

        let bad_doc_json = send_http(
            &isolated,
            "POST",
            "/api/doc",
            |_| "Content-Type: application/json\r\n".to_string(),
            b"{\"corrupt\":",
        );
        assert_eq!(bad_doc_json.status_line, "HTTP/1.1 400 Bad Request");

        let bad_import = send_http(
            &isolated,
            "POST",
            "/api/import",
            |_| "Content-Type: application/octet-stream\r\nX-Filename: bad.step\r\n".to_string(),
            b"NOT A VALID STEP FILE",
        );
        assert_eq!(bad_import.status_line, "HTTP/1.1 400 Bad Request");

        // 2i. POST /api/section: Invalid section axis -> 400
        let bad_sec = send_http(
            &isolated,
            "POST",
            "/api/section",
            |_| "Content-Type: application/json\r\n".to_string(),
            br#"{"enabled":true,"axis":"Q","offset_mm":5.0}"#,
        );
        assert_eq!(
            bad_sec.status_line, "HTTP/1.1 400 Bad Request",
            "POST /api/section with invalid axis must return 400"
        );

        // 2j. POST /api/assembly: Orphan mate referencing non-existent component -> 400
        let mut bad_asm = AssemblyDocument::empty("BadMateAsm");
        bad_asm.mates.push(hainbuch_core::assembly::AssemblyMate {
            id: 1,
            name: "OrphanMate".into(),
            comp_a: 999,
            comp_b: 888,
            kind: hainbuch_core::assembly::MateKind::Rigid {
                offset_mm: [0.0, 0.0, 0.0],
            },
            suppressed: false,
            anchor_a: None,
            anchor_b: None,
        });
        let bad_asm_resp = send_http(
            &isolated,
            "POST",
            "/api/assembly",
            |_| "Content-Type: application/json\r\n".to_string(),
            &serde_json::to_vec(&bad_asm).expect("bad asm json"),
        );
        assert_eq!(
            bad_asm_resp.status_line, "HTTP/1.1 400 Bad Request",
            "POST /api/assembly with invalid orphan mate must return 400"
        );

        // 3. Assert BIT-FOR-BIT INVARIANCE of doc, undo/redo depths, revision, request_seq,
        //    section/preview state, and assembly state after ALL adversarial 4xx requests!
        let post = snapshot(&isolated);
        assert_eq!(
            post.0, pre.0,
            "GET /api/state JSON payload must be bit-for-bit identical after all 4xx failures"
        );
        assert_eq!(post.2, pre.2, "doc bytes must be bit-for-bit unchanged");
        assert_eq!(
            post.3, pre.3,
            "assembly bytes must be bit-for-bit unchanged"
        );
        assert_eq!(post.4, pre.4, "doc_revision must be unchanged on 4xx");
        assert_eq!(post.5, pre.5, "request_seq must be unchanged on 4xx");
        assert_eq!(post.6, pre.6, "section_seq must be unchanged on 4xx");
        assert_eq!(post.7, pre.7, "drawing_seq must be unchanged on 4xx");
        assert_eq!(post.8, pre.8, "asm_revision must be unchanged on 4xx");
        assert_eq!(post.9, pre.9, "asm_seq must be unchanged on 4xx");
        assert_eq!(
            post.10, pre.10,
            "section preview mesh must be unchanged on 4xx"
        );
        assert_eq!(post.1["undo_depth"].as_u64(), Some(1));
        assert_eq!(post.1["redo_depth"].as_u64(), Some(1));

        // 4. Subsequent valid POST /api/redo must advance revision cleanly by +1 (no skipped revisions!)
        let redo_resp = send_http(
            &isolated,
            "POST",
            "/api/redo",
            |_| "Content-Type: application/json\r\n".to_string(),
            b"",
        );
        assert_eq!(redo_resp.status_line, "HTTP/1.1 200 OK");
        let redo_v: serde_json::Value = serde_json::from_slice(&redo_resp.body).expect("redo json");
        assert_eq!(
            redo_v["revision"].as_u64(),
            Some(pre.4 + 1),
            "next valid commit after 4xx storm must advance revision by exactly +1"
        );
        assert_eq!(redo_v["undo_depth"].as_u64(), Some(2));
        assert_eq!(redo_v["redo_depth"].as_u64(), Some(0));

        // 5. Redo past empty -> 400 Bad Request, zero state/revision/undo mutation
        let pre_empty_redo = snapshot(&isolated);
        let empty_redo = send_http(
            &isolated,
            "POST",
            "/api/redo",
            |_| "Content-Type: application/json\r\n".to_string(),
            b"",
        );
        assert_eq!(empty_redo.status_line, "HTTP/1.1 400 Bad Request");
        let post_empty_redo = snapshot(&isolated);
        assert_eq!(post_empty_redo.0, pre_empty_redo.0);
        assert_eq!(post_empty_redo.4, pre_empty_redo.4);
        assert_eq!(post_empty_redo.5, pre_empty_redo.5);
    }

    #[test]
    fn web_frontend_routes_tree_mutations_via_api_command_and_pushes_undo_only_after_2xx() {
        // Feature-tree Suppress, Move Up/Down, Delete, Rename must route through POST /api/command
        // (using DomainCommand::Batch for multi-select), never pre-pushing browser undo before 2xx
        assert!(
            INDEX_HTML.contains("type: 'rename_feature'"),
            "Web frontend must route Rename through POST /api/command rename_feature"
        );
        assert!(
            INDEX_HTML.contains("type: 'move_feature'"),
            "Web frontend must route Move Up/Down & drag-drop through POST /api/command move_feature"
        );
        assert!(
            INDEX_HTML.contains("type: 'delete_feature'"),
            "Web frontend must route Delete through POST /api/command delete_feature"
        );
        assert!(
            INDEX_HTML.contains("type: 'batch'"),
            "Web frontend must route multi-select tree mutations through DomainCommand::Batch"
        );
        assert!(
            !INDEX_HTML.contains(
                "if (nm && nm !== f.name) { pushUndoSnapshot(); f.name = nm; pushDocNow(); }"
            ),
            "Rename must not bypass /api/command or pre-push undo before 2xx"
        );
        assert!(
            !INDEX_HTML.contains("action: () => { pushUndoSnapshot(); targets.forEach(n => { n.suppressed = anyActive; }); pushDocNow(); }"),
            "Context-menu Suppress must not bypass /api/command or pre-push undo before 2xx"
        );
        assert!(
            !INDEX_HTML.contains("action: () => { pushUndoSnapshot(); const [m] = doc.features.splice(idx, 1); doc.features.splice(idx - 1, 0, m); pushDocNow(); }"),
            "Move Up must not bypass /api/command"
        );
        assert!(
            !INDEX_HTML.contains("action: () => { pushUndoSnapshot(); const [m] = doc.features.splice(idx, 1); doc.features.splice(idx + 1, 0, m); pushDocNow(); }"),
            "Move Down must not bypass /api/command"
        );
        assert!(
            INDEX_HTML.contains("async function commitDocMutation("),
            "Raw /api/doc mutations must use commitDocMutation() that pushes undo ONLY after 2xx and reverts via fetchState on 4xx"
        );
        assert!(
            !INDEX_HTML.contains("if (spec) {\n        pushUndoSnapshot();"),
            "Manipulator drag start must capture preSnap without pushing docUndoStack before commit"
        );
    }

    #[test]
    fn http_4xx_command_doc_section_drawing_never_mutate_counters_or_accept_dag_cycle() {
        let isolated = Arc::new(Mutex::new(build_initial_state()));

        // 1. Failing POST /api/command (400) must NOT advance request_seq or cause revision jump
        let seq_before = lock_state(&isolated).request_seq;
        let bad_cmd = send_http(
            &isolated,
            "POST",
            "/api/command",
            |_| "Content-Type: application/json\r\n".to_string(),
            br#"{"command":{"type":"delete_feature","feature_id":999999}}"#,
        );
        assert_eq!(bad_cmd.status_line, "HTTP/1.1 400 Bad Request");
        assert_eq!(
            lock_state(&isolated).request_seq,
            seq_before,
            "400 POST /api/command must NOT mutate request_seq"
        );

        // 2. POST /api/doc with ExtrudeBoss moved above its parent Sketch must return 400 and leave doc/revision untouched
        let (orig_doc, orig_rev) = {
            let g = lock_state(&isolated);
            (g.doc.clone(), g.doc_revision)
        };
        let mut dag_bad = orig_doc.clone();
        let boss_idx = dag_bad
            .features
            .iter()
            .position(|f| matches!(f.kind, FeatureKind::ExtrudeBoss { .. }))
            .expect("ExtrudeBoss");
        let moved = dag_bad.features.remove(boss_idx);
        dag_bad.features.insert(0, moved);
        let bad_doc_resp = send_http(
            &isolated,
            "POST",
            "/api/doc",
            |_| "Content-Type: application/json\r\n".to_string(),
            &serde_json::to_vec(&dag_bad).expect("serialize dag_bad"),
        );
        assert_eq!(
            bad_doc_resp.status_line, "HTTP/1.1 400 Bad Request",
            "POST /api/doc with DAG violation must return 400 Bad Request"
        );
        assert_eq!(lock_state(&isolated).doc_revision, orig_rev);

        // 3. POST /api/drawing/generate on an empty part (400) must NOT mutate drawing_seq
        let empty_st = Arc::new(Mutex::new({
            let mut st = build_initial_state();
            st.doc = PartDocument::empty("EmptyForDrawing400");
            st.last_build = st.doc.rebuild_incremental(&mut st.cache, 0.18);
            st
        }));
        let drw_seq_before = lock_state(&empty_st).drawing_seq;
        let drw_400 = send_http(
            &empty_st,
            "POST",
            "/api/drawing/generate",
            |_| "Content-Type: application/json\r\n".to_string(),
            b"",
        );
        assert_eq!(drw_400.status_line, "HTTP/1.1 400 Bad Request");
        assert_eq!(
            lock_state(&empty_st).drawing_seq,
            drw_seq_before,
            "400 POST /api/drawing/generate must NOT mutate drawing_seq"
        );
    }
}
