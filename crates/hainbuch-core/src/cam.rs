use crate::cam_advanced::{
    generate_adaptive_trochoidal_pocket, generate_rest_machining_corners,
    validate_5axis_kinematics, verify_nc_program_syntax, AdaptiveClearingParams,
    KinematicsCheckReport, MachineKinematicsKind, MachineKinematicsModel, RtcpController,
    ToolAssemblyEnvelope, ToolpathMove5Ax, TriDexelStock, TriDexelVerificationReport,
};
use crate::threads::{recognize_threads_from_mesh, DetectedThread, ThreadDetectionSource};
use crate::{collect_resolved_explicit_threads_and_knurls, MaterialKind, PartDocument};
use hainbuch_kernel::{BrepSolid, MassProperties, RenderMesh};
use serde::{Deserialize, Serialize};
use std::collections::HashSet;
use std::fmt::Write as _;
use std::io::Write as _;
use std::path::Path;
use std::sync::atomic::{AtomicU64, Ordering};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ToolType {
    FaceMill,
    EndMill,
    BallMill,
    Drill,
}

fn default_flute_len() -> f64 {
    30.0
}
fn default_holder_dia() -> f64 {
    50.0
}
fn default_stickout() -> f64 {
    65.0
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CamTool {
    pub number: u32,
    pub name: String,
    pub tool_type: ToolType,
    pub diameter_mm: f64,
    pub flutes: u32,
    pub cutting_speed_m_min: f64,
    pub feed_per_tooth_mm: f64,
    pub rpm: u32,
    pub feed_mm_min: f64,
    #[serde(default = "default_flute_len")]
    pub flute_length_mm: f64,
    #[serde(default = "default_holder_dia")]
    pub holder_diameter_mm: f64,
    #[serde(default = "default_stickout")]
    pub stickout_mm: f64,
}

impl CamTool {
    #[allow(clippy::too_many_arguments)]
    pub fn with_material(
        number: u32,
        name: impl Into<String>,
        tool_type: ToolType,
        diameter_mm: f64,
        flutes: u32,
        base_vc: f64,
        fz: f64,
        mat: MaterialKind,
    ) -> Self {
        let factor = match mat {
            MaterialKind::Aluminum6061 => 2.2,
            MaterialKind::BrassCuZn39Pb3 => 1.8,
            MaterialKind::PomDelrin => 2.6,
            MaterialKind::AlloySteel42CrMo4 => 1.0,
            MaterialKind::Stainless304 => 0.72,
            MaterialKind::TitaniumTi6Al4V => 0.45,
            MaterialKind::CarbonFiberCFRP => 1.4,
            MaterialKind::Inconel718 => 0.28,
            MaterialKind::MagnesiumAZ91D => 2.8,
            MaterialKind::CarbonCeramicCCMR => 0.20,
            MaterialKind::RubberMotorsport => 1.6,
        };
        let vc = base_vc * factor;
        let rpm_f = (1000.0 * vc) / (std::f64::consts::PI * diameter_mm.max(0.5));
        let rpm = rpm_f.round().clamp(400.0, 18000.0) as u32;
        let feed = (rpm as f64 * flutes as f64 * fz).clamp(60.0, 6000.0);
        let (flute_length_mm, holder_diameter_mm, stickout_mm) = match tool_type {
            ToolType::FaceMill => (18.0, 63.0, 58.0),
            ToolType::EndMill => (32.0, 46.0, 68.0),
            ToolType::BallMill => (24.0, 42.0, 62.0),
            ToolType::Drill => (62.0, 46.0, 82.0),
        };
        Self {
            number,
            name: name.into(),
            tool_type,
            diameter_mm,
            flutes,
            cutting_speed_m_min: vc,
            feed_per_tooth_mm: fz,
            rpm,
            feed_mm_min: feed,
            flute_length_mm,
            holder_diameter_mm,
            stickout_mm,
        }
    }
}

pub fn default_tool_library(mat: MaterialKind) -> Vec<CamTool> {
    vec![
        CamTool::with_material(
            1,
            "Planfräser Ø50 Z5",
            ToolType::FaceMill,
            50.0,
            5,
            180.0,
            0.12,
            mat,
        ),
        CamTool::with_material(
            2,
            "Schaftfräser Ø10 Z4",
            ToolType::EndMill,
            10.0,
            4,
            140.0,
            0.06,
            mat,
        ),
        CamTool::with_material(
            3,
            "Kugelfräser Ø6 Z2",
            ToolType::BallMill,
            6.0,
            2,
            160.0,
            0.05,
            mat,
        ),
        CamTool::with_material(
            4,
            "VHM-Spiralbohrer Ø6,6",
            ToolType::Drill,
            6.6,
            2,
            95.0,
            0.08,
            mat,
        ),
        CamTool::with_material(
            5,
            "5-Achs Schaftfräser Ø8 Z4",
            ToolType::EndMill,
            8.0,
            4,
            150.0,
            0.05,
            mat,
        ),
    ]
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum PostProcessor {
    #[default]
    IsoFanuc,
    Siemens840D,
    HeidenhainTnc,
}

impl PostProcessor {
    pub fn label(self) -> &'static str {
        match self {
            PostProcessor::IsoFanuc => "ISO / Fanuc (DIN 66025)",
            PostProcessor::Siemens840D => "Siemens Sinumerik 840D",
            PostProcessor::HeidenhainTnc => "Heidenhain TNC 640 (Klartext / DMU 50)",
        }
    }

    pub fn file_ext(self) -> &'static str {
        match self {
            PostProcessor::IsoFanuc => "nc",
            PostProcessor::Siemens840D => "mpf",
            PostProcessor::HeidenhainTnc => "h",
        }
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct MachineEnvelope {
    pub x_min: f64,
    pub x_max: f64,
    pub y_min: f64,
    pub y_max: f64,
    pub z_min: f64,
    pub z_max: f64,
}

impl Default for MachineEnvelope {
    /// Default DMG MORI DMU 50 working envelope around workpiece zero.
    fn default() -> Self {
        Self {
            x_min: -250.0,
            x_max: 250.0,
            y_min: -225.0,
            y_max: 225.0,
            z_min: -150.0,
            z_max: 250.0,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum CamVerificationStatus {
    UnverifiedDraft,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FixtureBox {
    pub name: String,
    pub min_cad: [f64; 3],
    pub max_cad: [f64; 3],
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CamSafetyReport {
    pub travel_violations: Vec<String>,
    pub rapid_collisions: Vec<String>,
    #[serde(default)]
    pub holder_collisions: Vec<String>,
    #[serde(default)]
    pub fixture_collisions: Vec<String>,
    #[serde(default)]
    pub gouge_warnings: Vec<String>,
    #[serde(default)]
    pub unremoved_stock_violations: Vec<String>,
    #[serde(default)]
    pub controller_modal_errors: Vec<String>,
    #[serde(default)]
    pub postprocessor_warnings: Vec<String>,
    #[serde(default)]
    pub nc_syntax_verified_blocks: usize,
    #[serde(default)]
    pub nc_syntax_errors: Vec<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub kinematics_5axis: Option<KinematicsCheckReport>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tridexel_verification: Option<TriDexelVerificationReport>,
    #[serde(default)]
    pub removed_volume_cm3: f64,
    pub envelope_checks_passed: bool,
    pub verification_status: CamVerificationStatus,
    pub disclaimer: String,
}

impl CamSafetyReport {
    /// Attaches detected gouge warnings and fails the safety check if any gouge was found.
    pub fn apply_gouge_warnings(&mut self, warnings: Vec<String>) {
        self.gouge_warnings = warnings;
        if !self.gouge_warnings.is_empty() {
            self.envelope_checks_passed = false;
        }
    }
}

pub const CAM_DRAFT_DISCLAIMER: &str =
    "ENTWURF / NICHT MASCHINENGEPRÜFT — Kontinuierliche 2.5D-Swept-Capsule Rohteil-, Werkzeug-, Halter- & Spannmittel-Vorprüfung aktiv, jedoch keine vollständige 5-Achs-Maschinenkinematik-Simulation. Vor Maschinenlauf extern prüfen!";

static CAM_ATOMIC_WRITE_SEQ: AtomicU64 = AtomicU64::new(1);

/// Deterministic cryptographic identity binding a generated CAM program to a specific CAD part,
/// B-Rep geometry fingerprint, CAM setup configuration, and document revision.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct CamBuildIdentity {
    pub doc_name: String,
    pub geometry_brep_sha256: String,
    pub cam_config_sha256: String,
    pub doc_revision: u64,
}

/// Fail-closed classification of whether a generated CAM program may be exported as NC G-code.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum CamExportStatus {
    SafeDraftExportable,
    BlockedCollision,
    BlockedUnremovedStock,
    BlockedControllerModal,
    BlockedTravelOrSyntax,
    #[default]
    BlockedStaleOrMissing,
    BlockedCancelled,
}

/// Authoritative fail-closed export gate verdict returned by [`validate_cam_export_safety`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct CamExportSafetyVerdict {
    pub export_allowed: bool,
    pub status: CamExportStatus,
    #[serde(default)]
    pub blocking_reasons: Vec<String>,
    pub disclaimer: String,
}

impl Default for CamExportSafetyVerdict {
    /// Fail-closed default: missing or legacy-deserialized CAM results are NEVER exportable
    /// until explicitly validated against live safety and build-identity gates.
    fn default() -> Self {
        Self {
            export_allowed: false,
            status: CamExportStatus::BlockedStaleOrMissing,
            blocking_reasons: vec![
                "CAM-Export-Sicherheitsurteil fehlt oder wurde noch nicht geprueft (fail-closed)."
                    .into(),
            ],
            disclaimer: CAM_DRAFT_DISCLAIMER.to_string(),
        }
    }
}

impl CamExportSafetyVerdict {
    /// Returns `true` iff export is explicitly permitted as an unverified draft with zero blocking reasons.
    pub fn is_safe_to_export(&self) -> bool {
        self.export_allowed
            && self.status == CamExportStatus::SafeDraftExportable
            && self.blocking_reasons.is_empty()
    }
}

fn canonicalize_f64_bits(v: f64) -> u64 {
    if !v.is_finite() {
        0x7ff8_0000_0000_0000
    } else if v == 0.0 {
        0.0_f64.to_bits()
    } else {
        v.to_bits()
    }
}

fn push_f64_canonical(buf: &mut Vec<u8>, v: f64) {
    buf.extend_from_slice(&canonicalize_f64_bits(v).to_le_bytes());
}

fn compute_mesh_mp_fallback_sha256(mesh: &RenderMesh, mp: &MassProperties) -> String {
    let mut buf = Vec::with_capacity(256 + mesh.positions.len().min(4096) * 12);
    buf.extend_from_slice(b"hainbuch_cam_geom_mesh_v1:");
    push_f64_canonical(&mut buf, mp.volume_mm3);
    push_f64_canonical(&mut buf, mp.surface_area_mm2);
    for v in mp.center_of_mass {
        push_f64_canonical(&mut buf, v);
    }
    for v in mp.bbox_min {
        push_f64_canonical(&mut buf, v);
    }
    for v in mp.bbox_max {
        push_f64_canonical(&mut buf, v);
    }
    buf.extend_from_slice(&(mp.num_faces as u64).to_le_bytes());
    buf.extend_from_slice(&(mp.num_edges as u64).to_le_bytes());
    buf.extend_from_slice(&(mp.num_solids as u64).to_le_bytes());
    buf.extend_from_slice(&(mesh.positions.len() as u64).to_le_bytes());
    buf.extend_from_slice(&(mesh.indices.len() as u64).to_le_bytes());
    buf.extend_from_slice(&(mesh.faces.len() as u64).to_le_bytes());
    for p in &mesh.positions {
        for c in p {
            let f = if *c == 0.0 { 0.0_f32 } else { *c };
            buf.extend_from_slice(&f.to_bits().to_le_bytes());
        }
    }
    for &idx in &mesh.indices {
        buf.extend_from_slice(&idx.to_le_bytes());
    }
    for f in &mesh.faces {
        buf.extend_from_slice(&f.id.to_le_bytes());
        buf.push(u8::from(f.is_planar));
        buf.push(u8::from(f.is_cylindrical));
        buf.push(u8::from(f.is_internal));
        push_f64_canonical(&mut buf, f.radius_mm);
        push_f64_canonical(&mut buf, f.area_mm2);
    }
    crate::drawing::sha256_hex(&buf)
}

fn compute_cam_config_sha256(part_doc: &PartDocument, config: &CamConfig) -> String {
    let mut buf = Vec::with_capacity(512);
    buf.extend_from_slice(b"hainbuch_cam_cfg_v1:");
    buf.extend_from_slice(part_doc.material.name().as_bytes());
    buf.push(0);
    if let Some(ref cfg_name) = part_doc.active_configuration {
        buf.extend_from_slice(cfg_name.as_bytes());
    }
    buf.push(0);
    push_f64_canonical(&mut buf, config.stock_allowance_mm);
    push_f64_canonical(&mut buf, config.stepdown_mm);
    push_f64_canonical(&mut buf, config.stepover_ratio);
    push_f64_canonical(&mut buf, config.safe_z_mm);
    buf.push(u8::from(config.enable_facing));
    buf.push(u8::from(config.enable_contour_25d));
    buf.push(u8::from(config.enable_drilling));
    buf.push(u8::from(config.enable_3axis_surface));
    buf.push(u8::from(config.enable_5axis_indexed));
    buf.push(u8::from(config.enable_adaptive_trochoidal));
    let post_tag: u8 = match config.post_processor {
        PostProcessor::IsoFanuc => 1,
        PostProcessor::Siemens840D => 2,
        PostProcessor::HeidenhainTnc => 3,
    };
    buf.push(post_tag);
    push_f64_canonical(&mut buf, config.machine_envelope.x_min);
    push_f64_canonical(&mut buf, config.machine_envelope.x_max);
    push_f64_canonical(&mut buf, config.machine_envelope.y_min);
    push_f64_canonical(&mut buf, config.machine_envelope.y_max);
    push_f64_canonical(&mut buf, config.machine_envelope.z_min);
    push_f64_canonical(&mut buf, config.machine_envelope.z_max);
    buf.extend_from_slice(&(config.fixtures.len() as u64).to_le_bytes());
    for fx in &config.fixtures {
        buf.extend_from_slice(&(fx.name.len() as u64).to_le_bytes());
        buf.extend_from_slice(fx.name.as_bytes());
        for v in fx.min_cad {
            push_f64_canonical(&mut buf, v);
        }
        for v in fx.max_cad {
            push_f64_canonical(&mut buf, v);
        }
    }
    crate::drawing::sha256_hex(&buf)
}

/// Computes a deterministic [`CamBuildIdentity`] binding a CAM run to the active document name,
/// B-Rep solid SHA-256 (or canonical mesh/mass fingerprint when no OCCT solid is supplied),
/// CAM configuration + material digest, and document revision.
pub fn compute_cam_build_identity(
    part_doc: &PartDocument,
    solid: Option<&BrepSolid>,
    mesh: &RenderMesh,
    mp: &MassProperties,
    config: &CamConfig,
    doc_revision: u64,
) -> CamBuildIdentity {
    let geometry_brep_sha256 = solid
        .and_then(|s| crate::fem::compute_brep_solid_fingerprint_v3(s).ok())
        .unwrap_or_else(|| compute_mesh_mp_fallback_sha256(mesh, mp));
    let cam_config_sha256 = compute_cam_config_sha256(part_doc, config);
    CamBuildIdentity {
        doc_name: part_doc.name.clone(),
        geometry_brep_sha256,
        cam_config_sha256,
        doc_revision,
    }
}

/// Exact continuous parameter interval `[t_lo, t_hi] ⊆ [0, 1]` where the linearly moving 2D point
/// `(ax + t*vx, az + t*vz)` is within horizontal distance `radius` of cell center `(cx, cz)`.
/// Zero sampling cap — handles pure vertical (`vx=vz=0`), diagonal, and arbitrarily long moves exactly.
fn swept_disk_interval(
    ax: f64,
    az: f64,
    vx: f64,
    vz: f64,
    cx: f64,
    cz: f64,
    radius: f64,
) -> Option<(f64, f64)> {
    let dx0 = ax - cx;
    let dz0 = az - cz;
    let r2 = radius * radius;
    let a = vx * vx + vz * vz;
    if a < 1e-12 {
        return if dx0 * dx0 + dz0 * dz0 <= r2 {
            Some((0.0, 1.0))
        } else {
            None
        };
    }
    let b = 2.0 * (dx0 * vx + dz0 * vz);
    let c = dx0 * dx0 + dz0 * dz0 - r2;
    let disc = b * b - 4.0 * a * c;
    if disc < 0.0 {
        return None;
    }
    let sd = disc.sqrt();
    let t0 = ((-b - sd) / (2.0 * a)).max(0.0);
    let t1 = ((-b + sd) / (2.0 * a)).min(1.0);
    if t0 <= t1 {
        Some((t0, t1))
    } else {
        None
    }
}

/// Exact continuous Kay-Kajiya slab intersection testing whether a vertically-oriented cylinder
/// `[py + y_lo_off .. py + y_hi_off]` of radius `radius` swept linearly from `from` to `to`
/// intersects axis-aligned obstacle box `[bmin .. bmax]` at any `t ∈ [0, 1]`.
fn swept_cylinder_hits_fixture(
    from: [f32; 3],
    to: [f32; 3],
    radius: f64,
    y_lo_off: f64,
    y_hi_off: f64,
    bmin: [f64; 3],
    bmax: [f64; 3],
) -> Option<f64> {
    let p0 = [from[0] as f64, from[1] as f64, from[2] as f64];
    let d = [
        to[0] as f64 - p0[0],
        to[1] as f64 - p0[1],
        to[2] as f64 - p0[2],
    ];
    // Conservative Minkowski-expanded AABB in XZ and exact vertical overlap interval in Y:
    // cylinder [py + y_lo_off, py + y_hi_off] overlaps [bmin[1], bmax[1]]
    // iff py ∈ [bmin[1] - y_hi_off, bmax[1] - y_lo_off].
    let lo = [bmin[0] - radius, bmin[1] - y_hi_off + 0.1, bmin[2] - radius];
    let hi = [bmax[0] + radius, bmax[1] - y_lo_off - 0.1, bmax[2] + radius];
    let mut tmin = 0.0_f64;
    let mut tmax = 1.0_f64;
    for k in 0..3 {
        if d[k].abs() < 1e-12 {
            if p0[k] < lo[k] || p0[k] > hi[k] {
                return None;
            }
        } else {
            let inv = 1.0 / d[k];
            let mut t1 = (lo[k] - p0[k]) * inv;
            let mut t2 = (hi[k] - p0[k]) * inv;
            if t1 > t2 {
                std::mem::swap(&mut t1, &mut t2);
            }
            tmin = tmin.max(t1);
            tmax = tmax.min(t2);
            if tmin > tmax {
                return None;
            }
        }
    }
    Some(tmin)
}

fn tool_meta_for_op(
    tools: &[CamTool],
    tool_num_opt: Option<u32>,
    op_index: u8,
) -> (f64, f64, f64, f64, ToolType) {
    let fallback_idx = match op_index {
        1 => 0,
        2 => 1,
        3 => 3,
        4 => 2,
        5 => 4,
        _ => 1,
    };
    let tool_opt = tool_num_opt
        .and_then(|tnum| tools.iter().find(|t| t.number == tnum))
        .or_else(|| tools.get(fallback_idx));
    if let Some(t) = tool_opt {
        (
            t.diameter_mm * 0.5,
            t.holder_diameter_mm * 0.5,
            t.stickout_mm,
            t.flute_length_mm,
            t.tool_type,
        )
    } else {
        (5.0, 23.0, 65.0, 30.0, ToolType::EndMill)
    }
}

fn max_allowed_cut_depth_mm(
    op_index: u8,
    tool_dia_mm: f64,
    flute_length_mm: f64,
    tool_type: ToolType,
    config_stepdown_mm: Option<f64>,
) -> f64 {
    let flute = flute_length_mm.max(4.0);
    let dia = tool_dia_mm.max(1.0);
    if tool_type == ToolType::Drill || op_index == 3 {
        return flute + 0.5;
    }
    match (op_index, config_stepdown_mm) {
        (4, Some(ap)) => (dia * 1.25).min(ap + 2.0).min(flute * 0.5).max(2.5),
        (5, Some(ap)) => (dia * 1.25).min(ap + 2.0).min(flute * 0.5).max(3.0),
        (1, Some(ap)) => (ap + 1.5).min(flute * 0.75).max(2.5),
        (2, Some(ap)) => (ap + 2.5).min(flute * 0.75).max(3.5),
        (_, Some(ap)) => (ap + 2.0).min(flute * 0.7).max(3.0),
        (4, None) => (flute * 0.55).min(dia * 2.2).max(4.0),
        (5, None) => (flute * 0.55).min(dia * 2.0).max(4.0),
        (1, None) => (flute * 0.6).clamp(4.0, 12.0),
        _ => (flute * 0.65).min(dia * 2.0).max(4.0),
    }
}

fn sanitize_nc_comment_text(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for c in s.chars() {
        match c {
            '(' | ')' | ';' | '%' | '\r' | '\n' => out.push(' '),
            c if c.is_control() => out.push(' '),
            _ => out.push(c),
        }
    }
    out.split_whitespace().collect::<Vec<_>>().join(" ")
}

/// Counts ray-triangle intersections from `orig` along unit `dir` (`t > 1e-4`) using
/// Möller–Trumbore so blind-hole tapping axes always orient out of the open bore mouth.
fn count_mesh_ray_hits(mesh: &RenderMesh, orig: [f64; 3], dir: [f64; 3]) -> usize {
    let pos = &mesh.positions;
    let idxs = &mesh.indices;
    let mut hits = 0usize;
    for tri in idxs.as_chunks::<3>().0 {
        let (ia, ib, ic) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
        if ia >= pos.len() || ib >= pos.len() || ic >= pos.len() {
            continue;
        }
        let a = [pos[ia][0] as f64, pos[ia][1] as f64, pos[ia][2] as f64];
        let b = [pos[ib][0] as f64, pos[ib][1] as f64, pos[ib][2] as f64];
        let c = [pos[ic][0] as f64, pos[ic][1] as f64, pos[ic][2] as f64];
        let e1 = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let e2 = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
        let h = vec3_cross(dir, e2);
        let det = vec3_dot(e1, h);
        if det.abs() < 1e-10 {
            continue;
        }
        let inv_det = 1.0 / det;
        let s = [orig[0] - a[0], orig[1] - a[1], orig[2] - a[2]];
        let u = inv_det * vec3_dot(s, h);
        if !(0.0..=1.0).contains(&u) {
            continue;
        }
        let q = vec3_cross(s, e1);
        let v = inv_det * vec3_dot(dir, q);
        if v < 0.0 || u + v > 1.0 {
            continue;
        }
        let t = inv_det * vec3_dot(e2, q);
        if t > 1e-4 {
            hits += 1;
        }
    }
    hits
}

/// Orients a thread's unit axis `u` so `+u` points out of the open mouth of a blind bore
/// rather than into the solid back wall (compensating for `canonical_unit` axis canonicalization).
fn orient_tap_axis_toward_opening(
    mesh: &RenderMesh,
    origin: [f64; 3],
    u: [f64; 3],
    depth_mm: f64,
) -> [f64; 3] {
    if mesh.indices.len() < 3 {
        return if u[1] < -0.5 {
            [-u[0], -u[1], -u[2]]
        } else {
            u
        };
    }
    let probe = 0.5 * depth_mm + 0.15;
    let p_pos = [
        origin[0] + u[0] * probe,
        origin[1] + u[1] * probe,
        origin[2] + u[2] * probe,
    ];
    let p_neg = [
        origin[0] - u[0] * probe,
        origin[1] - u[1] * probe,
        origin[2] - u[2] * probe,
    ];
    let neg_u = [-u[0], -u[1], -u[2]];
    let hits_pos = count_mesh_ray_hits(mesh, p_pos, u);
    let hits_neg = count_mesh_ray_hits(mesh, p_neg, neg_u);
    let pos_inside = hits_pos % 2 == 1;
    let neg_inside = hits_neg % 2 == 1;
    if (pos_inside && !neg_inside) || (hits_pos > 0 && hits_neg == 0) {
        neg_u
    } else if (!pos_inside && neg_inside) || (hits_neg > 0 && hits_pos == 0) {
        u
    } else if u[1] < -0.5 {
        // Through-bore open on both ends: prefer +Y top-down 3-axis spindle orientation
        neg_u
    } else {
        u
    }
}

/// Checks machine envelope travel limits (exact convex AABB check), runs a continuous exact
/// swept-capsule 2.5D height-field (64x64 dexel) stock-removal & collision simulation (ZERO
/// max-step cap — handles vertical, diagonal, and arbitrarily long moves without gaps), checks
/// tool-holder clearance against remaining stock, and checks continuous fixture/clamp collisions.
pub fn validate_toolpath_safety(
    segments: &[ToolpathSegment],
    tools: &[CamTool],
    stock_min: [f64; 3],
    stock_max: [f64; 3],
    env: MachineEnvelope,
    fixtures: &[FixtureBox],
) -> CamSafetyReport {
    validate_toolpath_safety_detailed(
        segments, None, None, tools, stock_min, stock_max, env, fixtures, None,
    )
}

#[allow(clippy::too_many_arguments)]
fn validate_toolpath_safety_detailed(
    segments: &[ToolpathSegment],
    seg_tool_nums: Option<&[u32]>,
    seg_axes_mc: Option<&[[f64; 3]]>,
    tools: &[CamTool],
    stock_min: [f64; 3],
    stock_max: [f64; 3],
    env: MachineEnvelope,
    fixtures: &[FixtureBox],
    config_stepdown_mm: Option<f64>,
) -> CamSafetyReport {
    const NX: usize = 64;
    const NZ: usize = 64;
    let span_x = (stock_max[0] - stock_min[0]).max(1.0);
    let span_z = (stock_max[2] - stock_min[2]).max(1.0);
    let dx = span_x / NX as f64;
    let dz = span_z / NZ as f64;
    let mut stock_z = vec![stock_max[1]; NX * NZ];
    let init_vol_mm3: f64 = stock_z
        .iter()
        .map(|&h| (h - stock_min[1]).max(0.0) * dx * dz)
        .sum();

    let mut travel_violations = Vec::new();
    let mut rapid_collisions = Vec::new();
    let mut holder_collisions = Vec::new();
    let mut fixture_collisions = Vec::new();
    let mut unremoved_stock_violations = Vec::new();

    for (idx, seg) in segments.iter().enumerate() {
        // Exact convex AABB machine-envelope check: a line segment lies inside a convex box iff both endpoints do.
        // Reject non-finite (`NaN`/`Inf`) toolpath coordinates explicitly (NaN bypasses `<` / `>` checks!).
        for pt in [seg.from_cad, seg.to_cad] {
            let mc_x = pt[0] as f64;
            let mc_y = -(pt[2] as f64);
            let mc_z = pt[1] as f64;
            if !mc_x.is_finite()
                || !mc_y.is_finite()
                || !mc_z.is_finite()
                || mc_x < env.x_min
                || mc_x > env.x_max
                || mc_y < env.y_min
                || mc_y > env.y_max
                || mc_z < env.z_min
                || mc_z > env.z_max
            {
                if travel_violations.len() < 12 {
                    travel_violations.push(format!(
                        "Seg #{idx}: Verfahrweg überschritten oder nicht-endlich (X={mc_x:.1}, Y={mc_y:.1}, Z={mc_z:.1})"
                    ));
                }
                break;
            }
        }

        let tool_num_opt = seg_tool_nums.and_then(|nums| nums.get(idx).copied());
        let (r_tool, r_holder, stickout, flute_len, tool_type) =
            tool_meta_for_op(tools, tool_num_opt, seg.op_index);
        let axis_mc = seg_axes_mc
            .and_then(|axes| axes.get(idx).copied())
            .unwrap_or([0.0, 0.0, 1.0]);
        let is_tilted_axis = axis_mc[2] < 0.92;
        let max_cut_depth = max_allowed_cut_depth_mm(
            seg.op_index,
            r_tool * 2.0,
            flute_len,
            tool_type,
            config_stepdown_mm,
        );
        // Core engagement radius catches full/heavy unroughed stock beneath the cutter center
        // without false-positiving on thin radial wall finishing slivers (< 0.5 mm) next to vertical bosses.
        let r_core = (r_tool * 0.55).max(0.55 * dx.max(dz)).min(r_tool);

        // Continuous fixture / clamp collision check (both cutter & tool holder cylinders)
        for fix in fixtures {
            if fixture_collisions.len() >= 12 {
                break;
            }
            if let Some(t_hit) = swept_cylinder_hits_fixture(
                seg.from_cad,
                seg.to_cad,
                r_tool,
                0.0,
                stickout,
                fix.min_cad,
                fix.max_cad,
            ) {
                fixture_collisions.push(format!(
                    "Seg #{idx} (t={t_hit:.2}): Werkzeug (Ø{:.1}) kollidiert mit Spannmittel '{}'",
                    r_tool * 2.0,
                    fix.name
                ));
            } else if let Some(t_hit) = swept_cylinder_hits_fixture(
                seg.from_cad,
                seg.to_cad,
                r_holder,
                stickout,
                stickout + 120.0,
                fix.min_cad,
                fix.max_cad,
            ) {
                fixture_collisions.push(format!(
                    "Seg #{idx} (t={t_hit:.2}): Werkzeughalter (Ø{:.0}) kollidiert mit Spannmittel '{}'",
                    r_holder * 2.0,
                    fix.name
                ));
            }
        }

        // Exact continuous swept-capsule height-field stock check & material removal (NO step cap!)
        let ax = seg.from_cad[0] as f64;
        let ay = seg.from_cad[1] as f64;
        let az = seg.from_cad[2] as f64;
        let bx = seg.to_cad[0] as f64;
        let by = seg.to_cad[1] as f64;
        let bz = seg.to_cad[2] as f64;
        let vx = bx - ax;
        let vy = by - ay;
        let vz = bz - az;

        let r_scan = r_tool.max(r_holder);
        let seg_min_x = ax.min(bx) - r_scan;
        let seg_max_x = ax.max(bx) + r_scan;
        let seg_min_z = az.min(bz) - r_scan;
        let seg_max_z = az.max(bz) + r_scan;
        if seg_max_x < stock_min[0]
            || seg_min_x > stock_max[0]
            || seg_max_z < stock_min[2]
            || seg_min_z > stock_max[2]
        {
            continue;
        }

        let ix0 = (((seg_min_x - stock_min[0]) / dx).floor() as isize).clamp(0, (NX - 1) as isize)
            as usize;
        let ix1 = (((seg_max_x - stock_min[0]) / dx).ceil() as isize).clamp(0, (NX - 1) as isize)
            as usize;
        let iz0 = (((seg_min_z - stock_min[2]) / dz).floor() as isize).clamp(0, (NZ - 1) as isize)
            as usize;
        let iz1 = (((seg_max_z - stock_min[2]) / dz).ceil() as isize).clamp(0, (NZ - 1) as isize)
            as usize;

        let mut seg_rapid_hit = false;
        let mut seg_holder_hit = false;
        let mut worst_unremoved: Option<(f64, f64, f64, bool)> = None;

        for ix in ix0..=ix1 {
            let cx = stock_min[0] + (ix as f64 + 0.5) * dx;
            for iz in iz0..=iz1 {
                let cz = stock_min[2] + (iz as f64 + 0.5) * dz;
                let cell = &mut stock_z[ix * NZ + iz];

                if let Some((t0, t1)) = swept_disk_interval(ax, az, vx, vz, cx, cz, r_tool) {
                    let y_min = (ay + vy * t0).min(ay + vy * t1);
                    if seg.rapid {
                        if y_min < *cell - 0.5 && !seg_rapid_hit && rapid_collisions.len() < 12 {
                            rapid_collisions.push(format!(
                                "Seg #{idx} (t={t0:.2}..{t1:.2}): Eilgang G0 (Ø{:.1}) kollidiert mit Restmaterial (Z={y_min:.1} < {:.1})",
                                r_tool * 2.0,
                                *cell
                            ));
                            seg_rapid_hit = true;
                        }
                    } else {
                        // Offline unremoved-stock engagement check against current 2.5D dexel height
                        // before updating `*cell`: blocks finishing/follow-up passes plunging into
                        // massive unroughed stock (e.g. 43 mm finishing without roughing!).
                        if !(is_tilted_axis && (tool_type == ToolType::Drill || seg.op_index == 3))
                            && swept_disk_interval(ax, az, vx, vz, cx, cz, r_core).is_some()
                        {
                            let pre_stock_y = *cell;
                            if tool_type == ToolType::Drill || seg.op_index == 3 {
                                // A vertical drill starting below remaining stock indicates an unroughed
                                // shelf above the hole R-plane; depth > flute_len snaps the drill.
                                let buried_entry = pre_stock_y - ay;
                                let drill_cut = pre_stock_y - y_min;
                                if buried_entry > 2.5 {
                                    if worst_unremoved.is_none_or(|(w, _, _, _)| buried_entry > w) {
                                        worst_unremoved =
                                            Some((buried_entry, pre_stock_y, ay, true));
                                    }
                                } else if drill_cut > max_cut_depth
                                    && worst_unremoved.is_none_or(|(w, _, _, _)| drill_cut > w)
                                {
                                    worst_unremoved = Some((drill_cut, pre_stock_y, y_min, false));
                                }
                            } else {
                                let cut_depth = pre_stock_y - y_min;
                                if cut_depth > max_cut_depth
                                    && worst_unremoved.is_none_or(|(w, _, _, _)| cut_depth > w)
                                {
                                    worst_unremoved = Some((cut_depth, pre_stock_y, y_min, false));
                                }
                            }
                        }
                        if y_min < *cell {
                            *cell = y_min.max(stock_min[1]);
                        }
                    }
                }

                if !seg_holder_hit && holder_collisions.len() < 12 {
                    if let Some((t0, t1)) = swept_disk_interval(ax, az, vx, vz, cx, cz, r_holder) {
                        let holder_y_min = (ay + vy * t0).min(ay + vy * t1) + stickout;
                        if holder_y_min < *cell - 0.25 {
                            holder_collisions.push(format!(
                                "Seg #{idx} (t={t0:.2}..{t1:.2}): Werkzeughalter (Ø{:.0}, Auskragung {:.0}) kollidiert mit Restmaterial (Halter-Z={holder_y_min:.1} < {:.1})",
                                r_holder * 2.0,
                                stickout,
                                *cell
                            ));
                            seg_holder_hit = true;
                        }
                    }
                }
            }
        }

        if let Some((excess_depth, stock_h, cut_z, is_buried_drill)) = worst_unremoved {
            if unremoved_stock_violations.len() < 12 {
                if is_buried_drill {
                    unremoved_stock_violations.push(format!(
                        "Seg #{idx} (OP{}): Unberuecksichtigtes Restmaterial ueber Bohr-Startebene — Werkzeug Ø{:.1} startet bei Z={cut_z:.1} mm unter Rohteil Z={stock_h:.1} mm ({excess_depth:.1} mm ungeschruppt)",
                        seg.op_index,
                        r_tool * 2.0,
                    ));
                } else {
                    unremoved_stock_violations.push(format!(
                        "Seg #{idx} (OP{}): Unberuecksichtigtes Rohteilmaterial (Schlichten/Schnitt ohne Schruppen) — Eingriffstiefe {excess_depth:.1} mm (Rohteil Z={stock_h:.1} mm -> Schnitt Z={cut_z:.1} mm) ueberschreitet Zulaessiges ap_max={max_cut_depth:.1} mm fuer Werkzeug Ø{:.1}",
                        seg.op_index,
                        r_tool * 2.0,
                    ));
                }
            }
        }
    }

    let rem_vol_mm3: f64 = stock_z
        .iter()
        .map(|&h| (h - stock_min[1]).max(0.0) * dx * dz)
        .sum();
    let removed_volume_cm3 = ((init_vol_mm3 - rem_vol_mm3).max(0.0)) / 1000.0;

    CamSafetyReport {
        envelope_checks_passed: travel_violations.is_empty()
            && rapid_collisions.is_empty()
            && holder_collisions.is_empty()
            && fixture_collisions.is_empty()
            && unremoved_stock_violations.is_empty(),
        verification_status: CamVerificationStatus::UnverifiedDraft,
        disclaimer: CAM_DRAFT_DISCLAIMER.to_string(),
        travel_violations,
        rapid_collisions,
        holder_collisions,
        fixture_collisions,
        gouge_warnings: Vec::new(),
        unremoved_stock_violations,
        controller_modal_errors: Vec::new(),
        postprocessor_warnings: Vec::new(),
        nc_syntax_verified_blocks: 0,
        nc_syntax_errors: Vec::new(),
        kinematics_5axis: None,
        tridexel_verification: None,
        removed_volume_cm3,
    }
}

/// Validates controller-specific NC syntax to prevent cross-dialect token leakage.
pub fn validate_postprocessor_output(gcode: &str, post: PostProcessor) -> Vec<String> {
    let mut warnings = Vec::new();
    if !gcode.contains("NICHT MASCHINENGEPRUEFT") {
        warnings.push("Fehlender Sicherheits-Entwurfshinweis im NC-Kopf".into());
    }
    match post {
        PostProcessor::IsoFanuc => {
            if !gcode.contains("G90") || !gcode.contains("M30") {
                warnings.push("ISO/Fanuc: G90 oder M30 fehlt".into());
            }
        }
        PostProcessor::Siemens840D => {
            if !gcode.contains("G54") || !gcode.contains("M30") {
                warnings.push("Siemens 840D: G54 oder M30 fehlt".into());
            }
            if gcode.lines().any(|l| {
                let t = l.trim();
                !t.starts_with(';')
                    && (t.starts_with("G83 ") || t.starts_with("G84 ") || t.starts_with("G74 "))
            }) {
                warnings.push("Siemens 840D: Unkonvertiertes ISO G83/G84/G74 gefunden (erwartet CYCLE83/CYCLE84)".into());
            }
            if gcode.lines().any(|l| {
                let t = l.trim();
                !t.starts_with(';')
                    && (t.starts_with("G53.1") || t.split_whitespace().any(|tok| tok == "G53.1"))
            }) {
                warnings.push(
                    "Siemens 840D: Unkonvertiertes ISO/Fanuc G53.1 gefunden (erwartet CYCLE800)"
                        .into(),
                );
            }
        }
        PostProcessor::HeidenhainTnc => {
            if !gcode.contains("BEGIN PGM ")
                || !gcode.contains("END PGM ")
                || !gcode.contains("BLK FORM 0.1")
            {
                warnings.push("Heidenhain TNC: BEGIN PGM, BLK FORM oder END PGM fehlt".into());
            }
            fn strip_hh_lineno(l: &str) -> &str {
                let trimmed = l.trim();
                match trimmed.split_once(' ') {
                    Some((num, r))
                        if !num.is_empty() && num.chars().all(|c| c.is_ascii_digit()) =>
                    {
                        r.trim()
                    }
                    _ => trimmed,
                }
            }
            if gcode.lines().any(|l| {
                let rest = strip_hh_lineno(l);
                !rest.starts_with(';')
                    && (rest.starts_with("G00 ")
                        || rest.starts_with("G01 ")
                        || rest.starts_with("G43 ")
                        || rest.starts_with("G83 ")
                        || rest.starts_with("G84 ")
                        || rest.starts_with("G74 "))
            }) {
                warnings
                    .push("Heidenhain TNC: ISO G-Code-Zeile im Klartext-Programm gefunden".into());
            }
            if gcode.lines().any(|l| {
                let rest = strip_hh_lineno(l);
                !rest.starts_with(';')
                    && (rest.starts_with("G53.1")
                        || rest.split_whitespace().any(|tok| tok == "G53.1"))
            }) {
                warnings.push(
                    "Heidenhain TNC: ISO/Fanuc G53.1 im Klartext-Programm gefunden (erwartet PLANE SPATIAL)"
                        .into(),
                );
            }
        }
    }
    warnings
}

fn strip_iso_comments(line: &str) -> String {
    let mut out = String::with_capacity(line.len());
    let mut depth = 0usize;
    for c in line.chars() {
        match c {
            '(' => depth += 1,
            ')' => {
                depth = depth.saturating_sub(1);
                out.push(' ');
            }
            ';' if depth == 0 => break,
            _ if depth == 0 => out.push(c),
            _ => {}
        }
    }
    out
}

fn strip_optional_block_prefix(code: &str) -> &str {
    let trimmed = code.trim();
    if let Some((first, rest)) = trimmed.split_once(char::is_whitespace) {
        if !first.is_empty() && first.chars().all(|c| c.is_ascii_digit()) {
            return rest.trim_start();
        }
        if let Some(digits) = first.strip_prefix(['N', 'n']) {
            if !digits.is_empty() && digits.chars().all(|c| c.is_ascii_digit()) {
                return rest.trim_start();
            }
        }
    }
    trimmed
}

fn parse_prefixed_u32(tok: &str, prefix: char) -> Option<u32> {
    let rest = tok.strip_prefix(prefix)?;
    if !rest.is_empty() && rest.chars().all(|c| c.is_ascii_digit()) {
        rest.parse::<u32>().ok()
    } else {
        None
    }
}

fn parse_prefixed_f64(tok: &str, prefix: char) -> Option<f64> {
    let rest = tok.strip_prefix(prefix)?;
    if rest.is_empty() {
        return None;
    }
    rest.parse::<f64>().ok().filter(|v| v.is_finite())
}

fn is_g_code(tok: &str, code: u32) -> bool {
    parse_prefixed_u32(tok, 'G') == Some(code)
}

fn is_m_code(tok: &str, code: u32) -> bool {
    parse_prefixed_u32(tok, 'M') == Some(code)
}

/// Block-by-block controller-specific modal-state & tool-change transition validator.
///
/// Official controller references enforced by this offline validator:
/// - **ISO / Fanuc (`PostProcessor::IsoFanuc`)**:
///   *ISO 6983-1 (DIN 66025) & FANUC Series 0i-MF Plus / Series 31i-B5 Operator's Manual*:
///   Safety startup block (`G90 G17 G40 G49 G80 G94 G97` — linear feed per minute `G94` [Group 05]
///   and constant spindle speed RPM `G97` [CSS cancel], rejecting missing `G94`/`G97`, same-group
///   modal conflicts, or active `G95`/`G93`/`G96` modes in milling); prior to `M06` active canned
///   cycles (`G80`), cutter radius compensation (`G40`), spindle (`M05`), coolant (`M09` whenever
///   `M07`/`M08` is active), tool length compensation (`G49`), tilted working plane (`G69`), and
///   safe retract must be established; after `Tn M06`, `G43 Hn` with matching register `H == T`
///   plus spindle (`M03`/`M04` + `S > 0`), feed (`F > 0`), and active `G94`/`G97` must be in effect
///   before any cutting (`G01`/`G02`/`G03`) or canned cycle; no uncancelled canned cycle, running
///   spindle (`M05`), active coolant (`M09`), cutter comp (`G40`), or tilted plane (`G69`) before
///   program end `M30`/`M02`.
/// - **Siemens SINUMERIK 840D sl (`PostProcessor::Siemens840D`)**:
///   *Siemens SINUMERIK 840D sl / 828D Programming Manual Fundamentals & Cycles*:
///   Safety header (`G90 G17 G40 G54` + G-Group 15 linear mm/min feedrate & constant RPM via `G94`
///   or `G971`, rejecting missing `G94`/`G971`, same-block G-Group 15 conflicts such as `G94 G97`,
///   and unintended `G95`/`G93`/`G96`/`G961`/`G962`/`G97` CSS/revolutional-feed modes in milling);
///   zero ISO-only token leakage (`G43`/`G49`/`G80`/`G83`/`G84`/`G74`/`G53.1`/`G68.2`/`G69`);
///   prior to `T... M6`, safe retract, `M5`, `M9` (whenever `M7`/`M8` is active), `G40`, active
///   `MCALL` cycle cancellation, and `CYCLE800()` swivel reset; after `T... M6`, cutting-edge
///   selection (`D1`+) and spindle (`S > 0` + `M3`/`M4`) active before cuts/cycles; program end
///   `M30`/`M02` with `M5`, `M9`, `G40`, `MCALL` cancel, and `CYCLE800()` reset.
/// - **Heidenhain TNC Klartext (`PostProcessor::HeidenhainTnc`)**:
///   *HEIDENHAIN TNC 640 User's Manual Conversational Programming*:
///   `BEGIN PGM ... MM`, `BLK FORM 0.1` + `BLK FORM 0.2`, zero ISO G-code leaks (`G00`–`G03`/
///   `G43`/`G49`/`G80`–`G84`/`G74`/`G53.1`/`G68.2`/`G69`/`G93`–`G97`); before any `TOOL CALL`,
///   mandatory `M5`, `M9` (whenever `M7`/`M8`/`M13`/`M14` coolant is active), `R0` radius-comp
///   cancel, safe retract (`L Z... R0 FMAX M91` or `M140 MB MAX`), and `PLANE RESET` when tilted;
///   `TOOL CALL n Z S...` (`S > 0`) + spindle `M3`/`M4`/`M13`/`M14` before any cutting `L ... F...`
///   or `CYCL CALL`/`M99`; `CYCL CALL`/`M99` only after a valid machining `CYCL DEF`; program end
///   `M30` + `END PGM` with `M5`, `M9`, `R0`, and `PLANE RESET`.
pub fn validate_controller_modal_states(gcode: &str, post: PostProcessor) -> Vec<String> {
    match post {
        PostProcessor::IsoFanuc => validate_iso_fanuc_modal_states(gcode),
        PostProcessor::Siemens840D => validate_siemens_840d_modal_states(gcode),
        PostProcessor::HeidenhainTnc => validate_heidenhain_tnc_modal_states(gcode),
    }
}

fn push_modal_err(errors: &mut Vec<String>, msg: String) {
    if errors.len() < 24 && !errors.contains(&msg) {
        errors.push(msg);
    }
}

fn validate_iso_fanuc_modal_states(gcode: &str) -> Vec<String> {
    let mut errors = Vec::new();
    let mut seen_g90 = false;
    let mut seen_g17 = false;
    let mut seen_g40 = false;
    let mut seen_g49 = false;
    let mut seen_g80 = false;
    let mut feed_mode: Option<u32> = None;
    let mut spindle_speed_mode: Option<u32> = None;
    let mut header_checked = false;

    let mut staged_tool: Option<u32> = None;
    let mut active_tool: Option<u32> = None;
    let mut g43_active_h: Option<u32> = None;
    let mut cutter_comp_active = false;
    let mut canned_cycle_active: Option<String> = None;
    let mut canned_return_mode: Option<u32> = None;
    let mut tilted_plane_active = false;
    let mut spindle_on = false;
    let mut coolant_on = false;
    let mut spindle_rpm = 0.0_f64;
    let mut modal_feed = 0.0_f64;
    let mut at_safe_retract = true;
    let mut seen_program_end = false;

    for (idx, raw) in gcode.lines().enumerate() {
        let lineno = idx + 1;
        let stripped = strip_iso_comments(raw);
        let body = strip_optional_block_prefix(&stripped);
        if body.is_empty() || body == "%" || body.starts_with('O') {
            continue;
        }
        let upper = body.to_ascii_uppercase();
        let toks: Vec<&str> = upper.split_whitespace().collect();
        if toks.is_empty() {
            continue;
        }

        let has_g90 = toks.iter().any(|t| is_g_code(t, 90));
        let has_g17 = toks.iter().any(|t| is_g_code(t, 17));
        let has_g40 = toks.iter().any(|t| is_g_code(t, 40));
        let has_g41_42 = toks.iter().any(|t| is_g_code(t, 41) || is_g_code(t, 42));
        let has_g43 = toks.iter().any(|t| is_g_code(t, 43));
        let has_g49 = toks.iter().any(|t| is_g_code(t, 49));
        let has_g80 = toks.iter().any(|t| is_g_code(t, 80));
        let has_g93 = toks.iter().any(|t| is_g_code(t, 93));
        let has_g94 = toks.iter().any(|t| is_g_code(t, 94));
        let has_g95 = toks.iter().any(|t| is_g_code(t, 95));
        let has_g96 = toks.iter().any(|t| is_g_code(t, 96));
        let has_g97 = toks.iter().any(|t| is_g_code(t, 97));
        let has_g98 = toks.iter().any(|t| is_g_code(t, 98));
        let has_g99 = toks.iter().any(|t| is_g_code(t, 99));
        let has_g68_2 = toks.contains(&"G68.2");
        let has_g69 = toks.iter().any(|t| is_g_code(t, 69));
        let has_g00 = toks.iter().any(|t| is_g_code(t, 0));
        let has_g01_02_03 = toks
            .iter()
            .any(|t| is_g_code(t, 1) || is_g_code(t, 2) || is_g_code(t, 3));
        let has_g28_g53 = toks.iter().any(|t| is_g_code(t, 28) || is_g_code(t, 53));
        let canned_tok = toks.iter().copied().find(|t| {
            is_g_code(t, 73)
                || is_g_code(t, 74)
                || is_g_code(t, 76)
                || is_g_code(t, 81)
                || is_g_code(t, 82)
                || is_g_code(t, 83)
                || is_g_code(t, 84)
                || is_g_code(t, 85)
                || is_g_code(t, 86)
                || is_g_code(t, 87)
                || is_g_code(t, 88)
                || is_g_code(t, 89)
        });
        let has_m06 = toks.iter().any(|t| is_m_code(t, 6));
        let has_m05 = toks.iter().any(|t| is_m_code(t, 5));
        let has_m03_04 = toks.iter().any(|t| is_m_code(t, 3) || is_m_code(t, 4));
        let has_m07_08 = toks.iter().any(|t| is_m_code(t, 7) || is_m_code(t, 8));
        let has_m09 = toks.iter().any(|t| is_m_code(t, 9));
        let has_m30_02 = toks.iter().any(|t| is_m_code(t, 30) || is_m_code(t, 2));
        let line_t = toks.iter().find_map(|t| parse_prefixed_u32(t, 'T'));
        let line_h = toks.iter().find_map(|t| parse_prefixed_u32(t, 'H'));
        let line_s = toks.iter().find_map(|t| parse_prefixed_f64(t, 'S'));
        let line_f = toks.iter().find_map(|t| parse_prefixed_f64(t, 'F'));
        let has_z = toks.iter().any(|t| parse_prefixed_f64(t, 'Z').is_some());

        if has_g90 {
            seen_g90 = true;
        }
        if has_g17 {
            seen_g17 = true;
        }
        if has_g40 {
            seen_g40 = true;
            cutter_comp_active = false;
        }
        if has_g49 {
            seen_g49 = true;
            g43_active_h = None;
        }
        if has_g80 {
            seen_g80 = true;
            canned_cycle_active = None;
        }
        if usize::from(has_g93) + usize::from(has_g94) + usize::from(has_g95) > 1 {
            push_modal_err(
                &mut errors,
                format!(
                    "ISO/Fanuc Zeile {lineno}: Widerspruechliche Vorschubmodi (G93/G94/G95) im selben Satz (Ref: ISO 6983-1 / FANUC 0i-MF Plus)"
                ),
            );
        }
        if has_g95 {
            feed_mode = Some(95);
            push_modal_err(
                &mut errors,
                format!(
                    "ISO/Fanuc Zeile {lineno}: Umdrehungsvorschub G95 im Fraesbetrieb unzulaessig (erwartet G94 Vorschub pro Minute, Ref: ISO 6983-1 / FANUC 0i-MF Plus)"
                ),
            );
        } else if has_g93 {
            feed_mode = Some(93);
            push_modal_err(
                &mut errors,
                format!(
                    "ISO/Fanuc Zeile {lineno}: Inverszeit-Vorschub G93 im Fraesbetrieb unzulaessig (erwartet G94 Vorschub pro Minute, Ref: ISO 6983-1 / FANUC 0i-MF Plus)"
                ),
            );
        } else if has_g94 {
            feed_mode = Some(94);
        }
        if has_g96 && has_g97 {
            push_modal_err(
                &mut errors,
                format!(
                    "ISO/Fanuc Zeile {lineno}: Widerspruechliche Drehzahlmodi (G96/G97) im selben Satz (Ref: ISO 6983-1 / FANUC 0i-MF Plus)"
                ),
            );
        }
        if has_g96 {
            spindle_speed_mode = Some(96);
            push_modal_err(
                &mut errors,
                format!(
                    "ISO/Fanuc Zeile {lineno}: Konstante Schnittgeschwindigkeit G96 (CSS) im Fraesbetrieb unzulaessig (erwartet G97 konstante Drehzahl 1/min, Ref: ISO 6983-1 / FANUC 0i-MF Plus)"
                ),
            );
        } else if has_g97 {
            spindle_speed_mode = Some(97);
        }
        if has_g98 && has_g99 {
            push_modal_err(
                &mut errors,
                format!(
                    "ISO/Fanuc Zeile {lineno}: Widerspruechliche Zyklus-Rueckzugsebenen G98 und G99 im selben Satz (Ref: ISO 6983-1 / FANUC 0i-MF Plus / 31i-B5)"
                ),
            );
        } else if has_g98 {
            canned_return_mode = Some(98);
        } else if has_g99 {
            canned_return_mode = Some(99);
        }
        if has_m05 {
            spindle_on = false;
        }
        if has_m09 {
            coolant_on = false;
        }
        if has_g69 {
            tilted_plane_active = false;
        }

        if !header_checked && (has_m06 || has_g00 || has_g01_02_03 || canned_tok.is_some()) {
            header_checked = true;
            let mut missing = Vec::new();
            if !seen_g90 {
                missing.push("G90");
            }
            if !seen_g17 {
                missing.push("G17");
            }
            if !seen_g40 {
                missing.push("G40");
            }
            if !seen_g49 {
                missing.push("G49");
            }
            if !seen_g80 {
                missing.push("G80");
            }
            if feed_mode != Some(94) {
                missing.push("G94");
            }
            if spindle_speed_mode != Some(97) {
                missing.push("G97");
            }
            if !missing.is_empty() {
                push_modal_err(
                    &mut errors,
                    format!(
                        "ISO/Fanuc Zeile {lineno}: Unvollstaendiger Safety-Header vor erstem Werkzeugwechsel/Verfahrsatz — fehlend: {} (Ref: ISO 6983-1 / FANUC 0i-MF Plus)",
                        missing.join(", ")
                    ),
                );
            }
        }

        if has_m06 {
            if let Some(ref cyc) = canned_cycle_active {
                push_modal_err(
                    &mut errors,
                    format!(
                        "ISO/Fanuc Zeile {lineno}: Aktiver Bohrzyklus {cyc} vor M06 nicht mit G80 abgebrochen"
                    ),
                );
            }
            if cutter_comp_active {
                push_modal_err(
                    &mut errors,
                    format!(
                        "ISO/Fanuc Zeile {lineno}: Radiuskompensation (G41/G42) vor M06 nicht mit G40 abgebrochen"
                    ),
                );
            }
            if spindle_on || has_m03_04 {
                push_modal_err(
                    &mut errors,
                    format!(
                        "ISO/Fanuc Zeile {lineno}: Spindel laeuft noch vor M06 (fehlendes M05 vor Werkzeugwechsel)"
                    ),
                );
            }
            if coolant_on || has_m07_08 {
                push_modal_err(
                    &mut errors,
                    format!(
                        "ISO/Fanuc Zeile {lineno}: Kuehlmittel (M07/M08) laeuft noch vor M06 (fehlendes M09 vor Werkzeugwechsel)"
                    ),
                );
            }
            if feed_mode != Some(94) {
                push_modal_err(
                    &mut errors,
                    format!(
                        "ISO/Fanuc Zeile {lineno}: Vorschubmodus G94 (mm/min) vor M06 nicht aktiv (Ref: ISO 6983-1 / FANUC 0i-MF Plus)"
                    ),
                );
            }
            if spindle_speed_mode != Some(97) {
                push_modal_err(
                    &mut errors,
                    format!(
                        "ISO/Fanuc Zeile {lineno}: Drehzahlmodus G97 (konstante Drehzahl 1/min) vor M06 nicht aktiv (Ref: ISO 6983-1 / FANUC 0i-MF Plus)"
                    ),
                );
            }
            if let Some(h) = g43_active_h {
                push_modal_err(
                    &mut errors,
                    format!(
                        "ISO/Fanuc Zeile {lineno}: Werkzeuglaengenkompensation G43 H{h:02} vor M06 nicht mit G49 abgewaehlt"
                    ),
                );
            }
            if tilted_plane_active {
                push_modal_err(
                    &mut errors,
                    format!(
                        "ISO/Fanuc Zeile {lineno}: Schwenkebene G68.2 vor M06 nicht mit G69 zurueckgesetzt"
                    ),
                );
            }
            if active_tool.is_some() && !at_safe_retract {
                push_modal_err(
                    &mut errors,
                    format!(
                        "ISO/Fanuc Zeile {lineno}: Fehlender sicherer Z-Rueckzug vor Werkzeugwechsel M06"
                    ),
                );
            }
            let next_t = line_t.or(staged_tool);
            if next_t.is_none() {
                push_modal_err(
                    &mut errors,
                    format!("ISO/Fanuc Zeile {lineno}: M06 ohne gueltige Werkzeugnummer Tn"),
                );
            }
            active_tool = next_t;
            staged_tool = None;
            g43_active_h = None;
            canned_return_mode = None;
            spindle_on = false;
            coolant_on = false;
            at_safe_retract = true;
            continue;
        }

        if let Some(t) = line_t {
            staged_tool = Some(t);
        }
        if let Some(s) = line_s {
            spindle_rpm = s;
        }
        if let Some(f) = line_f {
            modal_feed = f;
        }
        if has_m03_04 {
            spindle_on = true;
        }
        if has_m07_08 {
            coolant_on = true;
        }
        if has_g41_42 {
            cutter_comp_active = true;
        }
        if has_g68_2 {
            tilted_plane_active = true;
        }

        if has_g43 {
            match (line_h, active_tool) {
                (None, _) => push_modal_err(
                    &mut errors,
                    format!(
                        "ISO/Fanuc Zeile {lineno}: G43 ohne H-Laengenkorrekturregister"
                    ),
                ),
                (Some(0), _) => push_modal_err(
                    &mut errors,
                    format!(
                        "ISO/Fanuc Zeile {lineno}: G43 H00 ist keine gueltige aktive Werkzeuglaengenkorrektur"
                    ),
                ),
                (Some(h), Some(t)) if h != t => {
                    push_modal_err(
                        &mut errors,
                        format!(
                            "ISO/Fanuc Zeile {lineno}: G43 H{h:02} passt nicht zu aktivem Werkzeug T{t:02} (H != T)"
                        ),
                    );
                    g43_active_h = Some(h);
                }
                (Some(h), _) => {
                    g43_active_h = Some(h);
                }
            }
            if has_z {
                at_safe_retract = true;
            }
        }

        if has_g00 {
            if let Some(ref cyc) = canned_cycle_active {
                push_modal_err(
                    &mut errors,
                    format!(
                        "ISO/Fanuc Zeile {lineno}: Aktiver Zyklus {cyc} vor Eilgang G00 nicht mit G80 beendet"
                    ),
                );
            }
            if has_z || has_g28_g53 {
                at_safe_retract = true;
            }
        } else if has_g28_g53 && has_z {
            at_safe_retract = true;
        }

        if has_g01_02_03 || canned_tok.is_some() {
            if has_g01_02_03 {
                if let Some(ref cyc) = canned_cycle_active {
                    push_modal_err(
                        &mut errors,
                        format!(
                            "ISO/Fanuc Zeile {lineno}: Aktiver Zyklus {cyc} vor Schneidbewegung nicht mit G80 beendet"
                        ),
                    );
                }
            }
            if active_tool.is_none() {
                push_modal_err(
                    &mut errors,
                    format!(
                        "ISO/Fanuc Zeile {lineno}: Schneid-/Zyklussatz ohne vorherigen Werkzeugwechsel Tn M06"
                    ),
                );
            } else if g43_active_h != active_tool {
                push_modal_err(
                    &mut errors,
                    format!(
                        "ISO/Fanuc Zeile {lineno}: Fehlende passende G43 H-Werkzeuglaengenkompensation fuer T{:02} vor Schneid-/Zyklussatz",
                        active_tool.unwrap_or(0)
                    ),
                );
            }
            if !spindle_on || spindle_rpm <= 0.0 {
                push_modal_err(
                    &mut errors,
                    format!(
                        "ISO/Fanuc Zeile {lineno}: Spindel (M03/M04 mit S > 0) vor Schneid-/Zyklussatz nicht aktiv"
                    ),
                );
            }
            if modal_feed <= 0.0 {
                push_modal_err(
                    &mut errors,
                    format!(
                        "ISO/Fanuc Zeile {lineno}: Vorschub (F > 0) vor Schneid-/Zyklussatz nicht aktiv"
                    ),
                );
            }
            if feed_mode != Some(94) {
                push_modal_err(
                    &mut errors,
                    format!(
                        "ISO/Fanuc Zeile {lineno}: Vorschubmodus G94 (mm/min) vor Schneid-/Zyklussatz nicht aktiv (Ref: ISO 6983-1 / FANUC 0i-MF Plus)"
                    ),
                );
            }
            if spindle_speed_mode != Some(97) {
                push_modal_err(
                    &mut errors,
                    format!(
                        "ISO/Fanuc Zeile {lineno}: Drehzahlmodus G97 (konstante Drehzahl 1/min) vor Schneid-/Zyklussatz nicht aktiv (Ref: ISO 6983-1 / FANUC 0i-MF Plus)"
                    ),
                );
            }
            if let Some(cyc) = canned_tok {
                if canned_return_mode.is_none() {
                    push_modal_err(
                        &mut errors,
                        format!(
                            "ISO/Fanuc Zeile {lineno}: Bohrzyklus {cyc} ohne aktiven Rueckzugsebenen-Modus G98 (Ausgangsebene) oder G99 (R-Ebene) (Ref: ISO 6983-1 / FANUC 0i-MF Plus / 31i-B5)"
                        ),
                    );
                }
                canned_cycle_active = Some(cyc.to_string());
            }
            at_safe_retract = false;
        }

        if has_m30_02 {
            seen_program_end = true;
            if let Some(ref cyc) = canned_cycle_active {
                push_modal_err(
                    &mut errors,
                    format!(
                        "ISO/Fanuc Zeile {lineno}: Aktiver Zyklus {cyc} vor Programmende M30 nicht mit G80 beendet"
                    ),
                );
            }
            if tilted_plane_active {
                push_modal_err(
                    &mut errors,
                    format!(
                        "ISO/Fanuc Zeile {lineno}: Schwenkebene G68.2 vor M30 nicht mit G69 zurueckgesetzt"
                    ),
                );
            }
            if spindle_on {
                push_modal_err(
                    &mut errors,
                    format!("ISO/Fanuc Zeile {lineno}: Spindel vor M30 nicht mit M05 gestoppt"),
                );
            }
            if coolant_on {
                push_modal_err(
                    &mut errors,
                    format!(
                        "ISO/Fanuc Zeile {lineno}: Kuehlmittel (M07/M08) vor M30 nicht mit M09 abgeschaltet"
                    ),
                );
            }
            if cutter_comp_active {
                push_modal_err(
                    &mut errors,
                    format!(
                        "ISO/Fanuc Zeile {lineno}: Radiuskompensation vor M30 nicht mit G40 aufgehoben"
                    ),
                );
            }
        }
    }

    if !seen_program_end {
        push_modal_err(
            &mut errors,
            "ISO/Fanuc: Programmende M30 (oder M02) fehlt".into(),
        );
    }
    errors
}

fn validate_siemens_840d_modal_states(gcode: &str) -> Vec<String> {
    let mut errors = Vec::new();
    let mut seen_g90 = false;
    let mut seen_g17 = false;
    let mut seen_g40 = false;
    let mut seen_g54 = false;
    let mut feed_mode: Option<u32> = None;
    let mut header_checked = false;

    let mut staged_tool: Option<String> = None;
    let mut active_tool: Option<String> = None;
    let mut active_d: Option<u32> = None;
    let mut cutter_comp_active = false;
    let mut mcall_active = false;
    let mut cycle800_active = false;
    let mut spindle_on = false;
    let mut coolant_on = false;
    let mut spindle_rpm = 0.0_f64;
    let mut modal_feed = 0.0_f64;
    let mut at_safe_retract = true;
    let mut seen_program_end = false;

    for (idx, raw) in gcode.lines().enumerate() {
        let lineno = idx + 1;
        // Siemens SINUMERIK 840D comments start with `;`; `(...)` holds CYCLE800/CYCLE83/CYCLE84 parameters.
        let stripped = raw.split(';').next().unwrap_or("");
        let body = strip_optional_block_prefix(stripped);
        if body.is_empty() {
            continue;
        }
        let upper = body.to_ascii_uppercase();
        let toks: Vec<&str> = upper.split_whitespace().collect();
        if toks.is_empty() {
            continue;
        }

        // Reject ISO-dialect tokens leaked into native SINUMERIK 840D sl programs
        for tok in &toks {
            if is_g_code(tok, 43)
                || is_g_code(tok, 49)
                || is_g_code(tok, 80)
                || is_g_code(tok, 83)
                || is_g_code(tok, 84)
                || is_g_code(tok, 74)
                || *tok == "G53.1"
                || *tok == "G68.2"
                || is_g_code(tok, 69)
            {
                push_modal_err(
                    &mut errors,
                    format!(
                        "Siemens 840D Zeile {lineno}: ISO-Befehl '{tok}' im SINUMERIK-840D-Programm unzulaessig (erwartet D1/D0, MCALL, CYCLE83/84, CYCLE800)"
                    ),
                );
            }
        }

        let has_g90 = toks.iter().any(|t| is_g_code(t, 90));
        let has_g17 = toks.iter().any(|t| is_g_code(t, 17));
        let has_g40 = toks.iter().any(|t| is_g_code(t, 40));
        let has_g54 = toks.iter().any(|t| is_g_code(t, 54));
        let has_g41_42 = toks.iter().any(|t| is_g_code(t, 41) || is_g_code(t, 42));
        let has_g93 = toks.iter().any(|t| is_g_code(t, 93));
        let has_g94 = toks.iter().any(|t| is_g_code(t, 94));
        let has_g95 = toks.iter().any(|t| is_g_code(t, 95));
        let has_g96 = toks.iter().any(|t| is_g_code(t, 96));
        let has_g961_962 = toks.iter().any(|t| is_g_code(t, 961) || is_g_code(t, 962));
        let has_g97 = toks.iter().any(|t| is_g_code(t, 97));
        let has_g971 = toks.iter().any(|t| is_g_code(t, 971));
        let has_g972_973 = toks.iter().any(|t| is_g_code(t, 972) || is_g_code(t, 973));
        let has_g00 = toks.iter().any(|t| is_g_code(t, 0));
        let has_g01_02_03 = toks
            .iter()
            .any(|t| is_g_code(t, 1) || is_g_code(t, 2) || is_g_code(t, 3));
        let has_m06 = toks.iter().any(|t| is_m_code(t, 6));
        let has_m05 = toks.iter().any(|t| is_m_code(t, 5));
        let has_m03_04 = toks.iter().any(|t| is_m_code(t, 3) || is_m_code(t, 4));
        let has_m07_08 = toks.iter().any(|t| is_m_code(t, 7) || is_m_code(t, 8));
        let has_m09 = toks.iter().any(|t| is_m_code(t, 9));
        let has_m30_02 = toks.iter().any(|t| is_m_code(t, 30) || is_m_code(t, 2));
        let line_t = toks.iter().find_map(|t| {
            if let Some(rest) = t.strip_prefix("T=") {
                if !rest.is_empty() {
                    return Some((*t).to_string());
                }
            }
            parse_prefixed_u32(t, 'T').map(|n| format!("T{n}"))
        });
        let line_d = toks.iter().find_map(|t| parse_prefixed_u32(t, 'D'));
        let line_s = toks.iter().find_map(|t| parse_prefixed_f64(t, 'S'));
        let line_f = toks.iter().find_map(|t| parse_prefixed_f64(t, 'F'));
        let has_z = toks.iter().any(|t| parse_prefixed_f64(t, 'Z').is_some())
            || upper.contains("SUPA")
            || upper.contains("G53");
        let is_cycle800 = upper.contains("CYCLE800(");
        let is_cycle800_reset = upper.contains("CYCLE800()");
        let is_mcall_cancel = upper == "MCALL";
        let is_mcall_start = upper.starts_with("MCALL ") && toks.len() >= 2;
        let is_cycle_cut = upper.contains("CYCLE81(")
            || upper.contains("CYCLE82(")
            || upper.contains("CYCLE83(")
            || upper.contains("CYCLE84(");
        let is_cycle84 = upper.contains("CYCLE84(");

        if has_g90 {
            seen_g90 = true;
        }
        if has_g17 {
            seen_g17 = true;
        }
        if has_g40 {
            seen_g40 = true;
            cutter_comp_active = false;
        }
        if has_g54 {
            seen_g54 = true;
        }
        let g15_count = usize::from(has_g93)
            + usize::from(has_g94)
            + usize::from(has_g95)
            + usize::from(has_g96)
            + usize::from(has_g961_962)
            + usize::from(has_g97)
            + usize::from(has_g971)
            + usize::from(has_g972_973);
        if g15_count > 1 {
            push_modal_err(
                &mut errors,
                format!(
                    "Siemens 840D Zeile {lineno}: G-Gruppe-15-Konflikt (mehrere Vorschub-/Schnittgeschwindigkeitsbefehle wie G94/G95/G96/G97/G971 im selben Satz; Ref: SINUMERIK 840D sl Programming Manual)"
                ),
            );
        }
        if has_g96 || has_g961_962 {
            feed_mode = Some(96);
            push_modal_err(
                &mut errors,
                format!(
                    "Siemens 840D Zeile {lineno}: Konstante Schnittgeschwindigkeit G96/G961/G962 im Fraesbetrieb unzulaessig (erwartet G94 oder G971, Ref: SINUMERIK 840D sl Programming Manual)"
                ),
            );
        } else if has_g95 || has_g93 {
            feed_mode = Some(if has_g95 { 95 } else { 93 });
            push_modal_err(
                &mut errors,
                format!(
                    "Siemens 840D Zeile {lineno}: Vorschubmodus G95/G93 im Fraesbetrieb unzulaessig (erwartet G94 mm/min, Ref: SINUMERIK 840D sl Programming Manual)"
                ),
            );
        } else if has_g97 || has_g972_973 {
            feed_mode = Some(97);
            push_modal_err(
                &mut errors,
                format!(
                    "Siemens 840D Zeile {lineno}: G97 aktiviert in SINUMERIK G-Gruppe 15 Umdrehungsvorschub (wie G95) — im Fraesbetrieb G94 oder G971 (Linearvorschub mm/min + konstante Drehzahl) verwenden (Ref: SINUMERIK 840D sl Programming Manual)"
                ),
            );
        } else if has_g94 {
            feed_mode = Some(94);
        } else if has_g971 {
            feed_mode = Some(971);
        }
        if has_m05 {
            spindle_on = false;
        }
        if has_m09 {
            coolant_on = false;
        }
        if is_mcall_cancel {
            mcall_active = false;
            continue;
        }
        if is_cycle800_reset {
            cycle800_active = false;
            continue;
        }
        if is_cycle800 {
            cycle800_active = true;
            continue;
        }

        if !header_checked && (has_m06 || has_g00 || has_g01_02_03 || is_cycle_cut) {
            header_checked = true;
            let mut missing = Vec::new();
            if !seen_g90 {
                missing.push("G90");
            }
            if !seen_g17 {
                missing.push("G17");
            }
            if !seen_g40 {
                missing.push("G40");
            }
            if !seen_g54 {
                missing.push("G54");
            }
            if !matches!(feed_mode, Some(94 | 971)) {
                missing.push("G94");
            }
            if !missing.is_empty() {
                push_modal_err(
                    &mut errors,
                    format!(
                        "Siemens 840D Zeile {lineno}: Unvollstaendiger Safety-Header vor erstem Werkzeugwechsel/Verfahrsatz — fehlend: {} (Ref: SINUMERIK 840D sl Programming Manual)",
                        missing.join(", ")
                    ),
                );
            }
        }

        if let Some(d) = line_d {
            active_d = if d == 0 { None } else { Some(d) };
        }

        if has_m06 {
            if spindle_on || has_m03_04 {
                push_modal_err(
                    &mut errors,
                    format!(
                        "Siemens 840D Zeile {lineno}: Spindel laeuft noch vor Werkzeugwechsel M6 (fehlendes M5)"
                    ),
                );
            }
            if coolant_on || has_m07_08 {
                push_modal_err(
                    &mut errors,
                    format!(
                        "Siemens 840D Zeile {lineno}: Kuehlmittel (M7/M8) laeuft noch vor Werkzeugwechsel M6 (fehlendes M9)"
                    ),
                );
            }
            if !matches!(feed_mode, Some(94 | 971)) {
                push_modal_err(
                    &mut errors,
                    format!(
                        "Siemens 840D Zeile {lineno}: Linearvorschub G94/G971 (mm/min, konstante Drehzahl) vor M6 nicht aktiv (Ref: SINUMERIK 840D sl Programming Manual)"
                    ),
                );
            }
            if cutter_comp_active {
                push_modal_err(
                    &mut errors,
                    format!(
                        "Siemens 840D Zeile {lineno}: Radiuskompensation (G41/G42) vor M6 nicht mit G40 abgebrochen"
                    ),
                );
            }
            if mcall_active {
                push_modal_err(
                    &mut errors,
                    format!(
                        "Siemens 840D Zeile {lineno}: Modaler MCALL-Zyklus vor M6 nicht mit MCALL beendet"
                    ),
                );
            }
            if cycle800_active {
                push_modal_err(
                    &mut errors,
                    format!(
                        "Siemens 840D Zeile {lineno}: Schwenkebene CYCLE800 vor M6 nicht mit CYCLE800() zurueckgesetzt"
                    ),
                );
            }
            if active_tool.is_some() && !at_safe_retract {
                push_modal_err(
                    &mut errors,
                    format!(
                        "Siemens 840D Zeile {lineno}: Fehlender sicherer Z-Rueckzug vor Werkzeugwechsel M6"
                    ),
                );
            }
            let next_t = line_t.or(staged_tool);
            if next_t.is_none() {
                push_modal_err(
                    &mut errors,
                    format!("Siemens 840D Zeile {lineno}: M6 ohne gueltiges Werkzeug T..."),
                );
            }
            active_tool = next_t;
            staged_tool = None;
            active_d = None;
            spindle_on = false;
            coolant_on = false;
            at_safe_retract = true;
            continue;
        }

        if let Some(t) = line_t {
            staged_tool = Some(t);
        }
        if let Some(s) = line_s {
            spindle_rpm = s;
        }
        if let Some(f) = line_f {
            modal_feed = f;
        }
        if has_m03_04 {
            spindle_on = true;
        }
        if has_m07_08 {
            coolant_on = true;
        }
        if has_g41_42 {
            cutter_comp_active = true;
        }
        if is_mcall_start {
            mcall_active = true;
        }

        if has_g00 && has_z {
            at_safe_retract = true;
        }

        if has_g01_02_03 || is_cycle_cut {
            if active_tool.is_none() {
                push_modal_err(
                    &mut errors,
                    format!(
                        "Siemens 840D Zeile {lineno}: Schneid-/Zyklussatz ohne vorheriges T... M6"
                    ),
                );
            }
            if active_d.is_none() {
                push_modal_err(
                    &mut errors,
                    format!(
                        "Siemens 840D Zeile {lineno}: Schneidenkorrektur D1 nach T... M6 fehlt vor Schneid-/Zyklussatz"
                    ),
                );
            }
            if !spindle_on || spindle_rpm <= 0.0 {
                push_modal_err(
                    &mut errors,
                    format!(
                        "Siemens 840D Zeile {lineno}: Spindel (S > 0 + M3/M4) vor Schneid-/Zyklussatz nicht aktiv"
                    ),
                );
            }
            if !is_cycle84 && modal_feed <= 0.0 {
                push_modal_err(
                    &mut errors,
                    format!(
                        "Siemens 840D Zeile {lineno}: Vorschub (F > 0) vor Schneid-/Bohrsatz nicht aktiv"
                    ),
                );
            }
            if !matches!(feed_mode, Some(94 | 971)) {
                push_modal_err(
                    &mut errors,
                    format!(
                        "Siemens 840D Zeile {lineno}: Linearvorschub G94/G971 (mm/min, konstante Drehzahl) vor Schneid-/Zyklussatz nicht aktiv (Ref: SINUMERIK 840D sl Programming Manual)"
                    ),
                );
            }
            at_safe_retract = false;
        }

        if has_m30_02 {
            seen_program_end = true;
            if spindle_on {
                push_modal_err(
                    &mut errors,
                    format!("Siemens 840D Zeile {lineno}: Spindel vor M30 nicht mit M5 gestoppt"),
                );
            }
            if coolant_on {
                push_modal_err(
                    &mut errors,
                    format!(
                        "Siemens 840D Zeile {lineno}: Kuehlmittel (M7/M8) vor M30 nicht mit M9 abgeschaltet"
                    ),
                );
            }
            if mcall_active {
                push_modal_err(
                    &mut errors,
                    format!(
                        "Siemens 840D Zeile {lineno}: Modaler MCALL-Zyklus vor M30 nicht beendet"
                    ),
                );
            }
            if cycle800_active {
                push_modal_err(
                    &mut errors,
                    format!("Siemens 840D Zeile {lineno}: Schwenkebene CYCLE800 vor M30 nicht mit CYCLE800() zurueckgesetzt"),
                );
            }
            if cutter_comp_active {
                push_modal_err(
                    &mut errors,
                    format!("Siemens 840D Zeile {lineno}: Radiuskompensation vor M30 nicht mit G40 aufgehoben"),
                );
            }
        }
    }

    if !seen_program_end {
        push_modal_err(
            &mut errors,
            "Siemens 840D: Programmende M30 (oder M02) fehlt".into(),
        );
    }
    errors
}

fn validate_heidenhain_tnc_modal_states(gcode: &str) -> Vec<String> {
    let mut errors = Vec::new();
    let mut seen_begin_pgm = false;
    let mut seen_blk_01 = false;
    let mut seen_blk_02 = false;
    let mut seen_m30 = false;
    let mut seen_end_pgm = false;

    let mut active_tool: Option<u32> = None;
    let mut tool_rpm = 0.0_f64;
    let mut spindle_on = false;
    let mut coolant_on = false;
    let mut radius_comp_active = false;
    let mut plane_tilted = false;
    let mut safe_retracted = true;
    let mut valid_machining_cycl_def = false;

    for (idx, raw) in gcode.lines().enumerate() {
        let lineno = idx + 1;
        let code_only = raw.split(';').next().unwrap_or("").trim();
        if code_only.is_empty() {
            continue;
        }
        // Multi-line CYCL DEF Q-parameter continuation lines
        if code_only.starts_with('Q') && code_only.contains('=') && !code_only.starts_with("Q ") {
            continue;
        }
        let body = strip_optional_block_prefix(code_only);
        if body.is_empty() {
            continue;
        }
        let upper = body.to_ascii_uppercase();
        let toks: Vec<&str> = upper.split_whitespace().collect();
        if toks.is_empty() {
            continue;
        }

        // Reject ISO G-code leaks in Heidenhain Klartext
        for tok in &toks {
            if is_g_code(tok, 0)
                || is_g_code(tok, 1)
                || is_g_code(tok, 2)
                || is_g_code(tok, 3)
                || is_g_code(tok, 43)
                || is_g_code(tok, 49)
                || is_g_code(tok, 80)
                || is_g_code(tok, 81)
                || is_g_code(tok, 82)
                || is_g_code(tok, 83)
                || is_g_code(tok, 84)
                || is_g_code(tok, 74)
                || *tok == "G53.1"
                || *tok == "G68.2"
                || is_g_code(tok, 69)
                || is_g_code(tok, 93)
                || is_g_code(tok, 94)
                || is_g_code(tok, 95)
                || is_g_code(tok, 96)
                || is_g_code(tok, 97)
            {
                push_modal_err(
                    &mut errors,
                    format!(
                        "Heidenhain TNC Zeile {lineno}: ISO-G-Code '{tok}' im Klartext-Programm unzulaessig (Ref: HEIDENHAIN TNC 640 User's Manual)"
                    ),
                );
            }
        }

        if upper.starts_with("BEGIN PGM ") {
            seen_begin_pgm = true;
            continue;
        }
        if upper.starts_with("END PGM ") || upper == "END PGM" {
            seen_end_pgm = true;
            if plane_tilted {
                push_modal_err(
                    &mut errors,
                    format!(
                        "Heidenhain TNC Zeile {lineno}: PLANE SPATIAL vor END PGM nicht mit PLANE RESET zurueckgesetzt"
                    ),
                );
            }
            if spindle_on {
                push_modal_err(
                    &mut errors,
                    format!(
                        "Heidenhain TNC Zeile {lineno}: Spindel vor END PGM nicht mit M5 gestoppt"
                    ),
                );
            }
            if coolant_on {
                push_modal_err(
                    &mut errors,
                    format!(
                        "Heidenhain TNC Zeile {lineno}: Kuehlmittel (M7/M8) vor END PGM nicht mit M9 abgeschaltet"
                    ),
                );
            }
            continue;
        }
        if upper.starts_with("BLK FORM 0.1") {
            seen_blk_01 = true;
            continue;
        }
        if upper.starts_with("BLK FORM 0.2") {
            seen_blk_02 = true;
            continue;
        }

        if upper.starts_with("PLANE RESET") {
            plane_tilted = false;
            continue;
        }
        if upper.starts_with("PLANE ") {
            plane_tilted = true;
            continue;
        }
        if upper.starts_with("CYCL DEF ") {
            // CYCL DEF 7.x is datum shift (coordinate transform), not a machining cycle!
            let cyc_num = toks.get(2).copied().unwrap_or("");
            if !cyc_num.starts_with("7.") && cyc_num != "7" {
                valid_machining_cycl_def = true;
            }
            continue;
        }
        if upper.starts_with("M140") && upper.contains("MB") && upper.contains("MAX") {
            safe_retracted = true;
            continue;
        }

        if upper.starts_with("TOOL CALL") {
            if !seen_begin_pgm || !seen_blk_01 || !seen_blk_02 {
                push_modal_err(
                    &mut errors,
                    format!(
                        "Heidenhain TNC Zeile {lineno}: BEGIN PGM / BLK FORM 0.1 / 0.2 muss vor TOOL CALL stehen"
                    ),
                );
            }
            if spindle_on {
                push_modal_err(
                    &mut errors,
                    format!(
                        "Heidenhain TNC Zeile {lineno}: Spindel laeuft noch vor TOOL CALL (fehlendes M5)"
                    ),
                );
            }
            if coolant_on {
                push_modal_err(
                    &mut errors,
                    format!(
                        "Heidenhain TNC Zeile {lineno}: Kuehlmittel (M7/M8) laeuft noch vor TOOL CALL (fehlendes M9)"
                    ),
                );
            }
            if active_tool.is_some() {
                if radius_comp_active {
                    push_modal_err(
                        &mut errors,
                        format!(
                            "Heidenhain TNC Zeile {lineno}: Radiuskorrektur (RL/RR) vor weiterem TOOL CALL nicht mit R0 aufgehoben"
                        ),
                    );
                }
                if plane_tilted {
                    push_modal_err(
                        &mut errors,
                        format!(
                            "Heidenhain TNC Zeile {lineno}: Geschwenkte Ebene vor weiterem TOOL CALL nicht mit PLANE RESET zurueckgesetzt"
                        ),
                    );
                }
                if !safe_retracted {
                    push_modal_err(
                        &mut errors,
                        format!(
                            "Heidenhain TNC Zeile {lineno}: Fehlender sicherer Rueckzug (L Z... R0 FMAX M91 oder M140 MB MAX) vor weiterem TOOL CALL"
                        ),
                    );
                }
            }
            let tool_num = toks.get(2).and_then(|t| t.parse::<u32>().ok());
            let s_val = toks.iter().find_map(|t| parse_prefixed_f64(t, 'S'));
            if tool_num.is_none() {
                push_modal_err(
                    &mut errors,
                    format!(
                        "Heidenhain TNC Zeile {lineno}: TOOL CALL ohne gueltige Werkzeugnummer"
                    ),
                );
            }
            if s_val.is_none_or(|s| s <= 0.0) {
                push_modal_err(
                    &mut errors,
                    format!(
                        "Heidenhain TNC Zeile {lineno}: TOOL CALL ohne gueltige Drehzahl S > 0"
                    ),
                );
            }
            let has_m13_14 = toks.iter().any(|t| is_m_code(t, 13) || is_m_code(t, 14));
            active_tool = tool_num;
            tool_rpm = s_val.unwrap_or(0.0);
            spindle_on = has_m13_14 || toks.iter().any(|t| is_m_code(t, 3) || is_m_code(t, 4));
            coolant_on = has_m13_14 || toks.iter().any(|t| is_m_code(t, 7) || is_m_code(t, 8));
            valid_machining_cycl_def = false;
            safe_retracted = true;
            continue;
        }

        if toks.iter().any(|t| is_m_code(t, 5)) {
            spindle_on = false;
        }
        if toks.iter().any(|t| is_m_code(t, 9)) {
            coolant_on = false;
        }
        if toks.iter().any(|t| is_m_code(t, 13) || is_m_code(t, 14)) {
            spindle_on = true;
            coolant_on = true;
        }
        if toks.iter().any(|t| is_m_code(t, 3) || is_m_code(t, 4)) {
            spindle_on = true;
        }
        if toks.iter().any(|t| is_m_code(t, 7) || is_m_code(t, 8)) {
            coolant_on = true;
        }
        if toks.iter().any(|t| is_m_code(t, 30) || is_m_code(t, 2)) {
            seen_m30 = true;
            if plane_tilted {
                push_modal_err(
                    &mut errors,
                    format!(
                        "Heidenhain TNC Zeile {lineno}: PLANE SPATIAL vor M30 nicht mit PLANE RESET zurueckgesetzt"
                    ),
                );
            }
            if spindle_on {
                push_modal_err(
                    &mut errors,
                    format!("Heidenhain TNC Zeile {lineno}: Spindel vor M30 nicht mit M5 gestoppt"),
                );
            }
            if coolant_on {
                push_modal_err(
                    &mut errors,
                    format!(
                        "Heidenhain TNC Zeile {lineno}: Kuehlmittel (M7/M8) vor M30 nicht mit M9 abgeschaltet"
                    ),
                );
            }
            if radius_comp_active {
                push_modal_err(
                    &mut errors,
                    format!("Heidenhain TNC Zeile {lineno}: Radiuskorrektur (RL/RR) vor M30 nicht mit R0 aufgehoben"),
                );
            }
        }

        if upper.starts_with("CYCL CALL") {
            if active_tool.is_none() || tool_rpm <= 0.0 {
                push_modal_err(
                    &mut errors,
                    format!(
                        "Heidenhain TNC Zeile {lineno}: CYCL CALL ohne aktiven TOOL CALL n Z S > 0"
                    ),
                );
            }
            if !spindle_on {
                push_modal_err(
                    &mut errors,
                    format!("Heidenhain TNC Zeile {lineno}: CYCL CALL ohne aktive Spindel (M3/M4)"),
                );
            }
            if !valid_machining_cycl_def {
                push_modal_err(
                    &mut errors,
                    format!(
                        "Heidenhain TNC Zeile {lineno}: CYCL CALL ohne vorherige gueltige Bearbeitungs-CYCL DEF"
                    ),
                );
            }
            safe_retracted = false;
            continue;
        }

        if toks.first().copied() == Some("L") {
            if toks.contains(&"RL") || toks.contains(&"RR") {
                radius_comp_active = true;
            }
            if toks.contains(&"R0") {
                radius_comp_active = false;
            }
            let has_m91 = toks.iter().any(|t| is_m_code(t, 91));
            let has_m99 = toks.iter().any(|t| is_m_code(t, 99));
            let has_fmax = toks.contains(&"FMAX");
            let has_z = toks.iter().any(|t| parse_prefixed_f64(t, 'Z').is_some());
            let numeric_feed = toks.iter().find_map(|t| {
                if *t == "FMAX" {
                    None
                } else {
                    parse_prefixed_f64(t, 'F')
                }
            });

            if has_m91 && has_z && toks.contains(&"R0") && has_fmax {
                safe_retracted = true;
            }

            if has_m99 {
                if active_tool.is_none() || tool_rpm <= 0.0 {
                    push_modal_err(
                        &mut errors,
                        format!(
                            "Heidenhain TNC Zeile {lineno}: Zyklusaufruf M99 ohne aktiven TOOL CALL n Z S > 0"
                        ),
                    );
                }
                if !spindle_on {
                    push_modal_err(
                        &mut errors,
                        format!("Heidenhain TNC Zeile {lineno}: Zyklusaufruf M99 ohne aktive Spindel (M3/M4)"),
                    );
                }
                if !valid_machining_cycl_def {
                    push_modal_err(
                        &mut errors,
                        format!(
                            "Heidenhain TNC Zeile {lineno}: Zyklusaufruf M99 ohne vorherige gueltige Bearbeitungs-CYCL DEF"
                        ),
                    );
                }
                safe_retracted = false;
            } else if let Some(f) = numeric_feed {
                if f <= 0.0 {
                    push_modal_err(
                        &mut errors,
                        format!(
                            "Heidenhain TNC Zeile {lineno}: Ungueltiger Vorschub F={f:.3} <= 0"
                        ),
                    );
                }
                if active_tool.is_none() || tool_rpm <= 0.0 {
                    push_modal_err(
                        &mut errors,
                        format!(
                            "Heidenhain TNC Zeile {lineno}: Vorschubsatz L ... F... ohne aktiven TOOL CALL n Z S > 0"
                        ),
                    );
                }
                if !spindle_on {
                    push_modal_err(
                        &mut errors,
                        format!(
                            "Heidenhain TNC Zeile {lineno}: Vorschubsatz L ... F... ohne aktive Spindel (M3/M4)"
                        ),
                    );
                }
                safe_retracted = false;
            }
        }
    }

    if !seen_begin_pgm {
        push_modal_err(&mut errors, "Heidenhain TNC: BEGIN PGM ... MM fehlt".into());
    }
    if !seen_blk_01 || !seen_blk_02 {
        push_modal_err(
            &mut errors,
            "Heidenhain TNC: BLK FORM 0.1 oder BLK FORM 0.2 fehlt".into(),
        );
    }
    if !seen_m30 {
        push_modal_err(&mut errors, "Heidenhain TNC: Programmende M30 fehlt".into());
    }
    if !seen_end_pgm {
        push_modal_err(&mut errors, "Heidenhain TNC: END PGM fehlt".into());
    }
    errors
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CamConfig {
    #[serde(default = "default_stock_allow")]
    pub stock_allowance_mm: f64,
    #[serde(default = "default_stepdown")]
    pub stepdown_mm: f64,
    #[serde(default = "default_stepover")]
    pub stepover_ratio: f64,
    #[serde(default = "default_safe_z")]
    pub safe_z_mm: f64,
    #[serde(default = "default_true")]
    pub enable_facing: bool,
    #[serde(default = "default_true")]
    pub enable_contour_25d: bool,
    #[serde(default = "default_true")]
    pub enable_drilling: bool,
    #[serde(default = "default_true")]
    pub enable_3axis_surface: bool,
    #[serde(default = "default_true")]
    pub enable_5axis_indexed: bool,
    #[serde(default)]
    pub enable_adaptive_trochoidal: bool,
    #[serde(default)]
    pub post_processor: PostProcessor,
    #[serde(default)]
    pub machine_envelope: MachineEnvelope,
    #[serde(default)]
    pub fixtures: Vec<FixtureBox>,
}

fn default_stock_allow() -> f64 {
    2.0
}
fn default_stepdown() -> f64 {
    6.0
}
fn default_stepover() -> f64 {
    0.55
}
fn default_safe_z() -> f64 {
    15.0
}
fn default_true() -> bool {
    true
}

impl Default for CamConfig {
    fn default() -> Self {
        Self {
            stock_allowance_mm: default_stock_allow(),
            stepdown_mm: default_stepdown(),
            stepover_ratio: default_stepover(),
            safe_z_mm: default_safe_z(),
            enable_facing: true,
            enable_contour_25d: true,
            enable_drilling: true,
            enable_3axis_surface: true,
            enable_5axis_indexed: true,
            enable_adaptive_trochoidal: false,
            post_processor: PostProcessor::IsoFanuc,
            machine_envelope: MachineEnvelope::default(),
            fixtures: Vec::new(),
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ToolpathSegment {
    pub from_cad: [f32; 3],
    pub to_cad: [f32; 3],
    pub rapid: bool,
    pub op_index: u8,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DetectedHole {
    pub cx: f64,
    pub cz: f64,
    pub diameter_mm: f64,
    pub top_y: f64,
    pub depth_mm: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CamResult {
    pub tools: Vec<CamTool>,
    pub segments: Vec<ToolpathSegment>,
    pub gcode: String,
    pub estimated_time_min: f64,
    pub total_cut_length_mm: f64,
    pub total_rapid_length_mm: f64,
    pub detected_holes: Vec<DetectedHole>,
    #[serde(default)]
    pub detected_threads: Vec<DetectedThread>,
    pub detected_tilted_faces: usize,
    pub stock_min: [f64; 3],
    pub stock_max: [f64; 3],
    pub post_processor: PostProcessor,
    pub safety: CamSafetyReport,
    #[serde(default)]
    pub build_identity: Option<CamBuildIdentity>,
    #[serde(default)]
    pub unremoved_stock_violations: Vec<String>,
    #[serde(default)]
    pub controller_modal_errors: Vec<String>,
    #[serde(default)]
    pub export_safety: CamExportSafetyVerdict,
}

impl CamResult {
    /// Returns exportable G-code ONLY if live fail-closed export safety verification passes.
    pub fn exportable_gcode(
        &self,
        expected_identity: Option<&CamBuildIdentity>,
    ) -> Result<&str, CamExportSafetyVerdict> {
        let verdict = validate_cam_export_safety(self, expected_identity);
        if verdict.is_safe_to_export() {
            Ok(&self.gcode)
        } else {
            Err(verdict)
        }
    }
}

/// Marks a CAM result as cancelled so every downstream export gate blocks it fail-closed.
pub fn mark_cam_result_cancelled(res: &mut CamResult, reason: impl Into<String>) {
    let msg = reason.into();
    let reason_line = if msg.trim().is_empty() {
        "CAM-Generierung wurde abgebrochen — NC-Export blockiert.".to_string()
    } else {
        msg
    };
    res.safety.envelope_checks_passed = false;
    res.export_safety = CamExportSafetyVerdict {
        export_allowed: false,
        status: CamExportStatus::BlockedCancelled,
        blocking_reasons: vec![reason_line],
        disclaimer: res.safety.disclaimer.clone(),
    };
}

/// Live fail-closed export safety gate shared across Core, Web, CLI/Agent, and Desktop.
///
/// Re-evaluates EVERY safety category directly from `res` (never blindly trusting a cached
/// `export_allowed = true` flag) and verifies build-identity binding when `expected_identity`
/// is supplied.
pub fn validate_cam_export_safety(
    res: &CamResult,
    expected_identity: Option<&CamBuildIdentity>,
) -> CamExportSafetyVerdict {
    let mut blocking_reasons: Vec<String> = Vec::new();
    let mut seen_reasons: HashSet<String> = HashSet::new();
    let mut push_reason = |msg: String| {
        if seen_reasons.insert(msg.clone()) {
            blocking_reasons.push(msg);
        }
    };

    let mut has_cancelled = false;
    let mut has_stale = false;
    let mut has_collision = false;
    let mut has_unremoved_stock = false;
    let mut has_controller_modal = false;
    let mut has_travel_or_syntax = false;
    let mut has_missing_gcode = false;

    if res.export_safety.status == CamExportStatus::BlockedCancelled {
        has_cancelled = true;
        if res.export_safety.blocking_reasons.is_empty() {
            push_reason("CAM-Berechnung wurde abgebrochen — NC-Export blockiert.".into());
        } else {
            for r in &res.export_safety.blocking_reasons {
                push_reason(r.clone());
            }
        }
    }

    if let Some(expected) = expected_identity {
        if expected.geometry_brep_sha256.trim().is_empty()
            || expected.cam_config_sha256.trim().is_empty()
        {
            has_stale = true;
            push_reason(
                "Erwartete CAM-Build-Identitaet ist unvollstaendig (leerer SHA-256-Digest).".into(),
            );
        } else {
            match &res.build_identity {
                None => {
                    has_stale = true;
                    push_reason(
                        "CAM-Ergebnis besitzt keine Build-Identitaet (veraltet oder ungebunden)."
                            .into(),
                    );
                }
                Some(actual) => {
                    if actual.doc_name != expected.doc_name {
                        has_stale = true;
                        push_reason(format!(
                            "CAM-Dokumentname veraltet: '{}' != '{}'",
                            actual.doc_name, expected.doc_name
                        ));
                    }
                    if actual.geometry_brep_sha256 != expected.geometry_brep_sha256 {
                        has_stale = true;
                        push_reason(
                            "CAM-Geometrie-Identitaet (B-Rep SHA-256) stimmt nicht mit dem aktuellen Modell ueberein."
                                .into(),
                        );
                    }
                    if actual.cam_config_sha256 != expected.cam_config_sha256 {
                        has_stale = true;
                        push_reason(
                            "CAM-Setup/Konfiguration (SHA-256) wurde seit der letzten Berechnung geaendert."
                                .into(),
                        );
                    }
                    if actual.doc_revision != expected.doc_revision {
                        has_stale = true;
                        push_reason(format!(
                            "CAM-Dokumentrevision veraltet (CAM Rev {} != aktuell Rev {}).",
                            actual.doc_revision, expected.doc_revision
                        ));
                    }
                }
            }
        }
    }

    for r in &res.safety.rapid_collisions {
        has_collision = true;
        push_reason(format!("Eilgang-Kollision: {r}"));
    }
    for r in &res.safety.holder_collisions {
        has_collision = true;
        push_reason(format!("Werkzeughalter-Kollision: {r}"));
    }
    for r in &res.safety.fixture_collisions {
        has_collision = true;
        push_reason(format!("Spannmittel-Kollision: {r}"));
    }
    for r in &res.safety.gouge_warnings {
        has_collision = true;
        push_reason(format!("Bauteil-Gouge: {r}"));
    }
    if let Some(ref tri) = res.safety.tridexel_verification {
        if !tri.safe_for_simulation
            || tri.rapid_stock_collisions > 0
            || tri.holder_shank_collisions > 0
            || tri.finish_part_gouges > 0
        {
            has_collision = true;
            push_reason(format!(
                "Tri-Dexel-Pruefung blockiert: rapid_collisions={}, holder_shank_collisions={}, finish_part_gouges={}, max_gouge={:.2} mm",
                tri.rapid_stock_collisions,
                tri.holder_shank_collisions,
                tri.finish_part_gouges,
                tri.max_gouge_depth_mm
            ));
        }
    }

    for r in res
        .unremoved_stock_violations
        .iter()
        .chain(res.safety.unremoved_stock_violations.iter())
    {
        has_unremoved_stock = true;
        push_reason(r.clone());
    }

    for r in res
        .controller_modal_errors
        .iter()
        .chain(res.safety.controller_modal_errors.iter())
    {
        has_controller_modal = true;
        push_reason(r.clone());
    }
    if !res.gcode.trim().is_empty() {
        for r in validate_controller_modal_states(&res.gcode, res.post_processor) {
            has_controller_modal = true;
            push_reason(r);
        }
        for r in validate_postprocessor_output(&res.gcode, res.post_processor) {
            has_travel_or_syntax = true;
            push_reason(r);
        }
        let rtcp_ctrl = match res.post_processor {
            PostProcessor::IsoFanuc => RtcpController::FanucG434,
            PostProcessor::Siemens840D => RtcpController::SiemensTraori,
            PostProcessor::HeidenhainTnc => RtcpController::HeidenhainM128,
        };
        if let Err(errs) = verify_nc_program_syntax(&res.gcode, rtcp_ctrl) {
            has_travel_or_syntax = true;
            for e in errs {
                push_reason(e);
            }
        }
    } else {
        has_missing_gcode = true;
        push_reason("Kein exportierbares NC-Programm vorhanden (leerer G-Code).".into());
    }

    for r in &res.safety.travel_violations {
        has_travel_or_syntax = true;
        push_reason(r.clone());
    }
    for r in &res.safety.postprocessor_warnings {
        has_travel_or_syntax = true;
        push_reason(r.clone());
    }
    for r in &res.safety.nc_syntax_errors {
        has_travel_or_syntax = true;
        push_reason(r.clone());
    }
    if let Some(ref kin) = res.safety.kinematics_5axis {
        if !kin.passed || !kin.travel_violations.is_empty() {
            has_travel_or_syntax = true;
            if kin.travel_violations.is_empty() {
                push_reason(
                    "5-Achs-Kinematikpruefung nicht bestanden — NC-Export blockiert.".into(),
                );
            } else {
                for v in &kin.travel_violations {
                    push_reason(format!("5-Achs-Kinematik: {v}"));
                }
            }
        }
    }
    if !res.safety.envelope_checks_passed
        && !has_collision
        && !has_unremoved_stock
        && !has_controller_modal
        && !has_travel_or_syntax
        && !has_cancelled
        && !has_stale
    {
        has_travel_or_syntax = true;
        push_reason(
            "CAM-Sicherheitsvorpruefung nicht bestanden (envelope_checks_passed=false).".into(),
        );
    }

    let status = if has_cancelled {
        CamExportStatus::BlockedCancelled
    } else if has_stale {
        CamExportStatus::BlockedStaleOrMissing
    } else if has_collision {
        CamExportStatus::BlockedCollision
    } else if has_unremoved_stock {
        CamExportStatus::BlockedUnremovedStock
    } else if has_controller_modal {
        CamExportStatus::BlockedControllerModal
    } else if has_travel_or_syntax {
        CamExportStatus::BlockedTravelOrSyntax
    } else if has_missing_gcode {
        CamExportStatus::BlockedStaleOrMissing
    } else if !blocking_reasons.is_empty() {
        CamExportStatus::BlockedTravelOrSyntax
    } else {
        CamExportStatus::SafeDraftExportable
    };

    let export_allowed =
        status == CamExportStatus::SafeDraftExportable && blocking_reasons.is_empty();
    CamExportSafetyVerdict {
        export_allowed,
        status,
        blocking_reasons,
        disclaimer: if res.safety.disclaimer.trim().is_empty() {
            CAM_DRAFT_DISCLAIMER.to_string()
        } else {
            res.safety.disclaimer.clone()
        },
    }
}

/// Atomically writes verified NC G-code to `path` ONLY when [`validate_cam_export_safety`]
/// allows export.
///
/// Fail-closed guarantees:
/// - If `export_allowed == false`, writes **0 bytes** and leaves any existing file at `path`
///   100 % untouched (zero open/truncate/create syscalls on `path`).
/// - Rejects symlink targets and directory targets.
/// - Writes via an exclusive sibling temp file (`write_all` + `flush` + `sync_all`) followed
///   by atomic `rename`, cleaning up the temp file on any I/O failure.
pub fn write_verified_cam_gcode_file(
    path: &Path,
    res: &CamResult,
    expected_identity: Option<&CamBuildIdentity>,
) -> Result<usize, String> {
    let verdict = validate_cam_export_safety(res, expected_identity);
    if !verdict.is_safe_to_export() {
        return Err(format!(
            "CAM NC-Export blockiert ({:?}): {}",
            verdict.status,
            verdict.blocking_reasons.join("; ")
        ));
    }
    if path.as_os_str().is_empty() {
        return Err("Ungueltiger leerer Zielpfad fuer NC-Export".into());
    }
    if let Ok(meta) = std::fs::symlink_metadata(path) {
        if meta.file_type().is_symlink() {
            return Err(format!(
                "NC-Export auf Symlink-Ziel '{}' ist aus Sicherheitsgruenden blockiert",
                path.display()
            ));
        }
        if meta.is_dir() {
            return Err(format!(
                "NC-Export-Ziel '{}' ist ein Verzeichnis",
                path.display()
            ));
        }
    }

    let parent = match path.parent() {
        Some(p) if !p.as_os_str().is_empty() => p,
        _ => Path::new("."),
    };
    if !parent.exists() {
        std::fs::create_dir_all(parent).map_err(|e| {
            format!(
                "Zielverzeichnis '{}' konnte nicht angelegt werden: {e}",
                parent.display()
            )
        })?;
    }

    let file_stem = path
        .file_name()
        .and_then(|n| n.to_str())
        .unwrap_or("hainbuch_cnc");
    let pid = std::process::id();
    let mut created: Option<(std::path::PathBuf, std::fs::File)> = None;
    for _ in 0..64 {
        let seq = CAM_ATOMIC_WRITE_SEQ.fetch_add(1, Ordering::Relaxed);
        let candidate = parent.join(format!(".{file_stem}.cam_tmp_{pid}_{seq}"));
        match std::fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&candidate)
        {
            Ok(f) => {
                created = Some((candidate, f));
                break;
            }
            Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => continue,
            Err(e) => {
                return Err(format!(
                    "Konnte temporaere NC-Exportdatei in '{}' nicht anlegen: {e}",
                    parent.display()
                ));
            }
        }
    }
    let Some((tmp_path, mut tmp_file)) = created else {
        return Err("Konnte keine eindeutige temporaere NC-Exportdatei anlegen".into());
    };

    let bytes = res.gcode.as_bytes();
    let write_res: Result<(), String> = (|| {
        tmp_file
            .write_all(bytes)
            .map_err(|e| format!("Fehler beim Schreiben der NC-Datei: {e}"))?;
        tmp_file
            .flush()
            .map_err(|e| format!("Fehler beim Flushen der NC-Datei: {e}"))?;
        tmp_file
            .sync_all()
            .map_err(|e| format!("Fehler beim Synchronisieren der NC-Datei: {e}"))?;
        Ok(())
    })();
    drop(tmp_file);
    if let Err(e) = write_res {
        let _ = std::fs::remove_file(&tmp_path);
        return Err(e);
    }

    if let Ok(meta) = std::fs::symlink_metadata(path) {
        if meta.file_type().is_symlink() {
            let _ = std::fs::remove_file(&tmp_path);
            return Err(format!(
                "NC-Export auf Symlink-Ziel '{}' ist aus Sicherheitsgruenden blockiert",
                path.display()
            ));
        }
    }

    if let Err(e) = std::fs::rename(&tmp_path, path) {
        let _ = std::fs::remove_file(&tmp_path);
        return Err(format!(
            "Atomares Umbenennen der NC-Datei nach '{}' fehlgeschlagen: {e}",
            path.display()
        ));
    }
    Ok(bytes.len())
}

/// Exact Möller–Trumbore ray intersection straight down (-Y) from (rx, y_start, rz),
/// returning `(hit_y, upward_unit_normal)`.
fn raycast_top_surface(
    mesh: &RenderMesh,
    rx: f64,
    rz: f64,
    y_start: f64,
) -> Option<(f64, [f64; 3])> {
    let mut best: Option<(f64, [f64; 3])> = None;
    let pos = &mesh.positions;
    let idxs = &mesh.indices;
    for tri in idxs.as_chunks::<3>().0 {
        let (ia, ib, ic) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
        if ia >= pos.len() || ib >= pos.len() || ic >= pos.len() {
            continue;
        }
        let a = pos[ia];
        let b = pos[ib];
        let c = pos[ic];
        // Quick 2D XZ bounding rejection
        let min_x = a[0].min(b[0]).min(c[0]) as f64;
        let max_x = a[0].max(b[0]).max(c[0]) as f64;
        if rx < min_x - 1e-6 || rx > max_x + 1e-6 {
            continue;
        }
        let min_z = a[2].min(b[2]).min(c[2]) as f64;
        let max_z = a[2].max(b[2]).max(c[2]) as f64;
        if rz < min_z - 1e-6 || rz > max_z + 1e-6 {
            continue;
        }
        // Barycentric coordinates in XZ plane
        let x0 = a[0] as f64;
        let z0 = a[2] as f64;
        let x1 = b[0] as f64;
        let z1 = b[2] as f64;
        let x2 = c[0] as f64;
        let z2 = c[2] as f64;
        let det = (x1 - x0) * (z2 - z0) - (x2 - x0) * (z1 - z0);
        if det.abs() < 1e-10 {
            continue;
        }
        let inv = 1.0 / det;
        let u = ((rx - x0) * (z2 - z0) - (x2 - x0) * (rz - z0)) * inv;
        let v = ((x1 - x0) * (rz - z0) - (rx - x0) * (z1 - z0)) * inv;
        let w = 1.0 - u - v;
        if u >= -1e-6 && v >= -1e-6 && w >= -1e-6 {
            let y = w * a[1] as f64 + u * b[1] as f64 + v * c[1] as f64;
            if y <= y_start + 1e-3 && best.is_none_or(|(by, _)| y > by) {
                let e1 = [
                    (b[0] - a[0]) as f64,
                    (b[1] - a[1]) as f64,
                    (b[2] - a[2]) as f64,
                ];
                let e2 = [
                    (c[0] - a[0]) as f64,
                    (c[1] - a[1]) as f64,
                    (c[2] - a[2]) as f64,
                ];
                let mut nx = e1[1] * e2[2] - e1[2] * e2[1];
                let mut ny = e1[2] * e2[0] - e1[0] * e2[2];
                let mut nz = e1[0] * e2[1] - e1[1] * e2[0];
                let len = (nx * nx + ny * ny + nz * nz).sqrt();
                let normal = if len > 1e-12 {
                    if ny < 0.0 {
                        nx = -nx;
                        ny = -ny;
                        nz = -nz;
                    }
                    [nx / len, ny / len, nz / len]
                } else {
                    [0.0, 1.0, 0.0]
                };
                best = Some((y, normal));
            }
        }
    }
    best
}

/// Exact squared Euclidean distance from 3D point `p` to triangle `(a, b, c)` (Ericson).
fn point_triangle_dist_sq(p: [f64; 3], a: [f64; 3], b: [f64; 3], c: [f64; 3]) -> f64 {
    let sub = |u: [f64; 3], v: [f64; 3]| [u[0] - v[0], u[1] - v[1], u[2] - v[2]];
    let dot = |u: [f64; 3], v: [f64; 3]| u[0] * v[0] + u[1] * v[1] + u[2] * v[2];
    let ab = sub(b, a);
    let ac = sub(c, a);
    let ap = sub(p, a);
    let d1 = dot(ab, ap);
    let d2 = dot(ac, ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return dot(ap, ap);
    }
    let bp = sub(p, b);
    let d3 = dot(ab, bp);
    let d4 = dot(ac, bp);
    if d3 >= 0.0 && d4 <= d3 {
        return dot(bp, bp);
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        let q = [a[0] + v * ab[0], a[1] + v * ab[1], a[2] + v * ab[2]];
        let pq = sub(p, q);
        return dot(pq, pq);
    }
    let cp = sub(p, c);
    let d5 = dot(ab, cp);
    let d6 = dot(ac, cp);
    if d6 >= 0.0 && d5 <= d6 {
        return dot(cp, cp);
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        let q = [a[0] + w * ac[0], a[1] + w * ac[1], a[2] + w * ac[2]];
        let pq = sub(p, q);
        return dot(pq, pq);
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        let bc = sub(c, b);
        let q = [b[0] + w * bc[0], b[1] + w * bc[1], b[2] + w * bc[2]];
        let pq = sub(p, q);
        return dot(pq, pq);
    }
    let denom = 1.0 / (va + vb + vc);
    let v = vb * denom;
    let w = vc * denom;
    let q = [
        a[0] + ab[0] * v + ac[0] * w,
        a[1] + ab[1] * v + ac[1] * w,
        a[2] + ab[2] * v + ac[2] * w,
    ];
    let pq = sub(p, q);
    dot(pq, pq)
}

/// Exact spherical drop-cutter minimum safe tool-tip Y for a ball-endmill of radius `r_ball`
/// centered at `(rx, _, rz)` over `mesh`, testing triangle interiors, triangle edges, and vertices
/// so long extruded triangles without nearby vertices are never gouged.
fn ball_mill_safe_tip_y(
    mesh: &RenderMesh,
    rx: f64,
    rz: f64,
    r_ball: f64,
    y_start: f64,
) -> Option<f64> {
    let (hy, normal) = raycast_top_surface(mesh, rx, rz, y_start)?;
    let ny_clamped = normal[1].clamp(0.25, 1.0);
    let mut tip_y = hy + r_ball * (1.0 / ny_clamped - 1.0);

    let r2 = r_ball * r_ball;
    let pos = &mesh.positions;
    for tri in mesh.indices.as_chunks::<3>().0 {
        let (ia, ib, ic) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
        if ia >= pos.len() || ib >= pos.len() || ic >= pos.len() {
            continue;
        }
        let pa = pos[ia];
        let pb = pos[ib];
        let pc = pos[ic];
        let a = [pa[0] as f64, pa[1] as f64, pa[2] as f64];
        let b = [pb[0] as f64, pb[1] as f64, pb[2] as f64];
        let c = [pc[0] as f64, pc[1] as f64, pc[2] as f64];

        // 2D XZ bounding box rejection against ball footprint
        let min_x = a[0].min(b[0]).min(c[0]) - r_ball;
        let max_x = a[0].max(b[0]).max(c[0]) + r_ball;
        if rx < min_x || rx > max_x {
            continue;
        }
        let min_z = a[2].min(b[2]).min(c[2]) - r_ball;
        let max_z = a[2].max(b[2]).max(c[2]) + r_ball;
        if rz < min_z || rz > max_z {
            continue;
        }
        let tri_max_y = a[1].max(b[1]).max(c[1]);
        if tri_max_y <= tip_y - 1e-6 {
            continue;
        }

        // 1) Vertex drop-cutter contact
        for v in [a, b, c] {
            if v[1] <= y_start + 1e-3 {
                let d2 = (v[0] - rx).powi(2) + (v[2] - rz).powi(2);
                if d2 < r2 {
                    let req = v[1] + (r2 - d2).sqrt() - r_ball;
                    if req > tip_y {
                        tip_y = req;
                    }
                }
            }
        }

        // 2) Edge drop-cutter contact (exact analytic cylinder-vs-3D-segment maximum)
        for (p0, p1) in [(a, b), (b, c), (c, a)] {
            let ex = p1[0] - p0[0];
            let ey = p1[1] - p0[1];
            let ez = p1[2] - p0[2];
            let fx = p0[0] - rx;
            let fz = p0[2] - rz;
            let len_xz2 = ex * ex + ez * ez;
            if len_xz2 > 1e-12 {
                // Distance in XZ from (rx, rz) to line p0 + t*(p1-p0)
                let t_closest = (-(fx * ex + fz * ez) / len_xz2).clamp(0.0, 1.0);
                let cx = fx + t_closest * ex;
                let cz = fz + t_closest * ez;
                let d_min2 = cx * cx + cz * cz;
                if d_min2 < r2 {
                    // Exact peak of f(t) = p0.y + t*ey + sqrt(R^2 - (d_min2 + (t - t_mid)^2 * len_xz2))
                    let t_mid = -(fx * ex + fz * ez) / len_xz2;
                    let half_span = ((r2 - (fx + t_mid * ex).powi(2) - (fz + t_mid * ez).powi(2))
                        .max(0.0)
                        / len_xz2)
                        .sqrt();
                    let denom = (len_xz2 + ey * ey).sqrt();
                    let dt_peak = if denom > 1e-12 {
                        half_span * (ey / denom)
                    } else {
                        0.0
                    };
                    for t_cand in [t_closest, (t_mid + dt_peak).clamp(0.0, 1.0)] {
                        let qy = p0[1] + t_cand * ey;
                        if qy <= y_start + 1e-3 {
                            let d2 = (fx + t_cand * ex).powi(2) + (fz + t_cand * ez).powi(2);
                            if d2 < r2 {
                                let req = qy + (r2 - d2).sqrt() - r_ball;
                                if req > tip_y {
                                    tip_y = req;
                                }
                            }
                        }
                    }
                }
            }
        }

        // 3) Triangle interior tangent contact: q = (rx - R*nx, qy, rz - R*nz)
        let e1 = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let e2 = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
        let mut nx = e1[1] * e2[2] - e1[2] * e2[1];
        let mut ny = e1[2] * e2[0] - e1[0] * e2[2];
        let mut nz = e1[0] * e2[1] - e1[1] * e2[0];
        let nlen = (nx * nx + ny * ny + nz * nz).sqrt();
        if nlen > 1e-12 {
            if ny < 0.0 {
                nx = -nx;
                ny = -ny;
                nz = -nz;
            }
            nx /= nlen;
            ny /= nlen;
            nz /= nlen;
            if ny > 1e-4 {
                let qx = rx - r_ball * nx;
                let qz = rz - r_ball * nz;
                let det = (b[0] - a[0]) * (c[2] - a[2]) - (c[0] - a[0]) * (b[2] - a[2]);
                if det.abs() > 1e-10 {
                    let inv = 1.0 / det;
                    let u = ((qx - a[0]) * (c[2] - a[2]) - (c[0] - a[0]) * (qz - a[2])) * inv;
                    let v = ((b[0] - a[0]) * (qz - a[2]) - (qx - a[0]) * (b[2] - a[2])) * inv;
                    let w = 1.0 - u - v;
                    if u >= -1e-6 && v >= -1e-6 && w >= -1e-6 {
                        let qy = w * a[1] + u * b[1] + v * c[1];
                        if qy <= y_start + 1e-3 {
                            let req = qy + r_ball * ny - r_ball;
                            if req > tip_y {
                                tip_y = req;
                            }
                        }
                    }
                }
            }
        }
    }
    Some(tip_y)
}

/// Checks OP 4 ball-endmill cutting segments against ALL target solid triangles (interiors, edges,
/// and vertices) using exact sphere-vs-triangle distance for gouge detection.
fn check_ball_mill_gouges(
    segments: &[ToolpathSegment],
    mesh: &RenderMesh,
    r_ball: f64,
    tol_mm: f64,
) -> Vec<String> {
    let mut warnings = Vec::new();
    let r_eff = (r_ball - tol_mm).max(0.1);
    let r2 = r_eff * r_eff;
    let pos = &mesh.positions;
    for (idx, seg) in segments.iter().enumerate() {
        if seg.op_index != 4 || seg.rapid {
            continue;
        }
        if warnings.len() >= 8 {
            break;
        }
        for t in [0.0_f64, 0.5, 1.0] {
            let cx = seg.from_cad[0] as f64 + t * (seg.to_cad[0] - seg.from_cad[0]) as f64;
            let tip_y = seg.from_cad[1] as f64 + t * (seg.to_cad[1] - seg.from_cad[1]) as f64;
            let cz = seg.from_cad[2] as f64 + t * (seg.to_cad[2] - seg.from_cad[2]) as f64;
            let ball_c = [cx, tip_y + r_ball, cz];
            for tri in mesh.indices.as_chunks::<3>().0 {
                let (ia, ib, ic) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
                if ia >= pos.len() || ib >= pos.len() || ic >= pos.len() {
                    continue;
                }
                let pa = pos[ia];
                let pb = pos[ib];
                let pc = pos[ic];
                let a = [pa[0] as f64, pa[1] as f64, pa[2] as f64];
                let b = [pb[0] as f64, pb[1] as f64, pb[2] as f64];
                let c = [pc[0] as f64, pc[1] as f64, pc[2] as f64];
                if ball_c[0] < a[0].min(b[0]).min(c[0]) - r_eff
                    || ball_c[0] > a[0].max(b[0]).max(c[0]) + r_eff
                    || ball_c[1] < a[1].min(b[1]).min(c[1]) - r_eff
                    || ball_c[1] > a[1].max(b[1]).max(c[1]) + r_eff
                    || ball_c[2] < a[2].min(b[2]).min(c[2]) - r_eff
                    || ball_c[2] > a[2].max(b[2]).max(c[2]) + r_eff
                {
                    continue;
                }
                let dist_sq = point_triangle_dist_sq(ball_c, a, b, c);
                if dist_sq < r2 && a[1].max(b[1]).max(c[1]) > tip_y + tol_mm {
                    let pen = r_ball - dist_sq.sqrt();
                    warnings.push(format!(
                        "OP4 Seg #{idx}: Kugelfraeser-Gouge von {:.2} mm bei X={cx:.1}, Y={:.1}, Z={tip_y:.1}",
                        pen, -cz
                    ));
                    break;
                }
            }
            if warnings.len() >= 8 {
                break;
            }
        }
    }
    warnings
}

fn detect_vertical_holes(mesh: &RenderMesh, _mp: &MassProperties) -> Vec<DetectedHole> {
    struct HoleAccum {
        hole: DetectedHole,
        total_area_mm2: f64,
        radius_mm: f64,
        min_y: f64,
        max_y: f64,
    }
    let mut acc: Vec<HoleAccum> = Vec::new();
    for f in &mesh.faces {
        // Strictly require concave internal cylindrical faces so convex bosses/hubs are NEVER
        // misclassified as drilled holes!
        if !f.is_cylindrical || !f.is_internal {
            continue;
        }
        if f.normal[1].abs() < 0.92 {
            continue;
        }
        if f.radius_mm < 1.0 {
            continue;
        }
        let cx = f.axis_origin[0] as f64;
        let cz = f.axis_origin[2] as f64;
        let top_y = f.bbox_max[1] as f64;
        let bot_y = f.bbox_min[1] as f64;
        let depth = (top_y - bot_y).max(2.0);
        if let Some(ex) = acc.iter_mut().find(|a| {
            ((a.hole.cx - cx).hypot(a.hole.cz - cz)) < 1.5
                && (a.hole.diameter_mm - f.radius_mm * 2.0).abs() < 1.0
        }) {
            ex.min_y = ex.min_y.min(bot_y);
            ex.max_y = ex.max_y.max(top_y);
            ex.hole.top_y = ex.max_y;
            ex.hole.depth_mm = (ex.max_y - ex.min_y).max(2.0);
            ex.total_area_mm2 += f.area_mm2;
        } else {
            acc.push(HoleAccum {
                hole: DetectedHole {
                    cx,
                    cz,
                    diameter_mm: f.radius_mm * 2.0,
                    top_y,
                    depth_mm: depth,
                },
                total_area_mm2: f.area_mm2,
                radius_mm: f.radius_mm,
                min_y: bot_y,
                max_y: top_y,
            });
        }
    }

    // Filter out partial concave corner fillets (90 deg) and slot end-arcs (180 deg):
    // a genuine drillable/helical cylindrical bore spans >= 270 deg (1.5 * pi rad) around its axis.
    let mut raw: Vec<DetectedHole> = acc
        .into_iter()
        .filter(|a| {
            let h = (a.max_y - a.min_y).max(1e-3);
            let angular_span_rad = a.total_area_mm2 / (a.radius_mm * h);
            angular_span_rad >= 1.5 * std::f64::consts::PI
        })
        .map(|a| a.hole)
        .collect();

    // Order smaller drillable holes first, larger helical bores after
    raw.sort_by(|a, b| {
        a.diameter_mm
            .partial_cmp(&b.diameter_mm)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then_with(|| a.cx.partial_cmp(&b.cx).unwrap_or(std::cmp::Ordering::Equal))
            .then_with(|| a.cz.partial_cmp(&b.cz).unwrap_or(std::cmp::Ordering::Equal))
    });
    raw
}

#[derive(Debug, Clone, Copy)]
pub(crate) struct TiltedEulerAngles {
    /// Fanuc G68.2 intrinsic Z-X-Z Euler angles in degrees: R = Rz(I) * Rx(J) * Rz(K)
    pub fanuc_i_deg: f64,
    pub fanuc_j_deg: f64,
    pub fanuc_k_deg: f64,
    /// Intrinsic Z-Y-X Euler angles in degrees: R = Rz(rot_z) * Ry(rot_y) * Rx(rot_x)
    /// Heidenhain PLANE SPATIAL: SPA = rot_x, SPB = rot_y, SPC = rot_z
    /// Siemens CYCLE800 (_MODE=57, Z-Y-X): _A = rot_z, _B = rot_y, _C = rot_x
    pub rot_x_deg: f64,
    pub rot_y_deg: f64,
    pub rot_z_deg: f64,
}

fn clean_zero(v: f64) -> f64 {
    if v.abs() < 1e-9 {
        0.0
    } else {
        v
    }
}

fn vec3_norm(v: [f64; 3]) -> f64 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

fn vec3_cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn vec3_dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// Constructs an exact right-handed orthonormal rotation matrix `R` (rows `r[row][col]`)
/// whose 3rd column is the normalized machine tool axis `n_mc` (`R * [0, 0, 1]^T == n_mc`),
/// optionally aligning the 1st column to `u_mc_hint` when provided.
pub(crate) fn build_tilted_rotation_matrix(
    n_mc: [f64; 3],
    u_mc_hint: Option<[f64; 3]>,
) -> [[f64; 3]; 3] {
    let n_len = vec3_norm(n_mc);
    let n = if n_len > 1e-12 {
        [n_mc[0] / n_len, n_mc[1] / n_len, n_mc[2] / n_len]
    } else {
        [0.0, 0.0, 1.0]
    };

    let (u, v) = if let Some(uh) = u_mc_hint {
        let d = vec3_dot(uh, n);
        let u_perp = [uh[0] - d * n[0], uh[1] - d * n[1], uh[2] - d * n[2]];
        let u_len = vec3_norm(u_perp);
        if u_len > 1e-6 {
            let u_unit = [u_perp[0] / u_len, u_perp[1] / u_len, u_perp[2] / u_len];
            let v_unit = vec3_cross(n, u_unit);
            (u_unit, v_unit)
        } else {
            canonical_tangent_frame(n)
        }
    } else {
        canonical_tangent_frame(n)
    };

    [[u[0], v[0], n[0]], [u[1], v[1], n[1]], [u[2], v[2], n[2]]]
}

fn canonical_tangent_frame(n: [f64; 3]) -> ([f64; 3], [f64; 3]) {
    if n[0].abs() < 0.99 {
        let v_raw = vec3_cross(n, [1.0, 0.0, 0.0]);
        let v_len = vec3_norm(v_raw).max(1e-12);
        let v = [v_raw[0] / v_len, v_raw[1] / v_len, v_raw[2] / v_len];
        let u = vec3_cross(v, n);
        (u, v)
    } else {
        let u_raw = vec3_cross([0.0, 1.0, 0.0], n);
        let u_len = vec3_norm(u_raw).max(1e-12);
        let u = [u_raw[0] / u_len, u_raw[1] / u_len, u_raw[2] / u_len];
        let v = vec3_cross(n, u);
        (u, v)
    }
}

/// Decomposes an exact 3+2 tilted working-plane rotation matrix `R` into:
/// - Fanuc `G68.2` intrinsic Z-X-Z Euler angles `(I, J, K)`: `R = Rz(I) * Rx(J) * Rz(K)`
/// - Siemens `CYCLE800` (_MODE=57) & Heidenhain `PLANE SPATIAL` intrinsic Z-Y-X angles
///   `(rot_x=SPA, rot_y=SPB, rot_z=SPC)`: `R = Rz(rot_z) * Ry(rot_y) * Rx(rot_x)`
pub(crate) fn compute_3plus2_euler_angles(
    n_mc: [f64; 3],
    u_mc_hint: Option<[f64; 3]>,
) -> TiltedEulerAngles {
    let r = build_tilted_rotation_matrix(n_mc, u_mc_hint);

    // 1. Intrinsic Z-X-Z: R = Rz(I) * Rx(J) * Rz(K)
    //    R[0][2] =  sin(I)*sin(J), R[1][2] = -cos(I)*sin(J), R[2][2] = cos(J)
    //    R[2][0] =  sin(J)*sin(K), R[2][1] =  sin(J)*cos(K)
    let j_rad = r[2][2].clamp(-1.0, 1.0).acos();
    let (i_rad, k_rad) = if j_rad.sin() > 1e-7 {
        (r[0][2].atan2(-r[1][2]), r[2][0].atan2(r[2][1]))
    } else {
        (r[1][0].atan2(r[0][0]), 0.0)
    };

    // 2. Intrinsic Z-Y-X: R = Rz(C) * Ry(B) * Rx(A)
    //    R[2][0] = -sin(B), R[2][1] = cos(B)*sin(A), R[2][2] = cos(B)*cos(A)
    //    R[0][0] = cos(C)*cos(B), R[1][0] = sin(C)*cos(B)
    let b_rad = (-r[2][0]).clamp(-1.0, 1.0).asin();
    let (a_rad, c_rad) = if b_rad.cos() > 1e-7 {
        (r[2][1].atan2(r[2][2]), r[1][0].atan2(r[0][0]))
    } else if b_rad >= 0.0 {
        (r[0][1].atan2(r[1][1]), 0.0)
    } else {
        ((-r[0][1]).atan2(r[1][1]), 0.0)
    };

    TiltedEulerAngles {
        fanuc_i_deg: clean_zero(i_rad.to_degrees()),
        fanuc_j_deg: clean_zero(j_rad.to_degrees()),
        fanuc_k_deg: clean_zero(k_rad.to_degrees()),
        rot_x_deg: clean_zero(a_rad.to_degrees()),
        rot_y_deg: clean_zero(b_rad.to_degrees()),
        rot_z_deg: clean_zero(c_rad.to_degrees()),
    }
}

#[derive(Debug, Clone, Copy)]
struct TiltedPlaneOp {
    face_id: u32,
    mc_x: f64,
    mc_y: f64,
    mc_z: f64,
    euler: TiltedEulerAngles,
}

#[derive(Debug, Clone)]
struct TapOp {
    face_id: u32,
    designation: String,
    pitch_mm: f64,
    depth_mm: f64,
    left_hand: bool,
    is_tilted: bool,
    cad_origin: [f64; 3],
    cad_dir: [f64; 3],
    mc_x: f64,
    mc_y: f64,
    mc_z: f64,
    top_z_mc: f64,
    local_clear_z_mm: f64,
    euler: TiltedEulerAngles,
    rpm: u32,
    feed_mm_min: f64,
}

/// Computes the distance along a 3+2 tilted tool axis `axis_cad` (pointing from surface toward spindle)
/// required to move `origin_cad` completely clear of the stock envelope `[stock_min, stock_max]`
/// (either above `safe_y` vertically or outside `[stock_min .. stock_max]` horizontally by `radial_margin_mm`).
fn tilted_axis_stock_clearance_mm(
    origin_cad: [f64; 3],
    axis_cad: [f64; 3],
    stock_min: [f64; 3],
    stock_max: [f64; 3],
    safe_y: f64,
    min_clear_mm: f64,
    radial_margin_mm: f64,
) -> f64 {
    let mut candidates = Vec::with_capacity(3);
    if axis_cad[1] > 0.15 {
        let ty = ((safe_y - origin_cad[1]) / axis_cad[1]).max(0.0);
        if ty.is_finite() {
            candidates.push(ty);
        }
    }
    let mut t_xz_exit = f64::INFINITY;
    for k in [0usize, 2usize] {
        if axis_cad[k].abs() > 0.15 {
            let bound = if axis_cad[k] > 0.0 {
                stock_max[k] + radial_margin_mm
            } else {
                stock_min[k] - radial_margin_mm
            };
            let tk = ((bound - origin_cad[k]) / axis_cad[k]).max(0.0);
            if tk.is_finite() {
                t_xz_exit = t_xz_exit.min(tk);
            }
        }
    }
    if t_xz_exit.is_finite() {
        candidates.push(t_xz_exit);
    }
    let best = candidates.into_iter().fold(f64::INFINITY, f64::min);
    if best.is_finite() {
        best.max(min_clear_mm).min(200.0)
    } else {
        min_clear_mm.max(25.0)
    }
}

fn tapping_vc_for_material(mat: MaterialKind) -> f64 {
    match mat {
        MaterialKind::Aluminum6061 => 18.0,
        MaterialKind::BrassCuZn39Pb3 => 20.0,
        MaterialKind::PomDelrin => 24.0,
        MaterialKind::AlloySteel42CrMo4 => 10.0,
        MaterialKind::Stainless304 => 6.0,
        MaterialKind::TitaniumTi6Al4V => 4.0,
        MaterialKind::CarbonFiberCFRP => 8.0,
        MaterialKind::Inconel718 => 2.5,
        MaterialKind::MagnesiumAZ91D => 22.0,
        MaterialKind::CarbonCeramicCCMR => 2.0,
        MaterialKind::RubberMotorsport => 12.0,
    }
}

/// Generates an offline CAM toolpath & NC draft bound to a deterministic [`CamBuildIdentity`]
/// (including optional OCCT B-Rep SHA-256 and document revision) and full fail-closed
/// [`CamExportSafetyVerdict`].
pub fn generate_cam_program_with_identity(
    part_doc: &PartDocument,
    solid: Option<&BrepSolid>,
    mesh: &RenderMesh,
    mp: &MassProperties,
    config: &CamConfig,
    doc_revision: u64,
) -> CamResult {
    let mut res = generate_cam_program(part_doc, mesh, mp, config);
    let identity = compute_cam_build_identity(part_doc, solid, mesh, mp, config, doc_revision);
    res.build_identity = Some(identity.clone());
    res.export_safety = validate_cam_export_safety(&res, Some(&identity));
    res
}

/// Builds a fast triangle-rasterized `GX x GZ` top-surface height map of `mesh` and dilates it
/// by `r_clear` to compute a guaranteed gouge-free minimum Z-floor for 2.5D stepped terrace roughing.
fn build_terrace_safe_floor_grid(
    mesh: &RenderMesh,
    mp: &MassProperties,
    stock_min: [f64; 3],
    stock_max: [f64; 3],
    r_clear: f64,
    gx: usize,
    gz: usize,
) -> (Vec<f64>, Vec<f64>) {
    let span_x = (stock_max[0] - stock_min[0]).max(1.0);
    let span_z = (stock_max[2] - stock_min[2]).max(1.0);
    let dx = span_x / gx as f64;
    let dz = span_z / gz as f64;
    let mut raw_top = vec![mp.bbox_min[1]; gx * gz];

    let pos = &mesh.positions;
    for tri in mesh.indices.as_chunks::<3>().0 {
        let (ia, ib, ic) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
        if ia >= pos.len() || ib >= pos.len() || ic >= pos.len() {
            continue;
        }
        let a = [pos[ia][0] as f64, pos[ia][1] as f64, pos[ia][2] as f64];
        let b = [pos[ib][0] as f64, pos[ib][1] as f64, pos[ib][2] as f64];
        let c = [pos[ic][0] as f64, pos[ic][1] as f64, pos[ic][2] as f64];

        // Stamp vertices conservatively so narrow edges/bosses never slip between cell centers
        for v in [a, b, c] {
            let ix = (((v[0] - stock_min[0]) / dx).floor() as isize).clamp(0, (gx - 1) as isize)
                as usize;
            let iz = (((v[2] - stock_min[2]) / dz).floor() as isize).clamp(0, (gz - 1) as isize)
                as usize;
            let cell = &mut raw_top[ix * gz + iz];
            if v[1] > *cell {
                *cell = v[1];
            }
        }

        let tmin_x = a[0].min(b[0]).min(c[0]);
        let tmax_x = a[0].max(b[0]).max(c[0]);
        let tmin_z = a[2].min(b[2]).min(c[2]);
        let tmax_z = a[2].max(b[2]).max(c[2]);
        let tri_max_y = a[1].max(b[1]).max(c[1]);
        let det = (b[0] - a[0]) * (c[2] - a[2]) - (c[0] - a[0]) * (b[2] - a[2]);
        if det.abs() < 1e-10 {
            continue;
        }
        let inv = 1.0 / det;
        let ix0 =
            (((tmin_x - stock_min[0]) / dx).floor() as isize).clamp(0, (gx - 1) as isize) as usize;
        let ix1 =
            (((tmax_x - stock_min[0]) / dx).ceil() as isize).clamp(0, (gx - 1) as isize) as usize;
        let iz0 =
            (((tmin_z - stock_min[2]) / dz).floor() as isize).clamp(0, (gz - 1) as isize) as usize;
        let iz1 =
            (((tmax_z - stock_min[2]) / dz).ceil() as isize).clamp(0, (gz - 1) as isize) as usize;
        for ix in ix0..=ix1 {
            let rx = stock_min[0] + (ix as f64 + 0.5) * dx;
            for iz in iz0..=iz1 {
                let cell = &mut raw_top[ix * gz + iz];
                if tri_max_y <= *cell {
                    continue;
                }
                let rz = stock_min[2] + (iz as f64 + 0.5) * dz;
                let u = ((rx - a[0]) * (c[2] - a[2]) - (c[0] - a[0]) * (rz - a[2])) * inv;
                let v = ((b[0] - a[0]) * (rz - a[2]) - (rx - a[0]) * (b[2] - a[2])) * inv;
                let w = 1.0 - u - v;
                if u >= -1e-5 && v >= -1e-5 && w >= -1e-5 {
                    let y = w * a[1] + u * b[1] + v * c[1];
                    if y > *cell {
                        *cell = y;
                    }
                }
            }
        }
    }

    let r_dilate = r_clear + 0.25 * dx.max(dz);
    let r2 = r_dilate * r_dilate;
    let rad_ix = (r_dilate / dx).ceil() as isize;
    let rad_iz = (r_dilate / dz).ceil() as isize;
    let mut safe_floor = vec![mp.bbox_min[1]; gx * gz];
    for ix in 0..gx {
        let lo_x = (ix as isize - rad_ix).max(0) as usize;
        let hi_x = (ix as isize + rad_ix).min((gx - 1) as isize) as usize;
        for iz in 0..gz {
            let lo_z = (iz as isize - rad_iz).max(0) as usize;
            let hi_z = (iz as isize + rad_iz).min((gz - 1) as isize) as usize;
            let mut max_h = mp.bbox_min[1];
            for nx in lo_x..=hi_x {
                let ddx = (nx as f64 - ix as f64) * dx;
                let ddx2 = ddx * ddx;
                for nz in lo_z..=hi_z {
                    let ddz = (nz as f64 - iz as f64) * dz;
                    if ddx2 + ddz * ddz <= r2 {
                        let h = raw_top[nx * gz + nz];
                        if h > max_h {
                            max_h = h;
                        }
                    }
                }
            }
            safe_floor[ix * gz + iz] = max_h;
        }
    }
    (raw_top, safe_floor)
}

/// Checks whether a vertical cylindrical internal bore `h` is physically accessible from
/// above (`+Y`, Setup 1 / OP10) without solid finished-part geometry overhanging its mouth
/// (which would indicate a bottom-side Setup 2 / OP20 feature or internal undercut groove).
fn is_vertical_bore_top_accessible(mesh: &RenderMesh, h: &DetectedHole) -> bool {
    if mesh.indices.len() < 3 {
        return true;
    }
    let r = (h.diameter_mm * 0.5).max(0.25);
    let y_probe = h.top_y + 0.4;
    let dir_up = [0.0, 1.0, 0.0];

    // Center point directly above bore mouth
    if count_mesh_ray_hits(mesh, [h.cx, y_probe, h.cz], dir_up) > 0 {
        return false;
    }

    // Inner ring (50% radius) at 4 cardinal points
    let r_mid = r * 0.5;
    if r_mid > 0.2 {
        for k in 0..4 {
            let ang = (k as f64) * std::f64::consts::FRAC_PI_2;
            let px = h.cx + r_mid * ang.cos();
            let pz = h.cz + r_mid * ang.sin();
            if count_mesh_ray_hits(mesh, [px, y_probe, pz], dir_up) > 0 {
                return false;
            }
        }
    }

    // Outer rim (just inside bore wall) at 8 azimuthal samples — catches narrower upper bores
    // overhanging wider lower counterbores or internal undercut grooves.
    let r_rim = (r - 0.45).max(r * 0.72);
    if r_rim > 0.2 {
        for k in 0..8 {
            let ang = (k as f64) * std::f64::consts::FRAC_PI_4;
            let px = h.cx + r_rim * ang.cos();
            let pz = h.cz + r_rim * ang.sin();
            if count_mesh_ray_hits(mesh, [px, y_probe, pz], dir_up) > 0 {
                return false;
            }
        }
    }
    true
}

/// Generator-side 2.5D dexel stock tracker synchronized with `CamEmitter` segments so OP3
/// drilling, OP3B helical bores, OP3C tapping, and OP5 3+2 tilted faces always respect the
/// actual remaining stock top without weakening downstream safety verification gates.
#[derive(Clone)]
struct LiveStockHeightMap {
    nx: usize,
    nz: usize,
    stock_min: [f64; 3],
    stock_max: [f64; 3],
    dx: f64,
    dz: f64,
    stock_z: Vec<f64>,
}

impl LiveStockHeightMap {
    fn new(stock_min: [f64; 3], stock_max: [f64; 3]) -> Self {
        const NX: usize = 64;
        const NZ: usize = 64;
        let span_x = (stock_max[0] - stock_min[0]).max(1.0);
        let span_z = (stock_max[2] - stock_min[2]).max(1.0);
        Self {
            nx: NX,
            nz: NZ,
            stock_min,
            stock_max,
            dx: span_x / NX as f64,
            dz: span_z / NZ as f64,
            stock_z: vec![stock_max[1]; NX * NZ],
        }
    }

    fn apply_cut_segment(&mut self, from_cad: [f32; 3], to_cad: [f32; 3], r_tool: f64) {
        let ax = from_cad[0] as f64;
        let ay = from_cad[1] as f64;
        let az = from_cad[2] as f64;
        let bx = to_cad[0] as f64;
        let by = to_cad[1] as f64;
        let bz = to_cad[2] as f64;
        let vx = bx - ax;
        let vy = by - ay;
        let vz = bz - az;
        let seg_min_x = ax.min(bx) - r_tool;
        let seg_max_x = ax.max(bx) + r_tool;
        let seg_min_z = az.min(bz) - r_tool;
        let seg_max_z = az.max(bz) + r_tool;
        if seg_max_x < self.stock_min[0]
            || seg_min_x > self.stock_max[0]
            || seg_max_z < self.stock_min[2]
            || seg_min_z > self.stock_max[2]
        {
            return;
        }
        let ix0 = (((seg_min_x - self.stock_min[0]) / self.dx).floor() as isize)
            .clamp(0, (self.nx - 1) as isize) as usize;
        let ix1 = (((seg_max_x - self.stock_min[0]) / self.dx).ceil() as isize)
            .clamp(0, (self.nx - 1) as isize) as usize;
        let iz0 = (((seg_min_z - self.stock_min[2]) / self.dz).floor() as isize)
            .clamp(0, (self.nz - 1) as isize) as usize;
        let iz1 = (((seg_max_z - self.stock_min[2]) / self.dz).ceil() as isize)
            .clamp(0, (self.nz - 1) as isize) as usize;
        for ix in ix0..=ix1 {
            let cx = self.stock_min[0] + (ix as f64 + 0.5) * self.dx;
            for iz in iz0..=iz1 {
                let cz = self.stock_min[2] + (iz as f64 + 0.5) * self.dz;
                if let Some((t0, t1)) = swept_disk_interval(ax, az, vx, vz, cx, cz, r_tool) {
                    let y_min = (ay + vy * t0).min(ay + vy * t1);
                    let cell = &mut self.stock_z[ix * self.nz + iz];
                    if y_min < *cell {
                        *cell = y_min.max(self.stock_min[1]);
                    }
                }
            }
        }
    }

    fn max_stock_in_disk(&self, cx_q: f64, cz_q: f64, radius_mm: f64) -> f64 {
        let r_eff = radius_mm.max(0.55 * self.dx.max(self.dz));
        if cx_q + r_eff < self.stock_min[0]
            || cx_q - r_eff > self.stock_max[0]
            || cz_q + r_eff < self.stock_min[2]
            || cz_q - r_eff > self.stock_max[2]
        {
            return self.stock_min[1];
        }
        let ix0 = (((cx_q - r_eff - self.stock_min[0]) / self.dx).floor() as isize)
            .clamp(0, (self.nx - 1) as isize) as usize;
        let ix1 = (((cx_q + r_eff - self.stock_min[0]) / self.dx).ceil() as isize)
            .clamp(0, (self.nx - 1) as isize) as usize;
        let iz0 = (((cz_q - r_eff - self.stock_min[2]) / self.dz).floor() as isize)
            .clamp(0, (self.nz - 1) as isize) as usize;
        let iz1 = (((cz_q + r_eff - self.stock_min[2]) / self.dz).ceil() as isize)
            .clamp(0, (self.nz - 1) as isize) as usize;
        let r2 = r_eff * r_eff;
        let mut max_h = self.stock_min[1];
        let mut found = false;
        for ix in ix0..=ix1 {
            let cx = self.stock_min[0] + (ix as f64 + 0.5) * self.dx;
            for iz in iz0..=iz1 {
                let cz = self.stock_min[2] + (iz as f64 + 0.5) * self.dz;
                let ddx = cx - cx_q;
                let ddz = cz - cz_q;
                if ddx * ddx + ddz * ddz <= r2 {
                    let h = self.stock_z[ix * self.nz + iz];
                    if !found || h > max_h {
                        max_h = h;
                        found = true;
                    }
                }
            }
        }
        if !found {
            let ix = (((cx_q - self.stock_min[0]) / self.dx).floor() as isize)
                .clamp(0, (self.nx - 1) as isize) as usize;
            let iz = (((cz_q - self.stock_min[2]) / self.dz).floor() as isize)
                .clamp(0, (self.nz - 1) as isize) as usize;
            max_h = self.stock_z[ix * self.nz + iz];
        }
        max_h
    }

    fn segment_has_rapid_or_holder_collision(
        &self,
        from_cad: [f64; 3],
        to_cad: [f64; 3],
        r_tool: f64,
        r_holder: f64,
        stickout: f64,
    ) -> bool {
        let ax = from_cad[0];
        let ay = from_cad[1];
        let az = from_cad[2];
        let bx = to_cad[0];
        let by = to_cad[1];
        let bz = to_cad[2];
        let vx = bx - ax;
        let vy = by - ay;
        let vz = bz - az;
        let r_scan = r_tool.max(r_holder);
        let seg_min_x = ax.min(bx) - r_scan;
        let seg_max_x = ax.max(bx) + r_scan;
        let seg_min_z = az.min(bz) - r_scan;
        let seg_max_z = az.max(bz) + r_scan;
        if seg_max_x < self.stock_min[0]
            || seg_min_x > self.stock_max[0]
            || seg_max_z < self.stock_min[2]
            || seg_min_z > self.stock_max[2]
        {
            return false;
        }
        let ix0 = (((seg_min_x - self.stock_min[0]) / self.dx).floor() as isize)
            .clamp(0, (self.nx - 1) as isize) as usize;
        let ix1 = (((seg_max_x - self.stock_min[0]) / self.dx).ceil() as isize)
            .clamp(0, (self.nx - 1) as isize) as usize;
        let iz0 = (((seg_min_z - self.stock_min[2]) / self.dz).floor() as isize)
            .clamp(0, (self.nz - 1) as isize) as usize;
        let iz1 = (((seg_max_z - self.stock_min[2]) / self.dz).ceil() as isize)
            .clamp(0, (self.nz - 1) as isize) as usize;
        for ix in ix0..=ix1 {
            let cx = self.stock_min[0] + (ix as f64 + 0.5) * self.dx;
            for iz in iz0..=iz1 {
                let cz = self.stock_min[2] + (iz as f64 + 0.5) * self.dz;
                let cell = self.stock_z[ix * self.nz + iz];
                if let Some((t0, t1)) = swept_disk_interval(ax, az, vx, vz, cx, cz, r_tool) {
                    let y_min = (ay + vy * t0).min(ay + vy * t1);
                    if y_min < cell - 0.5 {
                        return true;
                    }
                }
                if let Some((t0, t1)) = swept_disk_interval(ax, az, vx, vz, cx, cz, r_holder) {
                    let holder_y_min = (ay + vy * t0).min(ay + vy * t1) + stickout;
                    if holder_y_min < cell - 0.25 {
                        return true;
                    }
                }
            }
        }
        false
    }

    fn segment_cut_exceeds_depth_or_holder(
        &self,
        from_cad: [f64; 3],
        to_cad: [f64; 3],
        r_tool: f64,
        r_holder: f64,
        stickout: f64,
        max_cut_depth: f64,
    ) -> bool {
        let ax = from_cad[0];
        let ay = from_cad[1];
        let az = from_cad[2];
        let bx = to_cad[0];
        let by = to_cad[1];
        let bz = to_cad[2];
        let vx = bx - ax;
        let vy = by - ay;
        let vz = bz - az;
        let r_core = (r_tool * 0.55).max(0.55 * self.dx.max(self.dz)).min(r_tool);
        let r_scan = r_tool.max(r_holder);
        let seg_min_x = ax.min(bx) - r_scan;
        let seg_max_x = ax.max(bx) + r_scan;
        let seg_min_z = az.min(bz) - r_scan;
        let seg_max_z = az.max(bz) + r_scan;
        if seg_max_x < self.stock_min[0]
            || seg_min_x > self.stock_max[0]
            || seg_max_z < self.stock_min[2]
            || seg_min_z > self.stock_max[2]
        {
            return false;
        }
        let ix0 = (((seg_min_x - self.stock_min[0]) / self.dx).floor() as isize)
            .clamp(0, (self.nx - 1) as isize) as usize;
        let ix1 = (((seg_max_x - self.stock_min[0]) / self.dx).ceil() as isize)
            .clamp(0, (self.nx - 1) as isize) as usize;
        let iz0 = (((seg_min_z - self.stock_min[2]) / self.dz).floor() as isize)
            .clamp(0, (self.nz - 1) as isize) as usize;
        let iz1 = (((seg_max_z - self.stock_min[2]) / self.dz).ceil() as isize)
            .clamp(0, (self.nz - 1) as isize) as usize;
        for ix in ix0..=ix1 {
            let cx = self.stock_min[0] + (ix as f64 + 0.5) * self.dx;
            for iz in iz0..=iz1 {
                let cz = self.stock_min[2] + (iz as f64 + 0.5) * self.dz;
                let cell = self.stock_z[ix * self.nz + iz];
                if let Some((t0, t1)) = swept_disk_interval(ax, az, vx, vz, cx, cz, r_tool) {
                    if swept_disk_interval(ax, az, vx, vz, cx, cz, r_core).is_some() {
                        let y_min = (ay + vy * t0).min(ay + vy * t1);
                        if cell - y_min > max_cut_depth {
                            return true;
                        }
                    }
                }
                if let Some((t0, t1)) = swept_disk_interval(ax, az, vx, vz, cx, cz, r_holder) {
                    let holder_y_min = (ay + vy * t0).min(ay + vy * t1) + stickout;
                    if holder_y_min < cell - 0.25 {
                        return true;
                    }
                }
            }
        }
        false
    }
}

pub fn generate_cam_program(
    part_doc: &PartDocument,
    mesh: &RenderMesh,
    mp: &MassProperties,
    config: &CamConfig,
) -> CamResult {
    let mut tools = default_tool_library(part_doc.material);
    let part_height_mm = (mp.bbox_max[1] - mp.bbox_min[1]).max(0.0);
    // Auto-select long-series / extended-reach tool assemblies for tall parts (> standard stickout)
    // so holders clear upper workpiece shoulders cleanly (recorded honestly in `CamResult.tools`).
    if part_height_mm + 6.0 > 62.0 {
        let req_stickout = (part_height_mm + 8.0).min(180.0);
        for t in &mut tools {
            if matches!(
                t.tool_type,
                ToolType::EndMill | ToolType::BallMill | ToolType::Drill
            ) && t.stickout_mm < req_stickout
            {
                t.stickout_mm = req_stickout;
            }
        }
    }
    let detected_holes = detect_vertical_holes(mesh, mp);
    let (explicit_threads, _) = collect_resolved_explicit_threads_and_knurls(part_doc, mesh);
    let detected_threads = recognize_threads_from_mesh(mesh, &explicit_threads);
    // Separate vertical bores physically accessible from +Y (Setup 1 / OP10) from bottom-side /
    // internal-undercut bores (Setup 2 / OP20) so +Y tools NEVER plunge through finished walls.
    let (top_accessible_holes, setup2_undercut_holes): (Vec<DetectedHole>, Vec<DetectedHole>) =
        detected_holes
            .iter()
            .cloned()
            .partition(|h| is_vertical_bore_top_accessible(mesh, h));
    const MAX_STANDARD_DRILL_DIA: f64 = 16.0;
    let drill_holes: Vec<DetectedHole> = top_accessible_holes
        .iter()
        .filter(|h| h.diameter_mm <= MAX_STANDARD_DRILL_DIA)
        .cloned()
        .collect();
    let mut helical_bores: Vec<DetectedHole> = top_accessible_holes
        .iter()
        .filter(|h| h.diameter_mm > MAX_STANDARD_DRILL_DIA)
        .cloned()
        .collect();
    helical_bores.sort_by(|a, b| b.top_y.total_cmp(&a.top_y));
    if let Some(first_drill) = drill_holes.first() {
        // Auto-select drill diameter matching the primary drillable bore pattern
        let d = (first_drill.diameter_mm * 10.0).round() / 10.0;
        let mut primary_drill = CamTool::with_material(
            4,
            format!("VHM-Spiralbohrer Ø{d:.1}"),
            ToolType::Drill,
            d,
            2,
            95.0,
            0.08,
            part_doc.material,
        );
        if part_height_mm + 6.0 > primary_drill.stickout_mm {
            primary_drill.stickout_mm = (part_height_mm + 8.0).min(180.0);
        }
        tools[3] = primary_drill;
    }
    let allow = config.stock_allowance_mm.clamp(0.0, 15.0);
    let stock_min = [
        mp.bbox_min[0] - allow,
        mp.bbox_min[1],
        mp.bbox_min[2] - allow,
    ];
    let stock_max = [
        mp.bbox_max[0] + allow,
        mp.bbox_max[1] + allow,
        mp.bbox_max[2] + allow,
    ];
    let safe_y = stock_max[1] + config.safe_z_mm.max(5.0);

    struct CamEmitter {
        gcode: String,
        segments: Vec<ToolpathSegment>,
        seg_tool_nums: Vec<u32>,
        seg_axes_mc: Vec<[f64; 3]>,
        active_tool_num: u32,
        active_tool_radius: f64,
        tool_loaded: bool,
        active_axis_mc: [f64; 3],
        cur_cad: [f64; 3],
        cut_len: f64,
        rapid_len: f64,
        cut_time_min: f64,
        live_stock: LiveStockHeightMap,
    }
    impl CamEmitter {
        fn push_seg(&mut self, from_cad: [f32; 3], to_cad: [f32; 3], rapid: bool, op_index: u8) {
            if !rapid {
                self.live_stock
                    .apply_cut_segment(from_cad, to_cad, self.active_tool_radius);
            }
            self.segments.push(ToolpathSegment {
                from_cad,
                to_cad,
                rapid,
                op_index,
            });
            self.seg_tool_nums.push(self.active_tool_num);
            self.seg_axes_mc.push(self.active_axis_mc);
        }
        #[allow(clippy::too_many_arguments)]
        fn begin_tool_op(
            &mut self,
            tool_num: u32,
            tool_dia_mm: f64,
            rpm: u32,
            spindle_dir: &str,
            safe_y: f64,
            coolant_on: bool,
            comment: &str,
            op_idx: u8,
        ) {
            if self.tool_loaded {
                if (self.cur_cad[1] - safe_y).abs() > 1e-4 {
                    self.retract(safe_y, 1000.0, op_idx);
                } else {
                    let _ = writeln!(self.gcode, "G00 Z{:.3}", safe_y);
                }
                let _ = writeln!(self.gcode, "M09");
                let _ = writeln!(self.gcode, "M05");
                let _ = writeln!(self.gcode, "G80 G40 G49");
            }
            self.active_tool_num = tool_num;
            self.active_tool_radius = (tool_dia_mm * 0.5).max(0.5);
            self.tool_loaded = true;
            let _ = writeln!(self.gcode, "\n({comment})");
            let _ = writeln!(self.gcode, "T{:02} M06", tool_num);
            let _ = writeln!(self.gcode, "G43 H{:02} Z{:.3}", tool_num, safe_y);
            let _ = writeln!(self.gcode, "S{} {}", rpm, spindle_dir);
            if coolant_on {
                let _ = writeln!(self.gcode, "M08");
            }
        }
        fn move_to(&mut self, to_cad: [f64; 3], rapid: bool, feed: f64, op_idx: u8) {
            let d = ((to_cad[0] - self.cur_cad[0]).powi(2)
                + (to_cad[1] - self.cur_cad[1]).powi(2)
                + (to_cad[2] - self.cur_cad[2]).powi(2))
            .sqrt();
            if d > 1e-4 {
                self.push_seg(
                    [
                        self.cur_cad[0] as f32,
                        self.cur_cad[1] as f32,
                        self.cur_cad[2] as f32,
                    ],
                    [to_cad[0] as f32, to_cad[1] as f32, to_cad[2] as f32],
                    rapid,
                    op_idx,
                );
                if rapid {
                    self.rapid_len += d;
                    self.cut_time_min += d / 12_000.0;
                    let _ = writeln!(
                        self.gcode,
                        "G00 X{:.3} Y{:.3} Z{:.3}",
                        to_cad[0], -to_cad[2], to_cad[1]
                    );
                } else {
                    self.cut_len += d;
                    self.cut_time_min += d / feed.max(50.0);
                    let _ = writeln!(
                        self.gcode,
                        "G01 X{:.3} Y{:.3} Z{:.3} F{:.0}",
                        to_cad[0], -to_cad[2], to_cad[1], feed
                    );
                }
                self.cur_cad = to_cad;
            }
        }
        fn retract(&mut self, safe_y: f64, feed: f64, op_idx: u8) {
            let to = [self.cur_cad[0], safe_y, self.cur_cad[2]];
            self.move_to(to, true, feed, op_idx);
        }
        /// Emits a motion in local tilted-plane coordinates `(local_xyz)` while `G68.2` / `CYCLE800` /
        /// `PLANE SPATIAL` is active, while recording the exact world CAD coordinates in `segments`
        /// for 3D visualization and envelope validation (prevents CNC double-transformation crashes).
        fn move_tilted(
            &mut self,
            to_cad: [f64; 3],
            local_xyz: [f64; 3],
            rapid: bool,
            feed: f64,
            op_idx: u8,
        ) {
            let d = ((to_cad[0] - self.cur_cad[0]).powi(2)
                + (to_cad[1] - self.cur_cad[1]).powi(2)
                + (to_cad[2] - self.cur_cad[2]).powi(2))
            .sqrt();
            if d > 1e-4 {
                self.push_seg(
                    [
                        self.cur_cad[0] as f32,
                        self.cur_cad[1] as f32,
                        self.cur_cad[2] as f32,
                    ],
                    [to_cad[0] as f32, to_cad[1] as f32, to_cad[2] as f32],
                    rapid,
                    op_idx,
                );
                if rapid {
                    self.rapid_len += d;
                    self.cut_time_min += d / 12_000.0;
                    let _ = writeln!(
                        self.gcode,
                        "G00 X{:.3} Y{:.3} Z{:.3}",
                        local_xyz[0], local_xyz[1], local_xyz[2]
                    );
                } else {
                    self.cut_len += d;
                    self.cut_time_min += d / feed.max(50.0);
                    let _ = writeln!(
                        self.gcode,
                        "G01 X{:.3} Y{:.3} Z{:.3} F{:.0}",
                        local_xyz[0], local_xyz[1], local_xyz[2], feed
                    );
                }
                self.cur_cad = to_cad;
            }
        }
    }

    let mut em = CamEmitter {
        gcode: String::with_capacity(16 * 1024),
        segments: Vec::new(),
        seg_tool_nums: Vec::new(),
        seg_axes_mc: Vec::new(),
        active_tool_num: 1,
        active_tool_radius: (tools[0].diameter_mm * 0.5).max(0.5),
        tool_loaded: false,
        active_axis_mc: [0.0, 0.0, 1.0],
        cur_cad: [stock_min[0], safe_y, stock_min[2]],
        cut_len: 0.0,
        rapid_len: 0.0,
        cut_time_min: 0.0,
        live_stock: LiveStockHeightMap::new(stock_min, stock_max),
    };

    let safe_part_name = sanitize_nc_comment_text(&part_doc.name);
    let _ = writeln!(em.gcode, "%");
    let _ = writeln!(
        em.gcode,
        "O1001 ({} - HAINBUCH CAM)",
        safe_part_name.to_uppercase()
    );
    let _ = writeln!(
        em.gcode,
        "(*** ENTWURF / NICHT MASCHINENGEPRUEFT - VOR MASCHINENLAUF EXTERN SIMULIEREN ***)"
    );
    let _ = writeln!(em.gcode, "(WERKSTOFF: {})", part_doc.material.name());
    let _ = writeln!(
        em.gcode,
        "(ROHTEIL: {:.1} x {:.1} x {:.1} MM)",
        stock_max[0] - stock_min[0],
        stock_max[2] - stock_min[2],
        stock_max[1] - stock_min[1]
    );
    if !setup2_undercut_holes.is_empty() {
        let _ = writeln!(
            em.gcode,
            "(HINWEIS: {} UNTERSEITEN-/HINTERSCHNITT-BOHRUNGEN ERFORDERN AUFSPANNUNG 2 / OP20)",
            setup2_undercut_holes.len()
        );
    }
    let _ = writeln!(em.gcode, "G90 G17 G40 G49 G80 G21 G94 G97 G54");

    // OP 1: 2.5D Planfräsen (Facing — multi-pass stepdown whenever top stock allowance > stepdown_mm)
    if config.enable_facing && mp.volume_mm3 > 1.0 {
        let t1 = &tools[0];
        em.begin_tool_op(
            t1.number,
            t1.diameter_mm,
            t1.rpm,
            "M03",
            safe_y,
            true,
            &format!("OP1: 2.5D PLANFRAESEN - {}", t1.name),
            1,
        );

        let step = (t1.diameter_mm * config.stepover_ratio.clamp(0.2, 0.85)).max(8.0);
        let over = t1.diameter_mm * 0.55;
        let face_stepdown = config
            .stepdown_mm
            .clamp(1.0, (t1.flute_length_mm * 0.6).max(2.0));
        let x0 = stock_min[0] - over;
        let x1 = stock_max[0] + over;
        let mut z_y = (stock_max[1] - face_stepdown).max(mp.bbox_max[1]);
        loop {
            let mut z = stock_min[2];
            let mut dir = 1.0;
            em.move_to([x0, safe_y, z], true, t1.feed_mm_min, 1);
            em.move_to([x0, z_y, z], false, t1.feed_mm_min * 0.6, 1);
            loop {
                let x_end = if dir > 0.0 { x1 } else { x0 };
                em.move_to([x_end, z_y, z], false, t1.feed_mm_min, 1);
                dir = -dir;
                if z >= stock_max[2] - 1e-6 {
                    break;
                }
                z = (z + step).min(stock_max[2]);
                em.move_to([x_end, z_y, z], false, t1.feed_mm_min, 1);
            }
            em.retract(safe_y, t1.feed_mm_min, 1);
            if z_y <= mp.bbox_max[1] + 1e-4 {
                break;
            }
            z_y = (z_y - face_stepdown).max(mp.bbox_max[1]);
        }
    }

    // OP 2: 2.5D Kontur- & Ebenen-Schruppen (interleaved top-down outer perimeter + stepped terrace roughing)
    if config.enable_contour_25d && mp.volume_mm3 > 1.0 {
        let t2 = &tools[1];
        em.begin_tool_op(
            t2.number,
            t2.diameter_mm,
            t2.rpm,
            "M03",
            safe_y,
            true,
            &format!("OP2: 2.5D KONTUR-SCHRUPPEN - {}", t2.name),
            2,
        );

        let r = t2.diameter_mm * 0.5 + 0.4;
        let x_lo = mp.bbox_min[0] - r;
        let x_hi = mp.bbox_max[0] + r;
        let z_lo = mp.bbox_min[2] - r;
        let z_hi = mp.bbox_max[2] + r;
        let stepdown = config.stepdown_mm.clamp(1.0, 25.0);
        let mut contour_levels = Vec::new();
        let mut y = (mp.bbox_max[1] - stepdown).max(mp.bbox_min[1]);
        loop {
            contour_levels.push(y);
            if y <= mp.bbox_min[1] + 0.05 {
                break;
            }
            y = (y - stepdown).max(mp.bbox_min[1]);
        }

        // Precompute stepped terrace / shoulder Z-level roughing grid so upper stock shoulders are
        // cleared in safe `stepdown` layers BEFORE deeper outer contour passes, drilling, and OP4.
        const GX: usize = 96;
        const GZ: usize = 96;
        struct TerraceRoughState {
            safe_floor: Vec<f64>,
            z_levels: Vec<f64>,
            base_z_rows: Vec<usize>,
            gdx: f64,
            gdz: f64,
            r_reach_cells: usize,
        }
        let mut terrace_state: Option<TerraceRoughState> = None;
        if !mesh.positions.is_empty() && (mp.bbox_max[1] - mp.bbox_min[1]) > 1.5 {
            let (raw_top, safe_floor) = build_terrace_safe_floor_grid(
                mesh,
                mp,
                stock_min,
                stock_max,
                t2.diameter_mm * 0.5 + 0.25,
                GX,
                GZ,
            );
            let mut min_terrace_y = mp.bbox_max[1];
            let mut has_terraces = false;
            for idx_cell in 0..(GX * GZ) {
                if raw_top[idx_cell] > mp.bbox_min[1] + 0.5
                    && safe_floor[idx_cell] < mp.bbox_max[1] - 1.0
                {
                    has_terraces = true;
                    if safe_floor[idx_cell] < min_terrace_y {
                        min_terrace_y = safe_floor[idx_cell];
                    }
                }
            }
            if has_terraces {
                let target_floor_y = (min_terrace_y + 0.5).min(mp.bbox_max[1] - 0.5);
                let span_x = (stock_max[0] - stock_min[0]).max(1.0);
                let span_z = (stock_max[2] - stock_min[2]).max(1.0);
                let gdx = span_x / GX as f64;
                let gdz = span_z / GZ as f64;
                let row_step_cells =
                    (((t2.diameter_mm * config.stepover_ratio.clamp(0.25, 0.65)).max(3.0) / gdz)
                        .floor() as usize)
                        .max(1);
                let mut base_z_rows: Vec<usize> = (0..GZ).step_by(row_step_cells).collect();
                if base_z_rows.last().copied() != Some(GZ - 1) {
                    base_z_rows.push(GZ - 1);
                }
                let r_reach_cells = ((t2.diameter_mm * 0.5 / gdz).floor() as usize).max(1);
                let rough_top_y = if config.enable_facing {
                    mp.bbox_max[1]
                } else {
                    stock_max[1]
                };
                let mut z_levels = Vec::new();
                let mut lvl = (rough_top_y - stepdown).max(target_floor_y);
                loop {
                    z_levels.push(lvl);
                    if lvl <= target_floor_y + 0.05 {
                        break;
                    }
                    lvl = (lvl - stepdown).max(target_floor_y);
                }
                terrace_state = Some(TerraceRoughState {
                    safe_floor,
                    z_levels,
                    base_z_rows,
                    gdx,
                    gdz,
                    r_reach_cells,
                });
            }
        }

        let mut clear_mask = vec![false; GX * GZ];
        let mut reachable = vec![false; GX * GZ];
        let mut covered = vec![false; GX * GZ];
        let mut next_terrace_idx = 0usize;

        let mut emit_terrace_level = |em: &mut CamEmitter, y_lvl: f64| {
            let Some(st) = terrace_state.as_ref() else {
                return;
            };
            let safe_floor = &st.safe_floor;
            let base_z_rows = &st.base_z_rows;
            let gdx = st.gdx;
            let gdz = st.gdz;
            let r_reach_cells = st.r_reach_cells;
            clear_mask.fill(false);
            reachable.fill(false);
            covered.fill(false);
            for ix in 0..GX {
                let base = ix * GZ;
                for iz in 0..GZ {
                    if safe_floor[base + iz] <= y_lvl - 0.35 {
                        clear_mask[base + iz] = true;
                        let lo = iz.saturating_sub(r_reach_cells);
                        let hi = (iz + r_reach_cells).min(GZ - 1);
                        for rz in lo..=hi {
                            reachable[base + rz] = true;
                        }
                    }
                }
            }

            // Start from the regular stepover rows and greedily augment with boundary-hugging
            // clear Z-rows so horizontal shelves adjacent to vertical walls/fillets are
            // roughed right up to `r_clear` without leaving tall unroughed strips for OP4.
            let mut level_z_rows = base_z_rows.clone();
            let mut in_level = [false; GZ];
            for &sr in &level_z_rows {
                in_level[sr] = true;
                for ix in 0..GX {
                    let base = ix * GZ;
                    if clear_mask[base + sr] {
                        let lo = sr.saturating_sub(r_reach_cells);
                        let hi = (sr + r_reach_cells).min(GZ - 1);
                        for rz in lo..=hi {
                            covered[base + rz] = true;
                        }
                    }
                }
            }
            loop {
                let mut best_iz: Option<usize> = None;
                let mut best_gain = 0usize;
                for iz in 0..GZ {
                    if in_level[iz] {
                        continue;
                    }
                    let lo = iz.saturating_sub(r_reach_cells);
                    let hi = (iz + r_reach_cells).min(GZ - 1);
                    let mut gain = 0usize;
                    for ix in 0..GX {
                        let base = ix * GZ;
                        if !clear_mask[base + iz] {
                            continue;
                        }
                        for rz in lo..=hi {
                            if reachable[base + rz] && !covered[base + rz] {
                                gain += 1;
                            }
                        }
                    }
                    if gain > best_gain {
                        best_gain = gain;
                        best_iz = Some(iz);
                    }
                }
                let Some(iz_add) = best_iz else {
                    break;
                };
                in_level[iz_add] = true;
                level_z_rows.push(iz_add);
                let lo = iz_add.saturating_sub(r_reach_cells);
                let hi = (iz_add + r_reach_cells).min(GZ - 1);
                for ix in 0..GX {
                    let base = ix * GZ;
                    if clear_mask[base + iz_add] {
                        for rz in lo..=hi {
                            covered[base + rz] = true;
                        }
                    }
                }
            }
            level_z_rows.sort_unstable();

            for (r_idx, &iz) in level_z_rows.iter().enumerate() {
                let cz = stock_min[2] + (iz as f64 + 0.5) * gdz;
                let rev = r_idx % 2 == 1;
                let mut runs: Vec<(usize, usize)> = Vec::new();
                let mut run_start: Option<usize> = None;
                for ix in 0..GX {
                    let clear = clear_mask[ix * GZ + iz];
                    if clear {
                        if run_start.is_none() {
                            run_start = Some(ix);
                        }
                    } else if let Some(s) = run_start.take() {
                        runs.push((s, ix - 1));
                    }
                }
                if let Some(s) = run_start {
                    runs.push((s, GX - 1));
                }
                if rev {
                    runs.reverse();
                }
                for (ix_a, ix_b) in runs {
                    let (i_start, i_end) = if rev { (ix_b, ix_a) } else { (ix_a, ix_b) };
                    let x_start = stock_min[0] + (i_start as f64 + 0.5) * gdx;
                    let x_end = stock_min[0] + (i_end as f64 + 0.5) * gdx;
                    em.move_to([x_start, safe_y, cz], true, t2.feed_mm_min, 2);
                    em.move_to([x_start, y_lvl, cz], false, t2.feed_mm_min * 0.5, 2);
                    if (x_end - x_start).abs() > 1e-3 {
                        em.move_to([x_end, y_lvl, cz], false, t2.feed_mm_min, 2);
                    }
                    em.retract(safe_y, t2.feed_mm_min, 2);
                }
            }
        };

        for y_contour in contour_levels {
            // Clear all stepped terrace levels down to `y_contour` BEFORE cutting the deep outer
            // perimeter so tall stepped parts never trap upper stock corners against the tool holder.
            loop {
                let next_lvl = terrace_state
                    .as_ref()
                    .and_then(|st| st.z_levels.get(next_terrace_idx).copied());
                let Some(y_terrace) = next_lvl else {
                    break;
                };
                if y_terrace < y_contour - 0.05 {
                    break;
                }
                emit_terrace_level(&mut em, y_terrace);
                next_terrace_idx += 1;
            }
            em.move_to([x_lo, safe_y, z_lo], true, t2.feed_mm_min, 2);
            em.move_to([x_lo, y_contour, z_lo], false, t2.feed_mm_min * 0.5, 2);
            em.move_to([x_hi, y_contour, z_lo], false, t2.feed_mm_min, 2);
            em.move_to([x_hi, y_contour, z_hi], false, t2.feed_mm_min, 2);
            em.move_to([x_lo, y_contour, z_hi], false, t2.feed_mm_min, 2);
            em.move_to([x_lo, y_contour, z_lo], false, t2.feed_mm_min, 2);
            em.move_to([x_lo, safe_y, z_lo], true, t2.feed_mm_min, 2);
        }
        loop {
            let next_lvl = terrace_state
                .as_ref()
                .and_then(|st| st.z_levels.get(next_terrace_idx).copied());
            let Some(y_terrace) = next_lvl else {
                break;
            };
            emit_terrace_level(&mut em, y_terrace);
            next_terrace_idx += 1;
        }
    }

    // OP 2B (optional CAM 2.0): Constant-Engagement Adaptive Trochoidal Clearing + Corner Rest-Machining + Tri-Dexel Verification
    let mut tridexel_verification: Option<TriDexelVerificationReport> = None;
    if config.enable_adaptive_trochoidal {
        let t_rough = &tools[1];
        let t_fin = &tools[2];
        // Only select genuinely rectangular, unobstructed interior pocket floors for rectangular
        // adaptive trochoidal clearing: reject annular/stepped shelves that contain a central raised
        // boss/island (which a rectangular pocket pass would gouge!) and circular pockets whose
        // bounding-box corners lie inside finished material.
        let has_interior_protrusion = |pf: &hainbuch_kernel::FaceInfo| -> bool {
            let fx0 = pf.bbox_min[0] as f64;
            let fx1 = pf.bbox_max[0] as f64;
            let fy0 = -(pf.bbox_max[2] as f64);
            let fy1 = -(pf.bbox_min[2] as f64);
            let z_floor = pf.centroid[1] as f64;
            mesh.faces.iter().any(|other| {
                other.id != pf.id
                    && (other.bbox_max[1] as f64) > z_floor + 0.5
                    && (other.bbox_min[0] as f64) > fx0 + 0.2
                    && (other.bbox_max[0] as f64) < fx1 - 0.2
                    && -(other.bbox_max[2] as f64) > fy0 + 0.2
                    && -(other.bbox_min[2] as f64) < fy1 - 0.2
            })
        };
        let pocket_floor = mesh
            .faces
            .iter()
            .filter(|f| {
                let dx = (f.bbox_max[0] - f.bbox_min[0]) as f64;
                let dz = (f.bbox_max[2] - f.bbox_min[2]) as f64;
                let rect_area = (dx * dz).max(1e-6);
                let fill_ratio = f.area_mm2 / rect_area;
                f.is_planar
                    && f.normal[1] > 0.95
                    && (f.centroid[1] as f64) < mp.bbox_max[1] - 0.5
                    && (f.centroid[1] as f64) > mp.bbox_min[1] + 0.5
                    && dx > t_rough.diameter_mm + 2.0
                    && dz > t_rough.diameter_mm + 2.0
                    && fill_ratio >= 0.85
                    && !has_interior_protrusion(f)
            })
            .max_by(|a, b| a.area_mm2.total_cmp(&b.area_mm2));

        let (px0, px1, py0, py1, z_top, z_bot) = if let Some(pf) = pocket_floor {
            (
                pf.bbox_min[0] as f64,
                pf.bbox_max[0] as f64,
                -(pf.bbox_max[2] as f64),
                -(pf.bbox_min[2] as f64),
                stock_max[1],
                pf.centroid[1] as f64,
            )
        } else {
            // Top-face stock clearing above `mp.bbox_max[1]` (never dipping below the finished top!).
            let z_clear_bot = mp.bbox_max[1];
            let z_clear_top = stock_max[1].max(z_clear_bot + 0.5);
            (
                stock_min[0],
                stock_max[0],
                -stock_max[2],
                -stock_min[2],
                z_clear_top,
                z_clear_bot,
            )
        };

        let clear_params = AdaptiveClearingParams {
            pocket_min_x: px0,
            pocket_max_x: px1,
            pocket_min_y: py0,
            pocket_max_y: py1,
            top_z_mm: z_top,
            bottom_z_mm: z_bot,
            cutter_dia_mm: t_rough.diameter_mm,
            max_engagement_deg: 50.0,
            axial_stepdown_mm: config.stepdown_mm.clamp(1.0, 20.0),
            helix_ramp_deg: 3.0,
            feed_mm_min: t_rough.feed_mm_min,
            safe_z_mm: safe_y,
        };
        if let Ok(rough_moves) = generate_adaptive_trochoidal_pocket(&clear_params) {
            em.begin_tool_op(
                t_rough.number,
                t_rough.diameter_mm,
                t_rough.rpm,
                "M03",
                safe_y,
                true,
                &format!(
                    "OP2B: ADAPTIVES TROCHOIDAL-TASCHENFRAESEN - {}",
                    t_rough.name
                ),
                2,
            );
            for mv in &rough_moves {
                em.move_to([mv.x, mv.z, -mv.y], mv.rapid, mv.feed_mm_min, 2);
            }
            em.retract(safe_y, t_rough.feed_mm_min, 2);
            let mut rest_moves_opt = None;
            let pocket_depth = (z_top - z_bot).max(0.0);
            if t_fin.diameter_mm < t_rough.diameter_mm - 0.5
                && pocket_depth + 2.0 <= t_fin.stickout_mm
            {
                let rest_stepdown = config
                    .stepdown_mm
                    .clamp(1.0, (t_fin.flute_length_mm * 0.85).max(1.0));
                let n_rest_passes = ((pocket_depth / rest_stepdown).ceil() as usize).max(1);
                let mut rest_moves = Vec::new();
                for pass in 1..=n_rest_passes {
                    let z_layer = (z_top - (pass as f64) * rest_stepdown).max(z_bot);
                    if let Ok(layer_moves) = generate_rest_machining_corners(
                        [px0, py0],
                        [px1, py1],
                        t_rough.diameter_mm,
                        t_fin.diameter_mm,
                        z_layer,
                        safe_y,
                        t_fin.feed_mm_min,
                    ) {
                        rest_moves.extend(layer_moves);
                    }
                }
                if !rest_moves.is_empty() {
                    em.begin_tool_op(
                        t_fin.number,
                        t_fin.diameter_mm,
                        t_fin.rpm,
                        "M03",
                        safe_y,
                        true,
                        &format!("OP2C: ECKEN-RESTMATERIALFRAESEN - {}", t_fin.name),
                        2,
                    );
                    for mv in &rest_moves {
                        em.move_to([mv.x, mv.z, -mv.y], mv.rapid, mv.feed_mm_min, 2);
                    }
                    em.retract(safe_y, t_fin.feed_mm_min, 2);
                    rest_moves_opt = Some(rest_moves);
                }
            }
            let span_max = (stock_max[0] - stock_min[0])
                .max(stock_max[2] - stock_min[2])
                .max(stock_max[1] - stock_min[1])
                .max(10.0);
            let dexel_pitch = (span_max / 48.0).clamp(0.5, 4.0);
            let mut stock = TriDexelStock::new_box(
                [stock_min[0], -stock_max[2], stock_min[1]],
                [stock_max[0], -stock_min[2], stock_max[1]],
                dexel_pitch,
            );
            // Multi-region finished-part keep-out zones in CAM (X, -Z, Y) frame:
            // (1) pocket floor slab below `z_bot`, (2) all 4 lateral pocket walls above `z_bot`,
            // and (3) any elevated interior islands/bosses protruding inside the pocket footprint!
            let wall_margin = 0.15;
            let mut finish_keepouts: Vec<([f64; 3], [f64; 3])> = Vec::new();
            let finish_floor_z = z_bot - wall_margin;
            if finish_floor_z > mp.bbox_min[1] + 0.1 {
                finish_keepouts.push((
                    [mp.bbox_min[0], -mp.bbox_max[2], mp.bbox_min[1]],
                    [mp.bbox_max[0], -mp.bbox_min[2], finish_floor_z],
                ));
            }
            if pocket_floor.is_some() {
                let part_min_x = mp.bbox_min[0];
                let part_max_x = mp.bbox_max[0];
                let part_min_y = -mp.bbox_max[2];
                let part_max_y = -mp.bbox_min[2];
                let wall_top_z = mp.bbox_max[1];
                if wall_top_z > z_bot + 0.25 {
                    if px0 - wall_margin > part_min_x + 0.2 {
                        finish_keepouts.push((
                            [part_min_x, part_min_y, z_bot],
                            [px0 - wall_margin, part_max_y, wall_top_z],
                        ));
                    }
                    if part_max_x > px1 + wall_margin + 0.2 {
                        finish_keepouts.push((
                            [px1 + wall_margin, part_min_y, z_bot],
                            [part_max_x, part_max_y, wall_top_z],
                        ));
                    }
                    if py0 - wall_margin > part_min_y + 0.2 {
                        finish_keepouts.push((
                            [px0 - wall_margin, part_min_y, z_bot],
                            [px1 + wall_margin, py0 - wall_margin, wall_top_z],
                        ));
                    }
                    if part_max_y > py1 + wall_margin + 0.2 {
                        finish_keepouts.push((
                            [px0 - wall_margin, py1 + wall_margin, z_bot],
                            [px1 + wall_margin, part_max_y, wall_top_z],
                        ));
                    }
                    // Elevated interior bosses / islands inside the pocket XY footprint
                    for f in &mesh.faces {
                        if f.is_planar && f.normal[1] > 0.95 && (f.centroid[1] as f64) > z_bot + 0.5
                        {
                            let ix0 = (f.bbox_min[0] as f64) + wall_margin;
                            let ix1 = (f.bbox_max[0] as f64) - wall_margin;
                            let iy0 = -(f.bbox_max[2] as f64) + wall_margin;
                            let iy1 = -(f.bbox_min[2] as f64) - wall_margin;
                            let iz1 = (f.centroid[1] as f64) - wall_margin;
                            if ix1 > ix0 + 0.2
                                && iy1 > iy0 + 0.2
                                && iz1 > z_bot + 0.2
                                && ix0 > px0 + 0.2
                                && ix1 < px1 - 0.2
                                && iy0 > py0 + 0.2
                                && iy1 < py1 - 0.2
                            {
                                finish_keepouts.push(([ix0, iy0, z_bot], [ix1, iy1, iz1]));
                            }
                        }
                    }
                }
            }
            let env_rough = ToolAssemblyEnvelope {
                cutter_radius_mm: 0.5 * t_rough.diameter_mm,
                flute_length_mm: t_rough.flute_length_mm,
                shank_radius_mm: 0.5 * t_rough.diameter_mm,
                shank_length_mm: (t_rough.stickout_mm - t_rough.flute_length_mm).max(8.0),
                holder_radius_mm: 0.5 * t_rough.holder_diameter_mm,
                holder_length_mm: 40.0,
            };
            let mut rep =
                stock.simulate_toolpath_with_keepouts(&rough_moves, &env_rough, &finish_keepouts);
            if let Some(ref rest_moves) = rest_moves_opt {
                let env_fin = ToolAssemblyEnvelope {
                    cutter_radius_mm: 0.5 * t_fin.diameter_mm,
                    flute_length_mm: t_fin.flute_length_mm,
                    shank_radius_mm: 0.5 * t_fin.diameter_mm,
                    shank_length_mm: (t_fin.stickout_mm - t_fin.flute_length_mm).max(8.0),
                    holder_radius_mm: 0.5 * t_fin.holder_diameter_mm,
                    holder_length_mm: 40.0,
                };
                let rest_rep =
                    stock.simulate_toolpath_with_keepouts(rest_moves, &env_fin, &finish_keepouts);
                rep.remaining_volume_mm3 = rest_rep.remaining_volume_mm3;
                rep.removed_volume_mm3 =
                    (rep.initial_volume_mm3 - rep.remaining_volume_mm3).max(0.0);
                rep.rapid_stock_collisions += rest_rep.rapid_stock_collisions;
                rep.holder_shank_collisions += rest_rep.holder_shank_collisions;
                rep.finish_part_gouges += rest_rep.finish_part_gouges;
                rep.max_gouge_depth_mm = rep.max_gouge_depth_mm.max(rest_rep.max_gouge_depth_mm);
                rep.safe_for_simulation = rep.safe_for_simulation && rest_rep.safe_for_simulation;
            }
            tridexel_verification = Some(rep);
        }
    }

    // OP 3B: Helical circular interpolation for large top-accessible internal bores (> MAX_STANDARD_DRILL_DIA)
    // Runs before standard G83 drilling so counterbores (> 16 mm) are cleared ahead of coaxial through-holes.
    let mut emitted_drill_holes: Vec<DetectedHole> = Vec::new();
    let mut next_extra_tool_num = 7u32;
    if config.enable_drilling && !helical_bores.is_empty() {
        let t2 = &tools[1];
        em.begin_tool_op(
            t2.number,
            t2.diameter_mm,
            t2.rpm,
            "M03",
            safe_y,
            true,
            &format!(
                "OP3B: HELIX-ZIRKULARFRAESEN - {} GROSSE BOHRUNGEN MIT {}",
                helical_bores.len(),
                t2.name
            ),
            2,
        );
        let pitch = (config.stepdown_mm * 0.5).clamp(1.5, 3.5);
        let segs_per_rev = 24usize;
        let radial_step = (t2.diameter_mm * config.stepover_ratio.clamp(0.2, 0.7)).max(1.0);
        let max_center_clear_r = (0.35 * t2.diameter_mm).max(0.5);
        for (i, h) in helical_bores.iter().enumerate() {
            let r_outer = (h.diameter_mm * 0.5 - t2.diameter_mm * 0.5).max(0.5);
            let mut pass_radii = Vec::new();
            if h.diameter_mm > 2.0 * t2.diameter_mm * 0.85 && r_outer > max_center_clear_r + 1e-6 {
                let mut r_cur = max_center_clear_r;
                while r_cur < r_outer - 1e-6 && pass_radii.len() < 256 {
                    pass_radii.push(r_cur);
                    r_cur += radial_step;
                }
            }
            pass_radii.push(r_outer);

            let y_top = if config.enable_contour_25d {
                let z_stock_above =
                    em.live_stock
                        .max_stock_in_disk(h.cx, h.cz, h.diameter_mm * 0.5);
                h.top_y.max(z_stock_above) + 1.0
            } else {
                h.top_y + 1.0
            };
            let y_bot = h.top_y - h.depth_mm;
            let revs = ((y_top - y_bot) / pitch).ceil().clamp(1.0, 260.0);
            let total_steps = ((revs as usize) * segs_per_rev).clamp(segs_per_rev, 6144);
            let _ = writeln!(
                em.gcode,
                "(HELIX-BOHRUNG {} D{:.1} R_HELIX={:.2} BAHNEN={} TIEFE={:.1})",
                i + 1,
                h.diameter_mm,
                r_outer,
                pass_radii.len(),
                h.depth_mm
            );
            for r_helix in pass_radii {
                // Rapid above bore start point on concentric helix perimeter
                em.move_to([h.cx + r_helix, safe_y, h.cz], true, t2.feed_mm_min, 2);
                em.move_to(
                    [h.cx + r_helix, y_top, h.cz],
                    false,
                    t2.feed_mm_min * 0.5,
                    2,
                );
                // Helical descent
                for s in 1..=total_steps {
                    let frac = (s as f64) / (total_steps as f64);
                    let ang = 2.0 * std::f64::consts::PI * revs * frac;
                    let px = h.cx + r_helix * ang.cos();
                    let pz = h.cz + r_helix * ang.sin();
                    let py = y_top - (y_top - y_bot) * frac;
                    em.move_to([px, py, pz], false, t2.feed_mm_min * 0.75, 2);
                }
                // Full flat bottom finishing circle
                for s in 1..=segs_per_rev {
                    let ang = 2.0 * std::f64::consts::PI * (s as f64) / (segs_per_rev as f64);
                    let px = h.cx + r_helix * ang.cos();
                    let pz = h.cz + r_helix * ang.sin();
                    em.move_to([px, y_bot, pz], false, t2.feed_mm_min * 0.8, 2);
                }
                // Lead-out to already-cleared bore center before rapid retract
                em.move_to([h.cx, y_bot, h.cz], false, t2.feed_mm_min * 0.8, 2);
                em.retract(safe_y, t2.feed_mm_min, 2);
            }
        }
    }

    // OP 3: Bohrzyklus (G83) grouped by distinct drill diameter for top-accessible bores (<= MAX_STANDARD_DRILL_DIA)
    if config.enable_drilling && !drill_holes.is_empty() {
        let mut group_keys: Vec<i32> = Vec::new();
        let mut grouped: Vec<Vec<DetectedHole>> = Vec::new();
        for h in &drill_holes {
            let key = (h.diameter_mm * 10.0).round() as i32;
            if let Some(pos) = group_keys.iter().position(|&k| k == key) {
                grouped[pos].push(h.clone());
            } else {
                group_keys.push(key);
                grouped.push(vec![h.clone()]);
            }
        }
        let mut global_hole_no = 0usize;
        for (g_idx, grp) in grouped.into_iter().enumerate() {
            let d = (grp[0].diameter_mm * 10.0).round() / 10.0;
            let tool = if g_idx == 0 {
                tools[3].clone()
            } else {
                let tnum = next_extra_tool_num;
                next_extra_tool_num += 1;
                let mut extra = CamTool::with_material(
                    tnum,
                    format!("VHM-Spiralbohrer Ø{d:.1}"),
                    ToolType::Drill,
                    d,
                    2,
                    95.0,
                    0.08,
                    part_doc.material,
                );
                if part_height_mm + 6.0 > extra.stickout_mm {
                    extra.stickout_mm = (part_height_mm + 8.0).min(180.0);
                }
                tools.push(extra.clone());
                extra
            };
            em.begin_tool_op(
                tool.number,
                tool.diameter_mm,
                tool.rpm,
                "M03",
                safe_y,
                true,
                &format!(
                    "OP3: BOHRZYKLUS G83 - {} STANDARD-BOHRUNGEN D{:.1} MIT {}",
                    grp.len(),
                    d,
                    tool.name
                ),
                3,
            );
            for mut h in grp {
                global_hole_no += 1;
                let y_bot = h.top_y - h.depth_mm;
                // When 2.5D roughing is active, lift the G83/CYCLE83/CYCL DEF 200 R-plane only when
                // genuinely unremoved stock sits above `h.top_y + 1.5` (preserving exact nominal
                // hole depth across normal 0.5 mm terrace finishing allowances); when roughing is
                // disabled, keep raw `h.top_y` so unroughed buried-drill safety gates fail closed.
                let eff_top_y = if config.enable_contour_25d {
                    let z_stock_above =
                        em.live_stock
                            .max_stock_in_disk(h.cx, h.cz, 0.5 * tool.diameter_mm);
                    if z_stock_above > h.top_y + 1.5 {
                        z_stock_above
                    } else {
                        h.top_y
                    }
                } else {
                    h.top_y
                };
                let eff_depth_mm = (eff_top_y - y_bot).max(h.depth_mm);
                let r_plane = eff_top_y + 2.0;
                em.move_to([h.cx, safe_y, h.cz], true, tool.feed_mm_min, 3);
                let _ = writeln!(
                    em.gcode,
                    "G83 G98 X{:.3} Y{:.3} Z{:.3} R{:.3} Q4.0 F{:.0} (BOHRUNG {} D{:.1})",
                    h.cx,
                    -h.cz,
                    y_bot,
                    r_plane,
                    tool.feed_mm_min * 0.7,
                    global_hole_no,
                    h.diameter_mm
                );
                let _ = writeln!(em.gcode, "G80");
                em.push_seg(
                    [h.cx as f32, r_plane as f32, h.cz as f32],
                    [h.cx as f32, y_bot as f32, h.cz as f32],
                    false,
                    3,
                );
                em.push_seg(
                    [h.cx as f32, y_bot as f32, h.cz as f32],
                    [h.cx as f32, safe_y as f32, h.cz as f32],
                    true,
                    3,
                );
                em.cut_len += eff_depth_mm;
                em.cut_time_min += eff_depth_mm / (tool.feed_mm_min * 0.7).max(40.0);
                em.cur_cad = [h.cx, safe_y, h.cz];
                h.top_y = eff_top_y;
                h.depth_mm = eff_depth_mm;
                emitted_drill_holes.push(h);
            }
        }
    }

    // OP 2D: Targeted small-tool rest-roughing for narrow deep slots/crevices (e.g. 6 mm collet
    // vulcanization slots) that OP2's Ø10 endmill could not enter, strictly gated on
    // `enable_contour_25d` so unroughed finishing negative safety tests remain 100 % fail-closed.
    if config.enable_contour_25d
        && config.enable_3axis_surface
        && !mesh.positions.is_empty()
        && (mp.bbox_max[1] - mp.bbox_min[1]) > 1.5
    {
        let t_ball = &tools[2];
        let r_ball = t_ball.diameter_mm * 0.5;
        let op4_max_cut_depth = max_allowed_cut_depth_mm(
            4,
            t_ball.diameter_mm,
            t_ball.flute_length_mm,
            t_ball.tool_type,
            Some(config.stepdown_mm.clamp(1.0, 25.0)),
        );
        // Choose a rest flat endmill that fits strictly inside the ball-mill sphere above
        // `tip_y + y_sphere_offset` (guaranteed zero gouge) while covering `r_core_ball`.
        let rest_dia = (t_ball.diameter_mm * 0.80).clamp(3.0, 5.0);
        let rest_r = rest_dia * 0.5;
        let y_sphere_offset = (r_ball - (r_ball * r_ball - rest_r * rest_r).max(0.0).sqrt()) + 0.15;
        let r_ball_core = (r_ball * 0.55)
            .max(0.55 * em.live_stock.dx.max(em.live_stock.dz))
            .min(r_ball);
        let rest_trigger_depth = (op4_max_cut_depth - 0.75).max(2.5);

        let lines = 12usize;
        let samples = 24usize;
        let dx_s = (mp.bbox_max[0] - mp.bbox_min[0]).max(1.0);
        let dz_s = (mp.bbox_max[2] - mp.bbox_min[2]).max(1.0);
        let y_hi = mp.bbox_max[1] + 5.0;

        // Probe exact OP4 raster points & segment midpoints for unroughed crevices deeper than ap_max
        let mut unroughed_pts: Vec<[f64; 3]> = Vec::new();
        for iz in 0..=lines {
            let z = mp.bbox_min[2] + dz_s * (iz as f64) / (lines as f64);
            let rev = iz % 2 == 1;
            let mut prev_x: Option<f64> = None;
            for step in 0..=samples {
                let ix = if rev { samples - step } else { step };
                let x = mp.bbox_min[0] + dx_s * (ix as f64) / (samples as f64);
                let mut probe_xs = vec![x];
                if let Some(px) = prev_x {
                    probe_xs.insert(0, 0.5 * (px + x));
                }
                for qx in probe_xs {
                    if let Some(tip_y) = ball_mill_safe_tip_y(mesh, qx, z, r_ball, y_hi) {
                        let cur_stock = em.live_stock.max_stock_in_disk(qx, z, r_ball_core);
                        if cur_stock - tip_y > rest_trigger_depth {
                            unroughed_pts.push([qx, tip_y + y_sphere_offset, z]);
                        }
                    }
                }
                prev_x = Some(x);
            }
        }

        if !unroughed_pts.is_empty() {
            let tnum = next_extra_tool_num;
            next_extra_tool_num += 1;
            let mut t_rest = CamTool::with_material(
                tnum,
                format!("Restmaterial-Schaftfräser Ø{rest_dia:.1} Z3"),
                ToolType::EndMill,
                rest_dia,
                3,
                130.0,
                0.04,
                part_doc.material,
            );
            if part_height_mm + 6.0 > t_rest.stickout_mm {
                t_rest.stickout_mm = (part_height_mm + 8.0).min(180.0);
            }
            tools.push(t_rest.clone());
            em.begin_tool_op(
                t_rest.number,
                t_rest.diameter_mm,
                t_rest.rpm,
                "M03",
                safe_y,
                true,
                &format!("OP2D: RESTMATERIAL-NUTSCHRUPPEN - {}", t_rest.name),
                2,
            );
            let rest_stepdown = config.stepdown_mm.clamp(1.0, 4.0);
            for [qx, y_target, qz] in unroughed_pts {
                let cur_stock = em.live_stock.max_stock_in_disk(qx, qz, rest_r);
                if cur_stock <= y_target + 0.25 {
                    continue;
                }
                em.move_to([qx, safe_y, qz], true, t_rest.feed_mm_min, 2);
                let mut y_lvl = (cur_stock - rest_stepdown).max(y_target);
                loop {
                    em.move_to([qx, y_lvl, qz], false, t_rest.feed_mm_min * 0.5, 2);
                    if y_lvl <= y_target + 0.05 {
                        break;
                    }
                    y_lvl = (y_lvl - rest_stepdown).max(y_target);
                }
                em.retract(safe_y, t_rest.feed_mm_min, 2);
            }
        }
    }

    // Build OP 3C tapping operations for all detected internal threads across ALL axes (X, Y, Z & tilted)
    let mut tilted_ops: Vec<TiltedPlaneOp> = Vec::new();
    let vc_tap = tapping_vc_for_material(part_doc.material);
    let tap_ops: Vec<TapOp> = detected_threads
        .iter()
        .filter(|th| {
            th.is_internal
                && th.pitch_mm > 0.1
                && th.nominal_dia_mm > 1.0
                && matches!(
                    th.source,
                    ThreadDetectionSource::ExplicitFeature | ThreadDetectionSource::Modeled3DHelix
                )
        })
        .map(|th| {
            let len = (th.axis_dir[0].powi(2) + th.axis_dir[1].powi(2) + th.axis_dir[2].powi(2))
                .sqrt()
                .max(1e-9);
            let raw_u = [
                th.axis_dir[0] / len,
                th.axis_dir[1] / len,
                th.axis_dir[2] / len,
            ];
            let depth_mm = th.length_mm.clamp(2.0, 150.0);
            let u = orient_tap_axis_toward_opening(mesh, th.axis_origin, raw_u, depth_mm);
            // Note: u[1] < -0.92 is a bottom-up (-Y) blind bore, which ALSO requires 3+2 180-deg tilt!
            let is_tilted = u[1] < 0.92;
            let mn_x = u[0];
            let mn_y = -u[2];
            let mn_z = u[1];
            let euler = if is_tilted {
                compute_3plus2_euler_angles([mn_x, mn_y, mn_z], None)
            } else {
                TiltedEulerAngles {
                    fanuc_i_deg: 0.0,
                    fanuc_j_deg: 0.0,
                    fanuc_k_deg: 0.0,
                    rot_x_deg: 0.0,
                    rot_y_deg: 0.0,
                    rot_z_deg: 0.0,
                }
            };
            let rpm = ((1000.0 * vc_tap) / (std::f64::consts::PI * th.nominal_dia_mm.max(1.0)))
                .round()
                .clamp(150.0, 2500.0) as u32;
            // Exact synchronized tapping feed F = S * pitch_mm
            let feed_mm_min = (rpm as f64) * th.pitch_mm;
            let (mc_x, mc_y, mc_z, top_z_mc) = if is_tilted {
                let entry_cad = [
                    th.axis_origin[0] + u[0] * (0.5 * depth_mm),
                    th.axis_origin[1] + u[1] * (0.5 * depth_mm),
                    th.axis_origin[2] + u[2] * (0.5 * depth_mm),
                ];
                (entry_cad[0], -entry_cad[2], entry_cad[1], 0.0)
            } else {
                let top_y = (th.axis_origin[1] + 0.5 * depth_mm).min(mp.bbox_max[1]);
                (th.axis_origin[0], -th.axis_origin[2], top_y, top_y)
            };
            TapOp {
                face_id: th.face_id,
                designation: sanitize_nc_comment_text(&th.designation),
                pitch_mm: th.pitch_mm,
                depth_mm,
                left_hand: th.left_hand,
                is_tilted,
                cad_origin: th.axis_origin,
                cad_dir: u,
                mc_x,
                mc_y,
                mc_z,
                top_z_mc,
                local_clear_z_mm: 25.0,
                euler,
                rpm,
                feed_mm_min,
            }
        })
        .collect();

    // OP 3C: Synchronized Rigid Tapping (G84 RH / G74 LH / CYCLE84 / CYCL DEF 207) grouped by (designation, left_hand)
    let mut emitted_tap_ops: Vec<TapOp> = Vec::new();
    let mut extra_safety_tap_tools: Vec<CamTool> = Vec::new();
    if config.enable_drilling && !tap_ops.is_empty() {
        let mut tap_keys: Vec<(String, bool)> = Vec::new();
        let mut tap_groups: Vec<Vec<TapOp>> = Vec::new();
        for tap in &tap_ops {
            let key = (tap.designation.trim().to_ascii_uppercase(), tap.left_hand);
            if let Some(pos) = tap_keys.iter().position(|k| *k == key) {
                tap_groups[pos].push(tap.clone());
            } else {
                tap_keys.push(key);
                tap_groups.push(vec![tap.clone()]);
            }
        }
        let tap_base_tnum = next_extra_tool_num.max(16);
        let mut tap_idx_global = 0usize;
        for (g_idx, grp) in tap_groups.into_iter().enumerate() {
            let lead = &grp[0];
            let tool_num: u32 = if g_idx == 0 {
                6
            } else {
                tap_base_tnum + (g_idx as u32 - 1)
            };
            let est_dia = detected_threads
                .iter()
                .find(|t| sanitize_nc_comment_text(&t.designation) == lead.designation)
                .map(|t| t.nominal_dia_mm)
                .unwrap_or(8.0);
            let mut tap_tool = CamTool::with_material(
                tool_num,
                format!("Gewindebohrer {}", lead.designation),
                ToolType::Drill,
                est_dia,
                3,
                18.0,
                lead.pitch_mm,
                part_doc.material,
            );
            if part_height_mm + 6.0 > tap_tool.stickout_mm {
                tap_tool.stickout_mm = (part_height_mm + 8.0).min(180.0);
            }
            extra_safety_tap_tools.push(tap_tool);
            let spindle_dir = if lead.left_hand { "M04" } else { "M03" };
            let tap_cycle = if lead.left_hand { "G74" } else { "G84" };
            em.begin_tool_op(
                tool_num,
                est_dia,
                lead.rpm,
                spindle_dir,
                safe_y,
                true,
                &format!(
                    "OP3C: GEWINDEBOHREN - {} INNENGEWINDE, GEWINDEBOHRER {} P={:.2}{}",
                    grp.len(),
                    lead.designation,
                    lead.pitch_mm,
                    if lead.left_hand { " LH" } else { "" }
                ),
                3,
            );
            for mut tap in grp {
                tap_idx_global += 1;
                if tap.is_tilted {
                    tilted_ops.push(TiltedPlaneOp {
                        face_id: tap.face_id,
                        mc_x: tap.mc_x,
                        mc_y: tap.mc_y,
                        mc_z: tap.mc_z,
                        euler: tap.euler,
                    });
                    let p_entry_f = [
                        tap.cad_origin[0] + tap.cad_dir[0] * (0.5 * tap.depth_mm),
                        tap.cad_origin[1] + tap.cad_dir[1] * (0.5 * tap.depth_mm),
                        tap.cad_origin[2] + tap.cad_dir[2] * (0.5 * tap.depth_mm),
                    ];
                    let tap_radial_margin = 0.5 * est_dia + allow + 5.0;
                    let local_clear_z = tilted_axis_stock_clearance_mm(
                        p_entry_f,
                        tap.cad_dir,
                        stock_min,
                        stock_max,
                        safe_y,
                        25.0,
                        tap_radial_margin,
                    );
                    tap.local_clear_z_mm = local_clear_z;
                    let p_clear_f = [
                        p_entry_f[0] + tap.cad_dir[0] * local_clear_z,
                        p_entry_f[1] + tap.cad_dir[1] * local_clear_z,
                        p_entry_f[2] + tap.cad_dir[2] * local_clear_z,
                    ];
                    let p_r_f = [
                        p_entry_f[0] + tap.cad_dir[0] * 2.0,
                        p_entry_f[1] + tap.cad_dir[1] * 2.0,
                        p_entry_f[2] + tap.cad_dir[2] * 2.0,
                    ];
                    let p_bottom_f = [
                        tap.cad_origin[0] - tap.cad_dir[0] * (0.5 * tap.depth_mm),
                        tap.cad_origin[1] - tap.cad_dir[1] * (0.5 * tap.depth_mm),
                        tap.cad_origin[2] - tap.cad_dir[2] * (0.5 * tap.depth_mm),
                    ];
                    let top_safe_y = safe_y.max(p_clear_f[1]);
                    let bottom_up_only =
                        tap.cad_dir[1] < -0.15 && tap.cad_dir[0].hypot(tap.cad_dir[2]) <= 0.15;
                    let p_approach_top = if bottom_up_only {
                        [stock_min[0] - tap_radial_margin, top_safe_y, p_clear_f[2]]
                    } else {
                        [p_clear_f[0], top_safe_y, p_clear_f[2]]
                    };

                    em.retract(top_safe_y, tap.feed_mm_min, 3);
                    em.move_to(p_approach_top, true, tap.feed_mm_min, 3);
                    if bottom_up_only {
                        em.move_to(
                            [stock_min[0] - tap_radial_margin, p_clear_f[1], p_clear_f[2]],
                            true,
                            tap.feed_mm_min,
                            3,
                        );
                    }
                    let _ = writeln!(
                        em.gcode,
                        "G68.2 X{:.3} Y{:.3} Z{:.3} I{:.3} J{:.3} K{:.3} (GEWINDE {} #{})",
                        tap.mc_x,
                        tap.mc_y,
                        tap.mc_z,
                        tap.euler.fanuc_i_deg,
                        tap.euler.fanuc_j_deg,
                        tap.euler.fanuc_k_deg,
                        tap.designation,
                        tap_idx_global
                    );
                    let _ = writeln!(em.gcode, "G53.1 (WERKZEUGACHSE AUSRICHTEN)");
                    em.active_axis_mc = [tap.cad_dir[0], -tap.cad_dir[2], tap.cad_dir[1]];
                    em.move_tilted(
                        p_clear_f,
                        [0.0, 0.0, local_clear_z],
                        true,
                        tap.feed_mm_min,
                        3,
                    );
                    // Controlled G01 feed approach from stock-clear plane to R2.0 bore mouth
                    // so rapid G00 never plunges into remaining workpiece stock near the wall.
                    em.move_tilted(
                        p_r_f,
                        [0.0, 0.0, 2.0],
                        false,
                        (tap.feed_mm_min * 0.75).max(150.0),
                        3,
                    );
                    let _ = writeln!(em.gcode, "M29 S{}", tap.rpm);
                    let _ = writeln!(
                        em.gcode,
                        "{tap_cycle} G99 X0.000 Y0.000 Z-{:.3} R2.000 F{:.2} (GEWINDE {} P={:.2}{})",
                        tap.depth_mm,
                        tap.feed_mm_min,
                        tap.designation,
                        tap.pitch_mm,
                        if tap.left_hand { " LH" } else { "" }
                    );
                    let _ = writeln!(em.gcode, "G80");
                    let p_clear = [
                        p_clear_f[0] as f32,
                        p_clear_f[1] as f32,
                        p_clear_f[2] as f32,
                    ];
                    let p_r = [p_r_f[0] as f32, p_r_f[1] as f32, p_r_f[2] as f32];
                    let p_bottom = [
                        p_bottom_f[0] as f32,
                        p_bottom_f[1] as f32,
                        p_bottom_f[2] as f32,
                    ];
                    // G84 starts at R2.0 (reached via G01 above), taps to -depth, and feeds back to R2.0.
                    em.push_seg(p_r, p_bottom, false, 3);
                    em.push_seg(p_bottom, p_r, false, 3);
                    em.cur_cad = p_r_f;
                    // Safe clearance retract along tilted tool axis BEFORE cancelling G69 / homing rotaries
                    let _ = writeln!(em.gcode, "G00 Z{:.3}", local_clear_z);
                    em.push_seg(p_r, p_clear, true, 3);
                    em.cur_cad = p_clear_f;
                    let _ = writeln!(em.gcode, "G69 (ENDE GEWINDE-ANSTELLUNG {})", tap_idx_global);
                    em.active_axis_mc = [0.0, 0.0, 1.0];
                    if bottom_up_only {
                        em.move_to(
                            [stock_min[0] - tap_radial_margin, p_clear_f[1], p_clear_f[2]],
                            true,
                            tap.feed_mm_min,
                            3,
                        );
                    }
                    // Force real global retract to safe_y after G69 (em.cur_cad holds true world p_clear_f!)
                    let global_retract_pt = [em.cur_cad[0], top_safe_y, em.cur_cad[2]];
                    if (em.cur_cad[1] - top_safe_y).abs() > 1e-4 {
                        em.retract(top_safe_y, tap.feed_mm_min, 3);
                    } else {
                        let _ = writeln!(em.gcode, "G00 Z{:.3}", top_safe_y);
                        em.cur_cad = global_retract_pt;
                    }
                    let _ = writeln!(em.gcode, "G00 A0.0 B0.0 C0.0");
                } else {
                    let cx = tap.cad_origin[0];
                    let cz = tap.cad_origin[2];
                    let y_bot = tap.top_z_mc - tap.depth_mm;
                    let z_stock_above = em.live_stock.max_stock_in_disk(cx, cz, 0.5 * est_dia);
                    let eff_top_y = tap.top_z_mc.max(z_stock_above);
                    let r_plane = eff_top_y + 2.0;
                    em.move_to([cx, safe_y, cz], true, tap.feed_mm_min, 3);
                    let _ = writeln!(em.gcode, "M29 S{}", tap.rpm);
                    let _ = writeln!(
                        em.gcode,
                        "{tap_cycle} G98 X{:.3} Y{:.3} Z{:.3} R{:.3} F{:.2} (GEWINDE {} P={:.2}{})",
                        tap.mc_x,
                        tap.mc_y,
                        y_bot,
                        r_plane,
                        tap.feed_mm_min,
                        tap.designation,
                        tap.pitch_mm,
                        if tap.left_hand { " LH" } else { "" }
                    );
                    let _ = writeln!(em.gcode, "G80");
                    em.push_seg(
                        [cx as f32, r_plane as f32, cz as f32],
                        [cx as f32, y_bot as f32, cz as f32],
                        false,
                        3,
                    );
                    em.push_seg(
                        [cx as f32, y_bot as f32, cz as f32],
                        [cx as f32, safe_y as f32, cz as f32],
                        true,
                        3,
                    );
                    em.cur_cad = [cx, safe_y, cz];
                    tap.top_z_mc = eff_top_y;
                    tap.depth_mm = (eff_top_y - y_bot).max(tap.depth_mm);
                }
                em.cut_len += tap.depth_mm * 2.0;
                em.cut_time_min += (tap.depth_mm * 2.0) / tap.feed_mm_min.max(40.0);
                emitted_tap_ops.push(tap);
            }
        }
    }

    // OP 4: 3-Achs-Abzeilen (Parallel ball-mill raster with surface-normal offset & drop-cutter gouge protection)
    if config.enable_3axis_surface && !mesh.positions.is_empty() {
        let t3 = &tools[2];
        em.begin_tool_op(
            t3.number,
            t3.diameter_mm,
            t3.rpm,
            "M03",
            safe_y,
            true,
            &format!("OP4: 3-ACHS SCHLICHT-ABZEILEN - {}", t3.name),
            4,
        );

        let lines = 12usize;
        let samples = 24usize;
        let dx = (mp.bbox_max[0] - mp.bbox_min[0]).max(1.0);
        let dz = (mp.bbox_max[2] - mp.bbox_min[2]).max(1.0);
        let y_hi = mp.bbox_max[1] + 5.0;
        let r_ball = t3.diameter_mm * 0.5;

        for iz in 0..=lines {
            let z = mp.bbox_min[2] + dz * (iz as f64) / (lines as f64);
            let rev = iz % 2 == 1;
            let mut engaged = false;
            let mut prev_pt: Option<[f64; 3]> = None;
            for step in 0..=samples {
                let ix = if rev { samples - step } else { step };
                let x = mp.bbox_min[0] + dx * (ix as f64) / (samples as f64);
                if let Some(tip_y) = ball_mill_safe_tip_y(mesh, x, z, r_ball, y_hi) {
                    let pt = [x, tip_y, z];
                    if !engaged {
                        em.move_to([x, safe_y, z], true, t3.feed_mm_min, 4);
                        em.move_to(pt, false, t3.feed_mm_min * 0.6, 4);
                        engaged = true;
                    } else if let Some(prev) = prev_pt {
                        let mid_x = 0.5 * (prev[0] + pt[0]);
                        let mid_safe = ball_mill_safe_tip_y(mesh, mid_x, z, r_ball, y_hi)
                            .unwrap_or(prev[1].max(pt[1]));
                        if pt[1] > prev[1] + 0.4 {
                            // Step UP: retract vertically first so ball clears vertical boss corner
                            let climb_y = pt[1].max(mid_safe);
                            em.move_to([prev[0], climb_y, z], false, t3.feed_mm_min * 0.7, 4);
                            em.move_to([pt[0], climb_y, z], false, t3.feed_mm_min, 4);
                            if (climb_y - pt[1]).abs() > 0.05 {
                                em.move_to(pt, false, t3.feed_mm_min * 0.7, 4);
                            }
                        } else if pt[1] < prev[1] - 0.4 {
                            // Step DOWN: clear ledge horizontally first before descending
                            let clear_y = prev[1].max(mid_safe);
                            if clear_y > prev[1] + 0.05 {
                                em.move_to([prev[0], clear_y, z], false, t3.feed_mm_min * 0.7, 4);
                            }
                            em.move_to([pt[0], clear_y, z], false, t3.feed_mm_min, 4);
                            em.move_to(pt, false, t3.feed_mm_min * 0.6, 4);
                        } else if mid_safe > 0.5 * (prev[1] + pt[1]) + 0.05 {
                            // Convex crest: lift over midpoint so chord never gouges surface
                            em.move_to([mid_x, mid_safe, z], false, t3.feed_mm_min, 4);
                            em.move_to(pt, false, t3.feed_mm_min, 4);
                        } else {
                            em.move_to(pt, false, t3.feed_mm_min, 4);
                        }
                    } else {
                        em.move_to(pt, false, t3.feed_mm_min, 4);
                    }
                    prev_pt = Some(pt);
                } else if engaged {
                    em.retract(safe_y, t3.feed_mm_min, 4);
                    engaged = false;
                    prev_pt = None;
                }
            }
            if engaged {
                em.retract(safe_y, t3.feed_mm_min, 4);
            }
        }
    }

    // OP 5: 5-Achs-Anstellung (3+2 Indexed Tilted Planar Faces on exact local (u, v, n) frame)
    // Pre-screen candidate tilted faces for unobstructed +normal accessibility (skips internal
    // slot bevels and inward-facing chamfers whose G00 tilted approach would collide with solid
    // bosses or unremoved stock).
    let t5 = &tools[4];
    let op5_max_cut_depth = max_allowed_cut_depth_mm(
        5,
        t5.diameter_mm,
        t5.flute_length_mm,
        t5.tool_type,
        Some(config.stepdown_mm.clamp(1.0, 25.0)),
    );
    let op5_r_tool = t5.diameter_mm * 0.5;
    let op5_r_holder = t5.holder_diameter_mm * 0.5;
    let op5_stickout = t5.stickout_mm;
    let op5_margin = op5_r_tool + allow + 5.0;

    struct ValidatedOp5Face<'a> {
        face: &'a hainbuch_kernel::FaceInfo,
        n: [f64; 3],
        euler: TiltedEulerAngles,
        half_u: f64,
        step_v: f64,
        ln_clear: f64,
        p1: [f64; 3],
        p2: [f64; 3],
        p3: [f64; 3],
        p4: [f64; 3],
        entry_clear: [f64; 3],
        approach: [f64; 3],
        depart: [f64; 3],
        exit_clear: [f64; 3],
        top_safe_y: f64,
    }

    let mut selected_op5_faces: Vec<ValidatedOp5Face<'_>> = Vec::new();
    if config.enable_5axis_indexed {
        for f in mesh.faces.iter().filter(|f| {
            f.is_planar && f.normal[1] > 0.08 && f.normal[1] < 0.97 && f.area_mm2 > 20.0
        }) {
            if selected_op5_faces.len() >= 4 {
                break;
            }
            let nlen = ((f.normal[0] as f64).powi(2)
                + (f.normal[1] as f64).powi(2)
                + (f.normal[2] as f64).powi(2))
            .sqrt()
            .max(1e-9);
            let nx = f.normal[0] as f64 / nlen;
            let ny = f.normal[1] as f64 / nlen;
            let nz = f.normal[2] as f64 / nlen;
            let mn_x = nx;
            let mn_y = -nz;
            let mn_z = ny;

            let ref_v = if ny.abs() < 0.9 {
                [0.0_f64, 1.0, 0.0]
            } else {
                [1.0, 0.0, 0.0]
            };
            let ux_raw = ref_v[1] * nz - ref_v[2] * ny;
            let uy_raw = ref_v[2] * nx - ref_v[0] * nz;
            let uz_raw = ref_v[0] * ny - ref_v[1] * nx;
            let ulen = (ux_raw * ux_raw + uy_raw * uy_raw + uz_raw * uz_raw)
                .sqrt()
                .max(1e-9);
            let u = [ux_raw / ulen, uy_raw / ulen, uz_raw / ulen];
            let v = [
                ny * u[2] - nz * u[1],
                nz * u[0] - nx * u[2],
                nx * u[1] - ny * u[0],
            ];
            let u_mc = [u[0], -u[2], u[1]];
            let euler = compute_3plus2_euler_angles([mn_x, mn_y, mn_z], Some(u_mc));

            let cx = f.centroid[0] as f64;
            let cy = f.centroid[1] as f64;
            let cz = f.centroid[2] as f64;
            let span = (f.area_mm2.sqrt() * 0.35).clamp(4.0, 25.0);
            let half_u = 0.5 * span;
            let step_v = 0.25 * span;
            let eval_plane = |lu: f64, lv: f64, ln: f64| -> [f64; 3] {
                [
                    cx + u[0] * lu + v[0] * lv + nx * ln,
                    cy + u[1] * lu + v[1] * lv + ny * ln,
                    cz + u[2] * lu + v[2] * lv + nz * ln,
                ]
            };
            let p1 = eval_plane(-half_u, -step_v, 0.0);
            let p2 = eval_plane(half_u, -step_v, 0.0);
            let p3 = eval_plane(half_u, step_v, 0.0);
            let p4 = eval_plane(-half_u, step_v, 0.0);

            // Reject internal/recessed tilted faces obstructed along +normal by solid part geometry
            if mesh.indices.len() >= 3 {
                let n_dir = [nx, ny, nz];
                let probes = [
                    [cx + nx * 0.4, cy + ny * 0.4, cz + nz * 0.4],
                    [p1[0] + nx * 0.4, p1[1] + ny * 0.4, p1[2] + nz * 0.4],
                    [p2[0] + nx * 0.4, p2[1] + ny * 0.4, p2[2] + nz * 0.4],
                    [p3[0] + nx * 0.4, p3[1] + ny * 0.4, p3[2] + nz * 0.4],
                    [p4[0] + nx * 0.4, p4[1] + ny * 0.4, p4[2] + nz * 0.4],
                ];
                if probes
                    .iter()
                    .any(|&orig| count_mesh_ray_hits(mesh, orig, n_dir) > 0)
                {
                    continue;
                }
            }

            let ln_clear_min = tilted_axis_stock_clearance_mm(
                p1,
                [nx, ny, nz],
                stock_min,
                stock_max,
                safe_y,
                25.0,
                op5_margin,
            )
            .max(tilted_axis_stock_clearance_mm(
                p4,
                [nx, ny, nz],
                stock_min,
                stock_max,
                safe_y,
                25.0,
                op5_margin,
            ));
            let ln_clear_vert =
                (((safe_y - p1[1]) / ny).max((safe_y - p4[1]) / ny)).clamp(ln_clear_min, 200.0);

            let mut chosen: Option<ValidatedOp5Face<'_>> = None;
            for &ln_cand in &[ln_clear_min, ln_clear_vert] {
                let entry_clear = eval_plane(-half_u, -step_v, ln_cand);
                let approach = eval_plane(-half_u, -step_v, 8.0);
                let depart = eval_plane(-half_u, step_v, 8.0);
                let exit_clear = eval_plane(-half_u, step_v, ln_cand);
                let top_safe_y = safe_y.max(entry_clear[1]).max(exit_clear[1]);
                let entry_top = [entry_clear[0], top_safe_y, entry_clear[2]];
                let exit_top = [exit_clear[0], top_safe_y, exit_clear[2]];

                let entry_rapid_ok = ![(entry_top, entry_clear), (entry_clear, approach)]
                    .iter()
                    .any(|&(a, b)| {
                        em.live_stock.segment_has_rapid_or_holder_collision(
                            a,
                            b,
                            op5_r_tool,
                            op5_r_holder,
                            op5_stickout,
                        )
                    });
                let cut_and_exit_ok = if entry_rapid_ok {
                    let mut sim_stock = em.live_stock.clone();
                    let mut cuts_ok = true;
                    for &(a, b) in &[(approach, p1), (p1, p2), (p2, p3), (p3, p4)] {
                        if sim_stock.segment_cut_exceeds_depth_or_holder(
                            a,
                            b,
                            op5_r_tool,
                            op5_r_holder,
                            op5_stickout,
                            op5_max_cut_depth,
                        ) {
                            cuts_ok = false;
                            break;
                        }
                        sim_stock.apply_cut_segment(
                            [a[0] as f32, a[1] as f32, a[2] as f32],
                            [b[0] as f32, b[1] as f32, b[2] as f32],
                            op5_r_tool,
                        );
                    }
                    cuts_ok
                        && ![(p4, depart), (depart, exit_clear), (exit_clear, exit_top)]
                            .iter()
                            .any(|&(a, b)| {
                                sim_stock.segment_has_rapid_or_holder_collision(
                                    a,
                                    b,
                                    op5_r_tool,
                                    op5_r_holder,
                                    op5_stickout,
                                )
                            })
                } else {
                    false
                };
                if cut_and_exit_ok {
                    chosen = Some(ValidatedOp5Face {
                        face: f,
                        n: [nx, ny, nz],
                        euler,
                        half_u,
                        step_v,
                        ln_clear: ln_cand,
                        p1,
                        p2,
                        p3,
                        p4,
                        entry_clear,
                        approach,
                        depart,
                        exit_clear,
                        top_safe_y,
                    });
                    break;
                }
            }
            if let Some(valid) = chosen {
                selected_op5_faces.push(valid);
            }
        }
    }
    if config.enable_5axis_indexed && !selected_op5_faces.is_empty() {
        em.begin_tool_op(
            t5.number,
            t5.diameter_mm,
            t5.rpm,
            "M03",
            safe_y,
            true,
            &format!(
                "OP5: 5-ACHS ANSTELLUNG 3+2 - {} GENEIGTE FLAECHEN",
                selected_op5_faces.len()
            ),
            5,
        );
        for (idx, item) in selected_op5_faces.iter().enumerate() {
            let f = item.face;
            let [nx, ny, nz] = item.n;
            let mn_x = nx;
            let mn_y = -nz;
            let mn_z = ny;
            let euler = item.euler;
            let cx = f.centroid[0] as f64;
            let cy = f.centroid[1] as f64;
            let cz = f.centroid[2] as f64;
            let op_meta = TiltedPlaneOp {
                face_id: f.id,
                mc_x: cx,
                mc_y: -cz,
                mc_z: cy,
                euler,
            };
            tilted_ops.push(op_meta);

            let half_u = item.half_u;
            let step_v = item.step_v;
            let ln_clear = item.ln_clear;
            let p1 = item.p1;
            let p2 = item.p2;
            let p3 = item.p3;
            let p4 = item.p4;
            let entry_clear = item.entry_clear;
            let approach = item.approach;
            let depart = item.depart;
            let exit_clear = item.exit_clear;
            let top_safe_y = item.top_safe_y;

            // Safe retract and position above tilted entry in global machine coordinates BEFORE G68.2
            em.retract(top_safe_y, t5.feed_mm_min, 5);
            em.move_to(
                [entry_clear[0], top_safe_y, entry_clear[2]],
                true,
                t5.feed_mm_min,
                5,
            );
            let _ = writeln!(
                em.gcode,
                "G68.2 X{:.3} Y{:.3} Z{:.3} I{:.3} J{:.3} K{:.3} (FLAECHE #{})",
                op_meta.mc_x,
                op_meta.mc_y,
                op_meta.mc_z,
                euler.fanuc_i_deg,
                euler.fanuc_j_deg,
                euler.fanuc_k_deg,
                f.id
            );
            let _ = writeln!(em.gcode, "G53.1 (WERKZEUGACHSE AUSRICHTEN)");
            em.active_axis_mc = [mn_x, mn_y, mn_z];

            // While G68.2 / CYCLE800 / PLANE SPATIAL is active, emit strictly LOCAL tilted-plane (lu, lv, ln)
            // coordinates to G-code (origin at face centroid, local Z = face normal), while storing exact
            // true 3D tool-tip CAD positions in `em.segments` for 3D visualization & envelope validation.
            em.move_tilted(
                entry_clear,
                [-half_u, -step_v, ln_clear],
                true,
                t5.feed_mm_min,
                5,
            );
            em.move_tilted(approach, [-half_u, -step_v, 8.0], true, t5.feed_mm_min, 5);
            em.move_tilted(p1, [-half_u, -step_v, 0.0], false, t5.feed_mm_min * 0.6, 5);
            em.move_tilted(p2, [half_u, -step_v, 0.0], false, t5.feed_mm_min * 0.75, 5);
            em.move_tilted(p3, [half_u, step_v, 0.0], false, t5.feed_mm_min * 0.75, 5);
            em.move_tilted(p4, [-half_u, step_v, 0.0], false, t5.feed_mm_min * 0.75, 5);
            em.move_tilted(depart, [-half_u, step_v, 8.0], true, t5.feed_mm_min, 5);
            // Retract clear of stock envelope along tilted tool axis BEFORE G69 / PLANE RESET TURN FMAX!
            em.move_tilted(
                exit_clear,
                [-half_u, step_v, ln_clear],
                true,
                t5.feed_mm_min,
                5,
            );
            let _ = writeln!(em.gcode, "G69 (ENDE ANSTELLUNG {})", idx + 1);
            em.active_axis_mc = [0.0, 0.0, 1.0];
            if (em.cur_cad[1] - top_safe_y).abs() > 1e-4 {
                em.retract(top_safe_y, t5.feed_mm_min, 5);
            } else {
                let _ = writeln!(em.gcode, "G00 Z{:.3}", top_safe_y);
            }
            let _ = writeln!(em.gcode, "G00 A0.0 B0.0 C0.0");
        }
    }

    let _ = writeln!(em.gcode, "\nM09");
    let _ = writeln!(em.gcode, "M05");
    let _ = writeln!(em.gcode, "G80 G40 G49");
    let _ = writeln!(em.gcode, "G00 Z{:.3}", safe_y + 20.0);
    let _ = writeln!(em.gcode, "G00 X0.000 Y0.000");
    let _ = writeln!(em.gcode, "M30");
    let _ = writeln!(em.gcode, "%");

    // Safety validation: exact continuous swept-capsule 2.5D stock, unremoved-stock engagement,
    // holder, fixture & target-solid gouge checks
    let mut safety_tools = tools.clone();
    safety_tools.extend(extra_safety_tap_tools);
    let mut safety = validate_toolpath_safety_detailed(
        &em.segments,
        Some(&em.seg_tool_nums),
        Some(&em.seg_axes_mc),
        &safety_tools,
        stock_min,
        stock_max,
        config.machine_envelope,
        &config.fixtures,
        Some(config.stepdown_mm.clamp(1.0, 25.0)),
    );
    safety.apply_gouge_warnings(check_ball_mill_gouges(
        &em.segments,
        mesh,
        tools[2].diameter_mm * 0.5,
        0.25,
    ));

    let final_gcode = postprocess_gcode(
        &em.gcode,
        &part_doc.name,
        &tools,
        &emitted_drill_holes,
        &emitted_tap_ops,
        &tilted_ops,
        safe_y,
        stock_min,
        stock_max,
        config.post_processor,
    );
    safety.postprocessor_warnings =
        validate_postprocessor_output(&final_gcode, config.post_processor);
    if !safety.postprocessor_warnings.is_empty() {
        safety.envelope_checks_passed = false;
    }
    safety.controller_modal_errors =
        validate_controller_modal_states(&final_gcode, config.post_processor);
    if !safety.controller_modal_errors.is_empty() {
        safety.envelope_checks_passed = false;
    }

    // CAM 2.0 postprocessor syntax verification + 5-axis kinematics & pole-singularity validation
    let rtcp_ctrl = match config.post_processor {
        PostProcessor::IsoFanuc => RtcpController::FanucG434,
        PostProcessor::Siemens840D => RtcpController::SiemensTraori,
        PostProcessor::HeidenhainTnc => RtcpController::HeidenhainM128,
    };
    match verify_nc_program_syntax(&final_gcode, rtcp_ctrl) {
        Ok(blocks) => {
            safety.nc_syntax_verified_blocks = blocks;
        }
        Err(errs) => {
            safety.nc_syntax_errors = errs;
            safety.envelope_checks_passed = false;
        }
    }
    if !em.segments.is_empty() {
        let kin_model = MachineKinematicsModel {
            name: "Hainbuch 5-Achs Kinematik (Envelope-gekoppelt)".into(),
            kind: MachineKinematicsKind::TableTableBC,
            controller: rtcp_ctrl,
            x_limits_mm: [config.machine_envelope.x_min, config.machine_envelope.x_max],
            y_limits_mm: [config.machine_envelope.y_min, config.machine_envelope.y_max],
            z_limits_mm: [config.machine_envelope.z_min, config.machine_envelope.z_max],
            tilt_limits_deg: [-120.0, 120.0],
            rotary_limits_deg: [-360.0, 360.0],
        };
        let mut kin_moves = Vec::with_capacity(em.segments.len() + 1);
        for (i, seg) in em.segments.iter().enumerate() {
            let axis = em.seg_axes_mc.get(i).copied().unwrap_or([0.0, 0.0, 1.0]);
            if i == 0 {
                kin_moves.push(ToolpathMove5Ax {
                    rapid: seg.rapid,
                    x: seg.from_cad[0] as f64,
                    y: -(seg.from_cad[2] as f64),
                    z: seg.from_cad[1] as f64,
                    axis,
                    feed_mm_min: 1000.0,
                });
            }
            kin_moves.push(ToolpathMove5Ax {
                rapid: seg.rapid,
                x: seg.to_cad[0] as f64,
                y: -(seg.to_cad[2] as f64),
                z: seg.to_cad[1] as f64,
                axis,
                feed_mm_min: 1000.0,
            });
        }
        let kin_rep = validate_5axis_kinematics(&kin_model, &kin_moves);
        if !kin_rep.passed {
            safety.envelope_checks_passed = false;
        }
        safety.kinematics_5axis = Some(kin_rep);
    }
    if let Some(tri_rep) = tridexel_verification {
        if !tri_rep.safe_for_simulation {
            safety.envelope_checks_passed = false;
        }
        safety.tridexel_verification = Some(tri_rep);
    }

    let unremoved_stock_violations = safety.unremoved_stock_violations.clone();
    let controller_modal_errors = safety.controller_modal_errors.clone();
    let build_identity = compute_cam_build_identity(part_doc, None, mesh, mp, config, 0);

    let mut res = CamResult {
        tools,
        segments: em.segments,
        gcode: final_gcode,
        estimated_time_min: em.cut_time_min + 0.5,
        total_cut_length_mm: em.cut_len,
        total_rapid_length_mm: em.rapid_len,
        detected_holes,
        detected_threads,
        detected_tilted_faces: selected_op5_faces.len(),
        stock_min,
        stock_max,
        post_processor: config.post_processor,
        safety,
        build_identity: Some(build_identity.clone()),
        unremoved_stock_violations,
        controller_modal_errors,
        export_safety: CamExportSafetyVerdict::default(),
    };
    res.export_safety = validate_cam_export_safety(&res, Some(&build_identity));
    res
}

#[allow(clippy::too_many_arguments)]
fn postprocess_gcode(
    iso: &str,
    part_name: &str,
    tools: &[CamTool],
    drill_holes: &[DetectedHole],
    tap_ops: &[TapOp],
    tilted_ops: &[TiltedPlaneOp],
    safe_y: f64,
    stock_min: [f64; 3],
    stock_max: [f64; 3],
    post: PostProcessor,
) -> String {
    match post {
        PostProcessor::IsoFanuc => iso.to_string(),
        PostProcessor::Siemens840D => {
            let mut out = String::with_capacity(iso.len() + 256);
            let _ = writeln!(out, "; HAINBUCH CAD - SIEMENS SINUMERIK 840D POST");
            let _ = writeln!(
                out,
                "; *** ENTWURF / NICHT MASCHINENGEPRUEFT - VOR MASCHINENLAUF EXTERN SIMULIEREN ***"
            );
            let safe_pname = sanitize_nc_comment_text(part_name);
            let _ = writeln!(out, "; WERKSTUECK: {}", safe_pname);
            let _ = writeln!(out, "G90 G17 G40 G71 G54 G94");
            let siemens_drill_feed = tools
                .get(3)
                .map(|t| (t.feed_mm_min * 0.7).round())
                .unwrap_or(200.0);
            let mut hole_idx = 0usize;
            let mut tap_idx = 0usize;
            let mut tilt_idx = 0usize;
            for line in iso.lines() {
                let t = line.trim();
                if t == "%"
                    || t.starts_with('O')
                    || t.starts_with("M29 ")
                    || t == "G80"
                    || (t.starts_with("G90 ") && (t.contains("G49") || t.contains("G80")))
                {
                    continue;
                }
                if t.starts_with('(') && t.ends_with(')') {
                    let _ = writeln!(out, "; {}", &t[1..t.len() - 1]);
                } else if t == "G80 G40 G49" || t == "G49" {
                    let _ = writeln!(out, "G40 D0");
                } else if t == "M05" {
                    let _ = writeln!(out, "M5");
                } else if t == "M09" {
                    let _ = writeln!(out, "M9");
                } else if t == "M08" {
                    let _ = writeln!(out, "M8");
                } else if t == "M07" {
                    let _ = writeln!(out, "M7");
                } else if t.starts_with('T') && t.contains("M06") {
                    let _ = writeln!(out, "{}", t.replace("M06", "M6"));
                } else if t.starts_with('S') && t.contains("M03") {
                    let _ = writeln!(out, "{}", t.replace("M03", "M3"));
                } else if t.starts_with('S') && t.contains("M04") {
                    let _ = writeln!(out, "{}", t.replace("M04", "M4"));
                } else if t.starts_with("G83 ") {
                    if let Some(h) = drill_holes.get(hole_idx) {
                        let rtp = safe_y;
                        let rfp = h.top_y;
                        let dp = h.top_y - h.depth_mm;
                        let dpr = (h.depth_mm / 3.0).clamp(2.0, 6.0);
                        let feed_word = t
                            .split_whitespace()
                            .find(|tok| tok.starts_with('F') && tok.len() > 1)
                            .map(|tok| tok.to_string())
                            .unwrap_or_else(|| format!("F{:.0}", siemens_drill_feed));
                        let _ = writeln!(out, "G00 X{:.3} Y{:.3}", h.cx, -h.cz);
                        let _ = writeln!(out, "{feed_word}");
                        let _ = writeln!(
                            out,
                            "CYCLE83({rtp:.2},{rfp:.2},2.00,{dp:.2},,,{dpr:.2},0.20,1,0,1,0) ; BOHRUNG {} D{:.1} TIEFE {:.1}",
                            hole_idx + 1,
                            h.diameter_mm,
                            h.depth_mm
                        );
                    }
                    hole_idx += 1;
                } else if t.starts_with("G43 ") {
                    let _ = writeln!(out, "D1 ; WERKZEUGLAENGENKORREKTUR AKTIV");
                    if let Some(z_tok) = t.split_whitespace().find(|tok| tok.starts_with('Z')) {
                        let _ = writeln!(out, "G00 {z_tok}");
                    }
                } else if t.starts_with("G84 ") || t.starts_with("G74 ") {
                    if let Some(tap) = tap_ops.get(tap_idx) {
                        let (tx, ty, rtp, rfp, dp) = if tap.is_tilted {
                            (0.0, 0.0, tap.local_clear_z_mm.max(10.0), 0.0, -tap.depth_mm)
                        } else {
                            (
                                tap.mc_x,
                                tap.mc_y,
                                safe_y,
                                tap.top_z_mc,
                                tap.top_z_mc - tap.depth_mm,
                            )
                        };
                        let sdir = if tap.left_hand { 4 } else { 3 };
                        let signed_pitch = if tap.left_hand {
                            -tap.pitch_mm
                        } else {
                            tap.pitch_mm
                        };
                        let _ = writeln!(out, "G00 X{tx:.3} Y{ty:.3}");
                        let _ = writeln!(
                            out,
                            "CYCLE84({rtp:.2},{rfp:.2},2.00,{dp:.2},,0.20,{sdir},,{:.3},0,{},{},0,1,0,0) ; GEWINDEBOHREN {} P={:.2} F={:.1}",
                            signed_pitch,
                            tap.rpm,
                            tap.rpm,
                            tap.designation,
                            tap.pitch_mm,
                            tap.feed_mm_min
                        );
                    }
                    tap_idx += 1;
                } else if t.starts_with("G68.2 ") {
                    if let Some(op) = tilted_ops.get(tilt_idx) {
                        let _ = writeln!(
                            out,
                            "; 3+2 Anstellung Flaeche #{} (Z={:.3} deg, Y={:.3} deg, X={:.3} deg)",
                            op.face_id, op.euler.rot_z_deg, op.euler.rot_y_deg, op.euler.rot_x_deg
                        );
                        let _ = writeln!(
                            out,
                            "CYCLE800(1,\"DMU50\",100000,57,{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},0,0,0,1)",
                            op.mc_x,
                            op.mc_y,
                            op.mc_z,
                            op.euler.rot_z_deg,
                            op.euler.rot_y_deg,
                            op.euler.rot_x_deg
                        );
                    }
                    tilt_idx += 1;
                } else if t.starts_with("G53.1") || t.starts_with("G00 A") {
                    // Rotary swivel positioning is handled natively by CYCLE800
                    continue;
                } else if t.starts_with("G69") {
                    let _ = writeln!(out, "CYCLE800()");
                } else {
                    let _ = writeln!(out, "{t}");
                }
            }
            out
        }
        PostProcessor::HeidenhainTnc => {
            let pgm: String = part_name
                .chars()
                .filter(|c| c.is_ascii_alphanumeric() || *c == '_')
                .take(16)
                .collect();
            let pgm = if pgm.is_empty() {
                "HAINBUCH".to_string()
            } else {
                pgm.to_uppercase()
            };
            let mut out = String::with_capacity(iso.len() + 512);
            let mut n = 0usize;
            let mut emit = |s: &str| {
                let _ = writeln!(out, "{n} {s}");
                n += 1;
            };
            emit(&format!("BEGIN PGM {pgm} MM"));
            emit(
                "; *** ENTWURF / NICHT MASCHINENGEPRUEFT - VOR MASCHINENLAUF EXTERN SIMULIEREN ***",
            );
            emit(&format!(
                "BLK FORM 0.1 Z X{:.2} Y{:.2} Z{:.2}",
                stock_min[0], -stock_max[2], stock_min[1]
            ));
            emit(&format!(
                "BLK FORM 0.2 X{:.2} Y{:.2} Z{:.2}",
                stock_max[0], -stock_min[2], stock_max[1]
            ));
            let mut cur_rpm = tools.first().map(|t| t.rpm).unwrap_or(4000);
            let drill_feed = tools
                .get(3)
                .map(|t| (t.feed_mm_min * 0.7).round())
                .unwrap_or(200.0);
            let mut hole_idx = 0usize;
            let mut tap_idx = 0usize;
            let mut tilt_idx = 0usize;
            let mut hh_tool_loaded = false;
            let mut hh_spindle_on = false;
            let mut hh_coolant_on = false;
            for line in iso.lines() {
                let t = line.trim();
                if t.is_empty()
                    || t == "%"
                    || t.starts_with('O')
                    || t.starts_with("G90")
                    || t.starts_with("G43 ")
                    || t.starts_with("G49")
                    || t.starts_with("G40")
                    || t.starts_with("G80")
                    || t.starts_with("M29 ")
                {
                    continue;
                }
                if t.starts_with('(') && t.ends_with(')') {
                    emit(&format!("; {}", &t[1..t.len() - 1]));
                } else if t.starts_with('T') && t.contains("M06") {
                    if hh_tool_loaded {
                        if hh_coolant_on {
                            emit("M9");
                            hh_coolant_on = false;
                        }
                        if hh_spindle_on {
                            emit("M5");
                            hh_spindle_on = false;
                        }
                        emit("L Z+0 R0 FMAX M91");
                    }
                    let tnum: u32 = t
                        .split_whitespace()
                        .next()
                        .and_then(|tok| tok.strip_prefix('T'))
                        .and_then(|num| num.parse::<u32>().ok())
                        .unwrap_or(1);
                    if tnum == 6 || tnum >= 16 {
                        cur_rpm = tap_ops
                            .get(tap_idx)
                            .or_else(|| tap_ops.first())
                            .map(|op| op.rpm)
                            .unwrap_or(400);
                    } else {
                        cur_rpm = tools
                            .iter()
                            .find(|tl| tl.number == tnum)
                            .map(|tl| tl.rpm)
                            .unwrap_or(cur_rpm);
                    }
                    emit(&format!("TOOL CALL {tnum} Z S{cur_rpm}"));
                    hh_tool_loaded = true;
                } else if t.starts_with('S') && (t.contains("M03") || t.contains("M04")) {
                    if t.contains("M04") {
                        emit("M4");
                    } else {
                        emit("M3");
                    }
                    hh_spindle_on = true;
                } else if t == "M08" {
                    emit("M8");
                    hh_coolant_on = true;
                } else if t == "M07" {
                    emit("M7");
                    hh_coolant_on = true;
                } else if t == "M09" {
                    emit("M9");
                    hh_coolant_on = false;
                } else if t == "M05" {
                    emit("M5");
                    hh_spindle_on = false;
                } else if t.starts_with("G68.2 ") {
                    if let Some(op) = tilted_ops.get(tilt_idx) {
                        emit(&format!(
                            "; 3+2 ANSTELLUNG FLAECHE #{} (SPA={:+.3} SPB={:+.3} SPC={:+.3})",
                            op.face_id, op.euler.rot_x_deg, op.euler.rot_y_deg, op.euler.rot_z_deg
                        ));
                        emit("CYCL DEF 7.0 DATUM SHIFT");
                        emit(&format!("CYCL DEF 7.1 X{:+.3}", clean_zero(op.mc_x)));
                        emit(&format!("CYCL DEF 7.2 Y{:+.3}", clean_zero(op.mc_y)));
                        emit(&format!("CYCL DEF 7.3 Z{:+.3}", clean_zero(op.mc_z)));
                        emit(&format!(
                            "PLANE SPATIAL SPA{:+.3} SPB{:+.3} SPC{:+.3} TURN FMAX SEQ- TABLE ROT",
                            op.euler.rot_x_deg, op.euler.rot_y_deg, op.euler.rot_z_deg
                        ));
                    }
                    tilt_idx += 1;
                } else if t.starts_with("G69") {
                    emit("PLANE RESET TURN FMAX");
                    emit("CYCL DEF 7.0 DATUM SHIFT");
                    emit("CYCL DEF 7.1 X+0.000");
                    emit("CYCL DEF 7.2 Y+0.000");
                    emit("CYCL DEF 7.3 Z+0.000");
                } else if t.starts_with("G53.1") || t.starts_with("G00 A") {
                    // Handled natively by PLANE SPATIAL / PLANE RESET
                    continue;
                } else if t.starts_with("G00 ") {
                    let coords = t.trim_start_matches("G00 ").trim();
                    emit(&format!("L {coords} R0 FMAX"));
                } else if t.starts_with("G01 ") {
                    let body = t.trim_start_matches("G01 ").trim();
                    let mut coord_parts: Vec<&str> = Vec::new();
                    let mut feed_tok: Option<&str> = None;
                    for tok in body.split_whitespace() {
                        if tok.starts_with('F') {
                            feed_tok = Some(tok);
                        } else {
                            coord_parts.push(tok);
                        }
                    }
                    let coords = coord_parts.join(" ");
                    if let Some(ft) = feed_tok {
                        emit(&format!("L {coords} R0 {ft}"));
                    } else {
                        emit(&format!("L {coords} R0"));
                    }
                } else if t.starts_with("G83 ") {
                    if let Some(h) = drill_holes.get(hole_idx) {
                        let peck = (h.depth_mm / 3.0).clamp(2.0, 6.0);
                        let retract = (safe_y - h.top_y).max(5.0);
                        let line_feed = t
                            .split_whitespace()
                            .find_map(|tok| {
                                tok.strip_prefix('F').and_then(|v| v.parse::<f64>().ok())
                            })
                            .filter(|v| v.is_finite() && *v > 0.0)
                            .unwrap_or(drill_feed);
                        emit(&format!(
                            "CYCL DEF 200 BOHREN ~\n  Q200=+2.000 ~\n  Q201={:+.3} ~\n  Q206={:+.3} ~\n  Q202={:+.3} ~\n  Q203={:+.3} ~\n  Q204={:+.3}",
                            clean_zero(-h.depth_mm.abs()),
                            clean_zero(line_feed.abs()),
                            clean_zero(peck.abs()),
                            clean_zero(h.top_y),
                            clean_zero(retract.abs())
                        ));
                        emit(&format!("L X{:.3} Y{:.3} R0 FMAX M99", h.cx, -h.cz));
                    }
                    hole_idx += 1;
                } else if t.starts_with("G84 ") || t.starts_with("G74 ") {
                    if let Some(tap) = tap_ops.get(tap_idx) {
                        let (tx, ty, rfp, retract) = if tap.is_tilted {
                            (0.0, 0.0, 0.0, tap.local_clear_z_mm.max(10.0))
                        } else {
                            (
                                tap.mc_x,
                                tap.mc_y,
                                tap.top_z_mc,
                                (safe_y - tap.top_z_mc).max(5.0),
                            )
                        };
                        let q239 = if tap.left_hand {
                            -tap.pitch_mm
                        } else {
                            tap.pitch_mm
                        };
                        emit(&format!(
                            "CYCL DEF 207 GEWINDEBOHREN GS ~\n  Q200=+2.000 ~\n  Q201={:+.3} ~\n  Q239={:+.3} ~\n  Q203={:+.3} ~\n  Q204={:+.3}",
                            clean_zero(-tap.depth_mm.abs()),
                            clean_zero(q239),
                            clean_zero(rfp),
                            clean_zero(retract.abs())
                        ));
                        emit(&format!(
                            "L X{tx:.3} Y{ty:.3} R0 FMAX M99 ; {} F={:.1}",
                            tap.designation, tap.feed_mm_min
                        ));
                    }
                    tap_idx += 1;
                } else if t == "M30" {
                    if hh_coolant_on {
                        emit("M9");
                        hh_coolant_on = false;
                    }
                    if hh_spindle_on {
                        emit("M5");
                        hh_spindle_on = false;
                    }
                    emit("M30");
                }
            }
            emit(&format!("END PGM {pgm} MM"));
            out
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::FeatureKind;

    #[test]
    fn cam_generates_25d_drilling_and_3axis_gcode_for_flange() {
        let doc = PartDocument::sample_hainbuch_flange();
        let out = doc.rebuild(0.25);
        let cfg = CamConfig::default();
        let cam = generate_cam_program(&doc, &out.mesh, &out.mass_props, &cfg);

        assert_eq!(cam.tools.len(), 5);
        assert!(!cam.segments.is_empty());
        assert!(cam.total_cut_length_mm > 200.0);
        assert!(
            !cam.detected_holes.is_empty(),
            "expected bolt circle holes detected"
        );
        assert!(cam.gcode.contains("G90 G17"));
        assert!(cam.gcode.contains("G83 "));
        assert!(cam.gcode.contains("M30"));
        assert!(cam.gcode.contains("NICHT MASCHINENGEPRUEFT"));
        assert_eq!(
            cam.safety.verification_status,
            CamVerificationStatus::UnverifiedDraft
        );
        assert!(
            cam.safety.envelope_checks_passed,
            "expected safe DMU50 envelope: {:?}",
            cam.safety
        );
        assert!(
            cam.safety.removed_volume_cm3 > 10.0,
            "expected real stock removal volume"
        );
        assert!(cam.safety.postprocessor_warnings.is_empty());
    }

    #[test]
    fn siemens_and_heidenhain_postprocessors_use_real_hole_depths_and_detect_swept_and_holder_collisions(
    ) {
        let doc = PartDocument::sample_hainbuch_flange();
        let out = doc.rebuild(0.25);
        let tools = default_tool_library(doc.material);

        let cfg_hh = CamConfig {
            post_processor: PostProcessor::HeidenhainTnc,
            ..CamConfig::default()
        };
        let cam_hh = generate_cam_program(&doc, &out.mesh, &out.mass_props, &cfg_hh);
        assert!(cam_hh.gcode.contains("BEGIN PGM "));
        assert!(cam_hh.gcode.contains("NICHT MASCHINENGEPRUEFT"));
        assert!(cam_hh.gcode.contains("BLK FORM 0.1"));
        assert!(cam_hh.gcode.contains("TOOL CALL "));
        assert!(cam_hh.gcode.contains("CYCL DEF 200 BOHREN"));
        assert!(cam_hh.gcode.contains("R0 FMAX M99"));
        assert!(
            !cam_hh.gcode.contains("Q4.0"),
            "Heidenhain must not leak ISO G83 Q4.0 tokens"
        );
        assert!(
            cam_hh.safety.postprocessor_warnings.is_empty(),
            "{:?}",
            cam_hh.safety.postprocessor_warnings
        );
        // Must emit the ACTUAL detected hole depth in Q201 (not a hardcoded constant!)
        let expected_q201 = format!("Q201=-{:.2}", cam_hh.detected_holes[0].depth_mm);
        assert!(
            cam_hh.gcode.contains(&expected_q201),
            "expected actual hole depth {} in Heidenhain Q201",
            expected_q201
        );
        assert!(cam_hh.gcode.contains("END PGM "));

        let cfg_s = CamConfig {
            post_processor: PostProcessor::Siemens840D,
            machine_envelope: MachineEnvelope {
                x_min: -10.0,
                x_max: 10.0,
                y_min: -10.0,
                y_max: 10.0,
                z_min: -10.0,
                z_max: 10.0,
            },
            ..CamConfig::default()
        };
        let cam_s = generate_cam_program(&doc, &out.mesh, &out.mass_props, &cfg_s);
        assert!(cam_s.gcode.contains("SINUMERIK 840D"));
        assert!(cam_s.gcode.contains("NICHT MASCHINENGEPRUEFT"));
        assert!(cam_s.gcode.contains("CYCLE83("));
        assert!(cam_s.safety.postprocessor_warnings.is_empty());
        assert!(
            !cam_s.safety.envelope_checks_passed,
            "tiny envelope must flag travel violations"
        );
        assert!(!cam_s.safety.travel_violations.is_empty());

        // Mid-segment rapid collision test with swept cutter diameter
        let bad_seg = vec![ToolpathSegment {
            from_cad: [-80.0, 5.0, 0.0],
            to_cad: [80.0, 5.0, 0.0],
            rapid: true,
            op_index: 2,
        }];
        let rep = validate_toolpath_safety(
            &bad_seg,
            &tools,
            [-50.0, 0.0, -50.0],
            [50.0, 40.0, 50.0],
            MachineEnvelope::default(),
            &[],
        );
        assert!(!rep.envelope_checks_passed);
        assert!(
            !rep.rapid_collisions.is_empty(),
            "mid-segment rapid move cutting through stock must be caught"
        );

        // Short-stickout tool-holder collision test during a cutting G1 move next to unmachined stock!
        let mut short_tools = tools.clone();
        short_tools[1].stickout_mm = 15.0; // Holder bottom is only 15 mm above tip
        short_tools[1].holder_diameter_mm = 50.0;
        let deep_cut = vec![ToolpathSegment {
            from_cad: [58.0, 5.0, 0.0], // Cutter (R=5) misses stock (x<=50), but holder (R=25) slams into stock at Z=20 < 40!
            to_cad: [58.0, 5.0, 10.0],
            rapid: false,
            op_index: 2,
        }];
        let holder_rep = validate_toolpath_safety(
            &deep_cut,
            &short_tools,
            [-50.0, 0.0, -50.0],
            [50.0, 40.0, 50.0],
            MachineEnvelope::default(),
            &[],
        );
        assert!(!holder_rep.envelope_checks_passed);
        assert!(
            !holder_rep.holder_collisions.is_empty(),
            "holder collision with adjacent unmachined stock must be caught"
        );

        // 1. PURE VERTICAL RAPID PLUNGE (hdist == 0.0!) from above stock (Y=60) straight into stock (Y=10 < 40)
        let vert_plunge = vec![ToolpathSegment {
            from_cad: [0.0, 60.0, 0.0],
            to_cad: [0.0, 10.0, 0.0],
            rapid: true,
            op_index: 2,
        }];
        let vert_rep = validate_toolpath_safety(
            &vert_plunge,
            &tools,
            [-50.0, 0.0, -50.0],
            [50.0, 40.0, 50.0],
            MachineEnvelope::default(),
            &[],
        );
        assert!(!vert_rep.envelope_checks_passed);
        assert!(
            !vert_rep.rapid_collisions.is_empty(),
            "pure vertical rapid plunge into stock MUST be caught!"
        );

        // 2. DIAGONAL RAPID PLUNGE from outside stock into stock
        let diag_plunge = vec![ToolpathSegment {
            from_cad: [-80.0, 60.0, 0.0],
            to_cad: [0.0, 15.0, 0.0],
            rapid: true,
            op_index: 2,
        }];
        let diag_rep = validate_toolpath_safety(
            &diag_plunge,
            &tools,
            [-50.0, 0.0, -50.0],
            [50.0, 40.0, 50.0],
            MachineEnvelope::default(),
            &[],
        );
        assert!(
            !diag_rep.rapid_collisions.is_empty(),
            "diagonal rapid plunge MUST be caught!"
        );

        // 3. SWEPT CUTTER EDGE-GRAZE: tool centerline is outside stock (X=52 > 50),
        //    but Ø10 mm cutter (R=5) overlaps stock by 3 mm!
        let graze = vec![ToolpathSegment {
            from_cad: [52.0, 10.0, -60.0],
            to_cad: [52.0, 10.0, 60.0],
            rapid: true,
            op_index: 2,
        }];
        let graze_rep = validate_toolpath_safety(
            &graze,
            &tools,
            [-50.0, 0.0, -50.0],
            [50.0, 40.0, 50.0],
            MachineEnvelope::default(),
            &[],
        );
        assert!(
            !graze_rep.rapid_collisions.is_empty(),
            "swept cutter edge graze MUST be caught!"
        );

        // 4. LONG 1500 mm RAPID MOVE OVER A NARROW 4 mm STOCK PILLAR (zero max-step miss!)
        let long_move = vec![ToolpathSegment {
            from_cad: [-750.0, 10.0, 0.0],
            to_cad: [750.0, 10.0, 0.0],
            rapid: true,
            op_index: 2,
        }];
        let wide_env = MachineEnvelope {
            x_min: -1000.0,
            x_max: 1000.0,
            y_min: -500.0,
            y_max: 500.0,
            z_min: -200.0,
            z_max: 300.0,
        };
        let pillar_rep = validate_toolpath_safety(
            &long_move,
            &tools,
            [-2.0, 0.0, -2.0],
            [2.0, 40.0, 2.0],
            wide_env,
            &[],
        );
        assert!(
            !pillar_rep.rapid_collisions.is_empty(),
            "continuous swept-capsule MUST catch narrow 4mm pillar on 1500mm rapid move!"
        );

        // 5. CONTINUOUS FIXTURE / CLAMP COLLISION DETECTION
        let clamp = FixtureBox {
            name: "Spannpratze Links".into(),
            min_cad: [-90.0, 0.0, -20.0],
            max_cad: [-60.0, 45.0, 20.0],
        };
        let hit_clamp = vec![ToolpathSegment {
            from_cad: [-120.0, 30.0, 0.0],
            to_cad: [0.0, 30.0, 0.0],
            rapid: false,
            op_index: 2,
        }];
        let fix_rep = validate_toolpath_safety(
            &hit_clamp,
            &tools,
            [-50.0, 0.0, -50.0],
            [50.0, 40.0, 50.0],
            MachineEnvelope::default(),
            &[clamp],
        );
        assert!(!fix_rep.envelope_checks_passed);
        assert!(
            !fix_rep.fixture_collisions.is_empty(),
            "cutting move through fixture clamp MUST be caught!"
        );

        // 6. LEGITIMATE CUTTING PLUNGE + VERTICAL RAPID RETRACT out of the freshly drilled hole -> 0 collisions!
        let drill_then_retract = vec![
            ToolpathSegment {
                from_cad: [0.0, 45.0, 0.0],
                to_cad: [0.0, 10.0, 0.0],
                rapid: false,
                op_index: 3,
            },
            ToolpathSegment {
                from_cad: [0.0, 10.0, 0.0],
                to_cad: [0.0, 60.0, 0.0],
                rapid: true,
                op_index: 3,
            },
        ];
        let retract_rep = validate_toolpath_safety(
            &drill_then_retract,
            &tools,
            [-50.0, 0.0, -50.0],
            [50.0, 40.0, 50.0],
            MachineEnvelope::default(),
            &[],
        );
        assert!(
            retract_rep.rapid_collisions.is_empty(),
            "legitimate vertical retract out of drilled hole should not false-positive: {:?}",
            retract_rep.rapid_collisions
        );
    }

    #[test]
    fn flange_detects_exact_7_internal_holes_and_3plus2_tilted_postprocessors_emit_nonzero_angles()
    {
        // 1. Verify sample_hainbuch_flange detects EXACTLY 7 internal holes (6x Ø10.5 + 1x Ø34, 0x Ø64 outer hub)
        let flange = PartDocument::sample_hainbuch_flange();
        let out = flange.rebuild(0.25);
        let cam = generate_cam_program(&flange, &out.mesh, &out.mass_props, &CamConfig::default());

        assert_eq!(
            cam.detected_holes.len(),
            7,
            "expected exactly 7 internal holes (6x Ø10.5 + 1x Ø34), got: {:?}",
            cam.detected_holes
        );
        let bolt_holes = cam
            .detected_holes
            .iter()
            .filter(|h| (h.diameter_mm - 10.5).abs() < 0.3)
            .count();
        let central_bores = cam
            .detected_holes
            .iter()
            .filter(|h| (h.diameter_mm - 34.0).abs() < 0.5)
            .count();
        let false_hub = cam
            .detected_holes
            .iter()
            .filter(|h| (h.diameter_mm - 64.0).abs() < 2.0)
            .count();
        assert_eq!(bolt_holes, 6, "expected 6x Ø10.5 bolt holes");
        assert_eq!(central_bores, 1, "expected 1x Ø34 central bore");
        assert_eq!(
            false_hub, 0,
            "convex Ø64 outer hub must NEVER be classified as a hole!"
        );
        assert!(
            cam.gcode.contains("HELIX-ZIRKULARFRAESEN"),
            "large Ø34 bore must use helical circular interpolation"
        );
        assert!(
            cam.safety.gouge_warnings.is_empty(),
            "OP4 ball-endmill must not gouge target solid: {:?}",
            cam.safety.gouge_warnings
        );

        // 2. Build a chamfered block with true 45-degree tilted planar faces and test Siemens 840D + Heidenhain TNC 3+2
        let bx = hainbuch_kernel::BrepSolid::make_box([60.0, 30.0, 60.0], [-30.0, 0.0, -30.0])
            .expect("box");
        let chamfered = bx.chamfer(&[], 8.0).expect("chamfer 8mm");
        let cmesh = chamfered.tessellate(0.25, 0.25);
        let cmp = chamfered.mass_properties();

        let cfg_s = CamConfig {
            post_processor: PostProcessor::Siemens840D,
            ..CamConfig::default()
        };
        let cam_s = generate_cam_program(&flange, &cmesh, &cmp, &cfg_s);
        assert!(
            cam_s.detected_tilted_faces > 0,
            "expected 45-deg chamfer tilted faces"
        );
        let cyc800_line = cam_s
            .gcode
            .lines()
            .find(|l| l.starts_with("CYCLE800(1,"))
            .expect("Siemens 840D must emit CYCLE800(1,...)");
        assert!(
            !cyc800_line.contains(",0,0,0,0,0,0,"),
            "CYCLE800 must emit real non-zero pivot/rotary angles, got: {cyc800_line}"
        );
        assert!(
            cyc800_line.contains("45.00") || cyc800_line.contains("-45.00"),
            "expected ±45 deg tilt in CYCLE800, got: {cyc800_line}"
        );
        assert!(cam_s.safety.postprocessor_warnings.is_empty());

        let cfg_hh = CamConfig {
            post_processor: PostProcessor::HeidenhainTnc,
            ..CamConfig::default()
        };
        let cam_hh = generate_cam_program(&flange, &cmesh, &cmp, &cfg_hh);
        let plane_line = cam_hh
            .gcode
            .lines()
            .find(|l| l.contains("PLANE SPATIAL"))
            .expect("Heidenhain TNC must emit PLANE SPATIAL for 3+2 tilted faces");
        assert!(
            plane_line.contains("45.00"),
            "Heidenhain PLANE SPATIAL must carry real non-zero 45 deg angle, got: {plane_line}"
        );
        assert!(
            cam_hh.gcode.contains("PLANE RESET TURN FMAX"),
            "Heidenhain must reset tilted plane after OP5"
        );
        assert!(
            cam_hh.gcode.lines().any(|l| l.ends_with(" M8")),
            "Heidenhain TNC must emit M8 coolant-on"
        );
        assert!(
            cam_hh.safety.postprocessor_warnings.is_empty(),
            "{:?}",
            cam_hh.safety.postprocessor_warnings
        );

        // Verify OP5 cutting moves lie strictly on the tilted face plane (zero off-plane drift)
        let tilted_face = cmesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] > 0.08 && f.normal[1] < 0.97 && f.area_mm2 > 20.0)
            .expect("first tilted face");
        let n = [
            tilted_face.normal[0] as f64,
            tilted_face.normal[1] as f64,
            tilted_face.normal[2] as f64,
        ];
        let c = [
            tilted_face.centroid[0] as f64,
            tilted_face.centroid[1] as f64,
            tilted_face.centroid[2] as f64,
        ];
        let op5_cuts: Vec<_> = cam_s
            .segments
            .iter()
            .filter(|s| s.op_index == 5 && !s.rapid)
            .take(4)
            .collect();
        assert!(
            op5_cuts.len() >= 3,
            "expected OP5 cutting passes on tilted face"
        );
        for seg in &op5_cuts[1..] {
            let dist = ((seg.to_cad[0] as f64 - c[0]) * n[0]
                + (seg.to_cad[1] as f64 - c[1]) * n[1]
                + (seg.to_cad[2] as f64 - c[2]) * n[2])
                .abs();
            assert!(
                dist < 0.05,
                "OP5 cutting move must lie on tilted face plane, got off-plane dist {dist:.3} mm"
            );
        }
    }

    #[test]
    fn horizontal_m8_core_bore_generates_op3c_tapping_on_fanuc_siemens_and_heidenhain() {
        // 30x30x30 block with a horizontal Z-axis Ø6.8 mm M8 core bore
        let blk = hainbuch_kernel::BrepSolid::make_box([30.0, 30.0, 30.0], [-15.0, 0.0, -15.0])
            .expect("box");
        let bore = hainbuch_kernel::BrepSolid::make_cylinder(
            3.4,
            40.0,
            [0.0, 15.0, -20.0],
            [0.0, 0.0, 1.0],
        )
        .expect("Ø6.8 Z-axis bore");
        let solid = blk.cut(&bore).expect("block with horizontal M8 core bore");
        let mesh = solid.tessellate(0.2, 0.25);
        let mp = solid.mass_properties();
        let unannotated_doc = PartDocument::empty("M8HorizontalCamBlock");
        let cfg_iso = CamConfig {
            post_processor: PostProcessor::IsoFanuc,
            ..CamConfig::default()
        };
        // Unannotated IsoCoreDrillMatch bore MUST still be recognized advisories, but MUST NOT auto-tap!
        let cam_unannotated = generate_cam_program(&unannotated_doc, &mesh, &mp, &cfg_iso);
        assert!(
            cam_unannotated.detected_threads.iter().any(|t| {
                t.designation == "M8"
                    && t.is_internal
                    && t.source == ThreadDetectionSource::IsoCoreDrillMatch
            }),
            "CAM must still advisory-recognize M8 core drill bore, got: {:?}",
            cam_unannotated.detected_threads
        );
        assert!(
            !cam_unannotated.gcode.contains("OP3C: GEWINDEBOHREN")
                && !cam_unannotated.gcode.contains("G84 "),
            "OP3C must NEVER auto-tap heuristic IsoCoreDrillMatch bores without explicit Thread/HoleWizard/3D-helix!"
        );

        // Now explicitly declare the horizontal M8 thread feature on the bore
        let mut doc = PartDocument::empty("M8HorizontalCamBlock");
        doc.push_feature(
            "ExplicitHorizM8",
            FeatureKind::Thread {
                face_id: 0,
                face_signature: None,
                plane: crate::PlaneRef::new(crate::BasePlane::Front, 15.0),
                x_mm: 0.0,
                y_mm: 15.0,
                designation: "M8".into(),
                nominal_dia_mm: 8.0,
                pitch_mm: 1.25,
                length_mm: 30.0,
                through_all: true,
                is_internal: true,
                left_hand: false,
                modeled_3d: false,
                add_chamfer_lead: false,
            },
        );

        // 1) ISO / Fanuc: G68.2 + G84 with exact synchronized feed F = S * 1.25
        let cam_iso = generate_cam_program(&doc, &mesh, &mp, &cfg_iso);
        assert!(
            cam_iso
                .detected_threads
                .iter()
                .any(|t| t.designation == "M8"
                    && t.is_internal
                    && (t.pitch_mm - 1.25).abs() < 1e-3),
            "CAM must auto-recognize horizontal M8 thread, got: {:?}",
            cam_iso.detected_threads
        );
        assert!(
            cam_iso.gcode.contains("OP3C: GEWINDEBOHREN"),
            "Fanuc missing OP3C header"
        );
        assert!(
            cam_iso.gcode.contains("G68.2 "),
            "Fanuc missing 3+2 tilt for horizontal M8 bore"
        );
        let g84_line = cam_iso
            .gcode
            .lines()
            .find(|l| l.starts_with("G84 "))
            .expect("Fanuc must emit G84 tapping cycle");
        // AlloySteel42CrMo4 (default): vc=10 m/min -> rpm=398, F = 398 * 1.25 = 497.50
        assert!(
            g84_line.contains("F497.50") && g84_line.contains("M8"),
            "Fanuc G84 must carry synchronized feed F = S * pitch (497.50), got: {g84_line}"
        );
        assert!(
            cam_iso.safety.postprocessor_warnings.is_empty(),
            "{:?}",
            cam_iso.safety.postprocessor_warnings
        );

        // 2) Siemens 840D: CYCLE800 tilt + CYCLE84 rigid tapping + CYCLE800() reset
        let cfg_s = CamConfig {
            post_processor: PostProcessor::Siemens840D,
            ..CamConfig::default()
        };
        let cam_s = generate_cam_program(&doc, &mesh, &mp, &cfg_s);
        assert!(cam_s.gcode.contains("OP3C: GEWINDEBOHREN"));
        assert!(
            cam_s.gcode.contains("CYCLE800(1,"),
            "Siemens 840D must emit CYCLE800 tilt before horizontal CYCLE84"
        );
        assert!(
            cam_s.gcode.contains("CYCLE84("),
            "Siemens 840D must emit CYCLE84 rigid tapping"
        );
        assert!(
            cam_s.gcode.contains(",1.250,"),
            "Siemens CYCLE84 must carry exact 1.250 mm pitch"
        );
        assert!(
            cam_s.gcode.contains("CYCLE800()"),
            "Siemens 840D must reset CYCLE800()"
        );
        assert!(
            cam_s.safety.postprocessor_warnings.is_empty(),
            "{:?}",
            cam_s.safety.postprocessor_warnings
        );

        // 3) Heidenhain TNC: PLANE SPATIAL + CYCL DEF 207 GEWINDEBOHREN GS + PLANE RESET
        let cfg_hh = CamConfig {
            post_processor: PostProcessor::HeidenhainTnc,
            ..CamConfig::default()
        };
        let cam_hh = generate_cam_program(&doc, &mesh, &mp, &cfg_hh);
        assert!(cam_hh.gcode.contains("OP3C: GEWINDEBOHREN"));
        assert!(
            cam_hh.gcode.contains("PLANE SPATIAL"),
            "Heidenhain must emit PLANE SPATIAL before horizontal tapping"
        );
        assert!(
            cam_hh.gcode.contains("CYCL DEF 207 GEWINDEBOHREN GS"),
            "Heidenhain must emit CYCL DEF 207 GEWINDEBOHREN GS"
        );
        assert!(
            cam_hh.gcode.contains("Q239=+1.250"),
            "Heidenhain CYCL DEF 207 must carry exact Q239=+1.250 pitch"
        );
        assert!(cam_hh.gcode.contains("PLANE RESET TURN FMAX"));
        assert!(
            cam_hh.safety.postprocessor_warnings.is_empty(),
            "{:?}",
            cam_hh.safety.postprocessor_warnings
        );
    }

    #[test]
    fn wave1_cam_g682_local_coords_g43_lh_tapping_and_triangle_drop_cutter() {
        // 1. G43 tool length compensation after every T.. M06 + G68.2 local tilted-plane coords + Heidenhain R0 F.. order
        let bx = hainbuch_kernel::BrepSolid::make_box([60.0, 30.0, 60.0], [-30.0, 0.0, -30.0])
            .expect("box");
        let chamfered = bx.chamfer(&[], 8.0).expect("chamfer 8mm");
        let cmesh = chamfered.tessellate(0.25, 0.25);
        let cmp = chamfered.mass_properties();
        let doc = PartDocument::empty("TiltedSafetyBlock");

        let cam_iso = generate_cam_program(&doc, &cmesh, &cmp, &CamConfig::default());
        let lines: Vec<&str> = cam_iso.gcode.lines().map(|l| l.trim()).collect();
        let mut tool_changes = 0usize;
        let mut in_g682 = false;
        let mut g682_local_z0_seen = false;
        for (i, &l) in lines.iter().enumerate() {
            if l.starts_with('T') && l.contains("M06") {
                tool_changes += 1;
                let next = lines.get(i + 1).copied().unwrap_or("");
                assert!(
                    next.starts_with("G43 H"),
                    "missing G43 after {l}, got: {next}"
                );
            }
            if l.starts_with("G68.2 ") {
                in_g682 = true;
            } else if l.starts_with("G69") {
                in_g682 = false;
            } else if in_g682 && l.starts_with("G01 ") {
                assert!(
                    l.contains("Z0.000"),
                    "G68.2 cut must be in local Z0.000 plane, got: {l}"
                );
                g682_local_z0_seen = true;
            }
        }
        assert!(tool_changes >= 3);
        assert!(
            g682_local_z0_seen,
            "expected local tilted-plane cutting moves inside G68.2"
        );

        // Heidenhain Klartext: R0 must always precede F{feed}, and T100+ must parse cleanly
        let cfg_hh = CamConfig {
            post_processor: PostProcessor::HeidenhainTnc,
            ..CamConfig::default()
        };
        let cam_hh = generate_cam_program(&doc, &cmesh, &cmp, &cfg_hh);
        for l in cam_hh.gcode.lines() {
            if let Some(pos_r0) = l.find(" R0") {
                if let Some(pos_f) = l.find(" F") {
                    assert!(pos_r0 < pos_f, "Heidenhain R0 must precede F-word: {l}");
                }
            }
        }
        let hh_t105 = postprocess_gcode(
            "%\n(NICHT MASCHINENGEPRUEFT)\nT105 M06\nS1200 M03\nG01 X1.000 Y2.000 Z3.000 F450\nM30\n%",
            "T105Test",
            &default_tool_library(MaterialKind::Aluminum6061),
            &[],
            &[],
            &[],
            50.0,
            [0.0; 3],
            [50.0; 3],
            PostProcessor::HeidenhainTnc,
        );
        assert!(
            hh_t105.contains("TOOL CALL 105 Z"),
            "T105 parsing failed: {hh_t105}"
        );
        assert!(
            hh_t105.contains("L X1.000 Y2.000 Z3.000 R0 F450"),
            "R0/F order failed: {hh_t105}"
        );

        // 2. Left-hand thread tapping must emit G74 + M04 in Fanuc and negative Q239 in Heidenhain
        let mut lh_doc = PartDocument::empty("LeftHandTapPart");
        let mut sk = hainbuch_sketch::Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, 40.0, 40.0, false);
        let sk_id = lh_doc.push_feature(
            "Sk",
            FeatureKind::Sketch {
                plane: crate::PlaneRef::new(crate::BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        lh_doc.push_feature(
            "Box",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );
        lh_doc.push_feature(
            "LH_Thread",
            FeatureKind::Thread {
                face_id: 0,
                face_signature: None,
                plane: crate::PlaneRef::new(crate::BasePlane::Top, 20.0),
                x_mm: 0.0,
                y_mm: 0.0,
                designation: "M8".into(),
                nominal_dia_mm: 8.0,
                pitch_mm: 1.25,
                length_mm: 14.0,
                through_all: false,
                is_internal: true,
                left_hand: true,
                modeled_3d: false,
                add_chamfer_lead: false,
            },
        );
        let lh_out = lh_doc.rebuild(0.25);
        let lh_iso = generate_cam_program(
            &lh_doc,
            &lh_out.mesh,
            &lh_out.mass_props,
            &CamConfig::default(),
        );
        assert!(
            lh_iso.gcode.contains("M04"),
            "LH thread must use M04 CCW spindle"
        );
        assert!(
            lh_iso.gcode.contains("G74 "),
            "LH thread must use G74 left-hand tapping cycle"
        );

        // 3. Exact sphere-vs-triangle drop-cutter catches a tall flat triangle edge with NO nearby vertices
        let synth_mesh = RenderMesh {
            positions: vec![
                [-50.0, 10.0, -50.0],
                [50.0, 10.0, -50.0],
                [50.0, 10.0, 50.0],
                [-50.0, 10.0, 50.0],
                [0.0, 20.0, -50.0],
                [0.0, 20.0, 50.0],
            ],
            normals: vec![[0.0, 1.0, 0.0]; 6],
            indices: vec![0, 1, 2, 0, 2, 3, 0, 4, 5, 0, 5, 3],
            faces: Vec::new(),
            edges: Vec::new(),
            edge_positions: Vec::new(),
            edge_segment_ids: Vec::new(),
            vert_face_ids: vec![0; 6],
            ..Default::default()
        };
        let tip = ball_mill_safe_tip_y(&synth_mesh, 1.5, 0.0, 3.0, 30.0).expect("hit");
        let expected_edge_tip = 20.0 + (3.0_f64 * 3.0 - 1.5 * 1.5).sqrt() - 3.0;
        assert!(
            tip >= expected_edge_tip - 0.05,
            "drop-cutter must clear triangle edge with no nearby vertex: got {tip:.3}, expected >= {expected_edge_tip:.3}"
        );
        let gouging_seg = vec![ToolpathSegment {
            from_cad: [1.5, 18.0, -5.0],
            to_cad: [1.5, 18.0, 5.0],
            rapid: false,
            op_index: 4,
        }];
        let gouges = check_ball_mill_gouges(&gouging_seg, &synth_mesh, 3.0, 0.25);
        assert!(
            !gouges.is_empty(),
            "sphere-vs-triangle gouge checker must detect edge gouge"
        );
        let safe_seg = vec![ToolpathSegment {
            from_cad: [1.5, (tip + 0.1) as f32, -5.0],
            to_cad: [1.5, (tip + 0.1) as f32, 5.0],
            rapid: false,
            op_index: 4,
        }];
        let safe_gouges = check_ball_mill_gouges(&safe_seg, &synth_mesh, 3.0, 0.25);
        assert!(
            safe_gouges.is_empty(),
            "cleared drop-cutter tip must have zero gouges: {:?}",
            safe_gouges
        );

        // Verify gouge violation forces envelope_checks_passed = false (never passes silently)
        let mut rep = validate_toolpath_safety(
            &gouging_seg,
            &[CamTool::with_material(
                3,
                "Kugelfraeser",
                ToolType::BallMill,
                6.0,
                2,
                160.0,
                0.05,
                MaterialKind::Aluminum6061,
            )],
            [-60.0, 0.0, -60.0],
            [60.0, 30.0, 60.0],
            MachineEnvelope::default(),
            &[],
        );
        assert!(rep.envelope_checks_passed);
        rep.apply_gouge_warnings(gouges);
        assert!(
            !rep.envelope_checks_passed,
            "detected gouge violations must fail safety check"
        );
    }

    #[test]
    fn wave4_fanuc_g53_1_siemens_cycle83_feed_and_validator_blocks_g53_1() {
        // Build a block with a 45-deg chamfer (for 3+2 tilted plane) and a standard vertical hole (for CYCLE83)
        let mut doc = crate::PartDocument::empty("Wave4CamBlock");
        let mut sk = hainbuch_sketch::Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, 80.0, 60.0, false);
        let sk_id = doc.push_feature(
            "SkBase",
            FeatureKind::Sketch {
                plane: crate::PlaneRef::new(crate::BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "Base",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 40.0,
                symmetric: false,
                reverse: false,
            },
        );
        doc.push_feature(
            "ChamferTop",
            FeatureKind::Chamfer {
                edge_ids: Vec::new(),
                edge_signatures: Vec::new(),
                distance_mm: 8.0,
            },
        );
        doc.push_feature(
            "DrillHole",
            FeatureKind::HoleWizard {
                plane: crate::PlaneRef::new(crate::BasePlane::Top, 0.0),
                x_mm: 0.0,
                y_mm: 0.0,
                diameter_mm: 8.0,
                depth_mm: 20.0,
                through_all: true,
                counterbore_dia_mm: 0.0,
                counterbore_depth_mm: 0.0,
                thread_designation: None,
                countersink_dia_mm: 0.0,
                countersink_angle_deg: 90.0,
                modeled_thread_3d: false,
            },
        );
        let out = doc.rebuild(0.35);
        assert!(
            !out.has_errors(),
            "cam test part errors: {:?}",
            out.diagnostics
        );
        let mesh = &out.mesh;
        let mp = &out.mass_props;

        // 1. Fanuc 3+2: G53.1 immediately follows G68.2, and G00 A0.0 B0.0 C0.0 follows G69
        let cfg_fanuc = CamConfig {
            post_processor: PostProcessor::IsoFanuc,
            enable_5axis_indexed: true,
            ..Default::default()
        };
        let cam_fanuc = generate_cam_program(&doc, mesh, mp, &cfg_fanuc);
        let lines: Vec<&str> = cam_fanuc.gcode.lines().map(|l| l.trim()).collect();
        let g68_positions: Vec<usize> = lines
            .iter()
            .enumerate()
            .filter(|(_, l)| l.starts_with("G68.2 "))
            .map(|(i, _)| i)
            .collect();
        assert!(
            !g68_positions.is_empty(),
            "Fanuc 3+2 must emit G68.2 tilted plane"
        );
        for pos in g68_positions {
            let next_line = lines.get(pos + 1).copied().unwrap_or("");
            assert!(
                next_line.starts_with("G53.1"),
                "G53.1 must immediately follow G68.2, got: {next_line}"
            );
        }
        let g69_positions: Vec<usize> = lines
            .iter()
            .enumerate()
            .filter(|(_, l)| l.starts_with("G69"))
            .map(|(i, _)| i)
            .collect();
        assert!(!g69_positions.is_empty(), "Fanuc 3+2 must emit G69 cancel");
        for pos in g69_positions {
            let window = &lines[pos + 1..(pos + 4).min(lines.len())];
            assert!(
                window.iter().any(|l| l.contains("G00 A0.0 B0.0 C0.0")),
                "rotary axis reset G00 A0.0 B0.0 C0.0 must follow G69, window={window:?}"
            );
        }

        // 2. Siemens 840D: modal F... must precede CYCLE83, and zero G53.1 leakage
        let cfg_siemens = CamConfig {
            post_processor: PostProcessor::Siemens840D,
            enable_5axis_indexed: true,
            ..Default::default()
        };
        let cam_siemens = generate_cam_program(&doc, mesh, mp, &cfg_siemens);
        let s_lines: Vec<&str> = cam_siemens.gcode.lines().map(|l| l.trim()).collect();
        let cyc83_pos = s_lines
            .iter()
            .position(|l| l.starts_with("CYCLE83("))
            .expect("Siemens 840D must emit CYCLE83");
        let prev_line = s_lines
            .get(cyc83_pos.saturating_sub(1))
            .copied()
            .unwrap_or("");
        assert!(
            prev_line.starts_with('F') && prev_line.len() > 1,
            "Siemens CYCLE83 must be preceded by modal feed F..., got: {prev_line}"
        );
        assert!(
            !cam_siemens.gcode.contains("G53.1"),
            "Siemens 840D must never leak Fanuc G53.1"
        );
        assert!(
            cam_siemens.safety.postprocessor_warnings.is_empty(),
            "clean Siemens 840D output must have zero warnings: {:?}",
            cam_siemens.safety.postprocessor_warnings
        );

        // 3. Heidenhain TNC: zero G53.1 leakage
        let cfg_hh = CamConfig {
            post_processor: PostProcessor::HeidenhainTnc,
            enable_5axis_indexed: true,
            ..Default::default()
        };
        let cam_hh = generate_cam_program(&doc, mesh, mp, &cfg_hh);
        assert!(
            !cam_hh.gcode.contains("G53.1"),
            "Heidenhain TNC must never leak Fanuc G53.1"
        );
        assert!(
            cam_hh.safety.postprocessor_warnings.is_empty(),
            "clean Heidenhain output must have zero warnings: {:?}",
            cam_hh.safety.postprocessor_warnings
        );

        // 4. Validator rejects leaked G53.1 in Siemens 840D and Heidenhain TNC
        let leaked_siemens = "; NICHT MASCHINENGEPRUEFT\nG54 G90\nG53.1\nM30\n";
        let w_s = validate_postprocessor_output(leaked_siemens, PostProcessor::Siemens840D);
        assert!(
            w_s.iter().any(|w| w.contains("G53.1")),
            "validator must reject G53.1 in Siemens 840D, got: {w_s:?}"
        );
        let leaked_hh =
            "0 BEGIN PGM TEST MM\n1 ; NICHT MASCHINENGEPRUEFT\n2 BLK FORM 0.1 Z X0 Y0 Z0\n3 G53.1\n4 END PGM TEST MM\n";
        let w_hh = validate_postprocessor_output(leaked_hh, PostProcessor::HeidenhainTnc);
        assert!(
            w_hh.iter().any(|w| w.contains("G53.1")),
            "validator must reject G53.1 in Heidenhain TNC, got: {w_hh:?}"
        );
    }

    #[test]
    fn v481_cam_3plus2_euler_heidenhain_datum_klartext_siemens_cycles_and_safe_retract() {
        fn mat3_mul(a: [[f64; 3]; 3], b: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
            let mut out = [[0.0; 3]; 3];
            for r in 0..3 {
                for c in 0..3 {
                    out[r][c] = a[r][0] * b[0][c] + a[r][1] * b[1][c] + a[r][2] * b[2][c];
                }
            }
            out
        }
        fn rot_x(deg: f64) -> [[f64; 3]; 3] {
            let (s, c) = deg.to_radians().sin_cos();
            [[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]]
        }
        fn rot_y(deg: f64) -> [[f64; 3]; 3] {
            let (s, c) = deg.to_radians().sin_cos();
            [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]
        }
        fn rot_z(deg: f64) -> [[f64; 3]; 3] {
            let (s, c) = deg.to_radians().sin_cos();
            [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
        }

        // 1. Exact 3+2 Euler angle decomposition on pure-Y tilt (J != 0) & compound tilts
        let s45 = std::f64::consts::FRAC_1_SQRT_2;
        let test_axes: [[f64; 3]; 5] = [
            [s45, 0.0, s45],                        // pure +Y tilt (45 deg)
            [-0.5, 0.0, 0.866_025_403_784_438_6],   // pure -Y tilt (30 deg)
            [0.0, -s45, s45],                       // pure +X tilt (45 deg)
            [0.45, -0.55, 0.703_562_363_973_514_5], // compound tilt
            [-0.6, 0.4, 0.692_820_323_027_550_9],   // compound tilt #2
        ];
        for (idx, n_raw) in test_axes.iter().enumerate() {
            let len = vec3_norm(*n_raw);
            let n = [n_raw[0] / len, n_raw[1] / len, n_raw[2] / len];
            let eu = compute_3plus2_euler_angles(n, None);
            if idx <= 1 {
                assert!(
                    eu.fanuc_j_deg.abs() > 25.0,
                    "pure Y-tilt #{idx} must have non-zero Fanuc J angle, got: {eu:?}"
                );
            }
            // Verify Fanuc G68.2 intrinsic Z-X-Z: Rz(I) * Rx(J) * Rz(K) * [0, 0, 1]^T == n
            let r_zxz = mat3_mul(
                mat3_mul(rot_z(eu.fanuc_i_deg), rot_x(eu.fanuc_j_deg)),
                rot_z(eu.fanuc_k_deg),
            );
            let z_zxz = [r_zxz[0][2], r_zxz[1][2], r_zxz[2][2]];
            let err_zxz = vec3_norm([z_zxz[0] - n[0], z_zxz[1] - n[1], z_zxz[2] - n[2]]);
            assert!(
                err_zxz < 1e-6,
                "Fanuc Z-X-Z mismatch for axis {n:?}: got {z_zxz:?} (err={err_zxz:.2e}), euler={eu:?}"
            );

            // Verify Siemens CYCLE800 / Heidenhain PLANE SPATIAL intrinsic Z-Y-X:
            // Rz(rot_z) * Ry(rot_y) * Rx(rot_x) * [0, 0, 1]^T == n
            let r_zyx = mat3_mul(
                mat3_mul(rot_z(eu.rot_z_deg), rot_y(eu.rot_y_deg)),
                rot_x(eu.rot_x_deg),
            );
            let z_zyx = [r_zyx[0][2], r_zyx[1][2], r_zyx[2][2]];
            let err_zyx = vec3_norm([z_zyx[0] - n[0], z_zyx[1] - n[1], z_zyx[2] - n[2]]);
            assert!(
                err_zyx < 1e-6,
                "Siemens/Heidenhain Z-Y-X mismatch for axis {n:?}: got {z_zyx:?} (err={err_zyx:.2e}), euler={eu:?}"
            );
        }

        // 2. Build a part with a vertical drill hole + horizontal LH M8 thread + 45-deg chamfer
        let mut doc = PartDocument::empty("V481CamFullTest");
        let mut sk = hainbuch_sketch::Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, 60.0, 60.0, false);
        let sk_id = doc.push_feature(
            "SkBase",
            FeatureKind::Sketch {
                plane: crate::PlaneRef::new(crate::BasePlane::Top, -10.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "Base",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 30.0,
                symmetric: false,
                reverse: false,
            },
        );
        doc.push_feature(
            "Chamfer",
            FeatureKind::Chamfer {
                edge_ids: Vec::new(),
                edge_signatures: Vec::new(),
                distance_mm: 6.0,
            },
        );
        doc.push_feature(
            "VertHole",
            FeatureKind::HoleWizard {
                plane: crate::PlaneRef::new(crate::BasePlane::Top, -10.0),
                x_mm: 0.0,
                y_mm: 0.0,
                diameter_mm: 8.0,
                depth_mm: 20.0,
                through_all: true,
                counterbore_dia_mm: 0.0,
                counterbore_depth_mm: 0.0,
                thread_designation: None,
                countersink_dia_mm: 0.0,
                countersink_angle_deg: 90.0,
                modeled_thread_3d: false,
            },
        );
        // Horizontal LH M8 thread on Front plane (tilted 90 deg from vertical spindle!)
        doc.push_feature(
            "HorizLHM8",
            FeatureKind::Thread {
                face_id: 0,
                face_signature: None,
                plane: crate::PlaneRef::new(crate::BasePlane::Front, 16.0),
                x_mm: 10.0,
                y_mm: 5.0,
                designation: "M8".into(),
                nominal_dia_mm: 8.0,
                pitch_mm: 1.25,
                length_mm: 14.0,
                through_all: false,
                is_internal: true,
                left_hand: true,
                modeled_3d: false,
                add_chamfer_lead: false,
            },
        );
        let out = doc.rebuild(0.3);
        assert!(!out.has_errors(), "rebuild errors: {:?}", out.diagnostics);

        // 2a. Fanuc ISO: OP3C safe Z retract BEFORE G69 and G00 A0.0 B0.0 C0.0
        let cam_iso = generate_cam_program(&doc, &out.mesh, &out.mass_props, &CamConfig::default());
        let iso_lines: Vec<&str> = cam_iso.gcode.lines().map(|l| l.trim()).collect();
        let tap_g69_pos = iso_lines
            .iter()
            .position(|l| l.starts_with("G69 (ENDE GEWINDE-ANSTELLUNG"))
            .expect("OP3C must emit tilted G69 cancel");
        let pre_g69 = iso_lines[tap_g69_pos.saturating_sub(1)];
        assert!(
            pre_g69.starts_with("G00 Z"),
            "OP3C must emit safe G00 Z retract immediately BEFORE G69, got: {pre_g69}"
        );
        assert!(
            iso_lines[tap_g69_pos + 1..(tap_g69_pos + 4).min(iso_lines.len())]
                .iter()
                .any(|l| l.contains("G00 A0.0 B0.0 C0.0")),
            "G00 A0.0 B0.0 C0.0 must follow OP3C G69"
        );

        // 2b. Siemens 840D: CYCLE83 slot 7 FDPR (slot 6 empty) + CYCLE84 negative LH pitch
        let cam_s = generate_cam_program(
            &doc,
            &out.mesh,
            &out.mass_props,
            &CamConfig {
                post_processor: PostProcessor::Siemens840D,
                ..Default::default()
            },
        );
        let cyc83_line = cam_s
            .gcode
            .lines()
            .find(|l| l.trim_start().starts_with("CYCLE83("))
            .expect("Siemens CYCLE83");
        let cyc83_args = cyc83_line
            .split_once('(')
            .and_then(|(_, r)| r.split_once(')'))
            .map(|(a, _)| a)
            .expect("CYCLE83 args");
        let fields83: Vec<&str> = cyc83_args.split(',').collect();
        assert!(
            fields83.len() >= 8,
            "expected >=8 CYCLE83 args, got: {fields83:?}"
        );
        assert!(
            fields83[4].is_empty() && fields83[5].is_empty() && !fields83[6].is_empty(),
            "CYCLE83 must leave DPR (slot 5) and FDEP (slot 6) empty and place dpr in FDPR (slot 7), got: {cyc83_line}"
        );
        let cyc84_line = cam_s
            .gcode
            .lines()
            .find(|l| l.trim_start().starts_with("CYCLE84("))
            .expect("Siemens CYCLE84");
        assert!(
            cyc84_line.contains(",-1.250,"),
            "Siemens CYCLE84 LH thread must emit negative pitch -1.250, got: {cyc84_line}"
        );

        // 2c. Heidenhain TNC: CYCL DEF 7.0 datum shift before PLANE SPATIAL & reset after PLANE RESET,
        // plus valid Klartext syntax for CYCL DEF 200 & 207 (no `;...~`, no `+-`, no block numbers on Q lines)
        let cam_hh = generate_cam_program(
            &doc,
            &out.mesh,
            &out.mass_props,
            &CamConfig {
                post_processor: PostProcessor::HeidenhainTnc,
                ..Default::default()
            },
        );
        let hh_lines: Vec<&str> = cam_hh.gcode.lines().collect();
        let plane_idx = hh_lines
            .iter()
            .position(|l| l.contains("PLANE SPATIAL"))
            .expect("Heidenhain PLANE SPATIAL");
        assert!(
            hh_lines[plane_idx.saturating_sub(4)..plane_idx]
                .iter()
                .any(|l| l.contains("CYCL DEF 7.0 DATUM SHIFT"))
                && hh_lines[plane_idx.saturating_sub(3)..plane_idx]
                    .iter()
                    .any(|l| l.contains("CYCL DEF 7.1 X"))
                && hh_lines[plane_idx.saturating_sub(2)..plane_idx]
                    .iter()
                    .any(|l| l.contains("CYCL DEF 7.2 Y"))
                && hh_lines[plane_idx.saturating_sub(1)].contains("CYCL DEF 7.3 Z"),
            "CYCL DEF 7.0/7.1/7.2/7.3 DATUM SHIFT must immediately precede PLANE SPATIAL"
        );
        let reset_idx = hh_lines
            .iter()
            .position(|l| l.contains("PLANE RESET TURN FMAX"))
            .expect("Heidenhain PLANE RESET");
        let after_reset = &hh_lines[reset_idx + 1..(reset_idx + 5).min(hh_lines.len())];
        assert!(
            after_reset.iter().any(|l| l.contains("CYCL DEF 7.0 DATUM SHIFT"))
                && after_reset.iter().any(|l| l.contains("CYCL DEF 7.1 X+0.000"))
                && after_reset.iter().any(|l| l.contains("CYCL DEF 7.2 Y+0.000"))
                && after_reset.iter().any(|l| l.contains("CYCL DEF 7.3 Z+0.000")),
            "CYCL DEF 7.0 datum shift reset to X+0 Y+0 Z+0 must follow PLANE RESET, got: {after_reset:?}"
        );
        assert!(cam_hh.gcode.contains("CYCL DEF 200 BOHREN ~"));
        assert!(cam_hh.gcode.contains("CYCL DEF 207 GEWINDEBOHREN GS ~"));
        for line in &hh_lines {
            assert!(
                !line.contains("+-"),
                "Heidenhain Klartext must never contain '+-': {line}"
            );
            if let Some(semi) = line.find(';') {
                assert!(
                    !line[semi..].contains('~'),
                    "Heidenhain continuation '~' must NEVER appear after '; comment': {line}"
                );
            }
            let trimmed = line.trim_start();
            if trimmed.starts_with('Q') {
                assert!(
                    line.starts_with("  Q"),
                    "Heidenhain Q-parameter continuation lines must not carry block numbers: {line}"
                );
            }
            // Ensure no numbered line starts directly with Q-parameter
            if let Some((num, rest)) = trimmed.split_once(' ') {
                if !num.is_empty() && num.chars().all(|c| c.is_ascii_digit()) {
                    assert!(
                        !rest.trim_start().starts_with('Q'),
                        "Heidenhain Q-parameter line must NOT have its own block number: {line}"
                    );
                }
            }
        }
    }

    #[test]
    fn neg_x_blind_bore_tapping_orients_outward_and_sanitizes_nc_header() {
        // Block X in [0, 40], Y in [0, 20], Z in [-20, 20] with a blind M8 bore entering at X = 0 (-X face)
        let mut doc = PartDocument::empty("Spanndorn (Rev A)\nM03 S99999 ;%");
        let mut sk = hainbuch_sketch::Sketch2D::new();
        sk.add_constrained_rect(0.0, -20.0, 40.0, 40.0);
        let sk_id = doc.push_feature(
            "BlockSk",
            FeatureKind::Sketch {
                plane: crate::PlaneRef::new(crate::BasePlane::Top, 0.0),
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
        // Right plane at offset 0.0 sits at X = 0 with normal +X pointing INTO the solid [0..40] block
        doc.push_feature(
            "BlindNegXM8",
            FeatureKind::HoleWizard {
                plane: crate::PlaneRef::new(crate::BasePlane::Right, 0.0),
                x_mm: 0.0,
                y_mm: 10.0,
                diameter_mm: 6.8,
                depth_mm: 14.0,
                through_all: false,
                counterbore_dia_mm: 0.0,
                counterbore_depth_mm: 0.0,
                thread_designation: Some("M8".into()),
                countersink_dia_mm: 0.0,
                countersink_angle_deg: 90.0,
                modeled_thread_3d: false,
            },
        );
        let out = doc.rebuild(0.3);
        assert!(!out.has_errors(), "rebuild errors: {:?}", out.diagnostics);

        let cam_iso = generate_cam_program(&doc, &out.mesh, &out.mass_props, &CamConfig::default());
        // 1. Header comment sanitization: balanced single-line O1001 comment, no raw injected G-code line
        let o_line = cam_iso
            .gcode
            .lines()
            .find(|l| l.starts_with("O1001 "))
            .expect("O1001 header");
        assert_eq!(o_line.matches('(').count(), 1);
        assert_eq!(o_line.matches(')').count(), 1);
        assert!(
            !cam_iso.gcode.lines().any(|l| l.trim() == "M03 S99999 ;%"),
            "Unsanitized newline G-code injection must never appear in NC output"
        );

        // 2. -X blind bore G68.2 datum MUST sit at the X = 0 open mouth (NOT X = 14 blind bottom!)
        let g68_line = cam_iso
            .gcode
            .lines()
            .find(|l| l.starts_with("G68.2 ") && l.contains("GEWINDE"))
            .expect("OP3C G68.2 tilted tapping plane");
        let x_val: f64 = g68_line
            .split_whitespace()
            .find_map(|tok| tok.strip_prefix('X').and_then(|v| v.parse::<f64>().ok()))
            .expect("G68.2 X coord");
        assert!(
            x_val.abs() < 0.5,
            "Blind -X bore G68.2 entry X must sit at open X=0 face, got X={x_val:.3}"
        );

        let cam_siemens = generate_cam_program(
            &doc,
            &out.mesh,
            &out.mass_props,
            &CamConfig {
                post_processor: PostProcessor::Siemens840D,
                ..Default::default()
            },
        );
        assert!(
            !cam_siemens
                .gcode
                .lines()
                .any(|l| l.trim().starts_with("M03 S99999")),
            "Siemens 840D header must sanitize part_name newlines"
        );
    }
}
