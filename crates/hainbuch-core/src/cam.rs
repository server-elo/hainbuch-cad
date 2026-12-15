use crate::{MaterialKind, PartDocument};
use hainbuch_kernel::{MassProperties, RenderMesh};
use serde::{Deserialize, Serialize};
use std::fmt::Write as _;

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
        CamTool::with_material(1, "Planfräser Ø50 Z5", ToolType::FaceMill, 50.0, 5, 180.0, 0.12, mat),
        CamTool::with_material(2, "Schaftfräser Ø10 Z4", ToolType::EndMill, 10.0, 4, 140.0, 0.06, mat),
        CamTool::with_material(3, "Kugelfräser Ø6 Z2", ToolType::BallMill, 6.0, 2, 160.0, 0.05, mat),
        CamTool::with_material(4, "VHM-Spiralbohrer Ø6,6", ToolType::Drill, 6.6, 2, 95.0, 0.08, mat),
        CamTool::with_material(5, "5-Achs Schaftfräser Ø8 Z4", ToolType::EndMill, 8.0, 4, 150.0, 0.05, mat),
    ]
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum PostProcessor {
    IsoFanuc,
    Siemens840D,
    HeidenhainTnc,
}

impl Default for PostProcessor {
    fn default() -> Self {
        PostProcessor::IsoFanuc
    }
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
    pub postprocessor_warnings: Vec<String>,
    #[serde(default)]
    pub removed_volume_cm3: f64,
    pub envelope_checks_passed: bool,
    pub verification_status: CamVerificationStatus,
    pub disclaimer: String,
}

pub const CAM_DRAFT_DISCLAIMER: &str =
    "ENTWURF / NICHT MASCHINENGEPRÜFT — Kontinuierliche 2.5D-Swept-Capsule Rohteil-, Werkzeug-, Halter- & Spannmittel-Vorprüfung aktiv, jedoch keine vollständige 5-Achs-Maschinenkinematik-Simulation. Vor Maschinenlauf extern prüfen!";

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

fn tool_for_op(tools: &[CamTool], op_index: u8) -> (f64, f64, f64) {
    let idx = match op_index {
        1 => 0,
        2 => 1,
        3 => 3,
        4 => 2,
        5 => 4,
        _ => 1,
    };
    if let Some(t) = tools.get(idx) {
        (t.diameter_mm * 0.5, t.holder_diameter_mm * 0.5, t.stickout_mm)
    } else {
        (5.0, 23.0, 65.0)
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

    for (idx, seg) in segments.iter().enumerate() {
        // Exact convex AABB machine-envelope check: a line segment lies inside a convex box iff both endpoints do.
        for pt in [seg.from_cad, seg.to_cad] {
            let mc_x = pt[0] as f64;
            let mc_y = -(pt[2] as f64);
            let mc_z = pt[1] as f64;
            if mc_x < env.x_min
                || mc_x > env.x_max
                || mc_y < env.y_min
                || mc_y > env.y_max
                || mc_z < env.z_min
                || mc_z > env.z_max
            {
                if travel_violations.len() < 12 {
                    travel_violations.push(format!(
                        "Seg #{idx}: Verfahrweg überschritten (X={mc_x:.1}, Y={mc_y:.1}, Z={mc_z:.1})"
                    ));
                }
                break;
            }
        }

        let (r_tool, r_holder, stickout) = tool_for_op(tools, seg.op_index);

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

        let ix0 = (((seg_min_x - stock_min[0]) / dx).floor() as isize).clamp(0, (NX - 1) as isize) as usize;
        let ix1 = (((seg_max_x - stock_min[0]) / dx).ceil() as isize).clamp(0, (NX - 1) as isize) as usize;
        let iz0 = (((seg_min_z - stock_min[2]) / dz).floor() as isize).clamp(0, (NZ - 1) as isize) as usize;
        let iz1 = (((seg_max_z - stock_min[2]) / dz).ceil() as isize).clamp(0, (NZ - 1) as isize) as usize;

        let mut seg_rapid_hit = false;
        let mut seg_holder_hit = false;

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
                    } else if y_min < *cell {
                        *cell = y_min.max(stock_min[1]);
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
            && fixture_collisions.is_empty(),
        verification_status: CamVerificationStatus::UnverifiedDraft,
        disclaimer: CAM_DRAFT_DISCLAIMER.to_string(),
        travel_violations,
        rapid_collisions,
        holder_collisions,
        fixture_collisions,
        postprocessor_warnings: Vec::new(),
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
                !t.starts_with(';') && t.starts_with("G83 ")
            }) {
                warnings.push("Siemens 840D: Unkonvertiertes ISO G83 gefunden (erwartet CYCLE83)".into());
            }
        }
        PostProcessor::HeidenhainTnc => {
            if !gcode.contains("BEGIN PGM ") || !gcode.contains("END PGM ") || !gcode.contains("BLK FORM 0.1") {
                warnings.push("Heidenhain TNC: BEGIN PGM, BLK FORM oder END PGM fehlt".into());
            }
            if gcode.lines().any(|l| {
                let rest = l.split_once(' ').map(|(_, r)| r.trim()).unwrap_or(l.trim());
                !rest.starts_with(';') && (rest.starts_with("G00 ") || rest.starts_with("G01 ") || rest.starts_with("G83 "))
            }) {
                warnings.push("Heidenhain TNC: ISO G-Code-Zeile im Klartext-Programm gefunden".into());
            }
        }
    }
    warnings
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
    pub detected_tilted_faces: usize,
    pub stock_min: [f64; 3],
    pub stock_max: [f64; 3],
    pub post_processor: PostProcessor,
    pub safety: CamSafetyReport,
}

/// Exact Möller–Trumbore ray intersection straight down (-Y) from (rx, y_start, rz).
fn raycast_top_y(mesh: &RenderMesh, rx: f64, rz: f64, y_start: f64) -> Option<f64> {
    let mut best_y: Option<f64> = None;
    let pos = &mesh.positions;
    let idxs = &mesh.indices;
    for tri in idxs.chunks_exact(3) {
        let a = pos[tri[0] as usize];
        let b = pos[tri[1] as usize];
        let c = pos[tri[2] as usize];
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
            if y <= y_start + 1e-3 && best_y.map_or(true, |by| y > by) {
                best_y = Some(y);
            }
        }
    }
    best_y
}

fn detect_vertical_holes(mesh: &RenderMesh, mp: &MassProperties) -> Vec<DetectedHole> {
    let max_half = 0.48
        * (mp.bbox_max[0] - mp.bbox_min[0])
            .abs()
            .max((mp.bbox_max[2] - mp.bbox_min[2]).abs());
    let mut raw: Vec<DetectedHole> = Vec::new();
    for f in &mesh.faces {
        if !f.is_cylindrical {
            continue;
        }
        if f.normal[1].abs() < 0.92 {
            continue;
        }
        if f.radius_mm < 1.0 || f.radius_mm >= max_half {
            continue;
        }
        let cx = 0.5 * (f.bbox_min[0] + f.bbox_max[0]) as f64;
        let cz = 0.5 * (f.bbox_min[2] + f.bbox_max[2]) as f64;
        let top_y = f.bbox_max[1] as f64;
        let bot_y = f.bbox_min[1] as f64;
        let depth = (top_y - bot_y).max(2.0);
        if let Some(ex) = raw
            .iter_mut()
            .find(|h| ((h.cx - cx).hypot(h.cz - cz)) < 1.5 && (h.diameter_mm - f.radius_mm * 2.0).abs() < 1.0)
        {
            ex.top_y = ex.top_y.max(top_y);
            ex.depth_mm = ex.depth_mm.max(depth);
        } else {
            raw.push(DetectedHole {
                cx,
                cz,
                diameter_mm: f.radius_mm * 2.0,
                top_y,
                depth_mm: depth,
            });
        }
    }
    raw
}

pub fn generate_cam_program(
    part_doc: &PartDocument,
    mesh: &RenderMesh,
    mp: &MassProperties,
    config: &CamConfig,
) -> CamResult {
    let tools = default_tool_library(part_doc.material);
    let allow = config.stock_allowance_mm.clamp(0.0, 15.0);
    let stock_min = [mp.bbox_min[0] - allow, mp.bbox_min[1], mp.bbox_min[2] - allow];
    let stock_max = [mp.bbox_max[0] + allow, mp.bbox_max[1] + allow, mp.bbox_max[2] + allow];
    let safe_y = stock_max[1] + config.safe_z_mm.max(5.0);

    struct CamEmitter {
        gcode: String,
        segments: Vec<ToolpathSegment>,
        cur_cad: [f64; 3],
        cut_len: f64,
        rapid_len: f64,
        cut_time_min: f64,
    }
    impl CamEmitter {
        fn move_to(&mut self, to_cad: [f64; 3], rapid: bool, feed: f64, op_idx: u8) {
            let d = ((to_cad[0] - self.cur_cad[0]).powi(2)
                + (to_cad[1] - self.cur_cad[1]).powi(2)
                + (to_cad[2] - self.cur_cad[2]).powi(2))
            .sqrt();
            if d > 1e-4 {
                self.segments.push(ToolpathSegment {
                    from_cad: [
                        self.cur_cad[0] as f32,
                        self.cur_cad[1] as f32,
                        self.cur_cad[2] as f32,
                    ],
                    to_cad: [to_cad[0] as f32, to_cad[1] as f32, to_cad[2] as f32],
                    rapid,
                    op_index: op_idx,
                });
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
    }

    let mut em = CamEmitter {
        gcode: String::with_capacity(16 * 1024),
        segments: Vec::new(),
        cur_cad: [stock_min[0], safe_y, stock_min[2]],
        cut_len: 0.0,
        rapid_len: 0.0,
        cut_time_min: 0.0,
    };

    let _ = writeln!(em.gcode, "%");
    let _ = writeln!(em.gcode, "O1001 ({} - HAINBUCH CAM)", part_doc.name.to_uppercase());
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
    let _ = writeln!(em.gcode, "G90 G17 G40 G49 G80 G21 G54");

    // OP 1: 2.5D Planfräsen (Facing)
    if config.enable_facing && mp.volume_mm3 > 1.0 {
        let t1 = &tools[0];
        let _ = writeln!(em.gcode, "\n(OP1: 2.5D PLANFRAESEN - {})", t1.name);
        let _ = writeln!(em.gcode, "T{:02} M06", t1.number);
        let _ = writeln!(em.gcode, "S{} M03", t1.rpm);
        let _ = writeln!(em.gcode, "M08");

        let step = (t1.diameter_mm * config.stepover_ratio.clamp(0.2, 0.85)).max(8.0);
        let over = t1.diameter_mm * 0.55;
        let z_y = mp.bbox_max[1];
        let mut z = stock_min[2];
        let mut dir = 1.0;
        let x0 = stock_min[0] - over;
        let x1 = stock_max[0] + over;
        em.move_to([x0, safe_y, z], true, t1.feed_mm_min, 1);
        em.move_to([x0, z_y, z], false, t1.feed_mm_min * 0.6, 1);
        while z <= stock_max[2] + 0.1 {
            let x_end = if dir > 0.0 { x1 } else { x0 };
            em.move_to([x_end, z_y, z], false, t1.feed_mm_min, 1);
            z += step;
            if z <= stock_max[2] + 0.1 {
                em.move_to([x_end, z_y, z], false, t1.feed_mm_min, 1);
            }
            dir = -dir;
        }
        em.retract(safe_y, t1.feed_mm_min, 1);
    }

    // OP 2: 2.5D Kontur-Schruppen
    if config.enable_contour_25d && mp.volume_mm3 > 1.0 {
        let t2 = &tools[1];
        let _ = writeln!(em.gcode, "\n(OP2: 2.5D KONTUR-SCHRUPPEN - {})", t2.name);
        let _ = writeln!(em.gcode, "T{:02} M06", t2.number);
        let _ = writeln!(em.gcode, "S{} M03", t2.rpm);

        let r = t2.diameter_mm * 0.5 + 0.4;
        let x_lo = mp.bbox_min[0] - r;
        let x_hi = mp.bbox_max[0] + r;
        let z_lo = mp.bbox_min[2] - r;
        let z_hi = mp.bbox_max[2] + r;
        let stepdown = config.stepdown_mm.clamp(1.0, 25.0);
        let mut y = mp.bbox_max[1] - stepdown;
        if y < mp.bbox_min[1] {
            y = mp.bbox_min[1];
        }
        loop {
            em.move_to([x_lo, safe_y, z_lo], true, t2.feed_mm_min, 2);
            em.move_to([x_lo, y, z_lo], false, t2.feed_mm_min * 0.5, 2);
            em.move_to([x_hi, y, z_lo], false, t2.feed_mm_min, 2);
            em.move_to([x_hi, y, z_hi], false, t2.feed_mm_min, 2);
            em.move_to([x_lo, y, z_hi], false, t2.feed_mm_min, 2);
            em.move_to([x_lo, y, z_lo], false, t2.feed_mm_min, 2);
            em.move_to([x_lo, safe_y, z_lo], true, t2.feed_mm_min, 2);
            if y <= mp.bbox_min[1] + 0.05 {
                break;
            }
            y = (y - stepdown).max(mp.bbox_min[1]);
        }
    }

    // OP 3: Bohrzyklus (G83) for automatically detected vertical holes
    let detected_holes = detect_vertical_holes(mesh, mp);
    if config.enable_drilling && !detected_holes.is_empty() {
        let t4 = &tools[3];
        let _ = writeln!(em.gcode, "\n(OP3: BOHRZYKLUS G83 - {} BOHRUNGEN ERKANNT)", detected_holes.len());
        let _ = writeln!(em.gcode, "T{:02} M06", t4.number);
        let _ = writeln!(em.gcode, "S{} M03", t4.rpm);
        for (i, h) in detected_holes.iter().enumerate() {
            let y_bot = h.top_y - h.depth_mm;
            em.move_to([h.cx, safe_y, h.cz], true, t4.feed_mm_min, 3);
            let _ = writeln!(
                em.gcode,
                "G83 X{:.3} Y{:.3} Z{:.3} R{:.3} Q4.0 F{:.0} (BOHRUNG {} D{:.1})",
                h.cx,
                -h.cz,
                y_bot,
                h.top_y + 2.0,
                t4.feed_mm_min * 0.7,
                i + 1,
                h.diameter_mm
            );
            em.segments.push(ToolpathSegment {
                from_cad: [h.cx as f32, (h.top_y + 2.0) as f32, h.cz as f32],
                to_cad: [h.cx as f32, y_bot as f32, h.cz as f32],
                rapid: false,
                op_index: 3,
            });
            em.segments.push(ToolpathSegment {
                from_cad: [h.cx as f32, y_bot as f32, h.cz as f32],
                to_cad: [h.cx as f32, safe_y as f32, h.cz as f32],
                rapid: true,
                op_index: 3,
            });
            em.cut_len += h.depth_mm;
            em.cut_time_min += h.depth_mm / (t4.feed_mm_min * 0.7).max(40.0);
            em.cur_cad = [h.cx, safe_y, h.cz];
        }
        let _ = writeln!(em.gcode, "G80");
    }

    // OP 4: 3-Achs-Abzeilen (Parallel ball-mill raster over exact B-Rep mesh heights)
    if config.enable_3axis_surface && !mesh.positions.is_empty() {
        let t3 = &tools[2];
        let _ = writeln!(em.gcode, "\n(OP4: 3-ACHS SCHLICHT-ABZEILEN - {})", t3.name);
        let _ = writeln!(em.gcode, "T{:02} M06", t3.number);
        let _ = writeln!(em.gcode, "S{} M03", t3.rpm);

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
            for step in 0..=samples {
                let ix = if rev { samples - step } else { step };
                let x = mp.bbox_min[0] + dx * (ix as f64) / (samples as f64);
                if let Some(hy) = raycast_top_y(mesh, x, z, y_hi) {
                    let pt = [x, hy + r_ball * 0.15, z];
                    if !engaged {
                        em.move_to([x, safe_y, z], true, t3.feed_mm_min, 4);
                        em.move_to(pt, false, t3.feed_mm_min * 0.6, 4);
                        engaged = true;
                    } else {
                        em.move_to(pt, false, t3.feed_mm_min, 4);
                    }
                } else if engaged {
                    em.retract(safe_y, t3.feed_mm_min, 4);
                    engaged = false;
                }
            }
            if engaged {
                em.retract(safe_y, t3.feed_mm_min, 4);
            }
        }
    }

    // OP 5: 5-Achs-Anstellung (3+2 Indexed Tilted Planar Faces)
    let tilted_faces: Vec<_> = mesh
        .faces
        .iter()
        .filter(|f| f.is_planar && f.normal[1].abs() > 0.08 && f.normal[1].abs() < 0.97 && f.area_mm2 > 20.0)
        .take(4)
        .collect();
    if config.enable_5axis_indexed && !tilted_faces.is_empty() {
        let t5 = &tools[4];
        let _ = writeln!(
            em.gcode,
            "\n(OP5: 5-ACHS ANSTELLUNG 3+2 - {} GENEIGTE FLAECHEN)",
            tilted_faces.len()
        );
        let _ = writeln!(em.gcode, "T{:02} M06", t5.number);
        let _ = writeln!(em.gcode, "S{} M03", t5.rpm);
        for (idx, f) in tilted_faces.iter().enumerate() {
            let nx = f.normal[0] as f64;
            let ny = f.normal[1] as f64;
            let nz = f.normal[2] as f64;
            let a_deg = nz.atan2(ny).to_degrees();
            let b_deg = (-nx).asin().to_degrees();
            let cx = f.centroid[0] as f64;
            let cy = f.centroid[1] as f64;
            let cz = f.centroid[2] as f64;
            let _ = writeln!(
                em.gcode,
                "G68.2 X{:.3} Y{:.3} Z{:.3} I{:.2} J{:.2} K0.0 (FLAECHE #{})",
                cx, -cz, cy, a_deg, b_deg, f.id
            );
            let _ = writeln!(em.gcode, "G00 A{:.2} B{:.2}", a_deg, b_deg);
            let span = (f.area_mm2.sqrt() * 0.35).clamp(4.0, 25.0);
            let approach = [cx + nx * 8.0, cy + ny * 8.0, cz + nz * 8.0];
            let p1 = [cx - span * 0.5, cy, cz];
            let p2 = [cx + span * 0.5, cy, cz];
            em.move_to(approach, true, t5.feed_mm_min, 5);
            em.move_to(p1, false, t5.feed_mm_min * 0.7, 5);
            em.move_to(p2, false, t5.feed_mm_min, 5);
            em.move_to(approach, true, t5.feed_mm_min, 5);
            let _ = writeln!(em.gcode, "G69 (ENDE ANSTELLUNG {})", idx + 1);
        }
        let _ = writeln!(em.gcode, "G00 A0.0 B0.0");
    }

    let _ = writeln!(em.gcode, "\nM09");
    let _ = writeln!(em.gcode, "M05");
    let _ = writeln!(em.gcode, "G00 Z{:.3}", safe_y + 20.0);
    let _ = writeln!(em.gcode, "G00 X0.000 Y0.000");
    let _ = writeln!(em.gcode, "M30");
    let _ = writeln!(em.gcode, "%");

    // Safety validation: exact continuous swept-capsule 2.5D stock, holder & fixture checks
    let mut safety = validate_toolpath_safety(
        &em.segments,
        &tools,
        stock_min,
        stock_max,
        config.machine_envelope,
        &config.fixtures,
    );

    let final_gcode = postprocess_gcode(
        &em.gcode,
        &part_doc.name,
        &tools,
        &detected_holes,
        safe_y,
        stock_min,
        stock_max,
        config.post_processor,
    );
    safety.postprocessor_warnings = validate_postprocessor_output(&final_gcode, config.post_processor);
    if !safety.postprocessor_warnings.is_empty() {
        safety.envelope_checks_passed = false;
    }

    CamResult {
        tools,
        segments: em.segments,
        gcode: final_gcode,
        estimated_time_min: em.cut_time_min + 0.5,
        total_cut_length_mm: em.cut_len,
        total_rapid_length_mm: em.rapid_len,
        detected_holes,
        detected_tilted_faces: tilted_faces.len(),
        stock_min,
        stock_max,
        post_processor: config.post_processor,
        safety,
    }
}

fn postprocess_gcode(
    iso: &str,
    part_name: &str,
    tools: &[CamTool],
    detected_holes: &[DetectedHole],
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
            let _ = writeln!(out, "; WERKSTUECK: {}", part_name);
            let _ = writeln!(out, "G54 G90 G17 G71");
            let mut hole_idx = 0usize;
            for line in iso.lines() {
                let t = line.trim();
                if t == "%" || t.starts_with('O') {
                    continue;
                }
                if t.starts_with('(') && t.ends_with(')') {
                    let _ = writeln!(out, "; {}", &t[1..t.len() - 1]);
                } else if t.starts_with("G83 ") {
                    if let Some(h) = detected_holes.get(hole_idx) {
                        let rtp = safe_y;
                        let rfp = h.top_y;
                        let dp = h.top_y - h.depth_mm;
                        let dpr = (h.depth_mm / 3.0).clamp(2.0, 6.0);
                        let _ = writeln!(out, "G00 X{:.3} Y{:.3}", h.cx, -h.cz);
                        let _ = writeln!(
                            out,
                            "CYCLE83({rtp:.2},{rfp:.2},2.00,{dp:.2},,{dpr:.2},,0.20,1,0,1,0) ; BOHRUNG {} D{:.1} TIEFE {:.1}",
                            hole_idx + 1,
                            h.diameter_mm,
                            h.depth_mm
                        );
                    }
                    hole_idx += 1;
                } else if t.starts_with("G68.2 ") {
                    let _ = writeln!(out, "; 3+2 Anstellung (Parameter vor Einsatz verifizieren): {t}");
                    let _ = writeln!(out, "CYCLE800(1,\"DMU50\",100000,57,0,0,0,0,0,0,0,0,0,1)");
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
            let pgm = if pgm.is_empty() { "HAINBUCH".to_string() } else { pgm.to_uppercase() };
            let mut out = String::with_capacity(iso.len() + 512);
            let mut n = 0usize;
            let mut emit = |s: &str| {
                let _ = writeln!(out, "{n} {s}");
                n += 1;
            };
            emit(&format!("BEGIN PGM {pgm} MM"));
            emit("; *** ENTWURF / NICHT MASCHINENGEPRUEFT - VOR MASCHINENLAUF EXTERN SIMULIEREN ***");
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
            for line in iso.lines() {
                let t = line.trim();
                if t.is_empty() || t == "%" || t.starts_with('O') || t.starts_with("G90") || t.starts_with("G80") {
                    continue;
                }
                if t.starts_with('(') && t.ends_with(')') {
                    emit(&format!("; {}", &t[1..t.len() - 1]));
                } else if t.starts_with('T') && t.contains("M06") {
                    let tnum: u32 = t[1..3].trim().parse().unwrap_or(1);
                    cur_rpm = tools.iter().find(|tl| tl.number == tnum).map(|tl| tl.rpm).unwrap_or(cur_rpm);
                    emit(&format!("TOOL CALL {tnum} Z S{cur_rpm}"));
                } else if t.starts_with('S') && t.contains("M03") {
                    emit("M3");
                } else if t.starts_with("G00 ") {
                    let coords = t.trim_start_matches("G00 ").trim();
                    emit(&format!("L {coords} R0 FMAX"));
                } else if t.starts_with("G01 ") {
                    let coords = t.trim_start_matches("G01 ").trim();
                    emit(&format!("L {coords} R0"));
                } else if t.starts_with("G83 ") {
                    if let Some(h) = detected_holes.get(hole_idx) {
                        let peck = (h.depth_mm / 3.0).clamp(2.0, 6.0);
                        let retract = (safe_y - h.top_y).max(5.0);
                        emit("CYCL DEF 200 BOHREN ~");
                        emit("  Q200=+2.00 ;SICHERHEITS-ABST. ~");
                        emit(&format!("  Q201=-{:.2} ;TIEFE ~", h.depth_mm));
                        emit(&format!("  Q206=+{:.0} ;VORSCHUB TIEFENZ. ~", drill_feed));
                        emit(&format!("  Q202=+{:.2} ;ZUSTELL-TIEFE ~", peck));
                        emit(&format!("  Q203=+{:.2} ;KOOR. OBERFLAECHE ~", h.top_y));
                        emit(&format!("  Q204=+{:.2} ;2. SICHERHEITS-ABST.", retract));
                        emit(&format!("L X{:.3} Y{:.3} R0 FMAX M99", h.cx, -h.cz));
                    }
                    hole_idx += 1;
                } else if t == "M09" || t == "M05" {
                    emit(t);
                } else if t == "M30" {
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

    #[test]
    fn cam_generates_25d_drilling_and_3axis_gcode_for_flange() {
        let doc = PartDocument::sample_hainbuch_flange();
        let out = doc.rebuild(0.25);
        let cfg = CamConfig::default();
        let cam = generate_cam_program(&doc, &out.mesh, &out.mass_props, &cfg);

        assert_eq!(cam.tools.len(), 5);
        assert!(!cam.segments.is_empty());
        assert!(cam.total_cut_length_mm > 200.0);
        assert!(!cam.detected_holes.is_empty(), "expected bolt circle holes detected");
        assert!(cam.gcode.contains("G90 G17"));
        assert!(cam.gcode.contains("G83 "));
        assert!(cam.gcode.contains("M30"));
        assert!(cam.gcode.contains("NICHT MASCHINENGEPRUEFT"));
        assert_eq!(cam.safety.verification_status, CamVerificationStatus::UnverifiedDraft);
        assert!(
            cam.safety.envelope_checks_passed,
            "expected safe DMU50 envelope: {:?}",
            cam.safety
        );
        assert!(cam.safety.removed_volume_cm3 > 10.0, "expected real stock removal volume");
        assert!(cam.safety.postprocessor_warnings.is_empty());
    }

    #[test]
    fn siemens_and_heidenhain_postprocessors_use_real_hole_depths_and_detect_swept_and_holder_collisions() {
        let doc = PartDocument::sample_hainbuch_flange();
        let out = doc.rebuild(0.25);
        let tools = default_tool_library(doc.material);

        let mut cfg_hh = CamConfig::default();
        cfg_hh.post_processor = PostProcessor::HeidenhainTnc;
        let cam_hh = generate_cam_program(&doc, &out.mesh, &out.mass_props, &cfg_hh);
        assert!(cam_hh.gcode.contains("BEGIN PGM "));
        assert!(cam_hh.gcode.contains("NICHT MASCHINENGEPRUEFT"));
        assert!(cam_hh.gcode.contains("BLK FORM 0.1"));
        assert!(cam_hh.gcode.contains("TOOL CALL "));
        assert!(cam_hh.gcode.contains("CYCL DEF 200 BOHREN"));
        assert!(cam_hh.gcode.contains("R0 FMAX M99"));
        assert!(!cam_hh.gcode.contains("Q4.0"), "Heidenhain must not leak ISO G83 Q4.0 tokens");
        assert!(cam_hh.safety.postprocessor_warnings.is_empty(), "{:?}", cam_hh.safety.postprocessor_warnings);
        // Must emit the ACTUAL detected hole depth in Q201 (not a hardcoded constant!)
        let expected_q201 = format!("Q201=-{:.2}", cam_hh.detected_holes[0].depth_mm);
        assert!(
            cam_hh.gcode.contains(&expected_q201),
            "expected actual hole depth {} in Heidenhain Q201",
            expected_q201
        );
        assert!(cam_hh.gcode.contains("END PGM "));

        let mut cfg_s = CamConfig::default();
        cfg_s.post_processor = PostProcessor::Siemens840D;
        cfg_s.machine_envelope = MachineEnvelope {
            x_min: -10.0,
            x_max: 10.0,
            y_min: -10.0,
            y_max: 10.0,
            z_min: -10.0,
            z_max: 10.0,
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
        assert!(!diag_rep.rapid_collisions.is_empty(), "diagonal rapid plunge MUST be caught!");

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
        assert!(!graze_rep.rapid_collisions.is_empty(), "swept cutter edge graze MUST be caught!");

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
}
