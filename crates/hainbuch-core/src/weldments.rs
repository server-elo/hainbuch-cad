//! Structural Weldments Engine (DIN / EN Steel Profiles, 3D Mitered Frame B-Rep & Saw Cut List).
//!
//! Supports standard EN 10365 I-beams (`IPE 80/100/120`, `HEA 100`), EN 10219 hollow sections
//! (`SHS 40x40x3`, `SHS 60x60x4`, `RHS 80x40x3`, `RoundTube 48.3x3.2`), and EN 10056 equal-leg
//! angles (`L 50x50x5`).

use hainbuch_kernel::{BrepSolid, PlaneFrame};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// Standard DIN/EN structural steel profile catalog for parametric weldment frames.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum WeldmentProfileKind {
    /// EN 10365 IPE 80 I-beam (`h=80, b=46, tw=3.8, tf=5.2 mm`).
    Ipe80,
    /// EN 10365 IPE 100 I-beam (`h=100, b=55, tw=4.1, tf=5.7 mm`).
    Ipe100,
    /// EN 10365 IPE 120 I-beam (`h=120, b=64, tw=4.4, tf=6.3 mm`).
    Ipe120,
    /// EN 10365 HEA 100 wide-flange H-beam (`h=96, b=100, tw=5.0, tf=8.0 mm`).
    Hea100,
    /// EN 10219 Square Hollow Section `40 x 40 x 3 mm`.
    Shs40x40x3,
    /// EN 10219 Square Hollow Section `60 x 60 x 4 mm`.
    Shs60x60x4,
    /// EN 10219 Rectangular Hollow Section `80 x 40 x 3 mm`.
    Rhs80x40x3,
    /// EN 10056 Equal-leg L-angle `50 x 50 x 5 mm`.
    LAngle50x50x5,
    /// EN 10219 Circular Hollow Tube `OD 48.3 x 3.2 mm` (DN40).
    RoundTube48x3,
}

impl WeldmentProfileKind {
    pub const ALL: &'static [WeldmentProfileKind] = &[
        WeldmentProfileKind::Ipe80,
        WeldmentProfileKind::Ipe100,
        WeldmentProfileKind::Ipe120,
        WeldmentProfileKind::Hea100,
        WeldmentProfileKind::Shs40x40x3,
        WeldmentProfileKind::Shs60x60x4,
        WeldmentProfileKind::Rhs80x40x3,
        WeldmentProfileKind::LAngle50x50x5,
        WeldmentProfileKind::RoundTube48x3,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::Ipe80 => "EN 10365 IPE 80",
            Self::Ipe100 => "EN 10365 IPE 100",
            Self::Ipe120 => "EN 10365 IPE 120",
            Self::Hea100 => "EN 10365 HEA 100",
            Self::Shs40x40x3 => "EN 10219 SHS 40x40x3",
            Self::Shs60x60x4 => "EN 10219 SHS 60x60x4",
            Self::Rhs80x40x3 => "EN 10219 RHS 80x40x3",
            Self::LAngle50x50x5 => "EN 10056 L 50x50x5",
            Self::RoundTube48x3 => "EN 10219 Rohr 48.3x3.2",
        }
    }

    pub fn from_name(s: &str) -> Option<Self> {
        match s.trim().to_ascii_lowercase().as_str() {
            "ipe80" | "ipe_80" | "ipe 80" => Some(Self::Ipe80),
            "ipe100" | "ipe_100" | "ipe 100" => Some(Self::Ipe100),
            "ipe120" | "ipe_120" | "ipe 120" => Some(Self::Ipe120),
            "hea100" | "hea_100" | "hea 100" => Some(Self::Hea100),
            "shs40" | "shs40x40x3" | "shs_40x40x3" => Some(Self::Shs40x40x3),
            "shs60" | "shs60x60x4" | "shs_60x60x4" => Some(Self::Shs60x60x4),
            "rhs80" | "rhs80x40x3" | "rhs_80x40x3" => Some(Self::Rhs80x40x3),
            "l50" | "l50x50x5" | "langle50x50x5" | "l_angle_50x50x5" => Some(Self::LAngle50x50x5),
            "tube48" | "roundtube48x3" | "round_tube_48x3" | "rohr48" => Some(Self::RoundTube48x3),
            _ => None,
        }
    }

    /// Exact cross-sectional area in `mm^2` matching the built B-Rep profile.
    pub fn cross_section_area_mm2(self) -> f64 {
        match self {
            Self::Ipe80 => i_beam_area(80.0, 46.0, 3.8, 5.2),
            Self::Ipe100 => i_beam_area(100.0, 55.0, 4.1, 5.7),
            Self::Ipe120 => i_beam_area(120.0, 64.0, 4.4, 6.3),
            Self::Hea100 => i_beam_area(96.0, 100.0, 5.0, 8.0),
            Self::Shs40x40x3 => 40.0 * 40.0 - 34.0 * 34.0,
            Self::Shs60x60x4 => 60.0 * 60.0 - 52.0 * 52.0,
            Self::Rhs80x40x3 => 80.0 * 40.0 - 74.0 * 34.0,
            Self::LAngle50x50x5 => 50.0 * 5.0 + 45.0 * 5.0,
            Self::RoundTube48x3 => {
                let ro = 48.3 * 0.5;
                let ri = ro - 3.2;
                std::f64::consts::PI * (ro * ro - ri * ri)
            }
        }
    }

    /// Bounding radius of the cross-section around the centerline (`mm`), used to extend miter
    /// joints cleanly prior to bisector plane trimming.
    pub fn bounding_radius_mm(self) -> f64 {
        match self {
            Self::Ipe80 => (40.0_f64.hypot(23.0)) + 2.0,
            Self::Ipe100 => (50.0_f64.hypot(27.5)) + 2.0,
            Self::Ipe120 => (60.0_f64.hypot(32.0)) + 2.0,
            Self::Hea100 => (48.0_f64.hypot(50.0)) + 2.0,
            Self::Shs40x40x3 => (20.0_f64.hypot(20.0)) + 2.0,
            Self::Shs60x60x4 => (30.0_f64.hypot(30.0)) + 2.0,
            Self::Rhs80x40x3 => (40.0_f64.hypot(20.0)) + 2.0,
            Self::LAngle50x50x5 => (25.0_f64.hypot(25.0)) + 2.0,
            Self::RoundTube48x3 => 24.15 + 2.0,
        }
    }
}

fn i_beam_area(h: f64, b: f64, tw: f64, tf: f64) -> f64 {
    2.0 * b * tf + (h - 2.0 * tf) * tw
}

fn i_beam_polygon(h: f64, b: f64, tw: f64, tf: f64) -> Vec<[f64; 2]> {
    let hh = 0.5 * h;
    let hb = 0.5 * b;
    let htw = 0.5 * tw;
    let y_web = hh - tf;
    vec![
        [-hb, -hh],
        [hb, -hh],
        [hb, -y_web],
        [htw, -y_web],
        [htw, y_web],
        [hb, y_web],
        [hb, hh],
        [-hb, hh],
        [-hb, y_web],
        [-htw, y_web],
        [-htw, -y_web],
        [-hb, -y_web],
    ]
}

fn rect_polygon(w: f64, h: f64) -> Vec<[f64; 2]> {
    let hw = 0.5 * w;
    let hh = 0.5 * h;
    vec![[-hw, -hh], [hw, -hh], [hw, hh], [-hw, hh]]
}

fn l_angle_polygon(leg: f64, t: f64) -> Vec<[f64; 2]> {
    let hl = 0.5 * leg;
    vec![
        [-hl, -hl],
        [hl, -hl],
        [hl, -hl + t],
        [-hl + t, -hl + t],
        [-hl + t, hl],
        [-hl, hl],
    ]
}

/// One structural steel member defined by 3D centerline endpoints and cross-section roll angle.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct WeldmentMember {
    pub start_mm: [f64; 3],
    pub end_mm: [f64; 3],
    #[serde(default)]
    pub roll_deg: f64,
}

/// Complete specification of a parametric structural weldment frame feature.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct WeldmentFrameSpec {
    pub profile: WeldmentProfileKind,
    pub members: Vec<WeldmentMember>,
    #[serde(default = "default_miter_corners")]
    pub miter_corners: bool,
}

fn default_miter_corners() -> bool {
    true
}

impl Default for WeldmentFrameSpec {
    fn default() -> Self {
        Self {
            profile: WeldmentProfileKind::Shs40x40x3,
            members: vec![
                WeldmentMember {
                    start_mm: [0.0, 0.0, 0.0],
                    end_mm: [400.0, 0.0, 0.0],
                    roll_deg: 0.0,
                },
                WeldmentMember {
                    start_mm: [400.0, 0.0, 0.0],
                    end_mm: [400.0, 300.0, 0.0],
                    roll_deg: 0.0,
                },
                WeldmentMember {
                    start_mm: [400.0, 300.0, 0.0],
                    end_mm: [0.0, 300.0, 0.0],
                    roll_deg: 0.0,
                },
                WeldmentMember {
                    start_mm: [0.0, 300.0, 0.0],
                    end_mm: [0.0, 0.0, 0.0],
                    roll_deg: 0.0,
                },
            ],
            miter_corners: true,
        }
    }
}

/// One grouped line item in a shop-floor Structural Weldment Cut List.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct WeldmentCutListItem {
    pub item_no: usize,
    pub profile_label: String,
    pub length_mm: f64,
    pub start_cut_deg: f64,
    pub end_cut_deg: f64,
    pub quantity: usize,
    pub unit_mass_kg: f64,
    pub total_mass_kg: f64,
}

/// Aggregated structural steel Cut List for BOM, procurement, and miter-saw preparation.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct WeldmentCutListReport {
    pub profile_label: String,
    pub items: Vec<WeldmentCutListItem>,
    pub total_member_count: usize,
    pub total_length_mm: f64,
    pub total_mass_kg: f64,
}

fn vec_sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn vec_add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn vec_scale(a: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}

fn vec_dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn vec_cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn vec_len(a: [f64; 3]) -> f64 {
    vec_dot(a, a).sqrt()
}

fn vec_norm(a: [f64; 3]) -> Option<[f64; 3]> {
    let l = vec_len(a);
    if !l.is_finite() || l < 1e-9 {
        None
    } else {
        Some([a[0] / l, a[1] / l, a[2] / l])
    }
}

fn parallel_transport_vec(v: [f64; 3], from_dir: [f64; 3], to_dir: [f64; 3]) -> [f64; 3] {
    let cos_t = vec_dot(from_dir, to_dir).clamp(-1.0, 1.0);
    if cos_t > 1.0 - 1e-9 || cos_t < -1.0 + 1e-9 {
        // Same or antiparallel axis: v is already orthogonal to to_dir
        let proj = vec_sub(v, vec_scale(to_dir, vec_dot(v, to_dir)));
        return vec_norm(proj).unwrap_or(v);
    }
    let cross_ab = vec_cross(from_dir, to_dir);
    let sin_t = vec_len(cross_ab);
    let Some(k) = vec_norm(cross_ab) else {
        return v;
    };
    let kv = vec_cross(k, v);
    let k_dot_v = vec_dot(k, v);
    let v_rot = vec_add(
        vec_add(vec_scale(v, cos_t), vec_scale(kv, sin_t)),
        vec_scale(k, k_dot_v * (1.0 - cos_t)),
    );
    let proj = vec_sub(v_rot, vec_scale(to_dir, vec_dot(v_rot, to_dir)));
    vec_norm(proj).unwrap_or(v_rot)
}

fn default_up_for_axis(axis_dir: [f64; 3]) -> [f64; 3] {
    if axis_dir[2].abs() < 0.9 {
        [0.0, 0.0, 1.0]
    } else {
        [0.0, 1.0, 0.0]
    }
}

/// Computes a consistent reference `up` (`v0`) vector for every member in `spec` using
/// corner-plane detection + rotation-minimizing parallel transport across connected joints,
/// so rectangular/I-beam profiles never twist 90° when turning horizontal corners (e.g. X -> Z).
fn compute_consistent_member_ups(spec: &WeldmentFrameSpec) -> Vec<[f64; 3]> {
    const JOINT_TOL_MM: f64 = 0.5;
    let n = spec.members.len();
    let axes: Vec<Option<[f64; 3]>> = spec
        .members
        .iter()
        .map(|m| vec_norm(vec_sub(m.end_mm, m.start_mm)))
        .collect();
    let mut ups: Vec<Option<[f64; 3]>> = vec![None; n];

    for seed in 0..n {
        if ups[seed].is_some() {
            continue;
        }
        let Some(seed_axis) = axes[seed] else {
            ups[seed] = Some([0.0, 1.0, 0.0]);
            continue;
        };

        // Check connected corners in this component to pick a natural, non-flipping plane normal
        // (preferring +Y for horizontal XZ corners, +Z for XY corners, +X for YZ corners).
        let mut comp_indices = vec![seed];
        let mut seen = vec![false; n];
        seen[seed] = true;
        let mut head = 0usize;
        while head < comp_indices.len() {
            let cur = comp_indices[head];
            head += 1;
            let mc = &spec.members[cur];
            for (j, mj) in spec.members.iter().enumerate() {
                if seen[j] || axes[j].is_none() {
                    continue;
                }
                let touches = vec_len(vec_sub(mc.start_mm, mj.start_mm)) <= JOINT_TOL_MM
                    || vec_len(vec_sub(mc.start_mm, mj.end_mm)) <= JOINT_TOL_MM
                    || vec_len(vec_sub(mc.end_mm, mj.start_mm)) <= JOINT_TOL_MM
                    || vec_len(vec_sub(mc.end_mm, mj.end_mm)) <= JOINT_TOL_MM;
                if touches {
                    seen[j] = true;
                    comp_indices.push(j);
                }
            }
        }

        let mut corner_normal_sum = [0.0_f64; 3];
        let mut has_horizontal_xz_corner = false;
        let mut has_xy_corner = false;
        for &ia in &comp_indices {
            let Some(aa) = axes[ia] else { continue };
            let ma = &spec.members[ia];
            for &ib in &comp_indices {
                if ib <= ia {
                    continue;
                }
                let Some(ab) = axes[ib] else { continue };
                let mb = &spec.members[ib];
                let touches = vec_len(vec_sub(ma.start_mm, mb.start_mm)) <= JOINT_TOL_MM
                    || vec_len(vec_sub(ma.start_mm, mb.end_mm)) <= JOINT_TOL_MM
                    || vec_len(vec_sub(ma.end_mm, mb.start_mm)) <= JOINT_TOL_MM
                    || vec_len(vec_sub(ma.end_mm, mb.end_mm)) <= JOINT_TOL_MM;
                if !touches {
                    continue;
                }
                if let Some(mut cn) = vec_norm(vec_cross(aa, ab)) {
                    if cn[1].abs() >= 0.85 {
                        has_horizontal_xz_corner = true;
                        if cn[1] < 0.0 {
                            cn = vec_scale(cn, -1.0);
                        }
                    } else if cn[2].abs() >= 0.85 {
                        has_xy_corner = true;
                        if cn[2] < 0.0 {
                            cn = vec_scale(cn, -1.0);
                        }
                    } else if cn[0] < 0.0 {
                        cn = vec_scale(cn, -1.0);
                    }
                    corner_normal_sum = vec_add(corner_normal_sum, cn);
                }
            }
        }

        let raw_seed_up = if has_horizontal_xz_corner && seed_axis[1].abs() < 0.9 {
            [0.0, 1.0, 0.0]
        } else if has_xy_corner && seed_axis[2].abs() < 0.9 {
            [0.0, 0.0, 1.0]
        } else if let Some(cn) = vec_norm(corner_normal_sum) {
            if vec_dot(cn, seed_axis).abs() < 0.9 {
                cn
            } else {
                default_up_for_axis(seed_axis)
            }
        } else {
            default_up_for_axis(seed_axis)
        };

        let seed_u0 = vec_norm(vec_cross(raw_seed_up, seed_axis)).unwrap_or([1.0, 0.0, 0.0]);
        let seed_v0 = vec_norm(vec_cross(seed_axis, seed_u0)).unwrap_or([0.0, 1.0, 0.0]);
        ups[seed] = Some(seed_v0);

        // BFS parallel-transport v0 across joints in this connected component
        let mut queue = std::collections::VecDeque::new();
        queue.push_back(seed);
        while let Some(cur) = queue.pop_front() {
            let (Some(cur_axis), Some(cur_v0)) = (axes[cur], ups[cur]) else {
                continue;
            };
            let mc = &spec.members[cur];
            for &j in &comp_indices {
                if ups[j].is_some() {
                    continue;
                }
                let Some(j_axis) = axes[j] else { continue };
                let mj = &spec.members[j];
                // Determine travel tangent entering joint along `cur` and leaving joint along `j`
                let joint_dirs = if vec_len(vec_sub(mc.end_mm, mj.start_mm)) <= JOINT_TOL_MM {
                    Some((cur_axis, j_axis))
                } else if vec_len(vec_sub(mc.end_mm, mj.end_mm)) <= JOINT_TOL_MM {
                    Some((cur_axis, vec_scale(j_axis, -1.0)))
                } else if vec_len(vec_sub(mc.start_mm, mj.start_mm)) <= JOINT_TOL_MM {
                    Some((vec_scale(cur_axis, -1.0), j_axis))
                } else if vec_len(vec_sub(mc.start_mm, mj.end_mm)) <= JOINT_TOL_MM {
                    Some((vec_scale(cur_axis, -1.0), vec_scale(j_axis, -1.0)))
                } else {
                    None
                };
                if let Some((t_in, t_out)) = joint_dirs {
                    let transported = parallel_transport_vec(cur_v0, t_in, t_out);
                    let u0_j = vec_norm(vec_cross(transported, j_axis)).unwrap_or([1.0, 0.0, 0.0]);
                    let v0_j = vec_norm(vec_cross(j_axis, u0_j)).unwrap_or([0.0, 1.0, 0.0]);
                    ups[j] = Some(v0_j);
                    queue.push_back(j);
                }
            }
        }
    }

    ups.into_iter()
        .enumerate()
        .map(|(i, u)| u.unwrap_or_else(|| axes[i].map_or([0.0, 1.0, 0.0], default_up_for_axis)))
        .collect()
}

fn member_local_frame_with_up(
    origin: [f64; 3],
    axis_dir: [f64; 3],
    ref_up: [f64; 3],
    roll_deg: f64,
) -> PlaneFrame {
    let up = if vec_dot(ref_up, axis_dir).abs() < 0.98 {
        ref_up
    } else {
        default_up_for_axis(axis_dir)
    };
    let u0 = vec_norm(vec_cross(up, axis_dir)).unwrap_or([1.0, 0.0, 0.0]);
    let v0 = vec_norm(vec_cross(axis_dir, u0)).unwrap_or([0.0, 1.0, 0.0]);
    let r = roll_deg.to_radians();
    let (sr, cr) = (r.sin(), r.cos());
    let u = vec_add(vec_scale(u0, cr), vec_scale(v0, sr));
    let v = vec_add(vec_scale(u0, -sr), vec_scale(v0, cr));
    PlaneFrame {
        origin,
        u_axis: u,
        v_axis: v,
        normal: axis_dir,
    }
}

/// Finds all miter-bisector keep normals, saw cut angles (`deg`), and `cot(alpha / 2)` extension
/// factors at `endpoint` for member `idx` so both acute and 3-way 3D frame corners trim cleanly.
fn find_endpoint_miters(
    members: &[WeldmentMember],
    idx: usize,
    endpoint: [f64; 3],
    dir_into_self: [f64; 3],
) -> Vec<([f64; 3], f64, f64)> {
    const JOINT_TOL_MM: f64 = 0.5;
    let mut miters = Vec::new();
    for (j, other) in members.iter().enumerate() {
        if j == idx {
            continue;
        }
        let other_dir_from_joint = if vec_len(vec_sub(other.start_mm, endpoint)) <= JOINT_TOL_MM {
            vec_norm(vec_sub(other.end_mm, other.start_mm))
        } else if vec_len(vec_sub(other.end_mm, endpoint)) <= JOINT_TOL_MM {
            vec_norm(vec_sub(other.start_mm, other.end_mm))
        } else {
            None
        };
        let Some(d_other) = other_dir_from_joint else {
            continue;
        };
        let cos_ang = vec_dot(dir_into_self, d_other).clamp(-1.0, 1.0);
        let ang_deg = cos_ang.acos().to_degrees();
        // Miter applies cleanly to non-collinear corners between 15 deg and 165 deg
        if (15.0..=165.0).contains(&ang_deg) {
            if let Some(keep_normal) = vec_norm(vec_sub(dir_into_self, d_other)) {
                let cut_deg = (90.0 - 0.5 * ang_deg).abs();
                let cot_half_alpha = 1.0 / (0.5 * ang_deg.to_radians()).tan().max(0.08);
                miters.push((keep_normal, cut_deg, cot_half_alpha));
            }
        }
    }
    miters
}

fn extrude_single_member(
    profile: WeldmentProfileKind,
    frame: PlaneFrame,
    length_mm: f64,
) -> Result<BrepSolid, String> {
    match profile {
        WeldmentProfileKind::Ipe80 => {
            let poly = i_beam_polygon(80.0, 46.0, 3.8, 5.2);
            BrepSolid::extrude_polygon(frame, &poly, length_mm, false)
                .map_err(|e| format!("Weldment IPE 80 extrude failed: {e}"))
        }
        WeldmentProfileKind::Ipe100 => {
            let poly = i_beam_polygon(100.0, 55.0, 4.1, 5.7);
            BrepSolid::extrude_polygon(frame, &poly, length_mm, false)
                .map_err(|e| format!("Weldment IPE 100 extrude failed: {e}"))
        }
        WeldmentProfileKind::Ipe120 => {
            let poly = i_beam_polygon(120.0, 64.0, 4.4, 6.3);
            BrepSolid::extrude_polygon(frame, &poly, length_mm, false)
                .map_err(|e| format!("Weldment IPE 120 extrude failed: {e}"))
        }
        WeldmentProfileKind::Hea100 => {
            let poly = i_beam_polygon(96.0, 100.0, 5.0, 8.0);
            BrepSolid::extrude_polygon(frame, &poly, length_mm, false)
                .map_err(|e| format!("Weldment HEA 100 extrude failed: {e}"))
        }
        WeldmentProfileKind::Shs40x40x3 => {
            extrude_hollow_rect(frame, 40.0, 40.0, 3.0, length_mm, "SHS 40x40x3")
        }
        WeldmentProfileKind::Shs60x60x4 => {
            extrude_hollow_rect(frame, 60.0, 60.0, 4.0, length_mm, "SHS 60x60x4")
        }
        WeldmentProfileKind::Rhs80x40x3 => {
            extrude_hollow_rect(frame, 80.0, 40.0, 3.0, length_mm, "RHS 80x40x3")
        }
        WeldmentProfileKind::LAngle50x50x5 => {
            let poly = l_angle_polygon(50.0, 5.0);
            BrepSolid::extrude_polygon(frame, &poly, length_mm, false)
                .map_err(|e| format!("Weldment L 50x50x5 extrude failed: {e}"))
        }
        WeldmentProfileKind::RoundTube48x3 => {
            let outer = BrepSolid::extrude_circle(frame, [0.0, 0.0], 48.3 * 0.5, length_mm, false)
                .map_err(|e| format!("Weldment RoundTube outer failed: {e}"))?;
            let cut_origin = vec_add(frame.origin, vec_scale(frame.normal, -1.0));
            let cut_frame = PlaneFrame {
                origin: cut_origin,
                ..frame
            };
            let inner = BrepSolid::extrude_circle(
                cut_frame,
                [0.0, 0.0],
                48.3 * 0.5 - 3.2,
                length_mm + 2.0,
                false,
            )
            .map_err(|e| format!("Weldment RoundTube inner failed: {e}"))?;
            outer
                .cut(&inner)
                .map_err(|e| format!("Weldment RoundTube hollow cut failed: {e}"))
        }
    }
}

fn extrude_hollow_rect(
    frame: PlaneFrame,
    w: f64,
    h: f64,
    t: f64,
    length_mm: f64,
    label: &str,
) -> Result<BrepSolid, String> {
    let outer_poly = rect_polygon(w, h);
    let inner_poly = rect_polygon(w - 2.0 * t, h - 2.0 * t);
    let outer = BrepSolid::extrude_polygon(frame, &outer_poly, length_mm, false)
        .map_err(|e| format!("Weldment {label} outer extrude failed: {e}"))?;
    let cut_origin = vec_add(frame.origin, vec_scale(frame.normal, -1.0));
    let cut_frame = PlaneFrame {
        origin: cut_origin,
        ..frame
    };
    let inner = BrepSolid::extrude_polygon(cut_frame, &inner_poly, length_mm + 2.0, false)
        .map_err(|e| format!("Weldment {label} inner cavity failed: {e}"))?;
    outer
        .cut(&inner)
        .map_err(|e| format!("Weldment {label} hollow cut failed: {e}"))
}

fn build_single_trimmed_member(
    spec: &WeldmentFrameSpec,
    idx: usize,
    pad: f64,
    ref_up: [f64; 3],
) -> Result<(BrepSolid, [f64; 3], f64, f64), String> {
    let m = &spec.members[idx];
    if !m.start_mm.iter().all(|v| v.is_finite())
        || !m.end_mm.iter().all(|v| v.is_finite())
        || !m.roll_deg.is_finite()
    {
        return Err(format!(
            "WeldmentFrame Mitglied {} enthaelt nicht-endliche Koordinaten",
            idx + 1
        ));
    }
    let delta = vec_sub(m.end_mm, m.start_mm);
    let len = vec_len(delta);
    if len < 5.0 || len > 50_000.0 {
        return Err(format!(
            "WeldmentFrame Mitglied {} Laenge {:.2} mm muss in [5.0, 50000.0] mm liegen",
            idx + 1,
            len
        ));
    }
    let axis = vec_norm(delta).ok_or_else(|| "Degenerate weldment member axis".to_string())?;
    let start_miters = if spec.miter_corners {
        find_endpoint_miters(&spec.members, idx, m.start_mm, axis)
    } else {
        Vec::new()
    };
    let end_miters = if spec.miter_corners {
        find_endpoint_miters(&spec.members, idx, m.end_mm, vec_scale(axis, -1.0))
    } else {
        Vec::new()
    };

    let mut c1 = start_miters
        .iter()
        .map(|(_, deg, _)| *deg)
        .fold(0.0_f64, f64::max);
    let mut c2 = end_miters
        .iter()
        .map(|(_, deg, _)| *deg)
        .fold(0.0_f64, f64::max);

    // Extend past joint by R * cot(alpha / 2) so acute corners (< 90 deg) reach the miter bisector plane
    let ext_start = if start_miters.is_empty() {
        0.0
    } else {
        start_miters
            .iter()
            .map(|(_, _, cot)| pad * (*cot))
            .fold(pad, f64::max)
    };
    let ext_end = if end_miters.is_empty() {
        0.0
    } else {
        end_miters
            .iter()
            .map(|(_, _, cot)| pad * (*cot))
            .fold(pad, f64::max)
    };
    let origin = vec_add(m.start_mm, vec_scale(axis, -ext_start));
    let total_len = len + ext_start + ext_end;
    let frame = member_local_frame_with_up(origin, axis, ref_up, m.roll_deg);

    let mut solid = extrude_single_member(spec.profile, frame, total_len)?;
    let mut trim_failed = false;
    for (keep_n, _, _) in &start_miters {
        match solid.trim_by_plane(m.start_mm, *keep_n) {
            Ok(trimmed) => solid = trimmed,
            Err(_) => {
                trim_failed = true;
                break;
            }
        }
    }
    if !trim_failed {
        for (keep_n, _, _) in &end_miters {
            match solid.trim_by_plane(m.end_mm, *keep_n) {
                Ok(trimmed) => solid = trimmed,
                Err(_) => {
                    trim_failed = true;
                    break;
                }
            }
        }
    }
    if trim_failed {
        // Fall back to exact unpadded centerline segment rather than leaving untrimmed +pad overhang
        let unpadded_frame = member_local_frame_with_up(m.start_mm, axis, ref_up, m.roll_deg);
        solid = extrude_single_member(spec.profile, unpadded_frame, len)?;
        c1 = 0.0;
        c2 = 0.0;
    }
    Ok((solid, axis, c1, c2))
}

fn trimmed_member_axial_span_mm(solid: &BrepSolid, axis: [f64; 3], fallback_len_mm: f64) -> f64 {
    let mesh = solid.tessellate(0.05, 0.05);
    if mesh.positions.is_empty() {
        return fallback_len_mm;
    }
    let mut min_t = f64::INFINITY;
    let mut max_t = f64::NEG_INFINITY;
    for p in &mesh.positions {
        let t = (p[0] as f64) * axis[0] + (p[1] as f64) * axis[1] + (p[2] as f64) * axis[2];
        if t.is_finite() {
            min_t = min_t.min(t);
            max_t = max_t.max(t);
        }
    }
    let span = max_t - min_t;
    if span.is_finite() && span > 0.0 {
        span
    } else {
        fallback_len_mm
    }
}

/// Validates and builds the complete 3D B-Rep solid of a structural steel weldment frame,
/// automatically applying exact corner miters where members meet.
pub fn build_weldment_frame_solid(spec: &WeldmentFrameSpec) -> Result<BrepSolid, String> {
    if spec.members.is_empty() {
        return Err("WeldmentFrame erfordert mindestens ein Profil-Mitglied".into());
    }
    if spec.members.len() > 256 {
        return Err("WeldmentFrame ueberschreitet das Limit von 256 Profil-Mitgliedern".into());
    }

    let pad = spec.profile.bounding_radius_mm();
    let ref_ups = compute_consistent_member_ups(spec);
    let mut built_members: Vec<BrepSolid> = Vec::with_capacity(spec.members.len());
    for (idx, &ref_up) in ref_ups.iter().enumerate().take(spec.members.len()) {
        let (solid, _, _, _) = build_single_trimmed_member(spec, idx, pad, ref_up)?;
        built_members.push(solid);
    }

    let mut acc = built_members.remove(0);
    for m_solid in built_members {
        acc = acc
            .fuse(&m_solid)
            .map_err(|e| format!("WeldmentFrame Boolean-Fuse fehlgeschlagen: {e}"))?;
    }
    Ok(acc)
}

/// Computes an accurate, grouped shop-floor Saw Cut List (item numbers, true miter-trimmed
/// outer blank lengths, miter angles, quantities, and exact B-Rep unit & total steel mass) for `spec`.
pub fn compute_weldment_cut_list(
    spec: &WeldmentFrameSpec,
    density_kg_m3: f64,
) -> WeldmentCutListReport {
    let area_m2 = spec.profile.cross_section_area_mm2() * 1e-6;
    let density = if density_kg_m3.is_finite() && density_kg_m3 > 0.0 {
        density_kg_m3
    } else {
        7850.0
    };
    let pad = spec.profile.bounding_radius_mm();
    let ref_ups = compute_consistent_member_ups(spec);

    // Key: (length_tenths_mm, min_cut_tenths_deg, max_cut_tenths_deg)
    // Entry: (sum_len_mm, a_min_deg, a_max_deg, sum_mass_kg, qty)
    type CutListKey = (i64, i64, i64);
    type CutListEntry = (f64, f64, f64, f64, usize);
    let mut grouped: BTreeMap<CutListKey, CutListEntry> = BTreeMap::new();
    let mut total_length_mm = 0.0_f64;
    let mut total_mass_kg = 0.0_f64;

    for (idx, m) in spec.members.iter().enumerate() {
        let delta = vec_sub(m.end_mm, m.start_mm);
        let centerline_len = vec_len(delta);
        if !centerline_len.is_finite() || centerline_len < 1e-6 {
            continue;
        }
        let Some(axis) = vec_norm(delta) else {
            continue;
        };

        let (trimmed_len_mm, c1, c2, member_mass_kg) =
            if let Ok((trimmed_solid, m_axis, c1_deg, c2_deg)) =
                build_single_trimmed_member(spec, idx, pad, ref_ups[idx])
            {
                let mp = trimmed_solid.mass_properties();
                let exact_mass_kg = if mp.volume_mm3.is_finite() && mp.volume_mm3 > 0.0 {
                    (mp.volume_mm3 * 1e-9) * density
                } else {
                    area_m2 * (centerline_len * 1e-3) * density
                };
                let span_mm = trimmed_member_axial_span_mm(&trimmed_solid, m_axis, centerline_len);
                (span_mm, c1_deg, c2_deg, exact_mass_kg)
            } else {
                let c1_deg = if spec.miter_corners {
                    find_endpoint_miters(&spec.members, idx, m.start_mm, axis)
                        .into_iter()
                        .map(|(_, deg, _)| deg)
                        .fold(0.0_f64, f64::max)
                } else {
                    0.0
                };
                let c2_deg = if spec.miter_corners {
                    find_endpoint_miters(&spec.members, idx, m.end_mm, vec_scale(axis, -1.0))
                        .into_iter()
                        .map(|(_, deg, _)| deg)
                        .fold(0.0_f64, f64::max)
                } else {
                    0.0
                };
                (
                    centerline_len,
                    c1_deg,
                    c2_deg,
                    area_m2 * (centerline_len * 1e-3) * density,
                )
            };

        let (a_min, a_max) = if c1 <= c2 { (c1, c2) } else { (c2, c1) };
        let key = (
            (trimmed_len_mm * 10.0).round() as i64,
            (a_min * 10.0).round() as i64,
            (a_max * 10.0).round() as i64,
        );
        let entry = grouped.entry(key).or_insert((0.0, a_min, a_max, 0.0, 0));
        entry.0 += trimmed_len_mm;
        entry.3 += member_mass_kg;
        entry.4 += 1;
        total_length_mm += trimmed_len_mm;
        total_mass_kg += member_mass_kg;
    }

    let mut items = Vec::with_capacity(grouped.len());
    let mut total_member_count = 0usize;
    for (i, (_, (sum_len_mm, c1, c2, group_mass_kg, qty))) in grouped.into_iter().enumerate() {
        let mean_len_mm = sum_len_mm / (qty as f64);
        let unit_mass = group_mass_kg / (qty as f64);
        total_member_count += qty;
        items.push(WeldmentCutListItem {
            item_no: i + 1,
            profile_label: spec.profile.label().to_string(),
            length_mm: (mean_len_mm * 10.0).round() / 10.0,
            start_cut_deg: (c1 * 10.0).round() / 10.0,
            end_cut_deg: (c2 * 10.0).round() / 10.0,
            quantity: qty,
            unit_mass_kg: unit_mass,
            total_mass_kg: group_mass_kg,
        });
    }

    WeldmentCutListReport {
        profile_label: spec.profile.label().to_string(),
        items,
        total_member_count,
        total_length_mm,
        total_mass_kg,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn acute_miter_extension_and_horizontal_xz_corner_preserve_profile_orientation() {
        // 1. Horizontal XZ corner with rectangular RHS 80x40x3 must NOT twist 90° between X and Z
        let xz_spec = WeldmentFrameSpec {
            profile: WeldmentProfileKind::Rhs80x40x3,
            members: vec![
                WeldmentMember {
                    start_mm: [0.0, 0.0, 0.0],
                    end_mm: [300.0, 0.0, 0.0],
                    roll_deg: 0.0,
                },
                WeldmentMember {
                    start_mm: [300.0, 0.0, 0.0],
                    end_mm: [300.0, 0.0, 300.0],
                    roll_deg: 0.0,
                },
            ],
            miter_corners: true,
        };
        let xz_solid = build_weldment_frame_solid(&xz_spec).expect("XZ RHS 80x40 frame");
        assert!(xz_solid.validate_geometry_report().is_valid);
        let xz_mp = xz_solid.mass_properties();
        let y_height = xz_mp.bbox_max[1] - xz_mp.bbox_min[1];
        assert!(
            (y_height - 40.0).abs() < 1.0,
            "RHS 80x40 across horizontal X->Z corner must keep consistent 40 mm vertical height (no 90° twist to 80 mm), got {y_height:.2} mm"
        );

        // 2. Acute 35° corner requires R * cot(17.5°) ~ 3.17 * R extension to reach miter bisector cleanly
        let ang = 35.0_f64.to_radians();
        let acute_spec = WeldmentFrameSpec {
            profile: WeldmentProfileKind::Shs40x40x3,
            members: vec![
                WeldmentMember {
                    start_mm: [0.0, 0.0, 0.0],
                    end_mm: [300.0, 0.0, 0.0],
                    roll_deg: 0.0,
                },
                WeldmentMember {
                    start_mm: [0.0, 0.0, 0.0],
                    end_mm: [300.0 * ang.cos(), 300.0 * ang.sin(), 0.0],
                    roll_deg: 0.0,
                },
            ],
            miter_corners: true,
        };
        let acute_solid = build_weldment_frame_solid(&acute_spec).expect("acute 35° miter");
        assert!(acute_solid.validate_geometry_report().is_valid);
        let acute_mp = acute_solid.mass_properties();
        // Outer apex of 40 mm wide member at 35° extends by 20 * cot(17.5°) = 63.43 mm behind x = 0!
        assert!(
            acute_mp.bbox_min[0] < -55.0,
            "Acute 35° miter apex must extend to ~ -63.4 mm via R*cot(alpha/2), got bbox_min.x = {:.2}",
            acute_mp.bbox_min[0]
        );
    }
}
