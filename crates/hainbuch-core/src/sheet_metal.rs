//! Parametric Sheet Metal (Blechkonstruktion) engine, DIN 6935 bend calculations,
//! true 3D bent B-Rep solid generation, 2D flat-pattern unfolding, and Laser-DXF / SVG export.

use hainbuch_kernel::{BrepSolid, PlaneFrame};
use serde::{Deserialize, Serialize};
use std::collections::HashSet;
use std::f64::consts::PI;
use std::fmt::Write as _;

/// Minimum permitted K-factor for DIN 6935 neutral-axis calculations.
pub const MIN_K_FACTOR: f64 = 0.05;
/// Maximum permitted K-factor for DIN 6935 neutral-axis calculations.
pub const MAX_K_FACTOR: f64 = 0.95;
/// Minimum permitted flange bend angle in degrees.
pub const MIN_BEND_ANGLE_DEG: f64 = 10.0;
/// Maximum permitted bend angle in degrees.
pub const MAX_BEND_ANGLE_DEG: f64 = 170.0;
/// Safety upper bound on laser-cut holes per sheet-metal part (DoS protection).
pub const MAX_SHEET_HOLES: usize = 512;

fn default_thickness_mm() -> f64 {
    2.0
}

fn default_bend_radius_mm() -> f64 {
    2.0
}

fn default_k_factor() -> f64 {
    0.44
}

fn default_relief_mm() -> f64 {
    2.0
}

fn default_angle_deg() -> f64 {
    90.0
}

fn default_bend_direction() -> BendDirection {
    BendDirection::Up
}

/// Global sheet-metal manufacturing parameters (Blechparameter nach DIN 6935).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct SheetMetalParams {
    /// Sheet thickness `t` in mm (default `2.0`).
    #[serde(default = "default_thickness_mm")]
    pub thickness_mm: f64,
    /// Default inner bend radius `R` in mm (default `2.0`).
    #[serde(default = "default_bend_radius_mm")]
    pub bend_radius_mm: f64,
    /// Neutral-axis K-factor in `[0.05, 0.95]` (default `0.44` for structural steel).
    #[serde(default = "default_k_factor")]
    pub k_factor: f64,
    /// Default bend/corner relief width in mm (default `2.0`).
    #[serde(default = "default_relief_mm")]
    pub relief_width_mm: f64,
    /// Default bend/corner relief depth in mm (default `2.0`).
    #[serde(default = "default_relief_mm")]
    pub relief_depth_mm: f64,
}

impl Default for SheetMetalParams {
    fn default() -> Self {
        Self {
            thickness_mm: default_thickness_mm(),
            bend_radius_mm: default_bend_radius_mm(),
            k_factor: default_k_factor(),
            relief_width_mm: default_relief_mm(),
            relief_depth_mm: default_relief_mm(),
        }
    }
}

/// Base plate edge onto which an edge flange (Kantenlasche) is attached.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum FlangeEdge {
    PosX,
    NegX,
    PosZ,
    NegZ,
}

impl FlangeEdge {
    /// All four base plate edges in canonical order.
    pub const ALL: [FlangeEdge; 4] = [
        FlangeEdge::PosX,
        FlangeEdge::NegX,
        FlangeEdge::PosZ,
        FlangeEdge::NegZ,
    ];

    /// German engineering label for UI and manufacturing reports.
    pub fn label_de(self) -> &'static str {
        match self {
            FlangeEdge::PosX => "Kante +X (Rechts)",
            FlangeEdge::NegX => "Kante -X (Links)",
            FlangeEdge::PosZ => "Kante +Z (Vorne)",
            FlangeEdge::NegZ => "Kante -Z (Hinten)",
        }
    }
}

/// Bend direction relative to the base plate normal (`+Y` = `Up`, `-Y` = `Down`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum BendDirection {
    Up,
    Down,
}

impl BendDirection {
    /// German engineering label for bend direction.
    pub fn label_de(self) -> &'static str {
        match self {
            BendDirection::Up => "Hoch (+Y)",
            BendDirection::Down => "Runter (-Y)",
        }
    }

    /// Clean ASCII keyword for DXF bend annotations.
    fn dxf_keyword(self) -> &'static str {
        match self {
            BendDirection::Up => "HOCH",
            BendDirection::Down => "RUNTER",
        }
    }
}

/// Specification of a single parametric edge flange (Kantenlasche).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct EdgeFlangeSpec {
    /// Target base plate edge.
    pub edge: FlangeEdge,
    /// Outside flange length `L` in mm measured from the outside mold line (Außenkante).
    pub length_mm: f64,
    /// Bend deflection angle in degrees within `[10.0, 170.0]` (default `90.0`).
    #[serde(default = "default_angle_deg")]
    pub angle_deg: f64,
    /// Bend direction (`Up` or `Down`, default `Up`).
    #[serde(default = "default_bend_direction")]
    pub direction: BendDirection,
    /// Optional per-flange inner bend radius override in mm.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bend_radius_mm: Option<f64>,
    /// Optional per-flange relief width override in mm.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub relief_width_mm: Option<f64>,
    /// Optional per-flange relief depth override in mm.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub relief_depth_mm: Option<f64>,
}

impl EdgeFlangeSpec {
    /// Resolves effective inner bend radius in mm.
    pub fn effective_bend_radius(&self, params: &SheetMetalParams) -> f64 {
        self.bend_radius_mm.unwrap_or(params.bend_radius_mm)
    }

    /// Resolves effective relief width in mm.
    pub fn effective_relief_width(&self, params: &SheetMetalParams) -> f64 {
        self.relief_width_mm.unwrap_or(params.relief_width_mm)
    }

    /// Resolves effective relief depth in mm.
    pub fn effective_relief_depth(&self, params: &SheetMetalParams) -> f64 {
        self.relief_depth_mm.unwrap_or(params.relief_depth_mm)
    }
}

/// Specification of a circular laser-cut through-hole on the base plate.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct SheetHoleSpec {
    /// Hole center X coordinate on the base plate in mm.
    pub x_mm: f64,
    /// Hole center Z coordinate on the base plate in mm.
    pub z_mm: f64,
    /// Hole diameter in mm.
    pub diameter_mm: f64,
}

/// Specification of a 180-degree folded sheet-metal safety Hem (Umschlag) along a base plate edge.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct SheetHemSpec {
    /// Target base plate edge (must not conflict with an edge flange or jog on the same edge).
    pub edge: FlangeEdge,
    /// Folded return leg length in mm (typically 4*t .. 25 mm).
    pub leg_length_mm: f64,
    /// Clear gap between the folded return leg and base plate in mm (`0.0` = closed flat hem).
    #[serde(default)]
    pub gap_mm: f64,
    /// Fold direction (`Up` or `Down`, default `Up`).
    #[serde(default = "default_bend_direction")]
    pub direction: BendDirection,
}

fn default_jog_angle_deg() -> f64 {
    45.0
}

/// Specification of a Z-step sheet-metal Jog (Abkröpfung) along a base plate edge.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct SheetJogSpec {
    /// Target base plate edge (must not conflict with an edge flange or hem on the same edge).
    pub edge: FlangeEdge,
    /// Vertical step offset height in mm.
    pub offset_mm: f64,
    /// Horizontal stepped flange run length after the angled riser in mm.
    pub run_mm: f64,
    /// Riser bend angle in degrees within `[20.0, 89.0]` (default `45.0`).
    #[serde(default = "default_jog_angle_deg")]
    pub angle_deg: f64,
    /// Step direction (`Up` or `Down`, default `Up`).
    #[serde(default = "default_bend_direction")]
    pub direction: BendDirection,
}

/// Standard sheet-metal alloys for DIN 6935 shop-floor air-bending tables.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum SheetMetalMaterial {
    SteelS235,
    Stainless14301,
    AluminumAlMg3,
    BrassCuZn37,
}

/// DIN 6935 press-brake tooling & neutral-axis bend table entry.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Din6935BendEntry {
    pub material: SheetMetalMaterial,
    pub thickness_mm: f64,
    /// Recommended V-die opening `V` in mm (`6t..10t`).
    pub v_die_mm: f64,
    /// Natural air-bend inner radius `Ri ≈ 0.16 * V` in mm.
    pub inner_radius_mm: f64,
    /// Neutral-axis K-factor calibrated for this alloy & `Ri / t` ratio.
    pub k_factor: f64,
}

/// Looks up recommended DIN 6935 press-brake V-die, natural inner bend radius, and K-factor
/// for a given alloy and sheet thickness `t`.
pub fn lookup_din6935_bend_table(
    material: SheetMetalMaterial,
    thickness_mm: f64,
) -> Din6935BendEntry {
    let t = if thickness_mm.is_finite() {
        thickness_mm.clamp(0.5, 20.0)
    } else {
        2.0
    };
    let (v_mult, k_base) = match material {
        SheetMetalMaterial::SteelS235 => (8.0, 0.44),
        SheetMetalMaterial::Stainless14301 => (10.0, 0.46),
        SheetMetalMaterial::AluminumAlMg3 => (8.0, 0.41),
        SheetMetalMaterial::BrassCuZn37 => (8.0, 0.43),
    };
    let v_die = (v_mult * t).max(6.0);
    let ri = (0.16 * v_die).max(t);
    let ratio = ri / t;
    // DIN 6935 neutral-axis shift: k increases smoothly with R/t
    let k_factor =
        (k_base + 0.04 * (ratio - 1.0).clamp(0.0, 3.0)).clamp(MIN_K_FACTOR, MAX_K_FACTOR);
    Din6935BendEntry {
        material,
        thickness_mm: t,
        v_die_mm: v_die,
        inner_radius_mm: ri,
        k_factor,
    }
}

/// Computes exact DIN 6935 flat-pattern length addition for a 180-degree closed Hem (Umschlag).
pub fn hem_flat_addition_mm(thickness_mm: f64, hem_leg_mm: f64, k_factor: f64) -> f64 {
    hem_flat_addition_with_gap_mm(thickness_mm, hem_leg_mm, 0.0, k_factor)
}

/// Shared effective inner bend radius for a 180-degree Hem (Umschlag), kept identical across
/// DIN 6935 flat-pattern allowance, 3D B-Rep extrusion, validation, and DXF bend-line emission.
#[inline]
fn effective_hem_gap_mm(gap_mm: f64, thickness_mm: f64) -> f64 {
    let g = if gap_mm.is_finite() {
        gap_mm.max(0.0)
    } else {
        0.0
    };
    g.max(0.15 * thickness_mm.max(0.0))
}

/// Computes exact DIN 6935 flat-pattern length addition for a 180-degree Hem (Umschlag) with clear `gap_mm`.
pub fn hem_flat_addition_with_gap_mm(
    thickness_mm: f64,
    hem_leg_mm: f64,
    gap_mm: f64,
    k_factor: f64,
) -> f64 {
    let t = if thickness_mm.is_finite() {
        thickness_mm.max(0.0)
    } else {
        0.0
    };
    let g = effective_hem_gap_mm(gap_mm, t);
    let k = if k_factor.is_finite() {
        k_factor.clamp(MIN_K_FACTOR, MAX_K_FACTOR)
    } else {
        default_k_factor()
    };
    let r_in = 0.5 * g;
    let r_out = r_in + t;
    let ba_180 = PI * (r_in + k * t);
    let leg = if hem_leg_mm.is_finite() {
        hem_leg_mm.max(r_out)
    } else {
        r_out
    };
    (leg - r_out + ba_180).max(0.0)
}

/// Computes exact DIN 6935 flat-pattern length addition for a Z-step Jog (Abkröpfung) of height `offset_mm`
/// relative to its horizontal step run `offset_mm / tan(theta)`, accounting for the sheet-thickness OML shift
/// `2 * t * tan(theta / 2)` between opposite top/bottom bend apices and two full bend deductions `2 * BD`.
pub fn jog_flat_addition_mm(
    thickness_mm: f64,
    offset_mm: f64,
    angle_deg: f64,
    inner_radius_mm: f64,
    k_factor: f64,
) -> f64 {
    if !thickness_mm.is_finite()
        || !offset_mm.is_finite()
        || !angle_deg.is_finite()
        || !inner_radius_mm.is_finite()
        || !k_factor.is_finite()
    {
        return 0.0;
    }
    let t = thickness_mm.max(0.0);
    let h = offset_mm.abs();
    if h <= 1e-9 {
        return 0.0;
    }
    let clamped_deg = angle_deg.clamp(15.0, 89.0);
    let th = clamped_deg.to_radians();
    let r_in = inner_radius_mm.max(0.0);
    let k = k_factor.clamp(MIN_K_FACTOR, MAX_K_FACTOR);
    let bd = bend_deduction_mm(clamped_deg, r_in, t, k);
    let slant_oml = h / th.sin() + 2.0 * t * (0.5 * th).tan();
    let horiz = h / th.tan();
    (slant_oml - 2.0 * bd - horiz).max(0.0)
}

/// Converts an imported or native 3D B-Rep solid (e.g. from STEP/IGES) into a parametric
/// [`SheetMetalPart`] by auto-detecting uniform sheet thickness from opposing parallel planar faces,
/// base plate footprint, and through-holes (enabling immediate 2D Laser-DXF unfolding!).
pub fn convert_solid_to_sheet_metal(
    solid: &BrepSolid,
    name: &str,
) -> Result<SheetMetalPart, String> {
    let mesh = solid.tessellate(0.25, 0.2);
    let mp = solid.mass_properties();
    if mesh.faces.is_empty() || !mp.volume_mm3.is_finite() || mp.volume_mm3 <= 0.0 {
        return Err("Solid enthält keine gültigen Flächen für Blech-Konvertierung".into());
    }

    // Helper: pick a guaranteed on-material origin on `face_id` (centroid of its largest mesh triangle,
    // avoiding holes where `fa.centroid` might sit in open air) and verify continuous interior solid
    // along `-n_a` over `(0, dist)` (no intermediate exit face across a U-channel air cavity!).
    let sample_point_on_face = |face_id: u32, fallback: [f32; 3]| -> [f64; 3] {
        if mesh.positions.len() == mesh.vert_face_ids.len() {
            let mut best_area2 = 0.0_f64;
            let mut best_pt = None;
            for tri in mesh.indices.as_chunks::<3>().0 {
                let (ia, ib, ic) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
                if ia >= mesh.positions.len()
                    || ib >= mesh.positions.len()
                    || ic >= mesh.positions.len()
                {
                    continue;
                }
                if mesh.vert_face_ids[ia] == face_id
                    && mesh.vert_face_ids[ib] == face_id
                    && mesh.vert_face_ids[ic] == face_id
                {
                    let a = mesh.positions[ia];
                    let b = mesh.positions[ib];
                    let c = mesh.positions[ic];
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
                    let cx = e1[1] * e2[2] - e1[2] * e2[1];
                    let cy = e1[2] * e2[0] - e1[0] * e2[2];
                    let cz = e1[0] * e2[1] - e1[1] * e2[0];
                    let area2 = cx * cx + cy * cy + cz * cz;
                    if area2 > best_area2 {
                        best_area2 = area2;
                        best_pt = Some([
                            (a[0] as f64 + b[0] as f64 + c[0] as f64) / 3.0,
                            (a[1] as f64 + b[1] as f64 + c[1] as f64) / 3.0,
                            (a[2] as f64 + b[2] as f64 + c[2] as f64) / 3.0,
                        ]);
                    }
                }
            }
            if let Some(pt) = best_pt {
                return pt;
            }
        }
        [fallback[0] as f64, fallback[1] as f64, fallback[2] as f64]
    };

    let has_continuous_solid_wall = |origin: [f64; 3], inward_dir: [f64; 3], dist: f64| -> bool {
        let eps_t = (0.08 * dist).clamp(0.02, 0.2);
        let mut hit_opposite = false;
        for tri in mesh.indices.as_chunks::<3>().0 {
            let (ia, ib, ic) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
            if ia >= mesh.positions.len()
                || ib >= mesh.positions.len()
                || ic >= mesh.positions.len()
            {
                continue;
            }
            let a = [
                mesh.positions[ia][0] as f64,
                mesh.positions[ia][1] as f64,
                mesh.positions[ia][2] as f64,
            ];
            let b = [
                mesh.positions[ib][0] as f64,
                mesh.positions[ib][1] as f64,
                mesh.positions[ib][2] as f64,
            ];
            let c = [
                mesh.positions[ic][0] as f64,
                mesh.positions[ic][1] as f64,
                mesh.positions[ic][2] as f64,
            ];
            let e1 = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
            let e2 = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
            let h = [
                inward_dir[1] * e2[2] - inward_dir[2] * e2[1],
                inward_dir[2] * e2[0] - inward_dir[0] * e2[2],
                inward_dir[0] * e2[1] - inward_dir[1] * e2[0],
            ];
            let det = e1[0] * h[0] + e1[1] * h[1] + e1[2] * h[2];
            if det.abs() < 1e-10 {
                continue;
            }
            let inv_det = 1.0 / det;
            let s = [origin[0] - a[0], origin[1] - a[1], origin[2] - a[2]];
            let u = inv_det * (s[0] * h[0] + s[1] * h[1] + s[2] * h[2]);
            if !(-1e-6..=1.0 + 1e-6).contains(&u) {
                continue;
            }
            let q = [
                s[1] * e1[2] - s[2] * e1[1],
                s[2] * e1[0] - s[0] * e1[2],
                s[0] * e1[1] - s[1] * e1[0],
            ];
            let v = inv_det * (inward_dir[0] * q[0] + inward_dir[1] * q[1] + inward_dir[2] * q[2]);
            if v < -1e-6 || u + v > 1.0 + 1e-6 {
                continue;
            }
            let t = inv_det * (e2[0] * q[0] + e2[1] * q[1] + e2[2] * q[2]);
            if t > eps_t && t < dist - eps_t {
                // Intermediate boundary exit/re-entry -> hollow air gap (e.g. U-channel interior)!
                return false;
            }
            if (t - dist).abs() <= eps_t * 1.5 {
                hit_opposite = true;
            }
        }
        hit_opposite
    };

    // 1. Find the largest pair of parallel opposing planar faces bounding continuous solid material
    let mut best_pair: Option<(f64, f64, [f64; 3])> = None; // (min_area, thickness, normal)
    for (i, fa) in mesh.faces.iter().enumerate() {
        if !fa.is_planar {
            continue;
        }
        let na_raw = [
            fa.normal[0] as f64,
            fa.normal[1] as f64,
            fa.normal[2] as f64,
        ];
        let na_len = (na_raw[0] * na_raw[0] + na_raw[1] * na_raw[1] + na_raw[2] * na_raw[2]).sqrt();
        if na_len < 1e-9 {
            continue;
        }
        let na = [na_raw[0] / na_len, na_raw[1] / na_len, na_raw[2] / na_len];
        for fb in mesh.faces.iter().skip(i + 1) {
            if !fb.is_planar {
                continue;
            }
            let dot = fa.normal[0] * fb.normal[0]
                + fa.normal[1] * fb.normal[1]
                + fa.normal[2] * fb.normal[2];
            if dot < -0.995 {
                let dv = [
                    (fb.centroid[0] - fa.centroid[0]) as f64,
                    (fb.centroid[1] - fa.centroid[1]) as f64,
                    (fb.centroid[2] - fa.centroid[2]) as f64,
                ];
                // Outward normal `na` points AWAY from the interior wall; therefore `fb` must lie
                // along `-na` (`signed_proj < 0`), rejecting inner U-channel walls facing across air!
                let signed_proj = dv[0] * na[0] + dv[1] * na[1] + dv[2] * na[2];
                if signed_proj >= -1e-4 {
                    continue;
                }
                let dist = -signed_proj;
                if (0.3..=25.0).contains(&dist) {
                    let inward = [-na[0], -na[1], -na[2]];
                    let p_a = sample_point_on_face(fa.id, fa.centroid);
                    let p_b = sample_point_on_face(fb.id, fb.centroid);
                    let wall_ok = has_continuous_solid_wall(p_a, inward, dist)
                        || has_continuous_solid_wall(p_b, na, dist);
                    if !wall_ok {
                        continue;
                    }
                    let area_score = fa.area_mm2.min(fb.area_mm2);
                    if best_pair.is_none_or(|(best_a, best_t, _)| {
                        area_score > best_a + 1e-3
                            || ((area_score - best_a).abs() <= 1e-3 && dist < best_t)
                    }) {
                        best_pair = Some((area_score, dist, na));
                    }
                }
            }
        }
    }
    let (_, thickness_mm, raw_normal) = best_pair.ok_or_else(|| {
        "Konnte keine gleichmäßige Blech-Wandstärke (0,3..25 mm) zwischen parallelen Planflächen erkennen"
            .to_string()
    })?;
    let n_len = (raw_normal[0] * raw_normal[0]
        + raw_normal[1] * raw_normal[1]
        + raw_normal[2] * raw_normal[2])
        .sqrt()
        .max(1e-12);
    let n_sheet = [
        raw_normal[0] / n_len,
        raw_normal[1] / n_len,
        raw_normal[2] / n_len,
    ];
    // Orthonormal tangent frame (u_ax, v_ax) on the detected sheet plane (reduces to +X, +Z when Y-normal)
    let (u_ax, v_ax) = if n_sheet[1].abs() > 0.99 {
        ([1.0, 0.0, 0.0], [0.0, 0.0, 1.0])
    } else {
        let ref_up = if n_sheet[1].abs() < 0.9 {
            [0.0, 1.0, 0.0]
        } else {
            [1.0, 0.0, 0.0]
        };
        let ux = ref_up[1] * n_sheet[2] - ref_up[2] * n_sheet[1];
        let uy = ref_up[2] * n_sheet[0] - ref_up[0] * n_sheet[2];
        let uz = ref_up[0] * n_sheet[1] - ref_up[1] * n_sheet[0];
        let ul = (ux * ux + uy * uy + uz * uz).sqrt().max(1e-12);
        let u = [ux / ul, uy / ul, uz / ul];
        let v = [
            n_sheet[1] * u[2] - n_sheet[2] * u[1],
            n_sheet[2] * u[0] - n_sheet[0] * u[2],
            n_sheet[0] * u[1] - n_sheet[1] * u[0],
        ];
        (u, v)
    };

    let mut u_min = f64::INFINITY;
    let mut u_max = f64::NEG_INFINITY;
    let mut v_min = f64::INFINITY;
    let mut v_max = f64::NEG_INFINITY;
    for p in &mesh.positions {
        let px = p[0] as f64;
        let py = p[1] as f64;
        let pz = p[2] as f64;
        let u = px * u_ax[0] + py * u_ax[1] + pz * u_ax[2];
        let v = px * v_ax[0] + py * v_ax[1] + pz * v_ax[2];
        u_min = u_min.min(u);
        u_max = u_max.max(u);
        v_min = v_min.min(v);
        v_max = v_max.max(v);
    }
    if !u_min.is_finite() || !v_min.is_finite() {
        u_min = mp.bbox_min[0];
        u_max = mp.bbox_max[0];
        v_min = mp.bbox_min[2];
        v_max = mp.bbox_max[2];
    }
    let base_width_mm = (u_max - u_min).max(1.0);
    let base_depth_mm = (v_max - v_min).max(1.0);
    let cu = 0.5 * (u_min + u_max);
    let cv = 0.5 * (v_min + v_max);

    // 2. Detect INTERNAL cylindrical through-holes oriented strictly perpendicular to the sheet plane,
    //    grouping coaxial OCCT seam-halves (180-degree split cylinders) by `(hx, hz, radius)` before
    //    comparing total cylindrical wall area against `2*pi*R*t`.
    let n_sheet = [
        u_ax[1] * v_ax[2] - u_ax[2] * v_ax[1],
        u_ax[2] * v_ax[0] - u_ax[0] * v_ax[2],
        u_ax[0] * v_ax[1] - u_ax[1] * v_ax[0],
    ];
    let mut hole_clusters: Vec<(f64, f64, f64, f64)> = Vec::new(); // (hx, hz, radius, area_sum)
    for f in &mesh.faces {
        if f.surface_type == hainbuch_kernel::SurfaceKind::Cylinder
            && f.is_internal
            && f.radius_mm > 0.2
            && f.radius_mm < 0.45 * base_width_mm.min(base_depth_mm)
        {
            let fnx = f.normal[0] as f64;
            let fny = f.normal[1] as f64;
            let fnz = f.normal[2] as f64;
            let fn_len = (fnx * fnx + fny * fny + fnz * fnz).sqrt();
            if fn_len <= 1e-9 {
                continue;
            }
            let align = ((fnx * n_sheet[0] + fny * n_sheet[1] + fnz * n_sheet[2]) / fn_len).abs();
            if align < 0.95 {
                continue;
            }
            let orig_x = f.axis_origin[0] as f64;
            let orig_y = f.axis_origin[1] as f64;
            let orig_z = f.axis_origin[2] as f64;
            let hx = (orig_x * u_ax[0] + orig_y * u_ax[1] + orig_z * u_ax[2]) - cu;
            let hz = (orig_x * v_ax[0] + orig_y * v_ax[1] + orig_z * v_ax[2]) - cv;
            if let Some(ex) = hole_clusters
                .iter_mut()
                .find(|c| (c.0 - hx).hypot(c.1 - hz) < 0.5 && (c.2 - f.radius_mm).abs() < 0.1)
            {
                ex.3 += f.area_mm2;
            } else {
                hole_clusters.push((hx, hz, f.radius_mm, f.area_mm2));
            }
        }
    }
    let mut holes = Vec::new();
    for (hx, hz, r, total_area) in hole_clusters {
        let expected_area = 2.0 * PI * r * thickness_mm;
        if (total_area - expected_area).abs() / expected_area.max(1e-6) < 0.35
            && holes.len() < MAX_SHEET_HOLES
        {
            holes.push(SheetHoleSpec {
                x_mm: hx,
                z_mm: hz,
                diameter_mm: 2.0 * r,
            });
        }
    }

    let bend_entry = lookup_din6935_bend_table(SheetMetalMaterial::SteelS235, thickness_mm);
    Ok(SheetMetalPart {
        name: name.to_string(),
        params: SheetMetalParams {
            thickness_mm,
            bend_radius_mm: bend_entry.inner_radius_mm,
            k_factor: bend_entry.k_factor,
            relief_width_mm: thickness_mm,
            relief_depth_mm: thickness_mm,
        },
        base_width_mm,
        base_depth_mm,
        flanges: Vec::new(),
        hems: Vec::new(),
        jogs: Vec::new(),
        holes,
    })
}

/// Complete parametric sheet-metal part definition (Blechbauteil).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SheetMetalPart {
    /// Part name / designation.
    pub name: String,
    /// Sheet thickness, default bend radius, K-factor, and relief dimensions.
    #[serde(default)]
    pub params: SheetMetalParams,
    /// Base plate outside width along X in mm.
    pub base_width_mm: f64,
    /// Base plate outside depth along Z in mm.
    pub base_depth_mm: f64,
    /// Edge flanges attached to base plate edges (at most one per `FlangeEdge`).
    #[serde(default)]
    pub flanges: Vec<EdgeFlangeSpec>,
    /// 180-degree folded safety Hems (Umschläge) attached to base plate edges.
    #[serde(default)]
    pub hems: Vec<SheetHemSpec>,
    /// Z-step offset Jogs (Abkröpfungen) attached to base plate edges.
    #[serde(default)]
    pub jogs: Vec<SheetJogSpec>,
    /// Laser-cut through-holes on the base plate.
    #[serde(default)]
    pub holes: Vec<SheetHoleSpec>,
}

impl SheetMetalPart {
    /// Creates an industrial sample U-bracket: 100×60×2 mm steel base with two 90° upward
    /// flanges (30 mm height) on `+X`/`-X` and four Ø6.5 mm mounting holes.
    pub fn sample_bracket() -> Self {
        Self {
            name: "U-Haltewinkel 100x60x2".to_string(),
            params: SheetMetalParams::default(),
            base_width_mm: 100.0,
            base_depth_mm: 60.0,
            flanges: vec![
                EdgeFlangeSpec {
                    edge: FlangeEdge::PosX,
                    length_mm: 30.0,
                    angle_deg: 90.0,
                    direction: BendDirection::Up,
                    bend_radius_mm: None,
                    relief_width_mm: None,
                    relief_depth_mm: None,
                },
                EdgeFlangeSpec {
                    edge: FlangeEdge::NegX,
                    length_mm: 30.0,
                    angle_deg: 90.0,
                    direction: BendDirection::Up,
                    bend_radius_mm: None,
                    relief_width_mm: None,
                    relief_depth_mm: None,
                },
            ],
            hems: Vec::new(),
            jogs: Vec::new(),
            holes: vec![
                SheetHoleSpec {
                    x_mm: -32.0,
                    z_mm: -18.0,
                    diameter_mm: 6.5,
                },
                SheetHoleSpec {
                    x_mm: 32.0,
                    z_mm: -18.0,
                    diameter_mm: 6.5,
                },
                SheetHoleSpec {
                    x_mm: 32.0,
                    z_mm: 18.0,
                    diameter_mm: 6.5,
                },
                SheetHoleSpec {
                    x_mm: -32.0,
                    z_mm: 18.0,
                    diameter_mm: 6.5,
                },
            ],
        }
    }
}

/// 2D unfolded laser-cut hole in the flat pattern coordinate system (`X` = 3D X, `Y` = 3D Z).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct FlatHole2D {
    pub x_mm: f64,
    pub y_mm: f64,
    pub diameter_mm: f64,
}

/// 2D bend center line and press-brake metadata in the unfolded flat pattern.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BendLine2D {
    pub start: [f64; 2],
    pub end: [f64; 2],
    pub angle_deg: f64,
    pub inner_radius_mm: f64,
    pub direction: BendDirection,
    pub bend_allowance_mm: f64,
    pub bend_deduction_mm: f64,
    pub label: String,
}

/// Complete unfolded 2D flat pattern (Blechabwicklung) for Laser-DXF and SVG export.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FlatPattern2D {
    /// Closed counter-clockwise 2D outer cut polygon in mm (including unfolded flanges & reliefs).
    pub outer_contour: Vec<[f64; 2]>,
    /// Laser-cut through-holes in flat-pattern 2D coordinates.
    pub holes: Vec<FlatHole2D>,
    /// Press-brake bend lines with DIN 6935 bend allowance/deduction annotations.
    pub bend_lines: Vec<BendLine2D>,
    /// Total unfolded blank width (X extent) in mm.
    pub flat_width_mm: f64,
    /// Total unfolded blank height (Y extent) in mm.
    pub flat_height_mm: f64,
    /// Net unfolded blank surface area in mm² (outer polygon area minus hole areas).
    pub blank_area_mm2: f64,
}

/// Exact DIN 6935 bend allowance (Biegezugabe) in mm:
/// `BA = theta_rad * (R + K * t)`.
pub fn bend_allowance_mm(
    angle_deg: f64,
    inner_radius_mm: f64,
    thickness_mm: f64,
    k_factor: f64,
) -> f64 {
    let theta_rad = angle_deg.to_radians();
    theta_rad * (inner_radius_mm + k_factor * thickness_mm)
}

/// Exact outside setback (Außenrücksprung) in mm:
/// `OSSB = (R + t) * tan(theta_rad / 2)`.
pub fn outside_setback_mm(angle_deg: f64, inner_radius_mm: f64, thickness_mm: f64) -> f64 {
    let half_theta_rad = 0.5 * angle_deg.to_radians();
    (inner_radius_mm + thickness_mm) * half_theta_rad.tan()
}

/// Exact DIN 6935 bend deduction (Biegeverkürzung / Ausgleichswert) in mm:
/// `BD = 2 * OSSB - BA`.
pub fn bend_deduction_mm(
    angle_deg: f64,
    inner_radius_mm: f64,
    thickness_mm: f64,
    k_factor: f64,
) -> f64 {
    let ossb = outside_setback_mm(angle_deg, inner_radius_mm, thickness_mm);
    let ba = bend_allowance_mm(angle_deg, inner_radius_mm, thickness_mm, k_factor);
    2.0 * ossb - ba
}

fn is_pos_finite(v: f64) -> bool {
    v.is_finite() && v > 0.0
}

fn is_nonneg_finite(v: f64) -> bool {
    v.is_finite() && v >= 0.0
}

/// Validates all parameters, bend geometry constraints, edge uniqueness, and hole clearances
/// for a [`SheetMetalPart`].
pub fn validate_sheet_metal_part(part: &SheetMetalPart) -> Result<(), String> {
    let p = &part.params;
    if !is_pos_finite(p.thickness_mm) {
        return Err(format!(
            "Blechdicke muss endlich und > 0 sein (erhalten: {})",
            p.thickness_mm
        ));
    }
    if !is_pos_finite(p.bend_radius_mm) {
        return Err(format!(
            "Standard-Biegeradius muss endlich und > 0 sein (erhalten: {})",
            p.bend_radius_mm
        ));
    }
    if !p.k_factor.is_finite() || !(MIN_K_FACTOR..=MAX_K_FACTOR).contains(&p.k_factor) {
        return Err(format!(
            "K-Faktor muss im Bereich [{MIN_K_FACTOR}, {MAX_K_FACTOR}] liegen (erhalten: {})",
            p.k_factor
        ));
    }
    if !is_nonneg_finite(p.relief_width_mm) || !is_nonneg_finite(p.relief_depth_mm) {
        return Err(format!(
            "Freischnitt-Maße müssen endlich und >= 0 sein (Breite: {}, Tiefe: {})",
            p.relief_width_mm, p.relief_depth_mm
        ));
    }
    if !is_pos_finite(part.base_width_mm) || !is_pos_finite(part.base_depth_mm) {
        return Err(format!(
            "Grundplatten-Abmessungen müssen endlich und > 0 sein (Breite: {}, Tiefe: {})",
            part.base_width_mm, part.base_depth_mm
        ));
    }

    let mut seen_edges = HashSet::with_capacity(4);
    let mut ossb_px = 0.0_f64;
    let mut ossb_nx = 0.0_f64;
    let mut ossb_pz = 0.0_f64;
    let mut ossb_nz = 0.0_f64;

    for flange in &part.flanges {
        if !seen_edges.insert(flange.edge) {
            return Err(format!(
                "Doppelte Kantenlasche an {} ist nicht zulässig",
                flange.edge.label_de()
            ));
        }
        if !flange.angle_deg.is_finite()
            || !(MIN_BEND_ANGLE_DEG..=MAX_BEND_ANGLE_DEG).contains(&flange.angle_deg)
        {
            return Err(format!(
                "Biegewinkel an {} muss in [{MIN_BEND_ANGLE_DEG}°, {MAX_BEND_ANGLE_DEG}°] liegen (erhalten: {}°)",
                flange.edge.label_de(),
                flange.angle_deg
            ));
        }
        if !is_pos_finite(flange.length_mm) {
            return Err(format!(
                "Flanschlänge an {} muss endlich und > 0 sein (erhalten: {})",
                flange.edge.label_de(),
                flange.length_mm
            ));
        }
        let radius = flange.effective_bend_radius(p);
        if !is_pos_finite(radius) {
            return Err(format!(
                "Biegeradius an {} muss endlich und > 0 sein (erhalten: {})",
                flange.edge.label_de(),
                radius
            ));
        }
        let rw = flange.effective_relief_width(p);
        let rd = flange.effective_relief_depth(p);
        if !is_nonneg_finite(rw) || !is_nonneg_finite(rd) {
            return Err(format!(
                "Freischnitt an {} muss endlich und >= 0 sein (Breite: {}, Tiefe: {})",
                flange.edge.label_de(),
                rw,
                rd
            ));
        }
        let ossb = outside_setback_mm(flange.angle_deg, radius, p.thickness_mm);
        if flange.length_mm + 1e-9 < ossb {
            return Err(format!(
                "Flanschlänge ({:.2} mm) an {} ist kleiner als der Außenrücksprung OSSB ({:.2} mm)",
                flange.length_mm,
                flange.edge.label_de(),
                ossb
            ));
        }
        match flange.edge {
            FlangeEdge::PosX => ossb_px = ossb,
            FlangeEdge::NegX => ossb_nx = ossb,
            FlangeEdge::PosZ => ossb_pz = ossb,
            FlangeEdge::NegZ => ossb_nz = ossb,
        }
    }

    for hem in &part.hems {
        if !seen_edges.insert(hem.edge) {
            return Err(format!(
                "Umschlag (Hem) an {} kollidiert mit bestehender Kantenlasche/Abkroepfung",
                hem.edge.label_de()
            ));
        }
        if !is_nonneg_finite(hem.gap_mm) {
            return Err(format!(
                "Umschlag-Spalt an {} muss endlich und >= 0 sein",
                hem.edge.label_de()
            ));
        }
        let g_eff = effective_hem_gap_mm(hem.gap_mm, p.thickness_mm);
        let min_leg = 0.5 * g_eff + p.thickness_mm + 0.2;
        if !is_pos_finite(hem.leg_length_mm) || hem.leg_length_mm < min_leg {
            return Err(format!(
                "Umschlag-Schenkellaenge an {} muss >= {:.2} mm (R_aussen + 0.2 mm) sein",
                hem.edge.label_de(),
                min_leg
            ));
        }
    }

    for jog in &part.jogs {
        if !seen_edges.insert(jog.edge) {
            return Err(format!(
                "Abkroepfung (Jog) an {} kollidiert mit bestehender Kantenlasche/Umschlag",
                jog.edge.label_de()
            ));
        }
        if !is_pos_finite(jog.offset_mm) || !is_pos_finite(jog.run_mm) {
            return Err(format!(
                "Abkroepfung an {} erfordert positive Hoehe (offset_mm) und Schenkellaenge (run_mm)",
                jog.edge.label_de()
            ));
        }
        if !jog.angle_deg.is_finite() || !(20.0..=89.0).contains(&jog.angle_deg) {
            return Err(format!(
                "Abkroepfungs-Winkel an {} muss in [20, 89] deg liegen",
                jog.edge.label_de()
            ));
        }
    }

    let flat_x_span = part.base_width_mm - ossb_px - ossb_nx;
    if flat_x_span <= 1e-4 {
        return Err(format!(
            "Verbleibende Grundplattenbreite zwischen Biegezonen entlang X ist zu klein ({flat_x_span:.3} mm)"
        ));
    }
    let flat_z_span = part.base_depth_mm - ossb_pz - ossb_nz;
    if flat_z_span <= 1e-4 {
        return Err(format!(
            "Verbleibende Grundplattentiefe zwischen Biegezonen entlang Z ist zu klein ({flat_z_span:.3} mm)"
        ));
    }

    let min_x = -0.5 * part.base_width_mm + ossb_nx;
    let max_x = 0.5 * part.base_width_mm - ossb_px;
    let min_z = -0.5 * part.base_depth_mm + ossb_nz;
    let max_z = 0.5 * part.base_depth_mm - ossb_pz;

    if part.holes.len() > MAX_SHEET_HOLES {
        return Err(format!(
            "Zu viele Bohrungen ({}) im Blechteil (Maximum: {MAX_SHEET_HOLES})",
            part.holes.len()
        ));
    }

    for (idx, hole) in part.holes.iter().enumerate() {
        if !hole.x_mm.is_finite() || !hole.z_mm.is_finite() || !is_pos_finite(hole.diameter_mm) {
            return Err(format!(
                "Bohrung #{} enthält ungültige Koordinaten oder Durchmesser (x={}, z={}, d={})",
                idx + 1,
                hole.x_mm,
                hole.z_mm,
                hole.diameter_mm
            ));
        }
        let r = 0.5 * hole.diameter_mm;
        if hole.x_mm - r <= min_x + 1e-6
            || hole.x_mm + r >= max_x - 1e-6
            || hole.z_mm - r <= min_z + 1e-6
            || hole.z_mm + r >= max_z - 1e-6
        {
            return Err(format!(
                "Bohrung #{} (x={:.2}, z={:.2}, Ø{:.2}) liegt außerhalb des ebenen Grundplattenbereichs [{:.2}, {:.2}] x [{:.2}, {:.2}]",
                idx + 1,
                hole.x_mm,
                hole.z_mm,
                hole.diameter_mm,
                min_x,
                max_x,
                min_z,
                max_z
            ));
        }
        for (j, other) in part.holes.iter().enumerate().take(idx) {
            let dist = (hole.x_mm - other.x_mm).hypot(hole.z_mm - other.z_mm);
            let min_dist = r + 0.5 * other.diameter_mm + 0.1;
            if dist < min_dist {
                return Err(format!(
                    "Bohrung #{} und Bohrung #{} überlappen oder haben zu geringen Steg ({dist:.2} mm < {min_dist:.2} mm)",
                    j + 1,
                    idx + 1
                ));
            }
        }
    }

    let collisions = detect_flange_collisions(part);
    if !collisions.is_empty() {
        return Err(collisions.join("; "));
    }

    Ok(())
}

/// Checks for geometric collisions between adjacent or opposite sheet-metal flanges
/// (e.g. inward-leaning acute bends `angle_deg > 90°` colliding with each other or with the base plate).
pub fn detect_flange_collisions(part: &SheetMetalPart) -> Vec<String> {
    let mut issues = Vec::new();
    let t = part.params.thickness_mm;
    let map = EdgeFlangeMap::from_part(part);

    // Opposite flanges bending > 90° inward can meet above/below the base plate
    let check_opposite = |a: Option<ResolvedFlange>,
                          b: Option<ResolvedFlange>,
                          span: f64,
                          axis_lbl: &str,
                          issues: &mut Vec<String>| {
        if let (Some(fa), Some(fb)) = (a, b) {
            if fa.direction == fb.direction && (fa.angle_deg > 90.0 || fb.angle_deg > 90.0) {
                let inward = |f: ResolvedFlange| -> f64 {
                    let th = f.angle_deg.to_radians();
                    let straight = (f.length_mm - f.ossb_mm).max(0.0);
                    if f.angle_deg > 90.0 {
                        f.ossb_mm + straight * (-th.cos()).max(0.0) + t
                    } else {
                        f.ossb_mm
                    }
                };
                if inward(fa) + inward(fb) >= span - 0.1 {
                    issues.push(format!(
                        "Flanschkollision entlang {axis_lbl}: {} ({:.1}°) und {} ({:.1}°) überschneiden sich",
                        fa.edge.label_de(),
                        fa.angle_deg,
                        fb.edge.label_de(),
                        fb.angle_deg
                    ));
                }
            }
        }
    };
    check_opposite(map.pos_x, map.neg_x, part.base_width_mm, "X", &mut issues);
    check_opposite(map.pos_z, map.neg_z, part.base_depth_mm, "Z", &mut issues);

    // Adjacent orthogonal flanges bending in the same direction with angle > 95° can collide at corners
    let adj_pairs = [
        (map.pos_x, map.pos_z),
        (map.pos_x, map.neg_z),
        (map.neg_x, map.pos_z),
        (map.neg_x, map.neg_z),
    ];
    for (fa_opt, fb_opt) in adj_pairs {
        if let (Some(fa), Some(fb)) = (fa_opt, fb_opt) {
            if fa.direction == fb.direction && fa.angle_deg > 95.0 && fb.angle_deg > 95.0 {
                let tip_a =
                    (fa.length_mm - fa.ossb_mm).max(0.0) * (-fa.angle_deg.to_radians().cos());
                let tip_b =
                    (fb.length_mm - fb.ossb_mm).max(0.0) * (-fb.angle_deg.to_radians().cos());
                let corner_clear = fa.relief_width_mm.max(fb.relief_width_mm);
                if tip_a > corner_clear + 0.2 && tip_b > corner_clear + 0.2 {
                    issues.push(format!(
                        "Eck-Kollision zwischen {} ({:.1}°) und {} ({:.1}°): Einwärtsbiegung überschreitet Eckfreischnitt ({:.2} mm)",
                        fa.edge.label_de(),
                        fa.angle_deg,
                        fb.edge.label_de(),
                        fb.angle_deg,
                        corner_clear
                    ));
                }
            }
        }
    }
    issues
}

/// Resolved flange dimensions shared between 3D B-Rep construction and 2D flat-pattern unfolding.
#[derive(Debug, Clone, Copy)]
struct ResolvedFlange {
    edge: FlangeEdge,
    direction: BendDirection,
    angle_deg: f64,
    length_mm: f64,
    inner_radius_mm: f64,
    relief_width_mm: f64,
    relief_depth_mm: f64,
    ossb_mm: f64,
    ba_mm: f64,
    bd_mm: f64,
}

impl ResolvedFlange {
    fn from_spec(spec: &EdgeFlangeSpec, params: &SheetMetalParams) -> Self {
        let r = spec.effective_bend_radius(params);
        let ossb = outside_setback_mm(spec.angle_deg, r, params.thickness_mm);
        let ba = bend_allowance_mm(spec.angle_deg, r, params.thickness_mm, params.k_factor);
        let bd = bend_deduction_mm(spec.angle_deg, r, params.thickness_mm, params.k_factor);
        Self {
            edge: spec.edge,
            direction: spec.direction,
            angle_deg: spec.angle_deg,
            length_mm: spec.length_mm,
            inner_radius_mm: r,
            relief_width_mm: spec.effective_relief_width(params),
            relief_depth_mm: spec.effective_relief_depth(params),
            ossb_mm: ossb,
            ba_mm: ba,
            bd_mm: bd,
        }
    }

    /// Exact unfolded length added beyond the bend tangent line (`BA + (L - OSSB)`).
    fn unfold_from_tangent_mm(&self) -> f64 {
        self.ba_mm + (self.length_mm - self.ossb_mm)
    }

    /// Exact unfolded flange extension relative to the outer mold line (`L - BD`).
    fn flange_flat_add_mm(&self) -> f64 {
        self.length_mm - self.bd_mm
    }
}

#[derive(Debug, Clone, Copy, Default)]
struct EdgeFlangeMap {
    pos_x: Option<ResolvedFlange>,
    neg_x: Option<ResolvedFlange>,
    pos_z: Option<ResolvedFlange>,
    neg_z: Option<ResolvedFlange>,
}

impl EdgeFlangeMap {
    fn from_part(part: &SheetMetalPart) -> Self {
        let mut map = Self::default();
        for spec in &part.flanges {
            let rf = ResolvedFlange::from_spec(spec, &part.params);
            match spec.edge {
                FlangeEdge::PosX => map.pos_x = Some(rf),
                FlangeEdge::NegX => map.neg_x = Some(rf),
                FlangeEdge::PosZ => map.pos_z = Some(rf),
                FlangeEdge::NegZ => map.neg_z = Some(rf),
            }
        }
        map
    }
}

/// Builds the closed 2D cross-section (analytical straight lines + circular bend arcs) for one
/// edge flange and extrudes it along its edge span on the exact right-handed [`PlaneFrame`].
fn build_flange_solid(
    rf: &ResolvedFlange,
    thickness_mm: f64,
    half_base_u: f64,
    base_span_u: f64,
    span_start: f64,
    span_end: f64,
) -> Result<BrepSolid, String> {
    let span_len = span_end - span_start;
    let span_mid = 0.5 * (span_start + span_end);
    let theta = rf.angle_deg.to_radians();
    let half_theta = 0.5 * theta;
    let r_in = rf.inner_radius_mm;
    let r_out = r_in + thickness_mm;

    let u_c = half_base_u - rf.ossb_mm;
    let v_c = r_out;
    // Small overlap into the base plate ensures a clean, watertight OCCT boolean union.
    let overlap = (0.5_f64).min(base_span_u * 0.25).max(1e-3);
    let u_stub = u_c - overlap;
    let straight_leg = (rf.length_mm - rf.ossb_mm).max(0.0);

    let p_stub_out = [u_stub, 0.0];
    let p_arc_out_0 = [u_c, 0.0];
    let p_arc_out_m = [
        u_c + r_out * half_theta.sin(),
        v_c - r_out * half_theta.cos(),
    ];
    let p_arc_out_1 = [u_c + r_out * theta.sin(), v_c - r_out * theta.cos()];

    let leg_dir = [theta.cos(), theta.sin()];
    let p_tip_out = [
        p_arc_out_1[0] + straight_leg * leg_dir[0],
        p_arc_out_1[1] + straight_leg * leg_dir[1],
    ];

    let p_arc_in_1 = [u_c + r_in * theta.sin(), v_c - r_in * theta.cos()];
    let p_tip_in = [
        p_arc_in_1[0] + straight_leg * leg_dir[0],
        p_arc_in_1[1] + straight_leg * leg_dir[1],
    ];
    let p_arc_in_m = [u_c + r_in * half_theta.sin(), v_c - r_in * half_theta.cos()];
    let p_arc_in_0 = [u_c, thickness_mm];
    let p_stub_in = [u_stub, thickness_mm];

    let mut seg_types: Vec<u8> = Vec::with_capacity(8);
    let mut seg_coords: Vec<f64> = Vec::with_capacity(48);

    let push_line = |types: &mut Vec<u8>, coords: &mut Vec<f64>, a: [f64; 2], b: [f64; 2]| {
        if (a[0] - b[0]).hypot(a[1] - b[1]) > 1e-6 {
            types.push(0);
            coords.extend_from_slice(&[
                a[0],
                a[1],
                0.5 * (a[0] + b[0]),
                0.5 * (a[1] + b[1]),
                b[0],
                b[1],
            ]);
        }
    };
    let push_arc =
        |types: &mut Vec<u8>, coords: &mut Vec<f64>, a: [f64; 2], m: [f64; 2], b: [f64; 2]| {
            types.push(1);
            coords.extend_from_slice(&[a[0], a[1], m[0], m[1], b[0], b[1]]);
        };

    // Counter-clockwise closed loop: bottom stub -> outer bend arc -> outer leg -> tip ->
    // inner leg -> inner bend arc -> top stub -> stub end cap.
    push_line(&mut seg_types, &mut seg_coords, p_stub_out, p_arc_out_0);
    push_arc(
        &mut seg_types,
        &mut seg_coords,
        p_arc_out_0,
        p_arc_out_m,
        p_arc_out_1,
    );
    if straight_leg > 1e-5 {
        push_line(&mut seg_types, &mut seg_coords, p_arc_out_1, p_tip_out);
    }
    push_line(&mut seg_types, &mut seg_coords, p_tip_out, p_tip_in);
    if straight_leg > 1e-5 {
        push_line(&mut seg_types, &mut seg_coords, p_tip_in, p_arc_in_1);
    }
    push_arc(
        &mut seg_types,
        &mut seg_coords,
        p_arc_in_1,
        p_arc_in_m,
        p_arc_in_0,
    );
    push_line(&mut seg_types, &mut seg_coords, p_arc_in_0, p_stub_in);
    push_line(&mut seg_types, &mut seg_coords, p_stub_in, p_stub_out);

    let (origin_y, v_axis) = match rf.direction {
        BendDirection::Up => (0.0, [0.0, 1.0, 0.0]),
        BendDirection::Down => (thickness_mm, [0.0, -1.0, 0.0]),
    };

    // Right-handed PlaneFrame (u x v == normal) centered along the flange span.
    let plane = match (rf.edge, rf.direction) {
        (FlangeEdge::PosX, BendDirection::Up) => PlaneFrame {
            origin: [0.0, origin_y, span_mid],
            u_axis: [1.0, 0.0, 0.0],
            v_axis,
            normal: [0.0, 0.0, 1.0],
        },
        (FlangeEdge::PosX, BendDirection::Down) => PlaneFrame {
            origin: [0.0, origin_y, span_mid],
            u_axis: [1.0, 0.0, 0.0],
            v_axis,
            normal: [0.0, 0.0, -1.0],
        },
        (FlangeEdge::NegX, BendDirection::Up) => PlaneFrame {
            origin: [0.0, origin_y, span_mid],
            u_axis: [-1.0, 0.0, 0.0],
            v_axis,
            normal: [0.0, 0.0, -1.0],
        },
        (FlangeEdge::NegX, BendDirection::Down) => PlaneFrame {
            origin: [0.0, origin_y, span_mid],
            u_axis: [-1.0, 0.0, 0.0],
            v_axis,
            normal: [0.0, 0.0, 1.0],
        },
        (FlangeEdge::PosZ, BendDirection::Up) => PlaneFrame {
            origin: [span_mid, origin_y, 0.0],
            u_axis: [0.0, 0.0, 1.0],
            v_axis,
            normal: [-1.0, 0.0, 0.0],
        },
        (FlangeEdge::PosZ, BendDirection::Down) => PlaneFrame {
            origin: [span_mid, origin_y, 0.0],
            u_axis: [0.0, 0.0, 1.0],
            v_axis,
            normal: [1.0, 0.0, 0.0],
        },
        (FlangeEdge::NegZ, BendDirection::Up) => PlaneFrame {
            origin: [span_mid, origin_y, 0.0],
            u_axis: [0.0, 0.0, -1.0],
            v_axis,
            normal: [1.0, 0.0, 0.0],
        },
        (FlangeEdge::NegZ, BendDirection::Down) => PlaneFrame {
            origin: [span_mid, origin_y, 0.0],
            u_axis: [0.0, 0.0, -1.0],
            v_axis,
            normal: [-1.0, 0.0, 0.0],
        },
    };

    BrepSolid::extrude_wire_segments(plane, &seg_types, &seg_coords, span_len, true).map_err(|e| {
        format!(
            "3D-Flanschextrusion an {} fehlgeschlagen: {e}",
            rf.edge.label_de()
        )
    })
}

/// Builds a true 3D bent sheet-metal B-Rep solid in OCCT:
/// - Base plate spanning `base_width_mm × thickness_mm × base_depth_mm` (trimmed to bend tangent lines)
/// - Analytical cylindrical bend zone + rotated straight flange leg for each [`EdgeFlangeSpec`]
/// - Non-destructive Boolean `fuse` & same-domain unification
/// - Laser-cut through-holes from `part.holes`
/// - Full solid validity & positive volume verification.
pub fn build_bent_3d_solid(part: &SheetMetalPart) -> Result<BrepSolid, String> {
    validate_sheet_metal_part(part)?;

    let t = part.params.thickness_mm;
    let hx = 0.5 * part.base_width_mm;
    let hz = 0.5 * part.base_depth_mm;
    let map = EdgeFlangeMap::from_part(part);

    let x_min_base = -hx + map.neg_x.map_or(0.0, |f| f.ossb_mm);
    let x_max_base = hx - map.pos_x.map_or(0.0, |f| f.ossb_mm);
    let z_min_base = -hz + map.neg_z.map_or(0.0, |f| f.ossb_mm);
    let z_max_base = hz - map.pos_z.map_or(0.0, |f| f.ossb_mm);

    let base_dx = x_max_base - x_min_base;
    let base_dz = z_max_base - z_min_base;

    let mut solid = BrepSolid::make_box([base_dx, t, base_dz], [x_min_base, 0.0, z_min_base])
        .map_err(|e| format!("Grundplatte konnte nicht erzeugt werden: {e}"))?;

    // Build and fuse each edge flange non-destructively.
    for rf in [map.pos_x, map.neg_x, map.pos_z, map.neg_z]
        .into_iter()
        .flatten()
    {
        let flange_solid = match rf.edge {
            FlangeEdge::PosX | FlangeEdge::NegX => {
                build_flange_solid(&rf, t, hx, base_dx, z_min_base, z_max_base)?
            }
            FlangeEdge::PosZ | FlangeEdge::NegZ => {
                build_flange_solid(&rf, t, hz, base_dz, x_min_base, x_max_base)?
            }
        };
        solid = solid.fuse(&flange_solid).map_err(|e| {
            format!(
                "Boolean-Vereinigung des Flansches {} fehlgeschlagen: {e}",
                rf.edge.label_de()
            )
        })?;
    }

    // Helper: local (u = outward from edge, v = bend direction) PlaneFrame for Hem / Jog extrusion
    let edge_profile_frame = |edge: FlangeEdge, dir: BendDirection| -> (PlaneFrame, f64) {
        let (origin_y, v_axis) = match dir {
            BendDirection::Up => (0.0, [0.0, 1.0, 0.0]),
            BendDirection::Down => (t, [0.0, -1.0, 0.0]),
        };
        match edge {
            FlangeEdge::PosX => {
                let span = (z_max_base - z_min_base).max(t);
                let mid = 0.5 * (z_min_base + z_max_base);
                let n = if dir == BendDirection::Up {
                    [0.0, 0.0, 1.0]
                } else {
                    [0.0, 0.0, -1.0]
                };
                (
                    PlaneFrame {
                        origin: [hx, origin_y, mid],
                        u_axis: [1.0, 0.0, 0.0],
                        v_axis,
                        normal: n,
                    },
                    span,
                )
            }
            FlangeEdge::NegX => {
                let span = (z_max_base - z_min_base).max(t);
                let mid = 0.5 * (z_min_base + z_max_base);
                let n = if dir == BendDirection::Up {
                    [0.0, 0.0, -1.0]
                } else {
                    [0.0, 0.0, 1.0]
                };
                (
                    PlaneFrame {
                        origin: [-hx, origin_y, mid],
                        u_axis: [-1.0, 0.0, 0.0],
                        v_axis,
                        normal: n,
                    },
                    span,
                )
            }
            FlangeEdge::PosZ => {
                let span = (x_max_base - x_min_base).max(t);
                let mid = 0.5 * (x_min_base + x_max_base);
                let n = if dir == BendDirection::Up {
                    [-1.0, 0.0, 0.0]
                } else {
                    [1.0, 0.0, 0.0]
                };
                (
                    PlaneFrame {
                        origin: [mid, origin_y, hz],
                        u_axis: [0.0, 0.0, 1.0],
                        v_axis,
                        normal: n,
                    },
                    span,
                )
            }
            FlangeEdge::NegZ => {
                let span = (x_max_base - x_min_base).max(t);
                let mid = 0.5 * (x_min_base + x_max_base);
                let n = if dir == BendDirection::Up {
                    [1.0, 0.0, 0.0]
                } else {
                    [-1.0, 0.0, 0.0]
                };
                (
                    PlaneFrame {
                        origin: [mid, origin_y, -hz],
                        u_axis: [0.0, 0.0, -1.0],
                        v_axis,
                        normal: n,
                    },
                    span,
                )
            }
        }
    };

    // Build and fuse 3D 180-degree folded Hems (Umschlaege) flush with base outer mold line (u = 0)
    for hem in &part.hems {
        let (frame, span) = edge_profile_frame(hem.edge, hem.direction);
        let g_eff = effective_hem_gap_mm(hem.gap_mm, t);
        let r_in = 0.5 * g_eff;
        let r_out = r_in + t;
        let leg = hem.leg_length_mm.max(r_out + 0.2);
        let stub = r_out + 0.1;
        let poly = [
            [-stub, 0.0],
            [0.0, 0.0],
            [0.0, 2.0 * t + g_eff],
            [-leg, 2.0 * t + g_eff],
            [-leg, t + g_eff],
            [-r_out, t + g_eff],
            [-r_out, t],
            [-stub, t],
        ];
        let hem_solid = BrepSolid::extrude_polygon(frame, &poly, span, true).map_err(|e| {
            format!(
                "3D-Umschlag (Hem) an {} fehlgeschlagen: {e}",
                hem.edge.label_de()
            )
        })?;
        solid = solid.fuse(&hem_solid).map_err(|e| {
            format!(
                "Boolean-Vereinigung des Umschlags {} fehlgeschlagen: {e}",
                hem.edge.label_de()
            )
        })?;
    }

    // Build and fuse 3D Z-step Jogs (Abkroepfungen) with exact miter-bisector uniform thickness `t`
    for jog in &part.jogs {
        let (frame, span) = edge_profile_frame(jog.edge, jog.direction);
        let th = jog.angle_deg.clamp(20.0, 89.0).to_radians();
        let dx = jog.offset_mm / th.tan();
        let h = jog.offset_mm;
        let r = jog.run_mm;
        let du = t * (0.5 * th).tan();
        let stub = du + 0.1;
        let poly = [
            [-stub, 0.0],
            [0.0, 0.0],
            [dx, h],
            [dx + r, h],
            [dx + r, h + t],
            [dx - du, h + t],
            [-du, t],
            [-stub, t],
        ];
        let jog_solid = BrepSolid::extrude_polygon(frame, &poly, span, true).map_err(|e| {
            format!(
                "3D-Abkroepfung (Jog) an {} fehlgeschlagen: {e}",
                jog.edge.label_de()
            )
        })?;
        solid = solid.fuse(&jog_solid).map_err(|e| {
            format!(
                "Boolean-Vereinigung der Abkroepfung {} fehlgeschlagen: {e}",
                jog.edge.label_de()
            )
        })?;
    }

    // Cut all base-plate laser holes AFTER fusing flange, hem, and jog base-overlap stubs
    // (using tight Y overcut `[-0.05*t, 1.05*t]` strictly inside `g_eff >= 0.15*t` so folded
    // hem return legs and acute flanges are never touched while overlap stubs never plug holes!).
    if !part.holes.is_empty() {
        let mut hole_solids = Vec::with_capacity(part.holes.len());
        let over_y = (0.05 * t).clamp(0.01, 0.25);
        let cut_height = t + 2.0 * over_y;
        for (idx, hole) in part.holes.iter().enumerate() {
            let cyl = BrepSolid::make_cylinder(
                0.5 * hole.diameter_mm,
                cut_height,
                [hole.x_mm, -over_y, hole.z_mm],
                [0.0, 1.0, 0.0],
            )
            .map_err(|e| format!("Bohrungszylinder #{} fehlgeschlagen: {e}", idx + 1))?;
            hole_solids.push(cyl);
        }
        let hole_refs: Vec<&BrepSolid> = hole_solids.iter().collect();
        solid = solid
            .cut_many(&hole_refs)
            .map_err(|e| format!("Boolean-Ausschnitt der Bohrungen fehlgeschlagen: {e}"))?;
    }

    // Merge coplanar faces cleanly where possible while keeping solid integrity.
    if let Ok(unified) = solid.unify_same_domain() {
        let u_audit = unified.validate_geometry_report();
        if u_audit.is_valid && u_audit.volume_mm3 > 0.0 {
            solid = unified;
        }
    }

    let audit = solid.validate_geometry_report();
    let mass = solid.mass_properties();
    if !audit.is_valid || !mass.volume_mm3.is_finite() || mass.volume_mm3 <= 0.0 {
        return Err(format!(
            "Erzeugtes 3D-Blechbauteil ist ungültig (is_valid={}, volumen={:.3} mm³, hinweise={:?})",
            audit.is_valid, mass.volume_mm3, audit.issues
        ));
    }

    Ok(solid)
}

fn push_pt(pts: &mut Vec<[f64; 2]>, p: [f64; 2]) {
    if let Some(last) = pts.last() {
        if (last[0] - p[0]).hypot(last[1] - p[1]) <= 1e-7 {
            return;
        }
    }
    pts.push(p);
}

/// Signed shoelace area of a 2D polygon (positive for counter-clockwise winding).
fn polygon_area_mm2(pts: &[[f64; 2]]) -> f64 {
    if pts.len() < 3 {
        return 0.0;
    }
    let mut sum = 0.0;
    for i in 0..pts.len() {
        let a = pts[i];
        let b = pts[(i + 1) % pts.len()];
        sum += a[0] * b[1] - b[0] * a[1];
    }
    (0.5 * sum).abs()
}

/// Computes the exact DIN 6935 2D unfolded flat pattern (Blechabwicklung) including
/// unfolded flange extensions (`flange_flat_add = L - BD`), corner & bend relief notches,
/// press-brake bend lines, laser holes, bounding blank dimensions, and net blank area.
pub fn compute_flat_pattern(part: &SheetMetalPart) -> Result<FlatPattern2D, String> {
    validate_sheet_metal_part(part)?;

    let hx = 0.5 * part.base_width_mm;
    let hy = 0.5 * part.base_depth_mm;
    let map = EdgeFlangeMap::from_part(part);

    // Extra DIN 6935 flat-pattern edge extensions from Hems (Umschlaege) and Jogs (Abkroepfungen)
    let p_sm = &part.params;
    let hem_for = |e: FlangeEdge| part.hems.iter().find(|h| h.edge == e).copied();
    let jog_for = |e: FlangeEdge| part.jogs.iter().find(|j| j.edge == e).copied();
    let extra_add_for = |e: FlangeEdge| -> f64 {
        if let Some(h) = hem_for(e) {
            hem_flat_addition_with_gap_mm(
                p_sm.thickness_mm,
                h.leg_length_mm,
                h.gap_mm,
                p_sm.k_factor,
            )
        } else if let Some(j) = jog_for(e) {
            let th = j.angle_deg.clamp(20.0, 89.0).to_radians();
            let horiz = j.offset_mm.abs() / th.tan();
            let jog_excess = jog_flat_addition_mm(
                p_sm.thickness_mm,
                j.offset_mm,
                j.angle_deg,
                p_sm.bend_radius_mm,
                p_sm.k_factor,
            );
            (horiz + jog_excess + j.run_mm).max(0.0)
        } else {
            0.0
        }
    };

    // Unextended base core bounds (between flange bend tangent lines) vs Hem/Jog outer extensions.
    // Keeping `core_*` distinct from `bx_*`/`by_*` prevents adjacent EdgeFlanges from stretching
    // across a neighboring edge's Hem/Jog flat extension!
    let core_x_pos = hx - map.pos_x.map_or(0.0, |f| f.ossb_mm);
    let core_x_neg = -hx + map.neg_x.map_or(0.0, |f| f.ossb_mm);
    let core_y_pos = hy - map.pos_z.map_or(0.0, |f| f.ossb_mm);
    let core_y_neg = -hy + map.neg_z.map_or(0.0, |f| f.ossb_mm);

    let ext_px = extra_add_for(FlangeEdge::PosX);
    let ext_nx = extra_add_for(FlangeEdge::NegX);
    let ext_pz = extra_add_for(FlangeEdge::PosZ);
    let ext_nz = extra_add_for(FlangeEdge::NegZ);

    let bx_pos = core_x_pos + ext_px;
    let bx_neg = core_x_neg - ext_nx;
    let by_pos = core_y_pos + ext_pz;
    let by_neg = core_y_neg - ext_nz;

    let core_w = core_x_pos - core_x_neg;
    let core_h = core_y_pos - core_y_neg;

    // Exact unfolded flange tip positions: base_mold_line + flange_flat_add_mm()
    // == bend_tangent + BA + (L - OSSB) == base_mold_line + (L - BD).
    let x_tip_px = map.pos_x.map_or(bx_pos, |f| hx + f.flange_flat_add_mm());
    let x_tip_nx = map.neg_x.map_or(bx_neg, |f| -hx - f.flange_flat_add_mm());
    let y_tip_pz = map.pos_z.map_or(by_pos, |f| hy + f.flange_flat_add_mm());
    let y_tip_nz = map.neg_z.map_or(by_neg, |f| -hy - f.flange_flat_add_mm());

    // Bend center line positions (exact midpoint of the bend allowance zone = OML - BD/2).
    let x_bend_px = map.pos_x.map(|f| core_x_pos + 0.5 * f.ba_mm);
    let x_bend_nx = map.neg_x.map(|f| core_x_neg - 0.5 * f.ba_mm);
    let y_bend_pz = map.pos_z.map(|f| core_y_pos + 0.5 * f.ba_mm);
    let y_bend_nz = map
        .pos_z
        .map(|_| 0.0)
        .and(None)
        .or_else(|| map.neg_z.map(|f| core_y_neg - 0.5 * f.ba_mm));

    // Safe single-flange side bend-relief dimensions.
    let side_relief = |f: ResolvedFlange, perp_core_span: f64| -> (f64, f64) {
        if f.relief_width_mm <= 1e-6 || f.relief_depth_mm <= 1e-6 {
            return (0.0, 0.0);
        }
        let unfold_len = f.unfold_from_tangent_mm();
        let rw = f.relief_width_mm.min(f.ba_mm * 0.8).min(unfold_len * 0.4);
        let rd = f.relief_depth_mm.min(perp_core_span * 0.2);
        if rw > 1e-6 && rd > 1e-6 {
            (rw, rd)
        } else {
            (0.0, 0.0)
        }
    };

    // Safe adjacent-flange corner relief cutout dimensions (rx, ry, rw_x_leg, rw_z_leg).
    let corner_relief = |fx: ResolvedFlange, fz: ResolvedFlange| -> Option<(f64, f64, f64, f64)> {
        let rx = fx.relief_depth_mm.max(fz.relief_depth_mm).min(core_w * 0.2);
        let ry = fz.relief_depth_mm.max(fx.relief_depth_mm).min(core_h * 0.2);
        let rw_x = (0.5 * fx.relief_width_mm.max(fz.relief_width_mm))
            .min(fx.unfold_from_tangent_mm() * 0.25)
            .min(fx.ba_mm * 0.4);
        let rw_z = (0.5 * fz.relief_width_mm.max(fx.relief_width_mm))
            .min(fz.unfold_from_tangent_mm() * 0.25)
            .min(fz.ba_mm * 0.4);
        if rx > 1e-6 && ry > 1e-6 && rw_x > 1e-6 && rw_z > 1e-6 {
            Some((rx, ry, rw_x, rw_z))
        } else {
            None
        }
    };

    let mut contour: Vec<[f64; 2]> = Vec::with_capacity(40);

    // 1. Corner SE (+X, -Y): transition from NegZ side -> PosX side
    match (map.pos_x, map.neg_z) {
        (None, None) => {
            if ext_px > 0.0 && ext_nz > 0.0 {
                push_pt(&mut contour, [core_x_pos, by_neg]);
                push_pt(&mut contour, [core_x_pos, core_y_neg]);
                push_pt(&mut contour, [bx_pos, core_y_neg]);
            } else {
                push_pt(&mut contour, [bx_pos, by_neg]);
            }
        }
        (Some(fx), None) => {
            if ext_nz > 0.0 {
                push_pt(&mut contour, [core_x_pos, by_neg]);
                push_pt(&mut contour, [core_x_pos, core_y_neg]);
            }
            let (rw, rd) = side_relief(fx, core_h);
            if rw > 0.0 {
                let xb = x_bend_px
                    .ok_or_else(|| "Interner Fehler: PosX-Biegelinie fehlt".to_string())?;
                let x0 = (xb - 0.5 * rw).max(if ext_nz > 0.0 {
                    core_x_pos
                } else {
                    -f64::INFINITY
                });
                push_pt(&mut contour, [x0, core_y_neg]);
                push_pt(&mut contour, [x0, core_y_neg + rd]);
                push_pt(&mut contour, [xb + 0.5 * rw, core_y_neg + rd]);
                push_pt(&mut contour, [xb + 0.5 * rw, core_y_neg]);
            }
            push_pt(&mut contour, [x_tip_px, core_y_neg]);
        }
        (None, Some(fz)) => {
            push_pt(&mut contour, [core_x_pos, y_tip_nz]);
            let (rw, rd) = side_relief(fz, core_w);
            if rw > 0.0 {
                let yb = y_bend_nz
                    .ok_or_else(|| "Interner Fehler: NegZ-Biegelinie fehlt".to_string())?;
                let y1 = (yb + 0.5 * rw).min(if ext_px > 0.0 {
                    core_y_neg
                } else {
                    f64::INFINITY
                });
                push_pt(&mut contour, [core_x_pos, yb - 0.5 * rw]);
                push_pt(&mut contour, [core_x_pos - rd, yb - 0.5 * rw]);
                push_pt(&mut contour, [core_x_pos - rd, y1]);
                push_pt(&mut contour, [core_x_pos, y1]);
            }
            if ext_px > 0.0 {
                push_pt(&mut contour, [core_x_pos, core_y_neg]);
                push_pt(&mut contour, [bx_pos, core_y_neg]);
            }
        }
        (Some(fx), Some(fz)) => {
            push_pt(&mut contour, [core_x_pos, y_tip_nz]);
            if let Some((rx, ry, rw_x, rw_z)) = corner_relief(fx, fz) {
                push_pt(&mut contour, [core_x_pos, core_y_neg - rw_z]);
                push_pt(&mut contour, [core_x_pos - rx, core_y_neg - rw_z]);
                push_pt(&mut contour, [core_x_pos - rx, core_y_neg + ry]);
                push_pt(&mut contour, [core_x_pos + rw_x, core_y_neg + ry]);
                push_pt(&mut contour, [core_x_pos + rw_x, core_y_neg]);
            } else {
                push_pt(&mut contour, [core_x_pos, core_y_neg]);
            }
            push_pt(&mut contour, [x_tip_px, core_y_neg]);
        }
    }

    // 2. Corner NE (+X, +Y): transition from PosX side -> PosZ side
    match (map.pos_x, map.pos_z) {
        (None, None) => {
            if ext_px > 0.0 && ext_pz > 0.0 {
                push_pt(&mut contour, [bx_pos, core_y_pos]);
                push_pt(&mut contour, [core_x_pos, core_y_pos]);
                push_pt(&mut contour, [core_x_pos, by_pos]);
            } else {
                push_pt(&mut contour, [bx_pos, by_pos]);
            }
        }
        (Some(fx), None) => {
            push_pt(&mut contour, [x_tip_px, core_y_pos]);
            let (rw, rd) = side_relief(fx, core_h);
            if rw > 0.0 {
                let xb = x_bend_px
                    .ok_or_else(|| "Interner Fehler: PosX-Biegelinie fehlt".to_string())?;
                let x0 = (xb - 0.5 * rw).max(if ext_pz > 0.0 {
                    core_x_pos
                } else {
                    -f64::INFINITY
                });
                push_pt(&mut contour, [xb + 0.5 * rw, core_y_pos]);
                push_pt(&mut contour, [xb + 0.5 * rw, core_y_pos - rd]);
                push_pt(&mut contour, [x0, core_y_pos - rd]);
                push_pt(&mut contour, [x0, core_y_pos]);
            }
            if ext_pz > 0.0 {
                push_pt(&mut contour, [core_x_pos, core_y_pos]);
                push_pt(&mut contour, [core_x_pos, by_pos]);
            }
        }
        (None, Some(fz)) => {
            if ext_px > 0.0 {
                push_pt(&mut contour, [bx_pos, core_y_pos]);
                push_pt(&mut contour, [core_x_pos, core_y_pos]);
            }
            let (rw, rd) = side_relief(fz, core_w);
            if rw > 0.0 {
                let yb = y_bend_pz
                    .ok_or_else(|| "Interner Fehler: PosZ-Biegelinie fehlt".to_string())?;
                let y0 = (yb - 0.5 * rw).max(if ext_px > 0.0 {
                    core_y_pos
                } else {
                    -f64::INFINITY
                });
                push_pt(&mut contour, [core_x_pos, y0]);
                push_pt(&mut contour, [core_x_pos - rd, y0]);
                push_pt(&mut contour, [core_x_pos - rd, yb + 0.5 * rw]);
                push_pt(&mut contour, [core_x_pos, yb + 0.5 * rw]);
            }
            push_pt(&mut contour, [core_x_pos, y_tip_pz]);
        }
        (Some(fx), Some(fz)) => {
            push_pt(&mut contour, [x_tip_px, core_y_pos]);
            if let Some((rx, ry, rw_x, rw_z)) = corner_relief(fx, fz) {
                push_pt(&mut contour, [core_x_pos + rw_x, core_y_pos]);
                push_pt(&mut contour, [core_x_pos + rw_x, core_y_pos - ry]);
                push_pt(&mut contour, [core_x_pos - rx, core_y_pos - ry]);
                push_pt(&mut contour, [core_x_pos - rx, core_y_pos + rw_z]);
                push_pt(&mut contour, [core_x_pos, core_y_pos + rw_z]);
            } else {
                push_pt(&mut contour, [core_x_pos, core_y_pos]);
            }
            push_pt(&mut contour, [core_x_pos, y_tip_pz]);
        }
    }

    // 3. Corner NW (-X, +Y): transition from PosZ side -> NegX side
    match (map.neg_x, map.pos_z) {
        (None, None) => {
            if ext_nx > 0.0 && ext_pz > 0.0 {
                push_pt(&mut contour, [core_x_neg, by_pos]);
                push_pt(&mut contour, [core_x_neg, core_y_pos]);
                push_pt(&mut contour, [bx_neg, core_y_pos]);
            } else {
                push_pt(&mut contour, [bx_neg, by_pos]);
            }
        }
        (Some(fx), None) => {
            if ext_pz > 0.0 {
                push_pt(&mut contour, [core_x_neg, by_pos]);
                push_pt(&mut contour, [core_x_neg, core_y_pos]);
            }
            let (rw, rd) = side_relief(fx, core_h);
            if rw > 0.0 {
                let xb = x_bend_nx
                    .ok_or_else(|| "Interner Fehler: NegX-Biegelinie fehlt".to_string())?;
                let x1 = (xb + 0.5 * rw).min(if ext_pz > 0.0 {
                    core_x_neg
                } else {
                    f64::INFINITY
                });
                push_pt(&mut contour, [x1, core_y_pos]);
                push_pt(&mut contour, [x1, core_y_pos - rd]);
                push_pt(&mut contour, [xb - 0.5 * rw, core_y_pos - rd]);
                push_pt(&mut contour, [xb - 0.5 * rw, core_y_pos]);
            }
            push_pt(&mut contour, [x_tip_nx, core_y_pos]);
        }
        (None, Some(fz)) => {
            push_pt(&mut contour, [core_x_neg, y_tip_pz]);
            let (rw, rd) = side_relief(fz, core_w);
            if rw > 0.0 {
                let yb = y_bend_pz
                    .ok_or_else(|| "Interner Fehler: PosZ-Biegelinie fehlt".to_string())?;
                let y0 = (yb - 0.5 * rw).max(if ext_nx > 0.0 {
                    core_y_pos
                } else {
                    -f64::INFINITY
                });
                push_pt(&mut contour, [core_x_neg, yb + 0.5 * rw]);
                push_pt(&mut contour, [core_x_neg + rd, yb + 0.5 * rw]);
                push_pt(&mut contour, [core_x_neg + rd, y0]);
                push_pt(&mut contour, [core_x_neg, y0]);
            }
            if ext_nx > 0.0 {
                push_pt(&mut contour, [core_x_neg, core_y_pos]);
                push_pt(&mut contour, [bx_neg, core_y_pos]);
            }
        }
        (Some(fx), Some(fz)) => {
            push_pt(&mut contour, [core_x_neg, y_tip_pz]);
            if let Some((rx, ry, rw_x, rw_z)) = corner_relief(fx, fz) {
                push_pt(&mut contour, [core_x_neg, core_y_pos + rw_z]);
                push_pt(&mut contour, [core_x_neg + rx, core_y_pos + rw_z]);
                push_pt(&mut contour, [core_x_neg + rx, core_y_pos - ry]);
                push_pt(&mut contour, [core_x_neg - rw_x, core_y_pos - ry]);
                push_pt(&mut contour, [core_x_neg - rw_x, core_y_pos]);
            } else {
                push_pt(&mut contour, [core_x_neg, core_y_pos]);
            }
            push_pt(&mut contour, [x_tip_nx, core_y_pos]);
        }
    }

    // 4. Corner SW (-X, -Y): transition from NegX side -> NegZ side
    match (map.neg_x, map.neg_z) {
        (None, None) => {
            if ext_nx > 0.0 && ext_nz > 0.0 {
                push_pt(&mut contour, [bx_neg, core_y_neg]);
                push_pt(&mut contour, [core_x_neg, core_y_neg]);
                push_pt(&mut contour, [core_x_neg, by_neg]);
            } else {
                push_pt(&mut contour, [bx_neg, by_neg]);
            }
        }
        (Some(fx), None) => {
            push_pt(&mut contour, [x_tip_nx, core_y_neg]);
            let (rw, rd) = side_relief(fx, core_h);
            if rw > 0.0 {
                let xb = x_bend_nx
                    .ok_or_else(|| "Interner Fehler: NegX-Biegelinie fehlt".to_string())?;
                let x1 = (xb + 0.5 * rw).min(if ext_nz > 0.0 {
                    core_x_neg
                } else {
                    f64::INFINITY
                });
                push_pt(&mut contour, [xb - 0.5 * rw, core_y_neg]);
                push_pt(&mut contour, [xb - 0.5 * rw, core_y_neg + rd]);
                push_pt(&mut contour, [x1, core_y_neg + rd]);
                push_pt(&mut contour, [x1, core_y_neg]);
            }
            if ext_nz > 0.0 {
                push_pt(&mut contour, [core_x_neg, core_y_neg]);
                push_pt(&mut contour, [core_x_neg, by_neg]);
            }
        }
        (None, Some(fz)) => {
            if ext_nx > 0.0 {
                push_pt(&mut contour, [bx_neg, core_y_neg]);
                push_pt(&mut contour, [core_x_neg, core_y_neg]);
            }
            let (rw, rd) = side_relief(fz, core_w);
            if rw > 0.0 {
                let yb = y_bend_nz
                    .ok_or_else(|| "Interner Fehler: NegZ-Biegelinie fehlt".to_string())?;
                let y1 = (yb + 0.5 * rw).min(if ext_nx > 0.0 {
                    core_y_neg
                } else {
                    f64::INFINITY
                });
                push_pt(&mut contour, [core_x_neg, y1]);
                push_pt(&mut contour, [core_x_neg + rd, y1]);
                push_pt(&mut contour, [core_x_neg + rd, yb - 0.5 * rw]);
                push_pt(&mut contour, [core_x_neg, yb - 0.5 * rw]);
            }
            push_pt(&mut contour, [core_x_neg, y_tip_nz]);
        }
        (Some(fx), Some(fz)) => {
            push_pt(&mut contour, [x_tip_nx, core_y_neg]);
            if let Some((rx, ry, rw_x, rw_z)) = corner_relief(fx, fz) {
                push_pt(&mut contour, [core_x_neg - rw_x, core_y_neg]);
                push_pt(&mut contour, [core_x_neg - rw_x, core_y_neg + ry]);
                push_pt(&mut contour, [core_x_neg + rx, core_y_neg + ry]);
                push_pt(&mut contour, [core_x_neg + rx, core_y_neg - rw_z]);
                push_pt(&mut contour, [core_x_neg, core_y_neg - rw_z]);
            } else {
                push_pt(&mut contour, [core_x_neg, core_y_neg]);
            }
            push_pt(&mut contour, [core_x_neg, y_tip_nz]);
        }
    }

    // Remove redundant closing duplicate if first == last.
    if contour.len() > 2 {
        let first = contour[0];
        let last = contour[contour.len() - 1];
        if (first[0] - last[0]).hypot(first[1] - last[1]) <= 1e-7 {
            contour.pop();
        }
    }

    // Build press-brake bend lines cleanly clipped to core span & side relief roots.
    let mut bend_lines = Vec::with_capacity(part.flanges.len());
    let make_label = |rf: &ResolvedFlange| -> String {
        format!(
            "BIEGEN {} {:.1} deg R={:.1}",
            rf.direction.dxf_keyword(),
            rf.angle_deg,
            rf.inner_radius_mm
        )
    };

    if let Some(fx) = map.pos_x {
        let xb = x_bend_px.ok_or_else(|| "Interner Fehler: PosX-Biegelinie fehlt".to_string())?;
        let (_, rd_bot) = if map.neg_z.is_none() {
            side_relief(fx, core_h)
        } else {
            (0.0, 0.0)
        };
        let (_, rd_top) = if map.pos_z.is_none() {
            side_relief(fx, core_h)
        } else {
            (0.0, 0.0)
        };
        bend_lines.push(BendLine2D {
            start: [xb, core_y_neg + rd_bot],
            end: [xb, core_y_pos - rd_top],
            angle_deg: fx.angle_deg,
            inner_radius_mm: fx.inner_radius_mm,
            direction: fx.direction,
            bend_allowance_mm: fx.ba_mm,
            bend_deduction_mm: fx.bd_mm,
            label: make_label(&fx),
        });
    }
    if let Some(fx) = map.neg_x {
        let xb = x_bend_nx.ok_or_else(|| "Interner Fehler: NegX-Biegelinie fehlt".to_string())?;
        let (_, rd_bot) = if map.neg_z.is_none() {
            side_relief(fx, core_h)
        } else {
            (0.0, 0.0)
        };
        let (_, rd_top) = if map.pos_z.is_none() {
            side_relief(fx, core_h)
        } else {
            (0.0, 0.0)
        };
        bend_lines.push(BendLine2D {
            start: [xb, core_y_neg + rd_bot],
            end: [xb, core_y_pos - rd_top],
            angle_deg: fx.angle_deg,
            inner_radius_mm: fx.inner_radius_mm,
            direction: fx.direction,
            bend_allowance_mm: fx.ba_mm,
            bend_deduction_mm: fx.bd_mm,
            label: make_label(&fx),
        });
    }
    if let Some(fz) = map.pos_z {
        let yb = y_bend_pz.ok_or_else(|| "Interner Fehler: PosZ-Biegelinie fehlt".to_string())?;
        let (_, rd_left) = if map.neg_x.is_none() {
            side_relief(fz, core_w)
        } else {
            (0.0, 0.0)
        };
        let (_, rd_right) = if map.pos_x.is_none() {
            side_relief(fz, core_w)
        } else {
            (0.0, 0.0)
        };
        bend_lines.push(BendLine2D {
            start: [core_x_neg + rd_left, yb],
            end: [core_x_pos - rd_right, yb],
            angle_deg: fz.angle_deg,
            inner_radius_mm: fz.inner_radius_mm,
            direction: fz.direction,
            bend_allowance_mm: fz.ba_mm,
            bend_deduction_mm: fz.bd_mm,
            label: make_label(&fz),
        });
    }
    if let Some(fz) = map.neg_z {
        let yb = y_bend_nz.ok_or_else(|| "Interner Fehler: NegZ-Biegelinie fehlt".to_string())?;
        let (_, rd_left) = if map.neg_x.is_none() {
            side_relief(fz, core_w)
        } else {
            (0.0, 0.0)
        };
        let (_, rd_right) = if map.pos_x.is_none() {
            side_relief(fz, core_w)
        } else {
            (0.0, 0.0)
        };
        bend_lines.push(BendLine2D {
            start: [core_x_neg + rd_left, yb],
            end: [core_x_pos - rd_right, yb],
            angle_deg: fz.angle_deg,
            inner_radius_mm: fz.inner_radius_mm,
            direction: fz.direction,
            bend_allowance_mm: fz.ba_mm,
            bend_deduction_mm: fz.bd_mm,
            label: make_label(&fz),
        });
    }

    // Emit DIN 6935 press-brake bend lines for Hems (180 deg Umschlag) & Jogs (double bend Abkroepfung),
    // clipped strictly to the base core span `[core_x_neg..core_x_pos]` / `[core_y_neg..core_y_pos]`
    // so bend lines never protrude into empty space past adjacent flange reliefs!
    for hem in &part.hems {
        let r_hem = 0.5 * effective_hem_gap_mm(hem.gap_mm, p_sm.thickness_mm);
        let ba = PI * (r_hem + p_sm.k_factor * p_sm.thickness_mm);
        let (start, end) = match hem.edge {
            FlangeEdge::PosX => ([hx, core_y_neg], [hx, core_y_pos]),
            FlangeEdge::NegX => ([-hx, core_y_neg], [-hx, core_y_pos]),
            FlangeEdge::PosZ => ([core_x_neg, hy], [core_x_pos, hy]),
            FlangeEdge::NegZ => ([core_x_neg, -hy], [core_x_pos, -hy]),
        };
        bend_lines.push(BendLine2D {
            start,
            end,
            angle_deg: 180.0,
            inner_radius_mm: r_hem,
            direction: hem.direction,
            bend_allowance_mm: ba,
            bend_deduction_mm: 0.0,
            label: format!(
                "UMSCHLAG {} 180.0 deg L={:.1}",
                hem.direction.dxf_keyword(),
                hem.leg_length_mm
            ),
        });
    }
    for jog in &part.jogs {
        let ba = bend_allowance_mm(
            jog.angle_deg,
            p_sm.bend_radius_mm,
            p_sm.thickness_mm,
            p_sm.k_factor,
        );
        let bd = bend_deduction_mm(
            jog.angle_deg,
            p_sm.bend_radius_mm,
            p_sm.thickness_mm,
            p_sm.k_factor,
        );
        let slant = jog.offset_mm / jog.angle_deg.clamp(20.0, 89.0).to_radians().sin();
        let step_2 = (slant - bd).max(0.5);
        let opp_dir = match jog.direction {
            BendDirection::Up => BendDirection::Down,
            BendDirection::Down => BendDirection::Up,
        };
        let (s1, e1, s2, e2) = match jog.edge {
            FlangeEdge::PosX => (
                [hx, core_y_neg],
                [hx, core_y_pos],
                [hx + step_2, core_y_neg],
                [hx + step_2, core_y_pos],
            ),
            FlangeEdge::NegX => (
                [-hx, core_y_neg],
                [-hx, core_y_pos],
                [-hx - step_2, core_y_neg],
                [-hx - step_2, core_y_pos],
            ),
            FlangeEdge::PosZ => (
                [core_x_neg, hy],
                [core_x_pos, hy],
                [core_x_neg, hy + step_2],
                [core_x_pos, hy + step_2],
            ),
            FlangeEdge::NegZ => (
                [core_x_neg, -hy],
                [core_x_pos, -hy],
                [core_x_neg, -hy - step_2],
                [core_x_pos, -hy - step_2],
            ),
        };
        bend_lines.push(BendLine2D {
            start: s1,
            end: e1,
            angle_deg: jog.angle_deg,
            inner_radius_mm: p_sm.bend_radius_mm,
            direction: jog.direction,
            bend_allowance_mm: ba,
            bend_deduction_mm: bd,
            label: format!(
                "KROEPFUNG 1 {} {:.1} deg H={:.1}",
                jog.direction.dxf_keyword(),
                jog.angle_deg,
                jog.offset_mm
            ),
        });
        bend_lines.push(BendLine2D {
            start: s2,
            end: e2,
            angle_deg: jog.angle_deg,
            inner_radius_mm: p_sm.bend_radius_mm,
            direction: opp_dir,
            bend_allowance_mm: ba,
            bend_deduction_mm: bd,
            label: format!(
                "KROEPFUNG 2 {} {:.1} deg H={:.1}",
                opp_dir.dxf_keyword(),
                jog.angle_deg,
                jog.offset_mm
            ),
        });
    }

    let holes: Vec<FlatHole2D> = part
        .holes
        .iter()
        .map(|h| FlatHole2D {
            x_mm: h.x_mm,
            y_mm: h.z_mm,
            diameter_mm: h.diameter_mm,
        })
        .collect();

    let (min_x, min_y, max_x, max_y) = flat_pattern_bounds(&contour);
    let flat_width_mm = (max_x - min_x).max(0.0);
    let flat_height_mm = (max_y - min_y).max(0.0);

    let outer_area = polygon_area_mm2(&contour);
    let holes_area: f64 = holes
        .iter()
        .map(|h| {
            let r = 0.5 * h.diameter_mm;
            PI * r * r
        })
        .sum();
    let blank_area_mm2 = (outer_area - holes_area).max(0.0);

    Ok(FlatPattern2D {
        outer_contour: contour,
        holes,
        bend_lines,
        flat_width_mm,
        flat_height_mm,
        blank_area_mm2,
    })
}

fn flat_pattern_bounds(contour: &[[f64; 2]]) -> (f64, f64, f64, f64) {
    if contour.is_empty() {
        return (0.0, 0.0, 0.0, 0.0);
    }
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    for p in contour {
        if p[0] < min_x {
            min_x = p[0];
        }
        if p[0] > max_x {
            max_x = p[0];
        }
        if p[1] < min_y {
            min_y = p[1];
        }
        if p[1] > max_y {
            max_y = p[1];
        }
    }
    (min_x, min_y, max_x, max_y)
}

/// Sanitizes engineering text to clean printable ASCII for R12 / AC1009 DXF compatibility.
fn sanitize_dxf_ascii(input: &str) -> String {
    let mut out = String::with_capacity(input.len() + 8);
    for ch in input.chars() {
        match ch {
            'ä' => out.push_str("ae"),
            'ö' => out.push_str("oe"),
            'ü' => out.push_str("ue"),
            'Ä' => out.push_str("AE"),
            'Ö' => out.push_str("OE"),
            'Ü' => out.push_str("UE"),
            'ß' => out.push_str("ss"),
            '°' => out.push_str(" deg"),
            'Ø' | 'ø' => out.push_str("D="),
            c if c.is_ascii() && !c.is_ascii_control() => out.push(c),
            _ => out.push(' '),
        }
    }
    out
}

fn escape_svg_xml(input: &str) -> String {
    let mut out = String::with_capacity(input.len() + 8);
    for ch in input.chars() {
        match ch {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '"' => out.push_str("&quot;"),
            '\'' => out.push_str("&apos;"),
            c => out.push(c),
        }
    }
    out
}

/// Exports a [`FlatPattern2D`] as an industrial Laser-DXF (R12 / `AC1009` ASCII, millimeters)
/// with dedicated CNC/press-brake layers:
/// `CUT_OUTER`, `CUT_HOLES`, `BEND_UP`, `BEND_DOWN`, and `BEND_TEXT`.
pub fn export_flat_pattern_dxf(fp: &FlatPattern2D) -> String {
    let (min_x, min_y, max_x, max_y) = flat_pattern_bounds(&fp.outer_contour);
    let width = (max_x - min_x).max(0.0);
    let height = (max_y - min_y).max(0.0);

    let mut dxf = String::with_capacity(16 * 1024);

    // HEADER section (AC1009 / millimeters / extents)
    let _ = write!(
        dxf,
        "0\nSECTION\n2\nHEADER\n\
         9\n$ACADVER\n1\nAC1009\n\
         9\n$INSUNITS\n70\n4\n\
         9\n$EXTMIN\n10\n0.000\n20\n0.000\n30\n0.000\n\
         9\n$EXTMAX\n10\n{width:.3}\n20\n{height:.3}\n30\n0.000\n\
         0\nENDSEC\n"
    );

    // TABLES section: standard ISO linetypes + 5 dedicated laser/bending layers
    dxf.push_str(
        "0\nSECTION\n2\nTABLES\n\
         0\nTABLE\n2\nLTYPE\n70\n3\n\
         0\nLTYPE\n2\nCONTINUOUS\n70\n0\n3\nSolid line\n72\n65\n73\n0\n40\n0.0\n\
         0\nLTYPE\n2\nDASHED\n70\n0\n3\nDashed __ __ __\n72\n65\n73\n2\n40\n4.5\n49\n3.0\n49\n-1.5\n\
         0\nLTYPE\n2\nDASHDOT\n70\n0\n3\nDash dot __ . __\n72\n65\n73\n4\n40\n7.0\n49\n4.0\n49\n-1.2\n49\n0.6\n49\n-1.2\n\
         0\nENDTAB\n\
         0\nTABLE\n2\nLAYER\n70\n5\n\
         0\nLAYER\n2\nCUT_OUTER\n70\n0\n62\n7\n6\nCONTINUOUS\n\
         0\nLAYER\n2\nCUT_HOLES\n70\n0\n62\n5\n6\nCONTINUOUS\n\
         0\nLAYER\n2\nBEND_UP\n70\n0\n62\n1\n6\nDASHED\n\
         0\nLAYER\n2\nBEND_DOWN\n70\n0\n62\n3\n6\nDASHDOT\n\
         0\nLAYER\n2\nBEND_TEXT\n70\n0\n62\n2\n6\nCONTINUOUS\n\
         0\nENDTAB\n\
         0\nENDSEC\n",
    );

    // ENTITIES section shifted into positive CNC quadrant [0..width] x [0..height]
    dxf.push_str("0\nSECTION\n2\nENTITIES\n");

    let n = fp.outer_contour.len();
    for i in 0..n {
        let a = fp.outer_contour[i];
        let b = fp.outer_contour[(i + 1) % n];
        if (a[0] - b[0]).hypot(a[1] - b[1]) <= 1e-6 {
            continue;
        }
        let x0 = a[0] - min_x;
        let y0 = a[1] - min_y;
        let x1 = b[0] - min_x;
        let y1 = b[1] - min_y;
        let _ = write!(
            dxf,
            "0\nLINE\n8\nCUT_OUTER\n6\nCONTINUOUS\n62\n7\n\
             10\n{x0:.4}\n20\n{y0:.4}\n30\n0.0\n\
             11\n{x1:.4}\n21\n{y1:.4}\n31\n0.0\n"
        );
    }

    for hole in &fp.holes {
        let cx = hole.x_mm - min_x;
        let cy = hole.y_mm - min_y;
        let r = 0.5 * hole.diameter_mm;
        let _ = write!(
            dxf,
            "0\nCIRCLE\n8\nCUT_HOLES\n6\nCONTINUOUS\n62\n5\n\
             10\n{cx:.4}\n20\n{cy:.4}\n30\n0.0\n40\n{r:.4}\n"
        );
    }

    let text_height = (width.min(height) * 0.045).clamp(2.2, 5.0);
    for bend in &fp.bend_lines {
        let x0 = bend.start[0] - min_x;
        let y0 = bend.start[1] - min_y;
        let x1 = bend.end[0] - min_x;
        let y1 = bend.end[1] - min_y;
        let (layer, ltype, color) = match bend.direction {
            BendDirection::Up => ("BEND_UP", "DASHED", 1_u8),
            BendDirection::Down => ("BEND_DOWN", "DASHDOT", 3_u8),
        };
        let _ = write!(
            dxf,
            "0\nLINE\n8\n{layer}\n6\n{ltype}\n62\n{color}\n\
             10\n{x0:.4}\n20\n{y0:.4}\n30\n0.0\n\
             11\n{x1:.4}\n21\n{y1:.4}\n31\n0.0\n"
        );

        let mx = 0.5 * (x0 + x1);
        let my = 0.5 * (y0 + y1);
        let is_vertical = (y1 - y0).abs() > (x1 - x0).abs();
        let (tx, ty, rot_deg) = if is_vertical {
            (mx + text_height * 0.8, my, 90.0)
        } else {
            (mx, my + text_height * 0.8, 0.0)
        };
        let label_ascii = sanitize_dxf_ascii(&bend.label);
        let _ = write!(
            dxf,
            "0\nTEXT\n8\nBEND_TEXT\n62\n2\n\
             10\n{tx:.4}\n20\n{ty:.4}\n30\n0.0\n\
             40\n{text_height:.2}\n50\n{rot_deg:.1}\n1\n{label_ascii}\n"
        );
    }

    dxf.push_str("0\nENDSEC\n0\nEOF\n");
    dxf
}

/// Exports a [`FlatPattern2D`] as a crisp technical SVG preview showing the solid black outer cut
/// contour, blue laser holes, red/green dashed bend lines, bend annotations, overall dimensions,
/// and an engineering summary bar.
pub fn export_flat_pattern_svg(fp: &FlatPattern2D) -> String {
    let (min_x, min_y, max_x, max_y) = flat_pattern_bounds(&fp.outer_contour);
    let geom_w = (max_x - min_x).max(1.0);
    let geom_h = (max_y - min_y).max(1.0);

    let canvas_w = 840.0_f64;
    let canvas_h = 560.0_f64;
    let header_h = 44.0_f64;
    let footer_h = 56.0_f64;
    let pad = 64.0_f64;

    let draw_w = canvas_w - 2.0 * pad;
    let draw_h = canvas_h - header_h - footer_h - 2.0 * pad;
    let scale = (draw_w / geom_w).min(draw_h / geom_h);

    let scaled_w = geom_w * scale;
    let scaled_h = geom_h * scale;
    let offset_x = pad + 0.5 * (draw_w - scaled_w);
    let offset_y = header_h + pad + 0.5 * (draw_h - scaled_h);

    // Map flat-pattern mm (Y-up) into SVG px (Y-down).
    let to_svg = |x: f64, y: f64| -> (f64, f64) {
        let sx = offset_x + (x - min_x) * scale;
        let sy = offset_y + (max_y - y) * scale;
        (sx, sy)
    };

    let mut svg = String::with_capacity(8 * 1024);
    let _ = write!(
        svg,
        r##"<?xml version="1.0" encoding="UTF-8"?>
<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {canvas_w:.0} {canvas_h:.0}" width="{canvas_w:.0}" height="{canvas_h:.0}" font-family="DejaVu Sans, Arial, Helvetica, sans-serif">
  <rect x="0" y="0" width="{canvas_w:.0}" height="{canvas_h:.0}" fill="#ffffff" stroke="#cbd5e1" stroke-width="1.5"/>
  <rect x="0" y="0" width="{canvas_w:.0}" height="{header_h:.0}" fill="#0f172a"/>
  <text x="18" y="28" fill="#f8fafc" font-size="15" font-weight="bold">Hainbuch CAD — Blechabwicklung / Flat Pattern (DIN 6935)</text>
"##
    );

    // Outer cut contour polygon (solid black stroke, light steel fill)
    if fp.outer_contour.len() >= 3 {
        let mut pts_attr = String::with_capacity(fp.outer_contour.len() * 18);
        for (i, p) in fp.outer_contour.iter().enumerate() {
            let (sx, sy) = to_svg(p[0], p[1]);
            if i > 0 {
                pts_attr.push(' ');
            }
            let _ = write!(pts_attr, "{sx:.2},{sy:.2}");
        }
        let _ = writeln!(
            svg,
            r##"  <g id="cut-outer">
    <polygon points="{pts_attr}" fill="#f1f5f9" stroke="#111111" stroke-width="2.0" stroke-linejoin="miter"/>
  </g>"##
        );
    }

    // Blue laser-cut holes with center crosshairs
    if !fp.holes.is_empty() {
        svg.push_str("  <g id=\"cut-holes\">\n");
        for hole in &fp.holes {
            let (cx, cy) = to_svg(hole.x_mm, hole.y_mm);
            let r_px = (0.5 * hole.diameter_mm * scale).max(1.5);
            let cross = r_px + 3.0;
            let _ = writeln!(
                svg,
                r##"    <circle cx="{cx:.2}" cy="{cy:.2}" r="{r_px:.2}" fill="#ffffff" stroke="#1d4ed8" stroke-width="1.6"/>"##
            );
            let _ = writeln!(
                svg,
                r##"    <line x1="{:.2}" y1="{cy:.2}" x2="{:.2}" y2="{cy:.2}" stroke="#60a5fa" stroke-width="0.8"/>"##,
                cx - cross,
                cx + cross
            );
            let _ = writeln!(
                svg,
                r##"    <line x1="{cx:.2}" y1="{:.2}" x2="{cx:.2}" y2="{:.2}" stroke="#60a5fa" stroke-width="0.8"/>"##,
                cy - cross,
                cy + cross
            );
        }
        svg.push_str("  </g>\n");
    }

    // Red (Up) / Green (Down) dashed bend lines + annotations
    if !fp.bend_lines.is_empty() {
        svg.push_str("  <g id=\"bend-lines\">\n");
        for bend in &fp.bend_lines {
            let (x0, y0) = to_svg(bend.start[0], bend.start[1]);
            let (x1, y1) = to_svg(bend.end[0], bend.end[1]);
            let (stroke, dash) = match bend.direction {
                BendDirection::Up => ("#dc2626", "7,4"),
                BendDirection::Down => ("#15803d", "7,3,2,3"),
            };
            let _ = writeln!(
                svg,
                r##"    <line x1="{x0:.2}" y1="{y0:.2}" x2="{x1:.2}" y2="{y1:.2}" stroke="{stroke}" stroke-width="1.7" stroke-dasharray="{dash}"/>"##
            );

            let mx = 0.5 * (x0 + x1);
            let my = 0.5 * (y0 + y1);
            let is_vertical = (y1 - y0).abs() > (x1 - x0).abs();
            let esc_label = escape_svg_xml(&bend.label);
            if is_vertical {
                let lx = mx - 6.0;
                let _ = writeln!(
                    svg,
                    r##"    <text x="{lx:.2}" y="{my:.2}" fill="{stroke}" font-size="10.5" font-weight="bold" text-anchor="middle" transform="rotate(-90 {lx:.2} {my:.2})">{esc_label}</text>"##
                );
            } else {
                let ly = my - 6.0;
                let _ = writeln!(
                    svg,
                    r##"    <text x="{mx:.2}" y="{ly:.2}" fill="{stroke}" font-size="10.5" font-weight="bold" text-anchor="middle">{esc_label}</text>"##
                );
            }
        }
        svg.push_str("  </g>\n");
    }

    // Overall flat blank dimensions (width at top, height at right)
    let dim_y = offset_y - 22.0;
    let dim_x = offset_x + scaled_w + 24.0;
    let _ = write!(
        svg,
        r##"  <g id="dimensions" stroke="#334155" stroke-width="1.0" fill="#0f172a" font-size="12">
    <line x1="{offset_x:.2}" y1="{dim_y:.2}" x2="{:.2}" y2="{dim_y:.2}"/>
    <line x1="{offset_x:.2}" y1="{:.2}" x2="{offset_x:.2}" y2="{:.2}"/>
    <line x1="{:.2}" y1="{:.2}" x2="{:.2}" y2="{:.2}"/>
    <text x="{:.2}" y="{:.2}" stroke="none" text-anchor="middle" font-weight="bold">{:.2} mm</text>
    <line x1="{dim_x:.2}" y1="{offset_y:.2}" x2="{dim_x:.2}" y2="{:.2}"/>
    <line x1="{:.2}" y1="{offset_y:.2}" x2="{:.2}" y2="{offset_y:.2}"/>
    <line x1="{:.2}" y1="{:.2}" x2="{:.2}" y2="{:.2}"/>
    <text x="{:.2}" y="{:.2}" stroke="none" text-anchor="middle" font-weight="bold" transform="rotate(90 {:.2} {:.2})">{:.2} mm</text>
  </g>
"##,
        offset_x + scaled_w,
        dim_y - 5.0,
        offset_y - 4.0,
        offset_x + scaled_w,
        dim_y - 5.0,
        offset_x + scaled_w,
        offset_y - 4.0,
        offset_x + 0.5 * scaled_w,
        dim_y - 6.0,
        fp.flat_width_mm,
        offset_y + scaled_h,
        offset_x + scaled_w + 4.0,
        dim_x + 5.0,
        offset_x + scaled_w + 4.0,
        offset_y + scaled_h,
        dim_x + 5.0,
        offset_y + scaled_h,
        dim_x + 14.0,
        offset_y + 0.5 * scaled_h,
        dim_x + 14.0,
        offset_y + 0.5 * scaled_h,
        fp.flat_height_mm,
    );

    // Summary & legend footer bar
    let footer_y = canvas_h - footer_h;
    let _ = write!(
        svg,
        r##"  <rect x="0" y="{footer_y:.0}" width="{canvas_w:.0}" height="{footer_h:.0}" fill="#f8fafc" stroke="#cbd5e1" stroke-width="1"/>
  <text x="18" y="{:.0}" fill="#0f172a" font-size="12" font-weight="bold">Zuschnitt: {:.2} x {:.2} mm  |  Nettoflaeche: {:.1} mm²  |  Biegungen: {}  |  Bohrungen: {}</text>
  <line x1="18" y1="{:.0}" x2="40" y2="{:.0}" stroke="#111111" stroke-width="2.0"/>
  <text x="46" y="{:.0}" fill="#334155" font-size="11">CUT_OUTER</text>
  <circle cx="136" cy="{:.0}" r="4.5" fill="#ffffff" stroke="#1d4ed8" stroke-width="1.6"/>
  <text x="147" y="{:.0}" fill="#334155" font-size="11">CUT_HOLES</text>
  <line x1="232" y1="{:.0}" x2="262" y2="{:.0}" stroke="#dc2626" stroke-width="1.8" stroke-dasharray="6,3"/>
  <text x="268" y="{:.0}" fill="#334155" font-size="11">BEND_UP (Hoch)</text>
  <line x1="382" y1="{:.0}" x2="412" y2="{:.0}" stroke="#15803d" stroke-width="1.8" stroke-dasharray="6,2,2,2"/>
  <text x="418" y="{:.0}" fill="#334155" font-size="11">BEND_DOWN (Runter)</text>
</svg>
"##,
        footer_y + 22.0,
        fp.flat_width_mm,
        fp.flat_height_mm,
        fp.blank_area_mm2,
        fp.bend_lines.len(),
        fp.holes.len(),
        footer_y + 40.0,
        footer_y + 40.0,
        footer_y + 44.0,
        footer_y + 40.0,
        footer_y + 44.0,
        footer_y + 40.0,
        footer_y + 40.0,
        footer_y + 44.0,
        footer_y + 40.0,
        footer_y + 40.0,
        footer_y + 44.0,
    );

    svg
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn din6935_bend_allowance_and_deduction_match_analytical_formulas() {
        let t = 2.0;
        let r = 2.0;
        let k = 0.44;

        // 90° bend analytical values:
        // BA = (pi/2) * (2.0 + 0.44 * 2.0) = (pi/2) * 2.88
        // OSSB = (2.0 + 2.0) * tan(45°) = 4.0
        // BD = 2 * 4.0 - BA
        let ba_90 = bend_allowance_mm(90.0, r, t, k);
        let ossb_90 = outside_setback_mm(90.0, r, t);
        let bd_90 = bend_deduction_mm(90.0, r, t, k);

        let expected_ba_90 = 0.5 * PI * (r + k * t);
        let expected_ossb_90 = r + t;
        let expected_bd_90 = 2.0 * expected_ossb_90 - expected_ba_90;

        assert!((ba_90 - expected_ba_90).abs() < 1e-12);
        assert!((ossb_90 - expected_ossb_90).abs() < 1e-12);
        assert!((bd_90 - expected_bd_90).abs() < 1e-12);

        // Acute (45°) and obtuse (135°) bend angles with non-default parameters
        let cases: [(f64, f64, f64, f64); 3] = [
            (45.0, 1.5, 1.5, 0.38),
            (60.0, 3.0, 2.5, 0.42),
            (135.0, 2.5, 3.0, 0.50),
        ];
        for (angle, radius, thick, kf) in cases {
            let theta = angle.to_radians();
            let exp_ba = theta * (radius + kf * thick);
            let exp_ossb = (radius + thick) * (0.5 * theta).tan();
            let exp_bd = 2.0 * exp_ossb - exp_ba;

            assert!((bend_allowance_mm(angle, radius, thick, kf) - exp_ba).abs() < 1e-12);
            assert!((outside_setback_mm(angle, radius, thick) - exp_ossb).abs() < 1e-12);
            assert!((bend_deduction_mm(angle, radius, thick, kf) - exp_bd).abs() < 1e-12);
        }
    }

    #[test]
    fn l_bracket_and_u_bracket_flat_pattern_exact_unfolded_length_and_3d_solid() {
        // 1. L-bracket: base_W = 80 mm, 1x 90° flange L = 30 mm
        let l_bracket = SheetMetalPart {
            name: "L-Winkel 80x50x2".to_string(),
            params: SheetMetalParams {
                thickness_mm: 2.0,
                bend_radius_mm: 2.0,
                k_factor: 0.44,
                relief_width_mm: 2.0,
                relief_depth_mm: 2.0,
            },
            base_width_mm: 80.0,
            base_depth_mm: 50.0,
            flanges: vec![EdgeFlangeSpec {
                edge: FlangeEdge::PosX,
                length_mm: 30.0,
                angle_deg: 90.0,
                direction: BendDirection::Up,
                bend_radius_mm: None,
                relief_width_mm: None,
                relief_depth_mm: None,
            }],
            hems: vec![],
            jogs: vec![],
            holes: vec![],
        };

        let fp_l = compute_flat_pattern(&l_bracket).expect("L-bracket flat pattern");
        let bd_90 = bend_deduction_mm(90.0, 2.0, 2.0, 0.44);
        let expected_l_flat = 80.0 + 30.0 - bd_90;
        assert!(
            (fp_l.flat_width_mm - expected_l_flat).abs() < 1e-4,
            "L-bracket flat width {} != expected {}",
            fp_l.flat_width_mm,
            expected_l_flat
        );
        assert!((fp_l.flat_height_mm - 50.0).abs() < 1e-4);
        assert_eq!(fp_l.bend_lines.len(), 1);
        assert!(fp_l.outer_contour.len() >= 4);
        assert!(fp_l.blank_area_mm2 > 0.0);

        let solid_l = build_bent_3d_solid(&l_bracket).expect("L-bracket 3D solid");
        let audit_l = solid_l.validate_geometry_report();
        let mass_l = solid_l.mass_properties();
        assert!(audit_l.is_valid, "L-bracket solid must be OCCT-valid");
        assert!(mass_l.volume_mm3 > 0.0);
        // Outer X extent must equal base_width_mm (80 mm) and Y height must equal flange length (30 mm).
        assert!(((mass_l.bbox_max[0] - mass_l.bbox_min[0]) - 80.0).abs() < 0.05);
        assert!(((mass_l.bbox_max[1] - mass_l.bbox_min[1]) - 30.0).abs() < 0.05);
        assert!(((mass_l.bbox_max[2] - mass_l.bbox_min[2]) - 50.0).abs() < 0.05);

        // 2. U-bracket sample (100x60x2 mm with 2x 90° flanges + 4x Ø6.5 mm holes)
        let u_bracket = SheetMetalPart::sample_bracket();
        let fp_u = compute_flat_pattern(&u_bracket).expect("U-bracket flat pattern");
        let expected_u_flat = 100.0 + 30.0 + 30.0 - 2.0 * bd_90;
        assert!(
            (fp_u.flat_width_mm - expected_u_flat).abs() < 1e-4,
            "U-bracket flat width {} != expected {}",
            fp_u.flat_width_mm,
            expected_u_flat
        );
        assert!((fp_u.flat_height_mm - 60.0).abs() < 1e-4);
        assert_eq!(fp_u.bend_lines.len(), 2);
        assert_eq!(fp_u.holes.len(), 4);
        assert!(fp_u.blank_area_mm2 > 0.0);

        let solid_u = build_bent_3d_solid(&u_bracket).expect("U-bracket 3D solid");
        let audit_u = solid_u.validate_geometry_report();
        let mass_u = solid_u.mass_properties();
        assert!(audit_u.is_valid, "U-bracket solid must be OCCT-valid");
        assert!(mass_u.volume_mm3 > 0.0);
        assert!(((mass_u.bbox_max[0] - mass_u.bbox_min[0]) - 100.0).abs() < 0.05);
        assert!(((mass_u.bbox_max[1] - mass_u.bbox_min[1]) - 30.0).abs() < 0.05);
        assert!(((mass_u.bbox_max[2] - mass_u.bbox_min[2]) - 60.0).abs() < 0.05);

        // Compare volume against identical U-bracket without holes to confirm exact laser-hole cuts.
        let mut u_no_holes = u_bracket.clone();
        u_no_holes.holes.clear();
        let solid_u_no_holes = build_bent_3d_solid(&u_no_holes).expect("U-bracket without holes");
        let expected_holes_vol = 4.0 * PI * 3.25_f64.powi(2) * 2.0;
        let actual_cut_vol = solid_u_no_holes.mass_properties().volume_mm3 - mass_u.volume_mm3;
        assert!(
            (actual_cut_vol - expected_holes_vol).abs() < 0.5,
            "Cut hole volume {actual_cut_vol:.3} != expected {expected_holes_vol:.3}"
        );

        // 3. 4-flange tray with corner relief notches, mixed Up/Down, and non-90° angle
        let tray = SheetMetalPart {
            name: "Blechwanne 120x80x2".to_string(),
            params: SheetMetalParams::default(),
            base_width_mm: 120.0,
            base_depth_mm: 80.0,
            flanges: vec![
                EdgeFlangeSpec {
                    edge: FlangeEdge::PosX,
                    length_mm: 25.0,
                    angle_deg: 90.0,
                    direction: BendDirection::Up,
                    bend_radius_mm: None,
                    relief_width_mm: None,
                    relief_depth_mm: None,
                },
                EdgeFlangeSpec {
                    edge: FlangeEdge::NegX,
                    length_mm: 25.0,
                    angle_deg: 60.0,
                    direction: BendDirection::Down,
                    bend_radius_mm: Some(3.0),
                    relief_width_mm: None,
                    relief_depth_mm: None,
                },
                EdgeFlangeSpec {
                    edge: FlangeEdge::PosZ,
                    length_mm: 20.0,
                    angle_deg: 90.0,
                    direction: BendDirection::Up,
                    bend_radius_mm: None,
                    relief_width_mm: None,
                    relief_depth_mm: None,
                },
                EdgeFlangeSpec {
                    edge: FlangeEdge::NegZ,
                    length_mm: 20.0,
                    angle_deg: 120.0,
                    direction: BendDirection::Up,
                    bend_radius_mm: None,
                    relief_width_mm: None,
                    relief_depth_mm: None,
                },
            ],
            hems: vec![],
            jogs: vec![],
            holes: vec![SheetHoleSpec {
                x_mm: 0.0,
                z_mm: 0.0,
                diameter_mm: 10.0,
            }],
        };
        let fp_tray = compute_flat_pattern(&tray).expect("Tray flat pattern");
        assert_eq!(fp_tray.bend_lines.len(), 4);
        assert!(
            fp_tray.outer_contour.len() >= 20,
            "Corner relief notches present"
        );
        let solid_tray = build_bent_3d_solid(&tray).expect("Tray 3D solid");
        let audit_tray = solid_tray.validate_geometry_report();
        assert!(audit_tray.is_valid);
        assert!(audit_tray.volume_mm3 > 0.0);
    }

    #[test]
    fn flat_pattern_dxf_and_svg_exports_contain_cut_and_bend_layers() {
        let mut part = SheetMetalPart::sample_bracket();
        // Make one flange BendDirection::Down so both BEND_UP and BEND_DOWN layers are emitted.
        part.flanges[1].direction = BendDirection::Down;
        let fp = compute_flat_pattern(&part).expect("Flat pattern");

        let dxf = export_flat_pattern_dxf(&fp);
        assert!(dxf.contains("AC1009"), "DXF must declare AC1009 header");
        assert!(dxf.contains("TABLES"), "DXF must contain TABLES section");
        assert!(
            dxf.contains("ENTITIES"),
            "DXF must contain ENTITIES section"
        );
        assert!(
            dxf.trim_end().ends_with("EOF"),
            "DXF must terminate with EOF"
        );
        assert!(
            dxf.contains("CUT_OUTER"),
            "DXF must contain CUT_OUTER layer"
        );
        assert!(
            dxf.contains("CUT_HOLES"),
            "DXF must contain CUT_HOLES layer"
        );
        assert!(dxf.contains("BEND_UP"), "DXF must contain BEND_UP layer");
        assert!(
            dxf.contains("BEND_DOWN"),
            "DXF must contain BEND_DOWN layer"
        );
        assert!(
            dxf.contains("BEND_TEXT"),
            "DXF must contain BEND_TEXT layer"
        );
        assert!(dxf.contains("\nLINE\n"), "DXF must emit LINE entities");
        assert!(dxf.contains("\nCIRCLE\n"), "DXF must emit CIRCLE entities");
        assert!(dxf.contains("\nTEXT\n"), "DXF must emit TEXT entities");
        assert!(
            dxf.contains("BIEGEN HOCH 90.0 deg R=2.0"),
            "DXF must include clean ASCII upward bend label"
        );
        assert!(
            dxf.contains("BIEGEN RUNTER 90.0 deg R=2.0"),
            "DXF must include clean ASCII downward bend label"
        );
        assert!(dxf.is_ascii(), "R12/AC1009 DXF output must be pure ASCII");

        let svg = export_flat_pattern_svg(&fp);
        assert!(svg.contains("<svg"), "SVG must start with <svg");
        assert!(svg.contains("</svg>"), "SVG must close with </svg>");
        assert!(svg.contains("<polygon"), "SVG must draw outer cut polygon");
        assert!(svg.contains("<circle"), "SVG must draw laser-cut holes");
        assert!(
            svg.contains("stroke-dasharray"),
            "SVG must draw dashed bend lines"
        );
        assert!(
            svg.contains("#dc2626"),
            "SVG must color BendDirection::Up red"
        );
        assert!(
            svg.contains("#15803d"),
            "SVG must color BendDirection::Down green"
        );
        assert!(svg.contains("#1d4ed8"), "SVG must color holes blue");
        assert!(
            svg.contains("BIEGEN HOCH 90.0 deg R=2.0"),
            "SVG must display bend label"
        );
        assert!(svg.contains("Zuschnitt:"), "SVG must include summary bar");
    }

    #[test]
    fn sheet_metal_validation_rejects_invalid_k_factor_angles_and_duplicate_edges() {
        let valid = SheetMetalPart::sample_bracket();
        assert!(validate_sheet_metal_part(&valid).is_ok());

        // Serde JSON round-trip check
        let json = serde_json::to_string(&valid).expect("serialize SheetMetalPart");
        let parsed: SheetMetalPart =
            serde_json::from_str(&json).expect("deserialize SheetMetalPart");
        assert_eq!(valid, parsed);

        // German edge labels check
        for edge in FlangeEdge::ALL {
            assert!(!edge.label_de().is_empty());
        }

        // Invalid K-factors (below 0.05, above 0.95, NaN)
        for bad_k in [0.01, 0.049, 0.96, 1.2, f64::NAN] {
            let mut p = valid.clone();
            p.params.k_factor = bad_k;
            assert!(
                validate_sheet_metal_part(&p).is_err(),
                "K-factor {bad_k} should be rejected"
            );
        }

        // Invalid bend angles (below 10°, above 170°, NaN)
        for bad_angle in [0.0, 9.5, 170.5, 180.0, -45.0, f64::NAN] {
            let mut p = valid.clone();
            p.flanges[0].angle_deg = bad_angle;
            assert!(
                validate_sheet_metal_part(&p).is_err(),
                "Angle {bad_angle} should be rejected"
            );
        }

        // Duplicate FlangeEdge
        let mut dup = valid.clone();
        dup.flanges[1].edge = FlangeEdge::PosX;
        assert!(
            validate_sheet_metal_part(&dup).is_err(),
            "Duplicate edge flange should be rejected"
        );

        // Non-positive thickness, bend radius, base dimensions, hole diameter
        let mut bad_t = valid.clone();
        bad_t.params.thickness_mm = 0.0;
        assert!(validate_sheet_metal_part(&bad_t).is_err());

        let mut bad_r = valid.clone();
        bad_r.params.bend_radius_mm = -1.0;
        assert!(validate_sheet_metal_part(&bad_r).is_err());

        let mut bad_w = valid.clone();
        bad_w.base_width_mm = f64::INFINITY;
        assert!(validate_sheet_metal_part(&bad_w).is_err());

        let mut bad_hole = valid.clone();
        bad_hole.holes[0].x_mm = 48.0; // encroaches into PosX bend zone
        assert!(validate_sheet_metal_part(&bad_hole).is_err());

        let mut bad_relief = valid.clone();
        bad_relief.params.relief_depth_mm = -0.5;
        assert!(validate_sheet_metal_part(&bad_relief).is_err());

        // Flange shorter than outside setback OSSB
        let mut short_flange = valid.clone();
        short_flange.flanges[0].length_mm = 2.0; // OSSB at 90° is 4.0 mm
        assert!(validate_sheet_metal_part(&short_flange).is_err());
    }

    #[test]
    fn all_sixteen_flange_edge_combinations_unfold_ccw_with_exact_bounds() {
        let base_w = 100.0;
        let base_d = 70.0;
        let flange_len = 25.0;
        let bd = bend_deduction_mm(90.0, 2.0, 2.0, 0.44);

        for relief in [2.0, 0.0] {
            for mask in 0_u8..16 {
                let mut flanges = Vec::new();
                for (bit, &edge) in FlangeEdge::ALL.iter().enumerate() {
                    if (mask & (1 << bit)) != 0 {
                        flanges.push(EdgeFlangeSpec {
                            edge,
                            length_mm: flange_len,
                            angle_deg: 90.0,
                            direction: if bit % 2 == 0 {
                                BendDirection::Up
                            } else {
                                BendDirection::Down
                            },
                            bend_radius_mm: None,
                            relief_width_mm: None,
                            relief_depth_mm: None,
                        });
                    }
                }
                let part = SheetMetalPart {
                    name: format!("Kombination-{mask}"),
                    params: SheetMetalParams {
                        relief_width_mm: relief,
                        relief_depth_mm: relief,
                        ..SheetMetalParams::default()
                    },
                    base_width_mm: base_w,
                    base_depth_mm: base_d,
                    flanges,
                    hems: vec![],
                    jogs: vec![],
                    holes: vec![],
                };
                let fp = compute_flat_pattern(&part).expect("valid flat pattern");

                let nx_count = ((mask & 1) != 0) as u32 + ((mask & 2) != 0) as u32;
                let nz_count = ((mask & 4) != 0) as u32 + ((mask & 8) != 0) as u32;
                let exp_w = base_w + f64::from(nx_count) * (flange_len - bd);
                let exp_h = base_d + f64::from(nz_count) * (flange_len - bd);

                assert!(
                    (fp.flat_width_mm - exp_w).abs() < 1e-6,
                    "mask={mask} relief={relief}: width {} != {exp_w}",
                    fp.flat_width_mm
                );
                assert!(
                    (fp.flat_height_mm - exp_h).abs() < 1e-6,
                    "mask={mask} relief={relief}: height {} != {exp_h}",
                    fp.flat_height_mm
                );

                // Signed area must be strictly positive (CCW winding).
                let mut signed_area2 = 0.0;
                let n = fp.outer_contour.len();
                for i in 0..n {
                    let a = fp.outer_contour[i];
                    let b = fp.outer_contour[(i + 1) % n];
                    signed_area2 += a[0] * b[1] - b[0] * a[1];
                }
                assert!(
                    signed_area2 > 0.0,
                    "mask={mask} relief={relief}: contour must be CCW (signed_area2={signed_area2})"
                );
            }
        }

        // Verify BendDirection::Down 3D bounding box extends downward from y = t to y = t - L.
        let down_part = SheetMetalPart {
            name: "L-Runter".to_string(),
            params: SheetMetalParams::default(),
            base_width_mm: 80.0,
            base_depth_mm: 50.0,
            flanges: vec![EdgeFlangeSpec {
                edge: FlangeEdge::PosZ,
                length_mm: 24.0,
                angle_deg: 90.0,
                direction: BendDirection::Down,
                bend_radius_mm: None,
                relief_width_mm: None,
                relief_depth_mm: None,
            }],
            hems: vec![],
            jogs: vec![],
            holes: vec![],
        };
        let solid = build_bent_3d_solid(&down_part).expect("downward 3D solid");
        let mass = solid.mass_properties();
        assert!(solid.validate_geometry_report().is_valid);
        assert!((mass.bbox_max[1] - 2.0).abs() < 0.05);
        assert!((mass.bbox_min[1] - (2.0 - 24.0)).abs() < 0.05);
    }

    #[test]
    fn phase1_flange_collision_and_overlapping_holes_rejected() {
        // Two opposite 135-degree inward flanges colliding across a narrow 40 mm base
        let mut colliding = SheetMetalPart::sample_bracket();
        colliding.base_width_mm = 40.0;
        colliding.holes.clear();
        colliding.flanges[0].angle_deg = 135.0;
        colliding.flanges[0].length_mm = 30.0;
        colliding.flanges[1].angle_deg = 135.0;
        colliding.flanges[1].length_mm = 30.0;
        assert!(
            !detect_flange_collisions(&colliding).is_empty(),
            "colliding inward flanges must be detected"
        );
        assert!(validate_sheet_metal_part(&colliding).is_err());

        // Overlapping holes must be rejected
        let mut overlap = SheetMetalPart::sample_bracket();
        overlap.holes = vec![
            SheetHoleSpec {
                x_mm: 0.0,
                z_mm: 0.0,
                diameter_mm: 10.0,
            },
            SheetHoleSpec {
                x_mm: 4.0,
                z_mm: 0.0,
                diameter_mm: 10.0,
            },
        ];
        assert!(validate_sheet_metal_part(&overlap).is_err());
    }

    #[test]
    fn phase3_din6935_bend_table_hem_jog_and_solid_to_sheet_metal_conversion() {
        let entry = lookup_din6935_bend_table(SheetMetalMaterial::SteelS235, 2.0);
        assert!((entry.v_die_mm - 16.0).abs() < 1e-6);
        assert!(entry.k_factor > 0.35 && entry.k_factor < 0.50);

        let hem_add = hem_flat_addition_mm(2.0, 12.0, 0.44);
        assert!(hem_add > 12.0 && hem_add < 16.0);
        let jog_add = jog_flat_addition_mm(2.0, 10.0, 45.0, 2.0, 0.44);
        assert!(jog_add > 0.0);

        // Build a real 3D plate with 2 through-holes in OCCT and auto-convert it back to SheetMetalPart!
        let base = BrepSolid::make_box([120.0, 2.0, 80.0], [-60.0, 0.0, -40.0]).unwrap();
        let h1 = BrepSolid::make_cylinder(4.0, 6.0, [-30.0, -2.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        let h2 = BrepSolid::make_cylinder(4.0, 6.0, [30.0, -2.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        let plate = base.cut_many(&[&h1, &h2]).unwrap();

        let converted = convert_solid_to_sheet_metal(&plate, "STEP_Blech").expect("convert solid");
        assert!(
            (converted.params.thickness_mm - 2.0).abs() < 0.05,
            "detected t={}",
            converted.params.thickness_mm
        );
        assert!((converted.base_width_mm - 120.0).abs() < 0.2);
        assert!((converted.base_depth_mm - 80.0).abs() < 0.2);
        assert_eq!(converted.holes.len(), 2);
        let fp = compute_flat_pattern(&converted).expect("unfold converted solid");
        let dxf = export_flat_pattern_dxf(&fp);
        assert!(dxf.contains("CUT_HOLES"));
    }
}
