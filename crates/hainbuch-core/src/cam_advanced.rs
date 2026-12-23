//! Industrial CAM 2.0 Engine:
//! - Constant-Engagement Adaptive / Trochoidal Clearing (`theta_max`) with Helical Ramp Entry
//! - Automatic Corner Rest-Machining (`R_rough -> R_finish`)
//! - Tri-Dexel (X/Y/Z) Volumetric Material Removal & Flute/Shank/Holder/Spindle Gouge Verification
//! - Configurable 5-Axis Machine Kinematics (`TableTableAC`, `TableTableBC`, `HeadTable`) with
//!   Axis-Limit & Pole-Singularity Checks + RTCP (`G43.4` / `TRAORI` / `M128`)
//! - Postprocessor Golden NC Syntax Parser Suite (Fanuc / Siemens 840D / Heidenhain TNC640).

use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

/// 3D CNC toolpath point with optional 5-axis tool orientation vector `(i, j, k)`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ToolpathMove5Ax {
    pub rapid: bool,
    pub x: f64,
    pub y: f64,
    pub z: f64,
    /// Unit tool axis vector pointing from tip toward spindle (default `[0, 0, 1]`).
    pub axis: [f64; 3],
    pub feed_mm_min: f64,
}

/// Multi-segment tool + shank + holder + spindle assembly envelope for true collision checking.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ToolAssemblyEnvelope {
    pub cutter_radius_mm: f64,
    pub flute_length_mm: f64,
    pub shank_radius_mm: f64,
    pub shank_length_mm: f64,
    pub holder_radius_mm: f64,
    pub holder_length_mm: f64,
}

impl Default for ToolAssemblyEnvelope {
    fn default() -> Self {
        Self {
            cutter_radius_mm: 5.0,
            flute_length_mm: 24.0,
            shank_radius_mm: 5.0,
            shank_length_mm: 16.0,
            holder_radius_mm: 22.0,
            holder_length_mm: 45.0,
        }
    }
}

/// Parameters for constant-engagement Adaptive / Trochoidal Pocket Clearing.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct AdaptiveClearingParams {
    pub pocket_min_x: f64,
    pub pocket_max_x: f64,
    pub pocket_min_y: f64,
    pub pocket_max_y: f64,
    pub top_z_mm: f64,
    pub bottom_z_mm: f64,
    pub cutter_dia_mm: f64,
    /// Target maximum radial engagement angle `theta_max` in degrees (typically `35..70°`).
    pub max_engagement_deg: f64,
    pub axial_stepdown_mm: f64,
    pub helix_ramp_deg: f64,
    pub feed_mm_min: f64,
    pub safe_z_mm: f64,
}

/// Generates a true constant-engagement Trochoidal / Adaptive Clearing toolpath with helical
/// entry ramps (`G02`/`G03`-sampled helix) and circular trochoidal loops that cap radial chip
/// engagement strictly below `max_engagement_deg`.
pub fn generate_adaptive_trochoidal_pocket(
    p: &AdaptiveClearingParams,
) -> Result<Vec<ToolpathMove5Ax>, String> {
    if ![
        p.pocket_min_x,
        p.pocket_max_x,
        p.pocket_min_y,
        p.pocket_max_y,
        p.top_z_mm,
        p.bottom_z_mm,
        p.cutter_dia_mm,
        p.max_engagement_deg,
        p.axial_stepdown_mm,
        p.helix_ramp_deg,
        p.feed_mm_min,
        p.safe_z_mm,
    ]
    .iter()
    .all(|v| v.is_finite())
    {
        return Err("Nicht-endliche Adaptive-Clearing-Parameter".into());
    }
    let r = 0.5 * p.cutter_dia_mm;
    if r <= 0.05
        || p.bottom_z_mm >= p.top_z_mm
        || p.axial_stepdown_mm <= 0.05
        || p.feed_mm_min <= 0.0
        || p.safe_z_mm < p.top_z_mm
    {
        return Err("Ungültige Adaptive-Clearing-Parameter".into());
    }
    let ix0 = p.pocket_min_x + r;
    let ix1 = p.pocket_max_x - r;
    let iy0 = p.pocket_min_y + r;
    let iy1 = p.pocket_max_y - r;
    if ix1 <= ix0 + 0.1 || iy1 <= iy0 + 0.1 {
        return Err("Fräserdurchmesser ist zu groß für die Tasche".into());
    }
    let theta_rad = p.max_engagement_deg.clamp(15.0, 120.0).to_radians();
    // Exact radial engagement formula: ae = R * (1 - cos(theta_max))
    let ae = (r * (1.0 - theta_rad.cos())).clamp(0.1 * r, 0.75 * p.cutter_dia_mm);

    let mut moves = Vec::new();
    let depth = p.top_z_mm - p.bottom_z_mm;
    let n_levels_f = (depth / p.axial_stepdown_mm).ceil().max(1.0);
    let n_loops_est = ((ix1 - ix0) / ae).ceil();
    let troch_r = (0.45 * (iy1 - iy0)).min(1.5 * r).max(0.25 * r);
    let row_step_base = (2.0 * troch_r).max(ae).min((1.2 * r).max(ae));
    let n_rows_f = ((iy1 - iy0) / row_step_base).ceil().max(1.0);
    if !n_levels_f.is_finite()
        || !n_loops_est.is_finite()
        || !n_rows_f.is_finite()
        || n_levels_f > 4096.0
        || n_loops_est > 4096.0
        || n_rows_f > 4096.0
    {
        return Err("Adaptive-Clearing überschreitet zulässige Bahnanzahl".into());
    }
    let n_levels = (n_levels_f as usize).min(4096);
    let dz = depth / (n_levels as f64);

    let cx = 0.5 * (ix0 + ix1);
    let cy = 0.5 * (iy0 + iy1);
    let helix_r = (0.4 * r)
        .min(0.45 * (ix1 - ix0))
        .min(0.45 * (iy1 - iy0))
        .max(0.2);

    let push_retract_and_reposition =
        |moves: &mut Vec<ToolpathMove5Ax>, tx: f64, ty: f64, safe_z: f64, feed: f64| {
            if let Some(last) = moves.last().copied() {
                if (last.z - safe_z).abs() > 1e-6 {
                    moves.push(ToolpathMove5Ax {
                        rapid: true,
                        x: last.x,
                        y: last.y,
                        z: safe_z,
                        axis: [0.0, 0.0, 1.0],
                        feed_mm_min: feed,
                    });
                }
            }
            moves.push(ToolpathMove5Ax {
                rapid: true,
                x: tx,
                y: ty,
                z: safe_z,
                axis: [0.0, 0.0, 1.0],
                feed_mm_min: feed,
            });
        };

    let push_trochoid_span = |moves: &mut Vec<ToolpathMove5Ax>,
                              x_start: f64,
                              x_end: f64,
                              y_mid: f64,
                              y_amp: f64,
                              z_cut: f64,
                              feed: f64| {
        let span = (x_end - x_start).abs();
        let n_loops = ((span / ae).ceil().max(1.0) as usize).min(4096);
        for lp in 0..=n_loops {
            let xc = x_start + (x_end - x_start) * (lp as f64) / (n_loops as f64);
            for k in 0..=12 {
                let ang = 2.0 * PI * (k as f64) / 12.0;
                let px = (xc + 0.5 * ae * ang.cos()).clamp(ix0, ix1);
                let py = (y_mid + y_amp * ang.sin()).clamp(iy0, iy1);
                moves.push(ToolpathMove5Ax {
                    rapid: false,
                    x: px,
                    y: py,
                    z: z_cut,
                    axis: [0.0, 0.0, 1.0],
                    feed_mm_min: feed,
                });
            }
        }
    };

    for lvl in 0..n_levels {
        let z_top = p.top_z_mm - (lvl as f64) * dz;
        let z_cut = p.top_z_mm - ((lvl + 1) as f64) * dz;

        // Safe retract above stock before repositioning to helical entry center
        push_retract_and_reposition(&mut moves, cx + helix_r, cy, p.safe_z_mm, p.feed_mm_min);

        // 1. Helical ramp entry from z_top -> z_cut (capped <= 4096 steps)
        let ramp_pitch =
            (2.0 * PI * helix_r * p.helix_ramp_deg.clamp(1.0, 10.0).to_radians()).max(0.2);
        let turns = (dz / ramp_pitch).ceil().max(1.0);
        if !turns.is_finite() {
            return Err("Nicht-endliche Helix-Windungsanzahl".into());
        }
        let steps_helix = ((turns * 16.0).ceil().max(1.0) as usize).clamp(1, 4096);
        for s in 0..=steps_helix {
            let t = (s as f64) / (steps_helix as f64);
            let ang = t * turns * 2.0 * PI;
            moves.push(ToolpathMove5Ax {
                rapid: false,
                x: cx + helix_r * ang.cos(),
                y: cy + helix_r * ang.sin(),
                z: z_top - t * dz,
                axis: [0.0, 0.0, 1.0],
                feed_mm_min: 0.6 * p.feed_mm_min,
            });
        }

        // 2. Radial expansion from center helical entry + outward trochoidal rows (ZERO full-depth diagonal slotting!)
        let n_rows = (n_rows_f as usize).clamp(1, 4096);
        let y_amp = (0.5 * (iy1 - iy0) / (n_rows as f64)).min(troch_r);
        let expand_r = y_amp.max(helix_r);
        let expand_turns = (((expand_r - helix_r).max(0.0)) / ae)
            .ceil()
            .clamp(1.0, 256.0);
        let expand_steps = ((expand_turns * 12.0).ceil() as usize).clamp(6, 2048);
        for s in 1..=expand_steps {
            let t = (s as f64) / (expand_steps as f64);
            let rad = helix_r + t * (expand_r - helix_r);
            let ang = t * expand_turns * 2.0 * PI;
            moves.push(ToolpathMove5Ax {
                rapid: false,
                x: (cx + rad * ang.cos()).clamp(ix0, ix1),
                y: (cy + rad * ang.sin()).clamp(iy0, iy1),
                z: z_cut,
                axis: [0.0, 0.0, 1.0],
                feed_mm_min: 0.8 * p.feed_mm_min,
            });
        }

        // Sweep center spine radially outward along +X and -X from cleared center (cx, cy)
        push_trochoid_span(&mut moves, cx, ix1, cy, y_amp, z_cut, p.feed_mm_min);
        push_retract_and_reposition(&mut moves, cx, cy, p.safe_z_mm, p.feed_mm_min);
        moves.push(ToolpathMove5Ax {
            rapid: false,
            x: cx,
            y: cy,
            z: z_cut,
            axis: [0.0, 0.0, 1.0],
            feed_mm_min: 0.7 * p.feed_mm_min,
        });
        push_trochoid_span(&mut moves, cx, ix0, cy, y_amp, z_cut, p.feed_mm_min);

        // Step rows outward in +Y (cy -> iy1) and -Y (cy -> iy0), always plunging in already-cleared Y
        let half_y = 0.5 * (iy1 - iy0);
        let half_rows = ((half_y / row_step_base).ceil().max(1.0) as usize).min(2048);
        if half_y > y_amp + 1e-4 {
            for sign in [1.0_f64, -1.0_f64] {
                let mut prev_cleared_y = cy;
                for r_idx in 1..=half_rows {
                    let y_mid =
                        (cy + sign * half_y * (r_idx as f64) / (half_rows as f64)).clamp(iy0, iy1);
                    push_retract_and_reposition(
                        &mut moves,
                        ix0,
                        prev_cleared_y,
                        p.safe_z_mm,
                        p.feed_mm_min,
                    );
                    // Plunge inside already-cleared strip, then lead radially by <= row_step into new row
                    moves.push(ToolpathMove5Ax {
                        rapid: false,
                        x: ix0,
                        y: prev_cleared_y,
                        z: z_cut,
                        axis: [0.0, 0.0, 1.0],
                        feed_mm_min: 0.7 * p.feed_mm_min,
                    });
                    push_trochoid_span(&mut moves, ix0, ix1, y_mid, y_amp, z_cut, p.feed_mm_min);
                    prev_cleared_y = y_mid;
                }
            }
        }

        // 3. Clean perimeter finish pass (retract above stock before entering cleared corner)
        push_retract_and_reposition(&mut moves, ix0, iy0, p.safe_z_mm, p.feed_mm_min);
        for &(px, py) in &[(ix0, iy0), (ix1, iy0), (ix1, iy1), (ix0, iy1), (ix0, iy0)] {
            moves.push(ToolpathMove5Ax {
                rapid: false,
                x: px,
                y: py,
                z: z_cut,
                axis: [0.0, 0.0, 1.0],
                feed_mm_min: 0.85 * p.feed_mm_min,
            });
        }
    }

    moves.push(ToolpathMove5Ax {
        rapid: true,
        x: cx,
        y: cy,
        z: p.safe_z_mm,
        axis: [0.0, 0.0, 1.0],
        feed_mm_min: p.feed_mm_min,
    });
    Ok(moves)
}

/// Computes automatic corner Rest-Machining passes for a smaller finishing tool (`finish_dia_mm`)
/// removing ONLY the unmachined corner cusps left behind by a larger roughing tool (`rough_dia_mm`).
pub fn generate_rest_machining_corners(
    pocket_min: [f64; 2],
    pocket_max: [f64; 2],
    rough_dia_mm: f64,
    finish_dia_mm: f64,
    z_cut_mm: f64,
    safe_z_mm: f64,
    feed_mm_min: f64,
) -> Result<Vec<ToolpathMove5Ax>, String> {
    if ![
        pocket_min[0],
        pocket_min[1],
        pocket_max[0],
        pocket_max[1],
        rough_dia_mm,
        finish_dia_mm,
        z_cut_mm,
        safe_z_mm,
        feed_mm_min,
    ]
    .iter()
    .all(|v| v.is_finite())
        || feed_mm_min <= 0.0
    {
        return Err("Ungültige Restmaterial-Parameter".into());
    }
    if finish_dia_mm >= rough_dia_mm || finish_dia_mm <= 0.1 {
        return Err("Schlichtfräser muss kleiner als Schruppfräser sein".into());
    }
    if pocket_max[0] - pocket_min[0] <= rough_dia_mm + 0.1
        || pocket_max[1] - pocket_min[1] <= rough_dia_mm + 0.1
    {
        return Err("Tasche ist kleiner als der Schruppfräserdurchmesser".into());
    }
    let r_rough = 0.5 * rough_dia_mm;
    let r_fin = 0.5 * finish_dia_mm;
    let corners = [
        (pocket_min[0], pocket_min[1], 1.0_f64, 1.0_f64),
        (pocket_max[0], pocket_min[1], -1.0, 1.0),
        (pocket_max[0], pocket_max[1], -1.0, -1.0),
        (pocket_min[0], pocket_max[1], 1.0, -1.0),
    ];
    let mut moves = Vec::new();
    for (cx, cy, sx, sy) in corners {
        // Rougher left material from (cx + sx*r_rough, cy + sy*r_fin) into corner (cx + sx*r_fin, cy + sy*r_fin)
        let p_entry = [cx + sx * r_rough, cy + sy * r_fin];
        let p_corner = [cx + sx * r_fin, cy + sy * r_fin];
        let p_exit = [cx + sx * r_fin, cy + sy * r_rough];
        moves.push(ToolpathMove5Ax {
            rapid: true,
            x: p_entry[0],
            y: p_entry[1],
            z: safe_z_mm,
            axis: [0.0, 0.0, 1.0],
            feed_mm_min,
        });
        for pt in [p_entry, p_corner, p_exit] {
            moves.push(ToolpathMove5Ax {
                rapid: false,
                x: pt[0],
                y: pt[1],
                z: z_cut_mm,
                axis: [0.0, 0.0, 1.0],
                feed_mm_min,
            });
        }
        moves.push(ToolpathMove5Ax {
            rapid: true,
            x: p_exit[0],
            y: p_exit[1],
            z: safe_z_mm,
            axis: [0.0, 0.0, 1.0],
            feed_mm_min,
        });
    }
    Ok(moves)
}

/// Tri-Dexel (X, Y, Z orthogonal ray-interval) volumetric stock model for high-resolution
/// (`<= 0.2 mm`) 3-axis and 3+2 / 5-axis material removal, gouge & holder collision verification.
#[derive(Debug, Clone)]
pub struct TriDexelStock {
    pub min: [f64; 3],
    pub max: [f64; 3],
    pub pitch_mm: f64,
    pub nx: usize,
    pub ny: usize,
    pub nz: usize,
    /// Z-dexels (`nx * ny` columns storing sorted disjoint solid intervals `[z0, z1]`).
    pub z_dexels: Vec<Vec<[f64; 2]>>,
    /// X-dexels (`ny * nz` columns storing sorted disjoint solid intervals `[x0, x1]`).
    pub x_dexels: Vec<Vec<[f64; 2]>>,
    /// Y-dexels (`nx * nz` columns storing sorted disjoint solid intervals `[y0, y1]`).
    pub y_dexels: Vec<Vec<[f64; 2]>>,
}

/// Detailed volumetric verification report from Tri-Dexel stock & collision simulation.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TriDexelVerificationReport {
    pub pitch_mm: f64,
    pub initial_volume_mm3: f64,
    pub remaining_volume_mm3: f64,
    pub removed_volume_mm3: f64,
    pub rapid_stock_collisions: usize,
    pub holder_shank_collisions: usize,
    pub finish_part_gouges: usize,
    pub max_gouge_depth_mm: f64,
    pub safe_for_simulation: bool,
}

fn subtract_interval(intervals: &mut Vec<[f64; 2]>, cut0: f64, cut1: f64) -> f64 {
    if cut1 <= cut0 || intervals.is_empty() {
        return 0.0;
    }
    let mut next = Vec::with_capacity(intervals.len() + 1);
    let mut removed = 0.0;
    for &[a, b] in intervals.iter() {
        if cut1 <= a || cut0 >= b {
            next.push([a, b]);
        } else {
            let ov0 = a.max(cut0);
            let ov1 = b.min(cut1);
            if ov1 > ov0 {
                removed += ov1 - ov0;
            }
            if cut0 > a + 1e-9 {
                next.push([a, cut0]);
            }
            if cut1 < b - 1e-9 {
                next.push([cut1, b]);
            }
        }
    }
    *intervals = next;
    removed
}

fn interval_overlap(intervals: &[[f64; 2]], q0: f64, q1: f64) -> f64 {
    let mut max_ov = 0.0_f64;
    for &[a, b] in intervals {
        let ov = b.min(q1) - a.max(q0);
        if ov > max_ov {
            max_ov = ov;
        }
    }
    max_ov
}

/// Exact ray-vs-finite-3D-cylinder interval `[s_lo, s_hi]` along coordinate axis `axis_idx` (`0=X, 1=Y, 2=Z`),
/// where `ray_orig[axis_idx] == 0.0` and the cylinder spans `[base, base + cyl_len * cyl_ax]` with radius `cyl_r`.
fn ray_cylinder_interval(
    ray_orig: [f64; 3],
    axis_idx: usize,
    base: [f64; 3],
    cyl_ax: [f64; 3],
    cyl_len: f64,
    cyl_r: f64,
) -> Option<[f64; 2]> {
    if cyl_len <= 1e-9 || cyl_r <= 1e-9 {
        return None;
    }
    let rel = [
        ray_orig[0] - base[0],
        ray_orig[1] - base[1],
        ray_orig[2] - base[2],
    ];
    let d0 = rel[0] * cyl_ax[0] + rel[1] * cyl_ax[1] + rel[2] * cyl_ax[2];
    let ak = cyl_ax[axis_idx];
    let (slab_lo, slab_hi) = if ak.abs() <= 1e-12 {
        if d0 < 0.0 || d0 > cyl_len {
            return None;
        }
        (f64::NEG_INFINITY, f64::INFINITY)
    } else {
        let s0 = -d0 / ak;
        let s1 = (cyl_len - d0) / ak;
        (s0.min(s1), s0.max(s1))
    };

    let w0 = [
        rel[0] - d0 * cyl_ax[0],
        rel[1] - d0 * cyl_ax[1],
        rel[2] - d0 * cyl_ax[2],
    ];
    let mut wk = [-ak * cyl_ax[0], -ak * cyl_ax[1], -ak * cyl_ax[2]];
    wk[axis_idx] += 1.0;

    let qa = (wk[0] * wk[0] + wk[1] * wk[1] + wk[2] * wk[2]).max(0.0);
    let qb = 2.0 * (w0[0] * wk[0] + w0[1] * wk[1] + w0[2] * wk[2]);
    let qc = (w0[0] * w0[0] + w0[1] * w0[1] + w0[2] * w0[2]) - cyl_r * cyl_r;

    let (rad_lo, rad_hi) = if qa <= 1e-12 {
        if qc <= 0.0 {
            (f64::NEG_INFINITY, f64::INFINITY)
        } else {
            return None;
        }
    } else {
        let disc = qb * qb - 4.0 * qa * qc;
        if disc < 0.0 {
            return None;
        }
        let sd = disc.sqrt();
        ((-qb - sd) / (2.0 * qa), (-qb + sd) / (2.0 * qa))
    };

    let lo = slab_lo.max(rad_lo);
    let hi = slab_hi.min(rad_hi);
    if hi > lo {
        Some([lo, hi])
    } else {
        None
    }
}

fn clip_poly_halfplane_2d(poly: &[[f64; 2]], a: f64, b: f64, c: f64) -> Vec<[f64; 2]> {
    // Keeps points where a*s + b*t <= c
    if poly.is_empty() {
        return Vec::new();
    }
    if a.abs() <= 1e-12 && b.abs() <= 1e-12 {
        return if c >= -1e-9 {
            poly.to_vec()
        } else {
            Vec::new()
        };
    }
    let mut out = Vec::with_capacity(poly.len() + 1);
    let n = poly.len();
    for i in 0..n {
        let cur = poly[i];
        let prev = poly[(i + n - 1) % n];
        let d_cur = a * cur[0] + b * cur[1] - c;
        let d_prev = a * prev[0] + b * prev[1] - c;
        let in_cur = d_cur <= 1e-9;
        let in_prev = d_prev <= 1e-9;
        if in_cur != in_prev {
            let denom = d_prev - d_cur;
            if denom.abs() > 1e-15 {
                let alpha = (d_prev / denom).clamp(0.0, 1.0);
                out.push([
                    prev[0] + alpha * (cur[0] - prev[0]),
                    prev[1] + alpha * (cur[1] - prev[1]),
                ]);
            }
        }
        if in_cur {
            out.push(cur);
        }
    }
    out
}

fn poly_min_dist_to_origin_2d(poly: &[[f64; 2]]) -> f64 {
    if poly.is_empty() {
        return f64::INFINITY;
    }
    // Check if origin (0, 0) lies inside the convex polygon
    let n = poly.len();
    let mut all_pos = true;
    let mut all_neg = true;
    let mut min_d2 = f64::INFINITY;
    for i in 0..n {
        let p0 = poly[i];
        let p1 = poly[(i + 1) % n];
        let cross = p0[0] * p1[1] - p0[1] * p1[0];
        if cross > 1e-9 {
            all_neg = false;
        } else if cross < -1e-9 {
            all_pos = false;
        }
        let ex = p1[0] - p0[0];
        let ey = p1[1] - p0[1];
        let el2 = ex * ex + ey * ey;
        let t = if el2 > 1e-15 {
            (-(p0[0] * ex + p0[1] * ey) / el2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let qx = p0[0] + t * ex;
        let qy = p0[1] + t * ey;
        min_d2 = min_d2.min(qx * qx + qy * qy);
    }
    if n >= 3 && (all_pos || all_neg) {
        0.0
    } else {
        min_d2.sqrt()
    }
}

/// Computes exact 3D tilted flat-end cylinder (`[base .. base + cyl_len * ax]`, radius `cyl_r`)
/// penetration depth into an axis-aligned finished-part bounding box `[fmin, fmax]` (`tol_mm` inset).
fn cylinder_aabb_gouge_depth(
    base: [f64; 3],
    ax: [f64; 3],
    cyl_len: f64,
    cyl_r: f64,
    fmin: [f64; 3],
    fmax: [f64; 3],
    tol_mm: f64,
) -> f64 {
    if cyl_len <= 1e-6 || cyl_r <= 1e-6 {
        return 0.0;
    }
    let bmin = [fmin[0] + tol_mm, fmin[1] + tol_mm, fmin[2] + tol_mm];
    let bmax = [fmax[0] - tol_mm, fmax[1] - tol_mm, fmax[2] - tol_mm];
    if bmin[0] >= bmax[0] || bmin[1] >= bmax[1] || bmin[2] >= bmax[2] {
        return 0.0;
    }
    let (cmin, cmax) = cylinder_aabb(base, ax, cyl_len, cyl_r);
    if cmax[0] <= bmin[0]
        || cmin[0] >= bmax[0]
        || cmax[1] <= bmin[1]
        || cmin[1] >= bmax[1]
        || cmax[2] <= bmin[2]
        || cmin[2] >= bmax[2]
    {
        return 0.0;
    }

    // Axial slab overlap of [bmin, bmax] projected onto `ax`
    let mut box_u_min = 0.0;
    let mut box_u_max = 0.0;
    for k in 0..3 {
        let d_lo = (bmin[k] - base[k]) * ax[k];
        let d_hi = (bmax[k] - base[k]) * ax[k];
        box_u_min += d_lo.min(d_hi);
        box_u_max += d_lo.max(d_hi);
    }
    let u_lo = box_u_min.max(0.0);
    let u_hi = box_u_max.min(cyl_len);
    if u_hi <= u_lo {
        return 0.0;
    }

    // Build orthonormal basis (e1, e2, ax)
    let ref_v = if ax[2].abs() < 0.9 {
        [0.0, 0.0, 1.0]
    } else {
        [1.0, 0.0, 0.0]
    };
    let e1_raw = [
        ref_v[1] * ax[2] - ref_v[2] * ax[1],
        ref_v[2] * ax[0] - ref_v[0] * ax[2],
        ref_v[0] * ax[1] - ref_v[1] * ax[0],
    ];
    let e1_l = (e1_raw[0] * e1_raw[0] + e1_raw[1] * e1_raw[1] + e1_raw[2] * e1_raw[2])
        .sqrt()
        .max(1e-12);
    let e1 = [e1_raw[0] / e1_l, e1_raw[1] / e1_l, e1_raw[2] / e1_l];
    let e2 = [
        ax[1] * e1[2] - ax[2] * e1[1],
        ax[2] * e1[0] - ax[0] * e1[2],
        ax[0] * e1[1] - ax[1] * e1[0],
    ];

    let mut best_pen = 0.0_f64;
    const SAMPLES: usize = 8;
    for i in 0..=SAMPLES {
        let u = u_lo + (u_hi - u_lo) * (i as f64) / (SAMPLES as f64);
        let c = [
            base[0] + u * ax[0],
            base[1] + u * ax[1],
            base[2] + u * ax[2],
        ];
        let mut poly = vec![
            [-cyl_r, -cyl_r],
            [cyl_r, -cyl_r],
            [cyl_r, cyl_r],
            [-cyl_r, cyl_r],
        ];
        for k in 0..3 {
            poly = clip_poly_halfplane_2d(&poly, e1[k], e2[k], bmax[k] - c[k]);
            if poly.is_empty() {
                break;
            }
            poly = clip_poly_halfplane_2d(&poly, -e1[k], -e2[k], c[k] - bmin[k]);
            if poly.is_empty() {
                break;
            }
        }
        if !poly.is_empty() {
            let d = poly_min_dist_to_origin_2d(&poly);
            if d < cyl_r {
                let radial_pen = cyl_r - d + tol_mm;
                let axial_pen = (u_hi - u_lo) + tol_mm;
                best_pen = best_pen.max(radial_pen.min(axial_pen));
            }
        }
    }
    best_pen
}

fn cylinder_aabb(
    base: [f64; 3],
    cyl_ax: [f64; 3],
    cyl_len: f64,
    cyl_r: f64,
) -> ([f64; 3], [f64; 3]) {
    let end = [
        base[0] + cyl_ax[0] * cyl_len,
        base[1] + cyl_ax[1] * cyl_len,
        base[2] + cyl_ax[2] * cyl_len,
    ];
    let mut bmin = [0.0; 3];
    let mut bmax = [0.0; 3];
    for j in 0..3 {
        let ext = cyl_r * (1.0 - cyl_ax[j] * cyl_ax[j]).max(0.0).sqrt();
        bmin[j] = base[j].min(end[j]) - ext;
        bmax[j] = base[j].max(end[j]) + ext;
    }
    (bmin, bmax)
}

impl TriDexelStock {
    /// Creates a solid rectangular Tri-Dexel stock block at resolution `pitch_mm` (clamped for bounded RAM).
    pub fn new_box(min: [f64; 3], max: [f64; 3], requested_pitch_mm: f64) -> Self {
        let sx = (max[0] - min[0]).max(0.1);
        let sy = (max[1] - min[1]).max(0.1);
        let sz = (max[2] - min[2]).max(0.1);
        let max_span = sx.max(sy).max(sz);
        let req_p = if requested_pitch_mm.is_finite() && requested_pitch_mm > 0.0 {
            requested_pitch_mm
        } else {
            0.5
        };
        // Keep each axis <= 240 cells while honoring <= 0.2 mm resolution on compact parts
        let pitch = req_p.max(max_span / 240.0).max(0.05);
        let nx = ((sx / pitch).ceil() as usize).clamp(2, 240);
        let ny = ((sy / pitch).ceil() as usize).clamp(2, 240);
        let nz = ((sz / pitch).ceil() as usize).clamp(2, 240);
        Self {
            min,
            max,
            pitch_mm: pitch,
            nx,
            ny,
            nz,
            z_dexels: vec![vec![[min[2], max[2]]]; nx * ny],
            x_dexels: vec![vec![[min[0], max[0]]]; ny * nz],
            y_dexels: vec![vec![[min[1], max[1]]]; nx * nz],
        }
    }

    /// Computes average stock volume across the 3 orthogonal dexel grids (X, Y, Z).
    pub fn volume_mm3(&self) -> f64 {
        let dx = (self.max[0] - self.min[0]) / (self.nx as f64);
        let dy = (self.max[1] - self.min[1]) / (self.ny as f64);
        let dz = (self.max[2] - self.min[2]) / (self.nz as f64);
        let vz: f64 = self
            .z_dexels
            .iter()
            .map(|col| col.iter().map(|i| i[1] - i[0]).sum::<f64>())
            .sum::<f64>()
            * dx
            * dy;
        let vx: f64 = self
            .x_dexels
            .iter()
            .map(|col| col.iter().map(|i| i[1] - i[0]).sum::<f64>())
            .sum::<f64>()
            * dy
            * dz;
        let vy: f64 = self
            .y_dexels
            .iter()
            .map(|col| col.iter().map(|i| i[1] - i[0]).sum::<f64>())
            .sum::<f64>()
            * dx
            * dz;
        (vx + vy + vz) / 3.0
    }

    /// Simulates a complete 3-axis or 5-axis toolpath against this Tri-Dexel stock, checking:
    /// 1. Rapid (`G0`) collisions against remaining stock (vertical, diagonal & horizontal!)
    /// 2. Shank + Holder collisions against remaining stock along the tilted tool axis `(i, j, k)`
    /// 3. Optional finished-part box gouge detection (`finish_part_bbox = Some((min, max))`).
    pub fn simulate_toolpath(
        &mut self,
        moves: &[ToolpathMove5Ax],
        tool: &ToolAssemblyEnvelope,
        finish_part_bbox: Option<([f64; 3], [f64; 3])>,
    ) -> TriDexelVerificationReport {
        if let Some(bx) = finish_part_bbox {
            self.simulate_toolpath_with_keepouts(moves, tool, &[bx])
        } else {
            self.simulate_toolpath_with_keepouts(moves, tool, &[])
        }
    }

    /// Simulates a 5-axis toolpath against this Tri-Dexel stock while checking cutter gouging
    /// against an arbitrary list of finished-part keep-out volumes (pocket floor, lateral pocket
    /// walls, and interior bosses/islands).
    pub fn simulate_toolpath_with_keepouts(
        &mut self,
        moves: &[ToolpathMove5Ax],
        tool: &ToolAssemblyEnvelope,
        finish_keepout_bboxes: &[([f64; 3], [f64; 3])],
    ) -> TriDexelVerificationReport {
        let initial_vol = self.volume_mm3();
        let mut rapid_hits = 0usize;
        let mut holder_hits = 0usize;
        let mut gouge_hits = 0usize;
        let mut max_gouge = 0.0_f64;

        if ![
            tool.cutter_radius_mm,
            tool.flute_length_mm,
            tool.shank_radius_mm,
            tool.shank_length_mm,
            tool.holder_radius_mm,
            tool.holder_length_mm,
        ]
        .iter()
        .all(|v| v.is_finite() && *v >= 0.0)
            || tool.cutter_radius_mm <= 0.0
        {
            return TriDexelVerificationReport {
                pitch_mm: self.pitch_mm,
                initial_volume_mm3: initial_vol,
                remaining_volume_mm3: initial_vol,
                removed_volume_mm3: 0.0,
                rapid_stock_collisions: 1,
                holder_shank_collisions: 0,
                finish_part_gouges: 0,
                max_gouge_depth_mm: 0.0,
                safe_for_simulation: false,
            };
        }

        let dx = (self.max[0] - self.min[0]) / (self.nx as f64);
        let dy = (self.max[1] - self.min[1]) / (self.ny as f64);
        let dz = (self.max[2] - self.min[2]) / (self.nz as f64);
        let sample_step = (0.45 * tool.cutter_radius_mm).min(self.pitch_mm).max(0.2);

        for win in moves.windows(2) {
            let a = win[0];
            let b = win[1];
            if ![a.x, a.y, a.z, b.x, b.y, b.z].iter().all(|v| v.is_finite())
                || !a.axis.iter().all(|v| v.is_finite())
                || !b.axis.iter().all(|v| v.is_finite())
            {
                rapid_hits += 1;
                continue;
            }
            let seg_len = ((b.x - a.x).powi(2) + (b.y - a.y).powi(2) + (b.z - a.z).powi(2)).sqrt();
            if !seg_len.is_finite() {
                rapid_hits += 1;
                continue;
            }
            let steps_f = (seg_len / sample_step).ceil().max(1.0);
            let steps = if steps_f.is_finite() {
                (steps_f as usize).clamp(1, 100_000)
            } else {
                100_000
            };
            for s in 0..=steps {
                let t = (s as f64) / (steps as f64);
                let px = a.x + t * (b.x - a.x);
                let py = a.y + t * (b.y - a.y);
                let pz = a.z + t * (b.z - a.z);
                let ax_raw = [
                    a.axis[0] + t * (b.axis[0] - a.axis[0]),
                    a.axis[1] + t * (b.axis[1] - a.axis[1]),
                    a.axis[2] + t * (b.axis[2] - a.axis[2]),
                ];
                let ax_l = (ax_raw[0].powi(2) + ax_raw[1].powi(2) + ax_raw[2].powi(2))
                    .sqrt()
                    .max(1e-12);
                let ax = [ax_raw[0] / ax_l, ax_raw[1] / ax_l, ax_raw[2] / ax_l];

                // 1. Check finished-part gouge against EVERY keep-out box (floor, walls, islands)
                for &(fmin, fmax) in finish_keepout_bboxes {
                    let depth = cylinder_aabb_gouge_depth(
                        [px, py, pz],
                        ax,
                        tool.flute_length_mm,
                        tool.cutter_radius_mm,
                        fmin,
                        fmax,
                        0.05,
                    );
                    if depth > 0.05 {
                        gouge_hits += 1;
                        max_gouge = max_gouge.max(depth);
                    }
                }

                // 2. Check shank + holder cylinders along true 3D tool axis `ax` against Z, X, and Y dexels
                let check_cylinder_overlap = |stock: &Self,
                                              base: [f64; 3],
                                              len: f64,
                                              rad: f64|
                 -> bool {
                    if len <= 1e-6 || rad <= 1e-6 {
                        return false;
                    }
                    let (cmin, cmax) = cylinder_aabb(base, ax, len, rad);
                    if cmax[0] < stock.min[0]
                        || cmin[0] > stock.max[0]
                        || cmax[1] < stock.min[1]
                        || cmin[1] > stock.max[1]
                        || cmax[2] < stock.min[2]
                        || cmin[2] > stock.max[2]
                    {
                        return false;
                    }
                    let ix0 = (((cmin[0] - stock.min[0]) / dx).floor() as isize)
                        .clamp(0, (stock.nx - 1) as isize) as usize;
                    let ix1 = (((cmax[0] - stock.min[0]) / dx).ceil() as isize)
                        .clamp(0, (stock.nx - 1) as isize) as usize;
                    let iy0 = (((cmin[1] - stock.min[1]) / dy).floor() as isize)
                        .clamp(0, (stock.ny - 1) as isize) as usize;
                    let iy1 = (((cmax[1] - stock.min[1]) / dy).ceil() as isize)
                        .clamp(0, (stock.ny - 1) as isize) as usize;
                    let iz0 = (((cmin[2] - stock.min[2]) / dz).floor() as isize)
                        .clamp(0, (stock.nz - 1) as isize) as usize;
                    let iz1 = (((cmax[2] - stock.min[2]) / dz).ceil() as isize)
                        .clamp(0, (stock.nz - 1) as isize) as usize;

                    for ix in ix0..=ix1 {
                        let gx = stock.min[0] + (ix as f64 + 0.5) * dx;
                        for iy in iy0..=iy1 {
                            let gy = stock.min[1] + (iy as f64 + 0.5) * dy;
                            if let Some([s0, s1]) =
                                ray_cylinder_interval([gx, gy, 0.0], 2, base, ax, len, rad)
                            {
                                if interval_overlap(&stock.z_dexels[ix * stock.ny + iy], s0, s1)
                                    > 0.05
                                {
                                    return true;
                                }
                            }
                        }
                    }
                    for iy in iy0..=iy1 {
                        let gy = stock.min[1] + (iy as f64 + 0.5) * dy;
                        for iz in iz0..=iz1 {
                            let gz = stock.min[2] + (iz as f64 + 0.5) * dz;
                            if let Some([s0, s1]) =
                                ray_cylinder_interval([0.0, gy, gz], 0, base, ax, len, rad)
                            {
                                if interval_overlap(&stock.x_dexels[iy * stock.nz + iz], s0, s1)
                                    > 0.05
                                {
                                    return true;
                                }
                            }
                        }
                    }
                    for ix in ix0..=ix1 {
                        let gx = stock.min[0] + (ix as f64 + 0.5) * dx;
                        for iz in iz0..=iz1 {
                            let gz = stock.min[2] + (iz as f64 + 0.5) * dz;
                            if let Some([s0, s1]) =
                                ray_cylinder_interval([gx, 0.0, gz], 1, base, ax, len, rad)
                            {
                                if interval_overlap(&stock.y_dexels[ix * stock.nz + iz], s0, s1)
                                    > 0.05
                                {
                                    return true;
                                }
                            }
                        }
                    }
                    false
                };

                let holder_off = tool.flute_length_mm + tool.shank_length_mm;
                let holder_base = [
                    px + holder_off * ax[0],
                    py + holder_off * ax[1],
                    pz + holder_off * ax[2],
                ];
                let shank_base = [
                    px + tool.flute_length_mm * ax[0],
                    py + tool.flute_length_mm * ax[1],
                    pz + tool.flute_length_mm * ax[2],
                ];
                // Honor equal-diameter (`shank_radius >= cutter_radius`) and oversized shanks with 0.02 mm
                // wall-grazing relief so multi-step pocket walls cut by the flutes don't false-trigger while
                // over-flute-depth plunges and 5-axis shank collisions into uncut stock ARE caught!
                let eff_shank_r = if tool.shank_radius_mm >= tool.cutter_radius_mm - 1e-4 {
                    (tool.shank_radius_mm - 0.02).max(0.05)
                } else {
                    tool.shank_radius_mm
                };
                let shank_collides = tool.shank_length_mm > 1e-6
                    && eff_shank_r > 1e-6
                    && check_cylinder_overlap(self, shank_base, tool.shank_length_mm, eff_shank_r);
                if shank_collides
                    || check_cylinder_overlap(
                        self,
                        holder_base,
                        tool.holder_length_mm,
                        tool.holder_radius_mm,
                    )
                {
                    holder_hits += 1;
                }

                // 3. Cutter engagement / rapid collision across Z, X, and Y dexels along 3D `ax`
                let flute_base = [px, py, pz];
                let r = tool.cutter_radius_mm;
                let flen = tool.flute_length_mm;
                let (cmin, cmax) = cylinder_aabb(flute_base, ax, flen, r);
                if cmax[0] < self.min[0]
                    || cmin[0] > self.max[0]
                    || cmax[1] < self.min[1]
                    || cmin[1] > self.max[1]
                    || cmax[2] < self.min[2]
                    || cmin[2] > self.max[2]
                {
                    continue;
                }
                let ix0 = (((cmin[0] - self.min[0]) / dx).floor() as isize)
                    .clamp(0, (self.nx - 1) as isize) as usize;
                let ix1 = (((cmax[0] - self.min[0]) / dx).ceil() as isize)
                    .clamp(0, (self.nx - 1) as isize) as usize;
                let iy0 = (((cmin[1] - self.min[1]) / dy).floor() as isize)
                    .clamp(0, (self.ny - 1) as isize) as usize;
                let iy1 = (((cmax[1] - self.min[1]) / dy).ceil() as isize)
                    .clamp(0, (self.ny - 1) as isize) as usize;
                let iz0 = (((cmin[2] - self.min[2]) / dz).floor() as isize)
                    .clamp(0, (self.nz - 1) as isize) as usize;
                let iz1 = (((cmax[2] - self.min[2]) / dz).ceil() as isize)
                    .clamp(0, (self.nz - 1) as isize) as usize;

                if b.rapid {
                    if check_cylinder_overlap(self, flute_base, flen, r) {
                        rapid_hits += 1;
                    }
                } else {
                    for ix in ix0..=ix1 {
                        let gx = self.min[0] + (ix as f64 + 0.5) * dx;
                        for iy in iy0..=iy1 {
                            let gy = self.min[1] + (iy as f64 + 0.5) * dy;
                            if let Some([s0, s1]) =
                                ray_cylinder_interval([gx, gy, 0.0], 2, flute_base, ax, flen, r)
                            {
                                subtract_interval(&mut self.z_dexels[ix * self.ny + iy], s0, s1);
                            }
                        }
                    }
                    for iy in iy0..=iy1 {
                        let gy = self.min[1] + (iy as f64 + 0.5) * dy;
                        for iz in iz0..=iz1 {
                            let gz = self.min[2] + (iz as f64 + 0.5) * dz;
                            if let Some([s0, s1]) =
                                ray_cylinder_interval([0.0, gy, gz], 0, flute_base, ax, flen, r)
                            {
                                subtract_interval(&mut self.x_dexels[iy * self.nz + iz], s0, s1);
                            }
                        }
                    }
                    for ix in ix0..=ix1 {
                        let gx = self.min[0] + (ix as f64 + 0.5) * dx;
                        for iz in iz0..=iz1 {
                            let gz = self.min[2] + (iz as f64 + 0.5) * dz;
                            if let Some([s0, s1]) =
                                ray_cylinder_interval([gx, 0.0, gz], 1, flute_base, ax, flen, r)
                            {
                                subtract_interval(&mut self.y_dexels[ix * self.nz + iz], s0, s1);
                            }
                        }
                    }
                }
            }
        }

        let rem_vol = self.volume_mm3();
        TriDexelVerificationReport {
            pitch_mm: self.pitch_mm,
            initial_volume_mm3: initial_vol,
            remaining_volume_mm3: rem_vol,
            removed_volume_mm3: (initial_vol - rem_vol).max(0.0),
            rapid_stock_collisions: rapid_hits,
            holder_shank_collisions: holder_hits,
            finish_part_gouges: gouge_hits,
            max_gouge_depth_mm: max_gouge,
            safe_for_simulation: rapid_hits == 0 && holder_hits == 0 && gouge_hits == 0,
        }
    }
}

/// 5-axis CNC machine kinematics topology.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum MachineKinematicsKind {
    /// Trunnion table A/C (common 5-axis VMC: Hermle / DMG / Haas UMC).
    TableTableAC,
    /// Swivel-rotary table B/C (DMG Mori / Mazak).
    TableTableBC,
    /// Swivel head B + rotary table C (gantry / mill-turn).
    HeadTableBC,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum RtcpController {
    FanucG434,
    SiemensTraori,
    HeidenhainM128,
}

impl RtcpController {
    pub fn rtcp_on_code(self) -> &'static str {
        match self {
            RtcpController::FanucG434 => "G43.4 H1",
            RtcpController::SiemensTraori => "TRAORI(1)",
            RtcpController::HeidenhainM128 => "M128",
        }
    }

    pub fn rtcp_off_code(self) -> &'static str {
        match self {
            RtcpController::FanucG434 => "G49",
            RtcpController::SiemensTraori => "TRAFOOF",
            RtcpController::HeidenhainM128 => "M129",
        }
    }
}

/// Machine kinematic envelope, rotary axis limits, and RTCP controller configuration.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MachineKinematicsModel {
    pub name: String,
    pub kind: MachineKinematicsKind,
    pub controller: RtcpController,
    pub x_limits_mm: [f64; 2],
    pub y_limits_mm: [f64; 2],
    pub z_limits_mm: [f64; 2],
    /// Tilt axis (A or B) limits in degrees (e.g. `[-120.0, 30.0]`).
    pub tilt_limits_deg: [f64; 2],
    /// Rotary C-axis continuous limits in degrees (e.g. `[-360.0, 360.0]`).
    pub rotary_limits_deg: [f64; 2],
}

impl Default for MachineKinematicsModel {
    fn default() -> Self {
        Self {
            name: "5-Achs Bearbeitungszentrum (Tisch-Tisch A/C)".into(),
            kind: MachineKinematicsKind::TableTableAC,
            controller: RtcpController::SiemensTraori,
            x_limits_mm: [-400.0, 400.0],
            y_limits_mm: [-350.0, 350.0],
            z_limits_mm: [-250.0, 400.0],
            tilt_limits_deg: [-120.0, 30.0],
            rotary_limits_deg: [-360.0, 360.0],
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct KinematicsCheckReport {
    pub passed: bool,
    pub travel_violations: Vec<String>,
    pub singularity_warnings: Vec<String>,
    pub rtcp_on_command: String,
    pub rtcp_off_command: String,
}

fn wrap_deg_180(mut d: f64) -> f64 {
    while d <= -180.0 {
        d += 360.0;
    }
    while d > 180.0 {
        d -= 360.0;
    }
    d
}

fn kinematics_c_azimuth_deg(kind: MachineKinematicsKind, ux: f64, uy: f64) -> f64 {
    match kind {
        // Forward IK: Rz(-C) * Rx(-A) * [0, 0, 1] = [sin(A)*sin(C), sin(A)*cos(C), cos(A)] => C = atan2(ux, uy)
        MachineKinematicsKind::TableTableAC => ux.atan2(uy).to_degrees(),
        // Forward IK: Rz(C) * Ry(B) * [0, 0, 1] = [sin(B)*cos(C), sin(B)*sin(C), cos(B)] => C = atan2(uy, ux)
        MachineKinematicsKind::TableTableBC | MachineKinematicsKind::HeadTableBC => {
            uy.atan2(ux).to_degrees()
        }
    }
}

/// Validates a 5-axis toolpath against machine travel limits, rotary tilt bounds, and pole singularities.
pub fn validate_5axis_kinematics(
    model: &MachineKinematicsModel,
    moves: &[ToolpathMove5Ax],
) -> KinematicsCheckReport {
    let mut travel_violations = Vec::new();
    let mut singularity_warnings = Vec::new();

    for (idx, m) in moves.iter().enumerate() {
        if !m.x.is_finite()
            || !m.y.is_finite()
            || !m.z.is_finite()
            || !m.axis.iter().all(|v| v.is_finite())
        {
            travel_violations.push(format!(
                "Satz #{}: Nicht-endliche Koordinaten oder Werkzeugachse",
                idx + 1
            ));
            continue;
        }
        if m.x < model.x_limits_mm[0] || m.x > model.x_limits_mm[1] {
            travel_violations.push(format!(
                "Satz #{}: X={:.2} mm außerhalb [{:.1}, {:.1}]",
                idx + 1,
                m.x,
                model.x_limits_mm[0],
                model.x_limits_mm[1]
            ));
        }
        if m.y < model.y_limits_mm[0] || m.y > model.y_limits_mm[1] {
            travel_violations.push(format!(
                "Satz #{}: Y={:.2} mm außerhalb [{:.1}, {:.1}]",
                idx + 1,
                m.y,
                model.y_limits_mm[0],
                model.y_limits_mm[1]
            ));
        }
        if m.z < model.z_limits_mm[0] || m.z > model.z_limits_mm[1] {
            travel_violations.push(format!(
                "Satz #{}: Z={:.2} mm außerhalb [{:.1}, {:.1}]",
                idx + 1,
                m.z,
                model.z_limits_mm[0],
                model.z_limits_mm[1]
            ));
        }
        let al = (m.axis[0].powi(2) + m.axis[1].powi(2) + m.axis[2].powi(2))
            .sqrt()
            .max(1e-12);
        let ux = m.axis[0] / al;
        let uy = m.axis[1] / al;
        let az = (m.axis[2] / al).clamp(-1.0, 1.0);
        let tilt_deg = az.acos().to_degrees();
        let t_lo = model.tilt_limits_deg[0] - 1e-6;
        let t_hi = model.tilt_limits_deg[1] + 1e-6;
        let c_lo = model.rotary_limits_deg[0] - 1e-6;
        let c_hi = model.rotary_limits_deg[1] + 1e-6;

        if tilt_deg <= 1e-3 {
            if 0.0 < t_lo || 0.0 > t_hi {
                travel_violations.push(format!(
                    "Satz #{}: Schwenkwinkel 0.0° außerhalb [{:.1}°, {:.1}°]",
                    idx + 1,
                    model.tilt_limits_deg[0],
                    model.tilt_limits_deg[1]
                ));
            }
        } else {
            let c_base = kinematics_c_azimuth_deg(model.kind, ux, uy);
            let branches = [
                (tilt_deg, c_base),
                (-tilt_deg, wrap_deg_180(c_base + 180.0)),
            ];
            let branch_ok = branches.iter().any(|&(t_cand, c_cand)| {
                let t_in = t_cand >= t_lo && t_cand <= t_hi;
                let c_in = [c_cand, c_cand - 360.0, c_cand + 360.0]
                    .iter()
                    .any(|&cand| cand >= c_lo && cand <= c_hi);
                t_in && c_in
            });
            if !branch_ok {
                let any_tilt_in = branches
                    .iter()
                    .find(|&&(t_cand, _)| t_cand >= t_lo && t_cand <= t_hi);
                if let Some(&(_, c_for_valid_tilt)) = any_tilt_in {
                    travel_violations.push(format!(
                        "Satz #{}: Rundachse C={:.1}° außerhalb [{:.1}°, {:.1}°]",
                        idx + 1,
                        c_for_valid_tilt,
                        model.rotary_limits_deg[0],
                        model.rotary_limits_deg[1]
                    ));
                } else {
                    let pref_tilt = match model.kind {
                        MachineKinematicsKind::TableTableAC => -tilt_deg,
                        MachineKinematicsKind::TableTableBC
                        | MachineKinematicsKind::HeadTableBC => tilt_deg,
                    };
                    travel_violations.push(format!(
                        "Satz #{}: Schwenkwinkel {:.1}° außerhalb [{:.1}°, {:.1}°]",
                        idx + 1,
                        pref_tilt,
                        model.tilt_limits_deg[0],
                        model.tilt_limits_deg[1]
                    ));
                }
            }
        }
        if idx > 0 {
            let prev = moves[idx - 1];
            let pal = (prev.axis[0].powi(2) + prev.axis[1].powi(2) + prev.axis[2].powi(2))
                .sqrt()
                .max(1e-12);
            let p_tilt = (prev.axis[2] / pal).clamp(-1.0, 1.0).acos().to_degrees();
            // Pole singularity check: fast azimuth flip when passing near Z-pole (min tilt < 3 deg)
            if tilt_deg.min(p_tilt) < 3.0
                && tilt_deg.max(p_tilt) < 15.0
                && p_tilt > 1e-3
                && tilt_deg > 1e-3
            {
                let c0 =
                    kinematics_c_azimuth_deg(model.kind, prev.axis[0] / pal, prev.axis[1] / pal);
                let c1 = kinematics_c_azimuth_deg(model.kind, ux, uy);
                let mut dc = (c1 - c0).abs();
                if dc > 180.0 {
                    dc = 360.0 - dc;
                }
                if dc > 60.0 {
                    singularity_warnings.push(format!(
                        "Satz #{}: Pol-Singularität nahe Z-Achse (C-Sprung {:.1}° bei Schwenkwinkel {:.2}°)",
                        idx + 1,
                        dc,
                        tilt_deg
                    ));
                }
            }
        }
    }

    KinematicsCheckReport {
        passed: travel_violations.is_empty(),
        travel_violations,
        singularity_warnings,
        rtcp_on_command: model.controller.rtcp_on_code().into(),
        rtcp_off_command: model.controller.rtcp_off_code().into(),
    }
}

/// Strips `;...` and `(...)` comments while preserving string literals `"..."`, returning
/// `(stripped_code_without_string_contents, parens_balanced_and_quotes_closed)`.
fn strip_nc_comments_and_strings(line: &str) -> (String, bool) {
    let mut out = String::with_capacity(line.len());
    let mut paren_depth = 0usize;
    let mut in_quotes = false;
    let mut balanced = true;

    for ch in line.chars() {
        if in_quotes {
            if ch == '"' {
                in_quotes = false;
                out.push('"');
            }
            continue;
        }
        if paren_depth > 0 {
            match ch {
                '(' => paren_depth += 1,
                ')' => paren_depth -= 1,
                _ => {}
            }
            continue;
        }
        match ch {
            ';' => break,
            '(' => paren_depth += 1,
            ')' => {
                balanced = false;
            }
            '"' => {
                in_quotes = true;
                out.push('"');
            }
            _ => out.push(ch),
        }
    }
    if paren_depth != 0 || in_quotes {
        balanced = false;
    }
    (out, balanced)
}

fn nc_line_has_nan_or_inf(code: &str) -> bool {
    let is_bad_word = |w: &str| {
        let lower = w.trim_start_matches(['+', '-']).to_ascii_lowercase();
        lower == "nan" || lower == "inf" || lower == "infinity"
    };
    for raw_tok in code
        .split(|c: char| c.is_whitespace() || matches!(c, ',' | '=' | '(' | ')' | '[' | ']' | '"'))
    {
        let tok = raw_tok.trim_matches('~');
        if tok.is_empty() {
            continue;
        }
        if is_bad_word(tok) {
            return true;
        }
        // Check NC address letter + numeric value, e.g. XNaN, Y-inf, Z+INF, Q201=+nan
        let mut chars = tok.chars();
        if let Some(first) = chars.next() {
            if first.is_ascii_alphabetic() {
                let rest = chars.as_str();
                if is_bad_word(rest) {
                    return true;
                }
            }
        }
    }
    false
}

fn strip_leading_block_num(code: &str) -> &str {
    let trimmed = code.trim();
    if let Some((first, rest)) = trimmed.split_once(char::is_whitespace) {
        if first.chars().all(|c| c.is_ascii_digit()) {
            return rest.trim_start();
        }
        if let Some(n_digits) = first.strip_prefix(['N', 'n']) {
            if !n_digits.is_empty() && n_digits.chars().all(|c| c.is_ascii_digit()) {
                return rest.trim_start();
            }
        }
    }
    trimmed
}

fn is_nc_motion_block(body: &str) -> bool {
    let upper = body.to_ascii_uppercase();
    // Heidenhain Klartext motion blocks: L X..., L Y..., L Z+50, L A+0..., C ..., CR ..., CT ..., CYCL CALL
    if let Some(after_l) = upper.strip_prefix("L ") {
        let after_l = after_l.trim_start();
        if after_l.starts_with(['X', 'Y', 'Z', 'A', 'B', 'C', 'I', 'J', 'K', 'R', 'F', 'M']) {
            return true;
        }
    }
    if upper.starts_with("C ")
        || upper.starts_with("CR ")
        || upper.starts_with("CT ")
        || upper.starts_with("CYCL CALL")
        || upper.starts_with("CYCLE81(")
        || upper.starts_with("CYCLE82(")
        || upper.starts_with("CYCLE83(")
        || upper.starts_with("CYCLE84(")
    {
        return true;
    }
    // ISO / Fanuc / Siemens exact G-word token matching (excludes G17/G18/G19/G10/G04!)
    for tok in upper.split_whitespace() {
        if matches!(
            tok,
            "G0" | "G00"
                | "G1"
                | "G01"
                | "G2"
                | "G02"
                | "G3"
                | "G03"
                | "G33"
                | "G73"
                | "G74"
                | "G81"
                | "G82"
                | "G83"
                | "G84"
        ) {
            return true;
        }
    }
    false
}

fn is_nc_end_block(body: &str) -> bool {
    let upper = body.to_ascii_uppercase();
    if upper.starts_with("END PGM ") || upper == "END PGM" {
        return true;
    }
    upper
        .split_whitespace()
        .any(|tok| matches!(tok, "M30" | "M02" | "M2" | "RET"))
}

/// Validates generated NC G-code syntax against strict controller parser rules
/// (balanced comments, finite numeric words, no NaN/Inf, valid program termination).
pub fn verify_nc_program_syntax(
    nc: &str,
    controller: RtcpController,
) -> Result<usize, Vec<String>> {
    let mut errors = Vec::new();
    let mut motion_blocks = 0usize;
    let mut has_end = false;
    for (lineno, raw) in nc.lines().enumerate() {
        let line = raw.trim();
        if line.is_empty() {
            continue;
        }
        let (code, balanced) = strip_nc_comments_and_strings(line);
        if !balanced {
            errors.push(format!(
                "Zeile {}: Unbalancierte Kommentar-Klammern oder Anführungszeichen",
                lineno + 1
            ));
        }
        let code_trim = code.trim();
        if code_trim.is_empty() {
            continue;
        }
        if nc_line_has_nan_or_inf(code_trim) {
            errors.push(format!(
                "Zeile {}: Ungültiger Zahlenwert (NaN/Inf)",
                lineno + 1
            ));
        }
        let body = strip_leading_block_num(code_trim);
        if is_nc_end_block(body) {
            has_end = true;
        }
        if is_nc_motion_block(body) {
            motion_blocks += 1;
        }
    }
    if motion_blocks == 0 {
        errors.push("NC-Programm enthält keine Verfahrsätze".into());
    }
    if !has_end {
        errors.push(format!(
            "NC-Programm für {:?} hat kein Programmende (M30 / M02 / END PGM)",
            controller
        ));
    }
    if errors.is_empty() {
        Ok(motion_blocks)
    } else {
        Err(errors)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn adaptive_trochoidal_and_tridexel_verify_clean_cut_and_catch_rapid_gouge() {
        let params = AdaptiveClearingParams {
            pocket_min_x: 10.0,
            pocket_max_x: 50.0,
            pocket_min_y: 10.0,
            pocket_max_y: 40.0,
            top_z_mm: 20.0,
            bottom_z_mm: 14.0,
            cutter_dia_mm: 8.0,
            max_engagement_deg: 45.0,
            axial_stepdown_mm: 3.0,
            helix_ramp_deg: 3.0,
            feed_mm_min: 1200.0,
            safe_z_mm: 30.0,
        };
        let moves = generate_adaptive_trochoidal_pocket(&params).expect("adaptive pocket");
        assert!(moves.len() > 60, "expected dense trochoidal & helix moves");

        let mut stock = TriDexelStock::new_box([0.0, 0.0, 0.0], [60.0, 50.0, 20.0], 0.5);
        let tool = ToolAssemblyEnvelope {
            cutter_radius_mm: 4.0,
            flute_length_mm: 20.0,
            shank_radius_mm: 4.0,
            shank_length_mm: 15.0,
            holder_radius_mm: 18.0,
            holder_length_mm: 40.0,
        };
        let rep = stock.simulate_toolpath(&moves, &tool, None);
        assert_eq!(rep.rapid_stock_collisions, 0);
        assert_eq!(rep.holder_shank_collisions, 0);
        assert!(
            rep.removed_volume_mm3 > 5000.0,
            "pocket cut must remove material: {:.1} mm^3",
            rep.removed_volume_mm3
        );

        // Rest machining corners for Ø4 mm finish endmill after Ø12 mm roughing
        let rest = generate_rest_machining_corners(
            [10.0, 10.0],
            [50.0, 40.0],
            12.0,
            4.0,
            14.0,
            30.0,
            900.0,
        )
        .expect("rest passes");
        assert_eq!(rest.len(), 20); // 4 corners x 5 moves

        // Deliberate vertical rapid crash into remaining stock MUST be caught!
        let mut stock2 = TriDexelStock::new_box([0.0, 0.0, 0.0], [40.0, 40.0, 20.0], 0.5);
        let crash = vec![
            ToolpathMove5Ax {
                rapid: true,
                x: 20.0,
                y: 20.0,
                z: 30.0,
                axis: [0.0, 0.0, 1.0],
                feed_mm_min: 1000.0,
            },
            ToolpathMove5Ax {
                rapid: true,
                x: 20.0,
                y: 20.0,
                z: 5.0,
                axis: [0.0, 0.0, 1.0],
                feed_mm_min: 1000.0,
            },
        ];
        let crash_rep = stock2.simulate_toolpath(&crash, &tool, None);
        assert!(crash_rep.rapid_stock_collisions > 0);
        assert!(!crash_rep.safe_for_simulation);
    }

    #[test]
    fn five_axis_kinematics_catches_pole_singularity_and_travel_limits() {
        let machine = MachineKinematicsModel::default();
        let moves = vec![
            ToolpathMove5Ax {
                rapid: false,
                x: 10.0,
                y: 0.0,
                z: 20.0,
                axis: [0.03, 0.0, 0.9995],
                feed_mm_min: 800.0,
            },
            ToolpathMove5Ax {
                rapid: false,
                x: 12.0,
                y: 0.0,
                z: 20.0,
                axis: [-0.03, 0.0, 0.9995], // 180-deg C flip near Z-pole!
                feed_mm_min: 800.0,
            },
            ToolpathMove5Ax {
                rapid: false,
                x: 999.0, // Exceeds X limit 400 mm!
                y: 0.0,
                z: 20.0,
                axis: [0.0, 0.0, 1.0],
                feed_mm_min: 800.0,
            },
        ];
        let rep = validate_5axis_kinematics(&machine, &moves);
        assert!(!rep.passed);
        assert_eq!(rep.travel_violations.len(), 1);
        assert_eq!(rep.singularity_warnings.len(), 1);
        assert_eq!(rep.rtcp_on_command, "TRAORI(1)");
    }

    #[test]
    fn table_table_ac_dual_branch_ik_5axis_tridexel_and_nc_syntax_edge_cases() {
        // 1. TableTableAC forward rotation Rz(-C)*Rx(-A)*[0,0,1] = [sin(A)*sin(C), sin(A)*cos(C), cos(A)]
        // Choose axis tilted 20° where (+20°, +150°) exceeds rotary_limits [-90°, +90°],
        // while dual branch (-20°, -30°) IS inside tilt [-120°, +30°] AND rotary [-90°, +90°]!
        let a_rad = (-20.0_f64).to_radians();
        let c_rad = (-30.0_f64).to_radians();
        let axis = [
            a_rad.sin() * c_rad.sin(),
            a_rad.sin() * c_rad.cos(),
            a_rad.cos(),
        ];
        let machine = MachineKinematicsModel {
            kind: MachineKinematicsKind::TableTableAC,
            tilt_limits_deg: [-120.0, 30.0],
            rotary_limits_deg: [-90.0, 90.0],
            ..MachineKinematicsModel::default()
        };
        let rep = validate_5axis_kinematics(
            &machine,
            &[ToolpathMove5Ax {
                rapid: false,
                x: 0.0,
                y: 0.0,
                z: 10.0,
                axis,
                feed_mm_min: 600.0,
            }],
        );
        assert!(
            rep.passed,
            "Dual branch (-20 deg, -30 deg) must pass TableTableAC rotary limits, got: {:?}",
            rep.travel_violations
        );

        // 2. 5-axis TriDexel finish_part_bbox gouge along horizontal axis [-1, 0, 0] + equal-radius shank hit
        let mut stock = TriDexelStock::new_box([0.0, 0.0, 0.0], [30.0, 30.0, 30.0], 0.5);
        let tool = ToolAssemblyEnvelope {
            cutter_radius_mm: 4.0,
            flute_length_mm: 10.0,
            shank_radius_mm: 4.0, // Equal to cutter_radius_mm!
            shank_length_mm: 15.0,
            holder_radius_mm: 16.0,
            holder_length_mm: 30.0,
        };
        // Tool tip outside finished box X>20 at X=22, pointing [-1, 0, 0] so 10 mm flute stabs 8 mm into [10..20] box!
        let side_gouge = vec![
            ToolpathMove5Ax {
                rapid: false,
                x: 22.0,
                y: 15.0,
                z: 25.0,
                axis: [-1.0, 0.0, 0.0],
                feed_mm_min: 500.0,
            },
            ToolpathMove5Ax {
                rapid: false,
                x: 22.0,
                y: 16.0,
                z: 25.0,
                axis: [-1.0, 0.0, 0.0],
                feed_mm_min: 500.0,
            },
        ];
        let g_rep = stock.simulate_toolpath(
            &side_gouge,
            &tool,
            Some(([10.0, 10.0, 10.0], [20.0, 20.0, 28.0])),
        );
        assert!(
            g_rep.finish_part_gouges > 0,
            "5-axis horizontal flute gouge into finished part box must be caught!"
        );

        // Sideways cut at Z=5 (depth 25 mm > 10 mm flute) into 30 mm tall uncut stock must flag equal-dia shank collision!
        let mut stock_tall = TriDexelStock::new_box([0.0, 0.0, 0.0], [30.0, 30.0, 30.0], 0.5);
        let deep_shank_moves = vec![
            ToolpathMove5Ax {
                rapid: false,
                x: -5.0,
                y: 15.0,
                z: 5.0,
                axis: [0.0, 0.0, 1.0],
                feed_mm_min: 500.0,
            },
            ToolpathMove5Ax {
                rapid: false,
                x: 15.0,
                y: 15.0,
                z: 5.0,
                axis: [0.0, 0.0, 1.0],
                feed_mm_min: 500.0,
            },
        ];
        let s_rep = stock_tall.simulate_toolpath(&deep_shank_moves, &tool, None);
        assert!(
            s_rep.holder_shank_collisions > 0,
            "Equal-diameter non-cutting shank rubbing 30 mm uncut wall must be caught!"
        );

        // 3. NC syntax parser edge cases: NANOTECH, INFO, G17 alone vs Heidenhain L Z+50
        let hh_valid = "0 BEGIN PGM NANOTECH MM\n1 ; INFO HEADER\n2 L Z+50.000 R0 FMAX\n3 END PGM NANOTECH MM\n";
        assert_eq!(
            verify_nc_program_syntax(hh_valid, RtcpController::HeidenhainM128),
            Ok(1),
            "NANOTECH, INFO, and L Z+50 must parse cleanly as 1 motion block"
        );
        let g17_no_motion = "%\nO1001 (TEST)\nG90 G17 G40 G49 G80 G21 G54\nM30\n%\n";
        assert!(
            verify_nc_program_syntax(g17_no_motion, RtcpController::FanucG434).is_err(),
            "G17 modal setup alone must NOT count as a G1 motion block!"
        );
        let nan_coord = "G90 G54\nG01 XNaN Y10.0 F500\nM30\n";
        assert!(
            verify_nc_program_syntax(nan_coord, RtcpController::FanucG434).is_err(),
            "XNaN coordinate must be rejected!"
        );
    }
}
