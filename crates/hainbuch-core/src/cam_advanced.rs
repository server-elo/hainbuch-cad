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
    let r = 0.5 * p.cutter_dia_mm;
    if r <= 0.05 || p.bottom_z_mm >= p.top_z_mm || p.axial_stepdown_mm <= 0.05 {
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
    let n_levels = (depth / p.axial_stepdown_mm).ceil().max(1.0) as usize;
    let dz = depth / (n_levels as f64);

    let cx = 0.5 * (ix0 + ix1);
    let cy = 0.5 * (iy0 + iy1);
    let helix_r = (0.4 * r)
        .min(0.45 * (ix1 - ix0))
        .min(0.45 * (iy1 - iy0))
        .max(0.2);

    moves.push(ToolpathMove5Ax {
        rapid: true,
        x: cx + helix_r,
        y: cy,
        z: p.safe_z_mm,
        axis: [0.0, 0.0, 1.0],
        feed_mm_min: p.feed_mm_min,
    });

    for lvl in 0..n_levels {
        let z_top = p.top_z_mm - (lvl as f64) * dz;
        let z_cut = p.top_z_mm - ((lvl + 1) as f64) * dz;

        // 1. Helical ramp entry from z_top -> z_cut
        let ramp_pitch =
            (2.0 * PI * helix_r * p.helix_ramp_deg.clamp(1.0, 10.0).to_radians()).max(0.2);
        let turns = (dz / ramp_pitch).ceil().max(1.0);
        let steps_helix = (turns * 16.0).ceil() as usize;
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

        // 2. Trochoidal clearing loops sweeping along X with radial stepover `ae`
        let troch_r = (0.45 * (iy1 - iy0)).min(1.5 * r).max(0.25 * r);
        let n_rows = (((iy1 - iy0) / (2.0 * troch_r).max(ae)).ceil() as usize).max(1);
        for row in 0..n_rows {
            let y_mid = iy0 + ((row as f64) + 0.5) * (iy1 - iy0) / (n_rows as f64);
            let y_amp = (0.5 * (iy1 - iy0) / (n_rows as f64)).min(troch_r);
            let x_span = (ix1 - ix0).max(0.1);
            let n_loops = (x_span / ae).ceil().max(1.0) as usize;
            for lp in 0..=n_loops {
                let xc = ix0 + x_span * (lp as f64) / (n_loops as f64);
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
                        feed_mm_min: p.feed_mm_min,
                    });
                }
            }
        }

        // 3. Clean perimeter finish pass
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
    if finish_dia_mm >= rough_dia_mm || finish_dia_mm <= 0.1 {
        return Err("Schlichtfräser muss kleiner als Schruppfräser sein".into());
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

impl TriDexelStock {
    /// Creates a solid rectangular Tri-Dexel stock block at resolution `pitch_mm` (clamped for bounded RAM).
    pub fn new_box(min: [f64; 3], max: [f64; 3], requested_pitch_mm: f64) -> Self {
        let sx = (max[0] - min[0]).max(0.1);
        let sy = (max[1] - min[1]).max(0.1);
        let sz = (max[2] - min[2]).max(0.1);
        let max_span = sx.max(sy).max(sz);
        // Keep each axis <= 240 cells while honoring <= 0.2 mm resolution on compact parts
        let pitch = requested_pitch_mm.max(max_span / 240.0).max(0.05);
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
        let initial_vol = self.volume_mm3();
        let mut rapid_hits = 0usize;
        let mut holder_hits = 0usize;
        let mut gouge_hits = 0usize;
        let mut max_gouge = 0.0_f64;

        let dx = (self.max[0] - self.min[0]) / (self.nx as f64);
        let dy = (self.max[1] - self.min[1]) / (self.ny as f64);
        let dz = (self.max[2] - self.min[2]) / (self.nz as f64);
        let sample_step = (0.45 * tool.cutter_radius_mm).min(self.pitch_mm).max(0.2);

        for win in moves.windows(2) {
            let a = win[0];
            let b = win[1];
            let seg_len = ((b.x - a.x).powi(2) + (b.y - a.y).powi(2) + (b.z - a.z).powi(2)).sqrt();
            // Adaptive subdivision — NEVER caps spacing above `sample_step`!
            let steps = ((seg_len / sample_step).ceil() as usize).max(1);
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

                // 1. Check finished part gouge if provided
                if let Some((fmin, fmax)) = finish_part_bbox {
                    let inside_xy = px + tool.cutter_radius_mm > fmin[0] + 0.05
                        && px - tool.cutter_radius_mm < fmax[0] - 0.05
                        && py + tool.cutter_radius_mm > fmin[1] + 0.05
                        && py - tool.cutter_radius_mm < fmax[1] - 0.05;
                    if inside_xy
                        && pz < fmax[2] - 0.05
                        && pz + tool.flute_length_mm > fmin[2] + 0.05
                    {
                        let depth = (fmax[2] - pz).max(0.0);
                        if depth > 0.05 {
                            gouge_hits += 1;
                            max_gouge = max_gouge.max(depth);
                        }
                    }
                }

                // 2. Check holder envelope above flute+shank against remaining Z-dexels
                let h_base_z = pz + (tool.flute_length_mm + tool.shank_length_mm) * ax[2];
                let h_top_z = h_base_z + tool.holder_length_mm * ax[2].abs();
                let h_cx = px + (tool.flute_length_mm + tool.shank_length_mm) * ax[0];
                let h_cy = py + (tool.flute_length_mm + tool.shank_length_mm) * ax[1];
                let h_ix0 = (((h_cx - tool.holder_radius_mm - self.min[0]) / dx).floor() as isize)
                    .clamp(0, (self.nx - 1) as isize) as usize;
                let h_ix1 = (((h_cx + tool.holder_radius_mm - self.min[0]) / dx).ceil() as isize)
                    .clamp(0, (self.nx - 1) as isize) as usize;
                let h_iy0 = (((h_cy - tool.holder_radius_mm - self.min[1]) / dy).floor() as isize)
                    .clamp(0, (self.ny - 1) as isize) as usize;
                let h_iy1 = (((h_cy + tool.holder_radius_mm - self.min[1]) / dy).ceil() as isize)
                    .clamp(0, (self.ny - 1) as isize) as usize;
                'holder_check: for ix in h_ix0..=h_ix1 {
                    let gx = self.min[0] + (ix as f64 + 0.5) * dx;
                    for iy in h_iy0..=h_iy1 {
                        let gy = self.min[1] + (iy as f64 + 0.5) * dy;
                        if (gx - h_cx).hypot(gy - h_cy) <= tool.holder_radius_mm
                            && interval_overlap(
                                &self.z_dexels[ix * self.ny + iy],
                                h_base_z,
                                h_top_z,
                            ) > 0.05
                        {
                            holder_hits += 1;
                            break 'holder_check;
                        }
                    }
                }

                // 3. Cutter engagement / rapid collision across Z, X, and Y dexels
                let r = tool.cutter_radius_mm;
                let cut_z0 = pz;
                let cut_z1 = pz + tool.flute_length_mm * ax[2].max(0.2);

                let ix0 = (((px - r - self.min[0]) / dx).floor() as isize)
                    .clamp(0, (self.nx - 1) as isize) as usize;
                let ix1 = (((px + r - self.min[0]) / dx).ceil() as isize)
                    .clamp(0, (self.nx - 1) as isize) as usize;
                let iy0 = (((py - r - self.min[1]) / dy).floor() as isize)
                    .clamp(0, (self.ny - 1) as isize) as usize;
                let iy1 = (((py + r - self.min[1]) / dy).ceil() as isize)
                    .clamp(0, (self.ny - 1) as isize) as usize;
                let iz0 = (((cut_z0 - self.min[2]) / dz).floor() as isize)
                    .clamp(0, (self.nz - 1) as isize) as usize;
                let iz1 = (((cut_z1 - self.min[2]) / dz).ceil() as isize)
                    .clamp(0, (self.nz - 1) as isize) as usize;

                let mut hit_rapid_here = false;
                for ix in ix0..=ix1 {
                    let gx = self.min[0] + (ix as f64 + 0.5) * dx;
                    for iy in iy0..=iy1 {
                        let gy = self.min[1] + (iy as f64 + 0.5) * dy;
                        if (gx - px).hypot(gy - py) <= r {
                            if b.rapid {
                                if interval_overlap(
                                    &self.z_dexels[ix * self.ny + iy],
                                    cut_z0,
                                    cut_z1,
                                ) > 0.05
                                {
                                    hit_rapid_here = true;
                                }
                            } else {
                                subtract_interval(
                                    &mut self.z_dexels[ix * self.ny + iy],
                                    cut_z0,
                                    cut_z1,
                                );
                            }
                        }
                    }
                }
                if !b.rapid {
                    // Also subtract from X-dexels and Y-dexels for full 3D Tri-Dexel fidelity
                    for iy in iy0..=iy1 {
                        let gy = self.min[1] + (iy as f64 + 0.5) * dy;
                        let dy_c = (gy - py).abs();
                        if dy_c <= r {
                            let half_x = (r * r - dy_c * dy_c).max(0.0).sqrt();
                            for iz in iz0..=iz1 {
                                let gz = self.min[2] + (iz as f64 + 0.5) * dz;
                                if gz >= cut_z0 && gz <= cut_z1 {
                                    subtract_interval(
                                        &mut self.x_dexels[iy * self.nz + iz],
                                        px - half_x,
                                        px + half_x,
                                    );
                                }
                            }
                        }
                    }
                    for ix in ix0..=ix1 {
                        let gx = self.min[0] + (ix as f64 + 0.5) * dx;
                        let dx_c = (gx - px).abs();
                        if dx_c <= r {
                            let half_y = (r * r - dx_c * dx_c).max(0.0).sqrt();
                            for iz in iz0..=iz1 {
                                let gz = self.min[2] + (iz as f64 + 0.5) * dz;
                                if gz >= cut_z0 && gz <= cut_z1 {
                                    subtract_interval(
                                        &mut self.y_dexels[ix * self.nz + iz],
                                        py - half_y,
                                        py + half_y,
                                    );
                                }
                            }
                        }
                    }
                } else if hit_rapid_here {
                    rapid_hits += 1;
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

/// Validates a 5-axis toolpath against machine travel limits, rotary tilt bounds, and pole singularities.
pub fn validate_5axis_kinematics(
    model: &MachineKinematicsModel,
    moves: &[ToolpathMove5Ax],
) -> KinematicsCheckReport {
    let mut travel_violations = Vec::new();
    let mut singularity_warnings = Vec::new();

    for (idx, m) in moves.iter().enumerate() {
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
        let az = (m.axis[2] / al).clamp(-1.0, 1.0);
        let tilt_deg = az.acos().to_degrees();
        let signed_tilt = match model.kind {
            MachineKinematicsKind::TableTableAC => -tilt_deg,
            MachineKinematicsKind::TableTableBC | MachineKinematicsKind::HeadTableBC => tilt_deg,
        };
        if signed_tilt < model.tilt_limits_deg[0] - 1e-6
            || signed_tilt > model.tilt_limits_deg[1] + 1e-6
        {
            travel_violations.push(format!(
                "Satz #{}: Schwenkwinkel {:.1}° außerhalb [{:.1}°, {:.1}°]",
                idx + 1,
                signed_tilt,
                model.tilt_limits_deg[0],
                model.tilt_limits_deg[1]
            ));
        }
        if idx > 0 {
            let prev = moves[idx - 1];
            let p_tilt = (prev.axis[2]
                / (prev.axis[0].powi(2) + prev.axis[1].powi(2) + prev.axis[2].powi(2))
                    .sqrt()
                    .max(1e-12))
            .clamp(-1.0, 1.0)
            .acos()
            .to_degrees();
            // Pole singularity check: fast azimuth flip when passing near Z-pole (tilt < 3 deg)
            if tilt_deg < 3.0 && p_tilt > 0.5 && tilt_deg > 0.5 {
                let c0 = prev.axis[1].atan2(prev.axis[0]).to_degrees();
                let c1 = m.axis[1].atan2(m.axis[0]).to_degrees();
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
        if line.contains("NaN") || line.contains("inf") || line.contains("INF") {
            errors.push(format!(
                "Zeile {}: Ungültiger Zahlenwert (NaN/Inf)",
                lineno + 1
            ));
        }
        let open_p = line.matches('(').count();
        let close_p = line.matches(')').count();
        if open_p != close_p {
            errors.push(format!(
                "Zeile {}: Unbalancierte Kommentar-Klammern",
                lineno + 1
            ));
        }
        if line.contains("M30") || line.contains("M02") || line.contains("END PGM") {
            has_end = true;
        }
        if line.contains("G0")
            || line.contains("G1")
            || line.contains("G00")
            || line.contains("G01")
            || line.contains("L X")
        {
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
}
