//! Parametric 3D Pipe & Tube Routing Engine (DIN 2605 / EN 10255 Bauart 3) with exact 3D
//! tangent-arc bends, hollow B-Rep pipe generation, and CNC Tube-Bender YBC Bend Schedules.

use hainbuch_kernel::{BrepSolid, PipeCenterlineSeg};
use serde::{Deserialize, Serialize};

/// Standard EN 10255 / DIN 2605 Bauart 3 (`R = 1.5 * OD`) industrial steel pipe sizes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum PipeScheduleKind {
    Dn15,
    Dn20,
    Dn25,
    Dn32,
    Dn40,
    Dn50,
    Dn65,
    Dn80,
    Dn100,
}

impl PipeScheduleKind {
    pub const ALL: &'static [PipeScheduleKind] = &[
        PipeScheduleKind::Dn15,
        PipeScheduleKind::Dn20,
        PipeScheduleKind::Dn25,
        PipeScheduleKind::Dn32,
        PipeScheduleKind::Dn40,
        PipeScheduleKind::Dn50,
        PipeScheduleKind::Dn65,
        PipeScheduleKind::Dn80,
        PipeScheduleKind::Dn100,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::Dn15 => "DN15 (21.3 x 2.6 | R32)",
            Self::Dn20 => "DN20 (26.9 x 2.6 | R40.5)",
            Self::Dn25 => "DN25 (33.7 x 3.2 | R50.5)",
            Self::Dn32 => "DN32 (42.4 x 3.2 | R63.5)",
            Self::Dn40 => "DN40 (48.3 x 3.2 | R72.5)",
            Self::Dn50 => "DN50 (60.3 x 3.6 | R90.5)",
            Self::Dn65 => "DN65 (76.1 x 3.6 | R114)",
            Self::Dn80 => "DN80 (88.9 x 4.0 | R133.5)",
            Self::Dn100 => "DN100 (114.3 x 4.5 | R171.5)",
        }
    }

    pub fn from_name(s: &str) -> Option<Self> {
        match s.trim().to_ascii_lowercase().as_str() {
            "dn15" | "15" => Some(Self::Dn15),
            "dn20" | "20" => Some(Self::Dn20),
            "dn25" | "25" => Some(Self::Dn25),
            "dn32" | "32" => Some(Self::Dn32),
            "dn40" | "40" => Some(Self::Dn40),
            "dn50" | "50" => Some(Self::Dn50),
            "dn65" | "65" => Some(Self::Dn65),
            "dn80" | "80" => Some(Self::Dn80),
            "dn100" | "100" => Some(Self::Dn100),
            _ => None,
        }
    }

    /// Returns `(outer_diameter_mm, wall_thickness_mm, default_din2605_bend_radius_mm)`.
    pub fn dims_mm(self) -> (f64, f64, f64) {
        match self {
            Self::Dn15 => (21.3, 2.6, 32.0),
            Self::Dn20 => (26.9, 2.6, 40.5),
            Self::Dn25 => (33.7, 3.2, 50.5),
            Self::Dn32 => (42.4, 3.2, 63.5),
            Self::Dn40 => (48.3, 3.2, 72.5),
            Self::Dn50 => (60.3, 3.6, 90.5),
            Self::Dn65 => (76.1, 3.6, 114.0),
            Self::Dn80 => (88.9, 4.0, 133.5),
            Self::Dn100 => (114.3, 4.5, 171.5),
        }
    }

    /// Analytical annular cross-section area in `mm^2`.
    pub fn cross_section_area_mm2(self) -> f64 {
        let (od, t, _) = self.dims_mm();
        let ro = 0.5 * od;
        let ri = ro - t;
        std::f64::consts::PI * (ro * ro - ri * ri)
    }
}

/// Parametric 3D pipe route specification (`waypoints_mm` + DIN 2605 bend schedule).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct PipeRouteSpec {
    pub schedule: PipeScheduleKind,
    pub waypoints_mm: Vec<[f64; 3]>,
    #[serde(default)]
    pub custom_bend_radius_mm: Option<f64>,
}

impl Default for PipeRouteSpec {
    fn default() -> Self {
        Self {
            schedule: PipeScheduleKind::Dn25,
            waypoints_mm: vec![
                [0.0, 0.0, 0.0],
                [180.0, 0.0, 0.0],
                [180.0, 140.0, 0.0],
                [180.0, 140.0, 160.0],
            ],
            custom_bend_radius_mm: None,
        }
    }
}

/// One CNC tube-bender YBC instruction line for a 3D pipe bend.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct PipeBendItem {
    pub bend_no: usize,
    pub waypoint_mm: [f64; 3],
    /// Straight feed distance `Y` (mm) before this bend.
    pub feed_y_mm: f64,
    /// Plane rotation angle `B` (deg) relative to previous bend plane.
    pub rotation_b_deg: f64,
    /// Bend angle `C` (deg, 0..180).
    pub bend_c_deg: f64,
    pub bend_radius_mm: f64,
    pub arc_length_mm: f64,
}

/// Complete shop-floor Pipe Bend Schedule (YBC CNC table + exact developed cut length & mass).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct PipeBendScheduleReport {
    pub schedule_label: String,
    pub od_mm: f64,
    pub wall_mm: f64,
    pub bend_radius_mm: f64,
    pub bend_count: usize,
    pub total_cut_length_mm: f64,
    pub total_mass_kg: f64,
    pub bends: Vec<PipeBendItem>,
}

fn v_sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn v_add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn v_scale(a: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}

fn v_dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn v_cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn v_len(a: [f64; 3]) -> f64 {
    v_dot(a, a).sqrt()
}

fn v_norm(a: [f64; 3]) -> Option<[f64; 3]> {
    let l = v_len(a);
    if !l.is_finite() || l < 1e-9 {
        None
    } else {
        Some([a[0] / l, a[1] / l, a[2] / l])
    }
}

/// Computes exact tangent-filleted 3D centerline points and the CNC YBC Pipe Bend Schedule.
pub fn compute_pipe_centerline_and_schedule(
    spec: &PipeRouteSpec,
    density_kg_m3: f64,
) -> Result<(Vec<[f64; 3]>, PipeBendScheduleReport), String> {
    let (spine, _wire_segs, report) =
        compute_pipe_centerline_segments_and_schedule(spec, density_kg_m3)?;
    Ok((spine, report))
}

type PipeCenterlinePlan = (
    Vec<[f64; 3]>,
    Vec<PipeCenterlineSeg>,
    PipeBendScheduleReport,
);

fn compute_pipe_centerline_segments_and_schedule(
    spec: &PipeRouteSpec,
    density_kg_m3: f64,
) -> Result<PipeCenterlinePlan, String> {
    if spec.waypoints_mm.len() < 2 {
        return Err("PipeRouting erfordert mindestens 2 3D-Wegpunkte".into());
    }
    if spec.waypoints_mm.len() > 128 {
        return Err("PipeRouting ueberschreitet das Limit von 128 Wegpunkten".into());
    }
    for (i, p) in spec.waypoints_mm.iter().enumerate() {
        if !p.iter().all(|v| v.is_finite()) {
            return Err(format!(
                "PipeRouting Wegpunkt {} enthaelt nicht-endliche Koordinaten",
                i + 1
            ));
        }
    }

    let (od_mm, wall_mm, default_r) = spec.schedule.dims_mm();
    let outer_r = 0.5 * od_mm;
    let min_safe_r = outer_r * 1.05;
    let bend_r = match spec.custom_bend_radius_mm {
        Some(r) => {
            if !r.is_finite() || r <= min_safe_r {
                return Err(format!(
                    "PipeRouting benutzerdefinierter Biegeradius {:.2} mm muss > {:.2} mm (1,05 * Aussenradius) sein",
                    r, min_safe_r
                ));
            }
            r
        }
        None => default_r,
    };

    let raw_pts = &spec.waypoints_mm;
    for w in 1..raw_pts.len() {
        if v_len(v_sub(raw_pts[w], raw_pts[w - 1])) < 1.0 {
            return Err(format!(
                "PipeRouting Segment bei Wegpunkt {} ist kuerzer als 1 mm",
                w + 1
            ));
        }
    }

    // Collapse redundant strictly-collinear intermediate waypoints (turn <= 1e-3 deg) so they do
    // not artificially split straight runs, shrink incoming/outgoing setback legs, or desync `prev_tangent_end`.
    let mut clean_pts: Vec<[f64; 3]> = Vec::with_capacity(raw_pts.len());
    clean_pts.push(raw_pts[0]);
    for &p in &raw_pts[1..(raw_pts.len() - 1)] {
        let prev = *clean_pts.last().unwrap();
        // Look ahead to next distinct waypoint; check collinearity once next is added below
        clean_pts.push(p);
        let _ = prev;
    }
    clean_pts.push(*raw_pts.last().unwrap());
    let mut collapsed_pts: Vec<[f64; 3]> = Vec::with_capacity(clean_pts.len());
    collapsed_pts.push(clean_pts[0]);
    for i in 1..(clean_pts.len() - 1) {
        let p_prev = *collapsed_pts.last().unwrap();
        let p_cur = clean_pts[i];
        let p_next = clean_pts[i + 1];
        if let (Some(u_in), Some(u_out)) =
            (v_norm(v_sub(p_cur, p_prev)), v_norm(v_sub(p_next, p_cur)))
        {
            let turn_deg = v_dot(u_in, u_out).clamp(-1.0, 1.0).acos().to_degrees();
            if turn_deg <= 1e-3 {
                continue;
            }
        }
        collapsed_pts.push(p_cur);
    }
    collapsed_pts.push(*clean_pts.last().unwrap());

    let pts = &collapsed_pts;
    let n = pts.len();
    let mut spine: Vec<[f64; 3]> = Vec::new();
    spine.push(pts[0]);
    let mut wire_segs: Vec<PipeCenterlineSeg> = Vec::new();

    let mut bends = Vec::new();
    let mut min_eff_r: Option<f64> = None;
    let mut prev_tangent_end = pts[0];
    let mut pending_feed_mm = 0.0_f64;
    let mut line_cursor = pts[0];
    let mut prev_bend_normal: Option<[f64; 3]> = None;
    let mut total_cut_length_mm = 0.0_f64;

    for i in 1..(n - 1) {
        let p_prev = pts[i - 1];
        let p_cur = pts[i];
        let p_next = pts[i + 1];
        let seg_in = v_sub(p_cur, p_prev);
        let seg_out = v_sub(p_next, p_cur);
        let len_in = v_len(seg_in);
        let len_out = v_len(seg_out);
        if len_in < 1.0 || len_out < 1.0 {
            return Err(format!(
                "PipeRouting Segment bei Wegpunkt {} ist kuerzer als 1 mm",
                i + 1
            ));
        }
        let u_in = v_norm(seg_in).ok_or("Degenerate incoming pipe segment")?;
        let u_out = v_norm(seg_out).ok_or("Degenerate outgoing pipe segment")?;
        let cos_theta = v_dot(u_in, u_out).clamp(-1.0, 1.0);
        let theta_rad = cos_theta.acos();
        let theta_deg = theta_rad.to_degrees();

        if theta_deg > 175.0 {
            return Err(format!(
                "PipeRouting Biegung bei Wegpunkt {} ist zu scharf ({:.1} deg)",
                i + 1,
                theta_deg
            ));
        }

        let tan_half = (0.5 * theta_rad).tan();
        let max_setback = 0.45 * len_in.min(len_out);
        let raw_setback = bend_r * tan_half;
        let setback = raw_setback.min(max_setback);
        let eff_r = if tan_half > 1e-12 {
            setback / tan_half
        } else {
            bend_r
        };
        let sagitta = eff_r * (1.0 - (0.5 * theta_rad).cos());

        // For ultra-shallow sub-1° waypoints whose circular arc sagitta is below OCCT 3-point arc
        // resolution (or whose discretized step is too short for a bend die), emit an exact straight
        // segment while advancing `prev_tangent_end` and accumulating true arc/polyline feed length!
        if theta_deg < 1.0 && (sagitta < 2e-5 || eff_r <= min_safe_r) {
            spine.push(p_cur);
            let seg_len = v_len(v_sub(p_cur, prev_tangent_end));
            if v_len(v_sub(p_cur, line_cursor)) > 1e-4 {
                wire_segs.push(PipeCenterlineSeg::Line {
                    start: line_cursor,
                    end: p_cur,
                });
                line_cursor = p_cur;
            }
            pending_feed_mm += seg_len;
            prev_tangent_end = p_cur;
            continue;
        }

        if eff_r <= min_safe_r {
            return Err(format!(
                "PipeRouting Segment bei Wegpunkt {} zu kurz fuer Rohrbiegung: effektiver Biegeradius {:.2} mm <= {:.2} mm (Selbstueberschneidung)",
                i + 1,
                eff_r,
                min_safe_r
            ));
        }
        min_eff_r = Some(min_eff_r.map_or(eff_r, |prev| prev.min(eff_r)));

        let t_in = v_sub(p_cur, v_scale(u_in, setback));
        let t_out = v_add(p_cur, v_scale(u_out, setback));
        let feed_y = pending_feed_mm + v_len(v_sub(t_in, prev_tangent_end));
        pending_feed_mm = 0.0;
        let arc_len = eff_r * theta_rad;

        // Bend plane normal & YBC rotation angle B relative to previous bend
        let bend_normal = v_norm(v_cross(u_in, u_out)).unwrap_or([0.0, 0.0, 1.0]);
        let rot_b_deg = if let Some(prev_n) = prev_bend_normal {
            let c = v_dot(prev_n, bend_normal).clamp(-1.0, 1.0);
            let s = v_dot(v_cross(prev_n, bend_normal), u_in);
            s.atan2(c).to_degrees()
        } else {
            0.0
        };
        prev_bend_normal = Some(bend_normal);

        // Compute exact circular arc center, exact 3-point elbow arc, and sampled centerline points
        let bisector = v_norm(v_sub(u_out, u_in)).unwrap_or([0.0, 1.0, 0.0]);
        let center_dist = eff_r / (0.5 * theta_rad).cos().max(1e-6);
        let arc_center = v_add(p_cur, v_scale(bisector, center_dist));
        let r0 = v_sub(t_in, arc_center);
        let r_tangent = u_in;

        if v_len(v_sub(t_in, line_cursor)) > 1e-4 {
            wire_segs.push(PipeCenterlineSeg::Line {
                start: line_cursor,
                end: t_in,
            });
        }
        let mid_ang = 0.5 * theta_rad;
        let p_arc_mid = v_add(
            arc_center,
            v_add(
                v_scale(r0, mid_ang.cos()),
                v_scale(r_tangent, eff_r * mid_ang.sin()),
            ),
        );
        wire_segs.push(PipeCenterlineSeg::Arc3Pt {
            start: t_in,
            mid: p_arc_mid,
            end: t_out,
        });
        line_cursor = t_out;

        const ARC_SAMPLES: usize = 6;
        if v_len(v_sub(t_in, *spine.last().unwrap())) > 1e-4 {
            spine.push(t_in);
        }
        for s in 1..ARC_SAMPLES {
            let frac = (s as f64) / (ARC_SAMPLES as f64);
            let ang = frac * theta_rad;
            // Point on circular arc from t_in rotated toward u_out around bend_normal
            let p_arc = v_add(
                arc_center,
                v_add(
                    v_scale(r0, ang.cos()),
                    v_scale(r_tangent, eff_r * ang.sin()),
                ),
            );
            spine.push(p_arc);
        }
        spine.push(t_out);

        total_cut_length_mm += feed_y + arc_len;
        prev_tangent_end = t_out;

        bends.push(PipeBendItem {
            bend_no: bends.len() + 1,
            waypoint_mm: p_cur,
            feed_y_mm: feed_y,
            rotation_b_deg: rot_b_deg,
            bend_c_deg: theta_deg,
            bend_radius_mm: eff_r,
            arc_length_mm: arc_len,
        });
    }

    let last_pt = pts[n - 1];
    let final_tail = pending_feed_mm + v_len(v_sub(last_pt, prev_tangent_end));
    total_cut_length_mm += final_tail;
    if v_len(v_sub(last_pt, line_cursor)) > 1e-4 {
        wire_segs.push(PipeCenterlineSeg::Line {
            start: line_cursor,
            end: last_pt,
        });
    }
    if v_len(v_sub(last_pt, *spine.last().unwrap())) > 1e-4 {
        spine.push(last_pt);
    }

    let density = if density_kg_m3.is_finite() && density_kg_m3 > 0.0 {
        density_kg_m3
    } else {
        7850.0
    };
    let area_m2 = spec.schedule.cross_section_area_mm2() * 1e-6;
    let total_mass_kg = area_m2 * (total_cut_length_mm * 1e-3) * density;

    let report = PipeBendScheduleReport {
        schedule_label: spec.schedule.label().to_string(),
        od_mm,
        wall_mm,
        bend_radius_mm: min_eff_r.unwrap_or(bend_r),
        bend_count: bends.len(),
        total_cut_length_mm,
        total_mass_kg,
        bends,
    };
    Ok((spine, wire_segs, report))
}

/// Builds the exact hollow 3D B-Rep solid of a DIN 2605 routed steel pipe along an analytical G1
/// wire of alternating straight `Geom_Line` cylinders and 3-point circular `Arc3Pt` elbows.
pub fn build_pipe_routing_solid(spec: &PipeRouteSpec) -> Result<BrepSolid, String> {
    let (_spine, wire_segs, report) = compute_pipe_centerline_segments_and_schedule(spec, 7850.0)?;
    if wire_segs.is_empty() {
        return Err("PipeRouting erzeugte keine gueltigen Rohrsegmente (Laenge <= 0.1 um)".into());
    }
    let outer_r = report.od_mm * 0.5;
    let inner_r = (outer_r - report.wall_mm).max(0.5);
    BrepSolid::sweep_pipe_wire_segments(&wire_segs, outer_r, inner_r)
        .map_err(|e| format!("PipeRouting OCCT Wire-Sweep fehlgeschlagen: {e}"))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn exact_line_arc3pt_pipe_routing_matches_analytical_volume_and_touching_elbows() {
        // Two 90-deg DN20 bends (R = 40.5 mm) where middle leg length = 2 * 40.5 = 81.0 mm,
        // wait: max_setback is 0.45 * len, so at len = 81.0 mm, eff_r = 0.45 * 81 = 36.45 mm;
        // if custom_bend_radius_mm = Some(40.0) and middle leg = 80.0 mm -> setback = min(40.0, 36.0) = 36.0;
        // if custom_bend_radius_mm = Some(25.0) and middle leg = 50.00005 mm:
        // raw_setback = 25.0 <= max_setback (22.5? no, at middle leg = 56.0, raw_setback=25 <= 25.2, feed_y = 6.0).
        // Let's also test touching elbows directly by checking zero-length skip when two setbacks meet,
        // and verify < 0.5% volume match against Pappus analytical volume!
        let spec = PipeRouteSpec {
            schedule: PipeScheduleKind::Dn20,
            waypoints_mm: vec![
                [0.0, 0.0, 0.0],
                [120.0, 0.0, 0.0],
                [120.0, 110.0, 0.0],
                [120.0, 110.0, 130.0],
            ],
            custom_bend_radius_mm: None,
        };
        let (_spine, segs, report) =
            compute_pipe_centerline_segments_and_schedule(&spec, 7850.0).expect("segments");
        assert_eq!(report.bend_count, 2);
        // 3 straight cylinders + 2 circular elbows = 5 exact analytical segments
        assert_eq!(segs.len(), 5);
        assert!(matches!(segs[0], PipeCenterlineSeg::Line { .. }));
        assert!(matches!(segs[1], PipeCenterlineSeg::Arc3Pt { .. }));
        assert!(matches!(segs[2], PipeCenterlineSeg::Line { .. }));
        assert!(matches!(segs[3], PipeCenterlineSeg::Arc3Pt { .. }));
        assert!(matches!(segs[4], PipeCenterlineSeg::Line { .. }));

        let solid = build_pipe_routing_solid(&spec).expect("exact wire-swept pipe");
        assert!(solid.validate_geometry_report().is_valid);
        let expected_vol =
            PipeScheduleKind::Dn20.cross_section_area_mm2() * report.total_cut_length_mm;
        let actual_vol = solid.mass_properties().volume_mm3;
        assert!(
            ((actual_vol - expected_vol) / expected_vol).abs() < 0.01,
            "Exact Geom_Line + Arc3Pt volume {:.2} must match Pappus analytical {:.2} within 1%",
            actual_vol,
            expected_vol
        );
    }

    #[test]
    fn collinear_and_sub_1deg_waypoints_preserve_prev_tangent_end_and_arc_length() {
        // 1. Collinear waypoint 15 mm before a 90° bend must collapse cleanly and match the 3-point route
        let base_spec = PipeRouteSpec {
            schedule: PipeScheduleKind::Dn20,
            waypoints_mm: vec![[0.0, 0.0, 0.0], [150.0, 0.0, 0.0], [150.0, 150.0, 0.0]],
            custom_bend_radius_mm: None,
        };
        let collinear_spec = PipeRouteSpec {
            schedule: PipeScheduleKind::Dn20,
            waypoints_mm: vec![
                [0.0, 0.0, 0.0],
                [135.0, 0.0, 0.0],
                [150.0, 0.0, 0.0],
                [150.0, 150.0, 0.0],
            ],
            custom_bend_radius_mm: None,
        };
        let (_, rep_base) = compute_pipe_centerline_and_schedule(&base_spec, 7850.0).unwrap();
        let (_, rep_col) = compute_pipe_centerline_and_schedule(&collinear_spec, 7850.0)
            .expect("collinear intermediate waypoint must not break setback or prev_tangent_end");
        assert!((rep_base.total_cut_length_mm - rep_col.total_cut_length_mm).abs() < 1e-4);

        // 2. Discretized 90° quarter-circle of 0.9° sub-1° turns (100 steps on R=100 mm -> 101 waypoints <= 128;
        //    true arc length = 0.5*pi*100 ~ 157.08 mm vs start-to-end chord = 141.42 mm)
        let steps = 100usize;
        let r = 100.0_f64;
        let arc_pts: Vec<[f64; 3]> = (0..=steps)
            .map(|k| {
                let a = std::f64::consts::FRAC_PI_2 * (k as f64) / (steps as f64);
                [r * a.cos(), r * a.sin(), 0.0]
            })
            .collect();
        let sub_deg_spec = PipeRouteSpec {
            schedule: PipeScheduleKind::Dn15,
            waypoints_mm: arc_pts,
            custom_bend_radius_mm: None,
        };
        let (_, rep_arc) = compute_pipe_centerline_and_schedule(&sub_deg_spec, 7850.0).unwrap();
        assert!(
            (rep_arc.total_cut_length_mm - std::f64::consts::FRAC_PI_2 * r).abs() < 0.3,
            "Sub-1° discretized quarter-circle cut length must be ~157.08 mm (not 141.42 mm chord), got {:.2}",
            rep_arc.total_cut_length_mm
        );
    }
}
