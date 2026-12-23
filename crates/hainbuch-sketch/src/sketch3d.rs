//! Pure-Rust 3D parametric sketch model for 3D guide paths (`Line3D` chains,
//! C1-continuous 3D interpolating `Spline3D`, and exact analytical `Helix3D` springs/coils)
//! sampled into smooth 3D spine polylines ready for OpenCASCADE B-Spline / pipe / polygon sweeps.

use crate::MAX_SKETCH_DIM_MM;
use serde::{Deserialize, Serialize};

/// Maximum turns allowed on a single `Helix3D` entity (matches kernel DoS guard).
pub const MAX_HELIX_TURNS: f64 = 200.0;

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Sketch3D {
    pub entities: Vec<Sketch3DEntity>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum Sketch3DEntity {
    Line3D {
        start: [f64; 3],
        end: [f64; 3],
        #[serde(default)]
        construction: bool,
    },
    Spline3D {
        points: Vec<[f64; 3]>,
        #[serde(default)]
        closed: bool,
        #[serde(default)]
        construction: bool,
    },
    Helix3D {
        origin: [f64; 3],
        axis: [f64; 3],
        radius_mm: f64,
        pitch_mm: f64,
        turns: f64,
        #[serde(default)]
        right_hand: bool,
    },
}

impl Sketch3DEntity {
    pub fn is_construction(&self) -> bool {
        match self {
            Sketch3DEntity::Line3D { construction, .. }
            | Sketch3DEntity::Spline3D { construction, .. } => *construction,
            Sketch3DEntity::Helix3D { .. } => false,
        }
    }
}

impl Sketch3D {
    pub fn new() -> Self {
        Self::default()
    }

    /// Adds a validated 3D straight line segment between `start` and `end`.
    pub fn add_line(
        &mut self,
        start: [f64; 3],
        end: [f64; 3],
        construction: bool,
    ) -> Result<usize, String> {
        if !is_valid_xyz(start) || !is_valid_xyz(end) {
            return Err(format!(
                "Line3D endpoints must be finite and within ±{MAX_SKETCH_DIM_MM} mm"
            ));
        }
        let len = dist3(start, end);
        if !len.is_finite() || len < 1e-6 {
            return Err("Line3D endpoints must not be coincident".to_string());
        }
        let idx = self.entities.len();
        self.entities.push(Sketch3DEntity::Line3D {
            start,
            end,
            construction,
        });
        Ok(idx)
    }

    /// Adds a validated 3D smooth interpolating spline through `points`.
    /// Requires `>= 3` finite points when `closed == true`, or `>= 2` when open.
    pub fn add_spline(
        &mut self,
        points: &[[f64; 3]],
        closed: bool,
        construction: bool,
    ) -> Result<usize, String> {
        let min_pts = if closed { 3 } else { 2 };
        if points.len() < min_pts {
            return Err(format!(
                "{} Spline3D requires at least {min_pts} points (got {})",
                if closed { "Closed" } else { "Open" },
                points.len()
            ));
        }
        const MAX_SPLINE_3D_CONTROL_POINTS: usize = 512;
        if points.len() > MAX_SPLINE_3D_CONTROL_POINTS {
            return Err(format!(
                "Spline3D exceeds maximum control points ({} > {MAX_SPLINE_3D_CONTROL_POINTS})",
                points.len()
            ));
        }
        for (i, &p) in points.iter().enumerate() {
            if !is_valid_xyz(p) {
                return Err(format!(
                    "Spline3D point #{i} must be finite and within ±{MAX_SKETCH_DIM_MM} mm"
                ));
            }
        }
        let mut distinct: Vec<[f64; 3]> = Vec::with_capacity(points.len());
        for &p in points {
            if distinct.last().is_none_or(|&prev| dist3(prev, p) >= 1e-6) {
                distinct.push(p);
            }
        }
        if closed {
            while distinct.len() > 1
                && distinct
                    .last()
                    .is_some_and(|&last| dist3(distinct[0], last) < 1e-6)
            {
                distinct.pop();
            }
        }
        if distinct.len() < min_pts {
            return Err(format!(
                "{} Spline3D requires at least {min_pts} distinct non-coincident points (got {})",
                if closed { "Closed" } else { "Open" },
                distinct.len()
            ));
        }
        let idx = self.entities.len();
        self.entities.push(Sketch3DEntity::Spline3D {
            points: distinct,
            closed,
            construction,
        });
        Ok(idx)
    }

    /// Adds a validated analytical 3D helical spring / coil entity.
    pub fn add_helix(
        &mut self,
        origin: [f64; 3],
        axis: [f64; 3],
        radius_mm: f64,
        pitch_mm: f64,
        turns: f64,
        right_hand: bool,
    ) -> Result<usize, String> {
        if !is_valid_xyz(origin) {
            return Err(format!(
                "Helix3D origin must be finite and within ±{MAX_SKETCH_DIM_MM} mm"
            ));
        }
        let Some(unit_axis) = normalize3(axis) else {
            return Err("Helix3D axis must be finite and non-zero".to_string());
        };
        if !radius_mm.is_finite() || radius_mm <= 1e-3 || radius_mm > MAX_SKETCH_DIM_MM {
            return Err(format!(
                "Helix3D radius_mm ({radius_mm}) must be finite, > 1e-3 mm, and <= {MAX_SKETCH_DIM_MM} mm"
            ));
        }
        if !pitch_mm.is_finite() || pitch_mm <= 1e-3 || pitch_mm > MAX_SKETCH_DIM_MM {
            return Err(format!(
                "Helix3D pitch_mm ({pitch_mm}) must be finite, > 1e-3 mm, and <= {MAX_SKETCH_DIM_MM} mm"
            ));
        }
        if !turns.is_finite() || turns <= 1e-3 || turns > MAX_HELIX_TURNS {
            return Err(format!(
                "Helix3D turns ({turns}) must be finite, > 1e-3, and <= {MAX_HELIX_TURNS}"
            ));
        }
        let total_height = pitch_mm * turns;
        if !total_height.is_finite() || total_height > MAX_SKETCH_DIM_MM {
            return Err(format!(
                "Helix3D total height ({total_height} mm) exceeds ±{MAX_SKETCH_DIM_MM} mm"
            ));
        }
        let idx = self.entities.len();
        self.entities.push(Sketch3DEntity::Helix3D {
            origin,
            axis: unit_axis,
            radius_mm,
            pitch_mm,
            turns,
            right_hand,
        });
        Ok(idx)
    }

    /// Samples all non-construction 3D sketch entities into smooth 3D spine polylines
    /// ready for OCCT `sweep_pipe` / `sweep_polygon` / `sweep_bspline`:
    /// - Connected `Line3D` segments (endpoints within `1e-3 mm`) are chained into continuous polylines.
    /// - `Spline3D` entities are evaluated via centripetal Catmull-Rom cubic interpolation.
    /// - `Helix3D` entities are sampled analytically along their exact cylindrical helix.
    pub fn sample_spine_polylines(&self, samples_per_span: usize) -> Vec<Vec<[f64; 3]>> {
        const CHAIN_TOL_MM: f64 = 1e-3;
        let mut polylines: Vec<Vec<[f64; 3]>> = Vec::new();
        let mut line_segs: Vec<([f64; 3], [f64; 3])> = Vec::new();

        for ent in &self.entities {
            if ent.is_construction() {
                continue;
            }
            match ent {
                Sketch3DEntity::Line3D { start, end, .. } => {
                    if is_valid_xyz(*start) && is_valid_xyz(*end) && dist3(*start, *end) >= 1e-6 {
                        line_segs.push((*start, *end));
                    }
                }
                Sketch3DEntity::Spline3D { points, closed, .. } => {
                    let min_pts = if *closed { 3 } else { 2 };
                    if points.len() >= min_pts && points.iter().all(|&p| is_valid_xyz(p)) {
                        let mut sampled = evaluate_spline_3d(points, *closed, samples_per_span);
                        if *closed && sampled.len() >= 3 {
                            if let Some(&first) = sampled.first() {
                                sampled.push(first);
                            }
                        }
                        if sampled.len() >= 2 {
                            polylines.push(sampled);
                        }
                    }
                }
                Sketch3DEntity::Helix3D {
                    origin,
                    axis,
                    radius_mm,
                    pitch_mm,
                    turns,
                    right_hand,
                } => {
                    if let Some(sampled) = sample_helix_3d(
                        *origin,
                        *axis,
                        *radius_mm,
                        *pitch_mm,
                        *turns,
                        *right_hand,
                        samples_per_span,
                    ) {
                        polylines.push(sampled);
                    }
                }
            }
        }

        // Chain connected Line3D segments into continuous polylines (preserving order).
        if !line_segs.is_empty() {
            let mut used = vec![false; line_segs.len()];
            let mut line_chains: Vec<Vec<[f64; 3]>> = Vec::new();
            for seed in 0..line_segs.len() {
                if used[seed] {
                    continue;
                }
                used[seed] = true;
                let (s, e) = line_segs[seed];
                let mut chain = vec![s, e];

                // Extend forward from chain tail
                while let Some(&tail) = chain.last() {
                    let mut extended = false;
                    for (j, &(a, b)) in line_segs.iter().enumerate() {
                        if used[j] {
                            continue;
                        }
                        if dist3(tail, a) <= CHAIN_TOL_MM {
                            used[j] = true;
                            chain.push(b);
                            extended = true;
                            break;
                        } else if dist3(tail, b) <= CHAIN_TOL_MM {
                            used[j] = true;
                            chain.push(a);
                            extended = true;
                            break;
                        }
                    }
                    if !extended {
                        break;
                    }
                }

                // Extend backward from chain head
                loop {
                    let head = chain[0];
                    let mut extended = false;
                    for (j, &(a, b)) in line_segs.iter().enumerate() {
                        if used[j] {
                            continue;
                        }
                        if dist3(head, b) <= CHAIN_TOL_MM {
                            used[j] = true;
                            chain.insert(0, a);
                            extended = true;
                            break;
                        } else if dist3(head, a) <= CHAIN_TOL_MM {
                            used[j] = true;
                            chain.insert(0, b);
                            extended = true;
                            break;
                        }
                    }
                    if !extended {
                        break;
                    }
                }

                line_chains.push(chain);
            }
            // Prepend chained Line3D spines before Spline3D/Helix3D spines for deterministic ordering.
            line_chains.extend(polylines);
            return line_chains;
        }

        polylines
    }

    /// Computes total 3D curve arc length in mm across all non-construction entities.
    pub fn total_length_mm(&self) -> f64 {
        let mut total = 0.0_f64;
        for poly in self.sample_spine_polylines(36) {
            for w in poly.windows(2) {
                let d = dist3(w[0], w[1]);
                if d.is_finite() {
                    total += d;
                }
            }
        }
        total
    }

    /// Computes the 3D axis-aligned bounding box `([min_x, min_y, min_z], [max_x, max_y, max_z])`
    /// covering all sampled non-construction curves in the 3D sketch, or `None` if empty.
    pub fn bounding_box(&self) -> Option<([f64; 3], [f64; 3])> {
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        let mut any = false;
        for poly in self.sample_spine_polylines(16) {
            for p in poly {
                if is_valid_xyz(p) {
                    for k in 0..3 {
                        lo[k] = lo[k].min(p[k]);
                        hi[k] = hi[k].max(p[k]);
                    }
                    any = true;
                }
            }
        }
        if any {
            Some((lo, hi))
        } else {
            None
        }
    }
}

/// Evaluates a deterministic C1-continuous centripetal Catmull-Rom 3D interpolating spline
/// through `pts` with `samples_per_span` subdivisions per span.
pub fn evaluate_spline_3d(
    pts: &[[f64; 3]],
    closed: bool,
    samples_per_span: usize,
) -> Vec<[f64; 3]> {
    if pts.is_empty()
        || pts
            .iter()
            .any(|p| !p[0].is_finite() || !p[1].is_finite() || !p[2].is_finite())
    {
        return Vec::new();
    }
    if pts.len() == 1 {
        return vec![pts[0]];
    }
    let steps = samples_per_span.clamp(1, 256);
    let n = pts.len();
    if n == 2 {
        let mut out = Vec::with_capacity(if closed { 2 * steps } else { steps + 1 });
        for s in 0..steps {
            let u = s as f64 / steps as f64;
            out.push(lerp3(pts[0], pts[1], u));
        }
        if closed {
            for s in 0..steps {
                let u = s as f64 / steps as f64;
                out.push(lerp3(pts[1], pts[0], u));
            }
        } else {
            out.push(pts[1]);
        }
        return out;
    }

    if closed {
        let mut out = Vec::with_capacity(n * steps);
        for i in 0..n {
            let p0 = pts[(i + n - 1) % n];
            let p1 = pts[i];
            let p2 = pts[(i + 1) % n];
            let p3 = pts[(i + 2) % n];
            for s in 0..steps {
                let u = s as f64 / steps as f64;
                out.push(catmull_rom_3d(p0, p1, p2, p3, u));
            }
        }
        out
    } else {
        let mut out = Vec::with_capacity((n - 1) * steps + 1);
        for i in 0..(n - 1) {
            let p1 = pts[i];
            let p2 = pts[i + 1];
            let p0 = if i == 0 {
                [
                    2.0 * p1[0] - p2[0],
                    2.0 * p1[1] - p2[1],
                    2.0 * p1[2] - p2[2],
                ]
            } else {
                pts[i - 1]
            };
            let p3 = if i + 2 >= n {
                [
                    2.0 * p2[0] - p1[0],
                    2.0 * p2[1] - p1[1],
                    2.0 * p2[2] - p1[2],
                ]
            } else {
                pts[i + 2]
            };
            for s in 0..steps {
                let u = s as f64 / steps as f64;
                out.push(catmull_rom_3d(p0, p1, p2, p3, u));
            }
        }
        out.push(pts[n - 1]);
        out
    }
}

fn sample_helix_3d(
    origin: [f64; 3],
    axis: [f64; 3],
    radius_mm: f64,
    pitch_mm: f64,
    turns: f64,
    right_hand: bool,
    samples_per_span: usize,
) -> Option<Vec<[f64; 3]>> {
    if !is_valid_xyz(origin)
        || !radius_mm.is_finite()
        || radius_mm <= 1e-3
        || radius_mm > MAX_SKETCH_DIM_MM
        || !pitch_mm.is_finite()
        || pitch_mm <= 1e-3
        || pitch_mm > MAX_SKETCH_DIM_MM
        || !turns.is_finite()
        || turns <= 1e-3
        || turns > MAX_HELIX_TURNS
        || !(pitch_mm * turns).is_finite()
        || pitch_mm * turns > MAX_SKETCH_DIM_MM
    {
        return None;
    }
    let w = normalize3(axis)?;
    let ref_v = if w[1].abs() < 0.9 {
        [0.0, 1.0, 0.0]
    } else {
        [0.0, 0.0, 1.0]
    };
    let u = normalize3(cross3(ref_v, w))?;
    let v = cross3(w, u);

    let per_turn = samples_per_span.clamp(24, 256);
    let total_steps = ((turns * per_turn as f64).ceil() as usize).max(2);
    let dir = if right_hand { 1.0 } else { -1.0 };

    let mut out = Vec::with_capacity(total_steps + 1);
    for i in 0..=total_steps {
        let frac = i as f64 / total_steps as f64;
        let angle = frac * turns * std::f64::consts::TAU * dir;
        let axial = frac * turns * pitch_mm;
        let (sa, ca) = angle.sin_cos();
        let pt = [
            origin[0] + radius_mm * (ca * u[0] + sa * v[0]) + axial * w[0],
            origin[1] + radius_mm * (ca * u[1] + sa * v[1]) + axial * w[1],
            origin[2] + radius_mm * (ca * u[2] + sa * v[2]) + axial * w[2],
        ];
        if !pt[0].is_finite() || !pt[1].is_finite() || !pt[2].is_finite() {
            return None;
        }
        out.push(pt);
    }
    Some(out)
}

fn catmull_rom_3d(p0: [f64; 3], p1: [f64; 3], p2: [f64; 3], p3: [f64; 3], u: f64) -> [f64; 3] {
    let d12 = dist3(p1, p2);
    if d12 < 1e-9 {
        return lerp3(p1, p2, u);
    }
    let dt01 = dist3(p0, p1).sqrt().max(1e-6);
    let dt12 = d12.sqrt();
    let dt23 = dist3(p2, p3).sqrt().max(1e-6);

    let t0 = 0.0;
    let t1 = dt01;
    let t2 = t1 + dt12;
    let t3 = t2 + dt23;
    let t = t1 + u * (t2 - t1);

    let a1 = lerp3(p0, p1, (t - t0) / (t1 - t0));
    let a2 = lerp3(p1, p2, (t - t1) / (t2 - t1));
    let a3 = lerp3(p2, p3, (t - t2) / (t3 - t2));
    let b1 = lerp3(a1, a2, (t - t0) / (t2 - t0));
    let b2 = lerp3(a2, a3, (t - t1) / (t3 - t1));
    lerp3(b1, b2, (t - t1) / (t2 - t1))
}

fn is_valid_xyz(p: [f64; 3]) -> bool {
    p.iter()
        .all(|&v| v.is_finite() && v.abs() <= MAX_SKETCH_DIM_MM)
}

fn dist3(a: [f64; 3], b: [f64; 3]) -> f64 {
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let dz = b[2] - a[2];
    (dx * dx + dy * dy + dz * dz).sqrt()
}

fn lerp3(a: [f64; 3], b: [f64; 3], t: f64) -> [f64; 3] {
    [
        a[0] + (b[0] - a[0]) * t,
        a[1] + (b[1] - a[1]) * t,
        a[2] + (b[2] - a[2]) * t,
    ]
}

fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn normalize3(v: [f64; 3]) -> Option<[f64; 3]> {
    if !v[0].is_finite() || !v[1].is_finite() || !v[2].is_finite() {
        return None;
    }
    let len = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if !len.is_finite() || len < 1e-9 {
        return None;
    }
    Some([v[0] / len, v[1] / len, v[2] / len])
}
