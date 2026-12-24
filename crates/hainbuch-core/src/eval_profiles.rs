//! Standalone 2D Closed-Profile Polygonization, Even-Odd Topological Nesting,
//! TNP-Preserving Nested Extrusion, and Sweep Cutter Spine Extension helpers for `eval.rs`.

use crate::FeatureId;
use hainbuch_kernel::{BrepSolid, KernelError, KernelErrorCode, PlaneFrame};
use hainbuch_sketch::{evaluate_spline_2d, sample_ellipse_points, ClosedProfile2D, WireSegment2D};

/// Samples a 3-point circular arc from `start` through `mid` toward `end` (excluding `end`
/// so consecutive loop segments do not duplicate vertices). Falls back to `[start, mid]` if
/// the 3 points are nearly collinear.
pub(crate) fn sample_arc_3pt_2d(
    start: [f64; 2],
    mid: [f64; 2],
    end: [f64; 2],
    n_steps: usize,
) -> Vec<[f64; 2]> {
    let steps = n_steps.max(2);
    let (ax, ay) = (start[0], start[1]);
    let (bx, by) = (mid[0], mid[1]);
    let (cx, cy) = (end[0], end[1]);
    let d = 2.0 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by));
    if !d.is_finite() || d.abs() < 1e-9 {
        return vec![start, mid];
    }
    let a2 = ax * ax + ay * ay;
    let b2 = bx * bx + by * by;
    let c2 = cx * cx + cy * cy;
    let ux = (a2 * (by - cy) + b2 * (cy - ay) + c2 * (ay - by)) / d;
    let uy = (a2 * (cx - bx) + b2 * (ax - cx) + c2 * (bx - ax)) / d;
    let r = (ax - ux).hypot(ay - uy);
    if !r.is_finite() || r < 1e-6 || r > 1e7 {
        return vec![start, mid];
    }
    let a_start = (ay - uy).atan2(ax - ux);
    let a_mid = (by - uy).atan2(bx - ux);
    let a_end = (cy - uy).atan2(cx - ux);

    // Determine whether CCW or CW sweep from a_start to a_end passes through a_mid
    let ccw = |from: f64, to: f64| -> f64 { (to - from).rem_euclid(std::f64::consts::TAU) };
    let d_mid_ccw = ccw(a_start, a_mid);
    let d_end_ccw = ccw(a_start, a_end);
    let sweep = if d_mid_ccw <= d_end_ccw + 1e-6 {
        d_end_ccw
    } else {
        d_end_ccw - std::f64::consts::TAU
    };

    (0..steps)
        .map(|k| {
            let ang = a_start + sweep * (k as f64 / steps as f64);
            [ux + r * ang.cos(), uy + r * ang.sin()]
        })
        .collect()
}

pub(crate) fn profile_to_polygon_2d(profile: &ClosedProfile2D) -> Vec<[f64; 2]> {
    match profile {
        ClosedProfile2D::Polygon { points, .. } => points.clone(),
        ClosedProfile2D::Circle { cx, cy, radius, .. } => (0..24)
            .map(|i| {
                let a = (i as f64) * std::f64::consts::TAU / 24.0;
                [cx + radius * a.cos(), cy + radius * a.sin()]
            })
            .collect(),
        ClosedProfile2D::Ellipse {
            cx,
            cy,
            rx,
            ry,
            rotation_rad,
            ..
        } => sample_ellipse_points(*cx, *cy, *rx, *ry, *rotation_rad, 48),
        ClosedProfile2D::BSplineLoop { control_points, .. } => {
            evaluate_spline_2d(control_points, true, 12)
        }
        ClosedProfile2D::WireLoop { segments, .. } => {
            let mut pts = Vec::with_capacity(segments.len() * 8);
            for seg in segments {
                match *seg {
                    WireSegment2D::Line { start, .. } => pts.push(start),
                    WireSegment2D::Arc3Pt { start, mid, end } => {
                        pts.extend(sample_arc_3pt_2d(start, mid, end, 8));
                    }
                }
            }
            pts
        }
    }
}

pub(crate) fn profile_area_2d(profile: &ClosedProfile2D) -> f64 {
    match profile {
        ClosedProfile2D::Circle { radius, .. } => std::f64::consts::PI * radius * radius,
        ClosedProfile2D::Ellipse { rx, ry, .. } => std::f64::consts::PI * rx * ry,
        _ => {
            let pts = profile_to_polygon_2d(profile);
            if pts.len() < 3 {
                return 0.0;
            }
            let mut sum = 0.0;
            for i in 0..pts.len() {
                let p = pts[i];
                let q = pts[(i + 1) % pts.len()];
                sum += p[0] * q[1] - q[0] * p[1];
            }
            0.5 * sum.abs()
        }
    }
}

fn point_in_polygon_2d(pt: [f64; 2], poly: &[[f64; 2]]) -> bool {
    if poly.len() < 3 {
        return false;
    }
    let mut inside = false;
    let mut j = poly.len() - 1;
    for i in 0..poly.len() {
        let xi = poly[i][0];
        let yi = poly[i][1];
        let xj = poly[j][0];
        let yj = poly[j][1];
        let intersects =
            ((yi > pt[1]) != (yj > pt[1])) && (pt[0] < (xj - xi) * (pt[1] - yi) / (yj - yi) + xi);
        if intersects {
            inside = !inside;
        }
        j = i;
    }
    inside
}

fn point_in_profile_2d(
    pt: [f64; 2],
    container: &ClosedProfile2D,
    container_poly: &[[f64; 2]],
) -> bool {
    match container {
        ClosedProfile2D::Circle { cx, cy, radius, .. } => {
            (pt[0] - cx).hypot(pt[1] - cy) < *radius - 1e-5
        }
        ClosedProfile2D::Ellipse {
            cx,
            cy,
            rx,
            ry,
            rotation_rad,
            ..
        } => {
            let dx = pt[0] - cx;
            let dy = pt[1] - cy;
            let c = rotation_rad.cos();
            let s = rotation_rad.sin();
            let lx = dx * c + dy * s;
            let ly = -dx * s + dy * c;
            (lx / rx).powi(2) + (ly / ry).powi(2) < 1.0 - 1e-5
        }
        _ => point_in_polygon_2d(pt, container_poly),
    }
}

/// Exact 2D orientation cross-product `(b - a) x (c - a)`.
fn orient2d(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

fn point_on_segment_strict(p: [f64; 2], a: [f64; 2], b: [f64; 2], eps: f64) -> bool {
    let min_x = a[0].min(b[0]) - eps;
    let max_x = a[0].max(b[0]) + eps;
    let min_y = a[1].min(b[1]) - eps;
    let max_y = a[1].max(b[1]) + eps;
    p[0] >= min_x && p[0] <= max_x && p[1] >= min_y && p[1] <= max_y
}

/// Returns `true` if 2D segments `[a1, a2]` and `[b1, b2]` intersect (proper crossing or
/// collinear overlap), excluding mere shared endpoints within `1e-7 mm`.
pub(crate) fn segments_intersect_2d(
    a1: [f64; 2],
    a2: [f64; 2],
    b1: [f64; 2],
    b2: [f64; 2],
) -> bool {
    let eps = 1e-7;
    // Fast AABB rejection
    if a1[0].max(a2[0]) + eps < b1[0].min(b2[0])
        || b1[0].max(b2[0]) + eps < a1[0].min(a2[0])
        || a1[1].max(a2[1]) + eps < b1[1].min(b2[1])
        || b1[1].max(b2[1]) + eps < a1[1].min(a2[1])
    {
        return false;
    }
    let o1 = orient2d(a1, a2, b1);
    let o2 = orient2d(a1, a2, b2);
    let o3 = orient2d(b1, b2, a1);
    let o4 = orient2d(b1, b2, a2);
    if (o1 > eps && o2 < -eps || o1 < -eps && o2 > eps)
        && (o3 > eps && o4 < -eps || o3 < -eps && o4 > eps)
    {
        return true;
    }
    // Check collinear overlap or T-junction touching (ignoring exact shared vertices)
    let same = |p: [f64; 2], q: [f64; 2]| (p[0] - q[0]).hypot(p[1] - q[1]) <= eps;
    if same(a1, b1) || same(a1, b2) || same(a2, b1) || same(a2, b2) {
        return false;
    }
    if o1.abs() <= eps && point_on_segment_strict(b1, a1, a2, eps) {
        return true;
    }
    if o2.abs() <= eps && point_on_segment_strict(b2, a1, a2, eps) {
        return true;
    }
    if o3.abs() <= eps && point_on_segment_strict(a1, b1, b2, eps) {
        return true;
    }
    if o4.abs() <= eps && point_on_segment_strict(a2, b1, b2, eps) {
        return true;
    }
    false
}

/// Returns `true` if a closed 2D polygon has any non-adjacent self-intersecting edges.
pub(crate) fn polygon_has_self_intersection(poly: &[[f64; 2]]) -> bool {
    let n = poly.len();
    if n < 4 {
        return false;
    }
    for i in 0..n {
        let a1 = poly[i];
        let a2 = poly[(i + 1) % n];
        for j in (i + 2)..n {
            if i == 0 && j == n - 1 {
                continue; // adjacent closing edge
            }
            let b1 = poly[j];
            let b2 = poly[(j + 1) % n];
            if segments_intersect_2d(a1, a2, b1, b2) {
                return true;
            }
        }
    }
    false
}

/// Returns `true` if the boundaries of two closed 2D polygons cross or touch each other.
pub(crate) fn polygons_boundaries_intersect(poly_a: &[[f64; 2]], poly_b: &[[f64; 2]]) -> bool {
    let na = poly_a.len();
    let nb = poly_b.len();
    if na < 3 || nb < 3 {
        return false;
    }
    for i in 0..na {
        let a1 = poly_a[i];
        let a2 = poly_a[(i + 1) % na];
        for j in 0..nb {
            let b1 = poly_b[j];
            let b2 = poly_b[(j + 1) % nb];
            if segments_intersect_2d(a1, a2, b1, b2) {
                return true;
            }
        }
    }
    false
}

fn profile_contained_in(
    inner: &ClosedProfile2D,
    inner_poly: &[[f64; 2]],
    inner_area: f64,
    outer: &ClosedProfile2D,
    outer_poly: &[[f64; 2]],
    outer_area: f64,
) -> bool {
    if inner_area >= outer_area - 1e-5 {
        return false;
    }
    if let (
        ClosedProfile2D::Circle {
            cx: ix,
            cy: iy,
            radius: ir,
            ..
        },
        ClosedProfile2D::Circle {
            cx: ox,
            cy: oy,
            radius: or,
            ..
        },
    ) = (inner, outer)
    {
        return (ix - ox).hypot(iy - oy) + ir < *or - 1e-5;
    }
    if inner_poly.is_empty() || outer_poly.is_empty() {
        return false;
    }
    // Reject crossing/touching boundaries so overlapping profiles are never misclassified as nested holes
    if polygons_boundaries_intersect(inner_poly, outer_poly) {
        return false;
    }
    // Verify EVERY boundary vertex of `inner_poly` lies strictly inside `outer`
    inner_poly
        .iter()
        .all(|&pt| point_in_profile_2d(pt, outer, outer_poly))
}

/// Extrudes a set of closed 2D profiles respecting even-odd topological containment nesting:
/// depth 0, 2, ... loops extrude as solid islands; direct child loops at depth 1, 3, ... are
/// subtracted as clean through-holes while propagating OCCT `BRepTools_History` TNP keys per cut.
pub(crate) fn extrude_profiles_nested(
    feat_id: FeatureId,
    frame: PlaneFrame,
    profiles: &[ClosedProfile2D],
    depth: f64,
    symmetric: bool,
) -> (Vec<(BrepSolid, crate::tnp::TnpRegistry)>, Vec<KernelError>) {
    if profiles.is_empty() {
        return (Vec::new(), Vec::new());
    }

    let n = profiles.len();
    let polys: Vec<Vec<[f64; 2]>> = profiles.iter().map(profile_to_polygon_2d).collect();
    let areas: Vec<f64> = profiles.iter().map(profile_area_2d).collect();
    let self_intersecting: Vec<bool> = polys
        .iter()
        .map(|p| polygon_has_self_intersection(p))
        .collect();

    if n == 1 {
        if self_intersecting[0] {
            return (
                Vec::new(),
                vec![KernelError {
                    code: KernelErrorCode::InvalidInput,
                    message: "Geschlossenes 2D-Profil #0 ist selbstueberschneidend und kann nicht sauber extrudiert werden".to_string(),
                }],
            );
        }
        return match extrude_profile(frame, &profiles[0], depth, symmetric) {
            Ok(s) => {
                let tnp = crate::tnp::TnpRegistry::from_generated_solid(feat_id, &s);
                (vec![(s, tnp)], Vec::new())
            }
            Err(e) => (Vec::new(), vec![e]),
        };
    }

    let mut nesting_depth = vec![0usize; n];
    let mut immediate_parent: Vec<Option<usize>> = vec![None; n];

    for i in 0..n {
        if self_intersecting[i] {
            continue;
        }
        let mut containers: Vec<usize> = Vec::new();
        for j in 0..n {
            if i == j || self_intersecting[j] {
                continue;
            }
            if profile_contained_in(
                &profiles[i],
                &polys[i],
                areas[i],
                &profiles[j],
                &polys[j],
                areas[j],
            ) {
                containers.push(j);
            }
        }
        nesting_depth[i] = containers.len();
        immediate_parent[i] = containers
            .into_iter()
            .min_by(|&a, &b| areas[a].total_cmp(&areas[b]));
    }

    let over = 0.25_f64;
    let (hole_frame, hole_depth) = if symmetric {
        let sign = if depth >= 0.0 { 1.0 } else { -1.0 };
        (frame, depth + sign * 2.0 * over)
    } else if depth >= 0.0 {
        (frame.offset(-over), depth + 2.0 * over)
    } else {
        (frame.offset(over), depth - 2.0 * over)
    };

    let mut solids = Vec::new();
    let mut errs = Vec::new();
    for i in 0..n {
        if self_intersecting[i] {
            errs.push(KernelError {
                code: KernelErrorCode::InvalidInput,
                message: format!(
                    "Geschlossenes 2D-Profil #{i} ist selbstueberschneidend und kann nicht sauber extrudiert werden"
                ),
            });
            continue;
        }
        if !nesting_depth[i].is_multiple_of(2) {
            continue;
        }
        let mut solid = match extrude_profile(frame, &profiles[i], depth, symmetric) {
            Ok(s) => s,
            Err(e) => {
                if e.code == hainbuch_kernel::KernelErrorCode::Cancelled {
                    return (Vec::new(), vec![e]);
                }
                errs.push(e);
                continue;
            }
        };
        let mut island_tnp = crate::tnp::TnpRegistry::from_generated_solid(feat_id, &solid);
        for c in 0..n {
            if immediate_parent[c] == Some(i) && nesting_depth[c] == nesting_depth[i] + 1 {
                match extrude_profile(hole_frame, &profiles[c], hole_depth, symmetric) {
                    Ok(hole_cutter) => {
                        let hole_tnp =
                            crate::tnp::TnpRegistry::from_generated_solid(feat_id, &hole_cutter);
                        match solid.cut(&hole_cutter) {
                            Ok(holed) => {
                                island_tnp = crate::tnp::TnpRegistry::propagate_operation(
                                    feat_id,
                                    &island_tnp,
                                    Some(&hole_tnp),
                                    &holed,
                                );
                                solid = holed;
                            }
                            Err(e) => {
                                if e.code == hainbuch_kernel::KernelErrorCode::Cancelled {
                                    return (Vec::new(), vec![e]);
                                }
                                errs.push(e);
                            }
                        }
                    }
                    Err(e) => {
                        if e.code == hainbuch_kernel::KernelErrorCode::Cancelled {
                            return (Vec::new(), vec![e]);
                        }
                        errs.push(e);
                    }
                }
            }
        }
        solids.push((solid, island_tnp));
    }
    (solids, errs)
}

pub(crate) fn extrude_profile(
    plane: PlaneFrame,
    profile: &ClosedProfile2D,
    depth: f64,
    symmetric: bool,
) -> Result<BrepSolid, KernelError> {
    match profile {
        ClosedProfile2D::Circle { cx, cy, radius, .. } => {
            BrepSolid::extrude_circle(plane, [*cx, *cy], *radius, depth, symmetric)
        }
        ClosedProfile2D::Polygon { points, .. } => {
            BrepSolid::extrude_polygon(plane, points, depth, symmetric)
        }
        ClosedProfile2D::Ellipse {
            cx,
            cy,
            rx,
            ry,
            rotation_rad,
            ..
        } => {
            let (eff_frame, eff_height) = if depth < 0.0 {
                (
                    PlaneFrame {
                        origin: plane.origin,
                        u_axis: plane.u_axis,
                        v_axis: plane.v_axis,
                        normal: [-plane.normal[0], -plane.normal[1], -plane.normal[2]],
                    },
                    -depth,
                )
            } else {
                (plane, depth)
            };
            BrepSolid::extrude_ellipse_on_frame(
                &eff_frame,
                *cx,
                *cy,
                *rx,
                *ry,
                *rotation_rad,
                eff_height,
                symmetric,
            )
        }
        ClosedProfile2D::BSplineLoop { control_points, .. } => {
            let (eff_frame, eff_height) = if depth < 0.0 {
                (
                    PlaneFrame {
                        origin: plane.origin,
                        u_axis: plane.u_axis,
                        v_axis: plane.v_axis,
                        normal: [-plane.normal[0], -plane.normal[1], -plane.normal[2]],
                    },
                    -depth,
                )
            } else {
                (plane, depth)
            };
            BrepSolid::extrude_bspline_on_frame(&eff_frame, control_points, eff_height, symmetric)
        }
        ClosedProfile2D::WireLoop { segments, .. } => {
            let mut types = Vec::with_capacity(segments.len());
            let mut coords = Vec::with_capacity(segments.len() * 6);
            for seg in segments {
                match *seg {
                    WireSegment2D::Line { start, end } => {
                        types.push(0);
                        coords.extend_from_slice(&[start[0], start[1], 0.0, 0.0, end[0], end[1]]);
                    }
                    WireSegment2D::Arc3Pt { start, mid, end } => {
                        types.push(1);
                        coords.extend_from_slice(&[
                            start[0], start[1], mid[0], mid[1], end[0], end[1],
                        ]);
                    }
                }
            }
            BrepSolid::extrude_wire_segments(plane, &types, &coords, depth, symmetric)
        }
    }
}

/// Extends an open 3D sweep cutter spine cleanly by `ext_mm` at both ends along its
/// start/end tangents so coplanar boolean entry/exit faces never leave thin membrane slivers.
pub(crate) fn extend_sweep_cutter_spine(spine_points: &[[f64; 3]], ext_mm: f64) -> Vec<[f64; 3]> {
    if spine_points.len() < 2 || !ext_mm.is_finite() || ext_mm <= 0.0 {
        return spine_points.to_vec();
    }
    let first = spine_points[0];
    let last = spine_points[spine_points.len() - 1];
    let close_dist = ((last[0] - first[0]).powi(2)
        + (last[1] - first[1]).powi(2)
        + (last[2] - first[2]).powi(2))
    .sqrt();
    if close_dist < 1e-3 {
        return spine_points.to_vec();
    }

    let mut out = spine_points.to_vec();
    if let Some(d_start) = spine_points.iter().skip(1).find_map(|p| {
        let d = [p[0] - first[0], p[1] - first[1], p[2] - first[2]];
        let len = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
        if len > 1e-6 {
            Some([d[0] / len, d[1] / len, d[2] / len])
        } else {
            None
        }
    }) {
        out[0] = [
            first[0] - d_start[0] * ext_mm,
            first[1] - d_start[1] * ext_mm,
            first[2] - d_start[2] * ext_mm,
        ];
    }

    let n = out.len();
    if let Some(d_end) = spine_points.iter().rev().skip(1).find_map(|p| {
        let d = [last[0] - p[0], last[1] - p[1], last[2] - p[2]];
        let len = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
        if len > 1e-6 {
            Some([d[0] / len, d[1] / len, d[2] / len])
        } else {
            None
        }
    }) {
        out[n - 1] = [
            last[0] + d_end[0] * ext_mm,
            last[1] + d_end[1] * ext_mm,
            last[2] + d_end[2] * ext_mm,
        ];
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn self_intersecting_bowtie_polygon_is_detected() {
        let bowtie = [[0.0, 0.0], [10.0, 10.0], [10.0, 0.0], [0.0, 10.0]];
        assert!(polygon_has_self_intersection(&bowtie));

        let clean_rect = [[0.0, 0.0], [10.0, 0.0], [10.0, 10.0], [0.0, 10.0]];
        assert!(!polygon_has_self_intersection(&clean_rect));
    }

    #[test]
    fn crossing_profiles_are_not_misclassified_as_nested() {
        let outer = ClosedProfile2D::Polygon {
            points: vec![[0.0, 0.0], [20.0, 0.0], [20.0, 20.0], [0.0, 20.0]],
            entity_ids: vec![],
        };
        // Crossing rectangle: overlaps edge x=20 despite smaller area
        let crossing = ClosedProfile2D::Polygon {
            points: vec![[15.0, 5.0], [25.0, 5.0], [25.0, 15.0], [15.0, 15.0]],
            entity_ids: vec![],
        };
        let outer_poly = profile_to_polygon_2d(&outer);
        let cross_poly = profile_to_polygon_2d(&crossing);
        assert!(polygons_boundaries_intersect(&cross_poly, &outer_poly));
        assert!(!profile_contained_in(
            &crossing,
            &cross_poly,
            profile_area_2d(&crossing),
            &outer,
            &outer_poly,
            profile_area_2d(&outer),
        ));

        // Strictly interior rectangle must be classified as nested
        let inner = ClosedProfile2D::Polygon {
            points: vec![[5.0, 5.0], [15.0, 5.0], [15.0, 15.0], [5.0, 15.0]],
            entity_ids: vec![],
        };
        let inner_poly = profile_to_polygon_2d(&inner);
        assert!(!polygons_boundaries_intersect(&inner_poly, &outer_poly));
        assert!(profile_contained_in(
            &inner,
            &inner_poly,
            profile_area_2d(&inner),
            &outer,
            &outer_poly,
            profile_area_2d(&outer),
        ));
    }
}
