//! 3D Local Wall-Thickness & Minimum-Ligament Map Analyzer.
//!
//! Uses a 3D uniform voxel-grid spatial index (Amanatides-Woo DDA traversal) and exact
//! Möller-Trumbore inward-normal ray casting from every mesh triangle centroid to measure
//! the local opposite-wall distance across arbitrary B-Rep solids (hollow chucks, collet
//! segments, bores, pockets, and balance holes).
//!
//! Produces:
//! - Per-vertex `vertex_thickness_mm` for direct 3D viewport heatmap visualization,
//! - Area-weighted percentiles (`min_thickness_mm`, `p05_thickness_mm`, `mean_thickness_mm`, `max_thickness_mm`),
//! - Spatially clustered critical thin-wall `hotspots` with 3D coordinates and B-Rep `face_id`,
//! - Explicit 3-state verification verdict (`Pass`, `Fail`, `NotVerified`).

use hainbuch_kernel::RenderMesh;
use serde::{Deserialize, Serialize};

/// Explicit 3-state verification verdict for wall-thickness analysis.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum WallThicknessStatus {
    Pass,
    Fail,
    NotVerified,
}

/// A spatially clustered thin-wall / minimum-ligament critical location.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ThinWallHotspot {
    pub position_mm: [f64; 3],
    pub opposing_point_mm: [f64; 3],
    pub thickness_mm: f64,
    pub face_id: u32,
    pub opposing_face_id: u32,
}

/// Complete 3D local wall-thickness audit report.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WallThicknessReport {
    pub status: WallThicknessStatus,
    pub passed: bool,
    pub min_allowed_mm: f64,
    pub min_thickness_mm: f64,
    pub p05_thickness_mm: f64,
    pub mean_thickness_mm: f64,
    pub max_thickness_mm: f64,
    pub thin_area_mm2: f64,
    pub total_measured_area_mm2: f64,
    pub thin_area_pct: f64,
    pub sampled_triangles: usize,
    pub measured_triangles: usize,
    pub thin_region_count: usize,
    pub hotspots: Vec<ThinWallHotspot>,
    /// Per-vertex local wall thickness in mm (same length as `mesh.positions`, ready for 3D heatmap).
    pub vertex_thickness_mm: Vec<f32>,
    pub warnings: Vec<String>,
    pub summary_de: String,
}

#[derive(Clone, Copy)]
struct TriGeom {
    v0: [f64; 3],
    v1: [f64; 3],
    v2: [f64; 3],
    centroid: [f64; 3],
    normal: [f64; 3],
    area: f64,
    face_id: u32,
    idx: [usize; 3],
}

#[inline]
fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

#[inline]
fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

#[inline]
fn norm3(a: [f64; 3]) -> f64 {
    dot3(a, a).sqrt()
}

/// Möller-Trumbore ray-triangle intersection returning hit distance `t > t_min` and `< t_max`.
#[inline]
fn ray_tri_hit(
    orig: [f64; 3],
    dir: [f64; 3],
    tri: &TriGeom,
    t_min: f64,
    t_max: f64,
) -> Option<f64> {
    let e1 = sub3(tri.v1, tri.v0);
    let e2 = sub3(tri.v2, tri.v0);
    let h = cross3(dir, e2);
    let det = dot3(e1, h);
    if det.abs() < 1e-12 {
        return None;
    }
    let inv_det = 1.0 / det;
    let s = sub3(orig, tri.v0);
    let u = inv_det * dot3(s, h);
    if !(-1e-6..=1.0 + 1e-6).contains(&u) {
        return None;
    }
    let q = cross3(s, e1);
    let v = inv_det * dot3(dir, q);
    if v < -1e-6 || u + v > 1.0 + 1e-6 {
        return None;
    }
    let t = inv_det * dot3(e2, q);
    if t > t_min && t < t_max {
        Some(t)
    } else {
        None
    }
}

struct UniformTriGrid {
    bmin: [f64; 3],
    cell_size: [f64; 3],
    dims: [usize; 3],
    cells: Vec<Vec<usize>>,
}

impl UniformTriGrid {
    fn build(tris: &[TriGeom], bmin: [f64; 3], bmax: [f64; 3]) -> Self {
        let span = [
            (bmax[0] - bmin[0]).max(1e-3),
            (bmax[1] - bmin[1]).max(1e-3),
            (bmax[2] - bmin[2]).max(1e-3),
        ];
        let max_span = span[0].max(span[1]).max(span[2]);
        // Adaptive grid resolution up to 24 cells on longest axis
        let target_cells = ((tris.len() as f64).cbrt() * 1.4).clamp(6.0, 24.0);
        let dims = [
            ((span[0] / max_span) * target_cells)
                .ceil()
                .clamp(2.0, 24.0) as usize,
            ((span[1] / max_span) * target_cells)
                .ceil()
                .clamp(2.0, 24.0) as usize,
            ((span[2] / max_span) * target_cells)
                .ceil()
                .clamp(2.0, 24.0) as usize,
        ];
        let pad = max_span * 1e-4;
        let padded_min = [bmin[0] - pad, bmin[1] - pad, bmin[2] - pad];
        let cell_size = [
            (span[0] + 2.0 * pad) / dims[0] as f64,
            (span[1] + 2.0 * pad) / dims[1] as f64,
            (span[2] + 2.0 * pad) / dims[2] as f64,
        ];
        let total_cells = dims[0] * dims[1] * dims[2];
        let mut cells = vec![Vec::new(); total_cells];

        for (ti, tri) in tris.iter().enumerate() {
            let tmin = [
                tri.v0[0].min(tri.v1[0]).min(tri.v2[0]),
                tri.v0[1].min(tri.v1[1]).min(tri.v2[1]),
                tri.v0[2].min(tri.v1[2]).min(tri.v2[2]),
            ];
            let tmax = [
                tri.v0[0].max(tri.v1[0]).max(tri.v2[0]),
                tri.v0[1].max(tri.v1[1]).max(tri.v2[1]),
                tri.v0[2].max(tri.v1[2]).max(tri.v2[2]),
            ];
            let ix0 = (((tmin[0] - padded_min[0]) / cell_size[0]).floor() as isize)
                .clamp(0, dims[0] as isize - 1) as usize;
            let iy0 = (((tmin[1] - padded_min[1]) / cell_size[1]).floor() as isize)
                .clamp(0, dims[1] as isize - 1) as usize;
            let iz0 = (((tmin[2] - padded_min[2]) / cell_size[2]).floor() as isize)
                .clamp(0, dims[2] as isize - 1) as usize;
            let ix1 = (((tmax[0] - padded_min[0]) / cell_size[0]).floor() as isize)
                .clamp(0, dims[0] as isize - 1) as usize;
            let iy1 = (((tmax[1] - padded_min[1]) / cell_size[1]).floor() as isize)
                .clamp(0, dims[1] as isize - 1) as usize;
            let iz1 = (((tmax[2] - padded_min[2]) / cell_size[2]).floor() as isize)
                .clamp(0, dims[2] as isize - 1) as usize;

            for iz in iz0..=iz1 {
                for iy in iy0..=iy1 {
                    let row = (iz * dims[1] + iy) * dims[0];
                    for ix in ix0..=ix1 {
                        cells[row + ix].push(ti);
                    }
                }
            }
        }

        Self {
            bmin: padded_min,
            cell_size,
            dims,
            cells,
        }
    }

    /// 3D Amanatides-Woo DDA grid ray cast returning closest opposing-wall hit `(t_mm, tri_index)`.
    fn cast_opposing(
        &self,
        tris: &[TriGeom],
        orig: [f64; 3],
        dir: [f64; 3],
        skip_tri: usize,
        t_min: f64,
        t_max_limit: f64,
    ) -> Option<(f64, usize)> {
        let mut cell = [0isize; 3];
        let mut step = [0isize; 3];
        let mut t_next = [0.0f64; 3];
        let mut t_delta = [0.0f64; 3];

        for axis in 0..3 {
            let rel = (orig[axis] - self.bmin[axis]) / self.cell_size[axis];
            let idx = (rel.floor() as isize).clamp(0, self.dims[axis] as isize - 1);
            cell[axis] = idx;
            let d = dir[axis];
            if d > 1e-12 {
                step[axis] = 1;
                let next_bound = self.bmin[axis] + (idx + 1) as f64 * self.cell_size[axis];
                t_next[axis] = (next_bound - orig[axis]) / d;
                t_delta[axis] = self.cell_size[axis] / d;
            } else if d < -1e-12 {
                step[axis] = -1;
                let next_bound = self.bmin[axis] + idx as f64 * self.cell_size[axis];
                t_next[axis] = (next_bound - orig[axis]) / d;
                t_delta[axis] = -self.cell_size[axis] / d;
            } else {
                step[axis] = 0;
                t_next[axis] = f64::INFINITY;
                t_delta[axis] = f64::INFINITY;
            }
        }

        let mut best_t = t_max_limit;
        let mut best_tri = None;
        let max_steps = (self.dims[0] + self.dims[1] + self.dims[2]) * 3 + 8;

        for _ in 0..max_steps {
            let ix = cell[0] as usize;
            let iy = cell[1] as usize;
            let iz = cell[2] as usize;
            let flat = (iz * self.dims[1] + iy) * self.dims[0] + ix;

            for &cand in &self.cells[flat] {
                if cand == skip_tri {
                    continue;
                }
                let tri = &tris[cand];
                // Ray travels INSIDE solid along `-n_src`; valid exit wall has outward normal aligned with `dir`
                // (`dot(dir, n_hit) > 0.15`), cleanly rejecting grazing 90-deg side walls and inward-facing cavities
                if dot3(dir, tri.normal) <= 0.15 {
                    continue;
                }
                if let Some(t) = ray_tri_hit(orig, dir, tri, t_min, best_t) {
                    best_t = t;
                    best_tri = Some(cand);
                }
            }

            // Advance DDA to next voxel; early-exit once next cell entry exceeds current best hit
            let (axis, t_enter_next) = if t_next[0] <= t_next[1] && t_next[0] <= t_next[2] {
                (0, t_next[0])
            } else if t_next[1] <= t_next[2] {
                (1, t_next[1])
            } else {
                (2, t_next[2])
            };
            if t_enter_next > best_t || !t_enter_next.is_finite() {
                break;
            }
            cell[axis] += step[axis];
            if cell[axis] < 0 || cell[axis] >= self.dims[axis] as isize {
                break;
            }
            t_next[axis] += t_delta[axis];
        }

        best_tri.map(|idx| (best_t, idx))
    }
}

/// Computes a full 3D local wall-thickness and minimum-ligament map over `mesh`.
pub fn analyze_wall_thickness(mesh: &RenderMesh, min_allowed_mm: f64) -> WallThicknessReport {
    let n_verts = mesh.positions.len();
    if !min_allowed_mm.is_finite()
        || min_allowed_mm <= 0.0
        || n_verts < 4
        || mesh.indices.len() < 12
    {
        return WallThicknessReport {
            status: WallThicknessStatus::NotVerified,
            passed: false,
            min_allowed_mm: if min_allowed_mm.is_finite() {
                min_allowed_mm
            } else {
                0.0
            },
            min_thickness_mm: 0.0,
            p05_thickness_mm: 0.0,
            mean_thickness_mm: 0.0,
            max_thickness_mm: 0.0,
            thin_area_mm2: 0.0,
            total_measured_area_mm2: 0.0,
            thin_area_pct: 0.0,
            sampled_triangles: 0,
            measured_triangles: 0,
            thin_region_count: 0,
            hotspots: Vec::new(),
            vertex_thickness_mm: vec![0.0; n_verts],
            warnings: vec![
                "Wandstaerkenanalyse nicht verifizierbar: unzureichendes 3D-Netz oder ungueltiger Grenzwert."
                    .into(),
            ],
            summary_de: "NOT_VERIFIED: Ungueltige Eingabe oder leeres 3D-Netz.".into(),
        };
    }

    // Build triangle geometry list with exact face normals & face IDs
    let n_tris = mesh.indices.len() / 3;
    let mut tris = Vec::with_capacity(n_tris);
    let mut bmin = [f64::INFINITY; 3];
    let mut bmax = [f64::NEG_INFINITY; 3];

    for t in 0..n_tris {
        let i0 = mesh.indices[t * 3] as usize;
        let i1 = mesh.indices[t * 3 + 1] as usize;
        let i2 = mesh.indices[t * 3 + 2] as usize;
        if i0 >= n_verts || i1 >= n_verts || i2 >= n_verts {
            continue;
        }
        let p0 = mesh.positions[i0];
        let p1 = mesh.positions[i1];
        let p2 = mesh.positions[i2];
        let v0 = [p0[0] as f64, p0[1] as f64, p0[2] as f64];
        let v1 = [p1[0] as f64, p1[1] as f64, p1[2] as f64];
        let v2 = [p2[0] as f64, p2[1] as f64, p2[2] as f64];
        let c = cross3(sub3(v1, v0), sub3(v2, v0));
        let len = norm3(c);
        if !len.is_finite() || len < 1e-10 {
            continue;
        }
        let normal = [c[0] / len, c[1] / len, c[2] / len];
        let centroid = [
            (v0[0] + v1[0] + v2[0]) / 3.0,
            (v0[1] + v1[1] + v2[1]) / 3.0,
            (v0[2] + v1[2] + v2[2]) / 3.0,
        ];
        for v in [v0, v1, v2] {
            for k in 0..3 {
                bmin[k] = bmin[k].min(v[k]);
                bmax[k] = bmax[k].max(v[k]);
            }
        }
        let face_id = mesh.vert_face_ids.get(i0).copied().unwrap_or(0);
        tris.push(TriGeom {
            v0,
            v1,
            v2,
            centroid,
            normal,
            area: 0.5 * len,
            face_id,
            idx: [i0, i1, i2],
        });
    }

    if tris.len() < 4 {
        return WallThicknessReport {
            status: WallThicknessStatus::NotVerified,
            passed: false,
            min_allowed_mm,
            min_thickness_mm: 0.0,
            p05_thickness_mm: 0.0,
            mean_thickness_mm: 0.0,
            max_thickness_mm: 0.0,
            thin_area_mm2: 0.0,
            total_measured_area_mm2: 0.0,
            thin_area_pct: 0.0,
            sampled_triangles: tris.len(),
            measured_triangles: 0,
            thin_region_count: 0,
            hotspots: Vec::new(),
            vertex_thickness_mm: vec![0.0; n_verts],
            warnings: vec!["Weniger als 4 gueltige Dreiecke im Netz.".into()],
            summary_de: "NOT_VERIFIED: Degeneriertes 3D-Netz.".into(),
        };
    }

    let diag = norm3(sub3(bmax, bmin)).max(1.0);
    let grid = UniformTriGrid::build(&tris, bmin, bmax);
    let ray_eps = (diag * 1e-5).clamp(1e-5, 5e-3);
    // Stride sampling only on ultra-dense meshes (> 16,000 tris) to guarantee snappy latency
    let stride = (tris.len() / 16_000).max(1);

    let mut vertex_min_t = vec![f64::INFINITY; n_verts];
    let mut samples: Vec<(f64, f64, usize, usize)> = Vec::with_capacity(tris.len() / stride + 1);
    let mut sampled_triangles = 0usize;

    for (ti, tri) in tris.iter().enumerate() {
        if stride > 1 && ti % stride != 0 {
            continue;
        }
        sampled_triangles += 1;
        let dir = [-tri.normal[0], -tri.normal[1], -tri.normal[2]];
        let orig = [
            tri.centroid[0] + dir[0] * ray_eps,
            tri.centroid[1] + dir[1] * ray_eps,
            tri.centroid[2] + dir[2] * ray_eps,
        ];
        if let Some((t_hit, hit_tri)) =
            grid.cast_opposing(&tris, orig, dir, ti, ray_eps * 0.5, diag * 1.5)
        {
            let thickness = t_hit + ray_eps;
            samples.push((thickness, tri.area, ti, hit_tri));
            for &vi in &tri.idx {
                if thickness < vertex_min_t[vi] {
                    vertex_min_t[vi] = thickness;
                }
            }
            for &vi in &tris[hit_tri].idx {
                if thickness < vertex_min_t[vi] {
                    vertex_min_t[vi] = thickness;
                }
            }
        }
    }

    if samples.is_empty() {
        return WallThicknessReport {
            status: WallThicknessStatus::NotVerified,
            passed: false,
            min_allowed_mm,
            min_thickness_mm: 0.0,
            p05_thickness_mm: 0.0,
            mean_thickness_mm: 0.0,
            max_thickness_mm: 0.0,
            thin_area_mm2: 0.0,
            total_measured_area_mm2: 0.0,
            thin_area_pct: 0.0,
            sampled_triangles,
            measured_triangles: 0,
            thin_region_count: 0,
            hotspots: Vec::new(),
            vertex_thickness_mm: vec![0.0; n_verts],
            warnings: vec![
                "Keine gueltigen Gegenwand-Strahltreffer (offene Schale oder invertierte Normalen)."
                    .into(),
            ],
            summary_de: "NOT_VERIFIED: Keine geschlossene Gegenwand gefunden.".into(),
        };
    }

    samples.sort_by(|a, b| a.0.total_cmp(&b.0));

    let total_measured_area_mm2: f64 = samples.iter().map(|s| s.1).sum();
    let min_thickness_mm = samples[0].0;
    let max_thickness_mm = samples.last().map(|s| s.0).unwrap_or(min_thickness_mm);
    let weighted_sum: f64 = samples.iter().map(|s| s.0 * s.1).sum();
    let mean_thickness_mm = if total_measured_area_mm2 > 1e-12 {
        weighted_sum / total_measured_area_mm2
    } else {
        min_thickness_mm
    };

    // Area-weighted 5th percentile
    let target_p05 = total_measured_area_mm2 * 0.05;
    let mut cum_area = 0.0;
    let mut p05_thickness_mm = min_thickness_mm;
    for &(t, area, _, _) in &samples {
        cum_area += area;
        if cum_area >= target_p05 {
            p05_thickness_mm = t;
            break;
        }
    }

    let thin_area_mm2: f64 = samples
        .iter()
        .filter(|s| s.0 < min_allowed_mm)
        .map(|s| s.1)
        .sum();
    let thin_area_pct = if total_measured_area_mm2 > 1e-12 {
        (thin_area_mm2 / total_measured_area_mm2 * 100.0).clamp(0.0, 100.0)
    } else {
        0.0
    };

    // Cluster spatially distinct critical thin-wall hotspots (up to 8 clusters)
    let cluster_radius = (diag * 0.06).clamp(2.5, 20.0);
    let mut hotspots: Vec<ThinWallHotspot> = Vec::new();
    for &(t, _, src_idx, hit_idx) in &samples {
        if hotspots.len() >= 8 {
            break;
        }
        // Always include the global minimum hotspot even when passing, plus any region below threshold
        if !hotspots.is_empty() && t >= min_allowed_mm {
            break;
        }
        let pos = tris[src_idx].centroid;
        let too_close = hotspots
            .iter()
            .any(|h| norm3(sub3(h.position_mm, pos)) < cluster_radius);
        if too_close {
            continue;
        }
        let dir = [
            -tris[src_idx].normal[0],
            -tris[src_idx].normal[1],
            -tris[src_idx].normal[2],
        ];
        let opp = [
            pos[0] + dir[0] * t,
            pos[1] + dir[1] * t,
            pos[2] + dir[2] * t,
        ];
        hotspots.push(ThinWallHotspot {
            position_mm: pos,
            opposing_point_mm: opp,
            thickness_mm: t,
            face_id: tris[src_idx].face_id,
            opposing_face_id: tris[hit_idx].face_id,
        });
    }

    let thin_region_count = hotspots
        .iter()
        .filter(|h| h.thickness_mm < min_allowed_mm)
        .count();

    let vertex_thickness_mm: Vec<f32> = vertex_min_t
        .into_iter()
        .map(|v| {
            if v.is_finite() {
                v as f32
            } else {
                mean_thickness_mm as f32
            }
        })
        .collect();

    let passed = min_thickness_mm + 1e-3 >= min_allowed_mm;
    let status = if passed {
        WallThicknessStatus::Pass
    } else {
        WallThicknessStatus::Fail
    };

    let mut warnings = Vec::new();
    if !passed {
        warnings.push(format!(
            "Lokale Mindestwandstaerke unterschritten: t_min={:.2} mm < Grenzwert {:.2} mm ({} kritische Zone(n), {:.1}% Oberflaechenanteil).",
            min_thickness_mm, min_allowed_mm, thin_region_count, thin_area_pct
        ));
    }

    let summary_de = format!(
        "{}: t_min={:.2} mm (Grenzwert {:.2} mm), P05={:.2} mm, Mittel={:.2} mm, t_max={:.2} mm, {} kritische Zone(n).",
        if passed { "PASS" } else { "FAIL" },
        min_thickness_mm,
        min_allowed_mm,
        p05_thickness_mm,
        mean_thickness_mm,
        max_thickness_mm,
        thin_region_count,
    );

    WallThicknessReport {
        status,
        passed,
        min_allowed_mm,
        min_thickness_mm,
        p05_thickness_mm,
        mean_thickness_mm,
        max_thickness_mm,
        thin_area_mm2,
        total_measured_area_mm2,
        thin_area_pct,
        sampled_triangles,
        measured_triangles: samples.len(),
        thin_region_count,
        hotspots,
        vertex_thickness_mm,
        warnings,
        summary_de,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hainbuch_kernel::BrepSolid;

    #[test]
    fn wall_thickness_measures_flat_plate_and_hollow_cylinder_accurately() {
        // 1. Flat 6 mm plate: exact thickness = 6.00 mm
        let plate = BrepSolid::make_box([80.0, 6.0, 50.0], [0.0, 0.0, 0.0]).expect("plate");
        let mesh_plate = plate.tessellate(0.15, 0.2);
        let rep_plate = analyze_wall_thickness(&mesh_plate, 5.0);
        assert_eq!(rep_plate.status, WallThicknessStatus::Pass);
        assert!(
            (rep_plate.min_thickness_mm - 6.0).abs() < 0.05,
            "6 mm plate min thickness should be ~6.0 mm, got {:.3}",
            rep_plate.min_thickness_mm
        );
        assert_eq!(
            rep_plate.vertex_thickness_mm.len(),
            mesh_plate.positions.len()
        );

        // 2. Hollow cylinder OD=100 mm (R=50), ID=80 mm (R=40), H=60 mm -> exact wall = 10.0 mm
        let outer =
            BrepSolid::make_cylinder(50.0, 60.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).expect("outer");
        let inner =
            BrepSolid::make_cylinder(40.0, 60.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).expect("inner");
        let sleeve = outer.cut(&inner).expect("hollow sleeve");
        let mesh_sleeve = sleeve.tessellate(0.08, 0.15);
        let rep_sleeve = analyze_wall_thickness(&mesh_sleeve, 8.0);
        assert_eq!(rep_sleeve.status, WallThicknessStatus::Pass);
        assert!(
            (rep_sleeve.min_thickness_mm - 10.0).abs() < 0.35,
            "10 mm hollow sleeve min thickness should be ~10.0 mm, got {:.3}",
            rep_sleeve.min_thickness_mm
        );

        // 3. Same 10 mm sleeve audited against 12 mm minimum threshold MUST FAIL with hotspot
        let rep_fail = analyze_wall_thickness(&mesh_sleeve, 12.0);
        assert_eq!(rep_fail.status, WallThicknessStatus::Fail);
        assert!(!rep_fail.passed);
        assert!(rep_fail.thin_region_count >= 1);
        assert!(!rep_fail.hotspots.is_empty());

        // 4. Empty mesh -> NotVerified (never Pass!)
        let rep_empty = analyze_wall_thickness(&RenderMesh::default(), 2.0);
        assert_eq!(rep_empty.status, WallThicknessStatus::NotVerified);
        assert!(!rep_empty.passed);
    }
}
