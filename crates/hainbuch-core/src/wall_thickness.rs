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

use hainbuch_kernel::{BrepSolid, RenderMesh};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;

/// Explicit 3-state verification verdict for wall-thickness analysis.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum WallThicknessStatus {
    Pass,
    Fail,
    NotVerified,
}

/// Explicit per-vertex measurement state: unmeasured vertices are NEVER silently replaced with a mean.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum ThicknessSample {
    Measured { value_mm: f64, uncertainty_mm: f64 },
    Unmeasured,
    InvalidGeometry,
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
    /// Estimated geometric discretization uncertainty (chordal sag + f32 precision) in mm.
    #[serde(default)]
    pub uncertainty_mm: f64,
    /// `true` when Stage-2 exact B-Rep analytical ligament & fine-deflection verification was applied.
    #[serde(default)]
    pub brep_verified: bool,
    pub thin_area_mm2: f64,
    pub total_measured_area_mm2: f64,
    pub thin_area_pct: f64,
    #[serde(default)]
    pub total_triangles: usize,
    pub sampled_triangles: usize,
    pub measured_triangles: usize,
    /// Percentage of valid mesh triangles evaluated (`sampled / total * 100`).
    #[serde(default)]
    pub sampling_coverage_pct: f64,
    /// Percentage of sampled triangles yielding a valid opposing-wall hit (`measured / sampled * 100`).
    #[serde(default)]
    pub measurement_coverage_pct: f64,
    /// Percentage of total surface area covered by valid measurements (`measured_area / total_area * 100`).
    #[serde(default)]
    pub area_coverage_pct: f64,
    /// Count of vertices without any measured opposing-wall ray hit (explicitly `Unmeasured`, never interpolated).
    #[serde(default)]
    pub unmeasured_vertex_count: usize,
    pub thin_region_count: usize,
    pub hotspots: Vec<ThinWallHotspot>,
    /// Explicit per-vertex measurement status (`Measured { value_mm, uncertainty_mm } | Unmeasured | InvalidGeometry`).
    #[serde(default)]
    pub vertex_samples: Vec<ThicknessSample>,
    /// Per-vertex local wall thickness in mm (`None` for unmeasured vertices — NEVER filled with mean!).
    pub vertex_thickness_mm: Vec<Option<f32>>,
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
                // Ray travels INSIDE solid along `-n_src`; a genuine opposing wall has outward normal
                // within a 60° cone of `dir` (`dot(dir, n_hit) > 0.50`, i.e., dihedral >= 120°),
                // capturing parallel plates, eccentric bores, and steep tapers up to 60° while
                // rejecting adjacent 75–90° machined corners (e.g. keyways exiting cylindrical hubs)
                // whose triangulation-dependent corner grazing would otherwise create false thin-wall fails.
                if dot3(dir, tri.normal) <= 0.50 {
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

fn empty_not_verified_report(
    n_verts: usize,
    min_allowed_mm: f64,
    total_triangles: usize,
    sampled_triangles: usize,
    warning: String,
    summary_de: String,
    sample_kind: ThicknessSample,
) -> WallThicknessReport {
    WallThicknessReport {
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
        uncertainty_mm: 0.0,
        brep_verified: false,
        thin_area_mm2: 0.0,
        total_measured_area_mm2: 0.0,
        thin_area_pct: 0.0,
        total_triangles,
        sampled_triangles,
        measured_triangles: 0,
        sampling_coverage_pct: 0.0,
        measurement_coverage_pct: 0.0,
        area_coverage_pct: 0.0,
        unmeasured_vertex_count: n_verts,
        thin_region_count: 0,
        hotspots: Vec::new(),
        vertex_samples: vec![sample_kind; n_verts],
        vertex_thickness_mm: vec![None; n_verts],
        warnings: vec![warning],
        summary_de,
    }
}

/// Computes a full 3D local wall-thickness and minimum-ligament map over `mesh`.
///
/// Unmeasured vertices remain explicitly [`ThicknessSample::Unmeasured`] (`None` in
/// `vertex_thickness_mm`) and are NEVER replaced with `mean_thickness_mm`. Global `Pass`
/// requires complete sampling coverage (`>= 99%`), surface area coverage (`>= 80%`), and
/// conservative clearance above discretization uncertainty.
pub fn analyze_wall_thickness(mesh: &RenderMesh, min_allowed_mm: f64) -> WallThicknessReport {
    let n_verts = mesh.positions.len();
    if !min_allowed_mm.is_finite()
        || min_allowed_mm <= 0.0
        || n_verts < 4
        || mesh.indices.len() < 12
    {
        return empty_not_verified_report(
            n_verts,
            min_allowed_mm,
            mesh.indices.len() / 3,
            0,
            "Wandstaerkenanalyse nicht verifizierbar: unzureichendes 3D-Netz oder ungueltiger Grenzwert."
                .into(),
            "NOT_VERIFIED: Ungueltige Eingabe oder leeres 3D-Netz.".into(),
            ThicknessSample::InvalidGeometry,
        );
    }

    // Build triangle geometry list with exact face normals & face IDs
    let n_tris = mesh.indices.len() / 3;
    let mut tris = Vec::with_capacity(n_tris);
    let mut bmin = [f64::INFINITY; 3];
    let mut bmax = [f64::NEG_INFINITY; 3];
    let mut total_mesh_area_mm2 = 0.0_f64;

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
        let area = 0.5 * len;
        total_mesh_area_mm2 += area;
        let face_id = mesh.vert_face_ids.get(i0).copied().unwrap_or(0);
        tris.push(TriGeom {
            v0,
            v1,
            v2,
            centroid,
            normal,
            area,
            face_id,
            idx: [i0, i1, i2],
        });
    }

    if tris.len() < 4 {
        return empty_not_verified_report(
            n_verts,
            min_allowed_mm,
            tris.len(),
            tris.len(),
            "Weniger als 4 gueltige Dreiecke im Netz.".into(),
            "NOT_VERIFIED: Degeneriertes 3D-Netz.".into(),
            ThicknessSample::InvalidGeometry,
        );
    }

    let diag = norm3(sub3(bmax, bmin)).max(1.0);
    let grid = UniformTriGrid::build(&tris, bmin, bmax);
    let ray_eps = (diag * 1e-5).clamp(1e-5, 5e-3);

    // Measure actual geometric chordal sag directly from curved-face triangle edges rather than
    // guessing facet counts, combined with f32 coordinate quantization precision.
    let mut est_chord_sag_mm = (diag * 1e-5).max(1e-4);
    let mut face_by_id: HashMap<u32, usize> = HashMap::with_capacity(mesh.faces.len());
    for (idx, f) in mesh.faces.iter().enumerate() {
        face_by_id.insert(f.id, idx);
    }
    let dist_to_axis = |p: [f64; 3], orig: [f64; 3], ax: [f64; 3]| -> f64 {
        let d = sub3(p, orig);
        let proj = dot3(d, ax);
        let perp = [
            d[0] - ax[0] * proj,
            d[1] - ax[1] * proj,
            d[2] - ax[2] * proj,
        ];
        norm3(perp)
    };
    for tri in &tris {
        let Some(&fi) = face_by_id.get(&tri.face_id) else {
            continue;
        };
        let f = &mesh.faces[fi];
        if f.is_planar || !f.radius_mm.is_finite() || f.radius_mm <= 0.2 {
            continue;
        }
        let r_nom = f.radius_mm;
        if f.is_cylindrical {
            let orig = [
                f64::from(f.axis_origin[0]),
                f64::from(f.axis_origin[1]),
                f64::from(f.axis_origin[2]),
            ];
            let dir = [
                f64::from(f.normal[0]),
                f64::from(f.normal[1]),
                f64::from(f.normal[2]),
            ];
            let dn = norm3(dir);
            if dn > 1e-9 {
                let ax = [dir[0] / dn, dir[1] / dn, dir[2] / dn];
                for (a, b) in [(tri.v0, tri.v1), (tri.v1, tri.v2), (tri.v2, tri.v0)] {
                    let mid = [
                        0.5 * (a[0] + b[0]),
                        0.5 * (a[1] + b[1]),
                        0.5 * (a[2] + b[2]),
                    ];
                    let rm = dist_to_axis(mid, orig, ax);
                    let sag = (r_nom - rm).abs();
                    if sag.is_finite() && sag < r_nom * 0.25 {
                        est_chord_sag_mm = est_chord_sag_mm.max(sag);
                    }
                }
            }
        } else {
            // Non-cylindrical curved faces (fillets, cones, tori): bound sag from shortest chord edge
            let e0 = norm3(sub3(tri.v1, tri.v0));
            let e1 = norm3(sub3(tri.v2, tri.v1));
            let e2 = norm3(sub3(tri.v0, tri.v2));
            let chord = e0.min(e1).min(e2);
            let half_c = (0.5 * chord).min(r_nom * 0.9);
            let sag = r_nom - (r_nom * r_nom - half_c * half_c).max(0.0).sqrt();
            if sag.is_finite() && sag < r_nom * 0.25 {
                est_chord_sag_mm = est_chord_sag_mm.max(sag);
            }
        }
    }
    let uncertainty_mm = est_chord_sag_mm.clamp(1e-4, 1.0);

    // Evaluate ALL triangles up to 250,000 without skipping features; only stride above 250,000
    // (which explicitly drops sampling_coverage_pct < 99% and prevents a false global PASS).
    let total_triangles = tris.len();
    let stride = if total_triangles <= 250_000 {
        1
    } else {
        (total_triangles / 250_000).max(2)
    };

    let mut vertex_min_t = vec![f64::INFINITY; n_verts];
    let mut samples: Vec<(f64, f64, usize, usize)> =
        Vec::with_capacity(total_triangles / stride + 1);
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
        return empty_not_verified_report(
            n_verts,
            min_allowed_mm,
            total_triangles,
            sampled_triangles,
            "Keine gueltigen Gegenwand-Strahltreffer (offene Schale oder invertierte Normalen)."
                .into(),
            "NOT_VERIFIED: Keine geschlossene Gegenwand gefunden.".into(),
            ThicknessSample::Unmeasured,
        );
    }

    samples.sort_by(|a, b| a.0.total_cmp(&b.0));

    let total_measured_area_mm2: f64 = samples.iter().map(|s| s.1).sum();
    let sampling_coverage_pct = (sampled_triangles as f64 / total_triangles as f64) * 100.0;
    let measurement_coverage_pct = (samples.len() as f64 / sampled_triangles.max(1) as f64) * 100.0;
    let area_coverage_pct = if total_mesh_area_mm2 > 1e-12 {
        (total_measured_area_mm2 / total_mesh_area_mm2 * 100.0).clamp(0.0, 100.0)
    } else {
        0.0
    };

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
        .fold(0.0_f64, |acc, v| acc + v);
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

    // NEVER replace unmeasured vertices with mean_thickness_mm: preserve explicit Unmeasured / None!
    let mut unmeasured_vertex_count = 0usize;
    let mut vertex_samples = Vec::with_capacity(n_verts);
    let mut vertex_thickness_mm = Vec::with_capacity(n_verts);
    for v in vertex_min_t {
        if v.is_finite() {
            vertex_samples.push(ThicknessSample::Measured {
                value_mm: v,
                uncertainty_mm,
            });
            vertex_thickness_mm.push(Some(v as f32));
        } else {
            unmeasured_vertex_count += 1;
            vertex_samples.push(ThicknessSample::Unmeasured);
            vertex_thickness_mm.push(None);
        }
    }

    let mut warnings = Vec::new();
    let coverage_complete = sampling_coverage_pct >= 99.0 && area_coverage_pct >= 80.0;
    if !coverage_complete {
        warnings.push(format!(
            "Unvollstaendige Messabdeckung (Stichprobe {:.1}%, Flaechenabdeckung {:.1}%, {} ungemessene Knoten): kein globales PASS moeglich.",
            sampling_coverage_pct, area_coverage_pct, unmeasured_vertex_count
        ));
    } else if unmeasured_vertex_count > 0 {
        warnings.push(format!(
            "{unmeasured_vertex_count} von {n_verts} Knoten ohne direkten Gegenwand-Treffer sind explizit als Unmeasured markiert."
        ));
    }

    let status = if min_thickness_mm + 1e-3 < min_allowed_mm {
        warnings.push(format!(
            "Lokale Mindestwandstaerke unterschritten: t_min={:.2} mm < Grenzwert {:.2} mm ({} kritische Zone(n), {:.1}% Oberflaechenanteil).",
            min_thickness_mm, min_allowed_mm, thin_region_count, thin_area_pct
        ));
        WallThicknessStatus::Fail
    } else if !coverage_complete {
        WallThicknessStatus::NotVerified
    } else if min_thickness_mm - uncertainty_mm + 1e-3 < min_allowed_mm {
        warnings.push(format!(
            "Grenznahe Wandstaerke innerhalb der Netz-Unsicherheit (±{:.3} mm): t_min={:.2} mm vs. Grenzwert {:.2} mm -> B-Rep-Nachpruefung erforderlich.",
            uncertainty_mm, min_thickness_mm, min_allowed_mm
        ));
        WallThicknessStatus::NotVerified
    } else {
        WallThicknessStatus::Pass
    };
    let passed = status == WallThicknessStatus::Pass;

    let status_lbl = match status {
        WallThicknessStatus::Pass => "PASS",
        WallThicknessStatus::Fail => "FAIL",
        WallThicknessStatus::NotVerified => "NOT_VERIFIED",
    };
    let summary_de = format!(
        "{status_lbl}: t_min={:.2} mm (±{:.3} mm, Grenzwert {:.2} mm), P05={:.2} mm, Mittel={:.2} mm, Abdeckung={:.1}%, {} kritische Zone(n).",
        min_thickness_mm,
        uncertainty_mm,
        min_allowed_mm,
        p05_thickness_mm,
        mean_thickness_mm,
        area_coverage_pct,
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
        uncertainty_mm,
        brep_verified: false,
        thin_area_mm2,
        total_measured_area_mm2,
        thin_area_pct,
        total_triangles,
        sampled_triangles,
        measured_triangles: samples.len(),
        sampling_coverage_pct,
        measurement_coverage_pct,
        area_coverage_pct,
        unmeasured_vertex_count,
        thin_region_count,
        hotspots,
        vertex_samples,
        vertex_thickness_mm,
        warnings,
        summary_de,
    }
}

/// Two-stage industrial wall-thickness verification:
/// 1. Fast mesh ray-cast map over `display_mesh`,
/// 2. Exact analytical B-Rep bore-to-bore & bore-to-outer-wall ligament verification from `solid`
///    plus fine metrology re-tessellation whenever the display mesh is coarse or near-threshold.
pub fn analyze_wall_thickness_with_brep(
    solid: &BrepSolid,
    display_mesh: &RenderMesh,
    min_allowed_mm: f64,
) -> WallThicknessReport {
    let mut rep = analyze_wall_thickness(display_mesh, min_allowed_mm);
    if !min_allowed_mm.is_finite() || min_allowed_mm <= 0.0 {
        return rep;
    }

    // Re-tessellate at metrology precision only if display mesh is NotVerified, coarse relative
    // to the tolerance, or falls near the min_allowed_mm guard band. Preserve `display_mesh`-indexed
    // vertex heatmaps (`vertex_thickness_mm` / `vertex_samples`) so UI rendering never mismatches indices.
    let fine_mesh_opt = if rep.status == WallThicknessStatus::NotVerified
        || rep.uncertainty_mm > (min_allowed_mm * 0.15).max(0.15)
        || (rep.min_thickness_mm - rep.uncertainty_mm) < min_allowed_mm * 1.15
    {
        let orig_vertex_thickness = rep.vertex_thickness_mm.clone();
        let orig_vertex_samples = rep.vertex_samples.clone();
        let fine = solid.tessellate(0.03, 0.18);
        let mut fine_rep = analyze_wall_thickness(&fine, min_allowed_mm);
        // Never discard a genuine thin-wall `Fail` discovered on the finer metrology mesh solely
        // because large meshes (> 250k tris) activate triangle striding and report lower coverage!
        let fine_found_worse_fail = fine_rep.measured_triangles > 0
            && fine_rep.status == WallThicknessStatus::Fail
            && (rep.status != WallThicknessStatus::Fail
                || fine_rep.min_thickness_mm < rep.min_thickness_mm);
        let fine_better_coverage = fine_rep.measured_triangles > 0
            && fine_rep.sampling_coverage_pct >= rep.sampling_coverage_pct - 1e-6;
        if fine_found_worse_fail {
            rep = fine_rep;
            if orig_vertex_thickness.len() == display_mesh.positions.len() {
                rep.vertex_thickness_mm = orig_vertex_thickness;
                rep.vertex_samples = orig_vertex_samples;
            }
        } else if fine_better_coverage {
            // P1 guard: NEVER silently overwrite a Stage-1 `Fail` with a Stage-2 `Pass` unless
            // EVERY Stage-1 thin hotspot is mathematically disproved by exact OCCT B-Rep geometry:
            //   (1) disjoint face pair minimum distance >= min_allowed_mm + uncertainty_mm, OR
            //   (2) exact B-Rep surface projection + 8-point BRepClass3d_SolidClassifier ray
            //       along the true inward surface normal proves full solid thickness >= threshold
            //       (handles adjacent fillet/chamfer faces whose global face distance is 0 at the shared edge).
            let can_safely_replace_stage1_fail = if rep.status == WallThicknessStatus::Fail
                && fine_rep.status != WallThicknessStatus::Fail
            {
                let threshold_mm = min_allowed_mm + fine_rep.uncertainty_mm;
                let failing_hotspots: Vec<&ThinWallHotspot> = rep
                    .hotspots
                    .iter()
                    .filter(|h| h.thickness_mm < min_allowed_mm)
                    .collect();
                !failing_hotspots.is_empty()
                    && failing_hotspots.iter().all(|h| {
                        // Proof 1: global exact B-Rep minimum face separation for non-adjacent faces
                        if h.face_id != 0
                            && h.opposing_face_id != 0
                            && h.face_id != h.opposing_face_id
                            && solid
                                .measure_faces_distance(h.face_id, h.opposing_face_id)
                                .is_some_and(|m| {
                                    m.min_distance_mm.is_finite()
                                        && m.min_distance_mm >= threshold_mm
                                })
                        {
                            return true;
                        }
                        // Proof 2: exact local B-Rep normal-ray solid classification at the hotspot
                        let cands = if h.face_id != 0 {
                            vec![vec![h.face_id]]
                        } else {
                            vec![Vec::new()]
                        };
                        let projs = solid.project_points_to_faces(&[h.position_mm], &cands);
                        let Some(pr) = projs.first().filter(|p| p.valid) else {
                            return false;
                        };
                        let n_len = norm3(pr.normal);
                        if !n_len.is_finite() || n_len < 0.5 {
                            return false;
                        }
                        let n_unit = [
                            pr.normal[0] / n_len,
                            pr.normal[1] / n_len,
                            pr.normal[2] / n_len,
                        ];
                        let eps_dir = (threshold_mm * 0.02).clamp(0.01, 0.05);
                        let p_neg = [
                            pr.closest_mm[0] - n_unit[0] * eps_dir,
                            pr.closest_mm[1] - n_unit[1] * eps_dir,
                            pr.closest_mm[2] - n_unit[2] * eps_dir,
                        ];
                        let p_pos = [
                            pr.closest_mm[0] + n_unit[0] * eps_dir,
                            pr.closest_mm[1] + n_unit[1] * eps_dir,
                            pr.closest_mm[2] + n_unit[2] * eps_dir,
                        ];
                        let dir_cls = solid.classify_points_in_solid(&[p_neg, p_pos]);
                        let d_in = if dir_cls.first().copied() == Some(true) {
                            [-n_unit[0], -n_unit[1], -n_unit[2]]
                        } else if dir_cls.get(1).copied() == Some(true) {
                            n_unit
                        } else {
                            return false;
                        };
                        let fracs = [0.05, 0.15, 0.30, 0.45, 0.60, 0.75, 0.90, 0.99];
                        let probes: Vec<[f64; 3]> = fracs
                            .iter()
                            .map(|&f| {
                                let d = f * threshold_mm;
                                [
                                    pr.closest_mm[0] + d_in[0] * d,
                                    pr.closest_mm[1] + d_in[1] * d,
                                    pr.closest_mm[2] + d_in[2] * d,
                                ]
                            })
                            .collect();
                        let inside = solid.classify_points_in_solid(&probes);
                        inside.len() == probes.len() && inside.iter().all(|&in_s| in_s)
                    })
            } else {
                true
            };

            if can_safely_replace_stage1_fail {
                if rep.status == WallThicknessStatus::Fail
                    && fine_rep.status != WallThicknessStatus::Fail
                {
                    fine_rep.warnings.push(
                        "Stufe-1-Grobnetz-Unterschreitung wurde per exakter OCCT-B-Rep-Flaechendistanz als Sehnenfehler widerlegt."
                            .into(),
                    );
                }
                rep = fine_rep;
                if orig_vertex_thickness.len() == display_mesh.positions.len() {
                    rep.vertex_thickness_mm = orig_vertex_thickness;
                    rep.vertex_samples = orig_vertex_samples;
                }
            } else {
                // Stage-1 reported a thin wall that exact B-Rep face distance could NOT disprove:
                // NEVER downgrade Fail -> Pass; preserve Fail or escalate to conservative NotVerified.
                rep.warnings.push(format!(
                    "Stufe-1-Grobnetz meldete Duennstelle (t_min={:.3} mm < {:.2} mm), die im Feinnetz ({:.3} mm) nicht durch exakte B-Rep-Flaechendistanz widerlegt werden konnte — FAIL wird nicht ueberschrieben.",
                    rep.min_thickness_mm, min_allowed_mm, fine_rep.min_thickness_mm
                ));
            }
        }
        Some(fine)
    } else {
        None
    };
    let active_mesh = fine_mesh_opt.as_ref().unwrap_or(display_mesh);

    // Stage-2 analytical OCCT cylindrical ligament audit:
    // Checks exact axis-to-axis separation between parallel internal bores (`d_axis - r_a - r_b`)
    // and between concentric/parallel internal bores and external cylinders (`R_ext - r_int - d_axis`).
    struct CylEntry {
        face_id: u32,
        center: [f64; 3],
        axis: [f64; 3],
        radius: f64,
        is_internal: bool,
        axial_min: f64,
        axial_max: f64,
    }
    let mut cyls: Vec<CylEntry> = Vec::new();
    for f in &active_mesh.faces {
        if !f.is_cylindrical || !f.radius_mm.is_finite() || f.radius_mm <= 1e-4 {
            continue;
        }
        let origin = [
            f64::from(f.axis_origin[0]),
            f64::from(f.axis_origin[1]),
            f64::from(f.axis_origin[2]),
        ];
        let dir = [
            f64::from(f.normal[0]),
            f64::from(f.normal[1]),
            f64::from(f.normal[2]),
        ];
        let r_exact = f.radius_mm;
        let n = norm3(dir);
        if !n.is_finite() || n < 1e-9 || !r_exact.is_finite() || r_exact <= 1e-4 {
            continue;
        }
        let mut axis = [dir[0] / n, dir[1] / n, dir[2] / n];
        // Sign-canonicalize cylinder axis so parallel cylinders with OCCT `+axis` vs `-axis`
        // orientations always project onto the exact same axial coordinate frame!
        let flip = if axis[0].abs() > 1e-6 {
            axis[0] < 0.0
        } else if axis[1].abs() > 1e-6 {
            axis[1] < 0.0
        } else {
            axis[2] < 0.0
        };
        if flip {
            axis = [-axis[0], -axis[1], -axis[2]];
        }
        // Project all 8 face bbox corners onto axis to determine true axial span
        let xs = [f64::from(f.bbox_min[0]), f64::from(f.bbox_max[0])];
        let ys = [f64::from(f.bbox_min[1]), f64::from(f.bbox_max[1])];
        let zs = [f64::from(f.bbox_min[2]), f64::from(f.bbox_max[2])];
        let mut axial_min = f64::INFINITY;
        let mut axial_max = f64::NEG_INFINITY;
        for &x in &xs {
            for &y in &ys {
                for &z in &zs {
                    let p = dot3([x, y, z], axis);
                    axial_min = axial_min.min(p);
                    axial_max = axial_max.max(p);
                }
            }
        }
        // Deduplicate split halves of the exact same cylinder
        let already = cyls.iter_mut().find(|c| {
            let parallel = dot3(c.axis, axis).abs() > 0.998;
            let delta = sub3(origin, c.center);
            let proj = dot3(delta, axis);
            let perp = sub3(delta, [axis[0] * proj, axis[1] * proj, axis[2] * proj]);
            parallel
                && norm3(perp) < 0.05
                && (c.radius - r_exact).abs() < 0.05
                && c.is_internal == f.is_internal
        });
        if let Some(ex) = already {
            ex.axial_min = ex.axial_min.min(axial_min);
            ex.axial_max = ex.axial_max.max(axial_max);
        } else {
            cyls.push(CylEntry {
                face_id: f.id,
                center: origin,
                axis,
                radius: r_exact,
                is_internal: f.is_internal,
                axial_min,
                axial_max,
            });
        }
    }

    let mut analytical_min_mm = if rep.measured_triangles > 0 && rep.min_thickness_mm.is_finite() {
        rep.min_thickness_mm
    } else {
        f64::INFINITY
    };
    let mut found_analytical_ligament = false;
    for i in 0..cyls.len() {
        for j in (i + 1)..cyls.len() {
            let a = &cyls[i];
            let b = &cyls[j];
            if dot3(a.axis, b.axis).abs() < 0.995 {
                continue;
            }
            // Check axial overlap
            let ov_min = a.axial_min.max(b.axial_min);
            let ov_max = a.axial_max.min(b.axial_max);
            if ov_max - ov_min < 0.1 {
                continue;
            }
            let delta = sub3(b.center, a.center);
            let proj = dot3(delta, a.axis);
            let perp = sub3(
                delta,
                [a.axis[0] * proj, a.axis[1] * proj, a.axis[2] * proj],
            );
            let axis_dist = norm3(perp);
            let ligament_opt = if a.is_internal && b.is_internal {
                let lig = axis_dist - a.radius - b.radius;
                if lig > 1e-4 {
                    Some(lig)
                } else {
                    None
                }
            } else if a.is_internal != b.is_internal {
                let (inner, outer) = if a.is_internal { (a, b) } else { (b, a) };
                let lig = outer.radius - inner.radius - axis_dist;
                if lig > 1e-4 {
                    Some(lig)
                } else {
                    None
                }
            } else {
                None
            };

            if let Some(mut lig) = ligament_opt {
                let mid_ax = 0.5 * (ov_min + ov_max);
                // Refine analytical estimate with exact OCCT BRepExtrema_DistShapeShape when available
                if let Some(m) = solid.measure_faces_distance(a.face_id, b.face_id) {
                    if m.min_distance_mm.is_finite()
                        && m.min_distance_mm > 1e-4
                        && (m.min_distance_mm - lig).abs() <= 0.05
                    {
                        lig = m.min_distance_mm;
                    }
                }
                // Build radial witness points at mid-axial plane and verify material continuity
                // via exact OCCT BRepClass3d_SolidClassifier so an air pocket is never mistaken
                // for a solid wall ligament. For concentric cylinders (e.g. slotted collets),
                // probe 12 azimuthal directions around `a.axis` so radial slots never hide a real wall.
                let start_cyl = if !a.is_internal && b.is_internal {
                    b
                } else {
                    a
                };
                let base_start = [
                    start_cyl.center[0]
                        + start_cyl.axis[0] * (mid_ax - dot3(start_cyl.center, start_cyl.axis)),
                    start_cyl.center[1]
                        + start_cyl.axis[1] * (mid_ax - dot3(start_cyl.center, start_cyl.axis)),
                    start_cyl.center[2]
                        + start_cyl.axis[2] * (mid_ax - dot3(start_cyl.center, start_cyl.axis)),
                ];
                let candidate_dirs: Vec<[f64; 3]> = if axis_dist > 1e-9 {
                    let raw = [
                        perp[0] / axis_dist,
                        perp[1] / axis_dist,
                        perp[2] / axis_dist,
                    ];
                    let d = if a.is_internal && !b.is_internal {
                        [-raw[0], -raw[1], -raw[2]]
                    } else {
                        raw
                    };
                    vec![d]
                } else {
                    let trial = if a.axis[0].abs() < 0.8 {
                        [1.0, 0.0, 0.0]
                    } else {
                        [0.0, 1.0, 0.0]
                    };
                    let tp = dot3(trial, a.axis);
                    let orth = sub3(trial, [a.axis[0] * tp, a.axis[1] * tp, a.axis[2] * tp]);
                    let on = norm3(orth).max(1e-12);
                    let u_hat = [orth[0] / on, orth[1] / on, orth[2] / on];
                    let v_hat = [
                        a.axis[1] * u_hat[2] - a.axis[2] * u_hat[1],
                        a.axis[2] * u_hat[0] - a.axis[0] * u_hat[2],
                        a.axis[0] * u_hat[1] - a.axis[1] * u_hat[0],
                    ];
                    (0..12)
                        .map(|k| {
                            let theta = (k as f64) * (std::f64::consts::TAU / 12.0);
                            let (c, s) = (theta.cos(), theta.sin());
                            [
                                c * u_hat[0] + s * v_hat[0],
                                c * u_hat[1] + s * v_hat[1],
                                c * u_hat[2] + s * v_hat[2],
                            ]
                        })
                        .collect()
                };
                for start_dir in candidate_dirs {
                    let pos_a = [
                        base_start[0] + start_dir[0] * start_cyl.radius,
                        base_start[1] + start_dir[1] * start_cyl.radius,
                        base_start[2] + start_dir[2] * start_cyl.radius,
                    ];
                    let pos_b = [
                        pos_a[0] + start_dir[0] * lig,
                        pos_a[1] + start_dir[1] * lig,
                        pos_a[2] + start_dir[2] * lig,
                    ];
                    let probe_pts = [
                        [
                            pos_a[0] + 0.25 * (pos_b[0] - pos_a[0]),
                            pos_a[1] + 0.25 * (pos_b[1] - pos_a[1]),
                            pos_a[2] + 0.25 * (pos_b[2] - pos_a[2]),
                        ],
                        [
                            0.5 * (pos_a[0] + pos_b[0]),
                            0.5 * (pos_a[1] + pos_b[1]),
                            0.5 * (pos_a[2] + pos_b[2]),
                        ],
                        [
                            pos_a[0] + 0.75 * (pos_b[0] - pos_a[0]),
                            pos_a[1] + 0.75 * (pos_b[1] - pos_a[1]),
                            pos_a[2] + 0.75 * (pos_b[2] - pos_a[2]),
                        ],
                    ];
                    let in_solid = solid.classify_points_in_solid(&probe_pts);
                    if in_solid.len() == 3 && in_solid.iter().all(|&inside| inside) {
                        if lig < analytical_min_mm {
                            analytical_min_mm = lig;
                            found_analytical_ligament = true;
                            rep.hotspots.insert(
                                0,
                                ThinWallHotspot {
                                    position_mm: pos_a,
                                    opposing_point_mm: pos_b,
                                    thickness_mm: lig,
                                    face_id: a.face_id,
                                    opposing_face_id: b.face_id,
                                },
                            );
                            rep.hotspots.truncate(8);
                        }
                        break;
                    }
                }
            }
        }
    }

    let has_valid_measurement = rep.measured_triangles > 0 || found_analytical_ligament;
    rep.brep_verified = has_valid_measurement;
    if found_analytical_ligament
        && (!rep.min_thickness_mm.is_finite()
            || rep.measured_triangles == 0
            || analytical_min_mm < rep.min_thickness_mm)
    {
        rep.min_thickness_mm = analytical_min_mm;
        rep.uncertainty_mm = rep.uncertainty_mm.min(0.005);
    }
    rep.thin_region_count = rep
        .hotspots
        .iter()
        .filter(|h| h.thickness_mm < min_allowed_mm)
        .count();
    if has_valid_measurement {
        if rep.min_thickness_mm + 1e-3 < min_allowed_mm {
            rep.status = WallThicknessStatus::Fail;
            rep.passed = false;
            rep.warnings.push(format!(
                "B-Rep-Stegkontrolle: kritischer Mindeststeg t_min={:.3} mm < Grenzwert {:.2} mm.",
                rep.min_thickness_mm, min_allowed_mm
            ));
            rep.summary_de = format!(
                "FAIL: B-Rep-Mindestwandstaerke t_min={:.3} mm < Grenzwert {:.2} mm (Unsicherheit +/-{:.3} mm).",
                rep.min_thickness_mm, min_allowed_mm, rep.uncertainty_mm
            );
        } else if rep.status == WallThicknessStatus::Pass
            && (rep.min_thickness_mm - rep.uncertainty_mm) < min_allowed_mm
        {
            rep.status = WallThicknessStatus::NotVerified;
            rep.passed = false;
            rep.warnings.push(format!(
                "ISO 14253-1 Guard-Band nach B-Rep-Stegkontrolle: t_min={:.3} mm - U={:.3} mm < {:.2} mm.",
                rep.min_thickness_mm, rep.uncertainty_mm, min_allowed_mm
            ));
            rep.summary_de = format!(
                "NOT_VERIFIED: B-Rep-Steg t_min={:.3} mm liegt innerhalb des Messunsicherheits-Guard-Bands +/-{:.3} mm um {:.2} mm.",
                rep.min_thickness_mm, rep.uncertainty_mm, min_allowed_mm
            );
        }
    }
    rep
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
        assert_eq!(rep_plate.unmeasured_vertex_count, 0);
        assert!(rep_plate.area_coverage_pct > 99.0);

        // 2. Hollow cylinder OD=100 mm (R=50), ID=80 mm (R=40), H=60 mm -> exact wall = 10.0 mm
        let outer =
            BrepSolid::make_cylinder(50.0, 60.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).expect("outer");
        let inner =
            BrepSolid::make_cylinder(40.0, 60.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).expect("inner");
        let sleeve = outer.cut(&inner).expect("hollow sleeve");
        let mesh_sleeve = sleeve.tessellate(0.08, 0.15);
        let rep_sleeve = analyze_wall_thickness_with_brep(&sleeve, &mesh_sleeve, 8.0);
        assert_eq!(rep_sleeve.status, WallThicknessStatus::Pass);
        assert!(rep_sleeve.brep_verified);
        assert!(
            (rep_sleeve.min_thickness_mm - 10.0).abs() < 0.1,
            "10 mm hollow sleeve min thickness should be ~10.0 mm, got {:.3}",
            rep_sleeve.min_thickness_mm
        );

        // 3. Same 10 mm sleeve audited against 12 mm minimum threshold MUST FAIL with hotspot
        let rep_fail = analyze_wall_thickness_with_brep(&sleeve, &mesh_sleeve, 12.0);
        assert_eq!(rep_fail.status, WallThicknessStatus::Fail);
        assert!(!rep_fail.passed);
        assert!(rep_fail.thin_region_count >= 1);
        assert!(!rep_fail.hotspots.is_empty());

        // 4. Empty mesh -> NotVerified (never Pass!)
        let rep_empty = analyze_wall_thickness(&RenderMesh::default(), 2.0);
        assert_eq!(rep_empty.status, WallThicknessStatus::NotVerified);
        assert!(!rep_empty.passed);
    }

    #[test]
    fn unmeasured_vertices_are_never_replaced_by_mean_and_thin_bore_ligament_is_caught() {
        // 1. Add an isolated unmeasured open triangle next to a valid 10 mm box:
        //    the 3 stray vertices have NO opposing wall -> MUST be Unmeasured / None (NEVER mean!)
        let blk = BrepSolid::make_box([20.0, 10.0, 20.0], [0.0, 0.0, 0.0]).expect("blk");
        let mut mesh_partial = blk.tessellate(0.2, 0.2);
        let base_v = mesh_partial.positions.len() as u32;
        mesh_partial.positions.push([200.0, 0.0, 0.0]);
        mesh_partial.positions.push([260.0, 0.0, 0.0]);
        mesh_partial.positions.push([200.0, 0.0, 60.0]);
        mesh_partial
            .normals
            .extend_from_slice(&[[0.0, 1.0, 0.0]; 3]);
        mesh_partial.vert_face_ids.extend_from_slice(&[99, 99, 99]);
        mesh_partial
            .indices
            .extend_from_slice(&[base_v, base_v + 1, base_v + 2]);

        let rep_partial = analyze_wall_thickness(&mesh_partial, 2.0);
        assert_eq!(rep_partial.unmeasured_vertex_count, 3);
        for vi in (base_v as usize)..(base_v as usize + 3) {
            assert_eq!(rep_partial.vertex_samples[vi], ThicknessSample::Unmeasured);
            assert_eq!(
                rep_partial.vertex_thickness_mm[vi], None,
                "Unmeasured vertex MUST be None, never replaced with mean_thickness_mm"
            );
        }
        // Stray huge triangle accounts for >20% of area -> area coverage < 80% -> MUST be NotVerified!
        assert!(rep_partial.area_coverage_pct < 80.0);
        assert_eq!(rep_partial.status, WallThicknessStatus::NotVerified);
        assert!(!rep_partial.passed);

        // 2. Thin ligament (1.5 mm steel web) between two parallel Ø10 mm bores spaced 11.5 mm apart
        let housing =
            BrepSolid::make_box([60.0, 25.0, 40.0], [-30.0, 0.0, -20.0]).expect("housing");
        let bore_a =
            BrepSolid::make_cylinder(5.0, 30.0, [-5.75, -2.0, 0.0], [0.0, 1.0, 0.0]).expect("bA");
        let bore_b =
            BrepSolid::make_cylinder(5.0, 30.0, [5.75, -2.0, 0.0], [0.0, 1.0, 0.0]).expect("bB");
        let twin_bore = housing
            .cut(&bore_a)
            .expect("cut A")
            .cut(&bore_b)
            .expect("cut B");
        let mesh_twin = twin_bore.tessellate(0.15, 0.25);
        let rep_lig = analyze_wall_thickness_with_brep(&twin_bore, &mesh_twin, 2.5);
        assert_eq!(rep_lig.status, WallThicknessStatus::Fail);
        assert!(!rep_lig.passed);
        assert!(
            (rep_lig.min_thickness_mm - 1.5).abs() < 0.05,
            "Exact analytical ligament between two R=5 bores at ±5.75 mm must be 1.50 mm, got {:.3} mm",
            rep_lig.min_thickness_mm
        );
    }
}
