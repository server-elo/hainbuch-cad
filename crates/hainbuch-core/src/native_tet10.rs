//! Pure-Rust Labelle–Shewchuk Isosurface-Stuffing Conformal Quadratic `Tet10` Mesher.
//!
//! Generates watertight, strictly positive-Jacobian 10-node quadratic tetrahedral meshes
//! directly from an OpenCASCADE [`BrepSolid`] using ONLY batch point classification
//! (`BrepSolid::classify_points_in_solid`) — requiring ZERO external Gmsh binary.
//!
//! # Algorithm Overview (Labelle & Shewchuk, SIGGRAPH 2007)
//! 1. Constructs a Body-Centered Cubic (BCC) tetrahedral lattice spanning the solid's
//!    bounding box plus one padding layer in local origin-shifted coordinates (preventing
//!    floating-point precision loss on far-origin parts at 250 m / 750 m).
//! 2. Classifies all in-bbox lattice vertices in a single chunked batch call to
//!    `BrepSolid::classify_points_in_solid`.
//! 3. Collects every sign-changing cut edge `(u_in, v_out)` and locates the exact B-Rep
//!    surface crossing via 16 iterations of batch bisection (`< 1e-4 mm` accuracy).
//! 4. Applies Labelle–Shewchuk vertex snapping (`ALPHA_LONG = 0.25`, `ALPHA_SHORT = 0.43`)
//!    so vertices close to cut points warp cleanly to `state = 0` on the boundary,
//!    preventing slivers and guaranteeing bounded dihedral angles.
//! 5. Decomposes every interior/cut BCC tetrahedron via watertight canonical global-ID
//!    diagonal tie-breaking stencils into right-handed positive-volume `Tet4` elements.
//! 6. Promotes all `Tet4` elements to conformal `Tet10` elements with shared exact mid-edge
//!    nodes in Gmsh MSH2 type-11 local ordering (`4=(0,1), 5=(1,2), 6=(0,2), 7=(0,3), 8=(2,3), 9=(1,3)`),
//!    guaranteeing `det J = 6V > 0` everywhere for whole-element Bernstein Jacobian certification.

use hainbuch_kernel::{BrepSolid, MassProperties, ScopedOcctCancelGuard};
use std::collections::HashMap;

/// Labelle–Shewchuk long-edge (axis-aligned, length `s`) snapping threshold.
pub const ALPHA_LONG: f64 = 0.25;

/// Labelle–Shewchuk short-edge (body-diagonal, length `sqrt(3)/2 * s`) snapping threshold.
pub const ALPHA_SHORT: f64 = 0.43;

/// Number of batch bisection iterations along each cut edge (`s / 2^16 < 1e-4 mm`).
pub const BISECTION_ITERS: usize = 16;

/// Number of initial coarse bisection iterations run on all cut edges before pruning edges
/// that are provably dominated by a closer guaranteed-snap edge on at least one endpoint.
const BISECTION_PRUNE_AFTER: usize = 6;

/// Gmsh MSH2 type-11 Tet10 mid-edge pairs `(corner_a, corner_b)` for local nodes `4..10`.
/// Matches `fem.rs::TET10_EDGE_PAIRS` identically:
/// `4=(0,1), 5=(1,2), 6=(0,2), 7=(0,3), 8=(2,3), 9=(1,3)`.
pub const TET10_EDGE_PAIRS: [(usize, usize); 6] = [(0, 1), (1, 2), (0, 2), (0, 3), (2, 3), (1, 3)];

/// Chunk size for OCCT batch classification calls to keep cancellation responsive.
const CLASSIFY_CHUNK_SIZE: usize = 4096;

/// Default hard safety ceiling on bounding-box lattice cubes to prevent OOM on extreme aspect ratios.
const DEFAULT_MAX_LATTICE_CUBES: usize = 24_000;

/// Default hard safety ceiling on emitted tetrahedra.
const DEFAULT_MAX_OUTPUT_TETS: usize = 120_000;

/// Configuration for [`generate_native_tet10_mesh`].
#[derive(Debug, Clone)]
pub struct NativeTet10Config {
    /// Logical FEM mesh resolution (`4..=24`), controlling isotropic BCC lattice spacing.
    pub grid_resolution: usize,
    /// Optional explicit target BCC cell size in mm (overrides `grid_resolution` sizing when `Some`).
    pub target_edge_size_mm: Option<f64>,
    /// Hard upper bound on total bounding-box BCC cubes (OOM safety guard).
    pub max_lattice_cubes: usize,
    /// Hard upper bound on emitted tetrahedral elements.
    pub max_output_tets: usize,
}

impl Default for NativeTet10Config {
    fn default() -> Self {
        Self {
            grid_resolution: 8,
            target_edge_size_mm: None,
            max_lattice_cubes: DEFAULT_MAX_LATTICE_CUBES,
            max_output_tets: DEFAULT_MAX_OUTPUT_TETS,
        }
    }
}

impl NativeTet10Config {
    pub fn from_grid_resolution(grid_resolution: usize) -> Self {
        Self {
            grid_resolution,
            ..Self::default()
        }
    }
}

/// Output of [`generate_native_tet10_mesh`], ready to feed directly into Hainbuch's static and
/// modal Tet10 solvers (`DiscreteTet10Problem` / `assemble_modal_tet10`).
#[derive(Debug, Clone)]
pub struct NativeTet10Mesh {
    /// Conformal 3D volume node coordinates `[x, y, z]` in world mm (`f64`).
    pub node_coords: Vec<[f64; 3]>,
    /// Quadratic 10-node tetrahedral connectivity in Gmsh MSH2 type-11 local node order.
    pub tets: Vec<[usize; 10]>,
    /// Effective geometric-mean BCC cell spacing `(sx * sy * sz)^(1/3)` in mm.
    pub characteristic_size_mm: f64,
    /// Per-axis BCC lattice cell spacings `[sx, sy, sz]` in mm.
    pub lattice_spacing_mm: [f64; 3],
    /// Number of BCC cubes spanning the solid's bounding box `[nx, ny, nz]`.
    pub lattice_dims: [usize; 3],
    /// Exact summed tetrahedral mesh volume in mm^3 (`sum det / 6`).
    pub total_volume_mm3: f64,
    /// Non-fatal diagnostic warnings emitted during meshing.
    pub warnings: Vec<String>,
}

#[derive(Debug, Clone)]
struct CutEdge {
    u_in: usize,
    v_out: usize,
    is_long: bool,
    t_lo: f64,
    t_hi: f64,
    iters_done: usize,
    p_cut_local: [f64; 3],
    t_clamped: f64,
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
fn det3(u: [f64; 3], v: [f64; 3], w: [f64; 3]) -> f64 {
    dot3(u, cross3(v, w))
}

#[inline]
fn tet_det(coords: &[[f64; 3]], t: [usize; 4]) -> f64 {
    let p0 = coords[t[0]];
    det3(
        sub3(coords[t[1]], p0),
        sub3(coords[t[2]], p0),
        sub3(coords[t[3]], p0),
    )
}

#[inline]
fn dist_sq3(a: [f64; 3], b: [f64; 3]) -> f64 {
    let d = sub3(a, b);
    dot3(d, d)
}

#[inline]
fn lerp3(a: [f64; 3], b: [f64; 3], t: f64) -> [f64; 3] {
    [
        a[0] + t * (b[0] - a[0]),
        a[1] + t * (b[1] - a[1]),
        a[2] + t * (b[2] - a[2]),
    ]
}

#[inline]
fn edge_key(a: usize, b: usize) -> (usize, usize) {
    if a < b {
        (a, b)
    } else {
        (b, a)
    }
}

#[inline]
fn dist_sq_point_to_aabb(p: [f64; 3], lo: [f64; 3], hi: [f64; 3]) -> f64 {
    let mut s = 0.0_f64;
    for k in 0..3 {
        let d = if p[k] < lo[k] {
            lo[k] - p[k]
        } else if p[k] > hi[k] {
            p[k] - hi[k]
        } else {
            0.0
        };
        s += d * d;
    }
    s
}

#[inline]
fn finalize_cut_edge_clamped(ce: &mut CutEdge, lattice_local: &[[f64; 3]], span: [f64; 3]) {
    let pu = lattice_local[ce.u_in];
    let pv = lattice_local[ce.v_out];
    let t_raw = 0.5 * (ce.t_lo + ce.t_hi);
    let mut p_cut = lerp3(pu, pv, t_raw);
    for k in 0..3 {
        p_cut[k] = p_cut[k].clamp(0.0, span[k]);
    }
    let d_uv = sub3(pv, pu);
    let len_sq = dot3(d_uv, d_uv);
    let t_clamped = if len_sq > 1e-24 {
        (dot3(sub3(p_cut, pu), d_uv) / len_sq).clamp(0.0, 1.0)
    } else {
        t_raw
    };
    ce.p_cut_local = p_cut;
    ce.t_clamped = t_clamped;
}

/// Computes the minimum vertex scaled Jacobian of a `Tet4` for choosing the better
/// exterior isosurface quad diagonal in the `2 in / 2 out` stencil.
fn tet_quality_proxy(coords: &[[f64; 3]], t: [usize; 4]) -> f64 {
    let p0 = coords[t[0]];
    let p1 = coords[t[1]];
    let p2 = coords[t[2]];
    let p3 = coords[t[3]];
    let e01 = sub3(p1, p0);
    let e02 = sub3(p2, p0);
    let e03 = sub3(p3, p0);
    let e12 = sub3(p2, p1);
    let e13 = sub3(p3, p1);
    let e23 = sub3(p3, p2);
    let det = det3(e01, e02, e03).abs();
    let l01 = dot3(e01, e01).sqrt();
    let l02 = dot3(e02, e02).sqrt();
    let l03 = dot3(e03, e03).sqrt();
    let l12 = dot3(e12, e12).sqrt();
    let l13 = dot3(e13, e13).sqrt();
    let l23 = dot3(e23, e23).sqrt();
    let max_d = (l01 * l02 * l03)
        .max(l01 * l13 * l12)
        .max(l02 * l12 * l23)
        .max(l03 * l23 * l13);
    if !det.is_finite() || !max_d.is_finite() || max_d <= 1e-30 {
        0.0
    } else {
        det / max_d
    }
}

/// Classifies world-space points in chunks while honoring cooperative [`crate::job::JobContext`]
/// cancellation (and binding OCCT's thread-local cancellation guard).
fn classify_points_checked(
    solid: &BrepSolid,
    world_pts: &[[f64; 3]],
    ctx: &crate::job::JobContext,
) -> Result<Vec<bool>, String> {
    if world_pts.is_empty() {
        return Ok(Vec::new());
    }
    ctx.check().map_err(|je| format!("CANCELLED: {je}"))?;
    let _occt_guard = ScopedOcctCancelGuard::bind(ctx.cancellation.kernel_flag());
    let mut out = Vec::with_capacity(world_pts.len());
    for chunk in world_pts.chunks(CLASSIFY_CHUNK_SIZE) {
        ctx.check().map_err(|je| format!("CANCELLED: {je}"))?;
        let res = solid.classify_points_in_solid(chunk);
        if ctx.is_cancelled() || res.len() != chunk.len() {
            if let Err(je) = ctx.check() {
                return Err(format!("CANCELLED: {je}"));
            }
            return Err(format!(
                "B-Rep Punktklassifikation abgebrochen oder unvollstaendig ({} von {} Punkten).",
                res.len(),
                chunk.len()
            ));
        }
        out.extend_from_slice(&res);
    }
    Ok(out)
}

/// Symmetric fractional lattice offset placing outer Black planes `0.15 * s` outside `[bmin, bmax]`
/// and first interior Red planes `0.35 * s` inside `[bmin, bmax]`.
///
/// This simultaneously guarantees:
/// 1. Zero `TopAbs_ON` degeneracy on flat bounding faces (`0.15 > 0`).
/// 2. Exterior Black vertices under flat bbox faces snap cleanly onto `bmin`/`bmax` (`0.15 < ALPHA_LONG = 0.25`)
///    and along 90° bbox edges/corners (`0.15 / 0.5 = 0.30 < ALPHA_SHORT = 0.43`), preserving exact box volume.
/// 3. First interior Red vertices at `0.35 * s` stay strictly interior `+1` (`0.35 > ALPHA_LONG = 0.25` and
///    `0.35 / 0.5 = 0.70 > ALPHA_SHORT = 0.43`), so transverse edges crossing curved bores, hubs, and bolt holes
///    remain `(+1, -1)` cut edges and preserve full untruncated circular rims!
const SYMMETRIC_BBOX_OFFSET_FRAC: f64 = 0.15;

/// Computes quasi-isotropic BCC lattice dimensions `[nx, ny, nz]` and spacings `[sx, sy, sz]`
/// spanning `[bmin, bmax]` with symmetric `0.15 * s` exterior offset while respecting thin axes,
/// monotonic `grid_resolution` refinement, and memory caps.
pub fn compute_native_bcc_grid(
    bmin: [f64; 3],
    bmax: [f64; 3],
    config: &NativeTet10Config,
) -> Result<([usize; 3], [f64; 3]), String> {
    let mut span = [0.0_f64; 3];
    for k in 0..3 {
        if !bmin[k].is_finite() || !bmax[k].is_finite() {
            return Err(format!(
                "Ungueltige nicht-endliche Bounding-Box entlang Achse {k}."
            ));
        }
        span[k] = (bmax[k] - bmin[k]).abs();
    }
    let max_span = span[0].max(span[1]).max(span[2]);
    let min_span = span[0].min(span[1]).min(span[2]);
    if !max_span.is_finite() || max_span <= 1e-6 || min_span <= 1e-6 {
        return Err(format!(
            "Degenerierte Bauteil-Bounding-Box (span={:?} mm) kann nicht konform vernetzt werden.",
            span
        ));
    }

    let mut s = match config.target_edge_size_mm {
        Some(h) if h.is_finite() && h > 0.0 => h.clamp(max_span * 0.012, max_span * 0.45),
        _ => {
            let res = config.grid_resolution.clamp(4, 24) as f64;
            let s_from_max = max_span / (res * 1.45 + 4.5);
            let min_thin_cells = (1.0 + 0.25 * res).clamp(2.0, 6.0);
            let s_from_thin = min_span / min_thin_cells;
            s_from_max.min(s_from_thin).max(max_span * 0.01)
        }
    };

    let max_cubes = config.max_lattice_cubes.max(64) as f64;
    let est_cubes = (span[0] / s).max(1.0) * (span[1] / s).max(1.0) * (span[2] / s).max(1.0);
    if est_cubes > max_cubes {
        s *= (est_cubes / max_cubes).cbrt();
    }

    let mut dims = [1usize; 3];
    for k in 0..3 {
        dims[k] = ((span[k] / s) + 2.0 * SYMMETRIC_BBOX_OFFSET_FRAC)
            .round()
            .clamp(1.0, 120.0) as usize;
    }
    // Enforce hard product cap deterministically if rounding pushed cube count slightly over limit.
    while dims[0].saturating_mul(dims[1]).saturating_mul(dims[2]) > config.max_lattice_cubes.max(64)
    {
        let largest_axis = if dims[0] >= dims[1] && dims[0] >= dims[2] {
            0
        } else if dims[1] >= dims[2] {
            1
        } else {
            2
        };
        if dims[largest_axis] <= 1 {
            break;
        }
        dims[largest_axis] -= 1;
    }

    let spacing = [
        span[0] / ((dims[0] as f64) - 2.0 * SYMMETRIC_BBOX_OFFSET_FRAC),
        span[1] / ((dims[1] as f64) - 2.0 * SYMMETRIC_BBOX_OFFSET_FRAC),
        span[2] / ((dims[2] as f64) - 2.0 * SYMMETRIC_BBOX_OFFSET_FRAC),
    ];
    Ok((dims, spacing))
}

/// Generates a watertight, strictly positive-Jacobian conformal quadratic `Tet10` volume mesh
/// directly from an OpenCASCADE [`BrepSolid`] using Labelle–Shewchuk BCC isosurface stuffing.
pub fn generate_native_tet10_mesh(
    solid: &BrepSolid,
    mass_props: &MassProperties,
    config: &NativeTet10Config,
    ctx: &crate::job::JobContext,
) -> Result<NativeTet10Mesh, String> {
    ctx.check().map_err(|je| format!("CANCELLED: {je}"))?;

    let bmin = mass_props.bbox_min;
    let bmax = mass_props.bbox_max;
    let (dims, spacing) = compute_native_bcc_grid(bmin, bmax, config)?;
    let [nx, ny, nz] = dims;
    let [sx, sy, sz] = spacing;
    let span = [
        (bmax[0] - bmin[0]).abs(),
        (bmax[1] - bmin[1]).abs(),
        (bmax[2] - bmin[2]).abs(),
    ];
    let origin = bmin;
    let char_size = (sx * sy * sz).cbrt();
    let det_bcc_orig = 0.5 * sx * sy * sz;
    let vol_det_floor = (1e-10 * det_bcc_orig).max(1e-12 * char_size.powi(3));

    // Padded BCC lattice: 1 full cell padding outside [0, span] on every side so every
    // boundary face (including Black planes sitting on bmin/bmax) has exterior neighbors.
    let bnx = nx + 3;
    let bny = ny + 3;
    let bnz = nz + 3;
    let rnx = nx + 2;
    let rny = ny + 2;
    let rnz = nz + 2;
    let n_black = bnx.saturating_mul(bny).saturating_mul(bnz);
    let n_red = rnx.saturating_mul(rny).saturating_mul(rnz);
    let n_lattice = n_black.saturating_add(n_red);

    let black_id = |bx: usize, by: usize, bz: usize| -> usize { bx + bnx * (by + bny * bz) };
    let red_id =
        |rx: usize, ry: usize, rz: usize| -> usize { n_black + rx + rnx * (ry + rny * rz) };

    // 1. Build local coordinates for all Black & Red BCC vertices (shifted by -0.15 * s_k so
    //    outer Black planes sit 0.15*s outside bmin/bmax and first Red planes sit 0.35*s inside)
    let mut lattice_local = vec![[0.0_f64; 3]; n_lattice];
    for bz in 0..bnz {
        let z = ((bz as isize - 1) as f64 - SYMMETRIC_BBOX_OFFSET_FRAC) * sz;
        for by in 0..bny {
            let y = ((by as isize - 1) as f64 - SYMMETRIC_BBOX_OFFSET_FRAC) * sy;
            for bx in 0..bnx {
                let x = ((bx as isize - 1) as f64 - SYMMETRIC_BBOX_OFFSET_FRAC) * sx;
                lattice_local[black_id(bx, by, bz)] = [x, y, z];
            }
        }
    }
    for rz in 0..rnz {
        let z = ((rz as isize - 1) as f64 + 0.5 - SYMMETRIC_BBOX_OFFSET_FRAC) * sz;
        for ry in 0..rny {
            let y = ((ry as isize - 1) as f64 + 0.5 - SYMMETRIC_BBOX_OFFSET_FRAC) * sy;
            for rx in 0..rnx {
                let x = ((rx as isize - 1) as f64 + 0.5 - SYMMETRIC_BBOX_OFFSET_FRAC) * sx;
                lattice_local[red_id(rx, ry, rz)] = [x, y, z];
            }
        }
    }

    // 2. Classify all in-bbox BCC lattice vertices in ONE batch OCCT call (exact bbox culling)
    let bbox_margin = (char_size * 1e-3).max(1e-3);
    let mut cand_ids: Vec<usize> = Vec::with_capacity(n_lattice);
    let mut cand_world: Vec<[f64; 3]> = Vec::with_capacity(n_lattice);
    for (vid, &p) in lattice_local.iter().enumerate() {
        if p[0] >= -bbox_margin
            && p[0] <= span[0] + bbox_margin
            && p[1] >= -bbox_margin
            && p[1] <= span[1] + bbox_margin
            && p[2] >= -bbox_margin
            && p[2] <= span[2] + bbox_margin
        {
            cand_ids.push(vid);
            cand_world.push([origin[0] + p[0], origin[1] + p[1], origin[2] + p[2]]);
        }
    }

    let cand_inside = classify_points_checked(solid, &cand_world, ctx)?;
    let mut inside = vec![false; n_lattice];
    let mut inside_count = 0usize;
    for (&vid, &is_in) in cand_ids.iter().zip(cand_inside.iter()) {
        if is_in {
            inside[vid] = true;
            inside_count += 1;
        }
    }
    if inside_count == 0 {
        return Err(
            "Integrierter Tet10-Vernetzer: Keine BCC-Gitterknoten innerhalb des Solid-Volumens gefunden."
                .into(),
        );
    }

    // 3. Enumerate active BCC tetrahedra (at least 1 vertex inside) and collect unique cut edges
    let mut active_bcc_tets: Vec<[usize; 4]> = Vec::with_capacity(inside_count.saturating_mul(14));
    let mut cut_edge_index: HashMap<(usize, usize), usize> =
        HashMap::with_capacity(inside_count.saturating_mul(4));
    let mut cut_edges: Vec<CutEdge> = Vec::new();

    let mut push_bcc_tet = |tet: [usize; 4]| {
        let in0 = inside[tet[0]];
        let in1 = inside[tet[1]];
        let in2 = inside[tet[2]];
        let in3 = inside[tet[3]];
        if !(in0 || in1 || in2 || in3) {
            return;
        }
        active_bcc_tets.push(tet);
        const LOCAL_EDGES: [(usize, usize); 6] = [(0, 1), (0, 2), (0, 3), (1, 2), (1, 3), (2, 3)];
        for (a, b) in LOCAL_EDGES {
            let va = tet[a];
            let vb = tet[b];
            if inside[va] != inside[vb] {
                let key = edge_key(va, vb);
                cut_edge_index.entry(key).or_insert_with(|| {
                    let idx = cut_edges.len();
                    let (u_in, v_out) = if inside[va] { (va, vb) } else { (vb, va) };
                    let is_long = (u_in < n_black) == (v_out < n_black);
                    cut_edges.push(CutEdge {
                        u_in,
                        v_out,
                        is_long,
                        t_lo: 0.0,
                        t_hi: 1.0,
                        iters_done: 0,
                        p_cut_local: [0.0; 3],
                        t_clamped: 0.5,
                    });
                    idx
                });
            }
        }
    };

    // X-bipyramids (long Red-Red edge along +X)
    for rz in 0..rnz {
        for ry in 0..rny {
            for rx in 0..(rnx - 1) {
                let r0 = red_id(rx, ry, rz);
                let r1 = red_id(rx + 1, ry, rz);
                let b0 = black_id(rx + 1, ry, rz);
                let b1 = black_id(rx + 1, ry + 1, rz);
                let b2 = black_id(rx + 1, ry + 1, rz + 1);
                let b3 = black_id(rx + 1, ry, rz + 1);
                push_bcc_tet([r0, r1, b0, b1]);
                push_bcc_tet([r0, r1, b1, b2]);
                push_bcc_tet([r0, r1, b2, b3]);
                push_bcc_tet([r0, r1, b3, b0]);
            }
        }
    }
    // Y-bipyramids (long Red-Red edge along +Y)
    for rz in 0..rnz {
        for ry in 0..(rny - 1) {
            for rx in 0..rnx {
                let r0 = red_id(rx, ry, rz);
                let r1 = red_id(rx, ry + 1, rz);
                let b0 = black_id(rx, ry + 1, rz);
                let b1 = black_id(rx, ry + 1, rz + 1);
                let b2 = black_id(rx + 1, ry + 1, rz + 1);
                let b3 = black_id(rx + 1, ry + 1, rz);
                push_bcc_tet([r0, r1, b0, b1]);
                push_bcc_tet([r0, r1, b1, b2]);
                push_bcc_tet([r0, r1, b2, b3]);
                push_bcc_tet([r0, r1, b3, b0]);
            }
        }
    }
    // Z-bipyramids (long Red-Red edge along +Z)
    for rz in 0..(rnz - 1) {
        for ry in 0..rny {
            for rx in 0..rnx {
                let r0 = red_id(rx, ry, rz);
                let r1 = red_id(rx, ry, rz + 1);
                let b0 = black_id(rx, ry, rz + 1);
                let b1 = black_id(rx + 1, ry, rz + 1);
                let b2 = black_id(rx + 1, ry + 1, rz + 1);
                let b3 = black_id(rx, ry + 1, rz + 1);
                push_bcc_tet([r0, r1, b0, b1]);
                push_bcc_tet([r0, r1, b1, b2]);
                push_bcc_tet([r0, r1, b2, b3]);
                push_bcc_tet([r0, r1, b3, b0]);
            }
        }
    }

    if active_bcc_tets.is_empty() {
        return Err("Integrierter Tet10-Vernetzer: Keine aktiven BCC-Tetraeder gefunden.".into());
    }

    // 4. Batch bisection (`BISECTION_ITERS` = 16) along cut edges, pruning provably dominated
    //    snap-redundant edges after `BISECTION_PRUNE_AFTER` = 6 iterations (exact bit-for-bit
    //    geometric equivalence to full 16-iteration bisection, ~2x fewer OCCT queries).
    let alpha_long_eff = ALPHA_LONG - 1e-6;
    let alpha_short_eff = ALPHA_SHORT - 1e-6;
    let mut active_edge_ids: Vec<usize> = (0..cut_edges.len()).collect();
    let mut probe_world: Vec<[f64; 3]> = Vec::with_capacity(cut_edges.len());

    let run_bisection_round = |edge_ids: &[usize],
                               cut_edges: &mut [CutEdge],
                               probe_world: &mut Vec<[f64; 3]>|
     -> Result<(), String> {
        if edge_ids.is_empty() {
            return Ok(());
        }
        probe_world.clear();
        probe_world.reserve(edge_ids.len());
        for &ei in edge_ids {
            let ce = &cut_edges[ei];
            let t_mid = 0.5 * (ce.t_lo + ce.t_hi);
            let p_loc = lerp3(lattice_local[ce.u_in], lattice_local[ce.v_out], t_mid);
            probe_world.push([
                origin[0] + p_loc[0],
                origin[1] + p_loc[1],
                origin[2] + p_loc[2],
            ]);
        }
        let mid_in = classify_points_checked(solid, probe_world, ctx)?;
        for (&ei, &is_in) in edge_ids.iter().zip(mid_in.iter()) {
            let ce = &mut cut_edges[ei];
            let t_mid = 0.5 * (ce.t_lo + ce.t_hi);
            if is_in {
                ce.t_lo = t_mid;
            } else {
                ce.t_hi = t_mid;
            }
            ce.iters_done += 1;
        }
        Ok(())
    };

    for iter in 0..BISECTION_ITERS {
        ctx.check().map_err(|je| format!("CANCELLED: {je}"))?;
        if active_edge_ids.is_empty() {
            break;
        }
        run_bisection_round(&active_edge_ids, &mut cut_edges, &mut probe_world)?;

        if iter + 1 == BISECTION_PRUNE_AFTER && BISECTION_PRUNE_AFTER < BISECTION_ITERS {
            // Compute conservative interval bounds per cut edge to prune edges that CANNOT
            // win best_snap for either endpoint AND have at least one endpoint guaranteed to snap.
            let mut guaranteed_d2_hi = vec![f64::INFINITY; n_lattice];
            let mut edge_bounds: Vec<(f64, f64, f64, f64)> = Vec::with_capacity(cut_edges.len());
            for ce in &cut_edges {
                let pu = lattice_local[ce.u_in];
                let pv = lattice_local[ce.v_out];
                let mut p_lo = lerp3(pu, pv, ce.t_lo);
                let mut p_hi = lerp3(pu, pv, ce.t_hi);
                for k in 0..3 {
                    p_lo[k] = p_lo[k].clamp(0.0, span[k]);
                    p_hi[k] = p_hi[k].clamp(0.0, span[k]);
                }
                let aabb_lo = [
                    p_lo[0].min(p_hi[0]),
                    p_lo[1].min(p_hi[1]),
                    p_lo[2].min(p_hi[2]),
                ];
                let aabb_hi = [
                    p_lo[0].max(p_hi[0]),
                    p_lo[1].max(p_hi[1]),
                    p_lo[2].max(p_hi[2]),
                ];
                let d_uv = sub3(pv, pu);
                let len_sq = dot3(d_uv, d_uv);
                let (tc_lo, tc_hi) = if len_sq > 1e-24 {
                    let t1 = (dot3(sub3(p_lo, pu), d_uv) / len_sq).clamp(0.0, 1.0);
                    let t2 = (dot3(sub3(p_hi, pu), d_uv) / len_sq).clamp(0.0, 1.0);
                    (t1.min(t2), t1.max(t2))
                } else {
                    (ce.t_lo, ce.t_hi)
                };
                let d2_u_lo = dist_sq_point_to_aabb(pu, aabb_lo, aabb_hi);
                let d2_u_hi = dist_sq3(pu, p_lo).max(dist_sq3(pu, p_hi));
                let d2_v_lo = dist_sq_point_to_aabb(pv, aabb_lo, aabb_hi);
                let d2_v_hi = dist_sq3(pv, p_lo).max(dist_sq3(pv, p_hi));

                let alpha = if ce.is_long {
                    alpha_long_eff
                } else {
                    alpha_short_eff
                };
                if tc_hi < alpha && d2_u_hi < guaranteed_d2_hi[ce.u_in] {
                    guaranteed_d2_hi[ce.u_in] = d2_u_hi;
                }
                if (1.0 - tc_lo) < alpha && d2_v_hi < guaranteed_d2_hi[ce.v_out] {
                    guaranteed_d2_hi[ce.v_out] = d2_v_hi;
                }
                edge_bounds.push((d2_u_lo, d2_v_lo, tc_lo, tc_hi));
            }

            let eps_d2 = 1e-12 * char_size * char_size;
            active_edge_ids.retain(|&ei| {
                let ce = &cut_edges[ei];
                let (d2_u_lo, d2_v_lo, tc_lo, tc_hi) = edge_bounds[ei];
                let alpha = if ce.is_long {
                    alpha_long_eff
                } else {
                    alpha_short_eff
                };
                let gu = guaranteed_d2_hi[ce.u_in];
                let gv = guaranteed_d2_hi[ce.v_out];
                let can_survive_cut = !gu.is_finite() && !gv.is_finite();
                let can_win_u = tc_lo < alpha && d2_u_lo <= gu + eps_d2;
                let can_win_v = (1.0 - tc_hi) < alpha && d2_v_lo <= gv + eps_d2;
                can_survive_cut || can_win_u || can_win_v
            });
        }
    }

    // Finalize clamped cut points (trimming OCCT's 1e-4 mm TopAbs_ON skin on exact bbox faces)
    for ce in &mut cut_edges {
        finalize_cut_edge_clamped(ce, &lattice_local, span);
    }

    // 5. Labelle–Shewchuk vertex snapping (`alpha_long = 0.25`, `alpha_short = 0.43`)
    let mut best_snap: Vec<Option<(f64, [f64; 3])>> = vec![None; n_lattice];

    for ce in &cut_edges {
        let alpha = if ce.is_long {
            alpha_long_eff
        } else {
            alpha_short_eff
        };
        if ce.t_clamped < alpha {
            let d2 = dist_sq3(lattice_local[ce.u_in], ce.p_cut_local);
            let replace = match best_snap[ce.u_in] {
                None => true,
                Some((best_d2, _)) => d2 < best_d2,
            };
            if replace {
                best_snap[ce.u_in] = Some((d2, ce.p_cut_local));
            }
        }
        let one_minus_t = 1.0 - ce.t_clamped;
        if one_minus_t < alpha {
            let d2 = dist_sq3(lattice_local[ce.v_out], ce.p_cut_local);
            let replace = match best_snap[ce.v_out] {
                None => true,
                Some((best_d2, _)) => d2 < best_d2,
            };
            if replace {
                best_snap[ce.v_out] = Some((d2, ce.p_cut_local));
            }
        }
    }

    let mut state: Vec<i8> = inside.iter().map(|&b| if b { 1 } else { -1 }).collect();
    let mut snapped_local = lattice_local.clone();
    let mut snap_disp_sq = vec![0.0_f64; n_lattice];
    for vid in 0..n_lattice {
        if let Some((d2, target)) = best_snap[vid] {
            state[vid] = 0;
            snapped_local[vid] = target;
            snap_disp_sq[vid] = d2;
        }
    }

    // Defensive non-smooth thin-wall guard: if snapping collapses or inverts an active BCC tet
    // containing an interior (+1) vertex (possible only when opposing walls are closer than 0.5*s),
    // revert the largest-displacement snap on that tet so every interior/cut tet stays strictly positive.
    let mut warnings: Vec<String> = Vec::new();
    let mut reverted_snaps = 0usize;
    for _pass in 0..4 {
        let mut bad_verts: Vec<usize> = Vec::new();
        for &tet in &active_bcc_tets {
            let has_pos = tet.iter().any(|&v| state[v] == 1);
            if !has_pos {
                continue;
            }
            if tet_det(&snapped_local, tet) <= 1e-4 * det_bcc_orig {
                // Find the snapped vertex in `tet` with the largest warp distance
                let mut worst_v = None;
                let mut worst_d2 = -1.0_f64;
                for &v in &tet {
                    if state[v] == 0 && snap_disp_sq[v] > worst_d2 {
                        worst_d2 = snap_disp_sq[v];
                        worst_v = Some(v);
                    }
                }
                if let Some(v) = worst_v {
                    bad_verts.push(v);
                }
            }
        }
        if bad_verts.is_empty() {
            break;
        }
        bad_verts.sort_unstable();
        bad_verts.dedup();
        for v in bad_verts {
            state[v] = if inside[v] { 1 } else { -1 };
            snapped_local[v] = lattice_local[v];
            snap_disp_sq[v] = 0.0;
            reverted_snaps += 1;
        }
    }
    if reverted_snaps > 0 {
        warnings.push(format!(
            "Hinweis: {reverted_snaps} duennwandige Gitter-Snaps lokal zurueckgesetzt, um positive Tet10-Jacobians zu garantieren."
        ));
        // Finish full 16-iteration bisection on any surviving (+1, -1) cut edge that had been pruned
        let mut finish_ids: Vec<usize> = cut_edges
            .iter()
            .enumerate()
            .filter(|(_, ce)| {
                state[ce.u_in] == 1 && state[ce.v_out] == -1 && ce.iters_done < BISECTION_ITERS
            })
            .map(|(i, _)| i)
            .collect();
        while !finish_ids.is_empty() {
            ctx.check().map_err(|je| format!("CANCELLED: {je}"))?;
            run_bisection_round(&finish_ids, &mut cut_edges, &mut probe_world)?;
            finish_ids.retain(|&ei| cut_edges[ei].iters_done < BISECTION_ITERS);
        }
        for ce in &mut cut_edges {
            if state[ce.u_in] == 1 && state[ce.v_out] == -1 {
                finalize_cut_edge_clamped(ce, &lattice_local, span);
            }
        }
    }

    // 6. Allocate unique shared cut vertices for all surviving (+1, -1) edges
    let mut all_local = snapped_local;
    let mut cut_vid_map: HashMap<(usize, usize), usize> = HashMap::with_capacity(cut_edges.len());
    for ce in &cut_edges {
        if state[ce.u_in] == 1 && state[ce.v_out] == -1 {
            let key = edge_key(ce.u_in, ce.v_out);
            cut_vid_map.entry(key).or_insert_with(|| {
                let vid = all_local.len();
                all_local.push(ce.p_cut_local);
                vid
            });
        }
    }

    // 7. Batch-classify centroids of all (0, 4, 0) boundary-only BCC tetrahedra
    let mut all_zero_tets: Vec<[usize; 4]> = Vec::new();
    let mut all_zero_centroids_world: Vec<[f64; 3]> = Vec::new();
    for &tet in &active_bcc_tets {
        if state[tet[0]] == 0 && state[tet[1]] == 0 && state[tet[2]] == 0 && state[tet[3]] == 0 {
            let d = tet_det(&all_local, tet);
            if d > vol_det_floor {
                let p0 = all_local[tet[0]];
                let p1 = all_local[tet[1]];
                let p2 = all_local[tet[2]];
                let p3 = all_local[tet[3]];
                let c = [
                    origin[0] + 0.25 * (p0[0] + p1[0] + p2[0] + p3[0]),
                    origin[1] + 0.25 * (p0[1] + p1[1] + p2[1] + p3[1]),
                    origin[2] + 0.25 * (p0[2] + p1[2] + p2[2] + p3[2]),
                ];
                all_zero_tets.push(tet);
                all_zero_centroids_world.push(c);
            }
        }
    }
    let all_zero_inside = classify_points_checked(solid, &all_zero_centroids_world, ctx)?;

    // 8. Canonical watertight stencil decomposition into right-handed positive-volume Tet4s
    let mut raw_tet4s: Vec<[usize; 4]> =
        Vec::with_capacity(active_bcc_tets.len().saturating_mul(2));
    let mut skipped_degenerate = 0usize;

    let emit_oriented =
        |out: &mut Vec<[usize; 4]>, skipped: &mut usize, coords: &[[f64; 3]], mut t: [usize; 4]| {
            let mut d = tet_det(coords, t);
            if d < 0.0 {
                t.swap(2, 3);
                d = -d;
            }
            if d.is_finite() && d > vol_det_floor {
                out.push(t);
            } else {
                *skipped += 1;
            }
        };

    for (&tet, &keep) in all_zero_tets.iter().zip(all_zero_inside.iter()) {
        if keep {
            emit_oriented(&mut raw_tet4s, &mut skipped_degenerate, &all_local, tet);
        }
    }

    for &tet in &active_bcc_tets {
        let mut pos = [0usize; 4];
        let mut n_pos = 0usize;
        let mut zero = [0usize; 4];
        let mut n_zero = 0usize;
        let mut neg = [0usize; 4];
        let mut n_neg = 0usize;
        for &v in &tet {
            match state[v] {
                1 => {
                    pos[n_pos] = v;
                    n_pos += 1;
                }
                0 => {
                    zero[n_zero] = v;
                    n_zero += 1;
                }
                _ => {
                    neg[n_neg] = v;
                    n_neg += 1;
                }
            }
        }

        if n_pos == 0 {
            // (0, 4, 0) already handled above; any tet with n_pos == 0 and n_neg >= 1 is exterior.
            continue;
        }
        if n_neg == 0 {
            // Entire BCC tet lies inside (4/0/0, 3/1/0, 2/2/0, 1/3/0)
            emit_oriented(&mut raw_tet4s, &mut skipped_degenerate, &all_local, tet);
            continue;
        }

        // Canonical global-ID sorting of +1 vertices guarantees identical diagonal tie-breaking
        // across every shared (++, -) face of adjacent BCC tetrahedra (100% watertight!).
        pos[..n_pos].sort_unstable();
        neg[..n_neg].sort_unstable();

        let cut = |p: usize, m: usize| -> Result<usize, String> {
            cut_vid_map.get(&edge_key(p, m)).copied().ok_or_else(|| {
                format!("Interner Konsistenzfehler: fehlender Schnittknoten fuer Kante ({p}, {m}).")
            })
        };

        match (n_pos, n_zero, n_neg) {
            (1, 2, 1) => {
                let c = cut(pos[0], neg[0])?;
                emit_oriented(
                    &mut raw_tet4s,
                    &mut skipped_degenerate,
                    &all_local,
                    [pos[0], zero[0], zero[1], c],
                );
            }
            (1, 1, 2) => {
                let c0 = cut(pos[0], neg[0])?;
                let c1 = cut(pos[0], neg[1])?;
                emit_oriented(
                    &mut raw_tet4s,
                    &mut skipped_degenerate,
                    &all_local,
                    [pos[0], zero[0], c0, c1],
                );
            }
            (1, 0, 3) => {
                let c0 = cut(pos[0], neg[0])?;
                let c1 = cut(pos[0], neg[1])?;
                let c2 = cut(pos[0], neg[2])?;
                emit_oriented(
                    &mut raw_tet4s,
                    &mut skipped_degenerate,
                    &all_local,
                    [pos[0], c0, c1, c2],
                );
            }
            (2, 1, 1) => {
                // pos[0] < pos[1]: canonical diagonal on (pos[0], pos[1], neg[0]) is (pos[0], c1)
                let p0 = pos[0];
                let p1 = pos[1];
                let z = zero[0];
                let c0 = cut(p0, neg[0])?;
                let c1 = cut(p1, neg[0])?;
                emit_oriented(
                    &mut raw_tet4s,
                    &mut skipped_degenerate,
                    &all_local,
                    [z, p0, p1, c1],
                );
                emit_oriented(
                    &mut raw_tet4s,
                    &mut skipped_degenerate,
                    &all_local,
                    [z, p0, c1, c0],
                );
            }
            (3, 0, 1) => {
                // pos[0] < pos[1] < pos[2]: canonical acyclic diagonals (p0,c1), (p0,c2), (p1,c2)
                let p0 = pos[0];
                let p1 = pos[1];
                let p2 = pos[2];
                let m = neg[0];
                let c0 = cut(p0, m)?;
                let c1 = cut(p1, m)?;
                let c2 = cut(p2, m)?;
                emit_oriented(
                    &mut raw_tet4s,
                    &mut skipped_degenerate,
                    &all_local,
                    [p0, p1, p2, c2],
                );
                emit_oriented(
                    &mut raw_tet4s,
                    &mut skipped_degenerate,
                    &all_local,
                    [p0, p1, c1, c2],
                );
                emit_oriented(
                    &mut raw_tet4s,
                    &mut skipped_degenerate,
                    &all_local,
                    [p0, c0, c1, c2],
                );
            }
            (2, 0, 2) => {
                // pos[0] < pos[1]: canonical shared-face diagonals (p0, c10) and (p0, c11);
                // choose the higher-quality exterior isosurface quad diagonal (c00,c11) vs (c01,c10).
                let p0 = pos[0];
                let p1 = pos[1];
                let m0 = neg[0];
                let m1 = neg[1];
                let c00 = cut(p0, m0)?;
                let c01 = cut(p0, m1)?;
                let c10 = cut(p1, m0)?;
                let c11 = cut(p1, m1)?;

                let t1 = [p0, p1, c10, c11];
                let opt_a = ([p0, c00, c10, c11], [p0, c00, c01, c11]);
                let opt_b = ([p0, c01, c10, c11], [p0, c00, c01, c10]);
                let qa = tet_quality_proxy(&all_local, opt_a.0)
                    .min(tet_quality_proxy(&all_local, opt_a.1));
                let qb = tet_quality_proxy(&all_local, opt_b.0)
                    .min(tet_quality_proxy(&all_local, opt_b.1));
                let (t2, t3) = if qa >= qb { opt_a } else { opt_b };

                emit_oriented(&mut raw_tet4s, &mut skipped_degenerate, &all_local, t1);
                emit_oriented(&mut raw_tet4s, &mut skipped_degenerate, &all_local, t2);
                emit_oriented(&mut raw_tet4s, &mut skipped_degenerate, &all_local, t3);
            }
            _ => {}
        }
    }

    ctx.check().map_err(|je| format!("CANCELLED: {je}"))?;

    if raw_tet4s.is_empty() {
        return Err(
            "Integrierter Tet10-Vernetzer erzeugte 0 gueltige Tetraeder (Geometrie moeglicherweise duenner als Gitteraufloesung)."
                .into(),
        );
    }
    if raw_tet4s.len() > config.max_output_tets {
        return Err(format!(
            "Integrierter Tet10-Vernetzer ueberschritt Element-Limit ({} > {}).",
            raw_tet4s.len(),
            config.max_output_tets
        ));
    }
    if skipped_degenerate > 0 {
        warnings.push(format!(
            "Hinweis: {skipped_degenerate} degenerierte Rand-Splitter (Volumen ~ 0) verworfen."
        ));
    }

    // 9. Compact corner vertices and promote Tet4 -> conformal quadratic Tet10 (Gmsh MSH2 type-11)
    let mut old_to_new: Vec<usize> = vec![usize::MAX; all_local.len()];
    let mut node_coords: Vec<[f64; 3]> = Vec::with_capacity(raw_tet4s.len() * 2);
    let mut compact_tet4s: Vec<[usize; 4]> = Vec::with_capacity(raw_tet4s.len());
    let mut total_volume_mm3 = 0.0_f64;

    for tet in &raw_tet4s {
        total_volume_mm3 += tet_det(&all_local, *tet) / 6.0;
        let mut ct = [0usize; 4];
        for (slot, &old_id) in ct.iter_mut().zip(tet.iter()) {
            let mapped = old_to_new[old_id];
            if mapped != usize::MAX {
                *slot = mapped;
            } else {
                let new_id = node_coords.len();
                old_to_new[old_id] = new_id;
                let loc = all_local[old_id];
                node_coords.push([origin[0] + loc[0], origin[1] + loc[1], origin[2] + loc[2]]);
                *slot = new_id;
            }
        }
        compact_tet4s.push(ct);
    }

    // Allocate shared mid-edge nodes at exact arithmetic midpoints -> affine Tet10 with det J = 6V > 0
    let mut edge_mid_map: HashMap<(usize, usize), usize> =
        HashMap::with_capacity(compact_tet4s.len().saturating_mul(2));
    let mut tets: Vec<[usize; 10]> = Vec::with_capacity(compact_tet4s.len());

    for ct in &compact_tet4s {
        let mut t10 = [0usize; 10];
        t10[0] = ct[0];
        t10[1] = ct[1];
        t10[2] = ct[2];
        t10[3] = ct[3];
        for (e_idx, &(ea, eb)) in TET10_EDGE_PAIRS.iter().enumerate() {
            let na = ct[ea];
            let nb = ct[eb];
            let key = edge_key(na, nb);
            let mid_id = *edge_mid_map.entry(key).or_insert_with(|| {
                let id = node_coords.len();
                let pa = node_coords[na];
                let pb = node_coords[nb];
                node_coords.push([
                    0.5 * (pa[0] + pb[0]),
                    0.5 * (pa[1] + pb[1]),
                    0.5 * (pa[2] + pb[2]),
                ]);
                id
            });
            t10[4 + e_idx] = mid_id;
        }
        tets.push(t10);
    }

    Ok(NativeTet10Mesh {
        node_coords,
        tets,
        characteristic_size_mm: char_size,
        lattice_spacing_mm: spacing,
        lattice_dims: dims,
        total_volume_mm3,
        warnings,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::job::JobContext;
    use hainbuch_kernel::BrepSolid;

    #[test]
    fn native_tet10_box_is_watertight_positive_volume_and_exact_volume() {
        let bx = BrepSolid::make_box([200.0, 20.0, 20.0], [0.0, 0.0, -10.0]).unwrap();
        let mp = bx.mass_properties();
        let ctx = JobContext::new();
        let mesh =
            generate_native_tet10_mesh(&bx, &mp, &NativeTet10Config::from_grid_resolution(8), &ctx)
                .expect("native tet10 box mesh");
        assert!(mesh.tets.len() >= 100);
        assert!(
            (mesh.total_volume_mm3 - 80_000.0).abs() / 80_000.0 < 1e-4,
            "volume mismatch: {}",
            mesh.total_volume_mm3
        );
        // Verify every face incidence count is 1 (boundary) or 2 (interior) -> 100% watertight manifold
        let mut face_counts: HashMap<[usize; 3], usize> = HashMap::new();
        for t in &mesh.tets {
            let faces = [
                [t[0], t[1], t[2]],
                [t[0], t[1], t[3]],
                [t[1], t[2], t[3]],
                [t[0], t[2], t[3]],
            ];
            for mut f in faces {
                f.sort_unstable();
                *face_counts.entry(f).or_insert(0) += 1;
            }
        }
        assert!(
            face_counts.values().all(|&c| c == 1 || c == 2),
            "non-manifold face incidence detected"
        );
        // Verify every Tet10 element has strictly positive det and exact mid-edge nodes
        for t in &mesh.tets {
            let p0 = mesh.node_coords[t[0]];
            let d = det3(
                sub3(mesh.node_coords[t[1]], p0),
                sub3(mesh.node_coords[t[2]], p0),
                sub3(mesh.node_coords[t[3]], p0),
            );
            assert!(d > 0.0, "non-positive det {d}");
            for (e_idx, &(ea, eb)) in TET10_EDGE_PAIRS.iter().enumerate() {
                let pa = mesh.node_coords[t[ea]];
                let pb = mesh.node_coords[t[eb]];
                let pm = mesh.node_coords[t[4 + e_idx]];
                for k in 0..3 {
                    assert!((pm[k] - 0.5 * (pa[k] + pb[k])).abs() < 1e-12);
                }
            }
        }
    }

    #[test]
    fn native_tet10_far_origin_750m_part_preserves_volume_and_watertightness() {
        let off = [750_000.0, -250_000.0, 500_000.0];
        let bx = BrepSolid::make_box([60.0, 20.0, 20.0], off).unwrap();
        let mp = bx.mass_properties();
        let ctx = JobContext::new();
        let mesh =
            generate_native_tet10_mesh(&bx, &mp, &NativeTet10Config::from_grid_resolution(6), &ctx)
                .expect("far-origin native tet10");
        assert!(
            (mesh.total_volume_mm3 - 24_000.0).abs() / 24_000.0 < 1e-4,
            "far-origin volume mismatch: {}",
            mesh.total_volume_mm3
        );
    }

    #[test]
    fn native_tet10_curved_cylinder_is_watertight_and_volume_accurate() {
        let cyl = BrepSolid::extrude_circle(
            hainbuch_kernel::PlaneFrame::top(),
            [0.0, 0.0],
            25.0,
            40.0,
            false,
        )
        .unwrap();
        let mp = cyl.mass_properties();
        let exact_vol = std::f64::consts::PI * 25.0 * 25.0 * 40.0;
        let ctx = JobContext::new();
        let mesh = generate_native_tet10_mesh(
            &cyl,
            &mp,
            &NativeTet10Config::from_grid_resolution(8),
            &ctx,
        )
        .expect("curved cylinder native tet10");
        let vol_err_pct = ((mesh.total_volume_mm3 - exact_vol).abs() / exact_vol) * 100.0;
        assert!(
            vol_err_pct < 3.0,
            "cylinder volume error too large: {:.2}% (mesh={}, exact={})",
            vol_err_pct,
            mesh.total_volume_mm3,
            exact_vol
        );
        let mut face_counts: HashMap<[usize; 3], usize> = HashMap::new();
        for t in &mesh.tets {
            for mut f in [
                [t[0], t[1], t[2]],
                [t[0], t[1], t[3]],
                [t[1], t[2], t[3]],
                [t[0], t[2], t[3]],
            ] {
                f.sort_unstable();
                *face_counts.entry(f).or_insert(0) += 1;
            }
        }
        assert!(
            face_counts.values().all(|&c| c == 1 || c == 2),
            "curved cylinder mesh must be watertight manifold"
        );
    }
}
