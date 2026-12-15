use crate::MaterialKind;
use hainbuch_kernel::{BrepSolid, MassProperties, RenderMesh};
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, VecDeque};
use std::path::PathBuf;
use std::process::Command;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::Instant;

static GMSH_COUNTER: AtomicU64 = AtomicU64::new(1);

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum BoundarySide {
    BottomY,
    TopY,
    LeftX,
    RightX,
    BackZ,
    FrontZ,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum FemMesherKind {
    /// Prefers conformal 3D tetrahedral meshing via Gmsh when available; falls back to Voxel Hex8 with warning.
    AutoConformalTet4,
    /// Requires conformal 3D linear tetrahedral meshing via Gmsh (fails safely if Gmsh is unavailable).
    ConformalTet4Gmsh,
    /// Requires conformal 3D quadratic 10-node tetrahedral meshing via Gmsh (`-order 2`, eliminates shear locking).
    ConformalTet10Gmsh,
    /// Built-in axis-aligned Hex8 voxel discretization (fast approximation).
    VoxelHex8,
}

impl Default for FemMesherKind {
    fn default() -> Self {
        FemMesherKind::AutoConformalTet4
    }
}

impl FemMesherKind {
    pub fn label(self) -> &'static str {
        match self {
            FemMesherKind::AutoConformalTet4 => "Auto (Konformes Tet4 via Gmsh / Fallback Hex8)",
            FemMesherKind::ConformalTet4Gmsh => "Konformes Tetraedernetz (Tet4 via Gmsh)",
            FemMesherKind::ConformalTet10Gmsh => "Konformes Quadratisches Netz (Tet10 via Gmsh)",
            FemMesherKind::VoxelHex8 => "Voxel-Hexaeder (Hex8 Schnell-Naeherung)",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum FemStatus {
    Valid,
    InvalidZeroForce,
    InvalidEmptyMesh,
    InvalidNoFixedNodes,
    InvalidInsufficientSupports,
    InvalidNoLoadNodes,
    NotConverged,
    MeshingFailed,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FemConfig {
    #[serde(default = "default_fem_res")]
    pub grid_resolution: usize,
    #[serde(default = "default_fixed_side")]
    pub fixed_side: BoundarySide,
    #[serde(default = "default_load_side")]
    pub load_side: BoundarySide,
    /// Optional explicit B-Rep face IDs (1-based) for fixed Dirichlet supports; falls back to `fixed_side` when empty.
    #[serde(default)]
    pub fixed_face_ids: Vec<u32>,
    /// Optional explicit B-Rep face IDs (1-based) for surface traction loads; falls back to `load_side` when empty.
    #[serde(default)]
    pub load_face_ids: Vec<u32>,
    #[serde(default = "default_force")]
    pub force_n: [f64; 3],
    #[serde(default = "default_material")]
    pub material: MaterialKind,
    #[serde(default)]
    pub mesher: FemMesherKind,
}

fn default_fem_res() -> usize {
    12
}
fn default_fixed_side() -> BoundarySide {
    BoundarySide::BottomY
}
fn default_load_side() -> BoundarySide {
    BoundarySide::TopY
}
fn default_force() -> [f64; 3] {
    [0.0, -5000.0, 0.0]
}
fn default_material() -> MaterialKind {
    MaterialKind::AlloySteel42CrMo4
}

impl Default for FemConfig {
    fn default() -> Self {
        Self {
            grid_resolution: default_fem_res(),
            fixed_side: default_fixed_side(),
            load_side: default_load_side(),
            fixed_face_ids: Vec::new(),
            load_face_ids: Vec::new(),
            force_n: default_force(),
            material: default_material(),
            mesher: FemMesherKind::AutoConformalTet4,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FemResult {
    pub status: FemStatus,
    pub mesher_used: String,
    pub num_elements: usize,
    pub num_nodes: usize,
    pub num_dofs: usize,
    pub cg_iterations: usize,
    pub converged: bool,
    pub youngs_modulus_mpa: f64,
    pub poissons_ratio: f64,
    pub yield_strength_mpa: f64,
    pub max_displacement_mm: f64,
    pub max_von_mises_mpa: f64,
    pub min_safety_factor: f64,
    #[serde(default)]
    pub reaction_force_n: [f64; 3],
    #[serde(default)]
    pub equilibrium_error_rel: f64,
    pub fallback_vertex_count: usize,
    pub vertex_von_mises_mpa: Vec<f32>,
    pub vertex_displacements: Vec<[f32; 3]>,
    pub elapsed_ms: f64,
    pub errors: Vec<String>,
    pub warnings: Vec<String>,
}

const HEX_CORNERS: [[f64; 3]; 8] = [
    [-1.0, -1.0, -1.0],
    [1.0, -1.0, -1.0],
    [1.0, 1.0, -1.0],
    [-1.0, 1.0, -1.0],
    [-1.0, -1.0, 1.0],
    [1.0, -1.0, 1.0],
    [1.0, 1.0, 1.0],
    [-1.0, 1.0, 1.0],
];

const HEX_OFFSETS: [[usize; 3]; 8] = [
    [0, 0, 0],
    [1, 0, 0],
    [1, 1, 0],
    [0, 1, 0],
    [0, 0, 1],
    [1, 0, 1],
    [1, 1, 1],
    [0, 1, 1],
];

fn elasticity_matrix(e_mpa: f64, nu: f64) -> [[f64; 6]; 6] {
    let c = e_mpa / ((1.0 + nu) * (1.0 - 2.0 * nu));
    let d1 = c * (1.0 - nu);
    let d2 = c * nu;
    let g = e_mpa / (2.0 * (1.0 + nu));
    [
        [d1, d2, d2, 0.0, 0.0, 0.0],
        [d2, d1, d2, 0.0, 0.0, 0.0],
        [d2, d2, d1, 0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0, g, 0.0, 0.0],
        [0.0, 0.0, 0.0, 0.0, g, 0.0],
        [0.0, 0.0, 0.0, 0.0, 0.0, g],
    ]
}

fn b_matrix_hex8(xi: f64, eta: f64, zeta: f64, hx: f64, hy: f64, hz: f64) -> [[f64; 24]; 6] {
    let mut b = [[0.0; 24]; 6];
    let inv_hx = 2.0 / hx;
    let inv_hy = 2.0 / hy;
    let inv_hz = 2.0 / hz;
    for (a, &[sx, sy, sz]) in HEX_CORNERS.iter().enumerate() {
        let dndx = 0.125 * sx * (1.0 + sy * eta) * (1.0 + sz * zeta) * inv_hx;
        let dndy = 0.125 * sy * (1.0 + sx * xi) * (1.0 + sz * zeta) * inv_hy;
        let dndz = 0.125 * sz * (1.0 + sx * xi) * (1.0 + sy * eta) * inv_hz;
        let col = 3 * a;
        b[0][col] = dndx;
        b[1][col + 1] = dndy;
        b[2][col + 2] = dndz;
        b[3][col] = dndy;
        b[3][col + 1] = dndx;
        b[4][col + 1] = dndz;
        b[4][col + 2] = dndy;
        b[5][col] = dndz;
        b[5][col + 2] = dndx;
    }
    b
}

fn hex8_stiffness(hx: f64, hy: f64, hz: f64, dmat: &[[f64; 6]; 6]) -> [[f64; 24]; 24] {
    let mut ke = [[0.0; 24]; 24];
    let gp = 1.0 / 3.0_f64.sqrt();
    let det_j = (hx * hy * hz) * 0.125;
    for &xi in &[-gp, gp] {
        for &eta in &[-gp, gp] {
            for &zeta in &[-gp, gp] {
                let b = b_matrix_hex8(xi, eta, zeta, hx, hy, hz);
                // db = D * B (6 x 24)
                let mut db = [[0.0; 24]; 6];
                for r in 0..6 {
                    for c in 0..24 {
                        let mut sum = 0.0;
                        for k in 0..6 {
                            sum += dmat[r][k] * b[k][c];
                        }
                        db[r][c] = sum;
                    }
                }
                for i in 0..24 {
                    for j in i..24 {
                        let mut sum = 0.0;
                        for k in 0..6 {
                            sum += b[k][i] * db[k][j];
                        }
                        let v = sum * det_j;
                        ke[i][j] += v;
                        if i != j {
                            ke[j][i] += v;
                        }
                    }
                }
            }
        }
    }
    ke
}

fn side_matches(side: BoundarySide, p: [f64; 3], bmin: [f64; 3], bmax: [f64; 3], tol: [f64; 3]) -> bool {
    match side {
        BoundarySide::BottomY => p[1] <= bmin[1] + tol[1],
        BoundarySide::TopY => p[1] >= bmax[1] - tol[1],
        BoundarySide::LeftX => p[0] <= bmin[0] + tol[0],
        BoundarySide::RightX => p[0] >= bmax[0] - tol[0],
        BoundarySide::BackZ => p[2] <= bmin[2] + tol[2],
        BoundarySide::FrontZ => p[2] >= bmax[2] - tol[2],
    }
}

/// Von-Mises equivalent stress from a 6-component Cauchy stress tensor `[sxx, syy, szz, txy, tyz, txz]`.
#[inline]
fn von_mises_from_tensor(sig: &[f64; 6]) -> f64 {
    (0.5 * ((sig[0] - sig[1]).powi(2)
        + (sig[1] - sig[2]).powi(2)
        + (sig[2] - sig[0]).powi(2)
        + 6.0 * (sig[3].powi(2) + sig[4].powi(2) + sig[5].powi(2))))
    .sqrt()
}

/// Exact squared distance from 3D point `p` to triangle `(a, b, c)` (Ericson, Real-Time Collision Detection).
fn point_triangle_dist_sq(p: [f64; 3], a: [f64; 3], b: [f64; 3], c: [f64; 3]) -> f64 {
    let sub = |u: [f64; 3], v: [f64; 3]| [u[0] - v[0], u[1] - v[1], u[2] - v[2]];
    let dot = |u: [f64; 3], v: [f64; 3]| u[0] * v[0] + u[1] * v[1] + u[2] * v[2];
    let ab = sub(b, a);
    let ac = sub(c, a);
    let ap = sub(p, a);
    let d1 = dot(ab, ap);
    let d2 = dot(ac, ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return dot(ap, ap);
    }
    let bp = sub(p, b);
    let d3 = dot(ab, bp);
    let d4 = dot(ac, bp);
    if d3 >= 0.0 && d4 <= d3 {
        return dot(bp, bp);
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        let q = [a[0] + v * ab[0], a[1] + v * ab[1], a[2] + v * ab[2]];
        let pq = sub(p, q);
        return dot(pq, pq);
    }
    let cp = sub(p, c);
    let d5 = dot(ab, cp);
    let d6 = dot(ac, cp);
    if d6 >= 0.0 && d5 <= d6 {
        return dot(cp, cp);
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        let q = [a[0] + w * ac[0], a[1] + w * ac[1], a[2] + w * ac[2]];
        let pq = sub(p, q);
        return dot(pq, pq);
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        let bc = sub(c, b);
        let q = [b[0] + w * bc[0], b[1] + w * bc[1], b[2] + w * bc[2]];
        let pq = sub(p, q);
        return dot(pq, pq);
    }
    let denom = 1.0 / (va + vb + vc);
    let v = vb * denom;
    let w = vc * denom;
    let q = [
        a[0] + ab[0] * v + ac[0] * w,
        a[1] + ab[1] * v + ac[1] * w,
        a[2] + ab[2] * v + ac[2] * w,
    ];
    let pq = sub(p, q);
    dot(pq, pq)
}

/// Selects FEM nodes lying within `tol_mm` of any B-Rep face in `face_ids` (using `RenderMesh` face triangles).
fn select_nodes_on_brep_faces(
    node_coords: &[[f64; 3]],
    mesh: &RenderMesh,
    face_ids: &[u32],
    tol_mm: f64,
) -> Vec<bool> {
    let mut selected = vec![false; node_coords.len()];
    if face_ids.is_empty() || mesh.indices.is_empty() || mesh.vert_face_ids.len() != mesh.positions.len() {
        return selected;
    }
    let tol2 = tol_mm * tol_mm;
    let mut tris: Vec<([f64; 3], [f64; 3], [f64; 3], [f64; 3], [f64; 3])> = Vec::new();
    let mut g_min = [f64::INFINITY; 3];
    let mut g_max = [f64::NEG_INFINITY; 3];
    for tri in mesh.indices.chunks_exact(3) {
        let i0 = tri[0] as usize;
        let i1 = tri[1] as usize;
        let i2 = tri[2] as usize;
        let fid = mesh.vert_face_ids[i0];
        if !face_ids.contains(&fid) {
            continue;
        }
        let pa = [mesh.positions[i0][0] as f64, mesh.positions[i0][1] as f64, mesh.positions[i0][2] as f64];
        let pb = [mesh.positions[i1][0] as f64, mesh.positions[i1][1] as f64, mesh.positions[i1][2] as f64];
        let pc = [mesh.positions[i2][0] as f64, mesh.positions[i2][1] as f64, mesh.positions[i2][2] as f64];
        let tmin = [
            pa[0].min(pb[0]).min(pc[0]) - tol_mm,
            pa[1].min(pb[1]).min(pc[1]) - tol_mm,
            pa[2].min(pb[2]).min(pc[2]) - tol_mm,
        ];
        let tmax = [
            pa[0].max(pb[0]).max(pc[0]) + tol_mm,
            pa[1].max(pb[1]).max(pc[1]) + tol_mm,
            pa[2].max(pb[2]).max(pc[2]) + tol_mm,
        ];
        for k in 0..3 {
            g_min[k] = g_min[k].min(tmin[k]);
            g_max[k] = g_max[k].max(tmax[k]);
        }
        tris.push((pa, pb, pc, tmin, tmax));
    }
    if tris.is_empty() {
        return selected;
    }
    for (nid, &p) in node_coords.iter().enumerate() {
        if p[0] < g_min[0] || p[0] > g_max[0] || p[1] < g_min[1] || p[1] > g_max[1] || p[2] < g_min[2] || p[2] > g_max[2] {
            continue;
        }
        for &(a, b, c, tmin, tmax) in &tris {
            if p[0] < tmin[0] || p[0] > tmax[0] || p[1] < tmin[1] || p[1] > tmax[1] || p[2] < tmin[2] || p[2] > tmax[2] {
                continue;
            }
            if point_triangle_dist_sq(p, a, b, c) <= tol2 {
                selected[nid] = true;
                break;
            }
        }
    }
    selected
}

/// Extracts ONLY true exterior boundary triangular faces (incidence count == 1) from a Tet4 mesh.
/// Shared interior faces between two adjacent tetrahedra have count == 2 and are strictly excluded.
fn extract_exterior_tet4_faces(tets: &[[usize; 4]]) -> Vec<[usize; 3]> {
    const TET_FACES: [[usize; 3]; 4] = [[0, 1, 2], [0, 1, 3], [1, 2, 3], [0, 2, 3]];
    let mut face_counts: HashMap<[usize; 3], (usize, [usize; 3])> = HashMap::with_capacity(tets.len() * 2);
    for tet in tets {
        for f in TET_FACES {
            let tri = [tet[f[0]], tet[f[1]], tet[f[2]]];
            let mut key = tri;
            key.sort_unstable();
            face_counts
                .entry(key)
                .and_modify(|(cnt, _)| *cnt += 1)
                .or_insert((1, tri));
        }
    }
    face_counts
        .into_values()
        .filter_map(|(cnt, tri)| if cnt == 1 { Some(tri) } else { None })
        .collect()
}

/// Computes consistent area-weighted nodal load weights over ONLY exterior boundary triangles
/// whose vertices are all marked as free load nodes.
fn compute_tet4_exterior_load_weights(
    tets: &[[usize; 4]],
    node_coords: &[[f64; 3]],
    is_load_node: &[bool],
) -> (Vec<f64>, f64) {
    let mut load_weight = vec![0.0_f64; node_coords.len()];
    let mut total_weight = 0.0_f64;
    for [a, b, c] in extract_exterior_tet4_faces(tets) {
        if is_load_node[a] && is_load_node[b] && is_load_node[c] {
            let pa = node_coords[a];
            let pb = node_coords[b];
            let pc = node_coords[c];
            let ab = [pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]];
            let ac = [pc[0] - pa[0], pc[1] - pa[1], pc[2] - pa[2]];
            let cx = ab[1] * ac[2] - ab[2] * ac[1];
            let cy = ab[2] * ac[0] - ab[0] * ac[2];
            let cz = ab[0] * ac[1] - ab[1] * ac[0];
            let tri_area = 0.5 * (cx * cx + cy * cy + cz * cz).sqrt();
            if tri_area > 1e-12 {
                let w = tri_area / 3.0;
                load_weight[a] += w;
                load_weight[b] += w;
                load_weight[c] += w;
                total_weight += tri_area;
            }
        }
    }
    (load_weight, total_weight)
}

/// Maps nodal Von-Mises stresses and displacements onto CAD `RenderMesh` vertices using a
/// spatial hash with an exact global nearest-node fallback (never blindly falls back to node 0).
fn map_nodes_to_render_mesh(
    node_coords: &[[f64; 3]],
    node_vm: &[f64],
    u: &[f64],
    mesh: &RenderMesh,
    cell_size: f64,
) -> (Vec<f32>, Vec<[f32; 3]>, usize) {
    let cell = cell_size.max(1e-3);
    let mut grid: HashMap<(i32, i32, i32), Vec<usize>> = HashMap::new();
    for (nid, &nc) in node_coords.iter().enumerate() {
        let key = (
            (nc[0] / cell).floor() as i32,
            (nc[1] / cell).floor() as i32,
            (nc[2] / cell).floor() as i32,
        );
        grid.entry(key).or_default().push(nid);
    }

    let mut vertex_von_mises_mpa = Vec::with_capacity(mesh.positions.len());
    let mut vertex_displacements = Vec::with_capacity(mesh.positions.len());
    let mut fallback_vertex_count = 0usize;
    for &[vx, vy, vz] in &mesh.positions {
        let gx = (vx as f64 / cell).floor() as i32;
        let gy = (vy as f64 / cell).floor() as i32;
        let gz = (vz as f64 / cell).floor() as i32;
        let mut best_nid = None;
        let mut best_d2 = f64::INFINITY;
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if let Some(bucket) = grid.get(&(gx + dx, gy + dy, gz + dz)) {
                        for &nid in bucket {
                            let nc = node_coords[nid];
                            let d2 = (nc[0] - vx as f64).powi(2)
                                + (nc[1] - vy as f64).powi(2)
                                + (nc[2] - vz as f64).powi(2);
                            if d2 < best_d2 {
                                best_d2 = d2;
                                best_nid = Some(nid);
                            }
                        }
                    }
                }
            }
        }
        let chosen = match best_nid {
            Some(id) => id,
            None => {
                fallback_vertex_count += 1;
                let mut exact_best = 0usize;
                let mut exact_d2 = f64::INFINITY;
                for (nid, &nc) in node_coords.iter().enumerate() {
                    let d2 = (nc[0] - vx as f64).powi(2)
                        + (nc[1] - vy as f64).powi(2)
                        + (nc[2] - vz as f64).powi(2);
                    if d2 < exact_d2 {
                        exact_d2 = d2;
                        exact_best = nid;
                    }
                }
                exact_best
            }
        };
        vertex_von_mises_mpa.push(node_vm[chosen] as f32);
        vertex_displacements.push([
            u[3 * chosen] as f32,
            u[3 * chosen + 1] as f32,
            u[3 * chosen + 2] as f32,
        ]);
    }
    (vertex_von_mises_mpa, vertex_displacements, fallback_vertex_count)
}

fn fail_fem(
    status: FemStatus,
    mesher_used: impl Into<String>,
    e_mpa: f64,
    nu: f64,
    sy_mpa: f64,
    n_verts: usize,
    t0: Instant,
    error_msg: impl Into<String>,
    warnings: Vec<String>,
) -> FemResult {
    FemResult {
        status,
        mesher_used: mesher_used.into(),
        num_elements: 0,
        num_nodes: 0,
        num_dofs: 0,
        cg_iterations: 0,
        converged: false,
        youngs_modulus_mpa: e_mpa,
        poissons_ratio: nu,
        yield_strength_mpa: sy_mpa,
        max_displacement_mm: 0.0,
        max_von_mises_mpa: 0.0,
        min_safety_factor: 0.0,
        reaction_force_n: [0.0; 3],
        equilibrium_error_rel: 1.0,
        fallback_vertex_count: 0,
        vertex_von_mises_mpa: vec![0.0; n_verts],
        vertex_displacements: vec![[0.0; 3]; n_verts],
        elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
        errors: vec![error_msg.into()],
        warnings,
    }
}

/// Discovers a `gmsh` executable on the host system or bundled next to the application binary.
pub fn find_gmsh_binary() -> Option<PathBuf> {
    if let Ok(p) = std::env::var("GMSH_BIN") {
        let pb = PathBuf::from(p);
        if pb.is_file() {
            return Some(pb);
        }
    }
    if let Ok(exe) = std::env::current_exe() {
        if let Some(dir) = exe.parent() {
            for name in ["gmsh.exe", "gmsh"] {
                let cand = dir.join(name);
                if cand.is_file() {
                    return Some(cand);
                }
            }
        }
    }
    for path in [
        "/opt/homebrew/bin/gmsh",
        "/usr/local/bin/gmsh",
        "/usr/bin/gmsh",
    ] {
        let pb = PathBuf::from(path);
        if pb.is_file() {
            return Some(pb);
        }
    }
    for name in ["gmsh", "gmsh.exe"] {
        if Command::new(name).arg("--version").output().is_ok() {
            return Some(PathBuf::from(name));
        }
    }
    None
}

/// Computes exact 12x12 constant-strain linear tetrahedral (C3D4 / Tet4) stiffness matrix `Ke = V * B^T * D * B`
/// and returns `(Ke, B_matrix, volume)`.
fn tet4_stiffness_and_b(
    pts: &[[f64; 3]; 4],
    dmat: &[[f64; 6]; 6],
) -> Option<([[f64; 12]; 12], [[f64; 12]; 6], f64)> {
    // Edge vectors from node 0
    let a = [pts[1][0] - pts[0][0], pts[1][1] - pts[0][1], pts[1][2] - pts[0][2]];
    let b = [pts[2][0] - pts[0][0], pts[2][1] - pts[0][1], pts[2][2] - pts[0][2]];
    let c = [pts[3][0] - pts[0][0], pts[3][1] - pts[0][1], pts[3][2] - pts[0][2]];
    let det6 = a[0] * (b[1] * c[2] - b[2] * c[1])
        - a[1] * (b[0] * c[2] - b[2] * c[0])
        + a[2] * (b[0] * c[1] - b[1] * c[0]);
    let vol = det6.abs() / 6.0;
    if !vol.is_finite() || vol < 1e-12 {
        return None;
    }

    // Shape function gradients grad(N_i) = (opposite face normal area vector) / (6 * signed_vol)
    let cross = |u: [f64; 3], v: [f64; 3]| -> [f64; 3] {
        [
            u[1] * v[2] - u[2] * v[1],
            u[2] * v[0] - u[0] * v[2],
            u[0] * v[1] - u[1] * v[0],
        ]
    };
    let sub = |p: [f64; 3], q: [f64; 3]| -> [f64; 3] { [p[0] - q[0], p[1] - q[1], p[2] - q[2]] };

    // Oriented face opposite each node i:
    let opp = [
        cross(sub(pts[2], pts[1]), sub(pts[3], pts[1])), // opp node 0
        cross(sub(pts[3], pts[0]), sub(pts[2], pts[0])), // opp node 1
        cross(sub(pts[1], pts[0]), sub(pts[3], pts[0])), // opp node 2
        cross(sub(pts[2], pts[0]), sub(pts[1], pts[0])), // opp node 3
    ];
    let mut grad = [[0.0_f64; 3]; 4];
    for i in 0..4 {
        let mut g = [opp[i][0] / det6, opp[i][1] / det6, opp[i][2] / det6];
        // Ensure grad(N_i) . (p_i - p_j) = +1
        let j = (i + 1) % 4;
        let diff = sub(pts[i], pts[j]);
        let dot = g[0] * diff[0] + g[1] * diff[1] + g[2] * diff[2];
        if dot < 0.0 {
            g = [-g[0], -g[1], -g[2]];
        }
        grad[i] = g;
    }

    let mut bmat = [[0.0_f64; 12]; 6];
    for i in 0..4 {
        let col = 3 * i;
        let [bx, by, bz] = grad[i];
        bmat[0][col] = bx;
        bmat[1][col + 1] = by;
        bmat[2][col + 2] = bz;
        bmat[3][col] = by;
        bmat[3][col + 1] = bx;
        bmat[4][col + 1] = bz;
        bmat[4][col + 2] = by;
        bmat[5][col] = bz;
        bmat[5][col + 2] = bx;
    }

    let mut db = [[0.0_f64; 12]; 6];
    for r in 0..6 {
        for c_i in 0..12 {
            let mut s = 0.0;
            for k in 0..6 {
                s += dmat[r][k] * bmat[k][c_i];
            }
            db[r][c_i] = s;
        }
    }
    let mut ke = [[0.0_f64; 12]; 12];
    for i in 0..12 {
        for j in 0..12 {
            let mut s = 0.0;
            for k in 0..6 {
                s += bmat[k][i] * db[k][j];
            }
            ke[i][j] = s * vol;
        }
    }
    Some((ke, bmat, vol))
}

/// Computes a scale-invariant Gmsh characteristic element length (`-clmax`) that safely handles
/// micro-components (< 1 mm) through large industrial housings (> 1000 mm) without clamping panics.
pub fn compute_gmsh_clmax(bmin: [f64; 3], bmax: [f64; 3], grid_resolution: usize) -> f64 {
    let max_span = (bmax[0] - bmin[0])
        .abs()
        .max((bmax[1] - bmin[1]).abs())
        .max((bmax[2] - bmin[2]).abs());
    if !max_span.is_finite() || max_span <= 1e-6 {
        return 1.0;
    }
    let res = grid_resolution.clamp(4, 18) as f64;
    let lo = (max_span * 0.02).max(1e-4);
    let hi = (max_span * 0.30).max(lo);
    (max_span / (res * 1.15)).clamp(lo, hi)
}

fn run_conformal_tet4_gmsh(
    gmsh_bin: &PathBuf,
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    config: &FemConfig,
    t0: Instant,
) -> Result<FemResult, String> {
    let e_mpa = config.material.youngs_modulus_mpa();
    let nu = config.material.poissons_ratio();
    let sy_mpa = config.material.yield_strength_mpa();
    let mut warnings = Vec::new();

    let bmin = mass_props.bbox_min;
    let bmax = mass_props.bbox_max;
    let clmax = compute_gmsh_clmax(bmin, bmax, config.grid_resolution);

    let seq = GMSH_COUNTER.fetch_add(1, Ordering::Relaxed);
    let pid = std::process::id();
    let step_path = std::env::temp_dir().join(format!("hainbuch_fem_{pid}_{seq}.step"));
    let msh_path = std::env::temp_dir().join(format!("hainbuch_fem_{pid}_{seq}.msh"));

    solid
        .export_step(&step_path)
        .map_err(|e| format!("STEP-Export für Gmsh fehlgeschlagen: {e}"))?;

    let status = Command::new(gmsh_bin)
        .arg(&step_path)
        .arg("-3")
        .arg("-format")
        .arg("msh2")
        .arg("-clmax")
        .arg(format!("{clmax:.6}"))
        .arg("-v")
        .arg("1")
        .arg("-o")
        .arg(&msh_path)
        .output()
        .map_err(|e| format!("Gmsh-Aufruf fehlgeschlagen: {e}"))?;

    let _ = std::fs::remove_file(&step_path);
    if !status.status.success() || !msh_path.exists() {
        let _ = std::fs::remove_file(&msh_path);
        return Err(format!(
            "Gmsh-Vernetzung fehlgeschlagen (exit {:?}): {}",
            status.status.code(),
            String::from_utf8_lossy(&status.stderr)
        ));
    }

    let msh_txt = std::fs::read_to_string(&msh_path).map_err(|e| e.to_string())?;
    let _ = std::fs::remove_file(&msh_path);

    // Parse MSH2 $Nodes and $Elements (type 4 = 4-node tetrahedron)
    let mut id_to_idx: HashMap<usize, usize> = HashMap::new();
    let mut node_coords: Vec<[f64; 3]> = Vec::new();
    let mut tets: Vec<[usize; 4]> = Vec::new();
    let mut section = "";
    let mut skip_count_line = false;
    for line in msh_txt.lines() {
        let t = line.trim();
        if t == "$Nodes" {
            section = "nodes";
            skip_count_line = true;
            continue;
        } else if t == "$EndNodes" || t == "$EndElements" {
            section = "";
            continue;
        } else if t == "$Elements" {
            section = "elems";
            skip_count_line = true;
            continue;
        }
        if skip_count_line {
            skip_count_line = false;
            continue;
        }
        if section == "nodes" {
            let parts: Vec<&str> = t.split_whitespace().collect();
            if parts.len() >= 4 {
                if let (Ok(id), Ok(x), Ok(y), Ok(z)) = (
                    parts[0].parse::<usize>(),
                    parts[1].parse::<f64>(),
                    parts[2].parse::<f64>(),
                    parts[3].parse::<f64>(),
                ) {
                    let idx = node_coords.len();
                    id_to_idx.insert(id, idx);
                    node_coords.push([x, y, z]);
                }
            }
        } else if section == "elems" {
            let parts: Vec<&str> = t.split_whitespace().collect();
            if parts.len() >= 7 {
                if let (Ok(etype), Ok(ntags)) = (parts[1].parse::<usize>(), parts[2].parse::<usize>())
                {
                    if etype == 4 && parts.len() >= 3 + ntags + 4 {
                        let base = 3 + ntags;
                        if let (Ok(a), Ok(b), Ok(c), Ok(d)) = (
                            parts[base].parse::<usize>(),
                            parts[base + 1].parse::<usize>(),
                            parts[base + 2].parse::<usize>(),
                            parts[base + 3].parse::<usize>(),
                        ) {
                            if let (Some(&ia), Some(&ib), Some(&ic), Some(&id_)) = (
                                id_to_idx.get(&a),
                                id_to_idx.get(&b),
                                id_to_idx.get(&c),
                                id_to_idx.get(&d),
                            ) {
                                tets.push([ia, ib, ic, id_]);
                            }
                        }
                    }
                }
            }
        }
    }

    if tets.is_empty() || node_coords.len() < 4 {
        return Ok(fail_fem(
            FemStatus::InvalidEmptyMesh,
            "Conformal Tet4 (Gmsh)",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            "Gmsh erzeugte kein gültiges 3D-Tetraedernetz.",
            warnings,
        ));
    }

    let num_nodes = node_coords.len();
    let ndof = num_nodes * 3;
    let mut amin = [f64::INFINITY; 3];
    let mut amax = [f64::NEG_INFINITY; 3];
    for p in &node_coords {
        for k in 0..3 {
            amin[k] = amin[k].min(p[k]);
            amax[k] = amax[k].max(p[k]);
        }
    }
    let btol = [
        ((amax[0] - amin[0]) * 0.02).max(1e-4),
        ((amax[1] - amin[1]) * 0.02).max(1e-4),
        ((amax[2] - amin[2]) * 0.02).max(1e-4),
    ];

    let face_tol = (clmax * 0.14).clamp(0.15, 1.5);
    let fixed_mask = if !config.fixed_face_ids.is_empty() {
        select_nodes_on_brep_faces(&node_coords, mesh, &config.fixed_face_ids, face_tol)
    } else {
        node_coords
            .iter()
            .map(|&p| side_matches(config.fixed_side, p, amin, amax, btol))
            .collect()
    };

    let mut fixed_dof = vec![false; ndof];
    let mut fixed_node_count = 0usize;
    for (nid, &is_fix) in fixed_mask.iter().enumerate() {
        if is_fix {
            fixed_dof[3 * nid] = true;
            fixed_dof[3 * nid + 1] = true;
            fixed_dof[3 * nid + 2] = true;
            fixed_node_count += 1;
        }
    }
    if fixed_node_count == 0 {
        return Ok(fail_fem(
            FemStatus::InvalidNoFixedNodes,
            "Conformal Tet4 (Gmsh)",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            "Abbruch: Keine Lagerknoten auf gewählter Fixierfläche gefunden.",
            warnings,
        ));
    }
    if fixed_node_count < 3 {
        return Ok(fail_fem(
            FemStatus::InvalidInsufficientSupports,
            "Conformal Tet4 (Gmsh)",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            format!("Abbruch: Unzureichende Lagerung ({fixed_node_count} Knoten < 3 für statische Bestimmtheit)."),
            warnings,
        ));
    }

    // Filter out any disconnected Tet4 components not anchored to fixed nodes (prevents singular rigid-body modes!)
    let mut node_adj: Vec<Vec<usize>> = vec![Vec::new(); num_nodes];
    for tet in &tets {
        for a in 0..4 {
            for b in (a + 1)..4 {
                node_adj[tet[a]].push(tet[b]);
                node_adj[tet[b]].push(tet[a]);
            }
        }
    }
    let mut anchored_node = vec![false; num_nodes];
    let mut bfs_q = VecDeque::new();
    for nid in 0..num_nodes {
        if fixed_dof[3 * nid] {
            anchored_node[nid] = true;
            bfs_q.push_back(nid);
        }
    }
    while let Some(cur) = bfs_q.pop_front() {
        for &nb in &node_adj[cur] {
            if !anchored_node[nb] {
                anchored_node[nb] = true;
                bfs_q.push_back(nb);
            }
        }
    }
    let orig_tet_count = tets.len();
    tets.retain(|tet| tet.iter().all(|&nid| anchored_node[nid]));
    if tets.len() < orig_tet_count {
        warnings.push(format!(
            "{} unverbundene Tet4-Elemente ohne Lagerkontakt entfernt (Starrkörpermodus verhindert).",
            orig_tet_count - tets.len()
        ));
    }
    if tets.is_empty() {
        return Ok(fail_fem(
            FemStatus::InvalidNoFixedNodes,
            "Conformal Tet4 (Gmsh)",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            "Abbruch: Kein zusammenhängendes Tet4-Netz mit Lagerkontakt.",
            warnings,
        ));
    }

    // Consistent area-weighted nodal load distribution over ONLY exterior Tet4 boundary triangles (count == 1)
    let raw_load_mask = if !config.load_face_ids.is_empty() {
        select_nodes_on_brep_faces(&node_coords, mesh, &config.load_face_ids, face_tol)
    } else {
        node_coords
            .iter()
            .map(|&p| side_matches(config.load_side, p, amin, amax, btol))
            .collect()
    };
    let is_load_node: Vec<bool> = (0..num_nodes)
        .map(|nid| anchored_node[nid] && !fixed_dof[3 * nid] && raw_load_mask[nid])
        .collect();
    let (mut load_weight, mut total_weight) =
        compute_tet4_exterior_load_weights(&tets, &node_coords, &is_load_node);
    if total_weight <= 1e-12 {
        for (nid, &ok) in is_load_node.iter().enumerate() {
            if ok {
                load_weight[nid] = 1.0;
                total_weight += 1.0;
            }
        }
    }
    if total_weight <= 1e-12 {
        return Ok(fail_fem(
            FemStatus::InvalidNoLoadNodes,
            "Conformal Tet4 (Gmsh)",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            "Abbruch: Keine freien Lastknoten auf der gewählten Lastfläche (Fixier- und Lastseite identisch?).",
            warnings,
        ));
    }

    let mut rhs = vec![0.0_f64; ndof];
    let inv_w = 1.0 / total_weight;
    for (nid, &w) in load_weight.iter().enumerate() {
        if w > 0.0 {
            let s = w * inv_w;
            rhs[3 * nid] += config.force_n[0] * s;
            rhs[3 * nid + 1] += config.force_n[1] * s;
            rhs[3 * nid + 2] += config.force_n[2] * s;
        }
    }

    let dmat = elasticity_matrix(e_mpa, nu);
    let mut rows: Vec<HashMap<usize, f64>> = vec![HashMap::new(); ndof];
    let mut elem_b: Vec<Option<([[f64; 12]; 6], f64)>> = Vec::with_capacity(tets.len());
    let mut valid_tets = 0usize;

    for tet in &tets {
        let pts = [
            node_coords[tet[0]],
            node_coords[tet[1]],
            node_coords[tet[2]],
            node_coords[tet[3]],
        ];
        if let Some((ke, bmat, vol)) = tet4_stiffness_and_b(&pts, &dmat) {
            valid_tets += 1;
            elem_b.push(Some((bmat, vol)));
            let mut dofs = [0usize; 12];
            for a in 0..4 {
                dofs[3 * a] = 3 * tet[a];
                dofs[3 * a + 1] = 3 * tet[a] + 1;
                dofs[3 * a + 2] = 3 * tet[a] + 2;
            }
            for i in 0..12 {
                let ri = dofs[i];
                if fixed_dof[ri] {
                    continue;
                }
                for j in 0..12 {
                    let cj = dofs[j];
                    if fixed_dof[cj] {
                        continue;
                    }
                    let v = ke[i][j];
                    if v.abs() > 1e-14 {
                        *rows[ri].entry(cj).or_insert(0.0) += v;
                    }
                }
            }
        } else {
            elem_b.push(None);
        }
    }

    let mut csr_cols: Vec<Vec<(usize, f64)>> = Vec::with_capacity(ndof);
    let mut inv_diag = vec![1.0_f64; ndof];
    for i in 0..ndof {
        if fixed_dof[i] || rows[i].is_empty() {
            csr_cols.push(vec![(i, 1.0)]);
            rhs[i] = 0.0;
            inv_diag[i] = 1.0;
        } else {
            let diag = rows[i].get(&i).copied().unwrap_or(1.0).max(1e-9);
            inv_diag[i] = 1.0 / diag;
            let mut entries: Vec<(usize, f64)> = rows[i].drain().collect();
            entries.sort_unstable_by_key(|&(c, _)| c);
            csr_cols.push(entries);
        }
    }

    let mut u = vec![0.0_f64; ndof];
    let mut r = rhs.clone();
    let mut z: Vec<f64> = (0..ndof).map(|i| r[i] * inv_diag[i]).collect();
    let mut p = z.clone();
    let mut rz_old: f64 = r.iter().zip(&z).map(|(a, b)| a * b).sum();
    let rhs_norm = rhs.iter().map(|v| v * v).sum::<f64>().sqrt();
    if rhs_norm < 1e-12 {
        return Ok(fail_fem(
            FemStatus::InvalidZeroForce,
            "Conformal Tet4 (Gmsh)",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            "Abbruch: Effektiver Lastvektor ist Null.",
            warnings,
        ));
    }

    let mut ap = vec![0.0_f64; ndof];
    let max_iters = 2500;
    let mut iters = 0usize;
    let mut converged = false;
    for it in 1..=max_iters {
        iters = it;
        for i in 0..ndof {
            let mut sum = 0.0;
            for &(c, v) in &csr_cols[i] {
                sum += v * p[c];
            }
            ap[i] = sum;
        }
        let pap: f64 = p.iter().zip(&ap).map(|(a, b)| a * b).sum();
        if pap.abs() < 1e-24 {
            break;
        }
        let alpha = rz_old / pap;
        let mut r_norm2 = 0.0;
        for i in 0..ndof {
            u[i] += alpha * p[i];
            r[i] -= alpha * ap[i];
            r_norm2 += r[i] * r[i];
        }
        if r_norm2.sqrt() / rhs_norm < 1e-6 {
            converged = true;
            break;
        }
        let mut rz_new = 0.0;
        for i in 0..ndof {
            z[i] = r[i] * inv_diag[i];
            rz_new += r[i] * z[i];
        }
        let beta = rz_new / rz_old;
        for i in 0..ndof {
            p[i] = z[i] + beta * p[i];
        }
        rz_old = rz_new;
    }

    if !converged {
        return Ok(fail_fem(
            FemStatus::NotConverged,
            "Conformal Tet4 (Gmsh)",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            format!("PCG-Solver nach {iters} Iterationen nicht konvergiert."),
            warnings,
        ));
    }

    // Volume-weighted 6-component stress-tensor averaging at nodes before computing Von-Mises
    let mut node_sig_sum = vec![[0.0_f64; 6]; num_nodes];
    let mut node_sig_w = vec![0.0_f64; num_nodes];
    let mut max_elem_vm = 0.0_f64;
    let mut reaction_force_n = [0.0_f64; 3];
    for (ti, tet) in tets.iter().enumerate() {
        let Some((bmat, vol)) = elem_b[ti] else { continue };
        let mut ue = [0.0_f64; 12];
        for a in 0..4 {
            ue[3 * a] = u[3 * tet[a]];
            ue[3 * a + 1] = u[3 * tet[a] + 1];
            ue[3 * a + 2] = u[3 * tet[a] + 2];
        }
        let mut eps = [0.0_f64; 6];
        for r_i in 0..6 {
            let mut s = 0.0;
            for c_i in 0..12 {
                s += bmat[r_i][c_i] * ue[c_i];
            }
            eps[r_i] = s;
        }
        let mut sig = [0.0_f64; 6];
        for r_i in 0..6 {
            let mut s = 0.0;
            for k in 0..6 {
                s += dmat[r_i][k] * eps[k];
            }
            sig[r_i] = s;
        }
        // Global static equilibrium: integrate element internal nodal forces f_int = V * B^T * sigma at fixed supports
        for a in 0..4 {
            let nid = tet[a];
            if fixed_dof[3 * nid] {
                for d in 0..3 {
                    let col = 3 * a + d;
                    let mut fi = 0.0;
                    for r_i in 0..6 {
                        fi += bmat[r_i][col] * sig[r_i];
                    }
                    reaction_force_n[d] += fi * vol;
                }
            }
        }
        let vm = von_mises_from_tensor(&sig);
        if vm > max_elem_vm {
            max_elem_vm = vm;
        }
        for &nid in tet {
            for k in 0..6 {
                node_sig_sum[nid][k] += sig[k] * vol;
            }
            node_sig_w[nid] += vol;
        }
    }
    let f_app_norm = (config.force_n[0].powi(2) + config.force_n[1].powi(2) + config.force_n[2].powi(2))
        .sqrt()
        .max(1e-12);
    let eq_err_abs = ((reaction_force_n[0] + config.force_n[0]).powi(2)
        + (reaction_force_n[1] + config.force_n[1]).powi(2)
        + (reaction_force_n[2] + config.force_n[2]).powi(2))
    .sqrt();
    let equilibrium_error_rel = eq_err_abs / f_app_norm;
    let node_vm: Vec<f64> = (0..num_nodes)
        .map(|i| {
            if node_sig_w[i] > 1e-14 {
                let inv_w = 1.0 / node_sig_w[i];
                let avg_sig = [
                    node_sig_sum[i][0] * inv_w,
                    node_sig_sum[i][1] * inv_w,
                    node_sig_sum[i][2] * inv_w,
                    node_sig_sum[i][3] * inv_w,
                    node_sig_sum[i][4] * inv_w,
                    node_sig_sum[i][5] * inv_w,
                ];
                von_mises_from_tensor(&avg_sig)
            } else {
                0.0
            }
        })
        .collect();
    let max_vm = node_vm
        .iter()
        .copied()
        .fold(0.0_f64, f64::max)
        .max(max_elem_vm * 0.0);
    let max_vm = if max_vm > 1e-9 { max_vm } else { max_elem_vm };

    let mut max_disp = 0.0_f64;
    for nid in 0..num_nodes {
        let d = (u[3 * nid].powi(2) + u[3 * nid + 1].powi(2) + u[3 * nid + 2].powi(2)).sqrt();
        if d > max_disp {
            max_disp = d;
        }
    }

    // Spatial-hash mapping of Tet4 nodes to RenderMesh vertices with exact nearest-node fallback
    let (vertex_von_mises_mpa, vertex_displacements, fallback_vertex_count) =
        map_nodes_to_render_mesh(&node_coords, &node_vm, &u, mesh, clmax);

    if fallback_vertex_count > 0 {
        warnings.push(format!(
            "{fallback_vertex_count} CAD-Vertices außerhalb der Tet4-Zellsuche zugeordnet."
        ));
    }

    let min_safety_factor = if max_vm > 1e-6 {
        (sy_mpa / max_vm).min(99.0)
    } else {
        0.0
    };

    Ok(FemResult {
        status: FemStatus::Valid,
        mesher_used: format!("Conformal Tet4 (Gmsh, clmax={clmax:.1} mm)"),
        num_elements: valid_tets,
        num_nodes,
        num_dofs: ndof,
        cg_iterations: iters,
        converged: true,
        youngs_modulus_mpa: e_mpa,
        poissons_ratio: nu,
        yield_strength_mpa: sy_mpa,
        max_displacement_mm: max_disp,
        max_von_mises_mpa: max_vm,
        min_safety_factor,
        reaction_force_n,
        equilibrium_error_rel,
        fallback_vertex_count,
        vertex_von_mises_mpa,
        vertex_displacements,
        elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
        errors: Vec::new(),
        warnings,
    })
}

/// Gmsh MSH2 type-11 quadratic 10-node tetrahedron mid-edge pairs `(corner_a, corner_b)` for nodes 4..10.
/// Verified directly against `gmsh -3 -order 2 -format msh2`:
/// node 4=(0,1), 5=(1,2), 6=(0,2), 7=(0,3), 8=(2,3), 9=(1,3).
const TET10_EDGE_PAIRS: [(usize, usize); 6] = [(0, 1), (1, 2), (0, 2), (0, 3), (2, 3), (1, 3)];

/// Computes the 30x30 quadratic 10-node tetrahedral (C3D10 / Tet10) stiffness matrix `Ke` via
/// 4-point Gauss quadrature (exact for quadratic elements, eliminating Tet4 shear locking)
/// and returns `(Ke, gp_b_and_w)` where each of the 4 Gauss points carries `(B_6x30, weight_vol)`.
fn tet10_stiffness_and_gp(
    pts: &[[f64; 3]; 10],
    dmat: &[[f64; 6]; 6],
) -> Option<([[f64; 30]; 30], [([[f64; 30]; 6], f64); 4])> {
    let sqrt5 = 5.0_f64.sqrt();
    let alpha = (5.0 + 3.0 * sqrt5) / 20.0;
    let beta = (5.0 - sqrt5) / 20.0;
    // Barycentric coordinates (L0, L1, L2, L3) at the 4 Gauss points
    let gp_l: [[f64; 4]; 4] = [
        [alpha, beta, beta, beta],
        [beta, alpha, beta, beta],
        [beta, beta, alpha, beta],
        [beta, beta, beta, alpha],
    ];
    // dL_i / d(r, s, t) where L0 = 1-r-s-t, L1 = r, L2 = s, L3 = t
    const DL: [[f64; 3]; 4] = [
        [-1.0, -1.0, -1.0],
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
    ];
    const W_GP: f64 = 1.0 / 24.0;

    let mut ke = [[0.0_f64; 30]; 30];
    let mut gp_out = [([[0.0_f64; 30]; 6], 0.0_f64); 4];

    for (g_idx, &l) in gp_l.iter().enumerate() {
        let mut dn_nat = [[0.0_f64; 3]; 10];
        for i in 0..4 {
            let f = 4.0 * l[i] - 1.0;
            dn_nat[i] = [f * DL[i][0], f * DL[i][1], f * DL[i][2]];
        }
        for (e_idx, &(a, b)) in TET10_EDGE_PAIRS.iter().enumerate() {
            let k = 4 + e_idx;
            for d in 0..3 {
                dn_nat[k][d] = 4.0 * (l[b] * DL[a][d] + l[a] * DL[b][d]);
            }
        }

        // Jacobian J[a][b] = d(x_b) / d(xi_a)
        let mut jac = [[0.0_f64; 3]; 3];
        for i in 0..10 {
            for a in 0..3 {
                let d_ia = dn_nat[i][a];
                jac[a][0] += d_ia * pts[i][0];
                jac[a][1] += d_ia * pts[i][1];
                jac[a][2] += d_ia * pts[i][2];
            }
        }

        let det = jac[0][0] * (jac[1][1] * jac[2][2] - jac[1][2] * jac[2][1])
            - jac[0][1] * (jac[1][0] * jac[2][2] - jac[1][2] * jac[2][0])
            + jac[0][2] * (jac[1][0] * jac[2][1] - jac[1][1] * jac[2][0]);
        if !det.is_finite() || det.abs() < 1e-14 {
            return None;
        }
        let inv_det = 1.0 / det;
        let j_inv = [
            [
                (jac[1][1] * jac[2][2] - jac[1][2] * jac[2][1]) * inv_det,
                (jac[0][2] * jac[2][1] - jac[0][1] * jac[2][2]) * inv_det,
                (jac[0][1] * jac[1][2] - jac[0][2] * jac[1][1]) * inv_det,
            ],
            [
                (jac[1][2] * jac[2][0] - jac[1][0] * jac[2][2]) * inv_det,
                (jac[0][0] * jac[2][2] - jac[0][2] * jac[2][0]) * inv_det,
                (jac[0][2] * jac[1][0] - jac[0][0] * jac[1][2]) * inv_det,
            ],
            [
                (jac[1][0] * jac[2][1] - jac[1][1] * jac[2][0]) * inv_det,
                (jac[0][1] * jac[2][0] - jac[0][0] * jac[2][1]) * inv_det,
                (jac[0][0] * jac[1][1] - jac[0][1] * jac[1][0]) * inv_det,
            ],
        ];

        // Physical shape function gradients: grad_x(N_i) = J^{-1} * grad_xi(N_i)
        let mut bmat = [[0.0_f64; 30]; 6];
        for i in 0..10 {
            let bx = j_inv[0][0] * dn_nat[i][0] + j_inv[0][1] * dn_nat[i][1] + j_inv[0][2] * dn_nat[i][2];
            let by = j_inv[1][0] * dn_nat[i][0] + j_inv[1][1] * dn_nat[i][1] + j_inv[1][2] * dn_nat[i][2];
            let bz = j_inv[2][0] * dn_nat[i][0] + j_inv[2][1] * dn_nat[i][1] + j_inv[2][2] * dn_nat[i][2];
            let col = 3 * i;
            bmat[0][col] = bx;
            bmat[1][col + 1] = by;
            bmat[2][col + 2] = bz;
            bmat[3][col] = by;
            bmat[3][col + 1] = bx;
            bmat[4][col + 1] = bz;
            bmat[4][col + 2] = by;
            bmat[5][col] = bz;
            bmat[5][col + 2] = bx;
        }

        let w_vol = det.abs() * W_GP;
        gp_out[g_idx] = (bmat, w_vol);

        let mut db = [[0.0_f64; 30]; 6];
        for r in 0..6 {
            for c_i in 0..30 {
                let mut s = 0.0;
                for k in 0..6 {
                    s += dmat[r][k] * bmat[k][c_i];
                }
                db[r][c_i] = s;
            }
        }
        for i in 0..30 {
            for j in i..30 {
                let mut s = 0.0;
                for k in 0..6 {
                    s += bmat[k][i] * db[k][j];
                }
                let v = s * w_vol;
                ke[i][j] += v;
                if i != j {
                    ke[j][i] += v;
                }
            }
        }
    }

    Some((ke, gp_out))
}

fn run_conformal_tet10_gmsh(
    gmsh_bin: &PathBuf,
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    config: &FemConfig,
    t0: Instant,
) -> Result<FemResult, String> {
    let e_mpa = config.material.youngs_modulus_mpa();
    let nu = config.material.poissons_ratio();
    let sy_mpa = config.material.yield_strength_mpa();
    let mut warnings = Vec::new();

    let bmin = mass_props.bbox_min;
    let bmax = mass_props.bbox_max;
    // Slightly coarser linear edge size for Tet10 since each edge already carries a quadratic mid-node
    let clmax = compute_gmsh_clmax(bmin, bmax, config.grid_resolution);

    let seq = GMSH_COUNTER.fetch_add(1, Ordering::Relaxed);
    let pid = std::process::id();
    let step_path = std::env::temp_dir().join(format!("hainbuch_fem10_{pid}_{seq}.step"));
    let msh_path = std::env::temp_dir().join(format!("hainbuch_fem10_{pid}_{seq}.msh"));

    solid
        .export_step(&step_path)
        .map_err(|e| format!("STEP-Export fuer Gmsh Tet10 fehlgeschlagen: {e}"))?;

    let status = Command::new(gmsh_bin)
        .arg(&step_path)
        .arg("-3")
        .arg("-order")
        .arg("2")
        .arg("-format")
        .arg("msh2")
        .arg("-clmax")
        .arg(format!("{clmax:.6}"))
        .arg("-v")
        .arg("1")
        .arg("-o")
        .arg(&msh_path)
        .output()
        .map_err(|e| format!("Gmsh Tet10 Aufruf fehlgeschlagen: {e}"))?;

    let _ = std::fs::remove_file(&step_path);
    if !status.status.success() || !msh_path.exists() {
        let _ = std::fs::remove_file(&msh_path);
        return Err(format!(
            "Gmsh Tet10 Vernetzung fehlgeschlagen (exit {:?}): {}",
            status.status.code(),
            String::from_utf8_lossy(&status.stderr)
        ));
    }

    let msh_txt = std::fs::read_to_string(&msh_path).map_err(|e| e.to_string())?;
    let _ = std::fs::remove_file(&msh_path);

    // Parse MSH2 $Nodes and $Elements (type 11 = 10-node second-order tetrahedron)
    let mut id_to_idx: HashMap<usize, usize> = HashMap::new();
    let mut node_coords: Vec<[f64; 3]> = Vec::new();
    let mut tets: Vec<[usize; 10]> = Vec::new();
    let mut section = "";
    let mut skip_count_line = false;
    for line in msh_txt.lines() {
        let t = line.trim();
        if t == "$Nodes" {
            section = "nodes";
            skip_count_line = true;
            continue;
        } else if t == "$EndNodes" || t == "$EndElements" {
            section = "";
            continue;
        } else if t == "$Elements" {
            section = "elems";
            skip_count_line = true;
            continue;
        }
        if skip_count_line {
            skip_count_line = false;
            continue;
        }
        if section == "nodes" {
            let parts: Vec<&str> = t.split_whitespace().collect();
            if parts.len() >= 4 {
                if let (Ok(id), Ok(x), Ok(y), Ok(z)) = (
                    parts[0].parse::<usize>(),
                    parts[1].parse::<f64>(),
                    parts[2].parse::<f64>(),
                    parts[3].parse::<f64>(),
                ) {
                    let idx = node_coords.len();
                    id_to_idx.insert(id, idx);
                    node_coords.push([x, y, z]);
                }
            }
        } else if section == "elems" {
            let parts: Vec<&str> = t.split_whitespace().collect();
            if parts.len() >= 13 {
                if let (Ok(etype), Ok(ntags)) = (parts[1].parse::<usize>(), parts[2].parse::<usize>()) {
                    if etype == 11 && parts.len() >= 3 + ntags + 10 {
                        let base = 3 + ntags;
                        let mut conn = [0usize; 10];
                        let mut ok = true;
                        for k in 0..10 {
                            if let Ok(raw_id) = parts[base + k].parse::<usize>() {
                                if let Some(&idx) = id_to_idx.get(&raw_id) {
                                    conn[k] = idx;
                                } else {
                                    ok = false;
                                    break;
                                }
                            } else {
                                ok = false;
                                break;
                            }
                        }
                        if ok {
                            tets.push(conn);
                        }
                    }
                }
            }
        }
    }

    if tets.is_empty() || node_coords.len() < 10 {
        return Ok(fail_fem(
            FemStatus::InvalidEmptyMesh,
            "Conformal Tet10 (Gmsh)",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            "Gmsh erzeugte kein gueltiges 3D-Tet10-Netz.",
            warnings,
        ));
    }

    let num_nodes = node_coords.len();
    let ndof = num_nodes * 3;
    let mut amin = [f64::INFINITY; 3];
    let mut amax = [f64::NEG_INFINITY; 3];
    for p in &node_coords {
        for k in 0..3 {
            amin[k] = amin[k].min(p[k]);
            amax[k] = amax[k].max(p[k]);
        }
    }
    let btol = [
        ((amax[0] - amin[0]) * 0.02).max(1e-4),
        ((amax[1] - amin[1]) * 0.02).max(1e-4),
        ((amax[2] - amin[2]) * 0.02).max(1e-4),
    ];
    let face_tol = (clmax * 0.14).clamp(0.15, 1.5);

    let fixed_mask = if !config.fixed_face_ids.is_empty() {
        select_nodes_on_brep_faces(&node_coords, mesh, &config.fixed_face_ids, face_tol)
    } else {
        node_coords
            .iter()
            .map(|&p| side_matches(config.fixed_side, p, amin, amax, btol))
            .collect()
    };

    let mut fixed_dof = vec![false; ndof];
    let mut fixed_node_count = 0usize;
    for (nid, &is_fix) in fixed_mask.iter().enumerate() {
        if is_fix {
            fixed_dof[3 * nid] = true;
            fixed_dof[3 * nid + 1] = true;
            fixed_dof[3 * nid + 2] = true;
            fixed_node_count += 1;
        }
    }
    if fixed_node_count == 0 {
        return Ok(fail_fem(
            FemStatus::InvalidNoFixedNodes,
            "Conformal Tet10 (Gmsh)",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            "Abbruch: Keine Lagerknoten auf gewaehlter Fixierflaeche gefunden.",
            warnings,
        ));
    }
    if fixed_node_count < 3 {
        return Ok(fail_fem(
            FemStatus::InvalidInsufficientSupports,
            "Conformal Tet10 (Gmsh)",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            format!("Abbruch: Unzureichende Lagerung ({fixed_node_count} Knoten < 3)."),
            warnings,
        ));
    }

    // BFS filter: retain only Tet10 components anchored to fixed supports
    let mut node_adj: Vec<Vec<usize>> = vec![Vec::new(); num_nodes];
    for tet in &tets {
        for a in 0..4 {
            for b in (a + 1)..4 {
                node_adj[tet[a]].push(tet[b]);
                node_adj[tet[b]].push(tet[a]);
            }
        }
        for (e_idx, &(a, b)) in TET10_EDGE_PAIRS.iter().enumerate() {
            let m = tet[4 + e_idx];
            node_adj[tet[a]].push(m);
            node_adj[m].push(tet[a]);
            node_adj[tet[b]].push(m);
            node_adj[m].push(tet[b]);
        }
    }
    let mut anchored_node = vec![false; num_nodes];
    let mut bfs_q = VecDeque::new();
    for nid in 0..num_nodes {
        if fixed_dof[3 * nid] {
            anchored_node[nid] = true;
            bfs_q.push_back(nid);
        }
    }
    while let Some(cur) = bfs_q.pop_front() {
        for &nb in &node_adj[cur] {
            if !anchored_node[nb] {
                anchored_node[nb] = true;
                bfs_q.push_back(nb);
            }
        }
    }
    let orig_tet_count = tets.len();
    tets.retain(|tet| tet.iter().all(|&nid| anchored_node[nid]));
    if tets.len() < orig_tet_count {
        warnings.push(format!(
            "{} unverbundene Tet10-Elemente ohne Lagerkontakt entfernt.",
            orig_tet_count - tets.len()
        ));
    }
    if tets.is_empty() {
        return Ok(fail_fem(
            FemStatus::InvalidNoFixedNodes,
            "Conformal Tet10 (Gmsh)",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            "Abbruch: Kein zusammenhaengendes Tet10-Netz mit Lagerkontakt.",
            warnings,
        ));
    }

    // Consistent quadratic Tri6 surface load on ONLY exterior Tet10 boundary faces (count == 1):
    // For quadratic 6-node triangles, uniform traction integrates to 0 at corners and A/3 at each mid-edge node!
    let raw_load_mask = if !config.load_face_ids.is_empty() {
        select_nodes_on_brep_faces(&node_coords, mesh, &config.load_face_ids, face_tol)
    } else {
        node_coords
            .iter()
            .map(|&p| side_matches(config.load_side, p, amin, amax, btol))
            .collect()
    };
    let is_load_node: Vec<bool> = (0..num_nodes)
        .map(|nid| anchored_node[nid] && !fixed_dof[3 * nid] && raw_load_mask[nid])
        .collect();

    // Gmsh Tet10 faces: [c0, c1, c2, m01, m12, m20]
    const TET10_FACES: [[usize; 6]; 4] = [
        [0, 1, 2, 4, 5, 6],
        [0, 1, 3, 4, 9, 7],
        [1, 2, 3, 5, 8, 9],
        [0, 2, 3, 6, 8, 7],
    ];
    let mut face_counts: HashMap<[usize; 3], (usize, [usize; 6])> = HashMap::with_capacity(tets.len() * 2);
    for tet in &tets {
        for f in TET10_FACES {
            let tri6 = [
                tet[f[0]], tet[f[1]], tet[f[2]], tet[f[3]], tet[f[4]], tet[f[5]],
            ];
            let mut key = [tri6[0], tri6[1], tri6[2]];
            key.sort_unstable();
            face_counts
                .entry(key)
                .and_modify(|(cnt, _)| *cnt += 1)
                .or_insert((1, tri6));
        }
    }

    let mut load_weight = vec![0.0_f64; num_nodes];
    let mut total_weight = 0.0_f64;
    for (cnt, tri6) in face_counts.into_values() {
        if cnt != 1 {
            continue;
        }
        let [c0, c1, c2, m0, m1, m2] = tri6;
        if is_load_node[c0] && is_load_node[c1] && is_load_node[c2] {
            let pa = node_coords[c0];
            let pb = node_coords[c1];
            let pc = node_coords[c2];
            let ab = [pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]];
            let ac = [pc[0] - pa[0], pc[1] - pa[1], pc[2] - pa[2]];
            let cx = ab[1] * ac[2] - ab[2] * ac[1];
            let cy = ab[2] * ac[0] - ab[0] * ac[2];
            let cz = ab[0] * ac[1] - ab[1] * ac[0];
            let tri_area = 0.5 * (cx * cx + cy * cy + cz * cz).sqrt();
            if tri_area > 1e-12 {
                // Exact consistent quadratic Tri6 nodal load: A/3 on each mid-edge node, 0 on corners
                let mids = [m0, m1, m2];
                let free_mids: Vec<usize> = mids.into_iter().filter(|&m| !fixed_dof[3 * m]).collect();
                if !free_mids.is_empty() {
                    let w = tri_area / (free_mids.len() as f64);
                    for m in free_mids {
                        load_weight[m] += w;
                    }
                    total_weight += tri_area;
                }
            }
        }
    }
    if total_weight <= 1e-12 {
        for (nid, &ok) in is_load_node.iter().enumerate() {
            if ok {
                load_weight[nid] = 1.0;
                total_weight += 1.0;
            }
        }
    }
    if total_weight <= 1e-12 {
        return Ok(fail_fem(
            FemStatus::InvalidNoLoadNodes,
            "Conformal Tet10 (Gmsh)",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            "Abbruch: Keine freien Lastknoten auf der gewaehlten Lastflaeche.",
            warnings,
        ));
    }

    let mut rhs = vec![0.0_f64; ndof];
    let inv_w = 1.0 / total_weight;
    for (nid, &w) in load_weight.iter().enumerate() {
        if w > 0.0 {
            let s = w * inv_w;
            rhs[3 * nid] += config.force_n[0] * s;
            rhs[3 * nid + 1] += config.force_n[1] * s;
            rhs[3 * nid + 2] += config.force_n[2] * s;
        }
    }

    let dmat = elasticity_matrix(e_mpa, nu);
    let mut rows: Vec<HashMap<usize, f64>> = vec![HashMap::new(); ndof];
    let mut elem_gp: Vec<Option<[([[f64; 30]; 6], f64); 4]>> = Vec::with_capacity(tets.len());
    let mut valid_tets = 0usize;

    for tet in &tets {
        let mut pts = [[0.0_f64; 3]; 10];
        for a in 0..10 {
            pts[a] = node_coords[tet[a]];
        }
        if let Some((ke, gp_data)) = tet10_stiffness_and_gp(&pts, &dmat) {
            valid_tets += 1;
            elem_gp.push(Some(gp_data));
            let mut dofs = [0usize; 30];
            for a in 0..10 {
                dofs[3 * a] = 3 * tet[a];
                dofs[3 * a + 1] = 3 * tet[a] + 1;
                dofs[3 * a + 2] = 3 * tet[a] + 2;
            }
            for i in 0..30 {
                let ri = dofs[i];
                if fixed_dof[ri] {
                    continue;
                }
                for j in 0..30 {
                    let cj = dofs[j];
                    if fixed_dof[cj] {
                        continue;
                    }
                    let v = ke[i][j];
                    if v.abs() > 1e-14 {
                        *rows[ri].entry(cj).or_insert(0.0) += v;
                    }
                }
            }
        } else {
            elem_gp.push(None);
        }
    }

    let mut csr_cols: Vec<Vec<(usize, f64)>> = Vec::with_capacity(ndof);
    let mut inv_diag = vec![1.0_f64; ndof];
    for i in 0..ndof {
        if fixed_dof[i] || rows[i].is_empty() {
            csr_cols.push(vec![(i, 1.0)]);
            rhs[i] = 0.0;
            inv_diag[i] = 1.0;
        } else {
            let diag = rows[i].get(&i).copied().unwrap_or(1.0).max(1e-9);
            inv_diag[i] = 1.0 / diag;
            let mut entries: Vec<(usize, f64)> = rows[i].drain().collect();
            entries.sort_unstable_by_key(|&(c, _)| c);
            csr_cols.push(entries);
        }
    }

    let mut u = vec![0.0_f64; ndof];
    let mut r = rhs.clone();
    let mut z: Vec<f64> = (0..ndof).map(|i| r[i] * inv_diag[i]).collect();
    let mut p = z.clone();
    let mut rz_old: f64 = r.iter().zip(&z).map(|(a, b)| a * b).sum();
    let rhs_norm = rhs.iter().map(|v| v * v).sum::<f64>().sqrt();
    if rhs_norm < 1e-12 {
        return Ok(fail_fem(
            FemStatus::InvalidZeroForce,
            "Conformal Tet10 (Gmsh)",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            "Abbruch: Effektiver Lastvektor ist Null.",
            warnings,
        ));
    }

    let mut ap = vec![0.0_f64; ndof];
    let max_iters = 2500;
    let mut iters = 0usize;
    let mut converged = false;
    for it in 1..=max_iters {
        iters = it;
        for i in 0..ndof {
            let mut sum = 0.0;
            for &(c, v) in &csr_cols[i] {
                sum += v * p[c];
            }
            ap[i] = sum;
        }
        let pap: f64 = p.iter().zip(&ap).map(|(a, b)| a * b).sum();
        if pap.abs() < 1e-24 {
            break;
        }
        let alpha = rz_old / pap;
        let mut r_norm2 = 0.0;
        for i in 0..ndof {
            u[i] += alpha * p[i];
            r[i] -= alpha * ap[i];
            r_norm2 += r[i] * r[i];
        }
        if r_norm2.sqrt() / rhs_norm < 1e-6 {
            converged = true;
            break;
        }
        let mut rz_new = 0.0;
        for i in 0..ndof {
            z[i] = r[i] * inv_diag[i];
            rz_new += r[i] * z[i];
        }
        let beta = rz_new / rz_old;
        for i in 0..ndof {
            p[i] = z[i] + beta * p[i];
        }
        rz_old = rz_new;
    }

    if !converged {
        return Ok(fail_fem(
            FemStatus::NotConverged,
            "Conformal Tet10 (Gmsh)",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            format!("Tet10 PCG-Solver nach {iters} Iterationen nicht konvergiert."),
            warnings,
        ));
    }

    // Recover nodal stress tensors via exact linear Gauss-point extrapolation + volume-weighted
    // tensor averaging across adjacent elements, and integrate global support reactions.
    let sqrt5 = 5.0_f64.sqrt();
    let alpha_gp = (5.0 + 3.0 * sqrt5) / 20.0;
    let beta_gp = (5.0 - sqrt5) / 20.0;
    let inv_ab = 1.0 / (alpha_gp - beta_gp);

    let mut node_sig_sum = vec![[0.0_f64; 6]; num_nodes];
    let mut node_sig_w = vec![0.0_f64; num_nodes];
    let mut reaction_force_n = [0.0_f64; 3];

    for (ti, tet) in tets.iter().enumerate() {
        let Some(ref gp_data) = elem_gp[ti] else { continue };
        let mut ue = [0.0_f64; 30];
        for a in 0..10 {
            ue[3 * a] = u[3 * tet[a]];
            ue[3 * a + 1] = u[3 * tet[a] + 1];
            ue[3 * a + 2] = u[3 * tet[a] + 2];
        }

        let mut gp_sig = [[0.0_f64; 6]; 4];
        let mut elem_vol = 0.0_f64;
        for (g_idx, (bmat, w_vol)) in gp_data.iter().enumerate() {
            elem_vol += *w_vol;
            let mut eps = [0.0_f64; 6];
            for r_i in 0..6 {
                let mut s = 0.0;
                for c_i in 0..30 {
                    s += bmat[r_i][c_i] * ue[c_i];
                }
                eps[r_i] = s;
            }
            let mut sig = [0.0_f64; 6];
            for r_i in 0..6 {
                let mut s = 0.0;
                for k in 0..6 {
                    s += dmat[r_i][k] * eps[k];
                }
                sig[r_i] = s;
            }
            gp_sig[g_idx] = sig;

            // Internal nodal reactions at fixed DOFs: f_int = sum_gp (w_vol * B^T * sigma)
            for a in 0..10 {
                let nid = tet[a];
                if fixed_dof[3 * nid] {
                    for d in 0..3 {
                        let col = 3 * a + d;
                        let mut fi = 0.0;
                        for r_i in 0..6 {
                            fi += bmat[r_i][col] * sig[r_i];
                        }
                        reaction_force_n[d] += fi * (*w_vol);
                    }
                }
            }
        }

        // Exact linear extrapolation from 4 Gauss points to the 4 corner nodes & 6 mid-edge nodes
        let mut sig_sum_gp = [0.0_f64; 6];
        for g in 0..4 {
            for k in 0..6 {
                sig_sum_gp[k] += gp_sig[g][k];
            }
        }
        let mut corner_sig = [[0.0_f64; 6]; 4];
        for c_idx in 0..4 {
            let nid = tet[c_idx];
            for k in 0..6 {
                let val = (gp_sig[c_idx][k] - beta_gp * sig_sum_gp[k]) * inv_ab;
                corner_sig[c_idx][k] = val;
                node_sig_sum[nid][k] += val * elem_vol;
            }
            node_sig_w[nid] += elem_vol;
        }
        for (e_idx, &(a, b)) in TET10_EDGE_PAIRS.iter().enumerate() {
            let nid = tet[4 + e_idx];
            for k in 0..6 {
                let val = 0.5 * (corner_sig[a][k] + corner_sig[b][k]);
                node_sig_sum[nid][k] += val * elem_vol;
            }
            node_sig_w[nid] += elem_vol;
        }
    }

    let f_app_norm = (config.force_n[0].powi(2) + config.force_n[1].powi(2) + config.force_n[2].powi(2))
        .sqrt()
        .max(1e-12);
    let eq_err_abs = ((reaction_force_n[0] + config.force_n[0]).powi(2)
        + (reaction_force_n[1] + config.force_n[1]).powi(2)
        + (reaction_force_n[2] + config.force_n[2]).powi(2))
    .sqrt();
    let equilibrium_error_rel = eq_err_abs / f_app_norm;

    let node_vm: Vec<f64> = (0..num_nodes)
        .map(|i| {
            if node_sig_w[i] > 1e-14 {
                let inv_w = 1.0 / node_sig_w[i];
                let avg_sig = [
                    node_sig_sum[i][0] * inv_w,
                    node_sig_sum[i][1] * inv_w,
                    node_sig_sum[i][2] * inv_w,
                    node_sig_sum[i][3] * inv_w,
                    node_sig_sum[i][4] * inv_w,
                    node_sig_sum[i][5] * inv_w,
                ];
                von_mises_from_tensor(&avg_sig)
            } else {
                0.0
            }
        })
        .collect();
    let max_vm = node_vm.iter().copied().fold(0.0_f64, f64::max);

    let mut max_disp = 0.0_f64;
    for nid in 0..num_nodes {
        let d = (u[3 * nid].powi(2) + u[3 * nid + 1].powi(2) + u[3 * nid + 2].powi(2)).sqrt();
        if d > max_disp {
            max_disp = d;
        }
    }

    let (vertex_von_mises_mpa, vertex_displacements, fallback_vertex_count) =
        map_nodes_to_render_mesh(&node_coords, &node_vm, &u, mesh, clmax * 0.6);
    if fallback_vertex_count > 0 {
        warnings.push(format!(
            "{fallback_vertex_count} CAD-Vertices per globaler Nearest-Node-Suche zugeordnet."
        ));
    }

    let min_safety_factor = if max_vm > 1e-6 {
        (sy_mpa / max_vm).min(99.0)
    } else {
        0.0
    };

    Ok(FemResult {
        status: FemStatus::Valid,
        mesher_used: format!("Conformal Tet10 (Gmsh order=2, clmax={clmax:.1} mm)"),
        num_elements: valid_tets,
        num_nodes,
        num_dofs: ndof,
        cg_iterations: iters,
        converged: true,
        youngs_modulus_mpa: e_mpa,
        poissons_ratio: nu,
        yield_strength_mpa: sy_mpa,
        max_displacement_mm: max_disp,
        max_von_mises_mpa: max_vm,
        min_safety_factor,
        reaction_force_n,
        equilibrium_error_rel,
        fallback_vertex_count,
        vertex_von_mises_mpa,
        vertex_displacements,
        elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
        errors: Vec::new(),
        warnings,
    })
}

/// Runs a fail-safe 3D linear-elastic FEM simulation (Conformal Tet4/Tet10 via Gmsh or Voxel Hex8).
pub fn run_fem_analysis(
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    config: &FemConfig,
) -> FemResult {
    let t0 = Instant::now();
    let e_mpa = config.material.youngs_modulus_mpa();
    let nu = config.material.poissons_ratio();
    let sy_mpa = config.material.yield_strength_mpa();
    let mut warnings = Vec::new();

    // Fail-safe pre-check: force magnitude must be strictly non-zero
    let f_mag = (config.force_n[0].powi(2) + config.force_n[1].powi(2) + config.force_n[2].powi(2)).sqrt();
    if !f_mag.is_finite() || f_mag < 1e-6 {
        return fail_fem(
            FemStatus::InvalidZeroForce,
            "Pre-Check",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            "Abbruch: Kraftvektor ist Null (||F|| < 1e-6 N) — bitte gültige Last eingeben.",
            warnings,
        );
    }
    let using_face_bcs = !config.fixed_face_ids.is_empty() || !config.load_face_ids.is_empty();
    if !using_face_bcs && config.fixed_side == config.load_side {
        return fail_fem(
            FemStatus::InvalidNoLoadNodes,
            "Pre-Check",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            "Abbruch: Lager- und Lastfläche sind identisch — keine freien Lastknoten möglich.",
            warnings,
        );
    }

    // Try conformal 3D tetrahedral meshing via Gmsh when configured
    match config.mesher {
        FemMesherKind::ConformalTet10Gmsh => match find_gmsh_binary() {
            Some(bin) => match run_conformal_tet10_gmsh(&bin, solid, mesh, mass_props, config, t0) {
                Ok(res) => return res,
                Err(e) => {
                    return fail_fem(
                        FemStatus::MeshingFailed,
                        "Conformal Tet10 (Gmsh)",
                        e_mpa,
                        nu,
                        sy_mpa,
                        mesh.positions.len(),
                        t0,
                        e,
                        warnings,
                    );
                }
            },
            None => {
                return fail_fem(
                    FemStatus::MeshingFailed,
                    "Conformal Tet10 (Gmsh)",
                    e_mpa,
                    nu,
                    sy_mpa,
                    mesh.positions.len(),
                    t0,
                    "Gmsh nicht gefunden (GMSH_BIN oder PATH pruefen) — Tet10-Netz nicht verfuegbar.",
                    warnings,
                );
            }
        },
        FemMesherKind::ConformalTet4Gmsh => match find_gmsh_binary() {
            Some(bin) => match run_conformal_tet4_gmsh(&bin, solid, mesh, mass_props, config, t0) {
                Ok(res) => return res,
                Err(e) => {
                    return fail_fem(
                        FemStatus::MeshingFailed,
                        "Conformal Tet4 (Gmsh)",
                        e_mpa,
                        nu,
                        sy_mpa,
                        mesh.positions.len(),
                        t0,
                        e,
                        warnings,
                    );
                }
            },
            None => {
                return fail_fem(
                    FemStatus::MeshingFailed,
                    "Conformal Tet4 (Gmsh)",
                    e_mpa,
                    nu,
                    sy_mpa,
                    mesh.positions.len(),
                    t0,
                    "Gmsh nicht gefunden (GMSH_BIN oder PATH prüfen) — konformes Tetraedernetz nicht verfügbar.",
                    warnings,
                );
            }
        },
        FemMesherKind::AutoConformalTet4 => {
            if let Some(bin) = find_gmsh_binary() {
                match run_conformal_tet4_gmsh(&bin, solid, mesh, mass_props, config, t0) {
                    Ok(res) => return res,
                    Err(e) => {
                        warnings.push(format!("Gmsh Tet4 fehlgeschlagen ({e}) — Fallback auf Voxel-Hex8."));
                    }
                }
            } else {
                warnings.push("Hinweis: Gmsh nicht installiert — es wird die Voxel-Hex8-Näherung genutzt (nicht konturkonform an Rundungen).".into());
            }
        }
        FemMesherKind::VoxelHex8 => {
            warnings.push("Hinweis: Voxel-Hex8-Näherung aktiv (achsenparallele Gitterzellen, nicht konturkonform an Rundungen).".into());
        }
    }

    let bmin = mass_props.bbox_min;
    let bmax = mass_props.bbox_max;
    let span = [
        (bmax[0] - bmin[0]).max(1e-3),
        (bmax[1] - bmin[1]).max(1e-3),
        (bmax[2] - bmin[2]).max(1e-3),
    ];
    let max_span = span[0].max(span[1]).max(span[2]);
    let res = config.grid_resolution.clamp(4, 18);
    let nx = ((span[0] / max_span) * res as f64).round().clamp(3.0, res as f64) as usize;
    let ny = ((span[1] / max_span) * res as f64).round().clamp(3.0, res as f64) as usize;
    let nz = ((span[2] / max_span) * res as f64).round().clamp(3.0, res as f64) as usize;
    let hx = span[0] / nx as f64;
    let hy = span[1] / ny as f64;
    let hz = span[2] / nz as f64;

    // 1. Sample voxel centers and classify via OpenCASCADE BRepClass3d_SolidClassifier
    let mut centers = Vec::with_capacity(nx * ny * nz);
    for ix in 0..nx {
        for iy in 0..ny {
            for iz in 0..nz {
                centers.push([
                    bmin[0] + (ix as f64 + 0.5) * hx,
                    bmin[1] + (iy as f64 + 0.5) * hy,
                    bmin[2] + (iz as f64 + 0.5) * hz,
                ]);
            }
        }
    }
    let inside = solid.classify_points_in_solid(&centers);
    let mut raw_elems: Vec<[usize; 3]> = Vec::new();
    let mut idx = 0;
    for ix in 0..nx {
        for iy in 0..ny {
            for iz in 0..nz {
                if inside[idx] {
                    raw_elems.push([ix, iy, iz]);
                }
                idx += 1;
            }
        }
    }

    if raw_elems.is_empty() {
        return fail_fem(
            FemStatus::InvalidEmptyMesh,
            "Voxel Hex8",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            "Abbruch: Keine gültigen Volumenelemente im Bauteil erkannt.",
            warnings,
        );
    }

    // 2. Keep only the connected component(s) that touch the fixed boundary to avoid singular rigid modes
    let elem_grid_idx = |ix: usize, iy: usize, iz: usize| (ix * ny + iy) * nz + iz;
    let mut elem_present = vec![false; nx * ny * nz];
    for &[ix, iy, iz] in &raw_elems {
        elem_present[elem_grid_idx(ix, iy, iz)] = true;
    }

    // Compute actual active bounds of classified voxels
    let mut amin = [f64::INFINITY; 3];
    let mut amax = [f64::NEG_INFINITY; 3];
    for &[ix, iy, iz] in &raw_elems {
        for o in HEX_OFFSETS {
            let p = [
                bmin[0] + (ix + o[0]) as f64 * hx,
                bmin[1] + (iy + o[1]) as f64 * hy,
                bmin[2] + (iz + o[2]) as f64 * hz,
            ];
            for k in 0..3 {
                amin[k] = amin[k].min(p[k]);
                amax[k] = amax[k].max(p[k]);
            }
        }
    }
    let btol = [hx * 0.55, hy * 0.55, hz * 0.55];

    let mut visited = vec![false; nx * ny * nz];
    let mut queue = VecDeque::new();
    let raw_centers: Vec<[f64; 3]> = raw_elems
        .iter()
        .map(|&[ix, iy, iz]| {
            [
                bmin[0] + (ix as f64 + 0.5) * hx,
                bmin[1] + (iy as f64 + 0.5) * hy,
                bmin[2] + (iz as f64 + 0.5) * hz,
            ]
        })
        .collect();
    let seed_tol = hx.max(hy).max(hz) * 1.15;
    let seed_mask = if !config.fixed_face_ids.is_empty() {
        select_nodes_on_brep_faces(&raw_centers, mesh, &config.fixed_face_ids, seed_tol)
    } else {
        raw_centers
            .iter()
            .map(|&c| side_matches(config.fixed_side, c, amin, amax, [hx * 1.05, hy * 1.05, hz * 1.05]))
            .collect()
    };
    for (idx_e, &[ix, iy, iz]) in raw_elems.iter().enumerate() {
        if seed_mask[idx_e] {
            let gi = elem_grid_idx(ix, iy, iz);
            if !visited[gi] {
                visited[gi] = true;
                queue.push_back([ix, iy, iz]);
            }
        }
    }
    while let Some([ix, iy, iz]) = queue.pop_front() {
        let nbrs = [
            (ix.wrapping_sub(1), iy, iz),
            (ix + 1, iy, iz),
            (ix, iy.wrapping_sub(1), iz),
            (ix, iy + 1, iz),
            (ix, iy, iz.wrapping_sub(1)),
            (ix, iy, iz + 1),
        ];
        for (jx, jy, jz) in nbrs {
            if jx < nx && jy < ny && jz < nz {
                let gi = elem_grid_idx(jx, jy, jz);
                if elem_present[gi] && !visited[gi] {
                    visited[gi] = true;
                    queue.push_back([jx, jy, jz]);
                }
            }
        }
    }

    let elems: Vec<[usize; 3]> = raw_elems
        .into_iter()
        .filter(|&[ix, iy, iz]| visited[elem_grid_idx(ix, iy, iz)])
        .collect();
    if elems.is_empty() {
        return fail_fem(
            FemStatus::InvalidNoFixedNodes,
            "Voxel Hex8",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            "Abbruch: Lagerfläche hat keine verbundenen Volumenelemente.",
            warnings,
        );
    }

    // 3. Index unique mesh nodes
    let mut node_map: HashMap<(usize, usize, usize), usize> = HashMap::new();
    let mut node_coords: Vec<[f64; 3]> = Vec::new();
    let mut elem_nodes: Vec<[usize; 8]> = Vec::with_capacity(elems.len());
    for &[ix, iy, iz] in &elems {
        let mut en = [0usize; 8];
        for (a, o) in HEX_OFFSETS.iter().enumerate() {
            let key = (ix + o[0], iy + o[1], iz + o[2]);
            let nid = *node_map.entry(key).or_insert_with(|| {
                let id = node_coords.len();
                node_coords.push([
                    bmin[0] + key.0 as f64 * hx,
                    bmin[1] + key.1 as f64 * hy,
                    bmin[2] + key.2 as f64 * hz,
                ]);
                id
            });
            en[a] = nid;
        }
        elem_nodes.push(en);
    }

    let num_nodes = node_coords.len();
    let ndof = num_nodes * 3;

    // 4. Identify fixed (Dirichlet) nodes and area-weighted loaded (Neumann) face nodes
    let face_tol = (hx.max(hy).max(hz) * 0.65).max(0.5);
    let fixed_mask = if !config.fixed_face_ids.is_empty() {
        select_nodes_on_brep_faces(&node_coords, mesh, &config.fixed_face_ids, face_tol)
    } else {
        node_coords
            .iter()
            .map(|&p| side_matches(config.fixed_side, p, amin, amax, btol))
            .collect()
    };

    let mut fixed_dof = vec![false; ndof];
    let mut fixed_node_count = 0usize;
    for (nid, &is_fix) in fixed_mask.iter().enumerate() {
        if is_fix {
            fixed_dof[3 * nid] = true;
            fixed_dof[3 * nid + 1] = true;
            fixed_dof[3 * nid + 2] = true;
            fixed_node_count += 1;
        }
    }
    if fixed_node_count == 0 {
        return fail_fem(
            FemStatus::InvalidNoFixedNodes,
            "Voxel Hex8",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            "Abbruch: Keine Lagerknoten auf gewählter Fixierfläche gefunden.",
            warnings,
        );
    }
    if fixed_node_count < 3 {
        return fail_fem(
            FemStatus::InvalidInsufficientSupports,
            "Voxel Hex8",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            format!("Abbruch: Unzureichende Lagerung ({fixed_node_count} < 3 Lagerknoten)."),
            warnings,
        );
    }

    // Consistent area-weighted nodal load distribution (interior nodes get 4x, edge 2x, corner 1x)
    let load_mask = if !config.load_face_ids.is_empty() {
        select_nodes_on_brep_faces(&node_coords, mesh, &config.load_face_ids, face_tol)
    } else {
        node_coords
            .iter()
            .map(|&p| side_matches(config.load_side, p, amin, amax, btol))
            .collect()
    };
    let mut node_load_weight = vec![0.0_f64; num_nodes];
    let mut total_weight = 0.0_f64;
    for en in &elem_nodes {
        let mut face_nodes = [0usize; 4];
        let mut count = 0usize;
        for &nid in en {
            if !fixed_dof[3 * nid] && load_mask[nid] {
                if count < 4 {
                    face_nodes[count] = nid;
                }
                count += 1;
            }
        }
        if count == 4 {
            for &nid in &face_nodes {
                node_load_weight[nid] += 0.25;
                total_weight += 0.25;
            }
        }
    }
    if total_weight <= 1e-9 {
        // Fallback: load all non-fixed nodes strictly on the load boundary layer (never interior layers)
        for (nid, &ok) in load_mask.iter().enumerate() {
            if !fixed_dof[3 * nid] && ok {
                node_load_weight[nid] += 1.0;
                total_weight += 1.0;
            }
        }
    }

    if total_weight <= 1e-9 {
        return fail_fem(
            FemStatus::InvalidNoLoadNodes,
            "Voxel Hex8",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            "Abbruch: Keine freien Lastknoten auf der gewählten Lastfläche (Fixier- und Lastseite identisch?).",
            warnings,
        );
    }
    let mut rhs = vec![0.0_f64; ndof];
    let inv_w = 1.0 / total_weight;
    for (nid, &w) in node_load_weight.iter().enumerate() {
        if w > 0.0 {
            let s = w * inv_w;
            rhs[3 * nid] += config.force_n[0] * s;
            rhs[3 * nid + 1] += config.force_n[1] * s;
            rhs[3 * nid + 2] += config.force_n[2] * s;
        }
    }

    // 5. Compute single prototype H8 stiffness matrix and assemble sparse global K
    let dmat = elasticity_matrix(e_mpa, nu);
    let ke = hex8_stiffness(hx, hy, hz, &dmat);

    let mut rows: Vec<HashMap<usize, f64>> = vec![HashMap::new(); ndof];
    for en in &elem_nodes {
        let mut dofs = [0usize; 24];
        for a in 0..8 {
            dofs[3 * a] = 3 * en[a];
            dofs[3 * a + 1] = 3 * en[a] + 1;
            dofs[3 * a + 2] = 3 * en[a] + 2;
        }
        for i in 0..24 {
            let ri = dofs[i];
            if fixed_dof[ri] {
                continue;
            }
            for j in 0..24 {
                let cj = dofs[j];
                if fixed_dof[cj] {
                    continue;
                }
                let v = ke[i][j];
                if v.abs() > 1e-14 {
                    *rows[ri].entry(cj).or_insert(0.0) += v;
                }
            }
        }
    }

    // Convert sparse rows to compact CSR vectors & extract Jacobi preconditioner
    let mut csr_cols: Vec<Vec<(usize, f64)>> = Vec::with_capacity(ndof);
    let mut inv_diag = vec![1.0_f64; ndof];
    for i in 0..ndof {
        if fixed_dof[i] {
            csr_cols.push(vec![(i, 1.0)]);
            rhs[i] = 0.0;
            inv_diag[i] = 1.0;
        } else {
            let diag = rows[i].get(&i).copied().unwrap_or(1.0).max(1e-9);
            inv_diag[i] = 1.0 / diag;
            let mut entries: Vec<(usize, f64)> = rows[i].drain().collect();
            entries.sort_unstable_by_key(|&(c, _)| c);
            csr_cols.push(entries);
        }
    }

    // 6. Jacobi-Preconditioned Conjugate Gradient (PCG)
    let mut u = vec![0.0_f64; ndof];
    let mut r = rhs.clone();
    let mut z: Vec<f64> = (0..ndof).map(|i| r[i] * inv_diag[i]).collect();
    let mut p = z.clone();
    let mut rz_old: f64 = r.iter().zip(&z).map(|(a, b)| a * b).sum();
    let rhs_norm = rhs.iter().map(|v| v * v).sum::<f64>().sqrt();
    if rhs_norm < 1e-12 {
        return fail_fem(
            FemStatus::InvalidZeroForce,
            "Voxel Hex8",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            "Abbruch: Effektiver Lastvektor ist Null.",
            warnings,
        );
    }
    let mut ap = vec![0.0_f64; ndof];
    let max_iters = 2500;
    let mut iters = 0usize;
    let mut converged = false;

    for it in 1..=max_iters {
        iters = it;
        for i in 0..ndof {
            let mut sum = 0.0;
            for &(c, v) in &csr_cols[i] {
                sum += v * p[c];
            }
            ap[i] = sum;
        }
        let pap: f64 = p.iter().zip(&ap).map(|(a, b)| a * b).sum();
        if pap.abs() < 1e-24 {
            break;
        }
        let alpha = rz_old / pap;
        let mut r_norm2 = 0.0;
        for i in 0..ndof {
            u[i] += alpha * p[i];
            r[i] -= alpha * ap[i];
            r_norm2 += r[i] * r[i];
        }
        if r_norm2.sqrt() / rhs_norm < 1e-6 {
            converged = true;
            break;
        }
        let mut rz_new = 0.0;
        for i in 0..ndof {
            z[i] = r[i] * inv_diag[i];
            rz_new += r[i] * z[i];
        }
        let beta = rz_new / rz_old;
        for i in 0..ndof {
            p[i] = z[i] + beta * p[i];
        }
        rz_old = rz_new;
    }

    if !converged {
        return fail_fem(
            FemStatus::NotConverged,
            "Voxel Hex8",
            e_mpa,
            nu,
            sy_mpa,
            mesh.positions.len(),
            t0,
            format!("PCG-Solver nach {iters} Iterationen nicht konvergiert."),
            warnings,
        );
    }

    // 7. Compute Von-Mises stress at each element center and average onto nodes
    let b0 = b_matrix_hex8(0.0, 0.0, 0.0, hx, hy, hz);
    let mut db0 = [[0.0; 24]; 6];
    for r in 0..6 {
        for c in 0..24 {
            let mut s = 0.0;
            for k in 0..6 {
                s += dmat[r][k] * b0[k][c];
            }
            db0[r][c] = s;
        }
    }

    let mut node_sig_sum = vec![[0.0_f64; 6]; num_nodes];
    let mut node_sig_cnt = vec![0u32; num_nodes];

    for en in &elem_nodes {
        let mut ue = [0.0_f64; 24];
        for a in 0..8 {
            ue[3 * a] = u[3 * en[a]];
            ue[3 * a + 1] = u[3 * en[a] + 1];
            ue[3 * a + 2] = u[3 * en[a] + 2];
        }
        let mut sig = [0.0_f64; 6];
        for r in 0..6 {
            let mut s = 0.0;
            for c in 0..24 {
                s += db0[r][c] * ue[c];
            }
            sig[r] = s;
        }
        for &nid in en {
            for k in 0..6 {
                node_sig_sum[nid][k] += sig[k];
            }
            node_sig_cnt[nid] += 1;
        }
    }

    let node_vm: Vec<f64> = (0..num_nodes)
        .map(|i| {
            if node_sig_cnt[i] > 0 {
                let inv = 1.0 / node_sig_cnt[i] as f64;
                let avg = [
                    node_sig_sum[i][0] * inv,
                    node_sig_sum[i][1] * inv,
                    node_sig_sum[i][2] * inv,
                    node_sig_sum[i][3] * inv,
                    node_sig_sum[i][4] * inv,
                    node_sig_sum[i][5] * inv,
                ];
                von_mises_from_tensor(&avg)
            } else {
                0.0
            }
        })
        .collect();
    let max_vm = node_vm.iter().copied().fold(0.0_f64, f64::max);

    let mut max_disp = 0.0_f64;
    for nid in 0..num_nodes {
        let d = (u[3 * nid].powi(2) + u[3 * nid + 1].powi(2) + u[3 * nid + 2].powi(2)).sqrt();
        if d > max_disp {
            max_disp = d;
        }
    }

    // 8. Map nodal Von-Mises stress & displacement onto RenderMesh vertices (explicitly tracking fallback count)
    let mut vertex_von_mises_mpa = Vec::with_capacity(mesh.positions.len());
    let mut vertex_displacements = Vec::with_capacity(mesh.positions.len());
    let mut fallback_vertex_count = 0usize;
    for &[vx, vy, vz] in &mesh.positions {
        let gx = (((vx as f64 - bmin[0]) / hx).round() as isize).clamp(0, nx as isize) as usize;
        let gy = (((vy as f64 - bmin[1]) / hy).round() as isize).clamp(0, ny as isize) as usize;
        let gz = (((vz as f64 - bmin[2]) / hz).round() as isize).clamp(0, nz as isize) as usize;

        let chosen_nid = if let Some(&nid) = node_map.get(&(gx, gy, gz)) {
            nid
        } else {
            let mut found = None;
            'ring: for dx in -1isize..=1 {
                for dy in -1isize..=1 {
                    for dz in -1isize..=1 {
                        let kx = (gx as isize + dx).clamp(0, nx as isize) as usize;
                        let ky = (gy as isize + dy).clamp(0, ny as isize) as usize;
                        let kz = (gz as isize + dz).clamp(0, nz as isize) as usize;
                        if let Some(&nid) = node_map.get(&(kx, ky, kz)) {
                            found = Some(nid);
                            break 'ring;
                        }
                    }
                }
            }
            found.unwrap_or_else(|| {
                fallback_vertex_count += 1;
                let mut best = 0usize;
                let mut best_d2 = f64::INFINITY;
                for (nid, &nc) in node_coords.iter().enumerate() {
                    let d2 = (nc[0] - vx as f64).powi(2)
                        + (nc[1] - vy as f64).powi(2)
                        + (nc[2] - vz as f64).powi(2);
                    if d2 < best_d2 {
                        best_d2 = d2;
                        best = nid;
                    }
                }
                best
            })
        };

        vertex_von_mises_mpa.push(node_vm[chosen_nid] as f32);
        vertex_displacements.push([
            u[3 * chosen_nid] as f32,
            u[3 * chosen_nid + 1] as f32,
            u[3 * chosen_nid + 2] as f32,
        ]);
    }
    if fallback_vertex_count > 0 {
        warnings.push(format!(
            "{fallback_vertex_count} von {} CAD-Vertices via Nearest-Node-Fallback abgebildet (Voxel-Gitter).",
            mesh.positions.len()
        ));
    }

    let min_safety_factor = if max_vm > 1e-6 {
        (sy_mpa / max_vm).min(99.0)
    } else {
        0.0
    };

    // Compute global static support reactions R_fixed = sum(Ke * ue) at fixed DOFs
    let mut reaction_force_n = [0.0_f64; 3];
    for en in &elem_nodes {
        let mut ue = [0.0_f64; 24];
        for a in 0..8 {
            let nid = en[a];
            ue[3 * a] = u[3 * nid];
            ue[3 * a + 1] = u[3 * nid + 1];
            ue[3 * a + 2] = u[3 * nid + 2];
        }
        for a in 0..8 {
            let nid = en[a];
            if fixed_dof[3 * nid] {
                for d in 0..3 {
                    let row = 3 * a + d;
                    let mut fi = 0.0;
                    for col in 0..24 {
                        fi += ke[row][col] * ue[col];
                    }
                    reaction_force_n[d] += fi;
                }
            }
        }
    }
    let eq_err_abs = ((reaction_force_n[0] + config.force_n[0]).powi(2)
        + (reaction_force_n[1] + config.force_n[1]).powi(2)
        + (reaction_force_n[2] + config.force_n[2]).powi(2))
    .sqrt();
    let equilibrium_error_rel = eq_err_abs / f_mag.max(1e-12);

    FemResult {
        status: FemStatus::Valid,
        mesher_used: format!("Voxel Hex8 ({nx}x{ny}x{nz})"),
        num_elements: elems.len(),
        num_nodes,
        num_dofs: ndof,
        cg_iterations: iters,
        converged: true,
        youngs_modulus_mpa: e_mpa,
        poissons_ratio: nu,
        yield_strength_mpa: sy_mpa,
        max_displacement_mm: max_disp,
        max_von_mises_mpa: max_vm,
        min_safety_factor,
        reaction_force_n,
        equilibrium_error_rel,
        fallback_vertex_count,
        vertex_von_mises_mpa,
        vertex_displacements,
        elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
        errors: Vec::new(),
        warnings,
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MeshConvergencePoint {
    pub grid_resolution: usize,
    pub status: FemStatus,
    pub num_elements: usize,
    pub num_dofs: usize,
    pub max_displacement_mm: f64,
    pub max_von_mises_mpa: f64,
    pub min_safety_factor: f64,
    pub converged: bool,
    pub elapsed_ms: f64,
    pub errors: Vec<String>,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct MeshConvergenceTolerance {
    pub max_stress_delta_pct: f64,
    pub max_displacement_delta_pct: f64,
}

impl Default for MeshConvergenceTolerance {
    fn default() -> Self {
        Self {
            max_stress_delta_pct: 10.0,
            max_displacement_delta_pct: 5.0,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MeshConvergenceReport {
    pub levels: Vec<MeshConvergencePoint>,
    /// Strictly increasing, deduplicated refinement sequence actually evaluated.
    #[serde(default)]
    pub normalized_resolutions: Vec<usize>,
    pub stress_delta_pct: f64,
    pub displacement_delta_pct: f64,
    pub stress_tolerance_pct: f64,
    pub displacement_tolerance_pct: f64,
    pub stress_converged: bool,
    pub displacement_converged: bool,
    #[serde(default)]
    pub strictly_refined: bool,
    pub failed_levels: Vec<(usize, FemStatus, String)>,
    #[serde(default)]
    pub warnings: Vec<String>,
    pub mesh_converged: bool,
}

/// Runs a multi-level mesh refinement convergence study with default engineering tolerances
/// (requires >= 3 distinct strictly-increasing refinement levels; stress <= 10%, displacement <= 5%).
pub fn run_mesh_convergence(
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    base_cfg: &FemConfig,
    resolutions: &[usize],
) -> MeshConvergenceReport {
    run_mesh_convergence_with_tol(
        solid,
        mesh,
        mass_props,
        base_cfg,
        resolutions,
        MeshConvergenceTolerance::default(),
    )
}

/// Runs a multi-level mesh refinement convergence study with explicit stress & displacement tolerances.
/// Automatically normalizes (clamps, sorts, deduplicates) the resolution sequence and verifies that
/// element counts strictly increase across levels before declaring convergence.
pub fn run_mesh_convergence_with_tol(
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    base_cfg: &FemConfig,
    resolutions: &[usize],
    tol: MeshConvergenceTolerance,
) -> MeshConvergenceReport {
    let mut warnings = Vec::new();
    let clamped: Vec<usize> = resolutions.iter().map(|&r| r.clamp(4, 18)).collect();
    let mut normalized_resolutions = clamped.clone();
    normalized_resolutions.sort_unstable();
    normalized_resolutions.dedup();

    if normalized_resolutions != clamped {
        warnings.push(format!(
            "Verfeinerungsfolge normalisiert (sortiert & dedupliziert): {:?} -> {:?}",
            resolutions, normalized_resolutions
        ));
    }

    let mut levels = Vec::with_capacity(normalized_resolutions.len());
    let mut failed_levels = Vec::new();
    for &res in &normalized_resolutions {
        let mut cfg = base_cfg.clone();
        cfg.grid_resolution = res;
        let r = run_fem_analysis(solid, mesh, mass_props, &cfg);
        if r.status != FemStatus::Valid || !r.converged {
            failed_levels.push((res, r.status, r.errors.join("; ")));
        }
        levels.push(MeshConvergencePoint {
            grid_resolution: res,
            status: r.status,
            num_elements: r.num_elements,
            num_dofs: r.num_dofs,
            max_displacement_mm: r.max_displacement_mm,
            max_von_mises_mpa: r.max_von_mises_mpa,
            min_safety_factor: r.min_safety_factor,
            converged: r.status == FemStatus::Valid && r.converged,
            elapsed_ms: r.elapsed_ms,
            errors: r.errors,
        });
    }

    let has_enough_levels = levels.len() >= 3;
    let all_valid = failed_levels.is_empty() && levels.iter().all(|l| l.converged);
    let strictly_refined = has_enough_levels
        && levels.windows(2).all(|w| w[1].num_elements > w[0].num_elements);
    if has_enough_levels && all_valid && !strictly_refined {
        warnings.push("Elementanzahl stieg zwischen zwei Stufen nicht streng monoton an.".into());
    }

    let (stress_delta_pct, displacement_delta_pct) = if levels.len() >= 2 && all_valid {
        let prev = &levels[levels.len() - 2];
        let last = &levels[levels.len() - 1];
        let ds = if last.max_von_mises_mpa.abs() > 1e-6 {
            ((last.max_von_mises_mpa - prev.max_von_mises_mpa).abs() / last.max_von_mises_mpa) * 100.0
        } else {
            f64::INFINITY
        };
        let dd = if last.max_displacement_mm.abs() > 1e-9 {
            ((last.max_displacement_mm - prev.max_displacement_mm).abs() / last.max_displacement_mm)
                * 100.0
        } else {
            f64::INFINITY
        };
        (ds, dd)
    } else {
        (f64::NAN, f64::NAN)
    };

    let stress_converged = has_enough_levels
        && all_valid
        && strictly_refined
        && stress_delta_pct.is_finite()
        && stress_delta_pct <= tol.max_stress_delta_pct;
    let displacement_converged = has_enough_levels
        && all_valid
        && strictly_refined
        && displacement_delta_pct.is_finite()
        && displacement_delta_pct <= tol.max_displacement_delta_pct;
    let mesh_converged = stress_converged && displacement_converged;

    MeshConvergenceReport {
        levels,
        normalized_resolutions,
        stress_delta_pct,
        displacement_delta_pct,
        stress_tolerance_pct: tol.max_stress_delta_pct,
        displacement_tolerance_pct: tol.max_displacement_delta_pct,
        stress_converged,
        displacement_converged,
        strictly_refined,
        failed_levels,
        warnings,
        mesh_converged,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn uniaxial_compression_matches_hookes_law() {
        // 20 x 40 x 20 mm steel bar under -40,000 N axial load (A = 400 mm², sigma = 100 MPa)
        let bar = BrepSolid::make_box([20.0, 40.0, 20.0], [0.0, 0.0, 0.0]).unwrap();
        let mesh = bar.tessellate(0.5, 0.3);
        let mp = bar.mass_properties();
        let cfg = FemConfig {
            grid_resolution: 8,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [0.0, -40_000.0, 0.0],
            material: MaterialKind::AlloySteel42CrMo4,
            mesher: FemMesherKind::VoxelHex8,
            ..Default::default()
        };
        let res = run_fem_analysis(&bar, &mesh, &mp, &cfg);
        assert_eq!(res.status, FemStatus::Valid);
        assert!(res.converged, "PCG did not converge");
        assert!(res.num_elements > 40);
        // Expected axial stress ~100 MPa (with slight Poisson constraint at fixed base)
        assert!(
            res.max_von_mises_mpa > 85.0 && res.max_von_mises_mpa < 140.0,
            "unexpected Von-Mises stress: {} MPa",
            res.max_von_mises_mpa
        );
        // Expected axial shortening delta = F*L/(E*A) = 40000*40/(210000*400) = 0.01905 mm
        assert!(
            res.max_displacement_mm > 0.014 && res.max_displacement_mm < 0.024,
            "unexpected displacement: {} mm",
            res.max_displacement_mm
        );
        assert!(res.min_safety_factor > 4.0 && res.min_safety_factor < 8.5);
        assert_eq!(res.vertex_von_mises_mpa.len(), mesh.positions.len());
    }

    #[test]
    fn fem_fails_safely_on_zero_force_and_coincident_bc() {
        let bar = BrepSolid::make_box([20.0, 40.0, 20.0], [0.0, 0.0, 0.0]).unwrap();
        let mesh = bar.tessellate(0.5, 0.3);
        let mp = bar.mass_properties();

        // Zero force MUST fail safely, never report converged or SF=99
        let zero_cfg = FemConfig {
            force_n: [0.0, 0.0, 0.0],
            mesher: FemMesherKind::VoxelHex8,
            ..Default::default()
        };
        let r_zero = run_fem_analysis(&bar, &mesh, &mp, &zero_cfg);
        assert_eq!(r_zero.status, FemStatus::InvalidZeroForce);
        assert!(!r_zero.converged);
        assert_eq!(r_zero.min_safety_factor, 0.0);
        assert!(!r_zero.errors.is_empty());

        // Fixed side == Load side MUST fail safely (no free load nodes!)
        let same_cfg = FemConfig {
            grid_resolution: 8,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::BottomY,
            force_n: [0.0, -5000.0, 0.0],
            material: MaterialKind::AlloySteel42CrMo4,
            mesher: FemMesherKind::VoxelHex8,
            ..Default::default()
        };
        let r_same = run_fem_analysis(&bar, &mesh, &mp, &same_cfg);
        assert_eq!(r_same.status, FemStatus::InvalidNoLoadNodes);
        assert!(!r_same.converged);
        assert_eq!(r_same.min_safety_factor, 0.0);
        assert!(!r_same.errors.is_empty());
    }

    #[test]
    fn cantilever_beam_bending_benchmark_and_mesh_convergence() {
        let beam = BrepSolid::make_box([60.0, 12.0, 12.0], [0.0, 0.0, 0.0]).unwrap();
        let mesh = beam.tessellate(0.5, 0.3);
        let mp = beam.mass_properties();
        let cfg = FemConfig {
            grid_resolution: 8,
            fixed_side: BoundarySide::LeftX,
            load_side: BoundarySide::RightX,
            force_n: [0.0, -500.0, 0.0],
            material: MaterialKind::AlloySteel42CrMo4,
            mesher: FemMesherKind::VoxelHex8,
            ..Default::default()
        };
        let conv = run_mesh_convergence(&beam, &mesh, &mp, &cfg, &[6, 9, 12]);
        assert_eq!(conv.levels.len(), 3);
        assert!(conv.levels.iter().all(|l| l.converged));
        assert!(
            conv.levels[2].max_displacement_mm >= conv.levels[0].max_displacement_mm * 0.95,
            "expected refinement to relieve H8 bending stiffness: {:?}",
            conv.levels
        );
        let fine = &conv.levels[2];
        assert!(
            fine.max_displacement_mm > 0.04 && fine.max_displacement_mm < 0.14,
            "unexpected cantilever tip deflection: {} mm",
            fine.max_displacement_mm
        );
        assert!(
            fine.max_von_mises_mpa > 40.0 && fine.max_von_mises_mpa < 180.0,
            "unexpected cantilever root stress: {} MPa",
            fine.max_von_mises_mpa
        );
    }

    #[test]
    fn conformal_tet4_gmsh_solves_hooke_bar_when_available() {
        let require_gmsh = std::env::var("HAINBUCH_REQUIRE_GMSH").as_deref() == Ok("1");
        if find_gmsh_binary().is_none() {
            assert!(!require_gmsh, "HAINBUCH_REQUIRE_GMSH=1 set, but gmsh binary not found!");
            return;
        }
        let bar = BrepSolid::make_box([20.0, 40.0, 20.0], [0.0, 0.0, 0.0]).unwrap();
        let mesh = bar.tessellate(0.5, 0.3);
        let mp = bar.mass_properties();
        let cfg = FemConfig {
            grid_resolution: 8,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [0.0, -40_000.0, 0.0],
            material: MaterialKind::AlloySteel42CrMo4,
            mesher: FemMesherKind::ConformalTet4Gmsh,
            ..Default::default()
        };
        let res = run_fem_analysis(&bar, &mesh, &mp, &cfg);
        assert_eq!(res.status, FemStatus::Valid, "errors: {:?}", res.errors);
        assert!(res.converged);
        assert!(res.mesher_used.contains("Conformal Tet4"));
        assert!(res.num_elements > 50);
        assert!(
            res.max_displacement_mm > 0.012 && res.max_displacement_mm < 0.026,
            "unexpected Tet4 axial shortening: {} mm",
            res.max_displacement_mm
        );
    }

    #[test]
    fn conformal_tet4_gmsh_solves_hainbuch_flange() {
        let require_gmsh = std::env::var("HAINBUCH_REQUIRE_GMSH").as_deref() == Ok("1");
        if find_gmsh_binary().is_none() {
            assert!(!require_gmsh, "HAINBUCH_REQUIRE_GMSH=1 set, but gmsh binary not found!");
            return;
        }
        let doc = crate::PartDocument::sample_hainbuch_flange();
        let out = doc.rebuild(0.5);
        let solid = out.solid.expect("flange solid");
        let mesh = out.mesh;
        let mp = out.mass_props;
        let cfg = FemConfig {
            grid_resolution: 7,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [0.0, -15_000.0, 0.0],
            material: MaterialKind::AlloySteel42CrMo4,
            mesher: FemMesherKind::AutoConformalTet4,
            ..Default::default()
        };
        let res = run_fem_analysis(&solid, &mesh, &mp, &cfg);
        assert_eq!(res.status, FemStatus::Valid, "errors: {:?}", res.errors);
        assert!(res.converged);
        assert!(res.mesher_used.contains("Conformal Tet4"));
        assert!(res.num_elements > 100);
        assert!(res.max_von_mises_mpa > 0.5 && res.min_safety_factor > 1.0);
    }

    #[test]
    fn gmsh_small_and_large_parts_scale_without_panicking() {
        // Verify scale-invariant clmax never panics across 0.5 mm, 2 mm, 5 mm, and 100 mm
        for span in [0.5_f64, 2.0, 5.0, 100.0] {
            let cl = compute_gmsh_clmax([0.0; 3], [span, span, span], 8);
            assert!(cl.is_finite() && cl > 0.0 && cl < span, "bad clmax {cl} for span {span}");
        }
        let require_gmsh = std::env::var("HAINBUCH_REQUIRE_GMSH").as_deref() == Ok("1");
        if find_gmsh_binary().is_none() {
            assert!(!require_gmsh, "HAINBUCH_REQUIRE_GMSH=1 set, but gmsh binary not found!");
            return;
        }
        for &span in &[0.5_f64, 2.0, 5.0, 100.0] {
            let cube = BrepSolid::make_box([span, span, span], [0.0, 0.0, 0.0]).unwrap();
            let mesh = cube.tessellate((span * 0.05).max(0.01), 0.3);
            let mp = cube.mass_properties();
            let area = span * span;
            let force_n = -100.0 * area; // constant 100 MPa nominal axial pressure
            let cfg = FemConfig {
                grid_resolution: 6,
                fixed_side: BoundarySide::BottomY,
                load_side: BoundarySide::TopY,
                force_n: [0.0, force_n, 0.0],
                material: MaterialKind::AlloySteel42CrMo4,
                mesher: FemMesherKind::ConformalTet4Gmsh,
                ..Default::default()
            };
            let res = run_fem_analysis(&cube, &mesh, &mp, &cfg);
            assert_eq!(res.status, FemStatus::Valid, "failed for span={span}mm: {:?}", res.errors);
            assert!(res.converged && res.num_elements >= 5);
            let expected_u = 100.0 * span / 210_000.0;
            assert!(
                res.max_displacement_mm > expected_u * 0.55 && res.max_displacement_mm < expected_u * 1.45,
                "span={span}mm: expected u ~ {expected_u:.6} mm, got {:.6} mm",
                res.max_displacement_mm
            );
        }
    }

    #[test]
    fn tet4_constant_strain_patch_test_exact_to_machine_precision() {
        // Exact FEM Patch Test: subdivide a 10x10x10 mm cube into 5 conformal Tet4 elements
        // and prescribe exact uniaxial tension displacement field u = [eps*x, -nu*eps*y, -nu*eps*z].
        let e = 210_000.0_f64;
        let nu = 0.3_f64;
        let eps_x = 1e-3_f64; // analytical sigma_xx = E * eps_x = 210.0 MPa, all other stresses = 0
        let dmat = elasticity_matrix(e, nu);
        let l = 10.0_f64;
        let nodes: [[f64; 3]; 8] = [
            [0.0, 0.0, 0.0],
            [l, 0.0, 0.0],
            [l, l, 0.0],
            [0.0, l, 0.0],
            [0.0, 0.0, l],
            [l, 0.0, l],
            [l, l, l],
            [0.0, l, l],
        ];
        // Kuhn/5-tet exact conformal subdivision of cube (total volume = l^3 = 1000 mm^3)
        let tets: [[usize; 4]; 5] = [
            [0, 1, 3, 4],
            [1, 2, 3, 6],
            [1, 4, 5, 6],
            [3, 4, 6, 7],
            [1, 3, 4, 6],
        ];
        let u_exact: Vec<[f64; 3]> = nodes
            .iter()
            .map(|p| [eps_x * p[0], -nu * eps_x * p[1], -nu * eps_x * p[2]])
            .collect();

        let mut total_vol = 0.0;
        let mut net_force = [0.0_f64; 3];
        for tet in &tets {
            let pts = [nodes[tet[0]], nodes[tet[1]], nodes[tet[2]], nodes[tet[3]]];
            let (ke, bmat, vol) = tet4_stiffness_and_b(&pts, &dmat).expect("valid tet");
            total_vol += vol;
            let mut ue = [0.0_f64; 12];
            for a in 0..4 {
                ue[3 * a] = u_exact[tet[a]][0];
                ue[3 * a + 1] = u_exact[tet[a]][1];
                ue[3 * a + 2] = u_exact[tet[a]][2];
            }
            // Recover element strain & stress
            let mut eps = [0.0_f64; 6];
            for r in 0..6 {
                for c in 0..12 {
                    eps[r] += bmat[r][c] * ue[c];
                }
            }
            let mut sig = [0.0_f64; 6];
            for r in 0..6 {
                for k in 0..6 {
                    sig[r] += dmat[r][k] * eps[k];
                }
            }
            assert!((sig[0] - 210.0).abs() < 1e-6, "sigma_xx mismatch: {}", sig[0]);
            for k in 1..6 {
                assert!(sig[k].abs() < 1e-6, "non-zero stress component {k}: {}", sig[k]);
            }
            // Verify nodal internal force balance (sum of forces on every element = 0)
            for i in 0..12 {
                let mut fi = 0.0;
                for j in 0..12 {
                    fi += ke[i][j] * ue[j];
                }
                net_force[i % 3] += fi;
            }
        }
        assert!((total_vol - 1000.0).abs() < 1e-9);
        assert!(net_force[0].abs() < 1e-6 && net_force[1].abs() < 1e-6 && net_force[2].abs() < 1e-6);
    }

    #[test]
    fn mesh_convergence_rejects_single_level_and_failed_levels() {
        let bar = BrepSolid::make_box([20.0, 40.0, 20.0], [0.0, 0.0, 0.0]).unwrap();
        let mesh = bar.tessellate(0.5, 0.3);
        let mp = bar.mass_properties();
        let cfg = FemConfig {
            grid_resolution: 8,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [0.0, -40_000.0, 0.0],
            material: MaterialKind::AlloySteel42CrMo4,
            mesher: FemMesherKind::VoxelHex8,
            ..Default::default()
        };
        // Single resolution MUST NEVER report mesh_converged = true!
        let one = run_mesh_convergence(&bar, &mesh, &mp, &cfg, &[8]);
        assert!(!one.mesh_converged);
        assert!(!one.stress_converged);
        assert!(!one.displacement_converged);
        assert!(one.stress_delta_pct.is_nan());

        // Zero-force failure MUST report failed_levels explicitly
        let mut bad_cfg = cfg.clone();
        bad_cfg.force_n = [0.0, 0.0, 0.0];
        let failed = run_mesh_convergence(&bar, &mesh, &mp, &bad_cfg, &[6, 8, 10]);
        assert!(!failed.mesh_converged);
        assert_eq!(failed.failed_levels.len(), 3);
        assert_eq!(failed.failed_levels[0].1, FemStatus::InvalidZeroForce);

        // Unordered + duplicate resolutions [10, 6, 8, 8] MUST be normalized to [6, 8, 10] with warning
        let norm = run_mesh_convergence(&bar, &mesh, &mp, &cfg, &[10, 6, 8, 8]);
        assert_eq!(norm.normalized_resolutions, vec![6, 8, 10]);
        assert!(!norm.warnings.is_empty());
        assert!(norm.strictly_refined);

        // Duplicate single resolution [8, 8, 8] deduplicates to [8] -> MUST NOT report mesh_converged!
        let dup_only = run_mesh_convergence(&bar, &mesh, &mp, &cfg, &[8, 8, 8]);
        assert_eq!(dup_only.normalized_resolutions, vec![8]);
        assert!(!dup_only.mesh_converged);
    }

    #[test]
    fn tet4_distorted_elements_pure_shear_patch_and_global_equilibrium() {
        // 1. Distorted / sheared parallelepiped subdivided into 5 non-orthogonal Tet4 elements
        //    under exact pure shear displacement u = [gamma * y, 0, 0] -> exact tau_xy = G * gamma!
        let e = 210_000.0_f64;
        let nu = 0.3_f64;
        let g_shear = e / (2.0 * (1.0 + nu));
        let gamma = 2e-3_f64;
        let expected_tau_xy = g_shear * gamma;
        let dmat = elasticity_matrix(e, nu);

        // Intentionally skewed & stretched 3D parallelepiped
        let nodes: [[f64; 3]; 8] = [
            [0.0, 0.0, 0.0],
            [12.0, 1.5, 0.5],
            [15.0, 11.0, 2.0],
            [3.0, 9.5, 1.5],
            [1.0, 0.5, 8.0],
            [13.0, 2.0, 8.5],
            [16.0, 11.5, 10.0],
            [4.0, 10.0, 9.5],
        ];
        let tets: [[usize; 4]; 5] = [
            [0, 1, 3, 4],
            [1, 2, 3, 6],
            [1, 4, 5, 6],
            [3, 4, 6, 7],
            [1, 3, 4, 6],
        ];
        let u_shear: Vec<[f64; 3]> = nodes.iter().map(|p| [gamma * p[1], 0.0, 0.0]).collect();
        for tet in &tets {
            let pts = [nodes[tet[0]], nodes[tet[1]], nodes[tet[2]], nodes[tet[3]]];
            let (_ke, bmat, vol) = tet4_stiffness_and_b(&pts, &dmat).expect("valid distorted tet");
            assert!(vol > 1.0);
            let mut ue = [0.0_f64; 12];
            for a in 0..4 {
                ue[3 * a] = u_shear[tet[a]][0];
                ue[3 * a + 1] = u_shear[tet[a]][1];
                ue[3 * a + 2] = u_shear[tet[a]][2];
            }
            let mut eps = [0.0_f64; 6];
            for r in 0..6 {
                for c in 0..12 {
                    eps[r] += bmat[r][c] * ue[c];
                }
            }
            let mut sig = [0.0_f64; 6];
            for r in 0..6 {
                for k in 0..6 {
                    sig[r] += dmat[r][k] * eps[k];
                }
            }
            assert!((sig[3] - expected_tau_xy).abs() < 1e-6, "tau_xy mismatch: {} vs {}", sig[3], expected_tau_xy);
            for k in [0, 1, 2, 4, 5] {
                assert!(sig[k].abs() < 1e-6, "non-zero spurious stress component {k}: {}", sig[k]);
            }
        }

        // 2. Global static equilibrium (Newton's 3rd law: R_fixed + F_applied == 0) on BOTH Hex8 and Tet4!
        let bar = BrepSolid::make_box([20.0, 40.0, 20.0], [0.0, 0.0, 0.0]).unwrap();
        let mesh = bar.tessellate(0.5, 0.3);
        let mp = bar.mass_properties();
        let cfg_h8 = FemConfig {
            grid_resolution: 7,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [3000.0, -25_000.0, -1500.0],
            material: MaterialKind::AlloySteel42CrMo4,
            mesher: FemMesherKind::VoxelHex8,
            ..Default::default()
        };
        let r_h8 = run_fem_analysis(&bar, &mesh, &mp, &cfg_h8);
        assert_eq!(r_h8.status, FemStatus::Valid);
        assert!(
            r_h8.equilibrium_error_rel < 1e-4,
            "Hex8 static equilibrium error too high: {:.6} (R={:?})",
            r_h8.equilibrium_error_rel,
            r_h8.reaction_force_n
        );

        let require_gmsh = std::env::var("HAINBUCH_REQUIRE_GMSH").as_deref() == Ok("1");
        if find_gmsh_binary().is_some() {
            let mut cfg_t4 = cfg_h8;
            cfg_t4.mesher = FemMesherKind::ConformalTet4Gmsh;
            let r_t4 = run_fem_analysis(&bar, &mesh, &mp, &cfg_t4);
            assert_eq!(r_t4.status, FemStatus::Valid);
            assert!(
                r_t4.equilibrium_error_rel < 1e-4,
                "Tet4 static equilibrium error too high: {:.6} (R={:?})",
                r_t4.equilibrium_error_rel,
                r_t4.reaction_force_n
            );
        } else {
            assert!(!require_gmsh, "HAINBUCH_REQUIRE_GMSH=1 set, but gmsh binary not found!");
        }
    }

    #[test]
    fn fem_kirsch_stress_concentration_thin_wall_and_disconnected_body_benchmarks() {
        let require_gmsh = std::env::var("HAINBUCH_REQUIRE_GMSH").as_deref() == Ok("1");
        if find_gmsh_binary().is_none() {
            assert!(!require_gmsh, "HAINBUCH_REQUIRE_GMSH=1 set, but gmsh binary not found!");
            return;
        }

        // 1. STRESS CONCENTRATION BENCHMARK: 60 x 80 x 6 mm plate with central Ø16 mm through-hole
        //    under uniaxial tension (F = +36,000 N -> nominal gross stress = 36000 / (60*6) = 100 MPa;
        //    finite-width Peterson/Kirsch Kt ~ 2.4 -> peak stress >> 180 MPa around hole equator).
        let plate = BrepSolid::make_box([60.0, 80.0, 6.0], [-30.0, 0.0, -3.0]).unwrap();
        let hole = BrepSolid::extrude_circle(
            hainbuch_kernel::PlaneFrame::front(),
            [0.0, 40.0],
            8.0,
            20.0,
            true,
        )
        .unwrap();
        let holed_plate = plate.cut(&hole).unwrap();
        let mesh_p = holed_plate.tessellate(0.4, 0.25);
        let mp_p = holed_plate.mass_properties();
        let cfg_p = FemConfig {
            grid_resolution: 12,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [0.0, 36_000.0, 0.0],
            material: MaterialKind::AlloySteel42CrMo4,
            mesher: FemMesherKind::ConformalTet4Gmsh,
            ..Default::default()
        };
        let r_p = run_fem_analysis(&holed_plate, &mesh_p, &mp_p, &cfg_p);
        assert_eq!(r_p.status, FemStatus::Valid, "plate-with-hole errors: {:?}", r_p.errors);
        assert!(r_p.equilibrium_error_rel < 1e-4, "plate equilibrium error: {}", r_p.equilibrium_error_rel);
        let sigma_nom = 36_000.0 / (60.0 * 6.0); // 100 MPa
        assert!(
            r_p.max_von_mises_mpa > sigma_nom * 1.75,
            "expected stress concentration > 1.75x nominal ({sigma_nom} MPa), got {:.1} MPa",
            r_p.max_von_mises_mpa
        );

        // 2. THIN-WALLED HOLLOW STEEL SLEEVE (OD 50, ID 42 -> 4 mm wall, H=30 mm) axial compression
        let outer = BrepSolid::extrude_circle(hainbuch_kernel::PlaneFrame::top(), [0.0, 0.0], 25.0, 30.0, false).unwrap();
        let inner = BrepSolid::extrude_circle(hainbuch_kernel::PlaneFrame::top(), [0.0, 0.0], 21.0, 80.0, true).unwrap();
        let sleeve = outer.cut(&inner).unwrap();
        let mesh_s = sleeve.tessellate(0.4, 0.25);
        let mp_s = sleeve.mass_properties();
        let area_ring = std::f64::consts::PI * (25.0_f64.powi(2) - 21.0_f64.powi(2)); // 578.05 mm^2
        let force_y = -20_000.0_f64;
        let expected_u = (force_y.abs() * 30.0) / (210_000.0 * area_ring); // 0.00494 mm
        let cfg_s = FemConfig {
            grid_resolution: 10,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [0.0, force_y, 0.0],
            material: MaterialKind::AlloySteel42CrMo4,
            mesher: FemMesherKind::ConformalTet4Gmsh,
            ..Default::default()
        };
        let r_s = run_fem_analysis(&sleeve, &mesh_s, &mp_s, &cfg_s);
        assert_eq!(r_s.status, FemStatus::Valid, "thin sleeve errors: {:?}", r_s.errors);
        assert!(r_s.equilibrium_error_rel < 1e-4);
        assert!(
            r_s.max_displacement_mm > expected_u * 0.65 && r_s.max_displacement_mm < expected_u * 1.35,
            "thin-wall sleeve displacement: expected ~{expected_u:.5} mm, got {:.5} mm",
            r_s.max_displacement_mm
        );

        // 3. DISCONNECTED MULTI-BODY GEOMETRY: floating unanchored box MUST be filtered by Tet4 BFS
        //    without rigid-body singularity!
        let b1 = BrepSolid::make_box([20.0, 20.0, 20.0], [0.0, 0.0, 0.0]).unwrap();
        let b2 = BrepSolid::make_box([20.0, 20.0, 20.0], [60.0, 0.0, 0.0]).unwrap();
        let disconnected = b1.combine_compound(&b2).unwrap();
        let mesh_d = disconnected.tessellate(0.5, 0.3);
        let mp_d = disconnected.mass_properties();
        let cfg_d = FemConfig {
            grid_resolution: 7,
            fixed_side: BoundarySide::LeftX, // only anchors b1 (x=0), leaves b2 (x=60..80) floating!
            load_side: BoundarySide::TopY,
            force_n: [0.0, -5000.0, 0.0],
            material: MaterialKind::AlloySteel42CrMo4,
            mesher: FemMesherKind::ConformalTet4Gmsh,
            ..Default::default()
        };
        let r_d = run_fem_analysis(&disconnected, &mesh_d, &mp_d, &cfg_d);
        assert_eq!(r_d.status, FemStatus::Valid, "disconnected body should isolate anchored body: {:?}", r_d.errors);
        assert!(r_d.converged && r_d.equilibrium_error_rel < 1e-4);
        assert!(
            r_d.warnings.iter().any(|w| w.contains("unverbundene Tet4-Elemente")),
            "expected explicit warning about removed floating body elements: {:?}",
            r_d.warnings
        );

        // 4. TIMOSHENKO CANTILEVER BEAM CONVERGENCE ON CONFORMAL TET4
        let beam = BrepSolid::make_box([60.0, 12.0, 12.0], [0.0, 0.0, 0.0]).unwrap();
        let mesh_b = beam.tessellate(0.5, 0.3);
        let mp_b = beam.mass_properties();
        let cfg_b = FemConfig {
            grid_resolution: 8,
            fixed_side: BoundarySide::LeftX,
            load_side: BoundarySide::RightX,
            force_n: [0.0, -500.0, 0.0],
            material: MaterialKind::AlloySteel42CrMo4,
            mesher: FemMesherKind::ConformalTet4Gmsh,
            ..Default::default()
        };
        let conv_t4 = run_mesh_convergence(&beam, &mesh_b, &mp_b, &cfg_b, &[6, 9, 13]);
        assert!(conv_t4.failed_levels.is_empty());
        assert!(conv_t4.strictly_refined);
        // Refinement relieves linear-Tet4 bending stiffness monotonically toward analytical Timoshenko (~0.102 mm)
        assert!(
            conv_t4.levels[2].max_displacement_mm > conv_t4.levels[0].max_displacement_mm,
            "expected finer Tet4 cantilever mesh to relieve bending stiffness: {:?}",
            conv_t4.levels
        );
    }

    #[test]
    fn tet4_surface_load_only_counts_exterior_boundary_faces() {
        // Two tetrahedra sharing an interior triangular face [0, 1, 2] where ALL 5 nodes lie within
        // the load tolerance band (simulating a thin top boundary layer of slivers).
        // Exterior faces on the top plane z=0: ONLY face [0, 1, 3] and [1, 2, 3]? Let's construct an
        // exact 2-tet prism-like pair sharing interior triangle (0, 1, 2) of area 50 mm²:
        // Tet A = [0, 1, 2, 3], Tet B = [0, 1, 2, 4].
        // Shared face [0, 1, 2] has incidence count == 2 and MUST NOT be counted as an exterior face!
        let nodes = vec![
            [0.0, 0.0, 0.0],   // 0
            [10.0, 0.0, 0.0],  // 1
            [0.0, 10.0, 0.0],  // 2
            [0.0, 0.0, 0.05],  // 3 (very close to plane, all nodes marked as load nodes)
            [0.0, 0.0, -0.05], // 4 (on the opposite side of shared face [0,1,2])
        ];
        let tets = vec![[0, 1, 2, 3], [0, 1, 2, 4]];
        let ext = extract_exterior_tet4_faces(&tets);
        assert_eq!(
            ext.len(),
            6,
            "2 tetrahedra sharing 1 interior face must have exactly 6 exterior faces (not 8!)"
        );
        // Shared face [0, 1, 2] must NOT appear in exterior faces
        assert!(
            !ext.iter().any(|tri| {
                let mut k = *tri;
                k.sort_unstable();
                k == [0, 1, 2]
            }),
            "shared interior face [0,1,2] must never appear in exterior boundary faces"
        );

        // If ONLY nodes 0, 1, 2 are marked as load nodes, NO exterior face has all 3 vertices in {0,1,2},
        // so total exterior surface load weight MUST be 0.0 (whereas buggy double-counting added 2 * 50 = 100!)
        let only_interior_tri = vec![true, true, true, false, false];
        let (_w, total) = compute_tet4_exterior_load_weights(&tets, &nodes, &only_interior_tri);
        assert!(
            total.abs() < 1e-12,
            "interior shared face must contribute 0.0 exterior load weight, got {total}"
        );

        // On a 5-tet unit cube (10x10x10 mm), top face Y=10 has exact area 100.0 mm² (2 exterior triangles)
        let l = 10.0_f64;
        let cube_nodes = vec![
            [0.0, 0.0, 0.0],
            [l, 0.0, 0.0],
            [l, l, 0.0],
            [0.0, l, 0.0],
            [0.0, 0.0, l],
            [l, 0.0, l],
            [l, l, l],
            [0.0, l, l],
        ];
        let cube_tets = vec![
            [0, 1, 3, 4],
            [1, 2, 3, 6],
            [1, 4, 5, 6],
            [3, 4, 6, 7],
            [1, 3, 4, 6],
        ];
        let top_mask: Vec<bool> = cube_nodes.iter().map(|p| (p[1] - l).abs() < 1e-6).collect();
        let (_cw, cube_top_area) = compute_tet4_exterior_load_weights(&cube_tets, &cube_nodes, &top_mask);
        assert!(
            (cube_top_area - 100.0).abs() < 1e-6,
            "expected exact 100.0 mm² top exterior area on cube, got {cube_top_area}"
        );
    }

    #[test]
    fn tet10_cantilever_beam_matches_timoshenko_analytical_within_10_pct() {
        let require_gmsh = std::env::var("HAINBUCH_REQUIRE_GMSH").as_deref() == Ok("1");
        if find_gmsh_binary().is_none() {
            assert!(!require_gmsh, "HAINBUCH_REQUIRE_GMSH=1 set, but gmsh binary not found!");
            return;
        }
        // 60 x 12 x 12 mm 42CrMo4 steel cantilever beam, F = -500 N at free end (RightX), fixed at LeftX
        // Analytical Timoshenko tip deflection:
        //   delta_b = F * L^3 / (3 * E * I) = 500 * 60^3 / (3 * 210000 * 1728) = 0.099206 mm
        //   delta_s = F * L / (kappa * G * A) = 500 * 60 / (0.8497 * 80769.23 * 144) = 0.003036 mm
        //   delta_total = 0.102242 mm
        let l = 60.0_f64;
        let b = 12.0_f64;
        let h = 12.0_f64;
        let f_y = 500.0_f64;
        let e = MaterialKind::AlloySteel42CrMo4.youngs_modulus_mpa();
        let nu = MaterialKind::AlloySteel42CrMo4.poissons_ratio();
        let g = e / (2.0 * (1.0 + nu));
        let i_zz = b * h.powi(3) / 12.0;
        let area = b * h;
        let kappa = 10.0 * (1.0 + nu) / (12.0 + 11.0 * nu);
        let delta_timoshenko =
            (f_y * l.powi(3)) / (3.0 * e * i_zz) + (f_y * l) / (kappa * g * area);

        let beam = BrepSolid::make_box([l, h, b], [0.0, 0.0, 0.0]).unwrap();
        let mesh = beam.tessellate(0.5, 0.3);
        let mp = beam.mass_properties();

        // Select exact B-Rep face IDs for LeftX (-X normal) and RightX (+X normal) to test B-Rep Face BCs!
        let left_face_id = mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[0] < -0.95)
            .expect("LeftX B-Rep face")
            .id;
        let right_face_id = mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[0] > 0.95)
            .expect("RightX B-Rep face")
            .id;

        let cfg = FemConfig {
            grid_resolution: 8,
            fixed_side: BoundarySide::BottomY, // intentionally different to prove fixed_face_ids overrides!
            load_side: BoundarySide::TopY,
            fixed_face_ids: vec![left_face_id],
            load_face_ids: vec![right_face_id],
            force_n: [0.0, -f_y, 0.0],
            material: MaterialKind::AlloySteel42CrMo4,
            mesher: FemMesherKind::ConformalTet10Gmsh,
        };
        let res = run_fem_analysis(&beam, &mesh, &mp, &cfg);
        assert_eq!(res.status, FemStatus::Valid, "Tet10 cantilever failed: {:?}", res.errors);
        assert!(res.converged, "Tet10 PCG must converge");
        assert!(res.mesher_used.contains("Conformal Tet10"));
        assert!(
            res.equilibrium_error_rel < 1e-4,
            "Tet10 static equilibrium error too high: {:.6} (R={:?})",
            res.equilibrium_error_rel,
            res.reaction_force_n
        );
        let rel_err = (res.max_displacement_mm - delta_timoshenko).abs() / delta_timoshenko;
        assert!(
            rel_err < 0.10,
            "Tet10 cantilever deflection {:.5} mm differs from analytical Timoshenko {:.5} mm by {:.1}% (must be < 10%)",
            res.max_displacement_mm,
            delta_timoshenko,
            rel_err * 100.0
        );
        // Bending outer-fiber root stress sigma = M*c/I = (500*60)*6/1728 = 104.17 MPa (slightly higher at clamped corner)
        assert!(
            res.max_von_mises_mpa > 85.0 && res.max_von_mises_mpa < 220.0,
            "unexpected Tet10 cantilever root Von-Mises stress: {:.1} MPa",
            res.max_von_mises_mpa
        );
    }
}
