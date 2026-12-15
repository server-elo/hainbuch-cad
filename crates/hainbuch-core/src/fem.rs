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
    /// Requires conformal 3D tetrahedral meshing via Gmsh (fails safely if Gmsh is unavailable).
    ConformalTet4Gmsh,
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
    if vol < 1e-10 {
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
    let max_span = (bmax[0] - bmin[0])
        .max(bmax[1] - bmin[1])
        .max(bmax[2] - bmin[2])
        .max(1.0);
    let res = config.grid_resolution.clamp(4, 18) as f64;
    let clmax = (max_span / (res * 1.15)).clamp(1.5, max_span * 0.25);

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
        .arg(format!("{clmax:.3}"))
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
        ((amax[0] - amin[0]) * 0.025).max(0.25),
        ((amax[1] - amin[1]) * 0.025).max(0.25),
        ((amax[2] - amin[2]) * 0.025).max(0.25),
    ];

    let mut fixed_dof = vec![false; ndof];
    let mut fixed_node_count = 0usize;
    for (nid, &p) in node_coords.iter().enumerate() {
        if side_matches(config.fixed_side, p, amin, amax, btol) {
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

    let mut load_nodes = Vec::new();
    for (nid, &p) in node_coords.iter().enumerate() {
        if !fixed_dof[3 * nid] && side_matches(config.load_side, p, amin, amax, btol) {
            load_nodes.push(nid);
        }
    }
    if load_nodes.is_empty() {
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
    let share = 1.0 / load_nodes.len() as f64;
    for &nid in &load_nodes {
        rhs[3 * nid] += config.force_n[0] * share;
        rhs[3 * nid + 1] += config.force_n[1] * share;
        rhs[3 * nid + 2] += config.force_n[2] * share;
    }

    let dmat = elasticity_matrix(e_mpa, nu);
    let mut rows: Vec<HashMap<usize, f64>> = vec![HashMap::new(); ndof];
    let mut elem_b: Vec<Option<[[f64; 12]; 6]>> = Vec::with_capacity(tets.len());
    let mut valid_tets = 0usize;

    for tet in &tets {
        let pts = [
            node_coords[tet[0]],
            node_coords[tet[1]],
            node_coords[tet[2]],
            node_coords[tet[3]],
        ];
        if let Some((ke, bmat, _vol)) = tet4_stiffness_and_b(&pts, &dmat) {
            valid_tets += 1;
            elem_b.push(Some(bmat));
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
    let max_iters = 900;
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

    let mut node_vm_sum = vec![0.0_f64; num_nodes];
    let mut node_vm_cnt = vec![0u32; num_nodes];
    let mut max_vm = 0.0_f64;
    for (ti, tet) in tets.iter().enumerate() {
        let Some(bmat) = elem_b[ti] else { continue };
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
        let vm = (0.5
            * ((sig[0] - sig[1]).powi(2)
                + (sig[1] - sig[2]).powi(2)
                + (sig[2] - sig[0]).powi(2)
                + 6.0 * (sig[3].powi(2) + sig[4].powi(2) + sig[5].powi(2))))
        .sqrt();
        if vm > max_vm {
            max_vm = vm;
        }
        for &nid in tet {
            node_vm_sum[nid] += vm;
            node_vm_cnt[nid] += 1;
        }
    }
    let node_vm: Vec<f64> = (0..num_nodes)
        .map(|i| if node_vm_cnt[i] > 0 { node_vm_sum[i] / node_vm_cnt[i] as f64 } else { 0.0 })
        .collect();

    let mut max_disp = 0.0_f64;
    for nid in 0..num_nodes {
        let d = (u[3 * nid].powi(2) + u[3 * nid + 1].powi(2) + u[3 * nid + 2].powi(2)).sqrt();
        if d > max_disp {
            max_disp = d;
        }
    }

    // Spatial-hash mapping of Tet4 surface nodes to RenderMesh vertices
    let cell = clmax.max(1.0);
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
                0
            }
        };
        vertex_von_mises_mpa.push(node_vm[chosen] as f32);
        vertex_displacements.push([
            u[3 * chosen] as f32,
            u[3 * chosen + 1] as f32,
            u[3 * chosen + 2] as f32,
        ]);
    }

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
        fallback_vertex_count,
        vertex_von_mises_mpa,
        vertex_displacements,
        elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
        errors: Vec::new(),
        warnings,
    })
}

/// Runs a fail-safe 3D linear-elastic FEM simulation (Conformal Tet4 via Gmsh or Voxel Hex8).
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
    if config.fixed_side == config.load_side {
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
    for &[ix, iy, iz] in &raw_elems {
        let c = [
            bmin[0] + (ix as f64 + 0.5) * hx,
            bmin[1] + (iy as f64 + 0.5) * hy,
            bmin[2] + (iz as f64 + 0.5) * hz,
        ];
        if side_matches(config.fixed_side, c, amin, amax, [hx * 1.05, hy * 1.05, hz * 1.05]) {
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
    let mut fixed_dof = vec![false; ndof];
    let mut fixed_node_count = 0usize;
    for (nid, &p) in node_coords.iter().enumerate() {
        if side_matches(config.fixed_side, p, amin, amax, btol) {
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
    let mut node_load_weight = vec![0.0_f64; num_nodes];
    let mut total_weight = 0.0_f64;
    for en in &elem_nodes {
        let mut face_nodes = [0usize; 4];
        let mut count = 0usize;
        for &nid in en {
            if !fixed_dof[3 * nid] && side_matches(config.load_side, node_coords[nid], amin, amax, btol)
            {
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
        for (nid, &p) in node_coords.iter().enumerate() {
            if !fixed_dof[3 * nid] && side_matches(config.load_side, p, amin, amax, btol) {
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
    let max_iters = 600;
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

    let mut node_vm_sum = vec![0.0_f64; num_nodes];
    let mut node_vm_cnt = vec![0u32; num_nodes];
    let mut max_vm = 0.0_f64;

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
        let vm = (0.5
            * ((sig[0] - sig[1]).powi(2)
                + (sig[1] - sig[2]).powi(2)
                + (sig[2] - sig[0]).powi(2)
                + 6.0 * (sig[3].powi(2) + sig[4].powi(2) + sig[5].powi(2))))
        .sqrt();
        if vm > max_vm {
            max_vm = vm;
        }
        for &nid in en {
            node_vm_sum[nid] += vm;
            node_vm_cnt[nid] += 1;
        }
    }

    let node_vm: Vec<f64> = (0..num_nodes)
        .map(|i| {
            if node_vm_cnt[i] > 0 {
                node_vm_sum[i] / node_vm_cnt[i] as f64
            } else {
                0.0
            }
        })
        .collect();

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
    pub num_elements: usize,
    pub num_dofs: usize,
    pub max_displacement_mm: f64,
    pub max_von_mises_mpa: f64,
    pub min_safety_factor: f64,
    pub converged: bool,
    pub elapsed_ms: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MeshConvergenceReport {
    pub levels: Vec<MeshConvergencePoint>,
    pub stress_delta_pct: f64,
    pub displacement_delta_pct: f64,
    pub mesh_converged: bool,
}

/// Runs a multi-level mesh refinement convergence study (SOLIDWORKS Simulation Mesh Convergence).
pub fn run_mesh_convergence(
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    base_cfg: &FemConfig,
    resolutions: &[usize],
) -> MeshConvergenceReport {
    let mut levels = Vec::with_capacity(resolutions.len());
    for &res in resolutions {
        let mut cfg = base_cfg.clone();
        cfg.grid_resolution = res;
        let r = run_fem_analysis(solid, mesh, mass_props, &cfg);
        levels.push(MeshConvergencePoint {
            grid_resolution: res,
            num_elements: r.num_elements,
            num_dofs: r.num_dofs,
            max_displacement_mm: r.max_displacement_mm,
            max_von_mises_mpa: r.max_von_mises_mpa,
            min_safety_factor: r.min_safety_factor,
            converged: r.converged,
            elapsed_ms: r.elapsed_ms,
        });
    }
    let (stress_delta_pct, displacement_delta_pct) = if levels.len() >= 2 {
        let prev = &levels[levels.len() - 2];
        let last = &levels[levels.len() - 1];
        let ds = if last.max_von_mises_mpa.abs() > 1e-6 {
            ((last.max_von_mises_mpa - prev.max_von_mises_mpa).abs() / last.max_von_mises_mpa) * 100.0
        } else {
            0.0
        };
        let dd = if last.max_displacement_mm.abs() > 1e-9 {
            ((last.max_displacement_mm - prev.max_displacement_mm).abs() / last.max_displacement_mm)
                * 100.0
        } else {
            0.0
        };
        (ds, dd)
    } else {
        (0.0, 0.0)
    };
    let mesh_converged = levels.iter().all(|l| l.converged) && displacement_delta_pct < 25.0;
    MeshConvergenceReport {
        levels,
        stress_delta_pct,
        displacement_delta_pct,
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
        if find_gmsh_binary().is_none() {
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
        if find_gmsh_binary().is_none() {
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
        };
        let res = run_fem_analysis(&solid, &mesh, &mp, &cfg);
        assert_eq!(res.status, FemStatus::Valid, "errors: {:?}", res.errors);
        assert!(res.converged);
        assert!(res.mesher_used.contains("Conformal Tet4"));
        assert!(res.num_elements > 100);
        assert!(res.max_von_mises_mpa > 0.5 && res.min_safety_factor > 1.0);
    }
}
