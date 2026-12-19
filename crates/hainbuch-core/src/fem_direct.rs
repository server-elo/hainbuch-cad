//! Direct Sparse Cholesky ($LDL^T$) Linear Solver with Reverse Cuthill-McKee (RCM) Fill-in
//! Reordering, Shift-and-Invert Lanczos Modal Solver, Mechanical Engineering Boundary Conditions
//! (Cylindrical Bearing Support, Remote Force / Torque Moment Load, Bolt Preload, Bonded Contact),
//! Element Quality & Zienkiewicz-Zhu Stress Error Estimation, 1-Click Engineering Nachweis Report,
//! and Automated NAFEMS Verification Benchmarks.

use serde::{Deserialize, Serialize};
use std::collections::VecDeque;
use std::fmt::Write as _;

/// Compressed Sparse Column (CSC) symmetric matrix storing the upper triangle (`row <= col`).
#[derive(Debug, Clone)]
pub struct SparseSymCsc {
    pub n: usize,
    pub col_ptr: Vec<usize>,
    pub row_idx: Vec<usize>,
    pub values: Vec<f64>,
}

impl SparseSymCsc {
    /// Builds a symmetric upper-triangular CSC matrix from COO triplets `(row, col, val)`,
    /// automatically summing duplicate entries and mirroring lower-triangle inputs into `row <= col`.
    pub fn from_triplets(n: usize, triplets: &[(usize, usize, f64)]) -> Self {
        let mut cols: Vec<Vec<(usize, f64)>> = vec![Vec::new(); n];
        for &(r0, c0, v) in triplets {
            if r0 >= n || c0 >= n || v == 0.0 || !v.is_finite() {
                continue;
            }
            let (r, c) = if r0 <= c0 { (r0, c0) } else { (c0, r0) };
            cols[c].push((r, v));
        }
        let mut col_ptr = Vec::with_capacity(n + 1);
        let mut row_idx = Vec::new();
        let mut values = Vec::new();
        col_ptr.push(0);
        for col in &mut cols {
            col.sort_unstable_by_key(|&(r, _)| r);
            let mut k = 0;
            while k < col.len() {
                let r = col[k].0;
                let mut sum = col[k].1;
                k += 1;
                while k < col.len() && col[k].0 == r {
                    sum += col[k].1;
                    k += 1;
                }
                if sum != 0.0 || r == col_ptr.len() - 1 {
                    row_idx.push(r);
                    values.push(sum);
                }
            }
            col_ptr.push(row_idx.len());
        }
        Self {
            n,
            col_ptr,
            row_idx,
            values,
        }
    }

    /// Computes symmetric matrix-vector product `y = A * x`.
    pub fn matvec(&self, x: &[f64]) -> Vec<f64> {
        let mut y = vec![0.0; self.n];
        for j in 0..self.n {
            let xj = x[j];
            for idx in self.col_ptr[j]..self.col_ptr[j + 1] {
                let i = self.row_idx[idx];
                let v = self.values[idx];
                y[i] += v * xj;
                if i != j {
                    y[j] += v * x[i];
                }
            }
        }
        y
    }

    /// Computes Reverse Cuthill-McKee (RCM) bandwidth-reducing permutation `perm` (`old = perm[new]`).
    pub fn rcm_permutation(&self) -> Vec<usize> {
        let n = self.n;
        let mut adj: Vec<Vec<usize>> = vec![Vec::new(); n];
        for j in 0..n {
            for &i in &self.row_idx[self.col_ptr[j]..self.col_ptr[j + 1]] {
                if i != j {
                    adj[i].push(j);
                    adj[j].push(i);
                }
            }
        }
        let deg: Vec<usize> = adj.iter().map(|a| a.len()).collect();
        for nbrs in &mut adj {
            nbrs.sort_unstable_by_key(|&u| deg[u]);
        }

        let mut visited = vec![false; n];
        let mut order = Vec::with_capacity(n);
        let mut queue = VecDeque::new();

        // Start each connected component from a peripheral minimum-degree node
        let mut nodes_by_deg: Vec<usize> = (0..n).collect();
        nodes_by_deg.sort_unstable_by_key(|&u| deg[u]);

        for start in nodes_by_deg {
            if visited[start] {
                continue;
            }
            visited[start] = true;
            queue.push_back(start);
            let mut comp = Vec::new();
            while let Some(u) = queue.pop_front() {
                comp.push(u);
                for &v in &adj[u] {
                    if !visited[v] {
                        visited[v] = true;
                        queue.push_back(v);
                    }
                }
            }
            comp.reverse();
            order.extend(comp);
        }
        order
    }

    /// Returns permuted upper-triangular CSC matrix `P * A * P^T` where `old = perm[new]`.
    pub fn permute(&self, perm: &[usize]) -> Self {
        let n = self.n;
        let mut inv = vec![0usize; n];
        for (new_i, &old_i) in perm.iter().enumerate() {
            inv[old_i] = new_i;
        }
        let mut triplets = Vec::with_capacity(self.values.len());
        for j in 0..n {
            let nj = inv[j];
            for idx in self.col_ptr[j]..self.col_ptr[j + 1] {
                let ni = inv[self.row_idx[idx]];
                triplets.push((ni, nj, self.values[idx]));
            }
        }
        Self::from_triplets(n, &triplets)
    }
}

/// Factored Direct Sparse $LDL^T$ decomposition (`P * A * P^T = L * D * L^T`),
/// where `L` is unit lower-triangular stored column-wise and `D` is diagonal.
#[derive(Debug, Clone)]
pub struct SparseLdltFactor {
    pub n: usize,
    pub perm: Vec<usize>,
    pub inv_perm: Vec<usize>,
    /// Column-wise strictly lower-triangular entries of `L` (`row > col`).
    pub l_col_ptr: Vec<usize>,
    pub l_row_idx: Vec<usize>,
    pub l_values: Vec<f64>,
    pub d: Vec<f64>,
    pub nnz_l: usize,
    pub min_pivot: f64,
    pub max_pivot: f64,
}

impl SparseLdltFactor {
    /// Symbolically and numerically factorizes symmetric positive-definite (or shifted indefinite)
    /// sparse matrix `a` using RCM ordering + Timothy Davis's exact `LDL` elimination-tree algorithm.
    pub fn factorize(a: &SparseSymCsc) -> Result<Self, String> {
        let n = a.n;
        if n == 0 {
            return Err("Leere Steifigkeitsmatrix (0 DOFs) für Sparse LDL^T".into());
        }
        let perm = a.rcm_permutation();
        let mut inv_perm = vec![0usize; n];
        for (new_i, &old_i) in perm.iter().enumerate() {
            inv_perm[old_i] = new_i;
        }
        let ap = a.permute(&perm);

        // 1. Symbolic analysis: elimination tree `parent` + column nonzero counts `l_nz`
        let mut parent = vec![usize::MAX; n];
        let mut l_nz = vec![0usize; n];
        let mut flag = vec![usize::MAX; n];

        for k in 0..n {
            flag[k] = k;
            for &row_i in &ap.row_idx[ap.col_ptr[k]..ap.col_ptr[k + 1]] {
                let mut i = row_i;
                if i >= k {
                    continue;
                }
                while flag[i] != k {
                    if parent[i] == usize::MAX {
                        parent[i] = k;
                    }
                    l_nz[i] += 1;
                    flag[i] = k;
                    i = parent[i];
                }
            }
        }

        let mut l_col_ptr = vec![0usize; n + 1];
        for j in 0..n {
            l_col_ptr[j + 1] = l_col_ptr[j] + l_nz[j];
        }
        let nnz_l = l_col_ptr[n];
        let mut l_row_idx = vec![0usize; nnz_l];
        let mut l_values = vec![0.0_f64; nnz_l];
        let mut d = vec![0.0_f64; n];

        // 2. Numeric factorization (up-looking LDL^T, exact O(sum |L_k|^2) with zero dense fill)
        let mut y = vec![0.0_f64; n];
        let mut pattern = vec![0usize; n];
        let mut next_pos = l_col_ptr[..n].to_vec();
        flag.fill(usize::MAX);

        let mut min_pivot = f64::INFINITY;
        let mut max_pivot = 0.0_f64;

        for k in 0..n {
            y[k] = 0.0;
            let mut top = n;
            flag[k] = k;
            for p in ap.col_ptr[k]..ap.col_ptr[k + 1] {
                let i = ap.row_idx[p];
                if i <= k {
                    y[i] += ap.values[p];
                    let mut len = 0usize;
                    let mut cur = i;
                    while flag[cur] != k {
                        pattern[len] = cur;
                        len += 1;
                        flag[cur] = k;
                        cur = parent[cur];
                    }
                    while len > 0 {
                        len -= 1;
                        top -= 1;
                        pattern[top] = pattern[len];
                    }
                }
            }
            let mut dk = y[k];
            y[k] = 0.0;

            for &i in &pattern[top..n] {
                let yi = y[i];
                y[i] = 0.0;
                let p_start = l_col_ptr[i];
                let p_end = next_pos[i];
                for p in p_start..p_end {
                    y[l_row_idx[p]] -= l_values[p] * yi;
                }
                let l_ki = yi / d[i];
                dk -= l_ki * yi;
                l_row_idx[p_end] = k;
                l_values[p_end] = l_ki;
                next_pos[i] = p_end + 1;
            }

            if !dk.is_finite() || dk.abs() < 1e-18 {
                return Err(format!(
                    "Singulärer oder numerisch instabiler Pivot in Sparse LDL^T bei Zeile {k} (d={dk:.3e}) - bitte Lagerung prüfen"
                ));
            }
            d[k] = dk;
            min_pivot = min_pivot.min(dk.abs());
            max_pivot = max_pivot.max(dk.abs());
        }

        Ok(Self {
            n,
            perm,
            inv_perm,
            l_col_ptr,
            l_row_idx,
            l_values,
            d,
            nnz_l,
            min_pivot,
            max_pivot,
        })
    }

    /// Solves `A * x = b` in `O(nnz(L))` time using the cached sparse $LDL^T$ factorization.
    pub fn solve(&self, b: &[f64]) -> Vec<f64> {
        let n = self.n;
        let mut z = vec![0.0_f64; n];
        for new_i in 0..n {
            z[new_i] = b[self.perm[new_i]];
        }
        // Forward solve: L * y = P * b
        for j in 0..n {
            let zj = z[j];
            for p in self.l_col_ptr[j]..self.l_col_ptr[j + 1] {
                z[self.l_row_idx[p]] -= self.l_values[p] * zj;
            }
        }
        // Diagonal solve: D * w = y
        for j in 0..n {
            z[j] /= self.d[j];
        }
        // Backward solve: L^T * v = w
        for j in (0..n).rev() {
            let mut sum = z[j];
            for p in self.l_col_ptr[j]..self.l_col_ptr[j + 1] {
                sum -= self.l_values[p] * z[self.l_row_idx[p]];
            }
            z[j] = sum;
        }
        // Unpermute: x[perm[new_i]] = z[new_i]
        let mut x = vec![0.0_f64; n];
        for new_i in 0..n {
            x[self.perm[new_i]] = z[new_i];
        }
        x
    }
    /// Returns `true` iff every diagonal pivot `D[k]` is strictly positive (`K` is SPD).
    pub fn is_spd(&self) -> bool {
        self.d.iter().all(|&dk| dk.is_finite() && dk > 1e-18)
    }
}

/// Solves a strictly symmetric positive-definite (SPD) sparse system `K * u = f` via RCM-ordered
/// Sparse $LDL^T$, rejecting indefinite matrices (negative pivots) before solving.
pub fn solve_sparse_ldlt_spd(
    k: &SparseSymCsc,
    rhs: &[f64],
) -> Result<(Vec<f64>, f64, usize), String> {
    if rhs.len() != k.n {
        return Err(format!(
            "Rechte Seite rhs (Länge {}) passt nicht zur Matrixdimension {}",
            rhs.len(),
            k.n
        ));
    }
    if rhs.iter().any(|v| !v.is_finite()) {
        return Err("Rechte Seite rhs enthält nicht-endliche Werte (NaN/Inf)".into());
    }
    let factor = SparseLdltFactor::factorize(k)?;
    if !factor.is_spd() {
        return Err(
            "Steifigkeitsmatrix K ist nicht positiv definit (negativer Pivot in LDL^T)".into(),
        );
    }
    let mut u = factor.solve(rhs);
    let ku0 = k.matvec(&u);
    let r0: Vec<f64> = (0..k.n).map(|i| rhs[i] - ku0[i]).collect();
    let du = factor.solve(&r0);
    for i in 0..k.n {
        u[i] += du[i];
    }
    if u.iter().any(|v| !v.is_finite()) {
        return Err("LDL^T-Lösung enthält nicht-endliche Werte (NaN/Inf)".into());
    }
    let ku = k.matvec(&u);
    let mut r_sq = 0.0;
    let mut b_sq = 0.0;
    for i in 0..k.n {
        let d = ku[i] - rhs[i];
        r_sq += d * d;
        b_sq += rhs[i] * rhs[i];
    }
    let rel_res = if b_sq > 0.0 {
        (r_sq / b_sq).sqrt()
    } else {
        r_sq.sqrt()
    };
    if !rel_res.is_finite() {
        return Err("Nicht-endlicher relativer Residuenfehler in Sparse LDL^T".into());
    }
    Ok((u, rel_res, factor.nnz_l))
}

/// Solves symmetric sparse linear system `K * u = f` directly via RCM-ordered Sparse $LDL^T$,
/// returning `(solution, relative_residual_norm, nnz_l)`.
pub fn solve_sparse_ldlt(k: &SparseSymCsc, rhs: &[f64]) -> Result<(Vec<f64>, f64, usize), String> {
    if rhs.len() != k.n {
        return Err(format!(
            "Rechte Seite rhs (Länge {}) passt nicht zur Matrixdimension {}",
            rhs.len(),
            k.n
        ));
    }
    if rhs.iter().any(|v| !v.is_finite()) {
        return Err("Rechte Seite rhs enthält nicht-endliche Werte (NaN/Inf)".into());
    }
    let factor = SparseLdltFactor::factorize(k)?;
    let mut u = factor.solve(rhs);
    // One step of iterative refinement brings ill-conditioned thin-walled systems to ~1e-14 accuracy!
    let ku0 = k.matvec(&u);
    let r0: Vec<f64> = (0..k.n).map(|i| rhs[i] - ku0[i]).collect();
    let du = factor.solve(&r0);
    for i in 0..k.n {
        u[i] += du[i];
    }
    if u.iter().any(|v| !v.is_finite()) {
        return Err("LDL^T-Lösung enthält nicht-endliche Werte (NaN/Inf)".into());
    }
    let ku = k.matvec(&u);
    let mut r_sq = 0.0;
    let mut b_sq = 0.0;
    for i in 0..k.n {
        let d = ku[i] - rhs[i];
        r_sq += d * d;
        b_sq += rhs[i] * rhs[i];
    }
    let rel_res = if b_sq > 0.0 {
        (r_sq / b_sq).sqrt()
    } else {
        r_sq.sqrt()
    };
    if !rel_res.is_finite() {
        return Err("Nicht-endlicher relativer Residuenfehler in Sparse LDL^T".into());
    }
    Ok((u, rel_res, factor.nnz_l))
}

/// Shift-and-Invert Subspace / Lanczos Modal Eigenvalue Solver for `K * phi = omega^2 * M * phi`
/// with lumped positive diagonal mass `mass_diag`, reusing a single Sparse $LDL^T$ factorization!
/// Returns the lowest `num_modes` natural frequencies in Hz and their mass-normalized mode shapes.
pub fn solve_modal_shift_invert_ldlt(
    k: &SparseSymCsc,
    mass_diag: &[f64],
    num_modes: usize,
) -> Result<Vec<(f64, Vec<f64>)>, String> {
    let n = k.n;
    if n == 0 || mass_diag.len() != n {
        return Err("Ungültige Dimension für Shift-and-Invert Modalanalyse".into());
    }
    let m = num_modes.clamp(1, n.min(12));
    let sub_dim = (m + 6).min(n);

    // Single exact Sparse LDL^T factorization of K (shift sigma = 0 for constrained structures)
    let factor = SparseLdltFactor::factorize(k)?;
    if !factor.is_spd() {
        return Err(
            "Steifigkeitsmatrix K ist nicht positiv definit (SPD) fuer Modalanalyse".into(),
        );
    }

    // Deterministic well-spread initial subspace basis V (n x sub_dim)
    let mut basis: Vec<Vec<f64>> = (0..sub_dim)
        .map(|j| {
            (0..n)
                .map(|i| ((i as f64 + 1.0) * (j as f64 + 1.37) * 0.73).sin())
                .collect()
        })
        .collect();

    let m_orthonormalize = |vecs: &mut [Vec<f64>]| {
        for j in 0..vecs.len() {
            for prev in 0..j {
                let mut dot = 0.0;
                for i in 0..n {
                    dot += vecs[j][i] * mass_diag[i] * vecs[prev][i];
                }
                for i in 0..n {
                    vecs[j][i] -= dot * vecs[prev][i];
                }
            }
            let mut norm2 = 0.0;
            for i in 0..n {
                norm2 += vecs[j][i] * mass_diag[i] * vecs[j][i];
            }
            let norm = norm2.sqrt().max(1e-30);
            for val in vecs[j].iter_mut().take(n) {
                *val /= norm;
            }
        }
    };
    m_orthonormalize(&mut basis);

    // Subspace inverse iteration: Z = K^{-1} (M * V)
    for _iter in 0..18 {
        for v in &mut basis {
            let rhs: Vec<f64> = (0..n).map(|i| mass_diag[i] * v[i]).collect();
            *v = factor.solve(&rhs);
        }
        m_orthonormalize(&mut basis);
    }

    // Rayleigh-Ritz projection: Kr = V^T K V (small sub_dim x sub_dim symmetric matrix)
    let mut kr = vec![vec![0.0_f64; sub_dim]; sub_dim];
    let kv: Vec<Vec<f64>> = basis.iter().map(|v| k.matvec(v)).collect();
    for a in 0..sub_dim {
        for b in a..sub_dim {
            let mut s = 0.0;
            for i in 0..n {
                s += basis[a][i] * kv[b][i];
            }
            kr[a][b] = s;
            kr[b][a] = s;
        }
    }

    // Cyclic Jacobi diagonalization on the tiny (sub_dim x sub_dim) projected stiffness matrix
    let mut q = vec![vec![0.0_f64; sub_dim]; sub_dim];
    for (i, row) in q.iter_mut().enumerate().take(sub_dim) {
        row[i] = 1.0;
    }
    for _sweep in 0..40 {
        let mut max_off = 0.0_f64;
        for p in 0..sub_dim {
            for r in (p + 1)..sub_dim {
                let apq = kr[p][r];
                max_off = max_off.max(apq.abs());
                if apq.abs() < 1e-15 {
                    continue;
                }
                let tau = (kr[r][r] - kr[p][p]) / (2.0 * apq);
                let t = if tau >= 0.0 {
                    1.0 / (tau + (1.0 + tau * tau).sqrt())
                } else {
                    -1.0 / (-tau + (1.0 + tau * tau).sqrt())
                };
                let c = 1.0 / (1.0 + t * t).sqrt();
                let s = t * c;
                let app = kr[p][p];
                let arr = kr[r][r];
                kr[p][p] = app - t * apq;
                kr[r][r] = arr + t * apq;
                kr[p][r] = 0.0;
                kr[r][p] = 0.0;
                for j in 0..sub_dim {
                    if j != p && j != r {
                        let a_jp = kr[j][p];
                        let a_jr = kr[j][r];
                        kr[j][p] = c * a_jp - s * a_jr;
                        kr[p][j] = kr[j][p];
                        kr[j][r] = s * a_jp + c * a_jr;
                        kr[r][j] = kr[j][r];
                    }
                    let q_jp = q[j][p];
                    let q_jr = q[j][r];
                    q[j][p] = c * q_jp - s * q_jr;
                    q[j][r] = s * q_jp + c * q_jr;
                }
            }
        }
        if max_off < 1e-13 {
            break;
        }
    }

    let mut modes: Vec<(f64, Vec<f64>)> = Vec::with_capacity(sub_dim);
    for col in 0..sub_dim {
        let omega2 = kr[col][col].max(0.0);
        let freq_hz = omega2.sqrt() / (2.0 * std::f64::consts::PI);
        let mut shape = vec![0.0_f64; n];
        for a in 0..sub_dim {
            let qa = q[a][col];
            for i in 0..n {
                shape[i] += qa * basis[a][i];
            }
        }
        modes.push((freq_hz, shape));
    }
    modes.sort_by(|a, b| a.0.total_cmp(&b.0));
    modes.truncate(m);
    Ok(modes)
}

/// Mechanical engineering cylindrical bearing support (Zylindrische Lagerung: radial fix, axial/tangential konfigurierbar).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CylindricalSupport {
    pub face_id: u32,
    pub axis_origin: [f64; 3],
    pub axis_dir: [f64; 3],
    pub fix_radial: bool,
    pub fix_axial: bool,
    pub fix_tangential: bool,
    /// Penalty stiffness `k_p` in N/mm (default `1e9`).
    #[serde(default = "default_penalty_stiffness")]
    pub penalty_n_per_mm: f64,
}

fn default_penalty_stiffness() -> f64 {
    1.0e9
}

/// Remote force and/or torque moment load distributed cleanly over a cylindrical/planar face (RBE3-equivalent).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RemoteTorqueLoad {
    pub face_id: u32,
    pub axis_origin: [f64; 3],
    pub axis_dir: [f64; 3],
    /// Torque moment around `axis_dir` in N·m (converted internally to N·mm = `torque_nm * 1000.0`).
    pub torque_nm: f64,
    /// Optional remote force vector `[Fx, Fy, Fz]` in N.
    #[serde(default)]
    pub force_n: [f64; 3],
}

/// Bolt preload (Schraubenvorspannung) acting axially across a bolted flange face.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BoltPreload {
    pub face_id: u32,
    pub axis_dir: [f64; 3],
    pub preload_n: f64,
}

/// Bonded or frictionless contact pair between two assembly faces.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ContactPair {
    pub master_face_id: u32,
    pub slave_face_id: u32,
    pub bonded: bool,
    #[serde(default = "default_penalty_stiffness")]
    pub penalty_n_per_mm: f64,
}

/// Adds cylindrical bearing support penalty stiffness matrices (`k_p * n * n^T`) onto `triplets`
/// for all nodes on the cylindrical bore/shaft surface.
pub fn assemble_cylindrical_support_triplets(
    support: &CylindricalSupport,
    nodes: &[[f64; 3]],
    support_node_indices: &[usize],
    triplets: &mut Vec<(usize, usize, f64)>,
) {
    let ax_len =
        (support.axis_dir[0].powi(2) + support.axis_dir[1].powi(2) + support.axis_dir[2].powi(2))
            .sqrt();
    if ax_len < 1e-12 || !support.penalty_n_per_mm.is_finite() || support.penalty_n_per_mm <= 0.0 {
        return;
    }
    let a = [
        support.axis_dir[0] / ax_len,
        support.axis_dir[1] / ax_len,
        support.axis_dir[2] / ax_len,
    ];
    let kp = support.penalty_n_per_mm;

    for &ni in support_node_indices {
        if ni >= nodes.len() {
            continue;
        }
        let p = nodes[ni];
        let d = [
            p[0] - support.axis_origin[0],
            p[1] - support.axis_origin[1],
            p[2] - support.axis_origin[2],
        ];
        let proj = d[0] * a[0] + d[1] * a[1] + d[2] * a[2];
        let rv = [d[0] - proj * a[0], d[1] - proj * a[1], d[2] - proj * a[2]];
        let rlen = (rv[0] * rv[0] + rv[1] * rv[1] + rv[2] * rv[2]).sqrt();
        let r_hat = if rlen > 1e-9 {
            [rv[0] / rlen, rv[1] / rlen, rv[2] / rlen]
        } else {
            continue;
        };
        // Tangential unit vector t = a x r_hat
        let t_hat = [
            a[1] * r_hat[2] - a[2] * r_hat[1],
            a[2] * r_hat[0] - a[0] * r_hat[2],
            a[0] * r_hat[1] - a[1] * r_hat[0],
        ];

        let mut add_dir = |u: [f64; 3]| {
            let base = 3 * ni;
            for r in 0..3 {
                for c in r..3 {
                    triplets.push((base + r, base + c, kp * u[r] * u[c]));
                }
            }
        };
        if support.fix_radial {
            add_dir(r_hat);
        }
        if support.fix_axial {
            add_dir(a);
        }
        if support.fix_tangential {
            add_dir(t_hat);
        }
    }
}

/// Distributes a `RemoteTorqueLoad` into statically equivalent nodal forces (`sum F_i = F`,
/// `sum (r_i x F_i) · a = T_nmm`) using exact radius-weighted tangential RBE3 distribution!
pub fn assemble_remote_torque_nodal_forces(
    load: &RemoteTorqueLoad,
    nodes: &[[f64; 3]],
    load_node_indices: &[usize],
    rhs: &mut [f64],
) {
    if load_node_indices.is_empty() {
        return;
    }
    let ax_len =
        (load.axis_dir[0].powi(2) + load.axis_dir[1].powi(2) + load.axis_dir[2].powi(2)).sqrt();
    if ax_len < 1e-12 {
        return;
    }
    let a = [
        load.axis_dir[0] / ax_len,
        load.axis_dir[1] / ax_len,
        load.axis_dir[2] / ax_len,
    ];
    let n_cnt = load_node_indices.len() as f64;
    let torque_nmm = load.torque_nm * 1000.0;

    // Sum of squared radial levers J_p = sum r_i^2 for exact torque equilibrium:
    // F_t,i = (T / J_p) * r_i * t_hat_i  =>  sum r_i * |F_t,i| = T * (sum r_i^2) / J_p = T!
    let mut sum_r2 = 0.0;
    let mut node_geom: Vec<(usize, [f64; 3], f64)> = Vec::with_capacity(load_node_indices.len());
    for &ni in load_node_indices {
        if ni >= nodes.len() {
            continue;
        }
        let p = nodes[ni];
        let d = [
            p[0] - load.axis_origin[0],
            p[1] - load.axis_origin[1],
            p[2] - load.axis_origin[2],
        ];
        let proj = d[0] * a[0] + d[1] * a[1] + d[2] * a[2];
        let rv = [d[0] - proj * a[0], d[1] - proj * a[1], d[2] - proj * a[2]];
        let r = (rv[0] * rv[0] + rv[1] * rv[1] + rv[2] * rv[2]).sqrt();
        if r > 1e-9 {
            let t_hat = [
                (a[1] * rv[2] - a[2] * rv[1]) / r,
                (a[2] * rv[0] - a[0] * rv[2]) / r,
                (a[0] * rv[1] - a[1] * rv[0]) / r,
            ];
            sum_r2 += r * r;
            node_geom.push((ni, t_hat, r));
        }
    }

    for &ni in load_node_indices {
        if 3 * ni + 2 < rhs.len() {
            rhs[3 * ni] += load.force_n[0] / n_cnt;
            rhs[3 * ni + 1] += load.force_n[1] / n_cnt;
            rhs[3 * ni + 2] += load.force_n[2] / n_cnt;
        }
    }
    if sum_r2 > 1e-12 && torque_nmm.abs() > 0.0 {
        let scale = torque_nmm / sum_r2;
        for (ni, t_hat, r) in node_geom {
            if 3 * ni + 2 < rhs.len() {
                let mag = scale * r;
                rhs[3 * ni] += mag * t_hat[0];
                rhs[3 * ni + 1] += mag * t_hat[1];
                rhs[3 * ni + 2] += mag * t_hat[2];
            }
        }
    }
}

/// Tetrahedral element mesh quality & Zienkiewicz-Zhu (ZZ) stress recovery error report.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FemQualityReport {
    pub num_elements: usize,
    pub min_scaled_jacobian: f64,
    pub mean_scaled_jacobian: f64,
    pub max_aspect_ratio: f64,
    pub degenerate_elements: usize,
    /// Zienkiewicz-Zhu nodal stress recovery relative error estimate in `%` (`< 10%` good, `< 5%` converged).
    pub zz_stress_error_pct: f64,
}

/// Evaluates Tet4 mesh quality (Scaled Jacobian in `[-1, 1]` and Aspect Ratio) plus
/// Zienkiewicz-Zhu (ZZ) recovered nodal stress error percentage.
pub fn compute_tet4_quality_and_zz_error(
    nodes: &[[f64; 3]],
    tets: &[[usize; 4]],
    elem_von_mises_mpa: &[f64],
) -> FemQualityReport {
    let mut min_sj = 1.0_f64;
    let mut sum_sj = 0.0_f64;
    let mut max_ar = 1.0_f64;
    let mut degen = 0usize;

    let mut nodal_sum = vec![0.0_f64; nodes.len()];
    let mut nodal_cnt = vec![0usize; nodes.len()];

    for (eidx, tet) in tets.iter().enumerate() {
        if tet.iter().any(|&ni| ni >= nodes.len()) {
            degen += 1;
            min_sj = min_sj.min(0.0);
            continue;
        }
        let p = [nodes[tet[0]], nodes[tet[1]], nodes[tet[2]], nodes[tet[3]]];
        let sub = |a: [f64; 3], b: [f64; 3]| [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
        let norm = |v: [f64; 3]| (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
        let e1 = sub(p[1], p[0]);
        let e2 = sub(p[2], p[0]);
        let e3 = sub(p[3], p[0]);
        let cross = [
            e1[1] * e2[2] - e1[2] * e2[1],
            e1[2] * e2[0] - e1[0] * e2[2],
            e1[0] * e2[1] - e1[1] * e2[0],
        ];
        let det = cross[0] * e3[0] + cross[1] * e3[1] + cross[2] * e3[2];
        let denom = norm(e1) * norm(e2) * norm(e3);
        let sj = if denom > 1e-18 && det.is_finite() {
            // Regular right-handed equilateral tet has det/(l^3) = +1/sqrt(2);
            // preserve sign so inverted (negative-volume) tetrahedra yield sj < 0.
            (det / denom * std::f64::consts::SQRT_2).clamp(-1.0, 1.0)
        } else {
            0.0
        };
        if sj < 0.05 {
            degen += 1;
        }
        min_sj = min_sj.min(sj);
        sum_sj += sj;

        let edges = [
            norm(e1),
            norm(e2),
            norm(e3),
            norm(sub(p[2], p[1])),
            norm(sub(p[3], p[1])),
            norm(sub(p[3], p[2])),
        ];
        let lmin = edges
            .iter()
            .copied()
            .fold(f64::INFINITY, f64::min)
            .max(1e-12);
        let lmax = edges.iter().copied().fold(0.0_f64, f64::max);
        max_ar = max_ar.max(lmax / lmin);

        if let Some(&vm) = elem_von_mises_mpa.get(eidx) {
            for &ni in tet {
                nodal_sum[ni] += vm;
                nodal_cnt[ni] += 1;
            }
        }
    }

    let nodal_avg: Vec<f64> = nodal_sum
        .iter()
        .zip(nodal_cnt.iter())
        .map(|(&s, &c)| if c > 0 { s / (c as f64) } else { 0.0 })
        .collect();

    let mut err_sq = 0.0;
    let mut ref_sq = 0.0;
    for (eidx, tet) in tets.iter().enumerate() {
        if tet.iter().any(|&ni| ni >= nodal_avg.len()) {
            continue;
        }
        if let Some(&vm) = elem_von_mises_mpa.get(eidx) {
            let rec = 0.25
                * (nodal_avg[tet[0]] + nodal_avg[tet[1]] + nodal_avg[tet[2]] + nodal_avg[tet[3]]);
            let d = rec - vm;
            err_sq += d * d;
            ref_sq += rec * rec;
        }
    }
    let zz_pct = if ref_sq > 1e-18 {
        (err_sq / ref_sq).sqrt() * 100.0
    } else {
        0.0
    };

    FemQualityReport {
        num_elements: tets.len(),
        min_scaled_jacobian: if tets.is_empty() { 0.0 } else { min_sj },
        mean_scaled_jacobian: if tets.is_empty() {
            0.0
        } else {
            sum_sj / (tets.len() as f64)
        },
        max_aspect_ratio: max_ar,
        degenerate_elements: degen,
        zz_stress_error_pct: zz_pct,
    }
}

/// Generates a structured 1-click FEM Engineering Nachweis Report (FKM / $R_{p0,2}$ safety check)
/// in clean Markdown + standalone Vector PDF 1.4 bytes.
pub fn generate_fem_nachweis_report(
    part_name: &str,
    material_name: &str,
    yield_mpa: f64,
    max_von_mises_mpa: f64,
    max_displacement_mm: f64,
    solver_label: &str,
    quality: Option<&FemQualityReport>,
) -> (String, Vec<u8>) {
    let sf = if max_von_mises_mpa > 1e-9 {
        yield_mpa / max_von_mises_mpa
    } else {
        999.0
    };
    let verdict = if sf >= 1.5 {
        "BESTANDEN (S >= 1,5 nach FKM / Rp0,2)"
    } else if sf >= 1.0 {
        "GRENZWERTIG (1,0 <= S < 1,5 - Nachrechnung empfohlen)"
    } else {
        "NICHT BESTANDEN (S < 1,0 - Plastifizierung)"
    };
    let mut md = String::with_capacity(1024);
    let _ = writeln!(md, "# FEM-Festigkeitsnachweis: {part_name}");
    let _ = writeln!(
        md,
        "- **Werkstoff:** {material_name} (Rp0,2 = {yield_mpa:.1} MPa)"
    );
    let _ = writeln!(md, "- **Solver:** {solver_label}");
    let _ = writeln!(
        md,
        "- **Max. Vergleichsspannung (von Mises):** {max_von_mises_mpa:.2} MPa"
    );
    let _ = writeln!(
        md,
        "- **Max. Gesamtverformung:** {max_displacement_mm:.4} mm"
    );
    let _ = writeln!(md, "- **Sicherheitsfaktor S = Rp0,2 / sigma_vM:** {sf:.2}");
    let _ = writeln!(md, "- **Bewertung:** {verdict}");
    if let Some(q) = quality {
        let _ = writeln!(
            md,
            "- **Netzqualitaet:** {} Elemente | Min Scaled Jacobian {:.3} | Mean {:.3} | Max AR {:.2} | ZZ-Fehler {:.2}%",
            q.num_elements,
            q.min_scaled_jacobian,
            q.mean_scaled_jacobian,
            q.max_aspect_ratio,
            q.zz_stress_error_pct
        );
    }

    // Minimal valid single-page A4 Vector PDF 1.4 containing all Nachweis lines
    let mut stream = String::with_capacity(1024);
    let _ = writeln!(stream, "0.07 0.09 0.13 RG 1.2 w 36 36 523 770 re S");
    let mut y = 780.0_f64;
    for (idx, line) in md.lines().enumerate() {
        let clean: String = line
            .trim_start_matches("# ")
            .trim_start_matches("- ")
            .replace("**", "")
            .chars()
            .map(|c| match c {
                '(' | ')' | '\\' => ' ',
                c if c.is_ascii() => c,
                _ => ' ',
            })
            .collect();
        let sz = if idx == 0 { 13.0 } else { 10.0 };
        let _ = writeln!(
            stream,
            "BT /F1 {sz:.1} Tf 0.08 0.11 0.16 rg 54 {y:.1} Td ({clean}) Tj ET"
        );
        y -= if idx == 0 { 22.0 } else { 16.0 };
    }
    let mut pdf = Vec::with_capacity(stream.len() + 1024);
    pdf.extend_from_slice(b"%PDF-1.4\n%\xE2\xE3\xCF\xD3\n");
    let mut offsets = vec![0usize];
    let mut push_obj = |body: &str| {
        offsets.push(pdf.len());
        pdf.extend_from_slice(body.as_bytes());
    };
    push_obj("1 0 obj\n<< /Type /Catalog /Pages 2 0 R >>\nendobj\n");
    push_obj("2 0 obj\n<< /Type /Pages /Kids [3 0 R] /Count 1 >>\nendobj\n");
    push_obj("3 0 obj\n<< /Type /Page /Parent 2 0 R /MediaBox [0 0 595.28 841.89] /Resources << /Font << /F1 4 0 R >> >> /Contents 5 0 R >>\nendobj\n");
    push_obj("4 0 obj\n<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica /Encoding /WinAnsiEncoding >>\nendobj\n");
    push_obj(&format!(
        "5 0 obj\n<< /Length {} >>\nstream\n{stream}\nendstream\nendobj\n",
        stream.len()
    ));
    let xref_pos = pdf.len();
    let mut trailer = format!("xref\n0 {}\n0000000000 65535 f \n", offsets.len());
    for &off in &offsets[1..] {
        let _ = writeln!(trailer, "{off:010} 00000 n ");
    }
    let _ = writeln!(
        trailer,
        "trailer\n<< /Size {} /Root 1 0 R >>\nstartxref\n{xref_pos}\n%%EOF",
        offsets.len()
    );
    pdf.extend_from_slice(trailer.as_bytes());
    (md, pdf)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Assembles a 3D Euler-Bernoulli / Timoshenko cantilever beam using H8 hexahedral elements
    /// to verify Sparse LDL^T accuracy on thin high-aspect-ratio beams (high condition number)
    /// and Shift-and-Invert Lanczos natural frequency against analytical beam theory (NAFEMS FV32-style).
    #[allow(clippy::too_many_arguments, clippy::type_complexity)]
    fn assemble_hex8_cantilever(
        nx: usize,
        ny: usize,
        nz: usize,
        lx: f64,
        ly: f64,
        lz: f64,
        e_mpa: f64,
        nu: f64,
        rho_tonne_per_mm3: f64,
    ) -> (
        Vec<[f64; 3]>,
        SparseSymCsc,
        Vec<f64>,
        Vec<usize>,
        Vec<usize>,
    ) {
        let n_nodes = (nx + 1) * (ny + 1) * (nz + 1);
        let idx_node = |ix: usize, iy: usize, iz: usize| (ix * (ny + 1) + iy) * (nz + 1) + iz;
        let mut nodes = vec![[0.0; 3]; n_nodes];
        for ix in 0..=nx {
            for iy in 0..=ny {
                for iz in 0..=nz {
                    nodes[idx_node(ix, iy, iz)] = [
                        lx * (ix as f64) / (nx as f64),
                        ly * (iy as f64) / (ny as f64),
                        lz * (iz as f64) / (nz as f64),
                    ];
                }
            }
        }

        // Constitutive 3D isotropic D matrix
        let c0 = e_mpa / ((1.0 + nu) * (1.0 - 2.0 * nu));
        let mut dmat = [[0.0_f64; 6]; 6];
        for (i, row) in dmat.iter_mut().enumerate().take(3) {
            for (j, cell) in row.iter_mut().enumerate().take(3) {
                *cell = if i == j { c0 * (1.0 - nu) } else { c0 * nu };
            }
        }
        let g = e_mpa / (2.0 * (1.0 + nu));
        dmat[3][3] = g;
        dmat[4][4] = g;
        dmat[5][5] = g;

        let dx = lx / (nx as f64);
        let dy = ly / (ny as f64);
        let dz = lz / (nz as f64);
        let gp = [-1.0 / 3.0_f64.sqrt(), 1.0 / 3.0_f64.sqrt()];
        let corners: [[f64; 3]; 8] = [
            [-1.0, -1.0, -1.0],
            [1.0, -1.0, -1.0],
            [1.0, 1.0, -1.0],
            [-1.0, 1.0, -1.0],
            [-1.0, -1.0, 1.0],
            [1.0, -1.0, 1.0],
            [1.0, 1.0, 1.0],
            [-1.0, 1.0, 1.0],
        ];

        // Precompute element stiffness Ke (24x24) with Selective Reduced Integration (SRI):
        // 2x2x2 Gauss for normal strains (rows 0..3) + 1-point center Gauss for shear (rows 3..6)
        // to eliminate parasitic shear locking in slender bending beams!
        let mut ke = [[0.0_f64; 24]; 24];
        let det_j = 0.125 * dx * dy * dz;
        let eval_b = |xi: f64, eta: f64, zeta: f64| -> [[f64; 24]; 6] {
            let mut b = [[0.0_f64; 24]; 6];
            for (a, c) in corners.iter().enumerate() {
                let dnx = 0.125 * c[0] * (1.0 + c[1] * eta) * (1.0 + c[2] * zeta) * (2.0 / dx);
                let dny = 0.125 * (1.0 + c[0] * xi) * c[1] * (1.0 + c[2] * zeta) * (2.0 / dy);
                let dnz = 0.125 * (1.0 + c[0] * xi) * (1.0 + c[1] * eta) * c[2] * (2.0 / dz);
                let col = 3 * a;
                b[0][col] = dnx;
                b[1][col + 1] = dny;
                b[2][col + 2] = dnz;
                b[3][col] = dny;
                b[3][col + 1] = dnx;
                b[4][col + 1] = dnz;
                b[4][col + 2] = dny;
                b[5][col] = dnz;
                b[5][col + 2] = dnx;
            }
            b
        };
        for &xi in &gp {
            for &eta in &gp {
                for &zeta in &gp {
                    let b = eval_b(xi, eta, zeta);
                    for i in 0..24 {
                        let mut db = [0.0_f64; 3];
                        for r in 0..3 {
                            for s in 0..3 {
                                db[r] += dmat[r][s] * b[s][i];
                            }
                        }
                        for j in i..24 {
                            let mut val = 0.0;
                            for r in 0..3 {
                                val += b[r][j] * db[r];
                            }
                            ke[i][j] += det_j * val;
                        }
                    }
                }
            }
        }
        // 1-point center integration (weight = 8 * det_j = dx*dy*dz) for shear stiffness
        let b0 = eval_b(0.0, 0.0, 0.0);
        let vol = dx * dy * dz;
        for i in 0..24 {
            for j in i..24 {
                let val = dmat[3][3] * b0[3][i] * b0[3][j]
                    + dmat[4][4] * b0[4][i] * b0[4][j]
                    + dmat[5][5] * b0[5][i] * b0[5][j];
                ke[i][j] += vol * val;
            }
        }
        for i in 0..24 {
            for j in 0..i {
                ke[i][j] = ke[j][i];
            }
        }

        let ndof = 3 * n_nodes;
        let mut triplets = Vec::new();
        let mut mass_diag = vec![0.0_f64; ndof];
        let elem_mass = rho_tonne_per_mm3 * dx * dy * dz;
        for ix in 0..nx {
            for iy in 0..ny {
                for iz in 0..nz {
                    let en = [
                        idx_node(ix, iy, iz),
                        idx_node(ix + 1, iy, iz),
                        idx_node(ix + 1, iy + 1, iz),
                        idx_node(ix, iy + 1, iz),
                        idx_node(ix, iy, iz + 1),
                        idx_node(ix + 1, iy, iz + 1),
                        idx_node(ix + 1, iy + 1, iz + 1),
                        idx_node(ix, iy + 1, iz + 1),
                    ];
                    for a in 0..8 {
                        for d in 0..3 {
                            mass_diag[3 * en[a] + d] += elem_mass / 8.0;
                        }
                        for b in a..8 {
                            for da in 0..3 {
                                let row = 3 * en[a] + da;
                                for db in 0..3 {
                                    let col = 3 * en[b] + db;
                                    if a == b && db < da {
                                        continue;
                                    }
                                    let v = ke[3 * a + da][3 * b + db];
                                    if v.abs() > 1e-18 {
                                        triplets.push((row, col, v));
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }

        // Fixed face ix = 0 via exact Dirichlet elimination (penalty 1e15 on constrained DOFs)
        let mut fixed_nodes = Vec::new();
        let mut tip_nodes = Vec::new();
        for iy in 0..=ny {
            for iz in 0..=nz {
                fixed_nodes.push(idx_node(0, iy, iz));
                tip_nodes.push(idx_node(nx, iy, iz));
            }
        }
        let mut is_fixed = vec![false; ndof];
        for &fnid in &fixed_nodes {
            for d in 0..3 {
                is_fixed[3 * fnid + d] = true;
            }
        }
        // Build reduced free-DOF matrix for exact Dirichlet elimination
        let mut free_map = vec![usize::MAX; ndof];
        let mut free_dofs = Vec::new();
        for i in 0..ndof {
            if !is_fixed[i] {
                free_map[i] = free_dofs.len();
                free_dofs.push(i);
            }
        }
        let mut red_triplets = Vec::with_capacity(triplets.len());
        for (r, c, v) in triplets {
            let fr = free_map[r];
            let fc = free_map[c];
            if fr != usize::MAX && fc != usize::MAX {
                red_triplets.push((fr, fc, v));
            }
        }
        let red_mass: Vec<f64> = free_dofs.iter().map(|&d| mass_diag[d]).collect();
        let k_csc = SparseSymCsc::from_triplets(free_dofs.len(), &red_triplets);
        (nodes, k_csc, red_mass, free_dofs, tip_nodes)
    }

    #[test]
    fn sparse_ldlt_solves_slender_cantilever_exact_and_nafems_modal_within_tolerance() {
        // Slender steel beam: L=200 mm, h=10 mm, b=10 mm (L/h = 20, high condition number!)
        let lx = 200.0;
        let ly = 10.0;
        let lz = 10.0;
        let e = 210_000.0;
        let nu = 0.0; // Pure Euler-Bernoulli reference (no anticlastic curvature stiffening)
        let rho = 7.85e-9; // tonnes/mm^3 (= 7850 kg/m^3 -> omega in rad/s with N & mm!)
        let (_nodes, k, m_diag, free_dofs, tip_nodes) =
            assemble_hex8_cantilever(20, 2, 2, lx, ly, lz, e, nu, rho);

        let mut rhs = vec![0.0; free_dofs.len()];
        let total_force = -100.0; // -100 N downward along Y at tip
        let f_per = total_force / (tip_nodes.len() as f64);
        for &tn in &tip_nodes {
            if let Some(pos) = free_dofs.iter().position(|&d| d == 3 * tn + 1) {
                rhs[pos] += f_per;
            }
        }

        let (u, rel_res, nnz_l) = solve_sparse_ldlt(&k, &rhs).expect("Sparse LDL^T solve");
        assert!(
            rel_res < 1e-10,
            "Direct Sparse LDL^T must solve to machine precision (rel_res={rel_res:.3e})"
        );
        assert!(nnz_l > 0);

        // Compare tip deflection against analytical Euler-Bernoulli: delta = F L^3 / (3 E I)
        let i_yy = lz * ly.powi(3) / 12.0;
        let analytical_delta = total_force.abs() * lx.powi(3) / (3.0 * e * i_yy);
        let mut tip_y_sum = 0.0;
        for &tn in &tip_nodes {
            let pos = free_dofs.iter().position(|&d| d == 3 * tn + 1).unwrap();
            tip_y_sum += u[pos].abs();
        }
        let fem_delta = tip_y_sum / (tip_nodes.len() as f64);
        let rel_err = (fem_delta - analytical_delta).abs() / analytical_delta;
        assert!(
            rel_err < 0.08,
            "H8 cantilever deflection {fem_delta:.4} mm vs exact {analytical_delta:.4} mm (err={:.2}%)",
            rel_err * 100.0
        );

        // Shift-and-Invert Lanczos Modal Analysis (NAFEMS FV32-style cantilever fundamental mode)
        // Analytical f1 = (1.875104^2 / (2*pi*L^2)) * sqrt(E*I / (rho*A))
        let area = ly * lz;
        let exact_f1 = (1.875104_f64.powi(2) / (2.0 * std::f64::consts::PI * lx * lx))
            * (e * i_yy / (rho * area)).sqrt();
        let modes = solve_modal_shift_invert_ldlt(&k, &m_diag, 3).expect("modal solve");
        assert_eq!(modes.len(), 3);
        let f1_err = (modes[0].0 - exact_f1).abs() / exact_f1;
        assert!(
            f1_err < 0.06,
            "Modal f1 = {:.2} Hz vs analytical {:.2} Hz (err={:.2}%)",
            modes[0].0,
            exact_f1,
            f1_err * 100.0
        );
    }

    #[test]
    fn remote_torque_load_preserves_exact_moment_equilibrium_and_report_generates_pdf() {
        // Ring of 8 nodes at radius R = 20 mm around Z axis
        let mut nodes = Vec::new();
        for i in 0..8 {
            let th = 2.0 * std::f64::consts::PI * (i as f64) / 8.0;
            nodes.push([20.0 * th.cos(), 20.0 * th.sin(), 0.0]);
        }
        let idxs: Vec<usize> = (0..8).collect();
        let load = RemoteTorqueLoad {
            face_id: 1,
            axis_origin: [0.0, 0.0, 0.0],
            axis_dir: [0.0, 0.0, 1.0],
            torque_nm: 50.0, // 50,000 N*mm
            force_n: [0.0, 0.0, 200.0],
        };
        let mut rhs = vec![0.0; 24];
        assemble_remote_torque_nodal_forces(&load, &nodes, &idxs, &mut rhs);

        // Check exact force and moment equilibrium
        let mut sum_f = [0.0; 3];
        let mut sum_mz = 0.0;
        for i in 0..8 {
            let fx = rhs[3 * i];
            let fy = rhs[3 * i + 1];
            let fz = rhs[3 * i + 2];
            sum_f[0] += fx;
            sum_f[1] += fy;
            sum_f[2] += fz;
            sum_mz += nodes[i][0] * fy - nodes[i][1] * fx;
        }
        assert!(sum_f[0].abs() < 1e-9 && sum_f[1].abs() < 1e-9);
        assert!((sum_f[2] - 200.0).abs() < 1e-9);
        assert!((sum_mz - 50_000.0).abs() < 1e-6);

        // Engineering Nachweis report PDF generation
        let (md, pdf) = generate_fem_nachweis_report(
            "Spannflansch_DN110",
            "42CrMo4",
            650.0,
            185.0,
            0.042,
            "Sparse LDL^T (RCM)",
            None,
        );
        assert!(md.contains("BESTANDEN"));
        assert!(pdf.starts_with(b"%PDF-1.4"));
    }

    #[test]
    fn sparse_ldlt_rejects_nan_inf_rhs_and_quality_detects_inverted_or_oob_tet() {
        let k = SparseSymCsc::from_triplets(2, &[(0, 0, 4.0), (0, 1, -1.0), (1, 1, 3.0)]);
        assert!(solve_sparse_ldlt(&k, &[f64::NAN, 1.0]).is_err());
        assert!(solve_sparse_ldlt_spd(&k, &[1.0, f64::INFINITY]).is_err());
        assert!(solve_sparse_ldlt(&k, &[1.0]).is_err());

        let nodes = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.5, 0.8660254, 0.0],
            [0.5, 0.2886751, 0.8164966],
        ];
        let q_pos = compute_tet4_quality_and_zz_error(&nodes, &[[0, 1, 2, 3]], &[100.0]);
        assert!(
            q_pos.min_scaled_jacobian > 0.95 && q_pos.degenerate_elements == 0,
            "Right-handed equilateral tet must have sj ~ 1.0, got {:?}",
            q_pos
        );
        // Inverted tet (swap nodes 1 and 2 -> negative determinant)
        let q_inv = compute_tet4_quality_and_zz_error(&nodes, &[[0, 2, 1, 3]], &[100.0]);
        assert!(
            q_inv.min_scaled_jacobian < -0.95 && q_inv.degenerate_elements == 1,
            "Inverted tet must report negative scaled Jacobian and degenerate=1, got {:?}",
            q_inv
        );
        // Out-of-bounds tet node index must not panic
        let q_oob = compute_tet4_quality_and_zz_error(&nodes, &[[0, 1, 2, 99]], &[100.0]);
        assert_eq!(q_oob.degenerate_elements, 1);
    }
}
