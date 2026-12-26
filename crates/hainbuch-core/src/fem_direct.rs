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
    /// Validates triplets and builds a symmetric upper-triangular CSC matrix, rejecting
    /// out-of-bounds indices or non-finite (`NaN`/`Inf`) stiffness entries.
    pub fn try_from_triplets(n: usize, triplets: &[(usize, usize, f64)]) -> Result<Self, String> {
        for &(r0, c0, v) in triplets {
            if r0 >= n || c0 >= n {
                return Err(format!(
                    "Ungültiger Matrix-Triplet-Index ({r0}, {c0}) außerhalb 0..{n}"
                ));
            }
            if !v.is_finite() {
                return Err(format!(
                    "Nicht-endlicher Matrixeintrag ({r0}, {c0}) = {v} in SparseSymCsc"
                ));
            }
        }
        Ok(Self::from_triplets(n, triplets))
    }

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

    /// Validates CSC pointer/index/value slice bounds so malformed public structs never panic.
    pub fn validate_structure(&self) -> Result<(), String> {
        if self.col_ptr.len() < self.n + 1 {
            return Err("Ungültiges SparseSymCsc: col_ptr zu kurz".into());
        }
        let max_len = self.row_idx.len().min(self.values.len());
        for j in 0..self.n {
            let start = self.col_ptr[j];
            let end = self.col_ptr[j + 1];
            if start > end || end > max_len {
                return Err("Ungültiges SparseSymCsc: col_ptr außerhalb der Slice-Grenzen".into());
            }
            for idx in start..end {
                if self.row_idx[idx] >= self.n {
                    return Err("Ungültiges SparseSymCsc: row_idx >= n".into());
                }
            }
        }
        Ok(())
    }

    /// Computes symmetric matrix-vector product `y = A * x`.
    pub fn matvec(&self, x: &[f64]) -> Vec<f64> {
        let mut y = vec![0.0; self.n];
        if x.len() < self.n || self.col_ptr.len() < self.n + 1 {
            return y;
        }
        let max_len = self.row_idx.len().min(self.values.len());
        for j in 0..self.n {
            let start = self.col_ptr[j];
            let end = self.col_ptr[j + 1];
            if start > end || end > max_len {
                continue;
            }
            let xj = x[j];
            for idx in start..end {
                let i = self.row_idx[idx];
                if i >= self.n {
                    continue;
                }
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
        if self.validate_structure().is_err() {
            return (0..n).collect();
        }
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
        if perm.len() != n || self.validate_structure().is_err() {
            return self.clone();
        }
        let mut inv = vec![0usize; n];
        let mut seen = vec![false; n];
        for (new_i, &old_i) in perm.iter().enumerate() {
            if old_i >= n || seen[old_i] {
                return self.clone();
            }
            seen[old_i] = true;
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
    pub max_diag: f64,
}

impl SparseLdltFactor {
    /// Symbolically and numerically factorizes symmetric positive-definite (or shifted indefinite)
    /// sparse matrix `a` using RCM ordering + Timothy Davis's exact `LDL` elimination-tree algorithm.
    pub fn factorize(a: &SparseSymCsc) -> Result<Self, String> {
        let n = a.n;
        if n == 0 {
            return Err("Leere Steifigkeitsmatrix (0 DOFs) für Sparse LDL^T".into());
        }
        a.validate_structure()?;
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
        let mut max_diag = 0.0_f64;
        for k in 0..n {
            for p in ap.col_ptr[k]..ap.col_ptr[k + 1] {
                if ap.row_idx[p] == k {
                    let av = ap.values[p].abs();
                    if av.is_finite() {
                        max_diag = max_diag.max(av);
                    }
                }
            }
        }
        let pivot_floor = (1e-13 * max_diag).max(1e-30);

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

            if !dk.is_finite() || dk.abs() <= pivot_floor {
                return Err(format!(
                    "Singulärer oder numerisch instabiler Pivot in Sparse LDL^T bei Zeile {k} (d={dk:.3e}, floor={pivot_floor:.3e}) - bitte Lagerung prüfen"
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
            max_diag,
        })
    }

    /// Solves `A * x = b` in `O(nnz(L))` time using the cached sparse $LDL^T$ factorization.
    pub fn solve(&self, b: &[f64]) -> Vec<f64> {
        let n = self.n;
        let mut z = vec![0.0_f64; n];
        if b.len() < n || self.perm.len() < n || self.d.len() < n || self.l_col_ptr.len() < n + 1 {
            return z;
        }
        for new_i in 0..n {
            let old_i = self.perm[new_i];
            if old_i < b.len() {
                z[new_i] = b[old_i];
            }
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
    /// Returns `true` iff every diagonal pivot `D[k]` is strictly positive above scale-relative floor (`K` is SPD).
    pub fn is_spd(&self) -> bool {
        let floor = (1e-13 * self.max_diag).max(1e-30);
        self.d.iter().all(|&dk| dk.is_finite() && dk > floor)
    }
}

/// Solves a strictly symmetric positive-definite (SPD) sparse system `K * u = f` via RCM-ordered
/// Sparse $LDL^T$, rejecting indefinite matrices (negative pivots) and ill-conditioned non-converged solves.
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
    if !rel_res.is_finite() || rel_res > 1e-4 {
        return Err(format!(
            "Sparse LDL^T Residuenfehler zu groß (rel_res={rel_res:.3e} > 1e-4) - Matrix schlecht konditioniert oder unzureichend gelagert"
        ));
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
    if !rel_res.is_finite() || rel_res > 1e-4 {
        return Err(format!(
            "Sparse LDL^T Residuenfehler zu groß (rel_res={rel_res:.3e} > 1e-4) - Matrix schlecht konditioniert"
        ));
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
    if n == 0 || mass_diag.len() != n || mass_diag.iter().any(|&mv| !mv.is_finite() || mv < 0.0) {
        return Err("Ungültige Dimension oder Masse für Shift-and-Invert Modalanalyse".into());
    }
    let active_dofs: Vec<usize> = (0..n).filter(|&i| mass_diag[i] > 1e-24).collect();
    let n_active = active_dofs.len();
    if n_active == 0 {
        return Err("Keine freien Freiheitsgrade mit positiver Masse fuer Modalanalyse".into());
    }
    let m = num_modes.clamp(1, n_active.min(12));
    let sub_dim = (m + 6).min(n_active);

    // Single exact Sparse LDL^T factorization of K (shift sigma = 0 for constrained structures)
    let factor = SparseLdltFactor::factorize(k)?;
    if !factor.is_spd() {
        return Err(
            "Steifigkeitsmatrix K ist nicht positiv definit (SPD) fuer Modalanalyse".into(),
        );
    }

    // Deterministic well-spread initial subspace basis V (n x sub_dim), strictly zero on zero-mass Dirichlet DOFs!
    let mut basis: Vec<Vec<f64>> = (0..sub_dim)
        .map(|j| {
            let mut v = vec![0.0_f64; n];
            for (rank, &i) in active_dofs.iter().enumerate() {
                v[i] = ((rank as f64 + 1.0) * (j as f64 + 1.37) * 0.73).sin();
            }
            v
        })
        .collect();

    let max_mass = active_dofs
        .iter()
        .map(|&i| mass_diag[i])
        .fold(0.0_f64, f64::max)
        .max(1e-30);
    let m_orthonormalize_prune = |vecs: &mut Vec<Vec<f64>>| {
        let mut kept: Vec<Vec<f64>> = Vec::with_capacity(vecs.len());
        let mut rescue_seed = 0usize;
        for mut v in vecs.drain(..) {
            for (i, val) in v.iter_mut().enumerate() {
                if mass_diag[i] <= 1e-24 || !val.is_finite() {
                    *val = 0.0;
                }
            }
            // Pre-normalize by Euclidean inf-norm so stiff/high-frequency modes (1/omega^4 < 1e-24)
            // never underflow the M-norm cutoff during shift-and-invert iteration!
            let max_abs = active_dofs
                .iter()
                .map(|&i| v[i].abs())
                .fold(0.0_f64, f64::max);
            if max_abs > 0.0 && max_abs.is_finite() {
                let inv_max = 1.0 / max_abs;
                for &i in &active_dofs {
                    v[i] *= inv_max;
                }
            }
            for attempt in 0..2 {
                // Two-pass Modified Gram-Schmidt in M-inner-product
                for _pass in 0..2 {
                    for prev in &kept {
                        let mut dot = 0.0;
                        for &i in &active_dofs {
                            dot += v[i] * mass_diag[i] * prev[i];
                        }
                        for &i in &active_dofs {
                            v[i] -= dot * prev[i];
                        }
                    }
                }
                let mut norm2 = 0.0;
                for &i in &active_dofs {
                    norm2 += v[i] * mass_diag[i] * v[i];
                }
                let norm_floor = (1e-26 * max_mass).max(1e-300);
                if norm2.is_finite() && norm2 > norm_floor {
                    let inv_norm = 1.0 / norm2.sqrt();
                    for &i in &active_dofs {
                        v[i] *= inv_norm;
                    }
                    kept.push(v);
                    break;
                }
                if attempt == 0 && kept.len() < n_active {
                    v.fill(0.0);
                    let idx = active_dofs[rescue_seed % n_active];
                    rescue_seed += 1;
                    v[idx] = 1.0;
                } else {
                    break;
                }
            }
        }
        *vecs = kept;
    };
    m_orthonormalize_prune(&mut basis);
    if basis.is_empty() {
        return Err("Modal-Unterraumbasis kollabiert (keine freien Massenmoden)".into());
    }

    // Subspace inverse iteration: Z = K^{-1} (M * V), with Rayleigh-Ritz convergence check
    let mut prev_omegas: Vec<f64> = Vec::new();
    for iter in 0..28 {
        for v in &mut basis {
            let rhs: Vec<f64> = (0..n)
                .map(|i| {
                    if mass_diag[i] > 1e-24 {
                        mass_diag[i] * v[i]
                    } else {
                        0.0
                    }
                })
                .collect();
            *v = factor.solve(&rhs);
        }
        m_orthonormalize_prune(&mut basis);
        if basis.is_empty() {
            return Err("Modal-Unterraum nach Inversiteration leer".into());
        }
        if iter >= 5 && iter % 3 == 2 {
            let diag_ests: Vec<f64> = basis
                .iter()
                .map(|v| {
                    let kv_v = k.matvec(v);
                    v.iter().zip(&kv_v).map(|(a, b)| a * b).sum::<f64>()
                })
                .collect();
            let mut sorted = diag_ests;
            sorted.sort_by(|a, b| a.total_cmp(b));
            sorted.truncate(m);
            if prev_omegas.len() == sorted.len()
                && prev_omegas
                    .iter()
                    .zip(&sorted)
                    .all(|(p, c)| (*c - *p).abs() <= 1e-6 * p.abs().max(1.0))
            {
                break;
            }
            prev_omegas = sorted;
        }
    }

    let eff_dim = basis.len();
    // Rayleigh-Ritz projection: Kr = V^T K V (small eff_dim x eff_dim symmetric matrix)
    let mut kr = vec![vec![0.0_f64; eff_dim]; eff_dim];
    let kv: Vec<Vec<f64>> = basis.iter().map(|v| k.matvec(v)).collect();
    for a in 0..eff_dim {
        for b in a..eff_dim {
            let mut s = 0.0;
            for i in 0..n {
                s += basis[a][i] * kv[b][i];
            }
            kr[a][b] = s;
            kr[b][a] = s;
        }
    }

    // Scale-relative Cyclic Jacobi diagonalization on the tiny (eff_dim x eff_dim) projected stiffness matrix
    let kr_scale = (0..eff_dim)
        .map(|i| kr[i][i].abs())
        .fold(0.0_f64, f64::max)
        .max(1e-30);
    let jacobi_skip = 1e-15 * kr_scale;
    let jacobi_done = 1e-12 * kr_scale;
    let mut q = vec![vec![0.0_f64; eff_dim]; eff_dim];
    for (i, row) in q.iter_mut().enumerate().take(eff_dim) {
        row[i] = 1.0;
    }
    for _sweep in 0..60 {
        let mut max_off = 0.0_f64;
        for p in 0..eff_dim {
            for r in (p + 1)..eff_dim {
                let apq = kr[p][r];
                max_off = max_off.max(apq.abs());
                if apq.abs() < jacobi_skip {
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
                for j in 0..eff_dim {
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
        if max_off < jacobi_done {
            break;
        }
    }

    let mut modes: Vec<(f64, Vec<f64>)> = Vec::with_capacity(eff_dim);
    for col in 0..eff_dim {
        let omega2 = kr[col][col];
        if !omega2.is_finite() || omega2 <= 1e-12 {
            continue;
        }
        let freq_hz = omega2.sqrt() / (2.0 * std::f64::consts::PI);
        let mut shape = vec![0.0_f64; n];
        for a in 0..eff_dim {
            let qa = q[a][col];
            for i in 0..n {
                shape[i] += qa * basis[a][i];
            }
        }
        let mut m_norm2 = 0.0;
        for &i in &active_dofs {
            m_norm2 += shape[i] * mass_diag[i] * shape[i];
        }
        if !m_norm2.is_finite() || m_norm2 <= 1e-24 {
            continue;
        }
        // Verify eigenpair residual `||K*phi - omega^2 * M*phi|| / ||K*phi||` so unconverged
        // clustered eigenmodes are never returned silently as converged modal frequencies.
        let k_phi = k.matvec(&shape);
        let mut res_sq = 0.0_f64;
        let mut kphi_sq = 0.0_f64;
        for &i in &active_dofs {
            let r_i = k_phi[i] - omega2 * mass_diag[i] * shape[i];
            res_sq += r_i * r_i;
            kphi_sq += k_phi[i] * k_phi[i];
        }
        let rel_res = (res_sq / kphi_sq.max(1e-30)).sqrt();
        if !rel_res.is_finite() || rel_res > 0.15 {
            continue;
        }
        modes.push((freq_hz, shape));
    }
    modes.sort_by(|a, b| a.0.total_cmp(&b.0));
    modes.truncate(m);
    if modes.is_empty() {
        return Err("Keine physikalischen Eigenmoden (> 0 Hz) gefunden".into());
    }
    Ok(modes)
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

/// Solves `J * alpha = m_vec` for a symmetric positive semi-definite 3x3 inertia matrix `J`
/// via 3x3 cyclic Jacobi eigendecomposition with pseudoinverse thresholding for rank-2 collinear clouds.
fn solve_3x3_sym_pseudoinv(mut j_mat: [[f64; 3]; 3], m_vec: [f64; 3]) -> [f64; 3] {
    let trace = j_mat[0][0] + j_mat[1][1] + j_mat[2][2];
    if !trace.is_finite() || trace <= 1e-18 {
        return [0.0; 3];
    }
    let mut v = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    for _sweep in 0..16 {
        for (p, r) in [(0usize, 1usize), (0, 2), (1, 2)] {
            let apq = j_mat[p][r];
            if apq.abs() <= 1e-15 * trace {
                continue;
            }
            let tau = (j_mat[r][r] - j_mat[p][p]) / (2.0 * apq);
            let t = if tau >= 0.0 {
                1.0 / (tau + (1.0 + tau * tau).sqrt())
            } else {
                -1.0 / (-tau + (1.0 + tau * tau).sqrt())
            };
            let c = 1.0 / (1.0 + t * t).sqrt();
            let s = t * c;
            let app = j_mat[p][p];
            let arr = j_mat[r][r];
            j_mat[p][p] = app - t * apq;
            j_mat[r][r] = arr + t * apq;
            j_mat[p][r] = 0.0;
            j_mat[r][p] = 0.0;
            let k = 3 - p - r;
            let akp = j_mat[k][p];
            let akr = j_mat[k][r];
            j_mat[k][p] = c * akp - s * akr;
            j_mat[p][k] = j_mat[k][p];
            j_mat[k][r] = s * akp + c * akr;
            j_mat[r][k] = j_mat[k][r];
            for row in &mut v {
                let vp = row[p];
                let vr = row[r];
                row[p] = c * vp - s * vr;
                row[r] = s * vp + c * vr;
            }
        }
    }
    let tol = 1e-12 * trace;
    let mut out = [0.0; 3];
    for col in 0..3 {
        let eig = j_mat[col][col];
        if eig > tol {
            let proj = (v[0][col] * m_vec[0] + v[1][col] * m_vec[1] + v[2][col] * m_vec[2]) / eig;
            out[0] += proj * v[0][col];
            out[1] += proj * v[1][col];
            out[2] += proj * v[2][col];
        }
    }
    out
}

/// Distributes a `RemoteTorqueLoad` into statically equivalent nodal forces (`sum F_i = F`,
/// `sum (p_i - axis_origin) x F_i = T_nmm * a`) using an exact centroid-recentered 3D RBE3
/// inertia distribution that also transfers the overturning moment `(axis_origin - centroid) x F`!
pub fn assemble_remote_torque_nodal_forces(
    load: &RemoteTorqueLoad,
    nodes: &[[f64; 3]],
    load_node_indices: &[usize],
    rhs: &mut [f64],
) {
    if load_node_indices.is_empty()
        || !load.torque_nm.is_finite()
        || !load.axis_origin.iter().all(|v| v.is_finite())
        || !load.axis_dir.iter().all(|v| v.is_finite())
        || !load.force_n.iter().all(|v| v.is_finite())
    {
        return;
    }
    let ax_len = load.axis_dir[0]
        .hypot(load.axis_dir[1])
        .hypot(load.axis_dir[2]);
    if !ax_len.is_finite() || ax_len < 1e-12 {
        return;
    }
    let a = [
        load.axis_dir[0] / ax_len,
        load.axis_dir[1] / ax_len,
        load.axis_dir[2] / ax_len,
    ];

    let valid_nodes: Vec<usize> = load_node_indices
        .iter()
        .copied()
        .filter(|&ni| ni < nodes.len() && 3 * ni + 2 < rhs.len())
        .collect();
    if valid_nodes.is_empty() {
        return;
    }
    let n_cnt = valid_nodes.len() as f64;
    let mut centroid = [0.0_f64; 3];
    for &ni in &valid_nodes {
        centroid[0] += nodes[ni][0];
        centroid[1] += nodes[ni][1];
        centroid[2] += nodes[ni][2];
    }
    centroid[0] /= n_cnt;
    centroid[1] /= n_cnt;
    centroid[2] /= n_cnt;

    for &ni in &valid_nodes {
        rhs[3 * ni] += load.force_n[0] / n_cnt;
        rhs[3 * ni + 1] += load.force_n[1] / n_cnt;
        rhs[3 * ni + 2] += load.force_n[2] / n_cnt;
    }

    // Total moment about node-set centroid: M_c = T * a + (axis_origin - centroid) x F
    let torque_nmm = load.torque_nm * 1000.0;
    let arm = [
        load.axis_origin[0] - centroid[0],
        load.axis_origin[1] - centroid[1],
        load.axis_origin[2] - centroid[2],
    ];
    let overturn = [
        arm[1] * load.force_n[2] - arm[2] * load.force_n[1],
        arm[2] * load.force_n[0] - arm[0] * load.force_n[2],
        arm[0] * load.force_n[1] - arm[1] * load.force_n[0],
    ];
    let m_total = [
        torque_nmm * a[0] + overturn[0],
        torque_nmm * a[1] + overturn[1],
        torque_nmm * a[2] + overturn[2],
    ];
    if m_total[0].powi(2) + m_total[1].powi(2) + m_total[2].powi(2) <= 1e-24 {
        return;
    }

    // Geometric inertia matrix J = sum_i (|q_i|^2 I - q_i q_i^T) with q_i = p_i - centroid (sum q_i == 0!)
    let mut j_mat = [[0.0_f64; 3]; 3];
    for &ni in &valid_nodes {
        let q = [
            nodes[ni][0] - centroid[0],
            nodes[ni][1] - centroid[1],
            nodes[ni][2] - centroid[2],
        ];
        let q2 = q[0] * q[0] + q[1] * q[1] + q[2] * q[2];
        for r in 0..3 {
            j_mat[r][r] += q2;
            for c in 0..3 {
                j_mat[r][c] -= q[r] * q[c];
            }
        }
    }
    let alpha = solve_3x3_sym_pseudoinv(j_mat, m_total);
    for &ni in &valid_nodes {
        let q = [
            nodes[ni][0] - centroid[0],
            nodes[ni][1] - centroid[1],
            nodes[ni][2] - centroid[2],
        ];
        // F_m,i = alpha x q_i => sum F_m,i == 0 and sum q_i x F_m,i == J * alpha == M_c!
        rhs[3 * ni] += alpha[1] * q[2] - alpha[2] * q[1];
        rhs[3 * ni + 1] += alpha[2] * q[0] - alpha[0] * q[2];
        rhs[3 * ni + 2] += alpha[0] * q[1] - alpha[1] * q[0];
    }
}

/// Tetrahedral element mesh quality & Zienkiewicz-Zhu (ZZ) stress recovery error report.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FemQualityReport {
    pub num_elements: usize,
    pub min_scaled_jacobian: f64,
    pub mean_scaled_jacobian: f64,
    pub max_aspect_ratio: f64,
    #[serde(default)]
    pub min_dihedral_deg: f64,
    #[serde(default)]
    pub inverted_elements: usize,
    pub degenerate_elements: usize,
    /// Zienkiewicz-Zhu nodal stress recovery relative error estimate in `%` (`< 10%` good, `< 5%` converged).
    pub zz_stress_error_pct: f64,
    #[serde(default)]
    pub warnings: Vec<String>,
}

/// Evaluates all-4-vertex scaled Jacobian (`[-1, 1]`), edge aspect ratio, and minimum dihedral
/// angle (degrees) for a single `Tet4` element. Scale-invariant across micro- and macro-meshes.
pub(crate) fn tet4_element_quality(p: [[f64; 3]; 4]) -> (f64, f64, f64, bool) {
    let sub = |a: [f64; 3], b: [f64; 3]| [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let cross = |a: [f64; 3], b: [f64; 3]| {
        [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ]
    };
    let norm = |v: [f64; 3]| (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();

    let e01 = sub(p[1], p[0]);
    let e02 = sub(p[2], p[0]);
    let e03 = sub(p[3], p[0]);
    let e12 = sub(p[2], p[1]);
    let e13 = sub(p[3], p[1]);
    let e23 = sub(p[3], p[2]);

    let edges = [
        norm(e01),
        norm(e02),
        norm(e03),
        norm(e12),
        norm(e13),
        norm(e23),
    ];
    let lmin = edges.iter().copied().fold(f64::INFINITY, f64::min);
    let lmax = edges.iter().copied().fold(0.0_f64, f64::max);
    let det = dot(cross(e01, e02), e03);
    if !det.is_finite() || !lmax.is_finite() || lmax <= 0.0 || lmin <= 1e-12 * lmax {
        return (0.0, f64::INFINITY, 0.0, det.is_finite() && det < 0.0);
    }

    // Minimum Scaled Jacobian across ALL 4 vertices (catches needles/caps that look orthogonal at v0)
    // Right-handed vertex edge triples with identical signed triple-product == det:
    // v0: (e01, e02, e03), v1: (-e01, e13, e12), v2: (-e02, -e12, e23), v3: (-e03, -e23, -e13)
    let denoms = [
        edges[0] * edges[1] * edges[2],
        edges[0] * edges[4] * edges[3],
        edges[1] * edges[3] * edges[5],
        edges[2] * edges[5] * edges[4],
    ];
    let sign = if det < 0.0 { -1.0 } else { 1.0 };
    let mut min_abs_sj = 1.0_f64;
    for d in denoms {
        let s = if d > 0.0 && d.is_finite() {
            (det.abs() / d * std::f64::consts::SQRT_2).min(1.0)
        } else {
            0.0
        };
        min_abs_sj = min_abs_sj.min(s);
    }
    let sj = (sign * min_abs_sj).clamp(-1.0, 1.0);
    let ar = lmax / lmin;

    // Outward-oriented face normals (consistent up to global sign; dot products of pairs invariant)
    let f_normals_raw = [
        cross(e12, e13), // opposite p0 (p1, p2, p3)
        cross(e03, e02), // opposite p1 (p0, p3, p2)
        cross(e01, e03), // opposite p2 (p0, p1, p3)
        cross(e02, e01), // opposite p3 (p0, p2, p1)
    ];
    let mut unit_n = [[0.0_f64; 3]; 4];
    let mut valid_faces = true;
    for (idx, fnv) in f_normals_raw.iter().enumerate() {
        let ln = norm(*fnv);
        if !ln.is_finite() || ln <= 1e-15 * lmax * lmax {
            valid_faces = false;
            break;
        }
        unit_n[idx] = [fnv[0] / ln, fnv[1] / ln, fnv[2] / ln];
    }
    let mut min_dihedral_deg = 180.0_f64;
    if valid_faces {
        for i in 0..4 {
            for j in (i + 1)..4 {
                // Interior dihedral angle between outward face normals n_i and n_j is acos(-n_i . n_j)
                let cos_ang = (-dot(unit_n[i], unit_n[j])).clamp(-1.0, 1.0);
                let deg = cos_ang.acos().to_degrees();
                if deg.is_finite() {
                    min_dihedral_deg = min_dihedral_deg.min(deg);
                }
            }
        }
    } else {
        min_dihedral_deg = 0.0;
    }

    (sj, ar, min_dihedral_deg, det < 0.0)
}

/// Verifies that the supplied Dirichlet `fixed_dofs` eliminate all 6 rigid-body modes
/// (3 translations + 3 rotations) independently on EVERY connected component of `tets`.
/// Rejects collinear clamped nodes, planar roller-only supports, and unanchored sub-bodies.
pub fn verify_rigid_body_constraints(
    nodes_mm: &[[f64; 3]],
    fixed_dofs: &std::collections::HashSet<usize>,
    tets: &[[usize; 4]],
) -> Result<(), String> {
    let n_nodes = nodes_mm.len();
    if n_nodes < 4 || tets.is_empty() {
        return Err("Mindestens 4 Knoten und 1 Element für Starrkörperprüfung erforderlich".into());
    }
    let mut adj: Vec<Vec<usize>> = vec![Vec::new(); n_nodes];
    let mut active = vec![false; n_nodes];
    for tet in tets {
        if tet.iter().any(|&ni| ni >= n_nodes) {
            return Err("Tet4-Knotenindex außerhalb der Grenzen bei Starrkörperprüfung".into());
        }
        for &ni in tet {
            active[ni] = true;
        }
        for a in 0..4 {
            for b in (a + 1)..4 {
                adj[tet[a]].push(tet[b]);
                adj[tet[b]].push(tet[a]);
            }
        }
    }

    let mut visited = vec![false; n_nodes];
    let mut comp_idx = 0usize;
    let mut queue = VecDeque::new();
    for start in 0..n_nodes {
        if !active[start] || visited[start] {
            continue;
        }
        comp_idx += 1;
        visited[start] = true;
        queue.push_back(start);
        let mut comp_nodes = Vec::new();
        while let Some(u) = queue.pop_front() {
            comp_nodes.push(u);
            for &v in &adj[u] {
                if !visited[v] {
                    visited[v] = true;
                    queue.push_back(v);
                }
            }
        }
        let mut c = [0.0_f64; 3];
        for &ni in &comp_nodes {
            c[0] += nodes_mm[ni][0];
            c[1] += nodes_mm[ni][1];
            c[2] += nodes_mm[ni][2];
        }
        let inv_n = 1.0 / (comp_nodes.len() as f64);
        c[0] *= inv_n;
        c[1] *= inv_n;
        c[2] *= inv_n;

        let mut l_char = 0.0_f64;
        for &ni in &comp_nodes {
            let d = (nodes_mm[ni][0] - c[0]).powi(2)
                + (nodes_mm[ni][1] - c[1]).powi(2)
                + (nodes_mm[ni][2] - c[2]).powi(2);
            l_char = l_char.max(d.sqrt());
        }
        if !l_char.is_finite() || l_char <= 0.0 {
            return Err(format!(
                "Komponente #{comp_idx} ist geometrisch degeneriert (Länge 0)"
            ));
        }

        // Build 6x6 symmetric Gram matrix G = R^T R for rigid-body modes [Tx, Ty, Tz, Rx, Ry, Rz]
        let mut g = [[0.0_f64; 6]; 6];
        let mut constrained_count = 0usize;
        for &ni in &comp_nodes {
            let r = [
                (nodes_mm[ni][0] - c[0]) / l_char,
                (nodes_mm[ni][1] - c[1]) / l_char,
                (nodes_mm[ni][2] - c[2]) / l_char,
            ];
            for axis in 0..3 {
                if fixed_dofs.contains(&(3 * ni + axis)) {
                    constrained_count += 1;
                    let mut e = [0.0_f64; 3];
                    e[axis] = 1.0;
                    // r x e_axis
                    let rxe = [
                        r[1] * e[2] - r[2] * e[1],
                        r[2] * e[0] - r[0] * e[2],
                        r[0] * e[1] - r[1] * e[0],
                    ];
                    let row = [e[0], e[1], e[2], rxe[0], rxe[1], rxe[2]];
                    for i in 0..6 {
                        for j in i..6 {
                            g[i][j] += row[i] * row[j];
                        }
                    }
                }
            }
        }
        if constrained_count < 6 {
            return Err(format!(
                "Starrkörper-Instabilität in Komponente #{comp_idx}: nur {constrained_count} fixierte DOFs (< 6 erforderlich)"
            ));
        }
        for i in 0..6 {
            for j in 0..i {
                g[i][j] = g[j][i];
            }
        }
        let trace: f64 = (0..6).map(|i| g[i][i]).sum();
        if !trace.is_finite() || trace <= 0.0 {
            return Err(format!(
                "Starrkörper-Instabilität in Komponente #{comp_idx}: ungültige Lagerungsmatrix"
            ));
        }
        let mut v = [[0.0_f64; 6]; 6];
        for (i, row) in v.iter_mut().enumerate() {
            row[i] = 1.0;
        }
        for _sweep in 0..40 {
            let mut max_off = 0.0_f64;
            for p in 0..6 {
                for q in (p + 1)..6 {
                    let apq = g[p][q];
                    max_off = max_off.max(apq.abs());
                    if apq.abs() <= 1e-15 * trace {
                        continue;
                    }
                    let tau = (g[q][q] - g[p][p]) / (2.0 * apq);
                    let t = if tau >= 0.0 {
                        1.0 / (tau + (1.0 + tau * tau).sqrt())
                    } else {
                        -1.0 / (-tau + (1.0 + tau * tau).sqrt())
                    };
                    let cs = 1.0 / (1.0 + t * t).sqrt();
                    let sn = t * cs;
                    let app = g[p][p];
                    let aqq = g[q][q];
                    g[p][p] = app - t * apq;
                    g[q][q] = aqq + t * apq;
                    g[p][q] = 0.0;
                    g[q][p] = 0.0;
                    for k in 0..6 {
                        if k != p && k != q {
                            let gkp = g[k][p];
                            let gkq = g[k][q];
                            g[k][p] = cs * gkp - sn * gkq;
                            g[p][k] = g[k][p];
                            g[k][q] = sn * gkp + cs * gkq;
                            g[q][k] = g[k][q];
                        }
                        let vkp = v[k][p];
                        let vkq = v[k][q];
                        v[k][p] = cs * vkp - sn * vkq;
                        v[k][q] = sn * vkp + cs * vkq;
                    }
                }
            }
            if max_off <= 1e-13 * trace {
                break;
            }
        }
        let mut min_eig = f64::INFINITY;
        let mut min_col = 0usize;
        for (col, row) in g.iter().enumerate() {
            if row[col] < min_eig {
                min_eig = row[col];
                min_col = col;
            }
        }
        if !min_eig.is_finite() || min_eig <= 1e-10 * trace {
            const MODE_NAMES: [&str; 6] = ["Tx", "Ty", "Tz", "Rx", "Ry", "Rz"];
            let mut dom_idx = 0usize;
            let mut dom_val = -1.0_f64;
            for (r, v_row) in v.iter().enumerate() {
                if v_row[min_col].abs() > dom_val {
                    dom_val = v_row[min_col].abs();
                    dom_idx = r;
                }
            }
            return Err(format!(
                "Starrkörper-Instabilität in Komponente #{comp_idx}: Lagerung verhindert Mode {} nicht ausreichend (lambda_min/trace={:.2e} <= 1e-10; z. B. kollineare oder ebene Fixierung)",
                MODE_NAMES[dom_idx],
                min_eig / trace
            ));
        }
    }
    Ok(())
}

/// Evaluates Tet4 mesh quality (all-4-vertex Scaled Jacobian in `[-1, 1]`, Aspect Ratio, and
/// minimum dihedral angle) plus Zienkiewicz-Zhu (ZZ) recovered nodal stress error percentage.
pub fn compute_tet4_quality_and_zz_error(
    nodes: &[[f64; 3]],
    tets: &[[usize; 4]],
    elem_von_mises_mpa: &[f64],
) -> FemQualityReport {
    let mut min_sj = 1.0_f64;
    let mut sum_sj = 0.0_f64;
    let mut max_ar = 1.0_f64;
    let mut min_dih = 180.0_f64;
    let mut inverted = 0usize;
    let mut degen = 0usize;

    let mut nodal_sum = vec![0.0_f64; nodes.len()];
    let mut nodal_cnt = vec![0usize; nodes.len()];

    for (eidx, tet) in tets.iter().enumerate() {
        if tet.iter().any(|&ni| ni >= nodes.len()) {
            degen += 1;
            min_sj = min_sj.min(0.0);
            min_dih = 0.0;
            continue;
        }
        let p = [nodes[tet[0]], nodes[tet[1]], nodes[tet[2]], nodes[tet[3]]];
        let (sj, ar, dih, is_inv) = tet4_element_quality(p);
        if is_inv {
            inverted += 1;
        }
        if sj < 0.05 || !ar.is_finite() {
            degen += 1;
        }
        min_sj = min_sj.min(sj);
        sum_sj += sj;
        if ar.is_finite() {
            max_ar = max_ar.max(ar);
        } else {
            max_ar = f64::INFINITY;
        }
        min_dih = min_dih.min(dih);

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

    let mut warnings = Vec::new();
    if inverted > 0 {
        warnings.push(format!(
            "{inverted} invertierte Tet4-Elemente (negativer Jacobian)"
        ));
    }
    if !tets.is_empty() && min_sj < 0.1 {
        warnings.push(format!(
            "Schlechte Elementform: min. Scaled Jacobian = {min_sj:.3} (< 0.10)"
        ));
    }
    if !tets.is_empty() && max_ar > 20.0 {
        warnings.push(format!(
            "Hohes Seitenverhältnis: max. Aspect Ratio = {max_ar:.1} (> 20)"
        ));
    }
    if !tets.is_empty() && min_dih < 5.0 {
        warnings.push(format!(
            "Spitzer Diederwinkel: min. Dihedral = {min_dih:.2} deg (< 5 deg)"
        ));
    }

    FemQualityReport {
        num_elements: tets.len(),
        min_scaled_jacobian: if tets.is_empty() { 0.0 } else { min_sj },
        mean_scaled_jacobian: if tets.is_empty() {
            0.0
        } else {
            sum_sj / (tets.len() as f64)
        },
        max_aspect_ratio: max_ar,
        min_dihedral_deg: if tets.is_empty() { 0.0 } else { min_dih },
        inverted_elements: inverted,
        degenerate_elements: degen,
        zz_stress_error_pct: zz_pct,
        warnings,
    }
}

/// Four-point Gauss quadrature Cauchy stress tensors and integration volume weights for a Tet10 element.
pub type Tet10GaussStressSample = ([[f64; 6]; 4], [f64; 4]);

/// Evaluates quadratic 10-node tetrahedral (Tet10 / C3D10) mesh quality and genuine 4-point Gauss
/// energy-norm Zienkiewicz-Zhu (ZZ) stress recovery error percentage using actual Gauss-point Cauchy
/// stress tensors and continuous recovered nodal Cauchy stress tensors across all 10 nodes per tet.
///
/// Gmsh MSH2 type-11 connectivity is assumed: corners `0..4`, mid-edge nodes
/// `4=(0,1), 5=(1,2), 6=(0,2), 7=(0,3), 8=(2,3), 9=(1,3)`.
pub fn compute_tet10_quality_and_zz_error(
    nodes: &[[f64; 3]],
    tets: &[[usize; 10]],
    elem_gp_sig_and_w: &[Option<Tet10GaussStressSample>],
    node_sig: &[[f64; 6]],
    poissons_ratio: f64,
) -> FemQualityReport {
    const TET10_EDGE_PAIRS: [(usize, usize); 6] = [(0, 1), (1, 2), (0, 2), (0, 3), (2, 3), (1, 3)];
    let sqrt5 = 5.0_f64.sqrt();
    let alpha = (5.0 + 3.0 * sqrt5) / 20.0;
    let beta = (5.0 - sqrt5) / 20.0;
    let gp_l: [[f64; 4]; 4] = [
        [alpha, beta, beta, beta],
        [beta, alpha, beta, beta],
        [beta, beta, alpha, beta],
        [beta, beta, beta, alpha],
    ];
    let mut n_gp = [[0.0_f64; 10]; 4];
    for (g, l) in gp_l.iter().enumerate() {
        for i in 0..4 {
            n_gp[g][i] = l[i] * (2.0 * l[i] - 1.0);
        }
        for (e_idx, &(a, b)) in TET10_EDGE_PAIRS.iter().enumerate() {
            n_gp[g][4 + e_idx] = 4.0 * l[a] * l[b];
        }
    }

    let nu_eff = if poissons_ratio.is_finite() && poissons_ratio > -0.99 && poissons_ratio < 0.499 {
        poissons_ratio
    } else {
        0.3
    };
    let energy_norm_sq = |s: &[f64; 6]| -> f64 {
        let normal_sq = s[0] * s[0] + s[1] * s[1] + s[2] * s[2];
        let cross = s[0] * s[1] + s[1] * s[2] + s[2] * s[0];
        let shear_sq = s[3] * s[3] + s[4] * s[4] + s[5] * s[5];
        (normal_sq - 2.0 * nu_eff * cross + 2.0 * (1.0 + nu_eff) * shear_sq).max(0.0)
    };

    let mut min_sj = 1.0_f64;
    let mut sum_sj = 0.0_f64;
    let mut max_ar = 1.0_f64;
    let mut min_dih = 180.0_f64;
    let mut inverted = 0usize;
    let mut degen = 0usize;

    let mut err_energy_sq = 0.0_f64;
    let mut ref_energy_sq = 0.0_f64;
    let mut evaluated_gp_elems = 0usize;

    for (eidx, tet) in tets.iter().enumerate() {
        if tet.iter().any(|&ni| ni >= nodes.len()) {
            degen += 1;
            min_sj = min_sj.min(0.0);
            min_dih = 0.0;
            continue;
        }
        let p = [nodes[tet[0]], nodes[tet[1]], nodes[tet[2]], nodes[tet[3]]];
        let (sj, ar, dih, is_inv) = tet4_element_quality(p);
        let gp_entry = elem_gp_sig_and_w.get(eidx);
        let quad_inv = matches!(gp_entry, Some(None));
        if is_inv || quad_inv {
            inverted += 1;
        }
        if sj < 0.05 || !ar.is_finite() || quad_inv {
            degen += 1;
        }
        min_sj = min_sj.min(sj);
        sum_sj += sj;
        if ar.is_finite() {
            max_ar = max_ar.max(ar);
        } else {
            max_ar = f64::INFINITY;
        }
        min_dih = min_dih.min(dih);

        if let Some(Some((gp_sig, gp_w))) = gp_entry {
            if tet.iter().all(|&ni| ni < node_sig.len()) {
                evaluated_gp_elems += 1;
                for g in 0..4 {
                    let w = gp_w[g];
                    if !w.is_finite() || w <= 0.0 {
                        continue;
                    }
                    let mut sig_rec = [0.0_f64; 6];
                    for a in 0..10 {
                        let na = n_gp[g][a];
                        let ns = &node_sig[tet[a]];
                        for k in 0..6 {
                            sig_rec[k] += na * ns[k];
                        }
                    }
                    let mut diff = [0.0_f64; 6];
                    for k in 0..6 {
                        diff[k] = sig_rec[k] - gp_sig[g][k];
                    }
                    err_energy_sq += w * energy_norm_sq(&diff);
                    ref_energy_sq += w * energy_norm_sq(&sig_rec);
                }
            }
        }
    }

    let zz_pct = if tets.is_empty() {
        0.0
    } else if evaluated_gp_elems == 0 {
        f64::NAN
    } else if ref_energy_sq > 1e-18 {
        (err_energy_sq / ref_energy_sq).sqrt() * 100.0
    } else {
        0.0
    };

    let mut warnings = Vec::new();
    if inverted > 0 {
        warnings.push(format!(
            "{inverted} invertierte Tet10-Elemente (negativer Jacobian)"
        ));
    }
    if !tets.is_empty() && min_sj < 0.1 {
        warnings.push(format!(
            "Schlechte Elementform: min. Scaled Jacobian = {min_sj:.3} (< 0.10)"
        ));
    }
    if !tets.is_empty() && max_ar > 20.0 {
        warnings.push(format!(
            "Hohes Seitenverhältnis: max. Aspect Ratio = {max_ar:.1} (> 20)"
        ));
    }
    if !tets.is_empty() && min_dih < 5.0 {
        warnings.push(format!(
            "Spitzer Diederwinkel: min. Dihedral = {min_dih:.2} deg (< 5 deg)"
        ));
    }
    if !zz_pct.is_finite() {
        warnings.push("Tet10 ZZ-Spannungsfehler konnte nicht berechnet werden (fehlende Gauss-Punkt-Spannungen).".into());
    }

    FemQualityReport {
        num_elements: tets.len(),
        min_scaled_jacobian: if tets.is_empty() { 0.0 } else { min_sj },
        mean_scaled_jacobian: if tets.is_empty() {
            0.0
        } else {
            sum_sj / (tets.len() as f64)
        },
        max_aspect_ratio: max_ar,
        min_dihedral_deg: if tets.is_empty() { 0.0 } else { min_dih },
        inverted_elements: inverted,
        degenerate_elements: degen,
        zz_stress_error_pct: zz_pct,
        warnings,
    }
}

/// Generates a structured 1-click FEM Engineering Nachweis Report (static linear-elastic $R_{p0,2}$
/// yield check only — does NOT claim FKM-Richtlinie compliance) in clean Markdown + standalone
/// Vector PDF 1.4 bytes. Blocks `"BESTANDEN"` if any input is invalid or mesh quality reports
/// inverted/degenerate-zero elements or non-finite ZZ stress error.
pub fn generate_fem_nachweis_report(
    part_name: &str,
    material_name: &str,
    yield_mpa: f64,
    max_von_mises_mpa: f64,
    max_displacement_mm: f64,
    solver_label: &str,
    quality: Option<&FemQualityReport>,
) -> (String, Vec<u8>) {
    generate_fem_nachweis_report_verified(
        part_name,
        material_name,
        yield_mpa,
        max_von_mises_mpa,
        max_displacement_mm,
        solver_label,
        true,
        quality,
    )
}

/// Generates a structured 1-click FEM Engineering Nachweis Report with explicit numerical
/// invariant gating (`invariants_ok`). Blocks `"BESTANDEN"` whenever `invariants_ok` is `false`,
/// inputs are invalid, or `quality` reports `inverted_elements > 0` / invalid quality metrics.
#[allow(clippy::too_many_arguments)]
pub fn generate_fem_nachweis_report_verified(
    part_name: &str,
    material_name: &str,
    yield_mpa: f64,
    max_von_mises_mpa: f64,
    max_displacement_mm: f64,
    solver_label: &str,
    invariants_ok: bool,
    quality: Option<&FemQualityReport>,
) -> (String, Vec<u8>) {
    let invalid_inputs = !max_von_mises_mpa.is_finite()
        || !max_displacement_mm.is_finite()
        || !yield_mpa.is_finite()
        || yield_mpa <= 0.0
        || max_von_mises_mpa <= 0.0
        || max_displacement_mm < 0.0;
    let quality_blocked = quality.is_some_and(|q| {
        q.inverted_elements > 0
            || q.num_elements == 0
            || !q.min_scaled_jacobian.is_finite()
            || q.min_scaled_jacobian <= 0.0
            || !q.zz_stress_error_pct.is_finite()
            || q.zz_stress_error_pct < 0.0
    });
    let (sf, verdict) = if invalid_inputs {
        (
            0.0,
            "NICHT BESTANDEN / UNGUELTIG (ungueltige oder fehlgeschlagene FEM-Ergebnisse)",
        )
    } else {
        let sf_val = (yield_mpa / max_von_mises_mpa).min(999.0);
        let v = if !invariants_ok && quality_blocked {
            "UNGUELTIG / BLOCKIERT (numerische Invarianten und Netzqualitaet verletzt)"
        } else if !invariants_ok {
            "UNGUELTIG / BLOCKIERT (numerische Invarianten/Gleichgewicht nicht erfuellt)"
        } else if quality_blocked {
            "UNGUELTIG / BLOCKIERT (invertierte Elemente oder ungueltige Netzqualitaet)"
        } else if sf_val >= 1.5 {
            "BESTANDEN (statischer linear-elastischer Rp0,2-Streckgrenzenvergleich, S >= 1,5)"
        } else if sf_val >= 1.0 {
            "GRENZWERTIG (1,0 <= S < 1,5 - statischer Rp0,2-Vergleich, Nachrechnung empfohlen)"
        } else {
            "NICHT BESTANDEN (S < 1,0 - statische Streckgrenze Rp0,2 ueberschritten)"
        };
        (sf_val, v)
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
    let _ = writeln!(
        md,
        "- **Geltungsbereich:** Statischer linear-elastischer Vergleich Rp0,2 / sigma_vM; ersetzt keinen genormten Dauerfestigkeits- oder Regelwerksnachweis."
    );
    if let Some(q) = quality {
        let _ = writeln!(
            md,
            "- **Netzqualitaet:** {} Elemente | Invertiert {} | Min Scaled Jacobian {:.3} | Mean {:.3} | Max AR {:.2} | ZZ-Fehler {:.2}%",
            q.num_elements,
            q.inverted_elements,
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

    #[test]
    fn nachweis_rejects_nan_and_zero_vm_modal_filters_zero_mass_dofs_and_rbe3_overturning_moment() {
        // 1. generate_fem_nachweis_report MUST reject NaN or 0.0 MPa failed runs!
        for (vm, disp, yld) in [
            (0.0, 0.0, 650.0),
            (f64::NAN, 0.05, 650.0),
            (120.0, f64::NAN, 650.0),
            (120.0, 0.02, 0.0),
        ] {
            let (md, _pdf) =
                generate_fem_nachweis_report("DefektTest", "42CrMo4", yld, vm, disp, "LDL^T", None);
            assert!(
                md.contains("NICHT BESTANDEN / UNGUELTIG") && md.contains("0.00"),
                "Invalid Nachweis inputs ({vm}, {disp}, {yld}) must NEVER pass, got:\n{md}"
            );
        }

        // 2. solve_modal_shift_invert_ldlt with zero-mass Dirichlet DOFs must emit ZERO 0.0 Hz ghost modes!
        let k_dirichlet = SparseSymCsc::from_triplets(
            6,
            &[
                (0, 0, 1.0),
                (1, 1, 1.0),
                (2, 2, 1.0),
                (3, 3, 4000.0),
                (3, 4, -500.0),
                (4, 4, 9000.0),
                (5, 5, 16000.0),
            ],
        );
        let mass_dirichlet = [0.0, 0.0, 0.0, 1.0e-3, 1.0e-3, 1.0e-3];
        let modes = solve_modal_shift_invert_ldlt(&k_dirichlet, &mass_dirichlet, 6)
            .expect("modal with zero-mass Dirichlet DOFs");
        assert_eq!(modes.len(), 3, "Only 3 physical positive-mass modes exist");
        for (f_hz, shape) in &modes {
            assert!(
                *f_hz > 10.0,
                "Ghost 0.0 Hz Dirichlet mode leaked: f={f_hz} Hz"
            );
            assert!(
                shape[0].abs() < 1e-12 && shape[1].abs() < 1e-12 && shape[2].abs() < 1e-12,
                "Dirichlet DOFs must stay fixed at 0 in mode shape"
            );
        }

        // 3. Asymmetric cloud + offset remote origin: exact force & 3D moment equilibrium!
        let asym_nodes = vec![
            [10.0, 0.0, 0.0],
            [14.0, 3.0, 0.0],
            [12.0, -2.0, 0.0],
            [-4.0, 8.0, 0.0],
            [-3.0, -6.0, 0.0],
        ];
        let idxs = vec![0, 1, 2, 3, 4];
        let origin = [0.0, 0.0, 150.0]; // 150 mm remote lever arm along +Z!
        let rload = RemoteTorqueLoad {
            face_id: 1,
            axis_origin: origin,
            axis_dir: [0.0, 0.0, 1.0],
            torque_nm: 25.0, // 25,000 N*mm around Z
            force_n: [100.0, -40.0, 50.0],
        };
        let mut rhs = vec![0.0; 15];
        assemble_remote_torque_nodal_forces(&rload, &asym_nodes, &idxs, &mut rhs);
        let mut sf = [0.0; 3];
        let mut sm = [0.0; 3];
        for i in 0..5 {
            let f = [rhs[3 * i], rhs[3 * i + 1], rhs[3 * i + 2]];
            let r = [
                asym_nodes[i][0] - origin[0],
                asym_nodes[i][1] - origin[1],
                asym_nodes[i][2] - origin[2],
            ];
            for k in 0..3 {
                sf[k] += f[k];
            }
            sm[0] += r[1] * f[2] - r[2] * f[1];
            sm[1] += r[2] * f[0] - r[0] * f[2];
            sm[2] += r[0] * f[1] - r[1] * f[0];
        }
        assert!(
            (sf[0] - 100.0).abs() < 1e-8
                && (sf[1] + 40.0).abs() < 1e-8
                && (sf[2] - 50.0).abs() < 1e-8,
            "Asymmetric torque must not induce spurious net force: sf={sf:?}"
        );
        assert!(
            sm[0].abs() < 1e-6 && sm[1].abs() < 1e-6 && (sm[2] - 25_000.0).abs() < 1e-5,
            "Moment about remote origin must equal pure applied torque [0, 0, 25000], got sm={sm:?}"
        );
    }

    #[test]
    fn repro_v19_7_nachweis_no_unsupported_fkm_claim_and_blocks_inverted_elements() {
        let (md_ok, _pdf_ok) = generate_fem_nachweis_report(
            "Spannflansch_DN110",
            "42CrMo4",
            650.0,
            185.0,
            0.042,
            "Conformal Tet10",
            None,
        );
        assert!(
            !md_ok.contains("FKM"),
            "Nachweis report must NOT claim unsupported FKM-Richtlinie compliance:\n{md_ok}"
        );
        assert!(md_ok.contains("BESTANDEN"));

        let bad_quality = FemQualityReport {
            num_elements: 100,
            min_scaled_jacobian: -0.25,
            mean_scaled_jacobian: 0.65,
            max_aspect_ratio: 4.5,
            min_dihedral_deg: 18.0,
            inverted_elements: 2,
            degenerate_elements: 2,
            zz_stress_error_pct: 6.5,
            warnings: vec!["2 invertierte Elemente".into()],
        };
        let (md_inv, _pdf_inv) = generate_fem_nachweis_report(
            "InvertierterFlansch",
            "42CrMo4",
            650.0,
            120.0, // High nominal SF = 5.42, yet mesh has inverted elements!
            0.02,
            "Conformal Tet10",
            Some(&bad_quality),
        );
        assert!(
            !md_inv.contains("BESTANDEN"),
            "Nachweis report MUST block BESTANDEN when inverted_elements > 0:\n{md_inv}"
        );

        let (md_fail_inv, _pdf_fail_inv) = generate_fem_nachweis_report_verified(
            "GleichgewichtsFehler",
            "42CrMo4",
            650.0,
            120.0,
            0.02,
            "Conformal Tet10",
            false,
            None,
        );
        assert!(
            !md_fail_inv.contains("BESTANDEN") && md_fail_inv.contains("UNGUELTIG"),
            "Nachweis report MUST block BESTANDEN when numerical invariants failed:\n{md_fail_inv}"
        );

        // Verify Tet10 ZZ estimator: exact constant stress -> 0%, discontinuous stress -> genuine >0%
        let tet10_nodes = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [0.5, 0.0, 0.0],
            [0.5, 0.5, 0.0],
            [0.0, 0.5, 0.0],
            [0.0, 0.0, 0.5],
            [0.0, 0.5, 0.5],
            [0.5, 0.0, 0.5],
        ];
        let tet10 = [[0, 1, 2, 3, 4, 5, 6, 7, 8, 9]];
        let const_sig = [100.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let q_const = compute_tet10_quality_and_zz_error(
            &tet10_nodes,
            &tet10,
            &[Some(([const_sig; 4], [1.0 / 24.0; 4]))],
            &[const_sig; 10],
            0.3,
        );
        assert!(
            q_const.zz_stress_error_pct.abs() < 1e-9,
            "Constant stress field must have ~0% Tet10 ZZ error, got {}",
            q_const.zz_stress_error_pct
        );
        let disc_gp = [
            [120.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [80.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [110.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [90.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        ];
        let q_grad = compute_tet10_quality_and_zz_error(
            &tet10_nodes,
            &tet10,
            &[Some((disc_gp, [1.0 / 24.0; 4]))],
            &[const_sig; 10],
            0.3,
        );
        assert!(
            q_grad.zz_stress_error_pct > 10.0 && q_grad.zz_stress_error_pct < 25.0,
            "Discontinuous GP stress vs recovered nodal average must report genuine ~15.8% ZZ error, got {}",
            q_grad.zz_stress_error_pct
        );
    }
}
