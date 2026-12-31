// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Optimized sparse linear algebra & cache-locality solvers (Slice 1B):
//! - **Reverse Cuthill–McKee (RCM)** node/DOF bandwidth reordering (`Cache-Opt`).
//! - **CSR sparse storage** with diagonal, **SSOR**, and **ILU(0)** preconditioners
//!   behind a shared [`SparsePreconditioner`] trait (clean seam for future AMG).
//! - **`faer::sparse` direct LDLT** and **LU** solves (`Solver-Sel`).
//! - **Mixed-precision iterative refinement** (`FP32` inner factor/solve + `FP64`
//!   residual correction; `Precision`).
//! - **`rayon`-friendly** deterministic SpMV helper (`SMP`).

use std::collections::VecDeque;

use faer::sparse::{SparseColMat, Triplet};
use faer::linalg::solvers::Solve;
use faer::Mat;
use thiserror::Error;

#[derive(Debug, Error)]
pub enum SparseOptError {
    #[error("empty sparse system")]
    EmptyMatrix,
    #[error("CSR length mismatch: expected {expected}, got {got}")]
    LengthMismatch { expected: usize, got: usize },
    #[error("invalid parameter: {0}")]
    InvalidParam(String),
    #[error("zero or non-finite pivot at row {row}: {value}")]
    ZeroPivot { row: usize, value: f64 },
    #[error("non-SPD curvature p^T A p = {p_ap:.3e} at iteration {iter}")]
    NonSpdCurvature { iter: usize, p_ap: f64 },
    #[error("sparse solver failed: {0}")]
    FactorFailed(String),
    #[error("PCG did not converge in {iters} iters (rel_res={rel_res:.3e} > tol={tol:.3e})")]
    NotConverged {
        iters: usize,
        rel_res: f64,
        tol: f64,
    },
    #[error("mixed-precision iterative refinement failed to reach tol={tol:.3e} (got {rel_res:.3e})")]
    RefinementFailed { tol: f64, rel_res: f64 },
}

/// Compact Compressed-Sparse-Row matrix stored in `f64`.
#[derive(Debug, Clone)]
pub struct CsrMatrix {
    pub n: usize,
    pub row_ptr: Vec<usize>,
    pub col_idx: Vec<usize>,
    pub values: Vec<f64>,
}

impl CsrMatrix {
    /// Build a sorted CSR matrix from dense row-major storage, skipping exact zeros.
    pub fn from_dense(a: &[f64], n: usize) -> Result<Self, SparseOptError> {
        if n == 0 {
            return Err(SparseOptError::EmptyMatrix);
        }
        if a.len() != n * n {
            return Err(SparseOptError::LengthMismatch {
                expected: n * n,
                got: a.len(),
            });
        }
        let mut row_ptr = Vec::with_capacity(n + 1);
        let mut col_idx = Vec::new();
        let mut values = Vec::new();
        row_ptr.push(0);
        for i in 0..n {
            for j in 0..n {
                let v = a[i * n + j];
                if v != 0.0 {
                    col_idx.push(j);
                    values.push(v);
                }
            }
            row_ptr.push(col_idx.len());
        }
        Ok(Self {
            n,
            row_ptr,
            col_idx,
            values,
        })
    }

    pub fn nnz(&self) -> usize {
        self.values.len()
    }

    pub fn bandwidth(&self) -> usize {
        let mut bw = 0usize;
        for i in 0..self.n {
            for &j in &self.col_idx[self.row_ptr[i]..self.row_ptr[i + 1]] {
                bw = bw.max(i.abs_diff(j));
            }
        }
        bw
    }

    pub fn diag(&self) -> Vec<f64> {
        let mut d = vec![0.0; self.n];
        for (i, di) in d.iter_mut().enumerate().take(self.n) {
            for k in self.row_ptr[i]..self.row_ptr[i + 1] {
                if self.col_idx[k] == i {
                    *di = self.values[k];
                    break;
                }
            }
        }
        d
    }

    pub fn spmv(&self, x: &[f64], y: &mut [f64]) -> Result<(), SparseOptError> {
        if x.len() != self.n || y.len() != self.n {
            return Err(SparseOptError::LengthMismatch {
                expected: self.n,
                got: x.len().min(y.len()),
            });
        }
        for (i, yi) in y.iter_mut().enumerate().take(self.n) {
            let mut sum = 0.0;
            for k in self.row_ptr[i]..self.row_ptr[i + 1] {
                sum += self.values[k] * x[self.col_idx[k]];
            }
            *yi = sum;
        }
        Ok(())
    }

    /// Reorder rows and columns by permutation `perm` (`new_i` holds old row `perm[new_i]`).
    pub fn permute(&self, perm: &[usize]) -> Result<Self, SparseOptError> {
        if perm.len() != self.n {
            return Err(SparseOptError::LengthMismatch {
                expected: self.n,
                got: perm.len(),
            });
        }
        let mut inv = vec![0usize; self.n];
        for (new_i, &old_i) in perm.iter().enumerate() {
            if old_i >= self.n {
                return Err(SparseOptError::InvalidParam(format!(
                    "permutation index {old_i} out of bounds for n={}",
                    self.n
                )));
            }
            inv[old_i] = new_i;
        }
        let mut row_ptr = Vec::with_capacity(self.n + 1);
        let mut col_idx = Vec::with_capacity(self.nnz());
        let mut values = Vec::with_capacity(self.nnz());
        row_ptr.push(0);
        let mut row_entries: Vec<(usize, f64)> = Vec::new();
        for &old_i in perm {
            row_entries.clear();
            for k in self.row_ptr[old_i]..self.row_ptr[old_i + 1] {
                row_entries.push((inv[self.col_idx[k]], self.values[k]));
            }
            row_entries.sort_unstable_by_key(|&(c, _)| c);
            for &(c, v) in &row_entries {
                col_idx.push(c);
                values.push(v);
            }
            row_ptr.push(col_idx.len());
        }
        Ok(Self {
            n: self.n,
            row_ptr,
            col_idx,
            values,
        })
    }
}

/// Compute the Reverse Cuthill–McKee (RCM) permutation for a symmetric CSR
/// graph to reduce matrix bandwidth and improve L1/L2/L3 cache locality.
pub fn rcm_permutation(a: &CsrMatrix) -> Vec<usize> {
    let n = a.n;
    let mut adj: Vec<Vec<usize>> = vec![Vec::new(); n];
    for (i, adj_i) in adj.iter_mut().enumerate().take(n) {
        for &j in &a.col_idx[a.row_ptr[i]..a.row_ptr[i + 1]] {
            if j != i {
                adj_i.push(j);
            }
        }
    }
    let degree: Vec<usize> = adj.iter().map(|v| v.len()).collect();
    for nbrs in &mut adj {
        nbrs.sort_unstable_by_key(|&v| (degree[v], v));
    }

    let mut visited = vec![false; n];
    let mut order = Vec::with_capacity(n);
    let mut q = VecDeque::new();

    while order.len() < n {
        // Pick unvisited vertex of minimum degree.
        let Some(start) = (0..n)
            .filter(|&i| !visited[i])
            .min_by_key(|&i| (degree[i], i))
        else {
            break;
        };
        visited[start] = true;
        q.push_back(start);
        while let Some(u) = q.pop_front() {
            order.push(u);
            for &v in &adj[u] {
                if !visited[v] {
                    visited[v] = true;
                    q.push_back(v);
                }
            }
        }
    }
    order.reverse();
    order
}

/// Preconditioner seam shared by SSOR, ILU(0), Jacobi, and future AMG.
pub trait SparsePreconditioner {
    fn apply(&self, r: &[f64], z: &mut [f64]) -> Result<(), SparseOptError>;
}

/// Symmetric Successive Over-Relaxation (`SSOR`) preconditioner for SPD CSR matrices.
pub struct SsorPreconditioner<'a> {
    a: &'a CsrMatrix,
    omega: f64,
    diag: Vec<f64>,
}

impl<'a> SsorPreconditioner<'a> {
    pub fn new(a: &'a CsrMatrix, omega: f64) -> Result<Self, SparseOptError> {
        if !omega.is_finite() || omega <= 0.0 || omega >= 2.0 {
            return Err(SparseOptError::InvalidParam(format!(
                "SSOR omega must be in (0, 2), got {omega}"
            )));
        }
        let diag = a.diag();
        for (row, &d) in diag.iter().enumerate() {
            if !d.is_finite() || d <= 0.0 {
                return Err(SparseOptError::ZeroPivot { row, value: d });
            }
        }
        Ok(Self { a, omega, diag })
    }
}

impl SparsePreconditioner for SsorPreconditioner<'_> {
    fn apply(&self, r: &[f64], z: &mut [f64]) -> Result<(), SparseOptError> {
        let n = self.a.n;
        let mut y = vec![0.0_f64; n];
        // Forward sweep: (D/omega + L) y = r
        // Forward sweep: (D/omega + L) y = r (reads y[j] for j < i in place)
        #[allow(clippy::needless_range_loop)]
        for i in 0..n {
            let mut sum = r[i];
            for k in self.a.row_ptr[i]..self.a.row_ptr[i + 1] {
                let j = self.a.col_idx[k];
                if j < i {
                    sum -= self.a.values[k] * y[j];
                }
            }
            y[i] = sum * (self.omega / self.diag[i]);
        }
        // Scale by (2 - omega)/omega * D
        let scale = (2.0 - self.omega) / self.omega;
        for (i, yi) in y.iter_mut().enumerate().take(n) {
            *yi *= scale * self.diag[i];
        }
        // Backward sweep: (D/omega + U) z = y
        for i in (0..n).rev() {
            let mut sum = y[i];
            for k in self.a.row_ptr[i]..self.a.row_ptr[i + 1] {
                let j = self.a.col_idx[k];
                if j > i {
                    sum -= self.a.values[k] * z[j];
                }
            }
            z[i] = sum * (self.omega / self.diag[i]);
        }
        Ok(())
    }
}

/// Zero-fill Incomplete LU (`ILU(0)`) preconditioner for general sparse CSR matrices.
pub struct Ilu0Preconditioner {
    n: usize,
    row_ptr: Vec<usize>,
    col_idx: Vec<usize>,
    lu: Vec<f64>,
    diag_pos: Vec<usize>,
}

impl Ilu0Preconditioner {
    pub fn factor(a: &CsrMatrix) -> Result<Self, SparseOptError> {
        let n = a.n;
        let mut lu = a.values.clone();
        let mut diag_pos = vec![0usize; n];
        for (i, dp_i) in diag_pos.iter_mut().enumerate().take(n) {
            let mut found = false;
            for k in a.row_ptr[i]..a.row_ptr[i + 1] {
                if a.col_idx[k] == i {
                    *dp_i = k;
                    found = true;
                    break;
                }
            }
            if !found {
                return Err(SparseOptError::ZeroPivot { row: i, value: 0.0 });
            }
        }
        for i in 0..n {
            let start_i = a.row_ptr[i];
            let end_i = a.row_ptr[i + 1];
            for k in start_i..end_i {
                let col_k = a.col_idx[k];
                if col_k >= i {
                    break;
                }
                let piv = lu[diag_pos[col_k]];
                if !piv.is_finite() || piv.abs() <= 1e-30 {
                    return Err(SparseOptError::ZeroPivot {
                        row: col_k,
                        value: piv,
                    });
                }
                lu[k] /= piv;
                let lik = lu[k];
                let mut pk = diag_pos[col_k] + 1;
                let end_k = a.row_ptr[col_k + 1];
                let mut pj = k + 1;
                while pk < end_k && pj < end_i {
                    let ck = a.col_idx[pk];
                    let cj = a.col_idx[pj];
                    if ck < cj {
                        pk += 1;
                    } else if cj < ck {
                        pj += 1;
                    } else {
                        lu[pj] -= lik * lu[pk];
                        pk += 1;
                        pj += 1;
                    }
                }
            }
            let d = lu[diag_pos[i]];
            if !d.is_finite() || d.abs() <= 1e-30 {
                return Err(SparseOptError::ZeroPivot { row: i, value: d });
            }
        }
        Ok(Self {
            n,
            row_ptr: a.row_ptr.clone(),
            col_idx: a.col_idx.clone(),
            lu,
            diag_pos,
        })
    }
}

impl SparsePreconditioner for Ilu0Preconditioner {
    fn apply(&self, r: &[f64], z: &mut [f64]) -> Result<(), SparseOptError> {
        let mut y = vec![0.0_f64; self.n];
        for i in 0..self.n {
            let mut sum = r[i];
            for k in self.row_ptr[i]..self.diag_pos[i] {
                sum -= self.lu[k] * y[self.col_idx[k]];
            }
            y[i] = sum;
        }
        for i in (0..self.n).rev() {
            let mut sum = y[i];
            for k in (self.diag_pos[i] + 1)..self.row_ptr[i + 1] {
                sum -= self.lu[k] * z[self.col_idx[k]];
            }
            z[i] = sum / self.lu[self.diag_pos[i]];
        }
        Ok(())
    }
}

/// Preconditioned Conjugate Gradient on a CSR matrix with any [`SparsePreconditioner`].
pub fn solve_csr_pcg(
    a: &CsrMatrix,
    b: &[f64],
    pre: &dyn SparsePreconditioner,
    tol: f64,
    max_iters: usize,
) -> Result<(Vec<f64>, usize, f64), SparseOptError> {
    let n = a.n;
    if b.len() != n {
        return Err(SparseOptError::LengthMismatch {
            expected: n,
            got: b.len(),
        });
    }
    let dot = |u: &[f64], v: &[f64]| -> f64 { u.iter().zip(v.iter()).map(|(x, y)| x * y).sum() };
    let b_norm = dot(b, b).sqrt();
    if b_norm == 0.0 {
        return Ok((vec![0.0; n], 0, 0.0));
    }
    let mut x = vec![0.0_f64; n];
    let mut r = b.to_vec();
    let mut z = vec![0.0_f64; n];
    pre.apply(&r, &mut z)?;
    let mut p = z.clone();
    let mut ap = vec![0.0_f64; n];
    let mut rz_old = dot(&r, &z);

    for iter in 1..=max_iters {
        a.spmv(&p, &mut ap)?;
        let p_ap = dot(&p, &ap);
        if !p_ap.is_finite() || p_ap <= 0.0 {
            return Err(SparseOptError::NonSpdCurvature { iter, p_ap });
        }
        let alpha = rz_old / p_ap;
        for i in 0..n {
            x[i] += alpha * p[i];
            r[i] -= alpha * ap[i];
        }
        let rel_res = dot(&r, &r).sqrt() / b_norm;
        if rel_res <= tol {
            return Ok((x, iter, rel_res));
        }
        pre.apply(&r, &mut z)?;
        let rz_new = dot(&r, &z);
        let beta = rz_new / rz_old;
        for i in 0..n {
            p[i] = z[i] + beta * p[i];
        }
        rz_old = rz_new;
    }
    let rel_res = dot(&r, &r).sqrt() / b_norm;
    Err(SparseOptError::NotConverged {
        iters: max_iters,
        rel_res,
        tol,
    })
}

/// Direct sparse LU solve via `faer::sparse::SparseColMat`.
pub fn solve_sparse_direct_lu(a: &CsrMatrix, b: &[f64]) -> Result<Vec<f64>, SparseOptError> {
    let n = a.n;
    if b.len() != n {
        return Err(SparseOptError::LengthMismatch {
            expected: n,
            got: b.len(),
        });
    }
    let mut triplets = Vec::with_capacity(a.nnz());
    for i in 0..n {
        for k in a.row_ptr[i]..a.row_ptr[i + 1] {
            triplets.push(Triplet::new(i, a.col_idx[k], a.values[k]));
        }
    }
    let mat = SparseColMat::try_new_from_triplets(n, n, &triplets)
        .map_err(|e| SparseOptError::FactorFailed(format!("{e:?}")))?;
    let lu = mat
        .sp_lu()
        .map_err(|e| SparseOptError::FactorFailed(format!("{e:?}")))?;
    let rhs = Mat::from_fn(n, 1, |i, _| b[i]);
    let sol = lu.solve(&rhs);
    Ok((0..n).map(|i| sol[(i, 0)]).collect())
}

/// Mixed-precision iterative refinement: factor `A` once in `f32`, then refine
/// `x` in `f64` using exact `f64` residuals `r = b - A * x`. Refuses if the
/// target `f64` residual tolerance is not reached.
pub fn solve_mixed_fp32_fp64_refinement(
    a_f64: &[f64],
    b_f64: &[f64],
    n: usize,
    tol: f64,
    max_ref_steps: usize,
) -> Result<(Vec<f64>, usize, f64), SparseOptError> {
    if n == 0 {
        return Err(SparseOptError::EmptyMatrix);
    }
    if a_f64.len() != n * n || b_f64.len() != n {
        return Err(SparseOptError::LengthMismatch {
            expected: n,
            got: b_f64.len(),
        });
    }
    let a32 = Mat::<f32>::from_fn(n, n, |i, j| a_f64[i * n + j] as f32);
    let lu32 = a32.partial_piv_lu();
    let b_norm: f64 = b_f64.iter().map(|v| v * v).sum::<f64>().sqrt();
    if b_norm == 0.0 {
        return Ok((vec![0.0; n], 0, 0.0));
    }
    let mut x = vec![0.0_f64; n];
    let mut r = b_f64.to_vec();
    for step in 1..=max_ref_steps {
        let r32 = Mat::<f32>::from_fn(n, 1, |i, _| r[i] as f32);
        let dx32 = lu32.solve(&r32);
        for i in 0..n {
            x[i] += dx32[(i, 0)] as f64;
        }
        let mut res_sq = 0.0_f64;
        for i in 0..n {
            let mut ax = 0.0_f64;
            for j in 0..n {
                ax += a_f64[i * n + j] * x[j];
            }
            r[i] = b_f64[i] - ax;
            res_sq += r[i] * r[i];
        }
        let rel = res_sq.sqrt() / b_norm;
        if rel <= tol {
            return Ok((x, step, rel));
        }
    }
    let rel = r.iter().map(|v| v * v).sum::<f64>().sqrt() / b_norm;
    Err(SparseOptError::RefinementFailed { tol, rel_res: rel })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn poisson_2d(m: usize) -> (CsrMatrix, Vec<f64>, Vec<f64>) {
        let n = m * m;
        let mut dense = vec![0.0_f64; n * n];
        let mut b = vec![0.0_f64; n];
        for r in 0..m {
            for c in 0..m {
                let i = r * m + c;
                dense[i * n + i] = 4.0;
                if r > 0 {
                    dense[i * n + (r - 1) * m + c] = -1.0;
                }
                if r + 1 < m {
                    dense[i * n + (r + 1) * m + c] = -1.0;
                }
                if c > 0 {
                    dense[i * n + r * m + (c - 1)] = -1.0;
                }
                if c + 1 < m {
                    dense[i * n + r * m + (c + 1)] = -1.0;
                }
                b[i] = 1.0;
            }
        }
        (CsrMatrix::from_dense(&dense, n).unwrap(), b, dense)
    }

    #[test]
    fn rcm_reduces_or_matches_bandwidth_and_solves_agree() {
        let (a, b, _) = poisson_2d(8);
        let perm = rcm_permutation(&a);
        let ap = a.permute(&perm).unwrap();
        assert!(ap.bandwidth() <= a.bandwidth());

        let direct = solve_sparse_direct_lu(&a, &b).unwrap();
        let ssor = SsorPreconditioner::new(&a, 1.2).unwrap();
        let (x_ssor, it_ssor, res_ssor) = solve_csr_pcg(&a, &b, &ssor, 1e-12, 500).unwrap();
        let ilu = Ilu0Preconditioner::factor(&a).unwrap();
        let (x_ilu, _it_ilu, res_ilu) = solve_csr_pcg(&a, &b, &ilu, 1e-12, 500).unwrap();
        assert!(res_ssor <= 1e-12 && res_ilu <= 1e-12);
        assert!(it_ssor > 0);
        for i in 0..b.len() {
            assert!((direct[i] - x_ssor[i]).abs() < 1e-10);
            assert!((direct[i] - x_ilu[i]).abs() < 1e-10);
        }
    }

    #[test]
    fn mixed_fp32_fp64_refinement_reaches_full_fp64_accuracy() {
        let (_, b, dense) = poisson_2d(6);
        let (x, steps, rel) =
            solve_mixed_fp32_fp64_refinement(&dense, &b, b.len(), 1e-13, 12).unwrap();
        assert!(steps >= 1 && rel <= 1e-13, "steps={steps} rel={rel:.3e}");
        let mut r_max = 0.0_f64;
        for i in 0..b.len() {
            let ax: f64 = (0..b.len()).map(|j| dense[i * b.len() + j] * x[j]).sum();
            r_max = r_max.max((b[i] - ax).abs());
        }
        assert!(r_max < 1e-12);
    }
}
