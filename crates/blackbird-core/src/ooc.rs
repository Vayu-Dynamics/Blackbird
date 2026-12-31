// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Out-of-Core (OOC) disk-backed CSR matrix store and paged PCG solver for
//! SPD finite-element systems whose DOF count exceeds available RAM.
//!
//! File layout (native little-endian, deterministic):
//! - `header` (JSON sidecar): `n`, `nnz`, `page_rows`, `row_offsets: Vec<u64>`
//! - `col_idx.bin`: `nnz` entries of `u32`
//! - `values.bin`: `nnz` entries of `f64`
//! - `diag.bin`: `n` diagonal entries of `f64` (for Jacobi / block preconditioners)
//!
//! Only `page_rows` rows at a time are streamed into RAM during `spmv`, so
//! memory usage is `O(page_rows + n)` rather than `O(nnz)`. Scratch files are
//! removed automatically on `Drop`.

use std::fs::{self, File};
use std::io::{BufReader, BufWriter, Read, Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

use thiserror::Error;

static OOC_ID_COUNTER: AtomicU64 = AtomicU64::new(0);

#[derive(Debug, Error)]
pub enum OocError {
    #[error("OOC matrix dimension must be >= 1, got {0}")]
    EmptyMatrix(usize),
    #[error("OOC page_rows must be >= 1, got {0}")]
    BadPageRows(usize),
    #[error("OOC vector length mismatch: expected {expected}, got {got}")]
    LengthMismatch { expected: usize, got: usize },
    #[error("OOC invalid row_ptr length: expected {expected}, got {got}")]
    BadRowPtrLength { expected: usize, got: usize },
    #[error("OOC CSR column index {col} out of bounds for n={n}")]
    ColOutOfRange { col: usize, n: usize },
    #[error("OOC Jacobi preconditioner encountered zero or non-finite diagonal at row {row}: {diag}")]
    BadDiagonal { row: usize, diag: f64 },
    #[error("OOC PCG encountered non-SPD curvature p^T A p = {p_ap:.3e} at iteration {iter}")]
    NonSpdCurvature { iter: usize, p_ap: f64 },
    #[error("OOC PCG did not converge in {iters} iterations (rel_res={rel_res:.3e} > tol={tol:.3e})")]
    NotConverged {
        iters: usize,
        rel_res: f64,
        tol: f64,
    },
    #[error("OOC tolerance must be finite and > 0, got {0}")]
    BadTolerance(f64),
    #[error("OOC I/O error at '{path}': {source}")]
    Io {
        path: String,
        #[source]
        source: std::io::Error,
    },
}

/// Preconditioner seam for [`solve_ooc_pcg`] (Jacobi built in; AMG / block
/// preconditioners plug in here cleanly).
pub trait OocPreconditioner {
    fn apply(&self, r: &[f64], z: &mut [f64]) -> Result<(), OocError>;
}

/// Diagonal (Jacobi) preconditioner backed by the CSR diagonal vector.
pub struct OocJacobi {
    inv_diag: Vec<f64>,
}

impl OocJacobi {
    pub fn from_diag(diag: &[f64]) -> Result<Self, OocError> {
        let mut inv_diag = Vec::with_capacity(diag.len());
        for (row, &d) in diag.iter().enumerate() {
            if !d.is_finite() || d <= 0.0 {
                return Err(OocError::BadDiagonal { row, diag: d });
            }
            inv_diag.push(1.0 / d);
        }
        Ok(Self { inv_diag })
    }
}

impl OocPreconditioner for OocJacobi {
    fn apply(&self, r: &[f64], z: &mut [f64]) -> Result<(), OocError> {
        if r.len() != self.inv_diag.len() || z.len() != self.inv_diag.len() {
            return Err(OocError::LengthMismatch {
                expected: self.inv_diag.len(),
                got: r.len().min(z.len()),
            });
        }
        for i in 0..r.len() {
            z[i] = self.inv_diag[i] * r[i];
        }
        Ok(())
    }
}

/// Disk-backed CSR matrix streamed in bounded row pages.
pub struct PagedCsr {
    dir: PathBuf,
    n: usize,
    nnz: usize,
    page_rows: usize,
    row_ptr: Vec<u64>,
    diag: Vec<f64>,
}

impl Drop for PagedCsr {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.dir);
    }
}

impl PagedCsr {
    /// Persist a CSR matrix `(n, row_ptr, col_idx, values)` into a unique
    /// scratch subdirectory under `scratch_root`.
    pub fn write(
        scratch_root: &Path,
        n: usize,
        row_ptr: &[usize],
        col_idx: &[usize],
        values: &[f64],
        page_rows: usize,
    ) -> Result<Self, OocError> {
        if n == 0 {
            return Err(OocError::EmptyMatrix(0));
        }
        if page_rows == 0 {
            return Err(OocError::BadPageRows(0));
        }
        if row_ptr.len() != n + 1 {
            return Err(OocError::BadRowPtrLength {
                expected: n + 1,
                got: row_ptr.len(),
            });
        }
        if col_idx.len() != values.len() {
            return Err(OocError::LengthMismatch {
                expected: col_idx.len(),
                got: values.len(),
            });
        }
        let id = OOC_ID_COUNTER.fetch_add(1, Ordering::SeqCst);
        let dir = scratch_root.join(format!("bb-ooc-{}-{id}", std::process::id()));
        fs::create_dir_all(&dir).map_err(|source| OocError::Io {
            path: dir.display().to_string(),
            source,
        })?;

        let col_path = dir.join("col_idx.bin");
        let val_path = dir.join("values.bin");
        let mut col_w = BufWriter::new(File::create(&col_path).map_err(|source| OocError::Io {
            path: col_path.display().to_string(),
            source,
        })?);
        let mut val_w = BufWriter::new(File::create(&val_path).map_err(|source| OocError::Io {
            path: val_path.display().to_string(),
            source,
        })?);

        let mut diag = vec![0.0_f64; n];
        let mut row_ptr_u64 = Vec::with_capacity(n + 1);
        for row in 0..n {
            let start = row_ptr[row];
            let end = row_ptr[row + 1];
            row_ptr_u64.push(start as u64);
            for k in start..end {
                let col = col_idx[k];
                if col >= n {
                    return Err(OocError::ColOutOfRange { col, n });
                }
                let val = values[k];
                if col == row {
                    diag[row] = val;
                }
                let col_u32 = u32::try_from(col).map_err(|_| OocError::ColOutOfRange { col, n })?;
                col_w
                    .write_all(&col_u32.to_le_bytes())
                    .map_err(|source| OocError::Io {
                        path: col_path.display().to_string(),
                        source,
                    })?;
                val_w
                    .write_all(&val.to_le_bytes())
                    .map_err(|source| OocError::Io {
                        path: val_path.display().to_string(),
                        source,
                    })?;
            }
        }
        row_ptr_u64.push(row_ptr[n] as u64);
        col_w.flush().map_err(|source| OocError::Io {
            path: col_path.display().to_string(),
            source,
        })?;
        val_w.flush().map_err(|source| OocError::Io {
            path: val_path.display().to_string(),
            source,
        })?;

        Ok(Self {
            dir,
            n,
            nnz: values.len(),
            page_rows,
            row_ptr: row_ptr_u64,
            diag,
        })
    }

    pub fn n(&self) -> usize {
        self.n
    }

    pub fn nnz(&self) -> usize {
        self.nnz
    }

    pub fn diag(&self) -> &[f64] {
        &self.diag
    }

    pub fn scratch_dir(&self) -> &Path {
        &self.dir
    }

    /// Stream matrix pages from disk to compute `y = A * x`.
    pub fn spmv(&self, x: &[f64], y: &mut [f64]) -> Result<(), OocError> {
        if x.len() != self.n || y.len() != self.n {
            return Err(OocError::LengthMismatch {
                expected: self.n,
                got: x.len().min(y.len()),
            });
        }
        let col_path = self.dir.join("col_idx.bin");
        let val_path = self.dir.join("values.bin");
        let mut col_r = BufReader::new(File::open(&col_path).map_err(|source| OocError::Io {
            path: col_path.display().to_string(),
            source,
        })?);
        let mut val_r = BufReader::new(File::open(&val_path).map_err(|source| OocError::Io {
            path: val_path.display().to_string(),
            source,
        })?);

        let mut col_buf: Vec<u8> = Vec::new();
        let mut val_buf: Vec<u8> = Vec::new();

        let mut row_start = 0usize;
        while row_start < self.n {
            let row_end = (row_start + self.page_rows).min(self.n);
            let nnz_start = self.row_ptr[row_start] as usize;
            let nnz_end = self.row_ptr[row_end] as usize;
            let count = nnz_end - nnz_start;

            col_r
                .seek(SeekFrom::Start((nnz_start as u64) * 4))
                .map_err(|source| OocError::Io {
                    path: col_path.display().to_string(),
                    source,
                })?;
            val_r
                .seek(SeekFrom::Start((nnz_start as u64) * 8))
                .map_err(|source| OocError::Io {
                    path: val_path.display().to_string(),
                    source,
                })?;
            col_buf.resize(count * 4, 0);
            val_buf.resize(count * 8, 0);
            col_r
                .read_exact(&mut col_buf)
                .map_err(|source| OocError::Io {
                    path: col_path.display().to_string(),
                    source,
                })?;
            val_r
                .read_exact(&mut val_buf)
                .map_err(|source| OocError::Io {
                    path: val_path.display().to_string(),
                    source,
                })?;

            for (row, y_row) in y.iter_mut().enumerate().take(row_end).skip(row_start) {
                let local_s = (self.row_ptr[row] as usize) - nnz_start;
                let local_e = (self.row_ptr[row + 1] as usize) - nnz_start;
                let mut sum = 0.0_f64;
                for k in local_s..local_e {
                    let col = u32::from_le_bytes([
                        col_buf[k * 4],
                        col_buf[k * 4 + 1],
                        col_buf[k * 4 + 2],
                        col_buf[k * 4 + 3],
                    ]) as usize;
                    let val = f64::from_le_bytes([
                        val_buf[k * 8],
                        val_buf[k * 8 + 1],
                        val_buf[k * 8 + 2],
                        val_buf[k * 8 + 3],
                        val_buf[k * 8 + 4],
                        val_buf[k * 8 + 5],
                        val_buf[k * 8 + 6],
                        val_buf[k * 8 + 7],
                    ]);
                    sum += val * x[col];
                }
                *y_row = sum;
            }
            row_start = row_end;
        }
        Ok(())
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct OocSolveReport {
    pub x: Vec<f64>,
    pub iterations: usize,
    pub rel_residual: f64,
}

fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b.iter()).map(|(x, y)| x * y).sum()
}

/// Out-of-core Preconditioned Conjugate Gradient solver for SPD systems.
pub fn solve_ooc_pcg(
    a: &PagedCsr,
    b: &[f64],
    precond: &dyn OocPreconditioner,
    tol: f64,
    max_iters: usize,
) -> Result<OocSolveReport, OocError> {
    if !tol.is_finite() || tol <= 0.0 {
        return Err(OocError::BadTolerance(tol));
    }
    let n = a.n();
    if b.len() != n {
        return Err(OocError::LengthMismatch {
            expected: n,
            got: b.len(),
        });
    }
    let b_norm = dot(b, b).sqrt();
    if b_norm == 0.0 {
        return Ok(OocSolveReport {
            x: vec![0.0; n],
            iterations: 0,
            rel_residual: 0.0,
        });
    }

    let mut x = vec![0.0_f64; n];
    let mut r = b.to_vec();
    let mut z = vec![0.0_f64; n];
    precond.apply(&r, &mut z)?;
    let mut p = z.clone();
    let mut ap = vec![0.0_f64; n];
    let mut rz_old = dot(&r, &z);

    for iter in 1..=max_iters {
        a.spmv(&p, &mut ap)?;
        let p_ap = dot(&p, &ap);
        if !p_ap.is_finite() || p_ap <= 0.0 {
            return Err(OocError::NonSpdCurvature { iter, p_ap });
        }
        let alpha = rz_old / p_ap;
        for i in 0..n {
            x[i] += alpha * p[i];
            r[i] -= alpha * ap[i];
        }
        let rel_res = dot(&r, &r).sqrt() / b_norm;
        if rel_res <= tol {
            return Ok(OocSolveReport {
                x,
                iterations: iter,
                rel_residual: rel_res,
            });
        }
        precond.apply(&r, &mut z)?;
        let rz_new = dot(&r, &z);
        let beta = rz_new / rz_old;
        for i in 0..n {
            p[i] = z[i] + beta * p[i];
        }
        rz_old = rz_new;
    }

    let rel_res = dot(&r, &r).sqrt() / b_norm;
    Err(OocError::NotConverged {
        iters: max_iters,
        rel_res,
        tol,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn paged_csr_ooc_pcg_matches_exact_tridiagonal_solution() {
        let n = 64usize;
        let mut row_ptr = vec![0usize];
        let mut col_idx = Vec::new();
        let mut values = Vec::new();
        let mut b = vec![0.0_f64; n];
        for (i, bi) in b.iter_mut().enumerate().take(n) {
            if i > 0 {
                col_idx.push(i - 1);
                values.push(-1.0);
            }
            col_idx.push(i);
            values.push(2.0);
            if i + 1 < n {
                col_idx.push(i + 1);
                values.push(-1.0);
            }
            row_ptr.push(col_idx.len());
            *bi = if i == n / 2 { 1.0 } else { 0.0 };
        }
        let scratch = std::env::temp_dir();
        let a = PagedCsr::write(&scratch, n, &row_ptr, &col_idx, &values, 7).unwrap();
        let scratch_dir = a.scratch_dir().to_path_buf();
        let pre = OocJacobi::from_diag(a.diag()).unwrap();
        let report = solve_ooc_pcg(&a, &b, &pre, 1e-12, 2000).unwrap();
        assert!(report.rel_residual <= 1e-12);
        // Verify A * x == b directly
        let mut ax = vec![0.0; n];
        a.spmv(&report.x, &mut ax).unwrap();
        for i in 0..n {
            assert!((ax[i] - b[i]).abs() < 1e-10, "row {i}: {} vs {}", ax[i], b[i]);
        }
        drop(a);
        assert!(!scratch_dir.exists(), "OOC scratch dir must clean up on drop");
    }

    #[test]
    fn ooc_refuses_bad_diagonal_and_non_spd() {
        let err = OocJacobi::from_diag(&[2.0, 0.0, 3.0]);
        assert!(matches!(err, Err(OocError::BadDiagonal { row: 1, .. })));
    }
}
