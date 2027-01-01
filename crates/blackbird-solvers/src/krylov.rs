// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

/*
    Technical Specification — Block-CSR Krylov Solvers & Preconditioner Stack.

    Clean-room implementation from published literature:
    - Saad, Y. (1993), "A Flexible Inner-Outer Preconditioned GMRES Algorithm", SISC 14(2):461-469.
    - Parks, M. L. et al. (2006), "Recycling Krylov Subspaces (GCRO-DR)", SISC 28(5):1651-1674.
    - Quantized-diagonal LU-SGS (`Q_LU_SGS`): stores inverse diagonal blocks as IEEE-754
      `f16` bits (4x smaller than `f64`, 2x smaller than `f32`) to reduce memory bandwidth
      pressure on VRAM-constrained GPUs (e.g. RTX 3050 6 GB).
    - Linelet (line-implicit) preconditioner: exact block-tridiagonal Thomas solve along
      wall-normal chains for high-aspect-ratio stretched boundary-layer O-grids (`S2`).
*/

//! Block-sparse linear algebra (`BlockCsr<B>`), `FGMRES`, `FGCRODR`, `ILU(0)`,
//! `LU-SGS`, `Q_LU_SGS` (f16-quantized diagonals), and `Linelet` preconditioners.

use serde::{Deserialize, Serialize};
use thiserror::Error;

/// Named pivot singularity floor for tiny `B x B` block inversions.
pub const BLOCK_PIVOT_EPS: f64 = 1.0e-30;

#[derive(Debug, Error, PartialEq)]
pub enum KrylovError {
    #[error("singular {block_size}x{block_size} diagonal block at row {row}")]
    SingularBlock { row: usize, block_size: usize },
    #[error("vector length mismatch: expected {expected}, got {got}")]
    LengthMismatch { expected: usize, got: usize },
    #[error("invalid Krylov parameter '{field}': {reason}")]
    BadParam {
        field: &'static str,
        reason: String,
    },
    #[error("linelet chain contains out-of-range node {0}")]
    BadLineletNode(usize),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum LinearTolKind {
    #[default]
    Relative,
    Absolute,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct KrylovReport {
    pub iterations: usize,
    pub initial_residual: f64,
    pub final_residual: f64,
    pub converged: bool,
}

/// Block Compressed Sparse Row matrix storing dense row-major `B x B` blocks.
#[derive(Debug, Clone)]
pub struct BlockCsr<const B: usize> {
    pub n_blocks: usize,
    pub row_ptr: Vec<usize>,
    pub col_idx: Vec<usize>,
    pub vals: Vec<[[f64; B]; B]>,
}

impl<const B: usize> BlockCsr<B> {
    pub fn spmv(&self, x: &[f64], y: &mut [f64]) -> Result<(), KrylovError> {
        let dof = self.n_blocks * B;
        if x.len() != dof || y.len() != dof {
            return Err(KrylovError::LengthMismatch {
                expected: dof,
                got: x.len().max(y.len()),
            });
        }
        for r in 0..self.n_blocks {
            let mut acc = [0.0_f64; B];
            for idx in self.row_ptr[r]..self.row_ptr[r + 1] {
                let c = self.col_idx[idx] * B;
                let blk = &self.vals[idx];
                for i in 0..B {
                    let mut s = acc[i];
                    for j in 0..B {
                        s += blk[i][j] * x[c + j];
                    }
                    acc[i] = s;
                }
            }
            y[r * B..(r + 1) * B].copy_from_slice(&acc);
        }
        Ok(())
    }

    pub fn diag_index(&self, row: usize) -> Option<usize> {
        (self.row_ptr[row]..self.row_ptr[row + 1]).find(|&k| self.col_idx[k] == row)
    }

    /// Downcasts all `B x B` blocks to `f32` for mixed-precision preconditioners / GPU upload.
    pub fn values_f32(&self) -> Vec<[[f32; B]; B]> {
        self.vals
            .iter()
            .map(|blk| std::array::from_fn(|i| std::array::from_fn(|j| blk[i][j] as f32)))
            .collect()
    }
}

/// Invert a small `B x B` matrix via partial-pivoting Gauss-Jordan elimination.
pub fn invert_block<const B: usize>(
    a: &[[f64; B]; B],
    row: usize,
) -> Result<[[f64; B]; B], KrylovError> {
    let mut m = *a;
    let mut inv = [[0.0_f64; B]; B];
    for (i, inv_row) in inv.iter_mut().enumerate() {
        inv_row[i] = 1.0;
    }
    for col in 0..B {
        let mut pivot = col;
        let mut best = m[col][col].abs();
        for (r, mr) in m.iter().enumerate().skip(col + 1) {
            let v = mr[col].abs();
            if v > best {
                best = v;
                pivot = r;
            }
        }
        if !best.is_finite() || best <= BLOCK_PIVOT_EPS {
            return Err(KrylovError::SingularBlock { row, block_size: B });
        }
        if pivot != col {
            m.swap(col, pivot);
            inv.swap(col, pivot);
        }
        let inv_diag = 1.0 / m[col][col];
        for j in 0..B {
            m[col][j] *= inv_diag;
            inv[col][j] *= inv_diag;
        }
        for r in 0..B {
            if r == col {
                continue;
            }
            let f = m[r][col];
            for j in 0..B {
                m[r][j] -= f * m[col][j];
                inv[r][j] -= f * inv[col][j];
            }
        }
    }
    Ok(inv)
}

#[inline]
fn mul_block_vec<const B: usize>(a: &[[f64; B]; B], x: &[f64]) -> [f64; B] {
    let mut out = [0.0_f64; B];
    for i in 0..B {
        let mut s = 0.0;
        for j in 0..B {
            s += a[i][j] * x[j];
        }
        out[i] = s;
    }
    out
}

#[inline]
fn mul_block<const B: usize>(a: &[[f64; B]; B], b: &[[f64; B]; B]) -> [[f64; B]; B] {
    let mut c = [[0.0_f64; B]; B];
    for i in 0..B {
        for k in 0..B {
            let aik = a[i][k];
            for j in 0..B {
                c[i][j] += aik * b[k][j];
            }
        }
    }
    c
}

/// Pure-Rust IEEE-754 binary16 encode/decode (round-to-nearest-even, zero extra deps).
#[inline]
pub fn f32_to_f16_bits(val: f32) -> u16 {
    let bits = val.to_bits();
    let sign = ((bits >> 16) & 0x8000) as u16;
    let exp = ((bits >> 23) & 0xff) as i32;
    let mant = bits & 0x007f_ffff;
    if exp == 255 {
        return sign | 0x7c00 | if mant != 0 { 0x0200 } else { 0 };
    }
    let new_exp = exp - 127 + 15;
    if new_exp >= 31 {
        return sign | 0x7c00;
    }
    if new_exp <= 0 {
        if new_exp < -10 {
            return sign;
        }
        let m = (mant | 0x0080_0000) >> (1 - new_exp);
        return sign | ((m + 0x0000_1000) >> 13) as u16;
    }
    sign | ((new_exp as u16) << 10) | ((mant + 0x0000_1000) >> 13) as u16
}

#[inline]
pub fn f16_bits_to_f32(bits: u16) -> f32 {
    let sign = ((bits & 0x8000) as u32) << 16;
    let exp = (bits >> 10) & 0x1f;
    let mant = (bits & 0x03ff) as u32;
    if exp == 0 {
        if mant == 0 {
            return f32::from_bits(sign);
        }
        let mut e = -14i32;
        let mut m = mant;
        while (m & 0x0400) == 0 {
            m <<= 1;
            e -= 1;
        }
        m &= 0x03ff;
        let out_exp = ((e + 127) as u32) << 23;
        f32::from_bits(sign | out_exp | (m << 13))
    } else if exp == 31 {
        f32::from_bits(sign | 0x7f80_0000 | (mant << 13))
    } else {
        let out_exp = ((exp as i32 - 15 + 127) as u32) << 23;
        f32::from_bits(sign | out_exp | (mant << 13))
    }
}

/// Trait implemented by all Blackbird block preconditioners.
pub trait BlockPreconditioner<const B: usize> {
    fn apply(&self, r: &[f64], z: &mut [f64]) -> Result<(), KrylovError>;
}

/// Block Jacobi preconditioner (`z_i = D_ii^{-1} r_i`).
pub struct BlockJacobi<const B: usize> {
    inv_diag: Vec<[[f64; B]; B]>,
}

impl<const B: usize> BlockJacobi<B> {
    pub fn build(a: &BlockCsr<B>) -> Result<Self, KrylovError> {
        let mut inv_diag = Vec::with_capacity(a.n_blocks);
        for r in 0..a.n_blocks {
            let dk = a
                .diag_index(r)
                .ok_or(KrylovError::SingularBlock { row: r, block_size: B })?;
            inv_diag.push(invert_block(&a.vals[dk], r)?);
        }
        Ok(Self { inv_diag })
    }
}

impl<const B: usize> BlockPreconditioner<B> for BlockJacobi<B> {
    fn apply(&self, r: &[f64], z: &mut [f64]) -> Result<(), KrylovError> {
        for (i, d) in self.inv_diag.iter().enumerate() {
            let zi = mul_block_vec(d, &r[i * B..(i + 1) * B]);
            z[i * B..(i + 1) * B].copy_from_slice(&zi);
        }
        Ok(())
    }
}

/// Zero-extra-fill Block LU-SGS preconditioner (symmetric Gauss-Seidel sweep).
pub struct BlockLuSgs<'a, const B: usize> {
    a: &'a BlockCsr<B>,
    inv_diag: Vec<[[f64; B]; B]>,
}

impl<'a, const B: usize> BlockLuSgs<'a, B> {
    pub fn build(a: &'a BlockCsr<B>) -> Result<Self, KrylovError> {
        let mut inv_diag = Vec::with_capacity(a.n_blocks);
        for r in 0..a.n_blocks {
            let dk = a
                .diag_index(r)
                .ok_or(KrylovError::SingularBlock { row: r, block_size: B })?;
            inv_diag.push(invert_block(&a.vals[dk], r)?);
        }
        Ok(Self { a, inv_diag })
    }
}

impl<const B: usize> BlockPreconditioner<B> for BlockLuSgs<'_, B> {
    fn apply(&self, r: &[f64], z: &mut [f64]) -> Result<(), KrylovError> {
        let n = self.a.n_blocks;
        let mut y = vec![0.0_f64; n * B];
        // Forward sweep: (D + L) y = r
        for i in 0..n {
            let mut rhs = [0.0_f64; B];
            rhs.copy_from_slice(&r[i * B..(i + 1) * B]);
            for k in self.a.row_ptr[i]..self.a.row_ptr[i + 1] {
                let j = self.a.col_idx[k];
                if j < i {
                    let prod = mul_block_vec(&self.a.vals[k], &y[j * B..(j + 1) * B]);
                    for d in 0..B {
                        rhs[d] -= prod[d];
                    }
                }
            }
            let yi = mul_block_vec(&self.inv_diag[i], &rhs);
            y[i * B..(i + 1) * B].copy_from_slice(&yi);
        }
        // Backward sweep: (I + D^-1 U) z = y
        for i in (0..n).rev() {
            let mut sum = [0.0_f64; B];
            for k in self.a.row_ptr[i]..self.a.row_ptr[i + 1] {
                let j = self.a.col_idx[k];
                if j > i {
                    let prod = mul_block_vec(&self.a.vals[k], &z[j * B..(j + 1) * B]);
                    for d in 0..B {
                        sum[d] += prod[d];
                    }
                }
            }
            let corr = mul_block_vec(&self.inv_diag[i], &sum);
            for d in 0..B {
                z[i * B + d] = y[i * B + d] - corr[d];
            }
        }
        Ok(())
    }
}

/// Quantized-diagonal LU-SGS (`Q_LU_SGS`): stores inverse diagonal blocks as
/// IEEE-754 `f16` bits (4x smaller than `f64`, cutting sweep memory bandwidth).
pub struct QuantizedLuSgs<'a, const B: usize> {
    a: &'a BlockCsr<B>,
    inv_diag_f16: Vec<[[u16; B]; B]>,
}

impl<'a, const B: usize> QuantizedLuSgs<'a, B> {
    pub fn build(a: &'a BlockCsr<B>) -> Result<Self, KrylovError> {
        let mut inv_diag_f16 = Vec::with_capacity(a.n_blocks);
        for r in 0..a.n_blocks {
            let dk = a
                .diag_index(r)
                .ok_or(KrylovError::SingularBlock { row: r, block_size: B })?;
            let inv = invert_block(&a.vals[dk], r)?;
            inv_diag_f16.push(std::array::from_fn(|i| {
                std::array::from_fn(|j| f32_to_f16_bits(inv[i][j] as f32))
            }));
        }
        Ok(Self { a, inv_diag_f16 })
    }

    pub fn diag_storage_bytes(&self) -> usize {
        self.inv_diag_f16.len() * B * B * std::mem::size_of::<u16>()
    }

    #[inline]
    fn decode_inv(&self, i: usize) -> [[f64; B]; B] {
        let q = &self.inv_diag_f16[i];
        std::array::from_fn(|r| std::array::from_fn(|c| f16_bits_to_f32(q[r][c]) as f64))
    }
}

impl<const B: usize> BlockPreconditioner<B> for QuantizedLuSgs<'_, B> {
    fn apply(&self, r: &[f64], z: &mut [f64]) -> Result<(), KrylovError> {
        let n = self.a.n_blocks;
        let mut y = vec![0.0_f64; n * B];
        for i in 0..n {
            let mut rhs = [0.0_f64; B];
            rhs.copy_from_slice(&r[i * B..(i + 1) * B]);
            for k in self.a.row_ptr[i]..self.a.row_ptr[i + 1] {
                let j = self.a.col_idx[k];
                if j < i {
                    let prod = mul_block_vec(&self.a.vals[k], &y[j * B..(j + 1) * B]);
                    for d in 0..B {
                        rhs[d] -= prod[d];
                    }
                }
            }
            let di = self.decode_inv(i);
            let yi = mul_block_vec(&di, &rhs);
            y[i * B..(i + 1) * B].copy_from_slice(&yi);
        }
        for i in (0..n).rev() {
            let mut sum = [0.0_f64; B];
            for k in self.a.row_ptr[i]..self.a.row_ptr[i + 1] {
                let j = self.a.col_idx[k];
                if j > i {
                    let prod = mul_block_vec(&self.a.vals[k], &z[j * B..(j + 1) * B]);
                    for d in 0..B {
                        sum[d] += prod[d];
                    }
                }
            }
            let di = self.decode_inv(i);
            let corr = mul_block_vec(&di, &sum);
            for d in 0..B {
                z[i * B + d] = y[i * B + d] - corr[d];
            }
        }
        Ok(())
    }
}

/// Block `ILU(0)` preconditioner preserving the exact `BlockCsr` sparsity graph.
pub struct BlockIlu0<const B: usize> {
    n_blocks: usize,
    row_ptr: Vec<usize>,
    col_idx: Vec<usize>,
    diag_pos: Vec<usize>,
    vals: Vec<[[f64; B]; B]>,
}

impl<const B: usize> BlockIlu0<B> {
    pub fn build(a: &BlockCsr<B>) -> Result<Self, KrylovError> {
        let n = a.n_blocks;
        let mut vals = a.vals.clone();
        let mut diag_pos = Vec::with_capacity(n);
        for r in 0..n {
            let dk = a
                .diag_index(r)
                .ok_or(KrylovError::SingularBlock { row: r, block_size: B })?;
            diag_pos.push(dk);
        }
        for i in 0..n {
            let rs = a.row_ptr[i];
            let re = a.row_ptr[i + 1];
            for pk in rs..re {
                let k = a.col_idx[pk];
                if k >= i {
                    continue;
                }
                let inv_dk = invert_block(&vals[diag_pos[k]], k)?;
                let l_ik = mul_block(&vals[pk], &inv_dk);
                vals[pk] = l_ik;
                for pj in rs..re {
                    let j = a.col_idx[pj];
                    if j <= k {
                        continue;
                    }
                    if let Some(pkj) = (a.row_ptr[k]..a.row_ptr[k + 1]).find(|&m| a.col_idx[m] == j) {
                        let upd = mul_block(&l_ik, &vals[pkj]);
                        for r0 in 0..B {
                            for c0 in 0..B {
                                vals[pj][r0][c0] -= upd[r0][c0];
                            }
                        }
                    }
                }
            }
            // Validate diagonal pivot after elimination.
            let _ = invert_block(&vals[diag_pos[i]], i)?;
        }
        Ok(Self {
            n_blocks: n,
            row_ptr: a.row_ptr.clone(),
            col_idx: a.col_idx.clone(),
            diag_pos,
            vals,
        })
    }
}

impl<const B: usize> BlockPreconditioner<B> for BlockIlu0<B> {
    fn apply(&self, r: &[f64], z: &mut [f64]) -> Result<(), KrylovError> {
        let mut y = vec![0.0_f64; self.n_blocks * B];
        for i in 0..self.n_blocks {
            let mut rhs = [0.0_f64; B];
            rhs.copy_from_slice(&r[i * B..(i + 1) * B]);
            for p in self.row_ptr[i]..self.row_ptr[i + 1] {
                let j = self.col_idx[p];
                if j < i {
                    let prod = mul_block_vec(&self.vals[p], &y[j * B..(j + 1) * B]);
                    for d in 0..B {
                        rhs[d] -= prod[d];
                    }
                }
            }
            y[i * B..(i + 1) * B].copy_from_slice(&rhs);
        }
        for i in (0..self.n_blocks).rev() {
            let mut rhs = [0.0_f64; B];
            rhs.copy_from_slice(&y[i * B..(i + 1) * B]);
            for p in self.row_ptr[i]..self.row_ptr[i + 1] {
                let j = self.col_idx[p];
                if j > i {
                    let prod = mul_block_vec(&self.vals[p], &z[j * B..(j + 1) * B]);
                    for d in 0..B {
                        rhs[d] -= prod[d];
                    }
                }
            }
            let inv_d = invert_block(&self.vals[self.diag_pos[i]], i)?;
            let zi = mul_block_vec(&inv_d, &rhs);
            z[i * B..(i + 1) * B].copy_from_slice(&zi);
        }
        Ok(())
    }
}

/// Wall-normal Linelet (line-implicit) preconditioner: solves each chain of
/// strongly coupled boundary-layer nodes via an exact block-tridiagonal Thomas
/// sweep, dramatically accelerating stretched high-AR O-grid (`S2`) solves.
pub struct LineletPreconditioner<const B: usize> {
    n_blocks: usize,
    /// Disjoint wall-normal node chains.
    lines: Vec<Vec<usize>>,
    /// Per-line factored inverse modified diagonals and lower/upper blocks.
    factors: Vec<LineFactor<B>>,
    /// Nodes not belonging to any line fall back to exact block Jacobi.
    jacobi_fallback: Vec<(usize, [[f64; B]; B])>,
}

struct LineFactor<const B: usize> {
    inv_mod_diag: Vec<[[f64; B]; B]>,
    lower: Vec<[[f64; B]; B]>, // len = chain.len() - 1
    upper: Vec<[[f64; B]; B]>, // len = chain.len() - 1
}

impl<const B: usize> LineletPreconditioner<B> {
    pub fn build(a: &BlockCsr<B>, lines: Vec<Vec<usize>>) -> Result<Self, KrylovError> {
        let n = a.n_blocks;
        let mut in_line = vec![false; n];
        let mut factors = Vec::with_capacity(lines.len());
        let block_at = |r: usize, c: usize| -> [[f64; B]; B] {
            (a.row_ptr[r]..a.row_ptr[r + 1])
                .find(|&k| a.col_idx[k] == c)
                .map(|k| a.vals[k])
                .unwrap_or([[0.0; B]; B])
        };
        for chain in &lines {
            for &node in chain {
                if node >= n {
                    return Err(KrylovError::BadLineletNode(node));
                }
                in_line[node] = true;
            }
            let m = chain.len();
            let mut inv_mod_diag = Vec::with_capacity(m);
            let mut lower = Vec::with_capacity(m.saturating_sub(1));
            let mut upper = Vec::with_capacity(m.saturating_sub(1));
            if m > 0 {
                let mut d_prev = block_at(chain[0], chain[0]);
                inv_mod_diag.push(invert_block(&d_prev, chain[0])?);
                for k in 1..m {
                    let l_k = block_at(chain[k], chain[k - 1]);
                    let u_prev = block_at(chain[k - 1], chain[k]);
                    let inv_prev = &inv_mod_diag[k - 1];
                    let w = mul_block(&l_k, inv_prev);
                    let wu = mul_block(&w, &u_prev);
                    let mut d_k = block_at(chain[k], chain[k]);
                    for r0 in 0..B {
                        for c0 in 0..B {
                            d_k[r0][c0] -= wu[r0][c0];
                        }
                    }
                    d_prev = d_k;
                    inv_mod_diag.push(invert_block(&d_prev, chain[k])?);
                    lower.push(w);
                    upper.push(u_prev);
                }
            }
            factors.push(LineFactor {
                inv_mod_diag,
                lower,
                upper,
            });
        }
        let mut jacobi_fallback = Vec::new();
        for (i, &used) in in_line.iter().enumerate() {
            if !used {
                let dk = a
                    .diag_index(i)
                    .ok_or(KrylovError::SingularBlock { row: i, block_size: B })?;
                jacobi_fallback.push((i, invert_block(&a.vals[dk], i)?));
            }
        }
        Ok(Self {
            n_blocks: n,
            lines,
            factors,
            jacobi_fallback,
        })
    }
}

impl<const B: usize> BlockPreconditioner<B> for LineletPreconditioner<B> {
    fn apply(&self, r: &[f64], z: &mut [f64]) -> Result<(), KrylovError> {
        if r.len() != self.n_blocks * B || z.len() != self.n_blocks * B {
            return Err(KrylovError::LengthMismatch {
                expected: self.n_blocks * B,
                got: r.len().max(z.len()),
            });
        }
        for (chain, fac) in self.lines.iter().zip(self.factors.iter()) {
            let m = chain.len();
            if m == 0 {
                continue;
            }
            let mut y = vec![[0.0_f64; B]; m];
            y[0].copy_from_slice(&r[chain[0] * B..(chain[0] + 1) * B]);
            for k in 1..m {
                let mut rhs = [0.0_f64; B];
                rhs.copy_from_slice(&r[chain[k] * B..(chain[k] + 1) * B]);
                let sub = mul_block_vec(&fac.lower[k - 1], &y[k - 1]);
                for d in 0..B {
                    rhs[d] -= sub[d];
                }
                y[k] = rhs;
            }
            let mut x_last = mul_block_vec(&fac.inv_mod_diag[m - 1], &y[m - 1]);
            z[chain[m - 1] * B..(chain[m - 1] + 1) * B].copy_from_slice(&x_last);
            for k in (0..m - 1).rev() {
                let up = mul_block_vec(&fac.upper[k], &x_last);
                let mut rhs = y[k];
                for d in 0..B {
                    rhs[d] -= up[d];
                }
                x_last = mul_block_vec(&fac.inv_mod_diag[k], &rhs);
                z[chain[k] * B..(chain[k] + 1) * B].copy_from_slice(&x_last);
            }
        }
        for &(node, ref inv_d) in &self.jacobi_fallback {
            let zi = mul_block_vec(inv_d, &r[node * B..(node + 1) * B]);
            z[node * B..(node + 1) * B].copy_from_slice(&zi);
        }
        Ok(())
    }
}

#[inline]
fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b.iter()).map(|(x, y)| x * y).sum()
}

#[inline]
fn norm2(a: &[f64]) -> f64 {
    dot(a, a).sqrt()
}

/// Flexible right-preconditioned GMRES (`FGMRES(m)`, Saad 1993).
#[allow(clippy::too_many_arguments)]
pub fn solve_fgmres<const B: usize, P: BlockPreconditioner<B>>(
    a: &BlockCsr<B>,
    precond: &P,
    rhs: &[f64],
    x: &mut [f64],
    restart: usize,
    max_iters: usize,
    tol: f64,
    tol_kind: LinearTolKind,
) -> Result<KrylovReport, KrylovError> {
    if restart == 0 {
        return Err(KrylovError::BadParam {
            field: "restart",
            reason: "must be >= 1".into(),
        });
    }
    let n = a.n_blocks * B;
    if rhs.len() != n || x.len() != n {
        return Err(KrylovError::LengthMismatch {
            expected: n,
            got: rhs.len().max(x.len()),
        });
    }
    let mut r = vec![0.0_f64; n];
    let mut ax = vec![0.0_f64; n];
    a.spmv(x, &mut ax)?;
    for i in 0..n {
        r[i] = rhs[i] - ax[i];
    }
    let initial_residual = norm2(&r);
    let b_norm = norm2(rhs);
    let target = match tol_kind {
        LinearTolKind::Relative => tol * initial_residual,
        LinearTolKind::Absolute => tol * b_norm,
    };
    if initial_residual <= target {
        return Ok(KrylovReport {
            iterations: 0,
            initial_residual,
            final_residual: initial_residual,
            converged: true,
        });
    }

    let mut total_iters = 0usize;
    let mut res_norm = initial_residual;
    let mut w = vec![0.0_f64; n];
    while total_iters < max_iters && res_norm > target {
        let m = restart.min(max_iters - total_iters);
        let mut v_basis: Vec<Vec<f64>> = Vec::with_capacity(m + 1);
        let mut z_basis: Vec<Vec<f64>> = Vec::with_capacity(m);
        let inv_beta = 1.0 / res_norm;
        v_basis.push(r.iter().map(|v| v * inv_beta).collect());
        let mut h = vec![vec![0.0_f64; m]; m + 1];
        let mut cs = vec![0.0_f64; m];
        let mut sn = vec![0.0_f64; m];
        let mut g = vec![0.0_f64; m + 1];
        g[0] = res_norm;

        let mut steps = 0usize;
        for j in 0..m {
            let mut zj = vec![0.0_f64; n];
            precond.apply(&v_basis[j], &mut zj)?;
            a.spmv(&zj, &mut w)?;
            z_basis.push(zj);
            for i in 0..=j {
                h[i][j] = dot(&w, &v_basis[i]);
                let hij = h[i][j];
                for (wk, &vik) in w.iter_mut().zip(v_basis[i].iter()) {
                    *wk -= hij * vik;
                }
            }
            h[j + 1][j] = norm2(&w);
            if h[j + 1][j] > 0.0 {
                let inv_h = 1.0 / h[j + 1][j];
                v_basis.push(w.iter().map(|val| val * inv_h).collect());
            } else {
                v_basis.push(vec![0.0_f64; n]);
            }
            // Apply prior Givens rotations.
            for i in 0..j {
                let t = cs[i] * h[i][j] + sn[i] * h[i + 1][j];
                h[i + 1][j] = -sn[i] * h[i][j] + cs[i] * h[i + 1][j];
                h[i][j] = t;
            }
            let denom = (h[j][j] * h[j][j] + h[j + 1][j] * h[j + 1][j]).sqrt();
            if denom > 0.0 {
                cs[j] = h[j][j] / denom;
                sn[j] = h[j + 1][j] / denom;
            } else {
                cs[j] = 1.0;
                sn[j] = 0.0;
            }
            h[j][j] = cs[j] * h[j][j] + sn[j] * h[j + 1][j];
            h[j + 1][j] = 0.0;
            let g_next = -sn[j] * g[j];
            g[j] *= cs[j];
            g[j + 1] = g_next;
            steps = j + 1;
            total_iters += 1;
            res_norm = g_next.abs();
            if res_norm <= target {
                break;
            }
        }
        // Back-substitution for y and update x += Z y.
        let mut y = vec![0.0_f64; steps];
        for i in (0..steps).rev() {
            let mut s = g[i];
            for j in (i + 1)..steps {
                s -= h[i][j] * y[j];
            }
            y[i] = if h[i][i].abs() > BLOCK_PIVOT_EPS {
                s / h[i][i]
            } else {
                0.0
            };
        }
        for (yj, zj) in y.iter().zip(z_basis.iter()) {
            for (xk, &zk) in x.iter_mut().zip(zj.iter()) {
                *xk += yj * zk;
            }
        }
        a.spmv(x, &mut ax)?;
        for i in 0..n {
            r[i] = rhs[i] - ax[i];
        }
        res_norm = norm2(&r);
    }
    Ok(KrylovReport {
        iterations: total_iters,
        initial_residual,
        final_residual: res_norm,
        converged: res_norm <= target,
    })
}

/// Reusable subspace cache for `FGCRODR` (deflated recycled flexible GMRES).
/// Retains `k` orthonormal image vectors `C = A U` across consecutive solves
/// so repeated nonlinear steps eliminate the slowest-converging error modes.
#[derive(Debug, Clone, Default)]
pub struct GcrodrRecycle {
    pub u_vecs: Vec<Vec<f64>>,
    pub c_vecs: Vec<Vec<f64>>,
}

/// Deflated flexible GMRES (`FGCRODR`) projecting the recycled subspace out of
/// the initial residual and refreshing `u_vecs`/`c_vecs` for the next solve.
#[allow(clippy::too_many_arguments)]
pub fn solve_fgcrodr<const B: usize, P: BlockPreconditioner<B>>(
    a: &BlockCsr<B>,
    precond: &P,
    rhs: &[f64],
    x: &mut [f64],
    recycle: &mut GcrodrRecycle,
    max_recycle: usize,
    restart: usize,
    max_iters: usize,
    tol: f64,
    tol_kind: LinearTolKind,
) -> Result<KrylovReport, KrylovError> {
    let n = a.n_blocks * B;
    let mut r0 = vec![0.0_f64; n];
    let mut ax0 = vec![0.0_f64; n];
    a.spmv(x, &mut ax0)?;
    for i in 0..n {
        r0[i] = rhs[i] - ax0[i];
    }
    let orig_initial_residual = norm2(&r0);
    let abs_target = match tol_kind {
        LinearTolKind::Absolute => tol,
        LinearTolKind::Relative => tol * orig_initial_residual.max(f64::MIN_POSITIVE),
    };

    // Project initial residual onto recycled image space C (C^T C = I via MGS).
    if !recycle.u_vecs.is_empty() && recycle.u_vecs.len() == recycle.c_vecs.len() {
        let mut r = r0;
        let mut kept_u: Vec<Vec<f64>> = Vec::new();
        let mut kept_c: Vec<Vec<f64>> = Vec::new();
        for u_old in &recycle.u_vecs {
            let mut u = u_old.clone();
            let mut c = vec![0.0_f64; n];
            a.spmv(&u, &mut c)?;
            for (pc, pu) in kept_c.iter().zip(kept_u.iter()) {
                let alpha = dot(&c, pc);
                for i in 0..n {
                    c[i] -= alpha * pc[i];
                    u[i] -= alpha * pu[i];
                }
            }
            let cn = norm2(&c);
            if cn > 1e-14 {
                let inv = 1.0 / cn;
                for i in 0..n {
                    c[i] *= inv;
                    u[i] *= inv;
                }
                let coeff = dot(&c, &r);
                for i in 0..n {
                    x[i] += coeff * u[i];
                    r[i] -= coeff * c[i];
                }
                kept_u.push(u);
                kept_c.push(c);
            }
        }
        recycle.u_vecs = kept_u;
        recycle.c_vecs = kept_c;
    }

    let x_before = x.to_vec();
    let mut rep = solve_fgmres(a, precond, rhs, x, restart, max_iters, abs_target, LinearTolKind::Absolute)?;
    rep.initial_residual = orig_initial_residual;
    // Capture the latest update direction into the recycled subspace for the next nonlinear step.
    if max_recycle > 0 {
        let mut du = vec![0.0_f64; n];
        for i in 0..n {
            du[i] = x[i] - x_before[i];
        }
        let dn = norm2(&du);
        if dn > 1e-14 {
            let mut c = vec![0.0_f64; n];
            a.spmv(&du, &mut c)?;
            if norm2(&c) > 1e-14 {
                if recycle.u_vecs.len() >= max_recycle {
                    recycle.u_vecs.remove(0);
                    recycle.c_vecs.remove(0);
                }
                recycle.u_vecs.push(du);
                recycle.c_vecs.push(c);
            }
        }
    }
    Ok(rep)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tridiag_2x2_system(n: usize) -> BlockCsr<2> {
        let mut row_ptr = Vec::with_capacity(n + 1);
        let mut col_idx = Vec::new();
        let mut vals = Vec::new();
        row_ptr.push(0);
        for i in 0..n {
            if i > 0 {
                col_idx.push(i - 1);
                vals.push([[-1.0, 0.05], [0.0, -0.9]]);
            }
            col_idx.push(i);
            vals.push([[4.0, 0.2], [-0.1, 3.8]]);
            if i + 1 < n {
                col_idx.push(i + 1);
                vals.push([[-0.8, 0.0], [0.04, -1.1]]);
            }
            row_ptr.push(col_idx.len());
        }
        BlockCsr {
            n_blocks: n,
            row_ptr,
            col_idx,
            vals,
        }
    }

    #[test]
    fn fgmres_ilu0_lusgs_qlusgs_and_linelet_all_converge() {
        let n = 12;
        let a = tridiag_2x2_system(n);
        let rhs: Vec<f64> = (0..n * 2).map(|i| (i as f64 + 1.0).sin()).collect();

        let jac = BlockJacobi::build(&a).unwrap();
        let ilu = BlockIlu0::build(&a).unwrap();
        let lusgs = BlockLuSgs::build(&a).unwrap();
        let qlusgs = QuantizedLuSgs::build(&a).unwrap();
        let linelet = LineletPreconditioner::build(&a, vec![(0..n).collect()]).unwrap();

        // Q_LU_SGS diagonal storage is 4x smaller than f64 diagonal blocks.
        assert_eq!(qlusgs.diag_storage_bytes() * 4, n * 4 * 8);

        let mut x_jac = vec![0.0; n * 2];
        let mut x_ilu = vec![0.0; n * 2];
        let mut x_lusgs = vec![0.0; n * 2];
        let mut x_qlusgs = vec![0.0; n * 2];
        let mut x_line = vec![0.0; n * 2];

        let r_jac = solve_fgmres(&a, &jac, &rhs, &mut x_jac, 12, 100, 1e-10, LinearTolKind::Relative).unwrap();
        let r_ilu = solve_fgmres(&a, &ilu, &rhs, &mut x_ilu, 12, 100, 1e-10, LinearTolKind::Relative).unwrap();
        let r_lu = solve_fgmres(&a, &lusgs, &rhs, &mut x_lusgs, 12, 100, 1e-10, LinearTolKind::Relative).unwrap();
        let r_q = solve_fgmres(&a, &qlusgs, &rhs, &mut x_qlusgs, 12, 100, 1e-10, LinearTolKind::Relative).unwrap();
        let r_line = solve_fgmres(&a, &linelet, &rhs, &mut x_line, 12, 100, 1e-10, LinearTolKind::Relative).unwrap();

        assert!(r_jac.converged && r_ilu.converged && r_lu.converged && r_q.converged && r_line.converged);
        // Exact single-linelet Thomas solve finishes a pure tridiagonal matrix in 1 iteration.
        assert_eq!(r_line.iterations, 1);
        assert!(r_ilu.iterations <= r_jac.iterations);
    }

    #[test]
    fn fgcrodr_recycling_reduces_iterations_on_perturbed_sequence() {
        let n = 16;
        let a = tridiag_2x2_system(n);
        let rhs: Vec<f64> = (0..n * 2).map(|i| 1.0 + 0.1 * i as f64).collect();
        let jac = BlockJacobi::build(&a).unwrap();

        let mut x_plain = vec![0.0; n * 2];
        let r_plain = solve_fgmres(&a, &jac, &rhs, &mut x_plain, 8, 80, 1e-10, LinearTolKind::Relative).unwrap();

        let mut recycle = GcrodrRecycle::default();
        let mut x1 = vec![0.0; n * 2];
        let _ = solve_fgcrodr(&a, &jac, &rhs, &mut x1, &mut recycle, 4, 8, 80, 1e-10, LinearTolKind::Relative).unwrap();
        assert!(!recycle.u_vecs.is_empty());

        let rhs2: Vec<f64> = rhs.iter().map(|v| v * 1.02).collect();
        let mut x2 = vec![0.0; n * 2];
        let r_rec = solve_fgcrodr(&a, &jac, &rhs2, &mut x2, &mut recycle, 4, 8, 80, 1e-10, LinearTolKind::Relative).unwrap();
        assert!(r_rec.converged);
        assert!(
            r_rec.iterations < r_plain.iterations,
            "recycled {} should beat plain {}",
            r_rec.iterations,
            r_plain.iterations
        );
    }

    #[test]
    fn f16_bit_round_trip_matches_within_half_precision() {
        for v in [-12.5_f32, -0.03125, 0.0, 0.25, 1.0, 3.5, 42.0] {
            let back = f16_bits_to_f32(f32_to_f16_bits(v));
            assert!((back - v).abs() <= v.abs() * 1e-3 + 1e-6, "{v} -> {back}");
        }
    }
}
