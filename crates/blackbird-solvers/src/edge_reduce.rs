// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

/*
    Technical Specification — Deterministic Lock-Free Edge Flux Reduction (CSR).

    Replaces the former pointer-chasing `Vec<Vec<_>>` + per-call allocating
    `simd_edges.rs` with a flat CSR cell-to-edge incidence table and caller-owned
    reusable scratch buffer.

    Guarantees:
    - Zero atomics during parallel edge evaluation.
    - Bit-for-bit identical residual reduction across any `RAYON_NUM_THREADS` count.
    - Zero heap allocation on repeated calls once the scratch buffer is sized.

    Note: this module intentionally does NOT claim hardware SIMD/AoSoA
    auto-vectorization over opaque closures; it provides cache-friendly CSR
    reduction and determinism.
*/

//! Flat-CSR deterministic parallel edge flux evaluation and reduction.

use rayon::prelude::*;

/// One edge connecting owner cell `i` to neighbor cell `j`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FvmEdge {
    pub i: usize,
    pub j: usize,
}

/// Flat CSR incidence map from cells to incident edges (`+1.0` owner, `-1.0` neighbor).
#[derive(Debug, Clone)]
pub struct CellEdgeCsr {
    pub n_cells: usize,
    pub row_ptr: Vec<usize>,
    pub edge_idx: Vec<usize>,
    pub sign: Vec<f64>,
}

impl CellEdgeCsr {
    pub fn build(n_cells: usize, edges: &[FvmEdge]) -> Self {
        let mut counts = vec![0usize; n_cells];
        for e in edges {
            if e.i < n_cells {
                counts[e.i] += 1;
            }
            if e.j < n_cells {
                counts[e.j] += 1;
            }
        }
        let mut row_ptr = vec![0usize; n_cells + 1];
        for c in 0..n_cells {
            row_ptr[c + 1] = row_ptr[c] + counts[c];
        }
        let total = row_ptr[n_cells];
        let mut cursor = row_ptr[..n_cells].to_vec();
        let mut edge_idx = vec![0usize; total];
        let mut sign = vec![0.0_f64; total];
        for (eid, e) in edges.iter().enumerate() {
            if e.i < n_cells {
                let p = cursor[e.i];
                edge_idx[p] = eid;
                sign[p] = 1.0;
                cursor[e.i] += 1;
            }
            if e.j < n_cells {
                let p = cursor[e.j];
                edge_idx[p] = eid;
                sign[p] = -1.0;
                cursor[e.j] += 1;
            }
        }
        Self {
            n_cells,
            row_ptr,
            edge_idx,
            sign,
        }
    }
}

/// Evaluates all edge fluxes in parallel into the reusable `scratch` buffer,
/// then reduces into `out` deterministically per cell in fixed CSR order.
pub fn evaluate_and_reduce_edges_csr<const B: usize, F>(
    csr: &CellEdgeCsr,
    n_edges: usize,
    scratch: &mut Vec<[f64; B]>,
    out: &mut Vec<[f64; B]>,
    eval_edge: F,
) where
    F: Fn(usize) -> [f64; B] + Sync,
{
    if scratch.len() != n_edges {
        scratch.resize(n_edges, [0.0_f64; B]);
    }
    scratch
        .par_iter_mut()
        .enumerate()
        .for_each(|(eidx, slot)| *slot = eval_edge(eidx));

    if out.len() != csr.n_cells {
        out.resize(csr.n_cells, [0.0_f64; B]);
    }
    let edge_fluxes = scratch.as_slice();
    out.par_iter_mut().enumerate().for_each(|(cid, acc)| {
        let mut sum = [0.0_f64; B];
        for p in csr.row_ptr[cid]..csr.row_ptr[cid + 1] {
            let f = &edge_fluxes[csr.edge_idx[p]];
            let s = csr.sign[p];
            for c in 0..B {
                sum[c] += s * f[c];
            }
        }
        *acc = sum;
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn csr_reducer_conserves_flux_and_reuses_buffers() {
        let edges = vec![
            FvmEdge { i: 0, j: 1 },
            FvmEdge { i: 1, j: 2 },
            FvmEdge { i: 2, j: 3 },
            FvmEdge { i: 3, j: 4 },
            FvmEdge { i: 4, j: 0 },
        ];
        let csr = CellEdgeCsr::build(5, &edges);
        let mut scratch = Vec::new();
        let mut out = Vec::new();
        evaluate_and_reduce_edges_csr::<2, _>(&csr, edges.len(), &mut scratch, &mut out, |k| {
            [(k as f64 + 1.0) * 1.25, -(k as f64 + 0.5) * 0.75]
        });
        let scratch_ptr = scratch.as_ptr();
        let out_ptr = out.as_ptr();
        evaluate_and_reduce_edges_csr::<2, _>(&csr, edges.len(), &mut scratch, &mut out, |k| {
            [(k as f64 + 1.0) * 1.25, -(k as f64 + 0.5) * 0.75]
        });
        // Zero reallocation on second call.
        assert_eq!(scratch.as_ptr(), scratch_ptr);
        assert_eq!(out.as_ptr(), out_ptr);
        let sum0: f64 = out.iter().map(|r| r[0]).sum();
        let sum1: f64 = out.iter().map(|r| r[1]).sum();
        assert_eq!(sum0, 0.0);
        assert_eq!(sum1, 0.0);
    }
}
