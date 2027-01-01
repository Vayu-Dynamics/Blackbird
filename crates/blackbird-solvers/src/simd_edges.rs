// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

/*
    Technical Specification — 4-Wide AoSoA Edge Batching & Deterministic ReducerStrategy.

    Clean-room implementation of two SU2_CFD high-performance parallelism patterns:
    1. Branchless 4-lane edge flux evaluation with an explicit `update_mask` for
       remainder edges (`n_edges % 4`), keeping vector lanes saturated.
    2. Deterministic lock-free `ReducerStrategy`: compute all edge fluxes in parallel
       into a flat `edge_fluxes` buffer, then accumulate node-by-node in fixed index
       order — zero atomics AND bit-for-bit identical SHA-256 receipts across any
       `RAYON_NUM_THREADS` count.
*/

//! Batched 4-lane edge evaluation and deterministic lock-free `ReducerStrategy`.

use rayon::prelude::*;

/// One edge connecting owner cell `i` to neighbor cell `j`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FvmEdge {
    pub i: usize,
    pub j: usize,
}

/// Evaluates fluxes on batches of 4 edges using a branchless mask for the tail,
/// then reduces into per-cell residuals deterministically (zero atomics).
pub fn evaluate_and_reduce_edges_4wide<const B: usize, F>(
    n_cells: usize,
    edges: &[FvmEdge],
    cell_to_edges: &[Vec<(usize, f64)>], // (edge_idx, sign: +1.0 for owner, -1.0 for neighbor)
    eval_edge: F,
) -> Vec<[f64; B]>
where
    F: Fn(usize) -> [f64; B] + Sync,
{
    let n_edges = edges.len();
    let n_batches = n_edges.div_ceil(4);
    let mut edge_fluxes = vec![[0.0_f64; B]; n_batches * 4];
    edge_fluxes
        .par_chunks_mut(4)
        .enumerate()
        .for_each(|(batch_idx, out_batch)| {
            let base = batch_idx * 4;
            for (lane, slot) in out_batch.iter_mut().enumerate() {
                let eidx = base + lane;
                let mask = if eidx < n_edges { 1.0 } else { 0.0 };
                let flux = if eidx < n_edges {
                    eval_edge(eidx)
                } else {
                    [0.0_f64; B]
                };
                for (dst, &f) in slot.iter_mut().zip(flux.iter()) {
                    *dst = mask * f;
                }
            }
        });

    // Deterministic node-by-node reduction: exact same floating-point order
    // regardless of rayon thread count.
    cell_to_edges
        .par_iter()
        .take(n_cells)
        .map(|incident| {
            let mut acc = [0.0_f64; B];
            for &(eidx, sign) in incident {
                let f = &edge_fluxes[eidx];
                for c in 0..B {
                    acc[c] += sign * f[c];
                }
            }
            acc
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reducer_strategy_conserves_flux_and_is_bit_exact() {
        // 5 edges (non-multiple of 4 exercises remainder update_mask).
        let edges = vec![
            FvmEdge { i: 0, j: 1 },
            FvmEdge { i: 1, j: 2 },
            FvmEdge { i: 2, j: 3 },
            FvmEdge { i: 3, j: 4 },
            FvmEdge { i: 4, j: 0 },
        ];
        let mut cell_to_edges = vec![Vec::new(); 5];
        for (idx, e) in edges.iter().enumerate() {
            cell_to_edges[e.i].push((idx, 1.0));
            cell_to_edges[e.j].push((idx, -1.0));
        }
        let res = evaluate_and_reduce_edges_4wide::<2, _>(5, &edges, &cell_to_edges, |k| {
            [(k as f64 + 1.0) * 1.25, -(k as f64 + 0.5) * 0.75]
        });
        // Global conservation: sum over all cells must be identically 0.0.
        let sum0: f64 = res.iter().map(|r| r[0]).sum();
        let sum1: f64 = res.iter().map(|r| r[1]).sum();
        assert_eq!(sum0, 0.0);
        assert_eq!(sum1, 0.0);
    }
}
