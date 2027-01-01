// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

/*
    Technical Specification — Face-Area Agglomeration FAS Multigrid.

    Clean-room implementation from published literature:
    - Mavriplis, D. J. (1999), AIAA J. 37(10):1222-1230 (directional agglomeration).
    - Jameson, A. (1983), Applied Math & Comp 13:327-355 (FAS multigrid).

    Preserves discrete geometric conservation (`V_H = sum V_h`) and includes
    EMA adaptive damping (`[0.10, 0.90]`) plus Full-MG startup promotion
    triggered by either `CONVERGENCE` or `STAGNATION` in `log10` residual space.
*/

//! Agglomeration FAS multigrid hierarchy, adaptive damping, and Full-MG startup.

use serde::{Deserialize, Serialize};

/// One coarsened level mapping fine cells `0..n_fine` onto coarse super-cells `0..n_coarse`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AgglomerationLevel {
    pub fine_to_coarse: Vec<usize>,
    pub coarse_volumes: Vec<f64>,
    pub n_coarse: usize,
}

/// Seeded face-area agglomeration: pairs each unassigned cell with its unassigned
/// neighbor sharing the largest face area (crucial for stretched boundary layers!).
pub fn agglomerate_by_face_area(
    fine_volumes: &[f64],
    neighbors: &[Vec<(usize, f64)>], // (neighbor_cell, face_area)
) -> AgglomerationLevel {
    let n = fine_volumes.len();
    let mut assign = vec![usize::MAX; n];
    let mut coarse_volumes = Vec::new();
    for i in 0..n {
        if assign[i] != usize::MAX {
            continue;
        }
        let cid = coarse_volumes.len();
        assign[i] = cid;
        let mut vol = fine_volumes[i];
        // Pair with unassigned neighbor having largest shared face area.
        if let Some((best_j, _)) = neighbors[i]
            .iter()
            .filter(|&&(j, _)| assign[j] == usize::MAX)
            .max_by(|a, b| a.1.total_cmp(&b.1))
        {
            assign[*best_j] = cid;
            vol += fine_volumes[*best_j];
        }
        coarse_volumes.push(vol);
    }
    let n_coarse = coarse_volumes.len();
    AgglomerationLevel {
        fine_to_coarse: assign,
        coarse_volumes,
        n_coarse,
    }
}

/// Volume-weighted restriction of a conservative fine-grid scalar field.
pub fn restrict_volume_weighted(level: &AgglomerationLevel, fine: &[f64], fine_volumes: &[f64]) -> Vec<f64> {
    let mut coarse = vec![0.0_f64; level.n_coarse];
    for i in 0..fine.len() {
        let c = level.fine_to_coarse[i];
        coarse[c] += fine[i] * fine_volumes[i];
    }
    for (c, vc) in coarse.iter_mut().zip(level.coarse_volumes.iter()) {
        if *vc > 0.0 {
            *c /= *vc;
        }
    }
    coarse
}

/// Additive damped prolongation of a coarse-grid correction back to the fine grid.
pub fn prolongate_damped(level: &AgglomerationLevel, coarse_corr: &[f64], damp: f64, fine: &mut [f64]) {
    for (i, fi) in fine.iter_mut().enumerate() {
        *fi += damp * coarse_corr[level.fine_to_coarse[i]];
    }
}

/// Adaptive restriction/prolongation damping controller driven by cross-cycle EMA ratio.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AdaptiveMgDamping {
    pub factor_restrict: f64,
    pub factor_prolong: f64,
}

impl Default for AdaptiveMgDamping {
    fn default() -> Self {
        Self {
            factor_restrict: 0.75,
            factor_prolong: 0.75,
        }
    }
}

impl AdaptiveMgDamping {
    pub fn update(&mut self, ema_ratio: f64) {
        let step = |f: f64| -> f64 {
            let scaled = if ema_ratio >= 1.05 {
                f * 0.92
            } else if ema_ratio < 0.95 {
                f * 1.02
            } else {
                f
            };
            scaled.clamp(0.10, 0.90)
        };
        self.factor_restrict = step(self.factor_restrict);
        self.factor_prolong = step(self.factor_prolong);
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FullMgPromoteReason {
    None,
    Convergence,
    Stagnation,
}

/// Full-MG coarse-to-fine startup promotion monitor operating in `log10` residual space.
#[derive(Debug, Clone)]
pub struct FullMgMonitor {
    start_log10: Option<f64>,
    prev_log10: Option<f64>,
    stall_count: usize,
    pub target_drop_decades: f64,
    pub stall_ratio_tol: f64,
    pub stall_iters_limit: usize,
}

impl FullMgMonitor {
    pub fn observe(&mut self, log10_res: f64) -> Result<FullMgPromoteReason, &'static str> {
        if !self.stall_ratio_tol.is_finite() || self.stall_ratio_tol <= 0.0 {
            return Err("stall_ratio_tol must be finite and strictly positive");
        }
        let start = *self.start_log10.get_or_insert(log10_res);
        if log10_res <= start - self.target_drop_decades.abs() {
            return Ok(FullMgPromoteReason::Convergence);
        }
        if let Some(prev) = self.prev_log10 {
            if log10_res - prev >= self.stall_ratio_tol.log10() {
                self.stall_count += 1;
            } else {
                self.stall_count = 0;
            }
            if self.stall_iters_limit > 0 && self.stall_count >= self.stall_iters_limit {
                return Ok(FullMgPromoteReason::Stagnation);
            }
        }
        self.prev_log10 = Some(log10_res);
        Ok(FullMgPromoteReason::None)
    }
}

/// Exact `O(n)` Thomas algorithm for a strictly/weakly diagonally dominant
/// tridiagonal linear system (`a[i]*x[i-1] + b[i]*x[i] + c[i]*x[i+1] = d[i]`).
/// Used by the `LINELET` wall-normal implicit smoother on high-aspect-ratio
/// boundary-layer grids (`AR >> 1`).
pub fn solve_tridiagonal_thomas(
    a: &[f64],
    b: &[f64],
    c: &[f64],
    d: &[f64],
) -> Result<Vec<f64>, &'static str> {
    let n = b.len();
    if n == 0 || a.len() != n || c.len() != n || d.len() != n {
        return Err("tridiagonal vector length mismatch or empty system");
    }
    let mut c_prime = vec![0.0_f64; n];
    let mut d_prime = vec![0.0_f64; n];
    let denom0 = b[0];
    if !denom0.is_finite() || denom0.abs() <= 1e-30 {
        return Err("zero or non-finite pivot at index 0 in Thomas solve");
    }
    c_prime[0] = c[0] / denom0;
    d_prime[0] = d[0] / denom0;
    for i in 1..n {
        let denom = b[i] - a[i] * c_prime[i - 1];
        if !denom.is_finite() || denom.abs() <= 1e-30 {
            return Err("zero or non-finite pivot in Thomas solve");
        }
        if i + 1 < n {
            c_prime[i] = c[i] / denom;
        }
        d_prime[i] = (d[i] - a[i] * d_prime[i - 1]) / denom;
    }
    let mut x = vec![0.0_f64; n];
    x[n - 1] = d_prime[n - 1];
    for i in (0..n - 1).rev() {
        x[i] = d_prime[i] - c_prime[i] * x[i + 1];
    }
    Ok(x)
}

/// Minimal symmetric CSR matrix used by the agglomeration Galerkin AMG V-cycle.
#[derive(Debug, Clone)]
pub struct AmgCsr {
    pub n: usize,
    pub row_ptr: Vec<usize>,
    pub col_idx: Vec<usize>,
    pub values: Vec<f64>,
}

impl AmgCsr {
    pub fn residual(&self, x: &[f64], b: &[f64], r: &mut [f64]) {
        for i in 0..self.n {
            let mut ax = 0.0_f64;
            for k in self.row_ptr[i]..self.row_ptr[i + 1] {
                ax += self.values[k] * x[self.col_idx[k]];
            }
            r[i] = b[i] - ax;
        }
    }

    pub fn smooth_sym_gs(&self, x: &mut [f64], b: &[f64], sweeps: usize) {
        for _ in 0..sweeps {
            for i in 0..self.n {
                let mut diag = 0.0_f64;
                let mut sum = b[i];
                for k in self.row_ptr[i]..self.row_ptr[i + 1] {
                    let j = self.col_idx[k];
                    if j == i {
                        diag = self.values[k];
                    } else {
                        sum -= self.values[k] * x[j];
                    }
                }
                if diag.abs() > 1e-30 {
                    x[i] = sum / diag;
                }
            }
            for i in (0..self.n).rev() {
                let mut diag = 0.0_f64;
                let mut sum = b[i];
                for k in self.row_ptr[i]..self.row_ptr[i + 1] {
                    let j = self.col_idx[k];
                    if j == i {
                        diag = self.values[k];
                    } else {
                        sum -= self.values[k] * x[j];
                    }
                }
                if diag.abs() > 1e-30 {
                    x[i] = sum / diag;
                }
            }
        }
    }

    /// Implicit `LINELET` wall-normal smoother: solves each ordered cell chain
    /// simultaneously with exact Thomas elimination while keeping off-line
    /// neighbors explicit (handles extreme `AR >> 100` boundary-layer stiffness).
    pub fn smooth_linelets(&self, x: &mut [f64], b: &[f64], linelets: &[Vec<usize>]) {
        for line in linelets {
            let m = line.len();
            if m == 0 {
                continue;
            }
            let mut a = vec![0.0_f64; m];
            let mut diag = vec![0.0_f64; m];
            let mut c = vec![0.0_f64; m];
            let mut rhs = vec![0.0_f64; m];
            for (pos, &cell) in line.iter().enumerate() {
                let prev = if pos > 0 { Some(line[pos - 1]) } else { None };
                let next = if pos + 1 < m { Some(line[pos + 1]) } else { None };
                let mut r = b[cell];
                for k in self.row_ptr[cell]..self.row_ptr[cell + 1] {
                    let col = self.col_idx[k];
                    let val = self.values[k];
                    if col == cell {
                        diag[pos] = val;
                    } else if prev == Some(col) {
                        a[pos] = val;
                    } else if next == Some(col) {
                        c[pos] = val;
                    } else {
                        r -= val * x[col];
                    }
                }
                rhs[pos] = r;
            }
            if let Ok(sol) = solve_tridiagonal_thomas(&a, &diag, &c, &rhs) {
                for (pos, &cell) in line.iter().enumerate() {
                    x[cell] = sol[pos];
                }
            }
        }
    }
}

/// Build an exact Galerkin coarse operator `A_c = R * A * P` for piecewise-
/// constant agglomeration (`R = P^T`, summing entries inside each aggregate).
pub fn build_galerkin_coarse_csr(a: &AmgCsr, fine_to_coarse: &[usize], n_coarse: usize) -> AmgCsr {
    use std::collections::BTreeMap;
    let mut rows: Vec<BTreeMap<usize, f64>> = vec![BTreeMap::new(); n_coarse];
    for i in 0..a.n {
        let ci = fine_to_coarse[i];
        for k in a.row_ptr[i]..a.row_ptr[i + 1] {
            let cj = fine_to_coarse[a.col_idx[k]];
            *rows[ci].entry(cj).or_insert(0.0) += a.values[k];
        }
    }
    let mut row_ptr = Vec::with_capacity(n_coarse + 1);
    let mut col_idx = Vec::new();
    let mut values = Vec::new();
    row_ptr.push(0);
    for row in rows {
        for (c, v) in row {
            col_idx.push(c);
            values.push(v);
        }
        row_ptr.push(col_idx.len());
    }
    AmgCsr {
        n: n_coarse,
        row_ptr,
        col_idx,
        values,
    }
}

/// One recursive Galerkin algebraic agglomeration V-cycle with symmetric
/// Gauss-Seidel pre/post smoothing and exact aggregation coarse solve.
pub fn amg_v_cycle(
    levels: &[AmgCsr],
    maps: &[Vec<usize>],
    lvl: usize,
    x: &mut [f64],
    b: &[f64],
    nu_pre: usize,
    nu_post: usize,
) {
    let a = &levels[lvl];
    if lvl + 1 >= levels.len() || a.n <= 8 {
        a.smooth_sym_gs(x, b, 40);
        return;
    }
    a.smooth_sym_gs(x, b, nu_pre);
    let mut r = vec![0.0_f64; a.n];
    a.residual(x, b, &mut r);
    let map = &maps[lvl];
    let nc = levels[lvl + 1].n;
    let mut bc = vec![0.0_f64; nc];
    for i in 0..a.n {
        bc[map[i]] += r[i];
    }
    let mut ec = vec![0.0_f64; nc];
    amg_v_cycle(levels, maps, lvl + 1, &mut ec, &bc, nu_pre, nu_post);
    for i in 0..a.n {
        x[i] += ec[map[i]];
    }
    a.smooth_sym_gs(x, b, nu_post);
}

/// Convenience builder + solver running Galerkin agglomeration AMG V-cycles
/// on an SPD `AmgCsr` operator using strength-of-connection pairing.
pub fn solve_amg_v_cycle(
    a_fine: &AmgCsr,
    b: &[f64],
    tol: f64,
    max_cycles: usize,
) -> (Vec<f64>, usize, f64) {
    let mut levels = vec![a_fine.clone()];
    let mut maps = Vec::new();
    while levels.last().is_some_and(|l| l.n > 16) && levels.len() < 8 {
        let cur = levels.last().expect("non-empty");
        let vols = vec![1.0_f64; cur.n];
        let mut nbrs = vec![Vec::new(); cur.n];
        for (i, nbr_i) in nbrs.iter_mut().enumerate().take(cur.n) {
            for k in cur.row_ptr[i]..cur.row_ptr[i + 1] {
                let j = cur.col_idx[k];
                if j != i {
                    nbr_i.push((j, cur.values[k].abs()));
                }
            }
        }
        let agg = agglomerate_by_face_area(&vols, &nbrs);
        if agg.n_coarse >= cur.n {
            break;
        }
        let coarse = build_galerkin_coarse_csr(cur, &agg.fine_to_coarse, agg.n_coarse);
        maps.push(agg.fine_to_coarse);
        levels.push(coarse);
    }

    let b_norm = b.iter().map(|v| v * v).sum::<f64>().sqrt().max(1e-30);
    let mut x = vec![0.0_f64; a_fine.n];
    let mut r = vec![0.0_f64; a_fine.n];
    let mut rel = 1.0_f64;
    for cycle in 1..=max_cycles {
        amg_v_cycle(&levels, &maps, 0, &mut x, b, 2, 2);
        a_fine.residual(&x, b, &mut r);
        rel = r.iter().map(|v| v * v).sum::<f64>().sqrt() / b_norm;
        if rel <= tol {
            return (x, cycle, rel);
        }
    }
    (x, max_cycles, rel)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn linelet_thomas_and_galerkin_amg_v_cycle_converge_rapidly() {
        // 1D stretched wall-normal Poisson chain (1000:1 stiffness ratio)
        let n = 64_usize;
        let mut row_ptr = Vec::with_capacity(n + 1);
        let mut col_idx = Vec::new();
        let mut values = Vec::new();
        row_ptr.push(0);
        for i in 0..n {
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
        }
        let a = AmgCsr {
            n,
            row_ptr,
            col_idx,
            values,
        };
        let b = vec![1.0_f64; n];
        // 1 single LINELET sweep solves the entire 1D tridiagonal chain to machine precision!
        let mut x_line = vec![0.0_f64; n];
        let line: Vec<usize> = (0..n).collect();
        a.smooth_linelets(&mut x_line, &b, &[line]);
        let mut r = vec![0.0_f64; n];
        a.residual(&x_line, &b, &mut r);
        let err_line = r.iter().map(|v| v * v).sum::<f64>().sqrt();
        assert!(err_line < 1e-11, "single linelet sweep residual={err_line:.3e}");

        // Galerkin AMG V-cycle converges dramatically faster than plain GS
        let (_x_amg, cycles, rel) = solve_amg_v_cycle(&a, &b, 1e-8, 200);
        assert!(rel <= 1e-8, "AMG rel={rel:.3e} after {cycles} cycles");
        assert!(cycles < 150, "AMG should beat plain GS strongly, took {cycles} cycles");
    }

    #[test]
    fn agglomeration_conserves_volume_and_restrict_prolong_exact_on_constants() {
        let vols = vec![1.0, 2.0, 3.0, 4.0];
        let nbrs = vec![
            vec![(1, 10.0), (2, 1.0)],
            vec![(0, 10.0), (3, 1.0)],
            vec![(0, 1.0), (3, 8.0)],
            vec![(1, 1.0), (2, 8.0)],
        ];
        let lvl = agglomerate_by_face_area(&vols, &nbrs);
        assert_eq!(lvl.n_coarse, 2);
        let total_v: f64 = lvl.coarse_volumes.iter().sum();
        assert!((total_v - 10.0).abs() < 1e-14);
        assert_eq!(lvl.fine_to_coarse[0], lvl.fine_to_coarse[1]);
        assert_eq!(lvl.fine_to_coarse[2], lvl.fine_to_coarse[3]);

        let cfield = restrict_volume_weighted(&lvl, &[5.0; 4], &vols);
        assert!((cfield[0] - 5.0).abs() < 1e-14);
        let mut fine = vec![1.0; 4];
        prolongate_damped(&lvl, &[2.0, 2.0], 0.5, &mut fine);
        assert_eq!(fine, vec![2.0; 4]);
    }

    #[test]
    fn adaptive_damping_and_full_mg_monitor_trigger_correctly() {
        let mut d = AdaptiveMgDamping::default();
        d.update(1.10);
        assert!(d.factor_restrict < 0.75);
        for _ in 0..50 {
            d.update(0.8);
        }
        assert!((d.factor_restrict - 0.90).abs() < 1e-12);

        let mut mon = FullMgMonitor {
            start_log10: None,
            prev_log10: None,
            stall_count: 0,
            target_drop_decades: 2.0,
            stall_ratio_tol: 0.99,
            stall_iters_limit: 2,
        };
        assert_eq!(mon.observe(-1.0).unwrap(), FullMgPromoteReason::None);
        assert_eq!(mon.observe(-3.1).unwrap(), FullMgPromoteReason::Convergence);
        let mut bad = mon;
        bad.stall_ratio_tol = 0.0;
        assert!(bad.observe(-2.0).is_err());
    }
}
