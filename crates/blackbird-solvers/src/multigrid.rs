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

#[cfg(test)]
mod tests {
    use super::*;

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
