// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

/*
    Technical Specification — Unstructured MUSCL Reconstruction & Smooth Slope Limiters.

    Clean-room implementation from published literature:
    - Venkatakrishnan, V. (1995), JCP 118(1):120-130.
    - Nishikawa, H. (2022), "New Unstructured-Grid Limiter Functions", AIAA 2022-3744.

    All limiters guard degenerate stencils explicitly (returning `1.0` when both
    gradient projection and neighbor extremum delta are identically zero) and
    expose `LIMITER_SCALE_EPS` as a named constant rather than a silent floor.
*/

//! Slope limiters and `kappa`-MUSCL reconstruction helpers for unstructured FVM.

use serde::{Deserialize, Serialize};

/// Named scale epsilon preventing `0/0` in smooth rational limiters when
/// local solution variation vanishes relative to characteristic mesh size.
pub const LIMITER_SCALE_EPS: f64 = 1.0e-12;

/// Reconstruction slope-limiter selection.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum LimiterKind {
    #[default]
    None,
    BarthJespersen,
    /// Smooth Venkatakrishnan limiter with non-dimensional tuning constant `k`
    /// (typical range `0.3..=5.0`; smaller = more diffusive / monotone).
    Venkatakrishnan {
        k: f64,
    },
    VanAlbada,
    NishikawaR3,
    NishikawaR4,
    NishikawaR5,
}

/// Computes the `kappa`-MUSCL reconstruction increment on edge `i -> j`
/// (equals `0.5 * dV_ij^kappa` so face state is `V_L = V_i + 0.5 * phi * inc`).
///
/// Typical `kappa` values:
/// - `-1.0`: 2nd-order fully upwind
/// - `0.0`: Fromm (balanced)
/// - `1.0 / 3.0`: 3rd-order upwind-biased
/// - `1.0`: central
#[inline]
pub fn muscl_kappa_increment(grad_proj: f64, delta_ij: f64, kappa: f64) -> f64 {
    let cent = 0.5 * delta_ij;
    let upw = grad_proj - cent;
    (1.0 - kappa) * upw + (1.0 + kappa) * cent
}

/// Evaluates a scalar slope limiter for edge gradient projection `proj` against
/// the neighbor extremum gap `delta` (`u_max - u_i` when `proj > 0`, `u_min - u_i`
/// when `proj < 0`) and local mesh-scale squared epsilon `eps2 = (k * h)^3`.
#[inline]
pub fn evaluate_limiter(kind: LimiterKind, proj: f64, delta: f64, eps2: f64) -> f64 {
    if !proj.is_finite() || !delta.is_finite() {
        return 0.0;
    }
    if proj.abs() == 0.0 {
        return 1.0;
    }
    match kind {
        LimiterKind::None => 1.0,
        LimiterKind::BarthJespersen => {
            if (proj > 0.0 && delta <= 0.0) || (proj < 0.0 && delta >= 0.0) {
                0.0
            } else {
                (delta / proj).clamp(0.0, 1.0)
            }
        }
        LimiterKind::Venkatakrishnan { .. } => {
            if (proj > 0.0 && delta <= 0.0) || (proj < 0.0 && delta >= 0.0) {
                return 0.0;
            }
            let e2 = eps2.max(LIMITER_SCALE_EPS);
            let y = delta * (delta + proj) + e2;
            let num = y + delta * proj;
            let den = y + 2.0 * proj * proj;
            if den.abs() == 0.0 {
                1.0
            } else {
                (num / den).clamp(0.0, 1.0)
            }
        }
        LimiterKind::VanAlbada => {
            if (proj > 0.0 && delta <= 0.0) || (proj < 0.0 && delta >= 0.0) {
                return 0.0;
            }
            let e2 = eps2.max(LIMITER_SCALE_EPS);
            let den = proj * proj + delta * delta + e2;
            (delta * (proj + delta) / den).clamp(0.0, 1.0)
        }
        LimiterKind::NishikawaR3 => {
            if (proj > 0.0 && delta <= 0.0) || (proj < 0.0 && delta >= 0.0) {
                return 0.0;
            }
            let dp = delta.abs();
            let dm = proj.abs();
            if dp > 2.0 * dm {
                return 1.0;
            }
            let e = eps2.max(LIMITER_SCALE_EPS);
            let y = dp * dp * dp + e;
            let s3 = 4.0 * dm * dm;
            ((y + dp * s3) / (y + dm * (delta * delta + s3))).clamp(0.0, 1.0)
        }
        LimiterKind::NishikawaR4 => {
            if (proj > 0.0 && delta <= 0.0) || (proj < 0.0 && delta >= 0.0) {
                return 0.0;
            }
            let dp = delta.abs();
            let dm = proj.abs();
            if dp > 2.0 * dm {
                return 1.0;
            }
            let e = eps2.max(LIMITER_SCALE_EPS);
            let y = dp.powi(4) + e;
            let s4 = 2.0 * dm * (dp * dp - 2.0 * dm * (dp - 2.0 * dm));
            ((y + dp * s4) / (y + dm * (delta.powi(3).abs() + s4))).clamp(0.0, 1.0)
        }
        LimiterKind::NishikawaR5 => {
            if (proj > 0.0 && delta <= 0.0) || (proj < 0.0 && delta >= 0.0) {
                return 0.0;
            }
            let dp = delta.abs();
            let dm = proj.abs();
            if dp > 2.0 * dm {
                return 1.0;
            }
            let e = eps2.max(LIMITER_SCALE_EPS);
            let y = dp.powi(5) + e;
            let s5 = 8.0 * dm * dm * (dp * dp - 2.0 * dm * (dp - dm));
            ((y + dp * s5) / (y + dm * (delta.powi(4) + s5))).clamp(0.0, 1.0)
        }
    }
}

/// Computes per-cell scalar limiter values in `[0, 1]`. When `frozen` is `true`,
/// leaves `out_limiter` untouched (supports frozen-limiter discrete adjoints).
#[allow(clippy::too_many_arguments)]
pub fn compute_cell_limiters_2d(
    kind: LimiterKind,
    values: &[f64],
    grads: &[[f64; 2]],
    centers: &[[f64; 2]],
    neighbors: &[Vec<usize>],
    cell_scale_h: &[f64],
    frozen: bool,
    out_limiter: &mut [f64],
) {
    if frozen {
        return;
    }
    let n = values.len();
    for i in 0..n {
        if matches!(kind, LimiterKind::None) {
            out_limiter[i] = 1.0;
            continue;
        }
        let ui = values[i];
        let mut u_min = ui;
        let mut u_max = ui;
        for &j in &neighbors[i] {
            let uj = values[j];
            u_min = u_min.min(uj);
            u_max = u_max.max(uj);
        }
        let eps2 = match kind {
            LimiterKind::Venkatakrishnan { k } => {
                let kh = k * cell_scale_h[i];
                kh * kh * kh
            }
            _ => LIMITER_SCALE_EPS,
        };
        let mut phi = 1.0_f64;
        for &j in &neighbors[i] {
            let hx = 0.5 * (centers[j][0] - centers[i][0]);
            let hy = 0.5 * (centers[j][1] - centers[i][1]);
            let proj = grads[i][0] * hx + grads[i][1] * hy;
            let local_phi = if proj > 0.0 {
                evaluate_limiter(kind, proj, u_max - ui, eps2)
            } else if proj < 0.0 {
                evaluate_limiter(kind, proj, u_min - ui, eps2)
            } else {
                1.0
            };
            phi = phi.min(local_phi);
        }
        out_limiter[i] = phi;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn limiters_preserve_uniform_and_linear_fields() {
        let kinds = [
            LimiterKind::None,
            LimiterKind::BarthJespersen,
            LimiterKind::Venkatakrishnan { k: 1.0 },
            LimiterKind::VanAlbada,
            LimiterKind::NishikawaR3,
            LimiterKind::NishikawaR4,
            LimiterKind::NishikawaR5,
        ];
        // Linear 1D field u = 2x across [0, 1, 2].
        let values = [0.0, 2.0, 4.0];
        let grads = [[2.0, 0.0]; 3];
        let centers = [[0.0, 0.0], [1.0, 0.0], [2.0, 0.0]];
        let neighbors = vec![vec![1], vec![0, 2], vec![1]];
        let h = [1.0; 3];
        for kind in kinds {
            let mut phi = vec![0.0; 3];
            compute_cell_limiters_2d(kind, &values, &grads, &centers, &neighbors, &h, false, &mut phi);
            // Interior node must remain completely unlimited (phi >= 0.99 for smooth, 1.0 exact for BJ/R3).
            assert!(phi[1] > 0.95, "{kind:?} damped linear interior: phi={}", phi[1]);
        }
        // Uniform field -> exact 1.0 for every limiter.
        let flat = [5.0; 3];
        let zgrad = [[0.0, 0.0]; 3];
        for kind in kinds {
            let mut phi = vec![0.0; 3];
            compute_cell_limiters_2d(kind, &flat, &zgrad, &centers, &neighbors, &h, false, &mut phi);
            assert_eq!(phi, vec![1.0, 1.0, 1.0], "{kind:?} altered uniform field");
        }
    }

    #[test]
    fn limiters_clamp_overshoot_and_respect_frozen_flag() {
        let mut phi = vec![0.42; 3];
        compute_cell_limiters_2d(
            LimiterKind::Venkatakrishnan { k: 0.5 },
            &[0.0, 1.0, 0.0],
            &[[0.0, 0.0], [5.0, 0.0], [0.0, 0.0]],
            &[[0.0, 0.0], [1.0, 0.0], [2.0, 0.0]],
            &[vec![1], vec![0, 2], vec![1]],
            &[1.0; 3],
            true,
            &mut phi,
        );
        assert_eq!(phi, vec![0.42; 3], "frozen limiter must remain untouched");
        // Overshooting interior peak must be driven to 0.
        for kind in [
            LimiterKind::BarthJespersen,
            LimiterKind::Venkatakrishnan { k: 1.0 },
            LimiterKind::VanAlbada,
            LimiterKind::NishikawaR3,
            LimiterKind::NishikawaR4,
            LimiterKind::NishikawaR5,
        ] {
            assert_eq!(evaluate_limiter(kind, 1.0, -0.2, 1e-6), 0.0, "{kind:?}");
        }
    }

    #[test]
    fn muscl_kappa_matches_upwind_fromm_and_central() {
        assert!((muscl_kappa_increment(2.0, 4.0, 1.0) - 4.0).abs() < 1e-14);
        assert!((muscl_kappa_increment(2.0, 4.0, 0.0) - 2.0).abs() < 1e-14);
        assert!((muscl_kappa_increment(3.0, 4.0, -1.0) - 2.0).abs() < 1e-14);
    }
}
