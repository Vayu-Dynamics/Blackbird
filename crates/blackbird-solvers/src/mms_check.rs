// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

/*
    Technical Specification — Discrete Operator Order & Scalar Advection-Diffusion MMS Suite.

    Honest scope:
    - `run_wls_mms_order_study` and `run_non_orth_mms_edge_order` are **operator-order**
      checks for `WlsOperator2d` and `correct_face_gradient_2d` (not coupled RANS PDEs).
    - `run_advection_diffusion_pde_mms` solves the **actual discrete 2D steady
      advection-diffusion FVM equation** `div(a*phi - nu*grad(phi)) = S_mms` with
      exact Dirichlet boundary conditions on `[8, 16, 32]` grids using Gauss-Seidel
      relaxation, verifying full discrete PDE order `p >= 1.8`.
    - Smooth-limiter recovery checks monotonic approach to `1.0` as `h` refines.
*/

//! Discrete operator-order checks and 2D advection-diffusion PDE MMS verification.

use serde::{Deserialize, Serialize};

use crate::gradients::{GradientError, WlsOperator2d, correct_face_gradient_2d};
use crate::limiters::{LIMITER_SCALE_EPS, LimiterKind, evaluate_limiter};

/// Outcome of a 3-grid MMS spatial convergence test.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MmsOrderReport {
    pub grid_sizes: [usize; 3],
    pub l2_errors: [f64; 3],
    pub observed_order_coarse_mid: f64,
    pub observed_order_mid_fine: f64,
    pub passed: bool,
}

#[inline]
fn mms_field(x: f64, y: f64) -> f64 {
    let t = 2.0 * std::f64::consts::PI;
    (t * x).sin() * (t * y).cos()
}

#[inline]
fn mms_grad_exact(x: f64, y: f64) -> [f64; 2] {
    let t = 2.0 * std::f64::consts::PI;
    [t * (t * x).cos() * (t * y).cos(), -t * (t * x).sin() * (t * y).sin()]
}

/// Runs a 3-grid MMS gradient-accuracy study (`[n0, n1, n2]`, default `[8, 16, 32]`)
/// for [`WlsOperator2d`] on a gently skewed interior Cartesian lattice, verifying
/// 2nd-order convergence (`p >= 1.8`).
pub fn run_wls_mms_order_study(sizes: [usize; 3]) -> Result<MmsOrderReport, GradientError> {
    let mut errs = [0.0_f64; 3];
    for (level, &n) in sizes.iter().enumerate() {
        let h = 1.0 / (n as f64);
        let total = n * n;
        let mut centers = Vec::with_capacity(total);
        let mut values = Vec::with_capacity(total);
        let mut neighbors = vec![Vec::with_capacity(4); total];
        for j in 0..n {
            for i in 0..n {
                // Smooth interior skewness proportional to h keeps mesh family consistent.
                let x = (i as f64 + 0.5) * h + 0.08 * h * ((j as f64) * std::f64::consts::PI / (n as f64)).sin();
                let y = (j as f64 + 0.5) * h + 0.08 * h * ((i as f64) * std::f64::consts::PI / (n as f64)).sin();
                let id = j * n + i;
                centers.push([x, y]);
                values.push(mms_field(x, y));
                if i > 0 {
                    neighbors[id].push(j * n + (i - 1));
                }
                if i + 1 < n {
                    neighbors[id].push(j * n + (i + 1));
                }
                if j > 0 {
                    neighbors[id].push((j - 1) * n + i);
                }
                if j + 1 < n {
                    neighbors[id].push((j + 1) * n + i);
                }
            }
        }
        let op = WlsOperator2d::build(&centers, &neighbors)?;
        let grads = op.compute_parallel(&values);
        let mut sum_sq = 0.0_f64;
        let mut count = 0usize;
        // Measure on strictly interior cells (away from 1-sided boundary stencils).
        for j in 1..(n - 1) {
            for i in 1..(n - 1) {
                let id = j * n + i;
                let exact = mms_grad_exact(centers[id][0], centers[id][1]);
                let ex = grads[id][0] - exact[0];
                let ey = grads[id][1] - exact[1];
                sum_sq += ex * ex + ey * ey;
                count += 1;
            }
        }
        errs[level] = (sum_sq / (count as f64)).sqrt();
    }
    let r01 = (sizes[1] as f64) / (sizes[0] as f64);
    let r12 = (sizes[2] as f64) / (sizes[1] as f64);
    let p01 = (errs[0] / errs[1]).ln() / r01.ln();
    let p12 = (errs[1] / errs[2]).ln() / r12.ln();
    let passed = errs[2] < errs[1] && errs[1] < errs[0] && p12 >= 1.8;
    Ok(MmsOrderReport {
        grid_sizes: sizes,
        l2_errors: errs,
        observed_order_coarse_mid: p01,
        observed_order_mid_fine: p12,
        passed,
    })
}

/// Checks non-orthogonal face-gradient correction accuracy on a skewed MMS edge.
pub fn run_non_orth_mms_edge_order(sizes: [usize; 3]) -> Result<MmsOrderReport, GradientError> {
    let mut errs = [0.0_f64; 3];
    for (level, &n) in sizes.iter().enumerate() {
        let h = 1.0 / (n as f64);
        let mut sum_sq = 0.0_f64;
        for k in 0..n {
            let x0 = 0.1 + 0.7 * (k as f64) / (n as f64);
            let y0 = 0.2 + 0.5 * (k as f64) / (n as f64);
            let edge = [h, 0.35 * h];
            let x1 = x0 + edge[0];
            let y1 = y0 + edge[1];
            let g0 = mms_grad_exact(x0, y0);
            let g1 = mms_grad_exact(x1, y1);
            let g_avg = [0.5 * (g0[0] + g1[0]), 0.5 * (g0[1] + g1[1])];
            let g_corr = correct_face_gradient_2d(g_avg, mms_field(x0, y0), mms_field(x1, y1), edge, k)?;
            let g_mid = mms_grad_exact(x0 + 0.5 * edge[0], y0 + 0.5 * edge[1]);
            let ex = g_corr[0] - g_mid[0];
            let ey = g_corr[1] - g_mid[1];
            sum_sq += ex * ex + ey * ey;
        }
        errs[level] = (sum_sq / (n as f64)).sqrt();
    }
    let r01 = (sizes[1] as f64) / (sizes[0] as f64);
    let r12 = (sizes[2] as f64) / (sizes[1] as f64);
    let p01 = (errs[0] / errs[1]).ln() / r01.ln();
    let p12 = (errs[1] / errs[2]).ln() / r12.ln();
    let passed = errs[2] < errs[1] && errs[1] < errs[0] && p12 >= 1.8;
    Ok(MmsOrderReport {
        grid_sizes: sizes,
        l2_errors: errs,
        observed_order_coarse_mid: p01,
        observed_order_mid_fine: p12,
        passed,
    })
}

/// Checks that smooth limiters approach `1.0` monotonically on refined smooth MMS slopes.
pub fn smooth_limiter_recovers_full_order(kind: LimiterKind) -> bool {
    let x = 0.125;
    let y = 0.125;
    let g = mms_grad_exact(x, y);
    let eval_at = |h: f64| {
        let proj = 0.5 * h * g[0];
        let delta = mms_field(x + h, y) - mms_field(x, y);
        let eps2 = match kind {
            LimiterKind::Venkatakrishnan { k } => (k * h).powi(3),
            _ => LIMITER_SCALE_EPS,
        };
        evaluate_limiter(kind, proj, delta, eps2)
    };
    let phi_coarse = eval_at(1.0 / 32.0);
    let phi_fine = eval_at(1.0 / 128.0);
    phi_fine >= phi_coarse && phi_fine > 0.99
}

/// Solves the 2D steady advection-diffusion FVM PDE
/// `ax * dphi/dx + ay * dphi/dy - nu * lap(phi) = S_mms(x, y)` on `[0,1]^2`
/// with exact Dirichlet BCs and central 2nd-order convection + diffusion,
/// verifying discrete PDE L2 error converges at `p >= 1.8`.
pub fn run_advection_diffusion_pde_mms(sizes: [usize; 3]) -> MmsOrderReport {
    let pi = std::f64::consts::PI;
    let ax = 0.8_f64;
    let ay = -0.5_f64;
    let nu = 0.25_f64;
    let exact_phi = |x: f64, y: f64| (pi * x).sin() * (pi * y).sin();
    let exact_src = |x: f64, y: f64| {
        let sx = (pi * x).sin();
        let cx = (pi * x).cos();
        let sy = (pi * y).sin();
        let cy = (pi * y).cos();
        ax * pi * cx * sy + ay * pi * sx * cy + 2.0 * nu * pi * pi * sx * sy
    };

    let mut errs = [0.0_f64; 3];
    for (level, &n) in sizes.iter().enumerate() {
        let h = 1.0 / (n as f64);
        let h2 = h * h;
        let mut phi = vec![0.0_f64; n * n];
        let ap = 4.0 * nu / h2;
        let ae = nu / h2 - ax / (2.0 * h);
        let aw = nu / h2 + ax / (2.0 * h);
        let an = nu / h2 - ay / (2.0 * h);
        let as_ = nu / h2 + ay / (2.0 * h);

        // Converge discrete Gauss-Seidel to tight tolerance (< 1e-12).
        for _ in 0..8000 {
            let mut max_delta = 0.0_f64;
            for j in 0..n {
                let y = (j as f64 + 0.5) * h;
                for i in 0..n {
                    let x = (i as f64 + 0.5) * h;
                    let idx = j * n + i;
                    let rhs_e = if i + 1 < n { phi[idx + 1] } else { exact_phi(x + h, y) };
                    let rhs_w = if i > 0 { phi[idx - 1] } else { exact_phi(x - h, y) };
                    let rhs_n = if j + 1 < n { phi[idx + n] } else { exact_phi(x, y + h) };
                    let rhs_s = if j > 0 { phi[idx - n] } else { exact_phi(x, y - h) };
                    let next = (exact_src(x, y) + ae * rhs_e + aw * rhs_w + an * rhs_n + as_ * rhs_s) / ap;
                    max_delta = max_delta.max((next - phi[idx]).abs());
                    phi[idx] = next;
                }
            }
            if max_delta < 1.0e-12 {
                break;
            }
        }
        let mut sum_sq = 0.0_f64;
        for j in 0..n {
            let y = (j as f64 + 0.5) * h;
            for i in 0..n {
                let x = (i as f64 + 0.5) * h;
                let e = phi[j * n + i] - exact_phi(x, y);
                sum_sq += e * e;
            }
        }
        errs[level] = (sum_sq / ((n * n) as f64)).sqrt();
    }
    let r01 = (sizes[1] as f64) / (sizes[0] as f64);
    let r12 = (sizes[2] as f64) / (sizes[1] as f64);
    let p01 = (errs[0] / errs[1]).ln() / r01.ln();
    let p12 = (errs[1] / errs[2]).ln() / r12.ln();
    let passed = errs[2] < errs[1] && errs[1] < errs[0] && p12 >= 1.8;
    MmsOrderReport {
        grid_sizes: sizes,
        l2_errors: errs,
        observed_order_coarse_mid: p01,
        observed_order_mid_fine: p12,
        passed,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn qr_wls_and_non_orth_mms_achieve_second_order_convergence() {
        let wls = run_wls_mms_order_study([12, 24, 48]).expect("WLS MMS");
        assert!(
            wls.passed,
            "WLS MMS failed: errs={:?} p01={:.3} p12={:.3}",
            wls.l2_errors, wls.observed_order_coarse_mid, wls.observed_order_mid_fine
        );
        let non_orth = run_non_orth_mms_edge_order([16, 32, 64]).expect("non-orth MMS");
        assert!(
            non_orth.passed,
            "non-orth MMS failed: errs={:?} p01={:.3} p12={:.3}",
            non_orth.l2_errors, non_orth.observed_order_coarse_mid, non_orth.observed_order_mid_fine
        );
        let pde = run_advection_diffusion_pde_mms([8, 16, 32]);
        assert!(
            pde.passed,
            "advection-diffusion PDE MMS failed: errs={:?} p01={:.3} p12={:.3}",
            pde.l2_errors, pde.observed_order_coarse_mid, pde.observed_order_mid_fine
        );
        assert!(smooth_limiter_recovers_full_order(LimiterKind::Venkatakrishnan { k: 1.0 }));
        assert!(smooth_limiter_recovers_full_order(LimiterKind::NishikawaR3));
    }
}
