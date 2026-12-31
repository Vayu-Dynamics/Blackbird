// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Gradient-based optimization (closes `MODULE_MAP` `F3`), Monte Carlo
//! robustness/reliability analysis, and Keeler–Brazier sheet-forming limit
//! curve (`FLD`) safety check.

use serde::{Deserialize, Serialize};
use thiserror::Error;

#[derive(Debug, Error)]
pub enum OptAdvError {
    #[error("invalid optimization parameter '{field}': {reason}")]
    InvalidParam { field: &'static str, reason: String },
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct GradientOptResult {
    pub x: Vec<f64>,
    pub f_val: f64,
    pub grad_norm: f64,
    pub iterations: usize,
    pub converged: bool,
}

/// Box-constrained steepest-descent optimizer with central finite-difference
/// gradients and Armijo backtracking line search.
pub fn optimize_gradient_fd<F>(
    x0: &[f64],
    bounds: &[(f64, f64)],
    fd_step: f64,
    grad_tol: f64,
    max_iters: usize,
    mut obj: F,
) -> Result<GradientOptResult, OptAdvError>
where
    F: FnMut(&[f64]) -> f64,
{
    if x0.is_empty() || x0.len() != bounds.len() {
        return Err(OptAdvError::InvalidParam {
            field: "x0/bounds",
            reason: "must be non-empty and equal length".into(),
        });
    }
    if !fd_step.is_finite() || fd_step <= 0.0 {
        return Err(OptAdvError::InvalidParam {
            field: "fd_step",
            reason: "must be finite and > 0".into(),
        });
    }
    let n = x0.len();
    let mut x = x0.to_vec();
    let clamp = |v: &mut [f64]| {
        for i in 0..n {
            v[i] = v[i].clamp(bounds[i].0, bounds[i].1);
        }
    };
    clamp(&mut x);
    let mut fx = obj(&x);
    let mut grad = vec![0.0_f64; n];

    for iter in 1..=max_iters {
        for i in 0..n {
            let mut xp = x.clone();
            let mut xm = x.clone();
            xp[i] = (x[i] + fd_step).min(bounds[i].1);
            xm[i] = (x[i] - fd_step).max(bounds[i].0);
            let h = xp[i] - xm[i];
            grad[i] = if h > 0.0 {
                (obj(&xp) - obj(&xm)) / h
            } else {
                0.0
            };
        }
        let gnorm = grad.iter().map(|g| g * g).sum::<f64>().sqrt();
        if gnorm <= grad_tol {
            return Ok(GradientOptResult {
                x,
                f_val: fx,
                grad_norm: gnorm,
                iterations: iter,
                converged: true,
            });
        }
        let mut step = 1.0_f64;
        let mut accepted = false;
        while step >= 1e-10 {
            let mut xn = x.clone();
            for i in 0..n {
                xn[i] -= step * grad[i];
            }
            clamp(&mut xn);
            let fn_val = obj(&xn);
            if fn_val < fx {
                x = xn;
                fx = fn_val;
                accepted = true;
                break;
            }
            step *= 0.5;
        }
        if !accepted {
            return Ok(GradientOptResult {
                x,
                f_val: fx,
                grad_norm: gnorm,
                iterations: iter,
                converged: gnorm <= grad_tol,
            });
        }
    }
    let gnorm = grad.iter().map(|g| g * g).sum::<f64>().sqrt();
    Ok(GradientOptResult {
        x,
        f_val: fx,
        grad_norm: gnorm,
        iterations: max_iters,
        converged: false,
    })
}

/// Deterministic Box–Muller normal-sample robustness summary `(mean, std, p_fail)`.
pub fn evaluate_robustness_mc<F>(
    nominal: &[f64],
    std_devs: &[f64],
    n_samples: usize,
    failure_limit: f64,
    seed: u64,
    mut eval: F,
) -> Result<(f64, f64, f64), OptAdvError>
where
    F: FnMut(&[f64]) -> f64,
{
    if n_samples < 2 || nominal.len() != std_devs.len() || nominal.is_empty() {
        return Err(OptAdvError::InvalidParam {
            field: "robustness_mc",
            reason: "need n_samples >= 2 and equal non-empty nominal/std_devs".into(),
        });
    }
    let mut state = seed.wrapping_add(0x9E37_79B9_7F4A_7C15);
    let mut next_u = || -> f64 {
        state = state.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        ((state >> 11) as f64) / ((1u64 << 53) as f64)
    };
    let mut vals = Vec::with_capacity(n_samples);
    let mut fails = 0usize;
    let mut sample = vec![0.0_f64; nominal.len()];
    for _ in 0..n_samples {
        for i in 0..nominal.len() {
            let u1 = next_u().max(1e-12);
            let u2 = next_u();
            let z = (-2.0 * u1.ln()).sqrt() * (2.0 * std::f64::consts::PI * u2).cos();
            sample[i] = nominal[i] + std_devs[i] * z;
        }
        let y = eval(&sample);
        if y > failure_limit {
            fails += 1;
        }
        vals.push(y);
    }
    let mean = vals.iter().sum::<f64>() / (n_samples as f64);
    let var = vals
        .iter()
        .map(|v| (v - mean).powi(2))
        .sum::<f64>()
        / ((n_samples - 1) as f64);
    Ok((mean, var.sqrt(), (fails as f64) / (n_samples as f64)))
}

/// Keeler–Brazier forming limit curve (`FLD0` approximation) returning
/// `(fld_major_strain, safe)` for a given minor true strain, thickness [mm],
/// and strain-hardening exponent `n`.
pub fn forming_limit_check(
    minor_strain: f64,
    major_strain: f64,
    thickness_mm: f64,
    n_hardening: f64,
) -> Result<(f64, bool), OptAdvError> {
    if thickness_mm <= 0.0 || n_hardening <= 0.0 {
        return Err(OptAdvError::InvalidParam {
            field: "fld",
            reason: "thickness_mm and n_hardening must be > 0".into(),
        });
    }
    let n_eff = n_hardening.min(0.21);
    let fld0 = (23.3 + 14.13 * thickness_mm.min(3.0)) * (n_eff / 0.21) / 100.0;
    let limit = if minor_strain < 0.0 {
        fld0 - minor_strain
    } else {
        fld0 + 0.6 * minor_strain
    };
    Ok((limit, major_strain < limit))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gradient_optimizer_finds_quadratic_minimum() {
        let res = optimize_gradient_fd(
            &[3.0, -2.0],
            &[(-5.0, 5.0), (-5.0, 5.0)],
            1e-5,
            1e-6,
            200,
            |x| (x[0] - 1.2).powi(2) + (x[1] + 0.8).powi(2),
        )
        .unwrap();
        assert!(res.converged);
        assert!((res.x[0] - 1.2).abs() < 1e-4);
        assert!((res.x[1] + 0.8).abs() < 1e-4);
    }

    #[test]
    fn robustness_mc_and_fld_check_work() {
        let (mean, std, pfail) =
            evaluate_robustness_mc(&[10.0], &[1.0], 2000, 12.0, 42, |x| x[0]).unwrap();
        assert!((mean - 10.0).abs() < 0.15);
        assert!((std - 1.0).abs() < 0.15);
        assert!(pfail > 0.01 && pfail < 0.05);
        let (lim, safe) = forming_limit_check(0.0, 0.15, 1.0, 0.2).unwrap();
        assert!(lim > 0.3 && safe);
    }
}
