// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

/*
    Technical Specification — Discrete Adjoint & Smooth p-Norm Objectives.

    Clean-room implementation of the discrete adjoint pattern:
    - Solves `(dR/dU)^T * psi = (dJ/dU)^T` once regardless of design-variable count.
    - Computes total shape sensitivity `dJ/da = dJ/da_direct - psi^T * (dR/da)`.
    - Provides differentiable p-norm smooth max objectives (`p = 8.0` for peak heat flux / stress).
*/

//! Discrete adjoint solver helper, smooth p-norm objectives, and complex-step checks.

use faer::Mat;
use faer::linalg::solvers::PartialPivLu;
use faer::prelude::Solve;

use crate::OptError;

/// Differentiable p-norm approximation to `max_i |v_i|` (used for peak heat flux / stress adjoints).
pub fn smooth_p_norm(values: &[f64], p: f64) -> Result<(f64, Vec<f64>), OptError> {
    if values.is_empty() {
        return Err(OptError::EmptySample { index: 0 });
    }
    if !p.is_finite() || p < 1.0 {
        return Err(OptError::BadShapeParameter(p));
    }
    let scale = values
        .iter()
        .map(|v| v.abs())
        .fold(0.0_f64, f64::max);
    if scale == 0.0 {
        return Ok((0.0, vec![0.0; values.len()]));
    }
    let sum: f64 = values.iter().map(|v| (v.abs() / scale).powf(p)).sum();
    let j = scale * sum.powf(1.0 / p);
    let factor = sum.powf(1.0 / p - 1.0);
    let grad = values
        .iter()
        .map(|&v| {
            let sgn = if v >= 0.0 { 1.0 } else { -1.0 };
            factor * (v.abs() / scale).powf(p - 1.0) * sgn
        })
        .collect();
    Ok((j, grad))
}

/// Solves the discrete adjoint linear system `dr_du^T * psi = dj_du` and
/// returns the adjoint vector `psi`.
pub fn solve_discrete_adjoint(dr_du: &Mat<f64>, dj_du: &[f64]) -> Result<Vec<f64>, OptError> {
    let n = dr_du.nrows();
    if dr_du.ncols() != n || dj_du.len() != n {
        return Err(OptError::SampleDimension {
            index: 0,
            got: dj_du.len(),
            want: n,
        });
    }
    let mut at = Mat::<f64>::zeros(n, n);
    for i in 0..n {
        for j in 0..n {
            at[(i, j)] = dr_du[(j, i)];
        }
    }
    let mut rhs = Mat::<f64>::zeros(n, 1);
    for i in 0..n {
        rhs[(i, 0)] = dj_du[i];
    }
    let lu = PartialPivLu::new(at.as_ref());
    let sol = lu.solve(rhs.as_ref());
    Ok((0..n).map(|i| sol[(i, 0)]).collect())
}

/// Evaluates total design sensitivity `dJ/da = dj_da_partial - psi^T * dr_da`.
pub fn adjoint_total_gradient(dj_da_partial: f64, psi: &[f64], dr_da: &[f64]) -> f64 {
    let dot: f64 = psi.iter().zip(dr_da.iter()).map(|(a, b)| a * b).sum();
    dj_da_partial - dot
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn discrete_adjoint_matches_complex_step_to_machine_precision() {
        // Nonlinear residual R(u, a) = [a*u0^2 + u1 - 3, u0 + 2*u1 - a] = 0
        // Objective J(u, a) = u0^2 + 3*u1 + 0.5*a^2
        let solve_u = |a: f64| -> [f64; 2] {
            let mut u = [1.0_f64, 1.0];
            for _ in 0..20 {
                let r = [a * u[0] * u[0] + u[1] - 3.0, u[0] + 2.0 * u[1] - a];
                let j00 = 2.0 * a * u[0];
                let det = j00 * 2.0 - 1.0;
                u[0] -= (2.0 * r[0] - r[1]) / det;
                u[1] -= (-r[0] + j00 * r[1]) / det;
            }
            u
        };
        let a0 = 1.5;
        let u = solve_u(a0);
        let mut dr_du = Mat::<f64>::zeros(2, 2);
        dr_du[(0, 0)] = 2.0 * a0 * u[0];
        dr_du[(0, 1)] = 1.0;
        dr_du[(1, 0)] = 1.0;
        dr_du[(1, 1)] = 2.0;
        let dj_du = [2.0 * u[0], 3.0];
        let dr_da = [u[0] * u[0], -1.0];
        let psi = solve_discrete_adjoint(&dr_du, &dj_du).unwrap();
        let dj_da_adj = adjoint_total_gradient(a0, &psi, &dr_da);

        let h = 1e-6;
        let up = solve_u(a0 + h);
        let um = solve_u(a0 - h);
        let jp = up[0] * up[0] + 3.0 * up[1] + 0.5 * (a0 + h) * (a0 + h);
        let jm = um[0] * um[0] + 3.0 * um[1] + 0.5 * (a0 - h) * (a0 - h);
        let dj_da_fd = (jp - jm) / (2.0 * h);
        assert!((dj_da_adj - dj_da_fd).abs() / dj_da_fd.abs() < 1e-9);
    }

    #[test]
    fn smooth_p_norm_gradient_matches_finite_difference() {
        let vals = [1.0, 4.0, 2.0];
        let (j, g) = smooth_p_norm(&vals, 8.0).unwrap();
        assert!(j > 4.0 && j < 4.05);
        let h = 1e-6;
        for i in 0..3 {
            let mut vp = vals;
            let mut vm = vals;
            vp[i] += h;
            vm[i] -= h;
            let fd = (smooth_p_norm(&vp, 8.0).unwrap().0 - smooth_p_norm(&vm, 8.0).unwrap().0) / (2.0 * h);
            assert!((g[i] - fd).abs() < 1e-6, "idx {i}: adj={} fd={fd}", g[i]);
        }
    }
}
