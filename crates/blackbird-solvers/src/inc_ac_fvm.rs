// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

/*
    Technical Specification — Coupled Artificial-Compressibility Incompressible FDS,
    Adaptive CFL Controller, and Mixed-Precision Matrix-Free JFNK Driver.

    Clean-room implementation from published literature:
    - Chorin (1967) / Turkel (1987), JCP 72:277-298 (artificial compressibility).
    - Knoll & Keyes (2004), JCP 193(2):357-397 (Jacobian-Free Newton-Krylov).
    - Eisenstat & Walker (1996), SISC 17:16-32 (adaptive forcing term).
*/

//! Coupled artificial-compressibility incompressible FDS flux, adaptive CFL
//! controller (20% hysteresis band), and JFNK forcing/relaxation controller.

use serde::{Deserialize, Serialize};
use thiserror::Error;

#[derive(Debug, Error, PartialEq)]
pub enum IncAcError {
    #[error("artificial compressibility beta^2 must be finite and positive, got {0:.3e}")]
    BadBetaSq(f64),
    #[error("face area vector has zero norm")]
    ZeroFaceArea,
    #[error("density must be finite and positive, got {0:.3e}")]
    BadDensity(f64),
}

/// 2D primitive state for coupled incompressible artificial compressibility: `[p, u, v]`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct IncState2d {
    pub p: f64,
    pub u: f64,
    pub v: f64,
}

/// Computes the 2D coupled artificial-compressibility **Rusanov** (scalar
/// spectral-radius Lax-Friedrichs) numerical flux across a face with area vector
/// `normal = [nx, ny]`, plus the consistent continuity mass flux (including the
/// artificial-compressibility pressure-stabilizing dissipation term) for reuse
/// by transported turbulence/transition/species equations.
pub fn inc_ac_rusanov_flux_2d(
    left: IncState2d,
    right: IncState2d,
    rho: f64,
    beta_sq: f64,
    normal: [f64; 2],
) -> Result<([f64; 3], f64), IncAcError> {
    if !rho.is_finite() || rho <= 0.0 {
        return Err(IncAcError::BadDensity(rho));
    }
    if !beta_sq.is_finite() || beta_sq <= 0.0 {
        return Err(IncAcError::BadBetaSq(beta_sq));
    }
    let area2 = normal[0] * normal[0] + normal[1] * normal[1];
    if !area2.is_finite() || area2 <= 0.0 {
        return Err(IncAcError::ZeroFaceArea);
    }
    let area = area2.sqrt();
    let nx = normal[0] / area;
    let ny = normal[1] / area;

    let un_l = left.u * normal[0] + left.v * normal[1];
    let un_r = right.u * normal[0] + right.v * normal[1];
    let f_l = [
        beta_sq * un_l,
        rho * left.u * un_l + left.p * normal[0],
        rho * left.v * un_l + left.p * normal[1],
    ];
    let f_r = [
        beta_sq * un_r,
        rho * right.u * un_r + right.p * normal[0],
        rho * right.v * un_r + right.p * normal[1],
    ];
    let u_m = 0.5 * (left.u + right.u);
    let v_m = 0.5 * (left.v + right.v);
    let un_m = u_m * nx + v_m * ny;
    let c_beta = (un_m * un_m + 4.0 * beta_sq / rho).sqrt() * 0.5;
    let spec_rad = (un_m.abs() + c_beta) * area;

    let flux = [
        0.5 * (f_l[0] + f_r[0] - spec_rad * (right.p - left.p)),
        0.5 * (f_l[1] + f_r[1] - spec_rad * rho * (right.u - left.u)),
        0.5 * (f_l[2] + f_r[2] - spec_rad * rho * (right.v - left.v)),
    ];
    // Consistent mass flux matching the continuity flux scaled by rho / beta^2.
    let mass_flux = rho * flux[0] / beta_sq;
    Ok((flux, mass_flux))
}

#[deprecated(
    note = "renamed to inc_ac_rusanov_flux_2d: this flux uses scalar Rusanov dissipation, not Roe-Turkel FDS"
)]
pub fn inc_ac_fds_flux_2d(
    left: IncState2d,
    right: IncState2d,
    rho: f64,
    beta_sq: f64,
    normal: [f64; 2],
) -> Result<([f64; 3], f64), IncAcError> {
    inc_ac_rusanov_flux_2d(left, right, rho, beta_sq, normal)
}

/// Adaptive CFL controller with 20% hysteresis band preventing flip-flopping.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AdaptiveCfl {
    pub cfl: f64,
    pub cfl_min: f64,
    pub cfl_max: f64,
    pub factor_down: f64,
    pub factor_up: f64,
    pub target_lin_tol: f64,
    pub start_iter: usize,
}

impl AdaptiveCfl {
    pub fn update(&mut self, iter: usize, lin_res: f64) -> f64 {
        if lin_res > 0.99 || !lin_res.is_finite() {
            self.cfl = self.cfl_min;
        } else if iter >= self.start_iter {
            if lin_res > 1.2 * self.target_lin_tol {
                self.cfl = (self.cfl * self.factor_down).max(self.cfl_min);
            } else if lin_res < self.target_lin_tol {
                self.cfl = (self.cfl * self.factor_up).min(self.cfl_max);
            }
        }
        self.cfl
    }
}

/// Matrix-free Newton-Krylov forcing & auto-relaxation state.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct JfnkController {
    pub startup_iters_left: usize,
    pub startup_res_drop: f64,
    pub first_log_res: f64,
    pub relaxation: f64,
    pub tol_relax_factor: f64,
    pub full_tol_res_drop: f64,
}

impl JfnkController {
    /// Computes the scaled matrix-free finite-difference perturbation step.
    pub fn fd_step(eps_nd: f64, state_l2_sq: f64, global_dofs: usize) -> f64 {
        let rms = (state_l2_sq / global_dofs.max(1) as f64).sqrt();
        eps_nd * rms.max(1.0)
    }

    pub fn forcing_factor(&mut self, log10_res: f64) -> f64 {
        if log10_res > self.first_log_res {
            self.first_log_res = log10_res;
        }
        if self.startup_iters_left > 0 {
            self.startup_iters_left -= 1;
        }
        if self.tol_relax_factor <= 1.0 || self.full_tol_res_drop >= 0.0 {
            return 1.0;
        }
        let x = (log10_res - self.first_log_res) / self.full_tol_res_drop;
        1.0 + (self.tol_relax_factor - 1.0) * (1.0 - x).max(0.0)
    }

    pub fn adapt_relaxation(&mut self, achieved_lin_res: f64, target_tol: f64) {
        if achieved_lin_res > target_tol {
            self.relaxation = (self.relaxation * 0.9).max(0.05);
        } else if achieved_lin_res < 0.9 * target_tol {
            self.relaxation = (self.relaxation * 1.05).min(1.0);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn inc_ac_rusanov_preserves_uniform_state_and_caches_mass_flux() {
        let s = IncState2d { p: 101_325.0, u: 12.0, v: -3.0 };
        let (f, mdot) = inc_ac_rusanov_flux_2d(s, s, 1.225, 200.0, [0.5, 0.0]).unwrap();
        assert!((mdot - 1.225 * 6.0).abs() < 1e-12);
        assert!((f[0] - 200.0 * 6.0).abs() < 1e-12);
        assert!((f[1] - (1.225 * 12.0 * 6.0 + 101_325.0 * 0.5)).abs() < 1e-8);
        assert!((f[2] - (1.225 * -3.0 * 6.0)).abs() < 1e-10);
        // Non-zero pressure jump must carry stabilizing dissipation into mass_flux too.
        let s2 = IncState2d { p: 101_425.0, u: 12.0, v: -3.0 };
        let (fp, mdot_p) = inc_ac_rusanov_flux_2d(s, s2, 1.225, 200.0, [0.5, 0.0]).unwrap();
        assert!((mdot_p - 1.225 * fp[0] / 200.0).abs() < 1e-12);
        assert!(mdot_p < 1.225 * 6.0);
        assert!(inc_ac_rusanov_flux_2d(s, s, -1.0, 200.0, [1.0, 0.0]).is_err());
        assert!(inc_ac_rusanov_flux_2d(s, s, 1.225, 0.0, [1.0, 0.0]).is_err());
    }

    #[test]
    fn adaptive_cfl_hysteresis_and_jfnk_forcing_behave_cleanly() {
        let mut cfl = AdaptiveCfl {
            cfl: 5.0,
            cfl_min: 1.0,
            cfl_max: 100.0,
            factor_down: 0.5,
            factor_up: 1.5,
            target_lin_tol: 0.1,
            start_iter: 2,
        };
        assert_eq!(cfl.update(0, 0.05), 5.0);
        assert_eq!(cfl.update(3, 0.11), 5.0); // inside 20% hysteresis band -> unchanged
        assert_eq!(cfl.update(3, 0.25), 2.5);
        assert_eq!(cfl.update(4, 0.05), 3.75);
        assert_eq!(cfl.update(5, 1.0), 1.0); // reset

        let mut nk = JfnkController {
            startup_iters_left: 2,
            startup_res_drop: -1.0,
            first_log_res: -1.0,
            relaxation: 1.0,
            tol_relax_factor: 5.0,
            full_tol_res_drop: -4.0,
        };
        assert!((nk.forcing_factor(-1.0) - 5.0).abs() < 1e-12);
        assert!((nk.forcing_factor(-5.0) - 1.0).abs() < 1e-12);
        assert!(JfnkController::fd_step(1e-7, 100.0, 4) > 1e-7);
    }
}
