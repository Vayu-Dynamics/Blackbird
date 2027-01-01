// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

/*
    Technical Specification — Turbulence Hardening & Universal Spalding Wall Law.

    Clean-room implementation from published literature:
    - Allmaras, Johnson & Spalart (2012), ICCFD7-1902 (SA-neg negative branch).
    - Menter, Kuntz & Langtry (2003), Turbulence Heat & Mass Transfer 4 (SST-2003m).
    - Spalart & Rumsey (2007), AIAA J. 45(10):2544-2553 (SST-SUST ambient sustaining terms).
    - Spalding (1961), J. Appl. Mech. 28(3):455-458 (universal wall law).
    - Nichols & Nelson (2004), AIAA J. 42(6):1107-1114 (auto sublayer switch-off).

    Honesty rule: Spalding non-convergence returns an explicit `Err` rather
    than silently fabricating `y+ = 30.0`.
*/

//! `SA-neg`, `SST-1994`/`SST-2003m` + `SST-SUST`, and Spalding universal wall law.

use serde::{Deserialize, Serialize};
use thiserror::Error;

pub const SA_CN1: f64 = 16.0;
pub const SA_CB1: f64 = 0.1355;
pub const SA_CB2: f64 = 0.622;
pub const SA_CV1: f64 = 7.1;
pub const SA_SIGMA: f64 = 2.0 / 3.0;
pub const SA_KAPPA: f64 = 0.41;
pub const SA_CW1: f64 = SA_CB1 / (SA_KAPPA * SA_KAPPA) + (1.0 + SA_CB2) / SA_SIGMA;
pub const SA_CW2: f64 = 0.3;
pub const SA_CW3: f64 = 2.0;
pub const SA_CT3: f64 = 1.2;
pub const SA_CT4: f64 = 0.5;

pub const SST_SIGMA_K1: f64 = 0.85;
pub const SST_SIGMA_K2: f64 = 1.0;
pub const SST_SIGMA_W1: f64 = 0.5;
pub const SST_SIGMA_W2: f64 = 0.856;
pub const SST_BETA_1: f64 = 0.075;
pub const SST_BETA_2: f64 = 0.0828;
pub const SST_BETA_STAR: f64 = 0.09;
pub const SST_A1: f64 = 0.31;

/// Named denominator guard for Spalding Newton derivative when `u_tau == 0`.
pub const WALL_UTAU_MIN_M_S: f64 = 1.0e-12;

#[derive(Debug, Error, PartialEq)]
pub enum TurbWallError {
    #[error("Spalding wall model failed to converge after {iters} iterations (residual={residual:.3e})")]
    SpaldingDidNotConverge { iters: usize, residual: f64 },
    #[error("invalid wall model input '{field}': {value}")]
    InvalidInput { field: &'static str, value: f64 },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum SstVariant {
    V1994,
    #[default]
    V2003,
}

impl SstVariant {
    pub fn gamma_constants(self) -> (f64, f64, f64) {
        match self {
            SstVariant::V1994 => (
                SST_BETA_1 / SST_BETA_STAR - SST_SIGMA_W1 * SA_KAPPA * SA_KAPPA / SST_BETA_STAR.sqrt(),
                SST_BETA_2 / SST_BETA_STAR - SST_SIGMA_W2 * SA_KAPPA * SA_KAPPA / SST_BETA_STAR.sqrt(),
                20.0,
            ),
            SstVariant::V2003 => (5.0 / 9.0, 0.44, 10.0),
        }
    }
}

/// Evaluates `SA-neg` effective kinematic viscosity and `(source, diag_jac)`
/// smoothly across both `nu_tilde >= 0` and `nu_tilde < 0` (no hard clipping).
pub fn sa_neg_source_and_nu_eff(
    nu_tilde: f64,
    nu_lam: f64,
    vorticity: f64,
    wall_dist: f64,
) -> (f64, f64, f64) {
    let chi = nu_tilde / nu_lam;
    let d2 = wall_dist * wall_dist;
    if nu_tilde < 0.0 {
        // Allmaras, Johnson & Spalart (2012) Eq. (7): eddy viscosity is zero for
        // nu_tilde < 0 while the diffusion term uses fn_neg = (cn1+chi^3)/(cn1-chi^3).
        let prod = SA_CB1 * (1.0 - SA_CT3) * vorticity * nu_tilde;
        let dest = -SA_CW1 * (nu_tilde * nu_tilde) / d2;
        let jac_diag = SA_CB1 * (1.0 - SA_CT3) * vorticity - 2.0 * SA_CW1 * nu_tilde / d2;
        return (nu_lam, prod + dest, jac_diag);
    }
    let chi3 = chi * chi * chi;
    let cv1_3 = SA_CV1.powi(3);
    let fv1 = chi3 / (chi3 + cv1_3);
    let fv2 = 1.0 - chi / (1.0 + chi * fv1);
    let inv_k2_d2 = 1.0 / (SA_KAPPA * SA_KAPPA * d2);
    let s_tilde = (vorticity + nu_tilde * fv2 * inv_k2_d2).max(0.3 * vorticity);
    let r = if s_tilde > 0.0 {
        (nu_tilde * inv_k2_d2 / s_tilde).min(10.0)
    } else {
        // Per Spalart-Allmaras definition, r saturates at 10 when modified vorticity vanishes.
        10.0
    };
    let g = r + SA_CW2 * (r.powi(6) - r);
    let cw3_6 = SA_CW3.powi(6);
    let fw = g * ((1.0 + cw3_6) / (g.powi(6) + cw3_6)).powf(1.0 / 6.0);
    let prod = SA_CB1 * s_tilde * nu_tilde;
    let dest = SA_CW1 * fw * (nu_tilde * nu_tilde) / d2;
    let jac_diag = -2.0 * SA_CW1 * fw * nu_tilde / d2;
    (nu_lam + nu_tilde * fv1, prod - dest, jac_diag)
}

/// Computes `SST-SUST` ambient sustaining source terms `(s_k_amb, s_omega_amb)`
/// preventing freestream turbulence decay ahead of aerodynamic bodies (`S2`).
#[inline]
pub fn sst_sustaining_terms(k_amb: f64, omega_amb: f64) -> (f64, f64) {
    (
        SST_BETA_STAR * k_amb * omega_amb,
        SST_BETA_2 * omega_amb * omega_amb,
    )
}

/// Axisymmetric radial-source diagonal Jacobian keeping only `v_r > 0`
/// (preserves M-matrix diagonal dominance when flow moves toward the axis).
#[inline]
pub fn axisymmetric_jacobian_diag(r_coord: f64, v_radial: f64, volume: f64) -> f64 {
    if r_coord <= 0.0 || !r_coord.is_finite() {
        return 0.0;
    }
    -(v_radial.max(0.0) * volume / r_coord)
}

/// Outcome of the Spalding universal wall model evaluation at one wall vertex.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum WallLawOutcome {
    /// Below `min_y_plus` (Nichols & Nelson 2004): resolved viscous sublayer used directly.
    SublayerResolved { y_plus_est: f64 },
    /// Converged universal Spalding solution.
    Converged {
        y_plus: f64,
        u_tau: f64,
        tau_wall_pa: f64,
        mu_t_wall: f64,
        iterations: usize,
    },
}

/// Solves Spalding's universal wall law via damped Newton iteration (`tol = 1e-12`).
/// Automatically switches off when `y+_start < min_y_plus` and fails loudly on
/// non-convergence (never silently substitutes `y+ = 30.0`).
#[allow(clippy::too_many_arguments)]
pub fn solve_spalding_wall_tau(
    rho: f64,
    mu_lam: f64,
    u_tan: f64,
    wall_dist: f64,
    kappa: f64,
    b_const: f64,
    min_y_plus: f64,
    relax: f64,
    max_iters: usize,
) -> Result<WallLawOutcome, TurbWallError> {
    for (field, value) in [
        ("rho", rho),
        ("mu_lam", mu_lam),
        ("u_tan", u_tan),
        ("wall_dist", wall_dist),
        ("kappa", kappa),
        ("relax", relax),
    ] {
        if !value.is_finite() || value <= 0.0 {
            return Err(TurbWallError::InvalidInput { field, value });
        }
    }
    let mut u_tau = (u_tan * mu_lam / (rho * wall_dist)).sqrt().max(WALL_UTAU_MIN_M_S);
    let y_plus_start = rho * u_tau * wall_dist / mu_lam;
    if y_plus_start < min_y_plus {
        return Ok(WallLawOutcome::SublayerResolved {
            y_plus_est: y_plus_start,
        });
    }
    let e_neg_kb = (-kappa * b_const).exp();
    let tol = 1.0e-12;
    let mut last_diff = f64::INFINITY;
    for iter in 1..=max_iters {
        let u_plus = u_tan / u_tau;
        let kup = (kappa * u_plus).min(40.0); // guards f64 overflow at extreme initial guess
        let ekup = kup.exp();
        let y_plus = u_plus + e_neg_kb * (ekup - 1.0 - kup - 0.5 * kup * kup - kup.powi(3) / 6.0);
        let diff = (rho * u_tau * wall_dist / mu_lam) - y_plus;
        last_diff = diff;
        if diff.abs() <= tol {
            let mu_t_wall = mu_lam * kappa * e_neg_kb * (ekup - 1.0 - kup - 0.5 * kup * kup);
            let tau_wall_pa = rho * u_tau * u_tau;
            return Ok(WallLawOutcome::Converged {
                y_plus,
                u_tau,
                tau_wall_pa,
                mu_t_wall: mu_t_wall.max(0.0),
                iterations: iter,
            });
        }
        let dyp_dup = 1.0 + kappa * e_neg_kb * (ekup - 1.0 - kup - 0.5 * kup * kup);
        let dup_dutau = -u_plus / u_tau;
        let grad_diff = (rho * wall_dist / mu_lam) - dyp_dup * dup_dutau;
        u_tau = (u_tau - relax * diff / grad_diff).max(WALL_UTAU_MIN_M_S);
    }
    Err(TurbWallError::SpaldingDidNotConverge {
        iters: max_iters,
        residual: last_diff,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn spalding_wall_law_converges_and_switches_off_in_sublayer() {
        // High-y+ turbulent boundary layer point.
        let out = solve_spalding_wall_tau(1.225, 1.8e-5, 25.0, 5.0e-4, 0.41, 5.0, 5.0, 0.7, 100)
            .expect("Spalding converges");
        match out {
            WallLawOutcome::Converged { y_plus, tau_wall_pa, u_tau, .. } => {
                assert!(y_plus > 20.0 && y_plus < 120.0, "y+={y_plus}");
                assert!(tau_wall_pa > 0.0 && u_tau > 0.0);
            }
            other => panic!("expected Converged, got {other:?}"),
        }
        // Very fine wall cell -> Nichols & Nelson switch-off.
        let sub = solve_spalding_wall_tau(1.225, 1.8e-5, 0.5, 1.0e-6, 0.41, 5.0, 5.0, 0.7, 100)
            .expect("sublayer switch-off");
        assert!(matches!(sub, WallLawOutcome::SublayerResolved { .. }));
    }

    #[test]
    fn sa_neg_is_smooth_across_zero_and_sst_sust_preserves_freestream() {
        let (nu_p, s_p, _) = sa_neg_source_and_nu_eff(1e-10, 1.5e-5, 10.0, 0.01);
        let (nu_m, s_m, _) = sa_neg_source_and_nu_eff(-1e-10, 1.5e-5, 10.0, 0.01);
        assert!((nu_p - 1.5e-5).abs() < 1e-10);
        assert!((nu_m - 1.5e-5).abs() < 1e-10);
        assert!(s_p.is_finite() && s_m.is_finite() && (s_p - s_m).abs() < 1e-6);

        let (k_amb, w_amb) = (1.0e-3, 10.0);
        let (sk, sw) = sst_sustaining_terms(k_amb, w_amb);
        // Exact balance against decay terms: -beta* k w + sk == 0 and -beta2 w^2 + sw == 0.
        assert!((-SST_BETA_STAR * k_amb * w_amb + sk).abs() < 1e-15);
        assert!((-SST_BETA_2 * w_amb * w_amb + sw).abs() < 1e-15);
        assert_eq!(axisymmetric_jacobian_diag(1.0, -3.0, 2.0), 0.0);
        assert!(axisymmetric_jacobian_diag(1.0, 3.0, 2.0) < 0.0);
    }
}
