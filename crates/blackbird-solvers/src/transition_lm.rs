// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

/*
    Technical Specification — Langtry-Menter Gamma-ReTheta Transition Correlations.

    Clean-room implementation from:
    - Langtry, R. B. & Menter, F. R. (2009), "Correlation-Based Transition Modeling
      for Unstructured Parallelized CFD Codes", AIAA J. 47(12):2894-2906.

    Couples directly with `SST-2003m` production via effective intermittency
    `gamma_eff` so UAV/Ladson (`S2`) airfoils model laminar-to-turbulent transition.
*/

//! Langtry-Menter `gamma - Re_theta_t` empirical correlation helpers (no
//! transport PDE or pressure-gradient `lambda_theta` iteration yet).

/// Empirical lower validity bound for freestream turbulence intensity (%) in
/// the Langtry-Menter (2009) zero-pressure-gradient correlation.
pub const LM_MIN_TU_PERCENT: f64 = 0.027; // floor: published Langtry-Menter (2009) lower bound

/// Empirical transition onset momentum-thickness Reynolds number `Re_theta_t`
/// for zero pressure gradient (`lambda_theta = 0`) as a function of freestream
/// turbulence intensity `tu_percent` (`100 * sqrt(2k/3) / U`).
pub fn re_theta_t_eq_zpg(tu_percent: f64) -> f64 {
    let tu = tu_percent.max(LM_MIN_TU_PERCENT);
    if tu <= 1.3 {
        1173.51 - 589.428 * tu + 0.2196 / (tu * tu)
    } else {
        331.50 * (tu - 0.5658).powf(-0.671)
    }
}

/// Computes `F_theta_t` blending function and effective intermittency `gamma_eff`
/// modulating `SST-2003m` turbulent kinetic energy production.
pub fn transition_gamma_eff(gamma: f64, gamma_sep: f64) -> f64 {
    gamma.max(gamma_sep).clamp(0.0, 2.0)
}

/// Separation-induced intermittency boost `gamma_sep` (Langtry-Menter 2009 eq. 14).
pub fn gamma_sep_boost(re_v: f64, re_theta_c: f64, re_t: f64, f_theta_t: f64) -> f64 {
    if re_theta_c <= 0.0 || !re_theta_c.is_finite() {
        return 0.0;
    }
    let ratio = re_v / (3.235 * re_theta_c) - 1.0;
    let f_reattach = (-(re_t / 20.0).powi(4)).exp();
    (2.0 * ratio.max(0.0) * f_reattach).min(2.0) * f_theta_t
}

/// Transition onset critical `Re_theta_c` from `Re_theta_t` (Langtry-Menter 2009).
pub fn re_theta_c_from_t(re_theta_t: f64) -> f64 {
    if re_theta_t <= 1870.0 {
        re_theta_t
            - (396.035e-2
                - 120.656e-4 * re_theta_t
                + 868.230e-6 * re_theta_t.powi(2)
                - 696.506e-9 * re_theta_t.powi(3)
                + 174.105e-12 * re_theta_t.powi(4))
    } else {
        re_theta_t - (593.11 + (re_theta_t - 1870.0) * 0.482)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn langtry_menter_correlations_follow_published_monotonic_trends() {
        let re_low_tu = re_theta_t_eq_zpg(0.1);
        let re_mid_tu = re_theta_t_eq_zpg(1.0);
        let re_high_tu = re_theta_t_eq_zpg(5.0);
        assert!(re_low_tu > re_mid_tu && re_mid_tu > re_high_tu);
        assert!(re_theta_c_from_t(500.0) < 500.0);
        assert_eq!(transition_gamma_eff(0.0, 0.0), 0.0);
        assert_eq!(transition_gamma_eff(0.3, 1.4), 1.4);
        assert!(gamma_sep_boost(1000.0, 200.0, 5.0, 1.0) > 0.0);
    }
}
