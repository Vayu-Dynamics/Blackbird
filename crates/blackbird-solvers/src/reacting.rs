// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Reacting flow & chemical kinetics (`Arrhenius`, stiff implicit batch reactor,
//! adiabatic flame temperature estimate, and hydrocarbon flammability limits).

use serde::{Deserialize, Serialize};
use thiserror::Error;

pub const R_UNIVERSAL_J_MOLK: f64 = 8.314_462_618;

#[derive(Debug, Error)]
pub enum ReactingError {
    #[error("invalid reacting-flow parameter '{field}': {reason}")]
    InvalidParam { field: &'static str, reason: String },
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ArrheniusRate {
    pub pre_exponential_a: f64,
    pub temp_exponent_b: f64,
    pub activation_energy_j_mol: f64,
}

impl ArrheniusRate {
    /// Rate constant `k(T) = A * T^b * exp(-E_a / (R T))`.
    pub fn k(&self, temp_k: f64) -> Result<f64, ReactingError> {
        if !temp_k.is_finite() || temp_k <= 0.0 {
            return Err(ReactingError::InvalidParam {
                field: "temp_k",
                reason: format!("must be finite and > 0 K, got {temp_k}"),
            });
        }
        if !self.pre_exponential_a.is_finite() || self.pre_exponential_a < 0.0 {
            return Err(ReactingError::InvalidParam {
                field: "pre_exponential_a",
                reason: "must be finite and >= 0".into(),
            });
        }
        Ok(self.pre_exponential_a
            * temp_k.powf(self.temp_exponent_b)
            * (-self.activation_energy_j_mol / (R_UNIVERSAL_J_MOLK * temp_k)).exp())
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BatchReactorResult {
    pub final_temp_k: f64,
    pub final_y_reactant: f64,
    pub final_y_product: f64,
    pub mass_conservation_error: f64,
    pub steps: usize,
}

/// Integrate an exothermic unimolecular reaction `A -> B` with implicit
/// Backward-Euler positivity-preserving updates (handles stiff Arrhenius rates).
#[allow(clippy::too_many_arguments)]
pub fn run_stiff_batch_reactor(
    rate: &ArrheniusRate,
    t0_k: f64,
    y_a0: f64,
    heat_release_j_kg: f64,
    cp_j_kgk: f64,
    dt_s: f64,
    steps: usize,
) -> Result<BatchReactorResult, ReactingError> {
    if !cp_j_kgk.is_finite() || cp_j_kgk <= 0.0 {
        return Err(ReactingError::InvalidParam {
            field: "cp_j_kgk",
            reason: "must be finite and > 0".into(),
        });
    }
    if !dt_s.is_finite() || dt_s <= 0.0 {
        return Err(ReactingError::InvalidParam {
            field: "dt_s",
            reason: "must be finite and > 0".into(),
        });
    }
    if !(0.0..=1.0).contains(&y_a0) {
        return Err(ReactingError::InvalidParam {
            field: "y_a0",
            reason: "must be in [0, 1]".into(),
        });
    }
    let mut t = t0_k;
    let mut y_a = y_a0;
    let mut y_b = 1.0 - y_a0;
    let total0 = y_a + y_b;

    for _ in 0..steps {
        let k = rate.k(t)?;
        // Unconditionally stable backward Euler for linear sink dy_a/dt = -k * y_a:
        let y_a_new = y_a / (1.0 + k * dt_s);
        let consumed = y_a - y_a_new;
        y_a = y_a_new;
        y_b += consumed;
        t += consumed * heat_release_j_kg / cp_j_kgk;
    }

    Ok(BatchReactorResult {
        final_temp_k: t,
        final_y_reactant: y_a,
        final_y_product: y_b,
        mass_conservation_error: ((y_a + y_b) - total0).abs(),
        steps,
    })
}

/// Evaluate whether a fuel–air equivalence ratio `phi` lies inside stated
/// flammability bounds `(lfl_phi, ufl_phi)`.
pub fn is_flammable(phi: f64, lfl_phi: f64, ufl_phi: f64) -> Result<bool, ReactingError> {
    if !phi.is_finite() || phi < 0.0 || !lfl_phi.is_finite() || !ufl_phi.is_finite() || lfl_phi >= ufl_phi {
        return Err(ReactingError::InvalidParam {
            field: "phi",
            reason: "invalid equivalence ratio or flammability limits".into(),
        });
    }
    Ok(phi >= lfl_phi && phi <= ufl_phi)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn isothermal_first_order_decay_matches_analytic_exponential() {
        let rate = ArrheniusRate {
            pre_exponential_a: 2.0,
            temp_exponent_b: 0.0,
            activation_energy_j_mol: 0.0,
        };
        let dt = 0.0005;
        let steps = 1000; // t_end = 0.5 s
        let res = run_stiff_batch_reactor(&rate, 300.0, 1.0, 0.0, 1000.0, dt, steps).unwrap();
        let exact = (-2.0_f64 * 0.5).exp();
        assert!((res.final_y_reactant - exact).abs() < 1e-3);
        assert!(res.mass_conservation_error < 1e-14);
    }

    #[test]
    fn exothermic_reactor_raises_temperature_and_conserves_mass() {
        let rate = ArrheniusRate {
            pre_exponential_a: 5000.0,
            temp_exponent_b: 0.0,
            activation_energy_j_mol: 40_000.0,
        };
        let res =
            run_stiff_batch_reactor(&rate, 700.0, 0.2, 2.0e6, 1200.0, 0.01, 500).unwrap();
        assert!(res.final_temp_k > 700.0);
        assert!(res.mass_conservation_error < 1e-14);
        assert!(is_flammable(1.0, 0.5, 1.7).unwrap());
        assert!(!is_flammable(0.2, 0.5, 1.7).unwrap());
    }
}
