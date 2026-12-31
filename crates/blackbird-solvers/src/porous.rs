// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Porous Media (PBM, Darcy–Forchheimer / Ergun) and Virtual Blade Modeling
//! (VBM, actuator-disk / radial blade-element momentum source terms).

use serde::{Deserialize, Serialize};
use thiserror::Error;

#[derive(Debug, Error)]
pub enum PorousError {
    #[error("invalid porous/VBM parameter '{field}': {reason}")]
    InvalidParam { field: &'static str, reason: String },
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DarcyForchheimerParams {
    /// Dynamic viscosity `mu` [Pa·s].
    pub mu_pa_s: f64,
    /// Fluid density `rho` [kg/m^3].
    pub rho_kg_m3: f64,
    /// Intrinsic permeability `K` [m^2].
    pub permeability_m2: f64,
    /// Inertial Forchheimer coefficient `C_F` [1/m].
    pub forchheimer_inv_m: f64,
}

impl DarcyForchheimerParams {
    pub fn validate(&self) -> Result<(), PorousError> {
        for (field, val) in [
            ("mu_pa_s", self.mu_pa_s),
            ("rho_kg_m3", self.rho_kg_m3),
            ("permeability_m2", self.permeability_m2),
        ] {
            if !val.is_finite() || val <= 0.0 {
                return Err(PorousError::InvalidParam {
                    field,
                    reason: format!("must be finite and > 0, got {val}"),
                });
            }
        }
        if !self.forchheimer_inv_m.is_finite() || self.forchheimer_inv_m < 0.0 {
            return Err(PorousError::InvalidParam {
                field: "forchheimer_inv_m",
                reason: format!("must be finite and >= 0, got {}", self.forchheimer_inv_m),
            });
        }
        Ok(())
    }
}

/// Volumetric Darcy–Forchheimer momentum sink `S = -(mu/K) u - 0.5 C_F rho |u| u` [N/m^3].
pub fn porous_momentum_sink(
    p: &DarcyForchheimerParams,
    u: [f64; 3],
) -> Result<[f64; 3], PorousError> {
    p.validate()?;
    let umag = (u[0] * u[0] + u[1] * u[1] + u[2] * u[2]).sqrt();
    let coeff = -(p.mu_pa_s / p.permeability_m2 + 0.5 * p.forchheimer_inv_m * p.rho_kg_m3 * umag);
    Ok([coeff * u[0], coeff * u[1], coeff * u[2]])
}

/// Pressure drop `Delta_p` across a porous plug of thickness `length_m` at superficial
/// velocity `u_mps` [Pa].
pub fn porous_pressure_drop(
    p: &DarcyForchheimerParams,
    u_mps: f64,
    length_m: f64,
) -> Result<f64, PorousError> {
    if !length_m.is_finite() || length_m <= 0.0 {
        return Err(PorousError::InvalidParam {
            field: "length_m",
            reason: format!("must be finite and > 0, got {length_m}"),
        });
    }
    let s = porous_momentum_sink(p, [u_mps, 0.0, 0.0])?;
    Ok(-s[0] * length_m)
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct VbmDiskParams {
    pub radius_m: f64,
    pub rho_kg_m3: f64,
    pub v_inf_mps: f64,
    pub thrust_n: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct VbmDiskResult {
    pub area_m2: f64,
    pub induced_velocity_mps: f64,
    pub exit_velocity_mps: f64,
    pub ideal_power_w: f64,
    pub pressure_jump_pa: f64,
}

/// Rankine–Froude Virtual Blade Model actuator-disk momentum jump.
pub fn vbm_actuator_disk(p: &VbmDiskParams) -> Result<VbmDiskResult, PorousError> {
    for (field, val) in [
        ("radius_m", p.radius_m),
        ("rho_kg_m3", p.rho_kg_m3),
        ("thrust_n", p.thrust_n),
    ] {
        if !val.is_finite() || val <= 0.0 {
            return Err(PorousError::InvalidParam {
                field,
                reason: format!("must be finite and > 0, got {val}"),
            });
        }
    }
    if !p.v_inf_mps.is_finite() || p.v_inf_mps < 0.0 {
        return Err(PorousError::InvalidParam {
            field: "v_inf_mps",
            reason: format!("must be finite and >= 0, got {}", p.v_inf_mps),
        });
    }
    let area = std::f64::consts::PI * p.radius_m * p.radius_m;
    let dp = p.thrust_n / area;
    let v_i = 0.5
        * (-p.v_inf_mps + (p.v_inf_mps * p.v_inf_mps + 2.0 * dp / p.rho_kg_m3).sqrt());
    let v_exit = p.v_inf_mps + 2.0 * v_i;
    let power = p.thrust_n * (p.v_inf_mps + v_i);
    Ok(VbmDiskResult {
        area_m2: area,
        induced_velocity_mps: v_i,
        exit_velocity_mps: v_exit,
        ideal_power_w: power,
        pressure_jump_pa: dp,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn porous_plug_matches_darcy_forchheimer_exact() {
        let p = DarcyForchheimerParams {
            mu_pa_s: 1.8e-5,
            rho_kg_m3: 1.225,
            permeability_m2: 1.0e-9,
            forchheimer_inv_m: 100.0,
        };
        let dp = porous_pressure_drop(&p, 2.0, 0.05).unwrap();
        let exact = (1.8e-5 / 1.0e-9 * 2.0 + 0.5 * 100.0 * 1.225 * 4.0) * 0.05;
        assert!((dp - exact).abs() / exact < 1e-14);
    }

    #[test]
    fn vbm_hover_matches_rankine_froude_momentum_theory() {
        let res = vbm_actuator_disk(&VbmDiskParams {
            radius_m: 0.5,
            rho_kg_m3: 1.225,
            v_inf_mps: 0.0,
            thrust_n: 50.0,
        })
        .unwrap();
        let v_i_exact = (50.0 / (2.0 * 1.225 * res.area_m2)).sqrt();
        assert!((res.induced_velocity_mps - v_i_exact).abs() < 1e-12);
        assert!((res.exit_velocity_mps - 2.0 * v_i_exact).abs() < 1e-12);
    }
}
