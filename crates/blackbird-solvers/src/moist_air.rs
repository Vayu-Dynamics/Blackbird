// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Hydro / Moist-Air psychrometrics & equilibrium condensation model:
//! - **Buck (1981) saturation vapor pressure** over liquid water (`-20 °C..+100 °C`).
//! - **Humidity ratio**, **relative humidity**, **dewpoint**, **moist-air density**.
//! - **Latent heat of vaporization** & simple **homogeneous-equilibrium**
//!   condensation mass fraction when vapor exceeds saturation.

use serde::{Deserialize, Serialize};
use thiserror::Error;

pub const EPS_WATER_AIR: f64 = 0.621945; // M_w / M_dry
pub const LATENT_HEAT_WATER_J_KG: f64 = 2.501e6; // h_fg at 0 °C [J/kg]
pub const CP_DRY_AIR_J_KGK: f64 = 1005.0;
pub const R_DRY_AIR_J_KGK: f64 = 287.058;

#[derive(Debug, Error)]
pub enum MoistAirError {
    #[error("invalid moist-air parameter '{field}': {reason}")]
    InvalidParam { field: &'static str, reason: String },
}

/// Buck (1981) saturation vapor pressure over liquid water [Pa] for `temp_k`
/// (`253.15 K <= temp_k <= 373.15 K` recommended; refuses non-positive/non-finite).
pub fn saturation_vapor_pressure_pa(temp_k: f64) -> Result<f64, MoistAirError> {
    if !temp_k.is_finite() || temp_k <= 0.0 {
        return Err(MoistAirError::InvalidParam {
            field: "temp_k",
            reason: format!("must be finite and > 0 K, got {temp_k}"),
        });
    }
    let tc = temp_k - 273.15;
    let p_kpa = 0.61121 * ((18.678 - tc / 234.5) * (tc / (257.14 + tc))).exp();
    Ok(p_kpa * 1000.0)
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MoistAirState {
    pub temp_k: f64,
    pub pressure_pa: f64,
    pub relative_humidity: f64,
    pub p_sat_pa: f64,
    pub humidity_ratio_kg_kg: f64,
    pub moist_density_kg_m3: f64,
    pub enthalpy_j_kg: f64,
    pub dewpoint_k: f64,
    pub condensed_mass_fraction: f64,
}

/// Evaluate complete psychrometric & condensation state from `(temp_k, pressure_pa, rh)`.
pub fn evaluate_moist_air(
    temp_k: f64,
    pressure_pa: f64,
    relative_humidity: f64,
) -> Result<MoistAirState, MoistAirError> {
    if !pressure_pa.is_finite() || pressure_pa <= 0.0 {
        return Err(MoistAirError::InvalidParam {
            field: "pressure_pa",
            reason: format!("must be finite and > 0, got {pressure_pa}"),
        });
    }
    if !relative_humidity.is_finite() || relative_humidity < 0.0 {
        return Err(MoistAirError::InvalidParam {
            field: "relative_humidity",
            reason: format!("must be finite and >= 0, got {relative_humidity}"),
        });
    }
    let p_sat = saturation_vapor_pressure_pa(temp_k)?;
    let pv_raw = relative_humidity * p_sat;
    if pv_raw >= pressure_pa {
        return Err(MoistAirError::InvalidParam {
            field: "relative_humidity",
            reason: "vapor pressure exceeds total pressure".into(),
        });
    }
    let w_sat = EPS_WATER_AIR * p_sat / (pressure_pa - p_sat);
    let w_raw = EPS_WATER_AIR * pv_raw / (pressure_pa - pv_raw);
    let (w, cond) = if relative_humidity > 1.0 {
        (w_sat, (w_raw - w_sat) / (1.0 + w_raw))
    } else {
        (w_raw, 0.0)
    };
    let pv_eff = relative_humidity.min(1.0) * p_sat;
    let tc = temp_k - 273.15;
    // Specific enthalpy [J/kg dry air]
    let h = CP_DRY_AIR_J_KGK * tc + w * (LATENT_HEAT_WATER_J_KG + 1860.0 * tc);
    // Moist density: rho = p_d/(R_d T) + p_v/(R_v T)
    let r_v = 461.495;
    let rho = (pressure_pa - pv_eff) / (R_DRY_AIR_J_KGK * temp_k) + pv_eff / (r_v * temp_k);
    // Magnus inverse dewpoint [K]
    let rh_eff = relative_humidity.clamp(1e-6, 1.0);
    let gamma_m = (rh_eff).ln() + (17.625 * tc) / (243.04 + tc);
    let td_c = 243.04 * gamma_m / (17.625 - gamma_m);
    Ok(MoistAirState {
        temp_k,
        pressure_pa,
        relative_humidity,
        p_sat_pa: p_sat,
        humidity_ratio_kg_kg: w,
        moist_density_kg_m3: rho,
        enthalpy_j_kg: h,
        dewpoint_k: td_c + 273.15,
        condensed_mass_fraction: cond,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn buck_saturation_matches_ashrae_reference_within_half_percent() {
        // Water saturation at 20 C (293.15 K): ~2338.8 Pa; at 100 C (373.15 K): ~101325 Pa
        let p20 = saturation_vapor_pressure_pa(293.15).unwrap();
        let p100 = saturation_vapor_pressure_pa(373.15).unwrap();
        assert!((p20 - 2338.8).abs() / 2338.8 < 0.005, "p20={p20}");
        assert!((p100 - 101325.0).abs() / 101325.0 < 0.005, "p100={p100}");
    }

    #[test]
    fn supersaturated_air_condenses_excess_moisture() {
        let s = evaluate_moist_air(293.15, 101_325.0, 1.2).unwrap();
        assert!(s.condensed_mass_fraction > 0.0);
        assert!((s.dewpoint_k - s.temp_k).abs() < 0.1);
    }
}
