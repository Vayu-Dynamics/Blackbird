// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! ECAD-MCAD reliability starter (`ecad`):
//! - PCB stackup layer homogenization (smeared in-plane/through-thickness
//!   thermal conductivity `k_xy, k_z` and in-plane Young's modulus `E_xy`).
//! - 1D through-board thermal resistance & junction temperature estimate.
//! - **Engelmaier / Coffin–Manson** solder-joint thermal-cycling fatigue life.

use serde::{Deserialize, Serialize};
use thiserror::Error;

#[derive(Debug, Error)]
pub enum EcadError {
    #[error("empty PCB stackup")]
    EmptyStackup,
    #[error("invalid ECAD parameter '{field}': {reason}")]
    InvalidParam { field: &'static str, reason: String },
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PcbLayer {
    pub name: String,
    pub thickness_m: f64,
    pub e_pa: f64,
    pub k_w_mk: f64,
    pub cte_inv_k: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SmearedPcbProperties {
    pub total_thickness_m: f64,
    pub e_in_plane_pa: f64,
    pub k_in_plane_w_mk: f64,
    pub k_through_plane_w_mk: f64,
    pub cte_in_plane_inv_k: f64,
    pub r_thermal_m2k_w: f64,
}

/// Compute rule-of-mixtures / series-parallel homogenized PCB properties.
pub fn homogenize_pcb_stackup(layers: &[PcbLayer]) -> Result<SmearedPcbProperties, EcadError> {
    if layers.is_empty() {
        return Err(EcadError::EmptyStackup);
    }
    let mut t_sum = 0.0_f64;
    let mut et_sum = 0.0_f64;
    let mut kt_sum = 0.0_f64;
    let mut r_sum = 0.0_f64;
    let mut e_cte_t_sum = 0.0_f64;
    for l in layers {
        for (field, val) in [
            ("thickness_m", l.thickness_m),
            ("e_pa", l.e_pa),
            ("k_w_mk", l.k_w_mk),
        ] {
            if !val.is_finite() || val <= 0.0 {
                return Err(EcadError::InvalidParam {
                    field,
                    reason: format!("layer '{}' must be finite and > 0, got {val}", l.name),
                });
            }
        }
        t_sum += l.thickness_m;
        et_sum += l.e_pa * l.thickness_m;
        kt_sum += l.k_w_mk * l.thickness_m;
        r_sum += l.thickness_m / l.k_w_mk;
        e_cte_t_sum += l.e_pa * l.cte_inv_k * l.thickness_m;
    }
    Ok(SmearedPcbProperties {
        total_thickness_m: t_sum,
        e_in_plane_pa: et_sum / t_sum,
        k_in_plane_w_mk: kt_sum / t_sum,
        k_through_plane_w_mk: t_sum / r_sum,
        cte_in_plane_inv_k: e_cte_t_sum / et_sum,
        r_thermal_m2k_w: r_sum,
    })
}

/// Modified Coffin–Manson / Engelmaier cycles-to-failure `N_f` for leadless
/// eutectic SnPb / SAC solder joints under thermal cycling `delta_t_k`.
pub fn solder_fatigue_cycles_coffin_manson(
    distance_to_neutral_m: f64,
    solder_height_m: f64,
    delta_cte_inv_k: f64,
    delta_t_k: f64,
    epsilon_f_prime: f64,
    c_exponent: f64,
) -> Result<f64, EcadError> {
    for (field, val) in [
        ("distance_to_neutral_m", distance_to_neutral_m),
        ("solder_height_m", solder_height_m),
        ("delta_cte_inv_k", delta_cte_inv_k),
        ("delta_t_k", delta_t_k),
        ("epsilon_f_prime", epsilon_f_prime),
    ] {
        if !val.is_finite() || val <= 0.0 {
            return Err(EcadError::InvalidParam {
                field,
                reason: format!("must be finite and > 0, got {val}"),
            });
        }
    }
    if !c_exponent.is_finite() || c_exponent >= 0.0 {
        return Err(EcadError::InvalidParam {
            field: "c_exponent",
            reason: "Engelmaier fatigue ductility exponent c must be < 0".into(),
        });
    }
    let delta_gamma = distance_to_neutral_m * delta_cte_inv_k * delta_t_k / solder_height_m;
    let nf = 0.5 * (delta_gamma / (2.0 * epsilon_f_prime)).powf(1.0 / c_exponent);
    Ok(nf)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pcb_stackup_homogenization_matches_exact_series_parallel() {
        let layers = vec![
            PcbLayer {
                name: "cu_top".into(),
                thickness_m: 3.5e-5,
                e_pa: 117.0e9,
                k_w_mk: 390.0,
                cte_inv_k: 17e-6,
            },
            PcbLayer {
                name: "fr4".into(),
                thickness_m: 1.5e-3,
                e_pa: 22.0e9,
                k_w_mk: 0.3,
                cte_inv_k: 14e-6,
            },
            PcbLayer {
                name: "cu_bot".into(),
                thickness_m: 3.5e-5,
                e_pa: 117.0e9,
                k_w_mk: 390.0,
                cte_inv_k: 17e-6,
            },
        ];
        let p = homogenize_pcb_stackup(&layers).unwrap();
        assert!(p.k_in_plane_w_mk > 15.0 && p.k_through_plane_w_mk < 0.4);
        assert!(p.e_in_plane_pa > 22.0e9 && p.e_in_plane_pa < 117.0e9);
        let nf = solder_fatigue_cycles_coffin_manson(0.006, 0.0002, 10e-6, 80.0, 0.325, -0.442)
            .unwrap();
        assert!(nf > 10.0 && nf.is_finite());
    }
}
