// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! BLDC / PMSM electric motor design & efficiency-map model (`Motor-CAD`-class
//! open-literature analytical sizing; complements `blackbird-emag` FEM and
//! `blackbird-circuit` `MotorModel`).

use serde::{Deserialize, Serialize};
use thiserror::Error;

#[derive(Debug, Error)]
pub enum MotorDesignError {
    #[error("invalid motor design parameter '{field}': {reason}")]
    InvalidParam { field: &'static str, reason: String },
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PmsmConfig {
    pub pole_pairs: usize,
    pub phase_resistance_ohm: f64,
    /// Back-EMF constant `K_e` [V·s/rad] (equals `K_t` [N·m/A] in ideal SI units).
    pub k_e_vs_rad: f64,
    pub dc_bus_voltage_v: f64,
    /// Steinmetz iron-loss coefficient `k_fe` (`P_fe = k_fe * f^1.5`).
    pub steinmetz_k_fe: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MotorOperatingPoint {
    pub omega_rad_s: f64,
    pub torque_nm: f64,
    pub phase_current_a: f64,
    pub copper_loss_w: f64,
    pub iron_loss_w: f64,
    pub output_power_w: f64,
    pub efficiency: f64,
}

/// Evaluate one operating point on a PMSM/BLDC torque–speed map.
pub fn evaluate_pmsm_point(
    cfg: &PmsmConfig,
    omega_rad_s: f64,
    torque_nm: f64,
) -> Result<MotorOperatingPoint, MotorDesignError> {
    if cfg.pole_pairs == 0 {
        return Err(MotorDesignError::InvalidParam {
            field: "pole_pairs",
            reason: "must be >= 1".into(),
        });
    }
    for (field, val) in [
        ("phase_resistance_ohm", cfg.phase_resistance_ohm),
        ("k_e_vs_rad", cfg.k_e_vs_rad),
        ("dc_bus_voltage_v", cfg.dc_bus_voltage_v),
    ] {
        if !val.is_finite() || val <= 0.0 {
            return Err(MotorDesignError::InvalidParam {
                field,
                reason: format!("must be finite and > 0, got {val}"),
            });
        }
    }
    if !omega_rad_s.is_finite() || omega_rad_s < 0.0 || !torque_nm.is_finite() || torque_nm < 0.0 {
        return Err(MotorDesignError::InvalidParam {
            field: "omega/torque",
            reason: "must be finite and >= 0".into(),
        });
    }
    let current = torque_nm / cfg.k_e_vs_rad;
    let p_cu = 3.0 * current * current * cfg.phase_resistance_ohm;
    let freq_elec = (cfg.pole_pairs as f64) * omega_rad_s / (2.0 * std::f64::consts::PI);
    let p_fe = cfg.steinmetz_k_fe * freq_elec.powf(1.5);
    let p_out = torque_nm * omega_rad_s;
    let p_in = p_out + p_cu + p_fe;
    let eta = if p_in > 0.0 { p_out / p_in } else { 0.0 };
    Ok(MotorOperatingPoint {
        omega_rad_s,
        torque_nm,
        phase_current_a: current,
        copper_loss_w: p_cu,
        iron_loss_w: p_fe,
        output_power_w: p_out,
        efficiency: eta,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pmsm_efficiency_respects_energy_balance_and_bounds() {
        let cfg = PmsmConfig {
            pole_pairs: 7,
            phase_resistance_ohm: 0.08,
            k_e_vs_rad: 0.05,
            dc_bus_voltage_v: 24.0,
            steinmetz_k_fe: 0.002,
        };
        let pt = evaluate_pmsm_point(&cfg, 300.0, 0.5).unwrap();
        assert!(pt.efficiency > 0.7 && pt.efficiency < 1.0);
        let p_loss = pt.copper_loss_w + pt.iron_loss_w;
        assert!((pt.output_power_w / (pt.output_power_w + p_loss) - pt.efficiency).abs() < 1e-12);
    }
}
