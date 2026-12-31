// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Directed Energy Deposition (DED) laser/wire heat-source & toolpath model:
//! - **Goldak double-ellipsoidal heat flux** (`goldak_heat_flux`, Goldak et al. 1984)
//! - **Analytic Rosenthal moving point-source** temperature field (`rosenthal_temperature_k`)
//! - **Toolpath deposition integrator** (`simulate_ded_toolpath`) tracking
//!   deposited mass/volume, energy input, and peak melt-pool temperature.

use serde::{Deserialize, Serialize};

use crate::ProcessError;

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GoldakParams {
    pub power_w: f64,
    pub absorptivity: f64,
    pub a_front_m: f64,
    pub a_rear_m: f64,
    pub b_half_width_m: f64,
    pub c_depth_m: f64,
    pub f_front: f64,
    pub f_rear: f64,
}

impl GoldakParams {
    pub fn validate(&self) -> Result<(), ProcessError> {
        for (field, val) in [
            ("power_w", self.power_w),
            ("a_front_m", self.a_front_m),
            ("a_rear_m", self.a_rear_m),
            ("b_half_width_m", self.b_half_width_m),
            ("c_depth_m", self.c_depth_m),
        ] {
            if !val.is_finite() || val <= 0.0 {
                return Err(ProcessError::InvalidParam {
                    field,
                    reason: format!("must be finite and > 0, got {val}"),
                });
            }
        }
        if !self.absorptivity.is_finite() || self.absorptivity <= 0.0 || self.absorptivity > 1.0 {
            return Err(ProcessError::InvalidParam {
                field: "absorptivity",
                reason: format!("must be in (0, 1], got {}", self.absorptivity),
            });
        }
        if (self.f_front + self.f_rear - 2.0).abs() > 1e-6 {
            return Err(ProcessError::InvalidParam {
                field: "f_front/f_rear",
                reason: format!(
                    "f_front + f_rear must equal 2.0 (Goldak normalization), got {}",
                    self.f_front + self.f_rear
                ),
            });
        }
        Ok(())
    }
}

/// Evaluate Goldak double-ellipsoidal volumetric heat source `[W/m^3]` at local
/// coordinates `(xi, y, z)` relative to the beam center (`xi >= 0` is ahead of beam,
/// `z <= 0` is into the substrate).
pub fn goldak_heat_flux(
    p: &GoldakParams,
    xi: f64,
    y: f64,
    z: f64,
) -> Result<f64, ProcessError> {
    p.validate()?;
    let q_eff = p.absorptivity * p.power_w;
    let factor = 6.0 * (3.0_f64).sqrt() * q_eff / (std::f64::consts::PI.powf(1.5) * p.b_half_width_m * p.c_depth_m);
    let (a, f) = if xi >= 0.0 {
        (p.a_front_m, p.f_front)
    } else {
        (p.a_rear_m, p.f_rear)
    };
    let exponent = -3.0
        * ((xi / a).powi(2) + (y / p.b_half_width_m).powi(2) + (z / p.c_depth_m).powi(2));
    Ok((factor * f / a) * exponent.exp())
}

/// Analytic Rosenthal 3D semi-infinite moving point-source temperature `[K]`
/// at offset `(xi, y, z)` from a laser moving at `speed_mps` along `+x`.
#[allow(clippy::too_many_arguments)]
pub fn rosenthal_temperature_k(
    t_ambient_k: f64,
    power_absorbed_w: f64,
    k_w_mk: f64,
    rho_kg_m3: f64,
    cp_j_kgk: f64,
    speed_mps: f64,
    xi: f64,
    y: f64,
    z: f64,
) -> Result<f64, ProcessError> {
    for (field, val) in [
        ("t_ambient_k", t_ambient_k),
        ("power_absorbed_w", power_absorbed_w),
        ("k_w_mk", k_w_mk),
        ("rho_kg_m3", rho_kg_m3),
        ("cp_j_kgk", cp_j_kgk),
        ("speed_mps", speed_mps),
    ] {
        if !val.is_finite() || val <= 0.0 {
            return Err(ProcessError::InvalidParam {
                field,
                reason: format!("must be finite and > 0, got {val}"),
            });
        }
    }
    let r = (xi * xi + y * y + z * z).sqrt();
    if r <= 1e-12 {
        return Err(ProcessError::InvalidParam {
            field: "r",
            reason: "Rosenthal point source is singular at r=0".into(),
        });
    }
    let alpha = k_w_mk / (rho_kg_m3 * cp_j_kgk);
    let dt = (power_absorbed_w / (2.0 * std::f64::consts::PI * k_w_mk * r))
        * (-(speed_mps * (r + xi)) / (2.0 * alpha)).exp();
    Ok(t_ambient_k + dt)
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DedWaypoint {
    pub t_s: f64,
    pub pos_m: [f64; 3],
    pub laser_on: bool,
    pub bead_area_m2: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DedConfig {
    pub goldak: GoldakParams,
    pub rho_kg_m3: f64,
    pub k_w_mk: f64,
    pub cp_j_kgk: f64,
    pub t_ambient_k: f64,
    pub waypoints: Vec<DedWaypoint>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DedResult {
    pub total_track_length_m: f64,
    pub deposited_volume_m3: f64,
    pub deposited_mass_kg: f64,
    pub total_absorbed_energy_j: f64,
    pub peak_farfield_temp_k: f64,
}

/// Integrate DED toolpath kinematics, deposited bead volume/mass, absorbed
/// laser energy, and characteristic Rosenthal peak temperature at 2 mm offset.
pub fn simulate_ded_toolpath(cfg: &DedConfig) -> Result<DedResult, ProcessError> {
    cfg.goldak.validate()?;
    if cfg.waypoints.len() < 2 {
        return Err(ProcessError::EmptyToolpath);
    }
    let mut track_len = 0.0_f64;
    let mut dep_vol = 0.0_f64;
    let mut energy = 0.0_f64;
    let mut peak_t = cfg.t_ambient_k;
    let q_abs = cfg.goldak.power_w * cfg.goldak.absorptivity;

    for pair in cfg.waypoints.windows(2) {
        let a = &pair[0];
        let b = &pair[1];
        let dt = b.t_s - a.t_s;
        if !dt.is_finite() || dt <= 0.0 {
            return Err(ProcessError::InvalidParam {
                field: "t_s",
                reason: format!("waypoint timestamps must strictly increase (dt={dt})"),
            });
        }
        let dx = b.pos_m[0] - a.pos_m[0];
        let dy = b.pos_m[1] - a.pos_m[1];
        let dz = b.pos_m[2] - a.pos_m[2];
        let ds = (dx * dx + dy * dy + dz * dz).sqrt();
        if b.laser_on {
            track_len += ds;
            dep_vol += ds * b.bead_area_m2;
            energy += q_abs * dt;
            if ds > 0.0 {
                let v = ds / dt;
                let t_off = rosenthal_temperature_k(
                    cfg.t_ambient_k,
                    q_abs,
                    cfg.k_w_mk,
                    cfg.rho_kg_m3,
                    cfg.cp_j_kgk,
                    v,
                    -0.002,
                    0.0,
                    0.0,
                )?;
                peak_t = peak_t.max(t_off);
            }
        }
    }

    Ok(DedResult {
        total_track_length_m: track_len,
        deposited_volume_m3: dep_vol,
        deposited_mass_kg: dep_vol * cfg.rho_kg_m3,
        total_absorbed_energy_j: energy,
        peak_farfield_temp_k: peak_t,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn goldak_flux_integrates_conservatively_and_peaks_at_origin() {
        let p = GoldakParams {
            power_w: 1200.0,
            absorptivity: 0.35,
            a_front_m: 0.001,
            a_rear_m: 0.003,
            b_half_width_m: 0.0015,
            c_depth_m: 0.001,
            f_front: 0.6,
            f_rear: 1.4,
        };
        let q0 = goldak_heat_flux(&p, 0.0, 0.0, 0.0).unwrap();
        let q_far = goldak_heat_flux(&p, 0.01, 0.01, -0.01).unwrap();
        assert!(q0 > 0.0 && q_far < 1e-6 * q0);
        // Verify semi-ellipsoid half-space integral (z <= 0) == Q_eff using midpoint rule.
        let dx = 0.0002;
        let mut sum = 0.0;
        let mut x = -0.008 + 0.5 * dx;
        while x < 0.004 {
            let mut y = -0.005 + 0.5 * dx;
            while y < 0.005 {
                let mut z = -0.004 + 0.5 * dx;
                while z < 0.0 {
                    sum += goldak_heat_flux(&p, x, y, z).unwrap() * dx * dx * dx;
                    z += dx;
                }
                y += dx;
            }
            x += dx;
        }
        let q_eff = p.power_w * p.absorptivity;
        // Over z <= 0 with f_front + f_rear = 2, the half-space integral equals q_eff.
        // Note: 6*sqrt(3)/(pi^(3/2)) * (pi/3)^(3/2) = 2; half over z <= 0 is 1 * (f_f/2 + f_r/2) * q_eff = q_eff.
        let rel = (sum - q_eff).abs() / q_eff;
        assert!(rel < 0.01, "Goldak integral={sum:.2} expected={q_eff:.2} rel={rel:.4}");
    }

    #[test]
    fn ded_toolpath_conserves_deposited_mass_and_energy() {
        let cfg = DedConfig {
            goldak: GoldakParams {
                power_w: 1500.0,
                absorptivity: 0.4,
                a_front_m: 0.001,
                a_rear_m: 0.003,
                b_half_width_m: 0.0015,
                c_depth_m: 0.001,
                f_front: 0.6,
                f_rear: 1.4,
            },
            rho_kg_m3: 4430.0, // Ti-6Al-4V
            k_w_mk: 6.7,
            cp_j_kgk: 526.0,
            t_ambient_k: 293.15,
            waypoints: vec![
                DedWaypoint {
                    t_s: 0.0,
                    pos_m: [0.0, 0.0, 0.0],
                    laser_on: false,
                    bead_area_m2: 1.0e-6,
                },
                DedWaypoint {
                    t_s: 5.0,
                    pos_m: [0.05, 0.0, 0.0],
                    laser_on: true,
                    bead_area_m2: 1.0e-6,
                },
                DedWaypoint {
                    t_s: 6.0,
                    pos_m: [0.05, 0.002, 0.0],
                    laser_on: false,
                    bead_area_m2: 1.0e-6,
                },
                DedWaypoint {
                    t_s: 11.0,
                    pos_m: [0.0, 0.002, 0.0],
                    laser_on: true,
                    bead_area_m2: 1.0e-6,
                },
            ],
        };
        let res = simulate_ded_toolpath(&cfg).unwrap();
        assert!((res.total_track_length_m - 0.10).abs() < 1e-12);
        assert!((res.deposited_volume_m3 - 1.0e-7).abs() < 1e-16);
        assert!((res.deposited_mass_kg - 4.43e-4).abs() < 1e-10);
        assert!((res.total_absorbed_energy_j - 6000.0).abs() < 1e-9);
        assert!(res.peak_farfield_temp_k > cfg.t_ambient_k);
    }
}
