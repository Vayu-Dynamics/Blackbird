// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Flexible Multibody Dynamics (MBD) — Craig–Bampton modal superelement state
//! and modal-coordinate integration coupled with rigid-body angular speed
//! (centrifugal stiffening term `omega^2 * k_geo`).

use serde::{Deserialize, Serialize};
use thiserror::Error;

#[derive(Debug, Error)]
pub enum FlexMbdError {
    #[error("invalid flexible body parameter: {0}")]
    InvalidParam(String),
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ModalFlexBody {
    pub name: String,
    /// Fixed-interface natural angular frequencies `omega_n` [rad/s].
    pub natural_freqs_rad_s: Vec<f64>,
    /// Modal damping ratios `zeta_n` (0 <= zeta < 1).
    pub damping_ratios: Vec<f64>,
    /// Generalized modal coordinates `q_n`.
    pub q: Vec<f64>,
    /// Generalized modal velocities `q_dot_n`.
    pub q_dot: Vec<f64>,
    /// Optional Southwell centrifugal stiffening coefficient per mode (`omega_eff^2 = omega_n^2 + c * spin^2`).
    pub centrifugal_coeff: Vec<f64>,
}

impl ModalFlexBody {
    pub fn validate(&self) -> Result<(), FlexMbdError> {
        let n = self.natural_freqs_rad_s.len();
        if n == 0
            || self.damping_ratios.len() != n
            || self.q.len() != n
            || self.q_dot.len() != n
            || self.centrifugal_coeff.len() != n
        {
            return Err(FlexMbdError::InvalidParam(
                "all modal vectors must be non-empty and equal length".into(),
            ));
        }
        for &w in &self.natural_freqs_rad_s {
            if !w.is_finite() || w <= 0.0 {
                return Err(FlexMbdError::InvalidParam(format!(
                    "natural frequency must be finite and > 0, got {w}"
                )));
            }
        }
        Ok(())
    }

    /// Advance modal coordinates by one implicit Newmark-beta (average-acceleration)
    /// step with generalized modal forces `gen_force` and rotor spin `spin_rad_s`.
    pub fn step_newmark(
        &mut self,
        gen_force: &[f64],
        spin_rad_s: f64,
        dt_s: f64,
    ) -> Result<(), FlexMbdError> {
        self.validate()?;
        if gen_force.len() != self.q.len() || !dt_s.is_finite() || dt_s <= 0.0 {
            return Err(FlexMbdError::InvalidParam(
                "gen_force length mismatch or non-positive dt_s".into(),
            ));
        }
        let s2 = spin_rad_s * spin_rad_s;
        for (i, &gf) in gen_force.iter().enumerate().take(self.q.len()) {
            let wn2 = self.natural_freqs_rad_s[i].powi(2) + self.centrifugal_coeff[i] * s2;
            let wn = wn2.sqrt();
            let c = 2.0 * self.damping_ratios[i] * wn;
            // Average-acceleration Newmark (beta = 1/4, gamma = 1/2), unit modal mass.
            let a_i = gf - c * self.q_dot[i] - wn2 * self.q[i];
            let k_eff = 1.0 + 0.5 * dt_s * c + 0.25 * dt_s * dt_s * wn2;
            let rhs = gf
                - c * (self.q_dot[i] + 0.5 * dt_s * a_i)
                - wn2 * (self.q[i] + dt_s * self.q_dot[i] + 0.25 * dt_s * dt_s * a_i);
            let a_new = rhs / k_eff;
            self.q[i] += dt_s * self.q_dot[i] + 0.25 * dt_s * dt_s * (a_i + a_new);
            self.q_dot[i] += 0.5 * dt_s * (a_i + a_new);
        }
        Ok(())
    }

    pub fn effective_freq_hz(&self, mode: usize, spin_rad_s: f64) -> f64 {
        let wn2 = self.natural_freqs_rad_s[mode].powi(2)
            + self.centrifugal_coeff[mode] * spin_rad_s * spin_rad_s;
        wn2.sqrt() / (2.0 * std::f64::consts::PI)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn spinning_blade_centrifugal_stiffening_raises_frequency_and_stays_bounded() {
        let mut blade = ModalFlexBody {
            name: "rotor_blade".into(),
            natural_freqs_rad_s: vec![20.0],
            damping_ratios: vec![0.0],
            q: vec![0.01],
            q_dot: vec![0.0],
            centrifugal_coeff: vec![1.5],
        };
        let f_static = blade.effective_freq_hz(0, 0.0);
        let f_spin = blade.effective_freq_hz(0, 40.0);
        assert!(f_spin > f_static, "centrifugal stiffening must raise frequency");
        let e0 = 0.5 * (blade.q_dot[0].powi(2) + 20.0_f64.powi(2) * blade.q[0].powi(2));
        for _ in 0..200 {
            blade.step_newmark(&[0.0], 0.0, 0.005).unwrap();
        }
        let e1 = 0.5 * (blade.q_dot[0].powi(2) + 20.0_f64.powi(2) * blade.q[0].powi(2));
        assert!((e1 - e0).abs() / e0 < 1e-4, "undamped Newmark conserves energy");
    }
}
