// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! 2D TM Yee-cell FDTD electromagnetic / photonic waveguide propagator
//! (`E_z`, `H_x`, `H_y`) with explicit Courant stability check.

use serde::{Deserialize, Serialize};

use crate::OpticsError;

pub const C0_MPS: f64 = 299_792_458.0;
pub const EPS0_F_M: f64 = 8.854_187_812_8e-12;
pub const MU0_H_M: f64 = 1.256_637_062_12e-6;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Fdtd2dConfig {
    pub nx: usize,
    pub ny: usize,
    pub dx_m: f64,
    pub dt_s: f64,
    pub steps: usize,
    pub source_pos: (usize, usize),
    pub source_freq_hz: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Fdtd2dResult {
    pub max_abs_ez: f64,
    pub field_energy_j: f64,
    pub steps_run: usize,
}

/// Run a 2D TM Yee-cell FDTD simulation on relative permittivity grid `eps_r`
/// (row-major `nx * ny`). Refuses Courant violations loudly.
pub fn run_fdtd_2d_tm(cfg: &Fdtd2dConfig, eps_r: &[f64]) -> Result<Fdtd2dResult, OpticsError> {
    if cfg.nx < 3 || cfg.ny < 3 || eps_r.len() != cfg.nx * cfg.ny {
        return Err(OpticsError::InvalidParam {
            field: "grid",
            reason: "require nx, ny >= 3 and eps_r.len() == nx * ny".into(),
        });
    }
    let courant = C0_MPS * cfg.dt_s / cfg.dx_m;
    let courant_limit = 1.0 / (2.0_f64).sqrt();
    if !courant.is_finite() || courant <= 0.0 || courant > courant_limit {
        return Err(OpticsError::InvalidParam {
            field: "dt_s",
            reason: format!("2D Courant number {courant:.4} exceeds limit {courant_limit:.4}"),
        });
    }

    let n = cfg.nx * cfg.ny;
    let mut ez = vec![0.0_f64; n];
    let mut hx = vec![0.0_f64; n];
    let mut hy = vec![0.0_f64; n];
    let ch = cfg.dt_s / (MU0_H_M * cfg.dx_m);
    let ce_base = cfg.dt_s / (EPS0_F_M * cfg.dx_m);
    let idx = |i: usize, j: usize| i * cfg.ny + j;

    for step in 0..cfg.steps {
        for i in 0..cfg.nx {
            for j in 0..(cfg.ny - 1) {
                hx[idx(i, j)] -= ch * (ez[idx(i, j + 1)] - ez[idx(i, j)]);
            }
        }
        for i in 0..(cfg.nx - 1) {
            for j in 0..cfg.ny {
                hy[idx(i, j)] += ch * (ez[idx(i + 1, j)] - ez[idx(i, j)]);
            }
        }
        for i in 1..(cfg.nx - 1) {
            for j in 1..(cfg.ny - 1) {
                let k = idx(i, j);
                let ce = ce_base / eps_r[k];
                ez[k] += ce
                    * ((hy[k] - hy[idx(i - 1, j)]) - (hx[k] - hx[idx(i, j - 1)]));
            }
        }
        let t = (step as f64) * cfg.dt_s;
        let (sx, sy) = cfg.source_pos;
        if sx < cfg.nx && sy < cfg.ny {
            ez[idx(sx, sy)] += (2.0 * std::f64::consts::PI * cfg.source_freq_hz * t).sin();
        }
    }

    let max_abs_ez = ez.iter().map(|v| v.abs()).fold(0.0_f64, f64::max);
    let mut energy = 0.0_f64;
    let d_area = cfg.dx_m * cfg.dx_m;
    for k in 0..n {
        energy += 0.5 * d_area
            * (EPS0_F_M * eps_r[k] * ez[k] * ez[k]
                + MU0_H_M * (hx[k] * hx[k] + hy[k] * hy[k]));
    }
    Ok(Fdtd2dResult {
        max_abs_ez,
        field_energy_j: energy,
        steps_run: cfg.steps,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fdtd_propagates_wave_and_refuses_courant_violation() {
        let dx = 1.0e-7;
        let dt = 0.5 * dx / C0_MPS;
        let nx = 24;
        let ny = 24;
        let eps_r = vec![1.0_f64; nx * ny];
        let res = run_fdtd_2d_tm(
            &Fdtd2dConfig {
                nx,
                ny,
                dx_m: dx,
                dt_s: dt,
                steps: 30,
                source_pos: (nx / 2, ny / 2),
                source_freq_hz: 2.0e14,
            },
            &eps_r,
        )
        .unwrap();
        assert!(res.max_abs_ez > 0.0 && res.field_energy_j > 0.0 && res.field_energy_j.is_finite());

        let bad = run_fdtd_2d_tm(
            &Fdtd2dConfig {
                nx,
                ny,
                dx_m: dx,
                dt_s: 2.0 * dx / C0_MPS,
                steps: 5,
                source_pos: (12, 12),
                source_freq_hz: 2.0e14,
            },
            &eps_r,
        );
        assert!(matches!(bad, Err(OpticsError::InvalidParam { field: "dt_s", .. })));
    }
}
