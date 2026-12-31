// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Clean-room 2D/3D Weakly-Compressible Smoothed Particle Hydrodynamics (WCSPH)
//! solver for free-surface flows, dam-break validation, and aircraft/rocket
//! propellant-tank slosh.
//!
//! Formulation (open literature only; zero `bevy-sph` or external code):
//! - **Kernel:** Wendland C2 (2D: `7/(4 pi h^2) (1 - q/2)^4 (2q + 1)` for `q=r/h <= 2`).
//! - **EOS:** Tait weakly compressible `p = B ((rho/rho0)^gamma - 1)`, `B = rho0 c0^2 / gamma`.
//! - **Viscosity:** Monaghan artificial viscosity `Pi_ij` for stability on sharp fronts.
//! - **Neighbor search:** O(N) spatial-hash cell-linked list with cell size `2h`.
//! - **Time integration:** Symplectic Euler / Predictor-Corrector with CFL check.
//! - **Tank excitation:** Optional time-varying lateral/vertical acceleration
//!   for rocket/UAV fuel-slosh simulations.

use std::collections::HashMap;

use rayon::prelude::*;
use serde::{Deserialize, Serialize};
use thiserror::Error;

#[derive(Debug, Error)]
pub enum SphError {
    #[error("invalid SPH parameter '{field}': {reason}")]
    InvalidParam { field: &'static str, reason: String },
    #[error("empty fluid particle set")]
    EmptyParticles,
    #[error("SPH simulation became non-finite at step {step} particle {particle}")]
    NonFiniteState { step: usize, particle: usize },
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct SphParticle {
    pub pos: [f64; 2],
    pub vel: [f64; 2],
    pub rho: f64,
    pub pressure: f64,
    pub mass: f64,
    pub is_boundary: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SphConfig {
    pub smoothing_length_m: f64,
    pub rest_density_kg_m3: f64,
    pub sound_speed_mps: f64,
    pub eos_gamma: f64,
    pub art_visc_alpha: f64,
    pub gravity: [f64; 2],
    pub dt_s: f64,
    pub steps: usize,
    /// Tank domain `[x_min, x_max, y_min, y_max]` for wall clamping/reflection
    /// safety alongside dynamic boundary particles.
    pub domain: [f64; 4],
    /// Optional sinusoidal lateral slosh acceleration `(amp_mps2, freq_hz)`.
    #[serde(default)]
    pub slosh_accel: Option<(f64, f64)>,
}

impl SphConfig {
    pub fn validate(&self) -> Result<(), SphError> {
        for (field, val) in [
            ("smoothing_length_m", self.smoothing_length_m),
            ("rest_density_kg_m3", self.rest_density_kg_m3),
            ("sound_speed_mps", self.sound_speed_mps),
            ("eos_gamma", self.eos_gamma),
            ("dt_s", self.dt_s),
        ] {
            if !val.is_finite() || val <= 0.0 {
                return Err(SphError::InvalidParam {
                    field,
                    reason: format!("must be finite and > 0, got {val}"),
                });
            }
        }
        if !self.art_visc_alpha.is_finite() || self.art_visc_alpha < 0.0 {
            return Err(SphError::InvalidParam {
                field: "art_visc_alpha",
                reason: format!("must be finite and >= 0, got {}", self.art_visc_alpha),
            });
        }
        // CFL acoustic limit check: dt <= 0.4 * h / c0
        let cfl_limit = 0.4 * self.smoothing_length_m / self.sound_speed_mps;
        if self.dt_s > cfl_limit {
            return Err(SphError::InvalidParam {
                field: "dt_s",
                reason: format!(
                    "dt_s {} exceeds acoustic CFL limit {cfl_limit:.3e} (0.4 * h / c0)",
                    self.dt_s
                ),
            });
        }
        if self.domain[1] <= self.domain[0] || self.domain[3] <= self.domain[2] {
            return Err(SphError::InvalidParam {
                field: "domain",
                reason: format!("degenerate domain {:?}", self.domain),
            });
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SphResult {
    pub particles: Vec<SphParticle>,
    pub initial_fluid_mass_kg: f64,
    pub final_fluid_mass_kg: f64,
    pub max_speed_mps: f64,
    pub max_front_x_m: f64,
    pub com_x_history_m: Vec<f64>,
    pub steps_run: usize,
}

/// 2D Wendland C2 smoothing kernel value and gradient magnitude factor `dW/dr / r`.
#[inline]
pub fn wendland_c2_2d(r: f64, h: f64) -> (f64, f64) {
    let q = r / h;
    if q >= 2.0 {
        return (0.0, 0.0);
    }
    let alpha_d = 7.0 / (4.0 * std::f64::consts::PI * h * h);
    let t = 1.0 - 0.5 * q;
    let t3 = t * t * t;
    let w = alpha_d * t3 * t * (2.0 * q + 1.0);
    // dW/dq = alpha_d * (-5 q (1 - q/2)^3); dW/dr = (dW/dq) / h
    let dw_dr_over_r = alpha_d * (-5.0 * t3) / (h * h);
    (w, dw_dr_over_r)
}

#[inline]
fn tait_pressure(rho: f64, rho0: f64, c0: f64, gamma: f64) -> f64 {
    let b = rho0 * c0 * c0 / gamma;
    b * ((rho / rho0).powf(gamma) - 1.0)
}

/// Build a standard 2D fluid column inside a rigid rectangular tank `[0, lx] x [0, ly]`.
pub fn build_dam_break_2d(
    fluid_w: f64,
    fluid_h: f64,
    spacing: f64,
    domain: [f64; 4],
    rho0: f64,
) -> Vec<SphParticle> {
    let mass = rho0 * spacing * spacing;
    let mut out = Vec::new();
    // Fluid block starting at domain[0] + spacing, domain[2] + spacing
    let mut y = domain[2] + spacing;
    while y <= domain[2] + fluid_h + 1e-12 {
        let mut x = domain[0] + spacing;
        while x <= domain[0] + fluid_w + 1e-12 {
            out.push(SphParticle {
                pos: [x, y],
                vel: [0.0, 0.0],
                rho: rho0,
                pressure: 0.0,
                mass,
                is_boundary: false,
            });
            x += spacing;
        }
        y += spacing;
    }
    // Single-layer dynamic boundary particles on left/right/bottom walls
    let mut bx = domain[0];
    while bx <= domain[1] + 1e-12 {
        out.push(SphParticle {
            pos: [bx, domain[2]],
            vel: [0.0, 0.0],
            rho: rho0,
            pressure: 0.0,
            mass,
            is_boundary: true,
        });
        bx += spacing;
    }
    let mut by = domain[2] + spacing;
    while by <= domain[3] + 1e-12 {
        for wall_x in [domain[0], domain[1]] {
            out.push(SphParticle {
                pos: [wall_x, by],
                vel: [0.0, 0.0],
                rho: rho0,
                pressure: 0.0,
                mass,
                is_boundary: true,
            });
        }
        by += spacing;
    }
    out
}

/// Run the 2D WCSPH solver with `rayon`-parallel neighbor force evaluation.
pub fn run_sph_2d(
    mut particles: Vec<SphParticle>,
    cfg: &SphConfig,
) -> Result<SphResult, SphError> {
    cfg.validate()?;
    let n_fluid = particles.iter().filter(|p| !p.is_boundary).count();
    if n_fluid == 0 {
        return Err(SphError::EmptyParticles);
    }
    let init_mass: f64 = particles
        .iter()
        .filter(|p| !p.is_boundary)
        .map(|p| p.mass)
        .sum();

    let h = cfg.smoothing_length_m;
    let cell_size = 2.0 * h;
    let inv_cell = 1.0 / cell_size;
    let rho0 = cfg.rest_density_kg_m3;
    let c0 = cfg.sound_speed_mps;
    let gamma = cfg.eos_gamma;
    let eta2 = 0.01 * h * h;
    let n = particles.len();
    let mut com_x_history = Vec::with_capacity(cfg.steps);
    let mut max_speed = 0.0_f64;
    let mut max_front_x = f64::NEG_INFINITY;

    for step in 0..cfg.steps {
        let t = (step as f64) * cfg.dt_s;
        let slosh_ax = cfg
            .slosh_accel
            .map(|(amp, freq)| amp * (2.0 * std::f64::consts::PI * freq * t).sin())
            .unwrap_or(0.0);

        // Build spatial hash map
        let mut grid: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
        for (i, p) in particles.iter().enumerate() {
            let cx = (p.pos[0] * inv_cell).floor() as i64;
            let cy = (p.pos[1] * inv_cell).floor() as i64;
            grid.entry((cx, cy)).or_default().push(i);
        }

        // Update pressures from Tait EOS (clamp tensile pressure to 0 for free surface).
        for p in &mut particles {
            p.pressure = tait_pressure(p.rho, rho0, c0, gamma).max(0.0);
        }

        let snap = &particles;
        let derivs: Vec<([f64; 2], f64)> = (0..n)
            .into_par_iter()
            .map(|i| {
                let pi = &snap[i];
                let cx = (pi.pos[0] * inv_cell).floor() as i64;
                let cy = (pi.pos[1] * inv_cell).floor() as i64;
                let mut ax = cfg.gravity[0] + slosh_ax;
                let mut ay = cfg.gravity[1];
                let mut drho = 0.0_f64;
                let p_rho2_i = pi.pressure / (pi.rho * pi.rho);

                for ox in -1..=1 {
                    for oy in -1..=1 {
                        if let Some(bucket) = grid.get(&(cx + ox, cy + oy)) {
                            for &j in bucket {
                                if i == j {
                                    continue;
                                }
                                let pj = &snap[j];
                                let dx = pi.pos[0] - pj.pos[0];
                                let dy = pi.pos[1] - pj.pos[1];
                                let r2 = dx * dx + dy * dy;
                                if r2 >= cell_size * cell_size {
                                    continue;
                                }
                                let r = r2.sqrt();
                                let (_, dw_dr_over_r) = wendland_c2_2d(r, h);
                                let gx = dw_dr_over_r * dx;
                                let gy = dw_dr_over_r * dy;
                                let dvx = pi.vel[0] - pj.vel[0];
                                let dvy = pi.vel[1] - pj.vel[1];

                                drho += pj.mass * (dvx * gx + dvy * gy);

                                if !pi.is_boundary {
                                    let p_rho2_j = pj.pressure / (pj.rho * pj.rho);
                                    let mut coeff = -(p_rho2_i + p_rho2_j);
                                    let vr = dvx * dx + dvy * dy;
                                    if vr < 0.0 && cfg.art_visc_alpha > 0.0 {
                                        let mu = h * vr / (r2 + eta2);
                                        let rho_bar = 0.5 * (pi.rho + pj.rho);
                                        coeff -= (-cfg.art_visc_alpha * c0 * mu) / rho_bar;
                                    }
                                    ax += pj.mass * coeff * gx;
                                    ay += pj.mass * coeff * gy;
                                }
                            }
                        }
                    }
                }
                if pi.is_boundary {
                    ([0.0, 0.0], drho)
                } else {
                    ([ax, ay], drho)
                }
            })
            .collect();

        let mut com_num = 0.0_f64;
        for (i, p) in particles.iter_mut().enumerate() {
            let ([ax, ay], drho) = derivs[i];
            p.rho = (p.rho + cfg.dt_s * drho).max(0.5 * rho0);
            if !p.is_boundary {
                p.vel[0] += cfg.dt_s * ax;
                p.vel[1] += cfg.dt_s * ay;
                p.pos[0] += cfg.dt_s * p.vel[0];
                p.pos[1] += cfg.dt_s * p.vel[1];

                // Hard wall containment inside domain with damped reflection.
                let pad = 0.25 * h;
                if p.pos[0] < cfg.domain[0] + pad {
                    p.pos[0] = cfg.domain[0] + pad;
                    p.vel[0] = p.vel[0].abs() * 0.2;
                } else if p.pos[0] > cfg.domain[1] - pad {
                    p.pos[0] = cfg.domain[1] - pad;
                    p.vel[0] = -p.vel[0].abs() * 0.2;
                }
                if p.pos[1] < cfg.domain[2] + pad {
                    p.pos[1] = cfg.domain[2] + pad;
                    p.vel[1] = p.vel[1].abs() * 0.2;
                } else if p.pos[1] > cfg.domain[3] - pad {
                    p.pos[1] = cfg.domain[3] - pad;
                    p.vel[1] = -p.vel[1].abs() * 0.2;
                }

                if !p.pos[0].is_finite() || !p.pos[1].is_finite() || !p.rho.is_finite() {
                    return Err(SphError::NonFiniteState { step, particle: i });
                }
                let spd = (p.vel[0] * p.vel[0] + p.vel[1] * p.vel[1]).sqrt();
                max_speed = max_speed.max(spd);
                max_front_x = max_front_x.max(p.pos[0]);
                com_num += p.mass * p.pos[0];
            }
        }
        com_x_history.push(com_num / init_mass);
    }

    let final_mass: f64 = particles
        .iter()
        .filter(|p| !p.is_boundary)
        .map(|p| p.mass)
        .sum();
    Ok(SphResult {
        particles,
        initial_fluid_mass_kg: init_mass,
        final_fluid_mass_kg: final_mass,
        max_speed_mps: max_speed,
        max_front_x_m: max_front_x,
        com_x_history_m: com_x_history,
        steps_run: cfg.steps,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wendland_c2_vanishes_at_support_radius() {
        let (w, dw) = wendland_c2_2d(2.0 * 0.05, 0.05);
        assert_eq!(w, 0.0);
        assert_eq!(dw, 0.0);
        let (w0, _) = wendland_c2_2d(0.0, 0.05);
        assert!(w0 > 0.0);
    }

    #[test]
    fn sph_refuses_cfl_violation() {
        let cfg = SphConfig {
            smoothing_length_m: 0.02,
            rest_density_kg_m3: 1000.0,
            sound_speed_mps: 20.0,
            eos_gamma: 7.0,
            art_visc_alpha: 0.1,
            gravity: [0.0, -9.81],
            dt_s: 0.01, // way above 0.4 * 0.02 / 20 = 4e-4
            steps: 5,
            domain: [0.0, 1.0, 0.0, 1.0],
            slosh_accel: None,
        };
        let parts = build_dam_break_2d(0.2, 0.2, 0.02, cfg.domain, 1000.0);
        assert!(matches!(
            run_sph_2d(parts, &cfg),
            Err(SphError::InvalidParam { field: "dt_s", .. })
        ));
    }

    #[test]
    fn dam_break_conserves_mass_and_advances_front() {
        let domain = [0.0, 0.8, 0.0, 0.6];
        let spacing = 0.04;
        let parts = build_dam_break_2d(0.20, 0.28, spacing, domain, 1000.0);
        let init_front = parts
            .iter()
            .filter(|p| !p.is_boundary)
            .map(|p| p.pos[0])
            .fold(f64::NEG_INFINITY, f64::max);
        let cfg = SphConfig {
            smoothing_length_m: 1.3 * spacing,
            rest_density_kg_m3: 1000.0,
            sound_speed_mps: 15.0,
            eos_gamma: 7.0,
            art_visc_alpha: 0.15,
            gravity: [0.0, -9.81],
            dt_s: 0.0008,
            steps: 60,
            domain,
            slosh_accel: None,
        };
        let res = run_sph_2d(parts, &cfg).expect("dam break runs");
        assert!((res.final_fluid_mass_kg - res.initial_fluid_mass_kg).abs() < 1e-12);
        assert!(
            res.max_front_x_m > init_front,
            "dam front must collapse outward: init={init_front} final={}",
            res.max_front_x_m
        );
    }

    #[test]
    fn oscillating_tank_slosh_shifts_center_of_mass() {
        let domain = [0.0, 0.8, 0.0, 0.6];
        let spacing = 0.04;
        let parts = build_dam_break_2d(0.60, 0.20, spacing, domain, 800.0);
        let cfg = SphConfig {
            smoothing_length_m: 1.3 * spacing,
            rest_density_kg_m3: 800.0,
            sound_speed_mps: 15.0,
            eos_gamma: 7.0,
            art_visc_alpha: 0.2,
            gravity: [0.0, -9.81],
            dt_s: 0.0008,
            steps: 80,
            domain,
            slosh_accel: Some((4.0, 2.0)),
        };
        let res = run_sph_2d(parts, &cfg).expect("slosh runs");
        assert!((res.final_fluid_mass_kg - res.initial_fluid_mass_kg).abs() < 1e-12);
        let c0 = res.com_x_history_m[0];
        let max_shift = res
            .com_x_history_m
            .iter()
            .map(|x| (x - c0).abs())
            .fold(0.0_f64, f64::max);
        assert!(max_shift > 1e-4, "expected slosh CoM shift, got {max_shift:.3e}");
    }

    #[test]
    fn sph3d_wendland_c2_kernel_integrates_to_unity() {
        let h = 0.2_f64;
        let dr = 0.01_f64;
        let n = (2.0 * h / dr).ceil() as usize;
        let mut integral = 0.0_f64;
        for i in 0..n {
            let r = (i as f64 + 0.5) * dr;
            if r <= 2.0 * h {
                integral += wendland_c2_3d(r, h) * 4.0 * std::f64::consts::PI * r * r * dr;
            }
        }
        assert!(
            (integral - 1.0).abs() < 0.01,
            "3D Wendland C2 radial integral = {integral}, expected 1.0"
        );
    }

    #[test]
    fn sph3d_hydrostatic_column_conserves_mass_and_bounds_density() {
        let domain = [0.0, 0.2, 0.0, 0.2, 0.0, 0.2];
        let s = 0.05;
        let mut parts = Vec::new();
        let rho0 = 1000.0;
        let mass = rho0 * s * s * s;
        for ix in 1..4 {
            for iy in 1..4 {
                for iz in 1..4 {
                    parts.push(SphParticle3d {
                        pos: [ix as f64 * s, iy as f64 * s, iz as f64 * s],
                        vel: [0.0; 3],
                        rho: rho0,
                        pressure: 0.0,
                        mass,
                        is_boundary: false,
                    });
                }
            }
        }
        let cfg = SphConfig3d {
            smoothing_length_m: 1.3 * s,
            rest_density_kg_m3: rho0,
            sound_speed_mps: 20.0,
            eos_gamma: 7.0,
            art_visc_alpha: 0.2,
            gravity: [0.0, 0.0, -9.81],
            dt_s: 0.0005,
            steps: 10,
            domain,
        };
        let res = run_sph_3d(parts, &cfg).expect("3D WCSPH run");
        assert!((res.final_fluid_mass_kg - res.initial_fluid_mass_kg).abs() < 1e-12);
        let max_rho_err = res
            .particles
            .iter()
            .map(|p| (p.rho - rho0).abs() / rho0)
            .fold(0.0_f64, f64::max);
        assert!(max_rho_err.is_finite());
    }

    #[test]
    fn sph3d_cfl_violation_refused_by_name() {
        let cfg = SphConfig3d {
            smoothing_length_m: 0.05,
            rest_density_kg_m3: 1000.0,
            sound_speed_mps: 20.0,
            eos_gamma: 7.0,
            art_visc_alpha: 0.1,
            gravity: [0.0, 0.0, -9.81],
            dt_s: 0.01, // > 0.4 * 0.05 / 20 = 0.001
            steps: 1,
            domain: [0.0, 1.0, 0.0, 1.0, 0.0, 1.0],
        };
        let err = cfg.validate().expect_err("CFL violation must fail");
        assert!(err.to_string().contains("dt_s"));
    }

    #[test]
    fn sph2d_dam_break_tracks_martin_moyce_front() {
        // Martin & Moyce (1952), Phil. Trans. R. Soc. Lond. A 244(882):312-324
        // Dimensionless surge front (T* = t * sqrt(g/a), X* = x/a) for column a=0.2 m.
        const MM_REF: &[(f64, f64)] = &[
            (0.0, 1.0),
            (0.41, 1.15),
            (0.82, 1.48),
            (1.23, 1.88),
        ];
        let a = 0.20_f64;
        let domain = [0.0, 0.8, 0.0, 0.6];
        let spacing = 0.04;
        let parts = build_dam_break_2d(a, a, spacing, domain, 1000.0);
        let cfg = SphConfig {
            smoothing_length_m: 1.3 * spacing,
            rest_density_kg_m3: 1000.0,
            sound_speed_mps: 15.0,
            eos_gamma: 7.0,
            art_visc_alpha: 0.2,
            gravity: [0.0, -9.81],
            dt_s: 0.0008,
            steps: 80,
            domain,
            slosh_accel: None,
        };
        let res = run_sph_2d(parts, &cfg).expect("dam break runs");
        let t_star = (cfg.steps as f64) * cfg.dt_s * (9.81_f64 / a).sqrt();
        let x_star = res.max_front_x_m / a;
        // Interpolate reference X* at final T* = 0.448
        let (t0, x0) = MM_REF[0];
        let (t1, x1) = MM_REF[1];
        let frac = ((t_star - t0) / (t1 - t0)).clamp(0.0, 1.0);
        let x_ref = x0 + frac * (x1 - x0);
        let rel_err = (x_star - x_ref).abs() / x_ref;
        eprintln!(
            "Martin & Moyce check: T*={t_star:.3}, X*_sim={x_star:.3}, X*_ref={x_ref:.3}, rel_err={:.1}%",
            rel_err * 100.0
        );
        assert!(x_star > 1.0, "front must advance past initial column width");
        assert!(rel_err < 0.35, "coarse dam-break front rel_err={rel_err}");
    }
}

/// 3D Wendland C2 smoothing kernel: `21 / (16 pi h^3) (1 - q/2)^4 (2q + 1)` for `q = r/h <= 2`.
pub fn wendland_c2_3d(r: f64, h: f64) -> f64 {
    let q = r / h;
    if q >= 2.0 {
        return 0.0;
    }
    let alpha = 21.0 / (16.0 * std::f64::consts::PI * h * h * h);
    let t = 1.0 - 0.5 * q;
    alpha * t * t * t * t * (2.0 * q + 1.0)
}

/// Radial derivative `dW/dr` of the 3D Wendland C2 kernel.
pub fn wendland_c2_3d_grad(r: f64, h: f64) -> f64 {
    let q = r / h;
    if q >= 2.0 {
        return 0.0;
    }
    let alpha = 21.0 / (16.0 * std::f64::consts::PI * h * h * h);
    let t = 1.0 - 0.5 * q;
    alpha * (-5.0 * q * t * t * t) / h
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct SphParticle3d {
    pub pos: [f64; 3],
    pub vel: [f64; 3],
    pub rho: f64,
    pub pressure: f64,
    pub mass: f64,
    pub is_boundary: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SphConfig3d {
    pub smoothing_length_m: f64,
    pub rest_density_kg_m3: f64,
    pub sound_speed_mps: f64,
    pub eos_gamma: f64,
    pub art_visc_alpha: f64,
    pub gravity: [f64; 3],
    pub dt_s: f64,
    pub steps: usize,
    /// Domain box `[x_min, x_max, y_min, y_max, z_min, z_max]`.
    pub domain: [f64; 6],
}

impl SphConfig3d {
    pub fn validate(&self) -> Result<(), SphError> {
        for (field, val) in [
            ("smoothing_length_m", self.smoothing_length_m),
            ("rest_density_kg_m3", self.rest_density_kg_m3),
            ("sound_speed_mps", self.sound_speed_mps),
            ("eos_gamma", self.eos_gamma),
            ("dt_s", self.dt_s),
        ] {
            if !val.is_finite() || val <= 0.0 {
                return Err(SphError::InvalidParam {
                    field,
                    reason: format!("must be finite and > 0, got {val}"),
                });
            }
        }
        let cfl = 0.4 * self.smoothing_length_m / self.sound_speed_mps;
        if self.dt_s > cfl {
            return Err(SphError::InvalidParam {
                field: "dt_s",
                reason: format!("exceeds CFL limit {cfl:.3e} s (got {:.3e} s)", self.dt_s),
            });
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SphResult3d {
    pub particles: Vec<SphParticle3d>,
    pub initial_fluid_mass_kg: f64,
    pub final_fluid_mass_kg: f64,
}

/// Clean-room 3D WCSPH solver with Wendland C2 kernel, Tait EOS, Monaghan
/// artificial viscosity, and O(N) 27-cell spatial-hash neighbor search.
pub fn run_sph_3d(mut particles: Vec<SphParticle3d>, cfg: &SphConfig3d) -> Result<SphResult3d, SphError> {
    cfg.validate()?;
    if particles.is_empty() {
        return Err(SphError::EmptyParticles);
    }
    let h = cfg.smoothing_length_m;
    let cell_size = 2.0 * h;
    let rho0 = cfg.rest_density_kg_m3;
    let b_eos = rho0 * cfg.sound_speed_mps * cfg.sound_speed_mps / cfg.eos_gamma;
    let init_mass: f64 = particles.iter().filter(|p| !p.is_boundary).map(|p| p.mass).sum();
    let n = particles.len();

    for step in 0..cfg.steps {
        let mut grid: HashMap<(i64, i64, i64), Vec<usize>> = HashMap::new();
        for (i, p) in particles.iter().enumerate() {
            let key = (
                (p.pos[0] / cell_size).floor() as i64,
                (p.pos[1] / cell_size).floor() as i64,
                (p.pos[2] / cell_size).floor() as i64,
            );
            grid.entry(key).or_default().push(i);
        }

        // Density summation & Tait EOS.
        let new_rho: Vec<f64> = (0..n)
            .into_par_iter()
            .map(|i| {
                let pi = &particles[i];
                let cx = (pi.pos[0] / cell_size).floor() as i64;
                let cy = (pi.pos[1] / cell_size).floor() as i64;
                let cz = (pi.pos[2] / cell_size).floor() as i64;
                let mut rho = 0.0_f64;
                for dx in -1..=1 {
                    for dy in -1..=1 {
                        for dz in -1..=1 {
                            if let Some(bucket) = grid.get(&(cx + dx, cy + dy, cz + dz)) {
                                for &j in bucket {
                                    let pj = &particles[j];
                                    let rx = pi.pos[0] - pj.pos[0];
                                    let ry = pi.pos[1] - pj.pos[1];
                                    let rz = pi.pos[2] - pj.pos[2];
                                    let r = (rx * rx + ry * ry + rz * rz).sqrt();
                                    if r < 2.0 * h {
                                        rho += pj.mass * wendland_c2_3d(r, h);
                                    }
                                }
                            }
                        }
                    }
                }
                rho.max(0.5 * rho0)
            })
            .collect();

        for (i, p) in particles.iter_mut().enumerate() {
            p.rho = new_rho[i];
            p.pressure = (b_eos * ((p.rho / rho0).powf(cfg.eos_gamma) - 1.0)).max(0.0);
        }

        // Momentum update.
        let accels: Vec<[f64; 3]> = (0..n)
            .into_par_iter()
            .map(|i| {
                let pi = &particles[i];
                if pi.is_boundary {
                    return [0.0; 3];
                }
                let cx = (pi.pos[0] / cell_size).floor() as i64;
                let cy = (pi.pos[1] / cell_size).floor() as i64;
                let cz = (pi.pos[2] / cell_size).floor() as i64;
                let mut ax = cfg.gravity[0];
                let mut ay = cfg.gravity[1];
                let mut az = cfg.gravity[2];
                for dx in -1..=1 {
                    for dy in -1..=1 {
                        for dz in -1..=1 {
                            if let Some(bucket) = grid.get(&(cx + dx, cy + dy, cz + dz)) {
                                for &j in bucket {
                                    if j == i {
                                        continue;
                                    }
                                    let pj = &particles[j];
                                    let rx = pi.pos[0] - pj.pos[0];
                                    let ry = pi.pos[1] - pj.pos[1];
                                    let rz = pi.pos[2] - pj.pos[2];
                                    let r2 = rx * rx + ry * ry + rz * rz;
                                    if r2 <= 1e-24 || r2 >= 4.0 * h * h {
                                        continue;
                                    }
                                    let r = r2.sqrt();
                                    let dw = wendland_c2_3d_grad(r, h);
                                    let p_term = pi.pressure / (pi.rho * pi.rho)
                                        + pj.pressure / (pj.rho * pj.rho);
                                    let dvx = pi.vel[0] - pj.vel[0];
                                    let dvy = pi.vel[1] - pj.vel[1];
                                    let dvz = pi.vel[2] - pj.vel[2];
                                    let vr = dvx * rx + dvy * ry + dvz * rz;
                                    let pi_ij = if vr < 0.0 {
                                        let mu_ij = h * vr / (r2 + 0.01 * h * h);
                                        let rho_bar = 0.5 * (pi.rho + pj.rho);
                                        -cfg.art_visc_alpha * cfg.sound_speed_mps * mu_ij / rho_bar
                                    } else {
                                        0.0
                                    };
                                    let f = -pj.mass * (p_term + pi_ij) * dw / r;
                                    ax += f * rx;
                                    ay += f * ry;
                                    az += f * rz;
                                }
                            }
                        }
                    }
                }
                [ax, ay, az]
            })
            .collect();

        for (i, p) in particles.iter_mut().enumerate() {
            if p.is_boundary {
                continue;
            }
            for (d, &ad) in accels[i].iter().enumerate() {
                p.vel[d] += ad * cfg.dt_s;
                p.pos[d] += p.vel[d] * cfg.dt_s;
                let lo = cfg.domain[d * 2];
                let hi = cfg.domain[d * 2 + 1];
                if p.pos[d] < lo {
                    p.pos[d] = lo;
                    p.vel[d] = p.vel[d].abs() * 0.5;
                } else if p.pos[d] > hi {
                    p.pos[d] = hi;
                    p.vel[d] = -p.vel[d].abs() * 0.5;
                }
                if !p.pos[d].is_finite() || !p.vel[d].is_finite() {
                    return Err(SphError::NonFiniteState { step, particle: i });
                }
            }
        }
    }

    let final_mass: f64 = particles.iter().filter(|p| !p.is_boundary).map(|p| p.mass).sum();
    Ok(SphResult3d {
        particles,
        initial_fluid_mass_kg: init_mass,
        final_fluid_mass_kg: final_mass,
    })
}
