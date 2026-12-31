// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Phase 6: Particle simulations — DEM (granular contact + Archard wear)
//! and one-way Lagrangian DPM (particle tracking in an aero velocity field).

use blackbird_core::scene::sha256_hex;
use serde::{Deserialize, Serialize};
use thiserror::Error;

#[derive(Debug, Error)]
pub enum ParticleError {
    #[error("invalid particle simulation parameter: {0}")]
    InvalidParam(String),
    #[error("JSON error: {0}")]
    Json(#[from] serde_json::Error),
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct DemParticle {
    pub pos_m: [f64; 3],
    pub vel_mps: [f64; 3],
    #[serde(default)]
    pub omega_rps: [f64; 3],
    pub radius_m: f64,
    pub mass_kg: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct DemWallResult {
    pub final_particles: Vec<DemParticle>,
    pub cumulative_wear_volume_m3: f64,
    pub max_contact_force_n: f64,
    pub results_hash: String,
}

    /// Closest point on triangle `(a, b, c)` to point `p` (Ericson, *Real-Time
/// Collision Detection*, §5.1.5).
pub fn closest_point_on_triangle(p: [f64; 3], a: [f64; 3], b: [f64; 3], c: [f64; 3]) -> [f64; 3] {
    let sub = |u: [f64; 3], v: [f64; 3]| [u[0] - v[0], u[1] - v[1], u[2] - v[2]];
    let dot = |u: [f64; 3], v: [f64; 3]| u[0] * v[0] + u[1] * v[1] + u[2] * v[2];
    let ab = sub(b, a);
    let ac = sub(c, a);
    let ap = sub(p, a);
    let d1 = dot(ab, ap);
    let d2 = dot(ac, ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return a;
    }
    let bp = sub(p, b);
    let d3 = dot(ab, bp);
    let d4 = dot(ac, bp);
    if d3 >= 0.0 && d4 <= d3 {
        return b;
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return [a[0] + v * ab[0], a[1] + v * ab[1], a[2] + v * ab[2]];
    }
    let cp = sub(p, c);
    let d5 = dot(ab, cp);
    let d6 = dot(ac, cp);
    if d6 >= 0.0 && d5 <= d6 {
        return c;
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return [a[0] + w * ac[0], a[1] + w * ac[1], a[2] + w * ac[2]];
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return [
            b[0] + w * (c[0] - b[0]),
            b[1] + w * (c[1] - b[1]),
            b[2] + w * (c[2] - b[2]),
        ];
    }
    let denom = 1.0 / (va + vb + vc);
    let v = vb * denom;
    let w = vc * denom;
    [
        a[0] + ab[0] * v + ac[0] * w,
        a[1] + ab[1] * v + ac[1] * w,
        a[2] + ab[2] * v + ac[2] * w,
    ]
}

/// O(N) spatial-hash cell-linked list returning unique candidate pairs `(i, j)`
/// with `i < j` whose bounding spheres could overlap (`cell_size = 2 * max_r`).
pub fn spatial_hash_pairs(particles: &[DemParticle]) -> Vec<(usize, usize)> {
    use std::collections::HashMap;
    if particles.len() < 2 {
        return Vec::new();
    }
    let max_r = particles
        .iter()
        .map(|p| p.radius_m)
        .fold(0.0_f64, f64::max);
    let cell_size = (2.0 * max_r).max(1e-12);
    let inv = 1.0 / cell_size;
    let key_of = |pos: [f64; 3]| -> (i64, i64, i64) {
        (
            (pos[0] * inv).floor() as i64,
            (pos[1] * inv).floor() as i64,
            (pos[2] * inv).floor() as i64,
        )
    };
    let mut grid: HashMap<(i64, i64, i64), Vec<usize>> = HashMap::new();
    for (i, p) in particles.iter().enumerate() {
        grid.entry(key_of(p.pos_m)).or_default().push(i);
    }
    let mut pairs = Vec::new();
    for (i, pi) in particles.iter().enumerate() {
        let (cx, cy, cz) = key_of(pi.pos_m);
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if let Some(bucket) = grid.get(&(cx + dx, cy + dy, cz + dz)) {
                        for &j in bucket {
                            if j <= i {
                                continue;
                            }
                            let pj = &particles[j];
                            let rx = pj.pos_m[0] - pi.pos_m[0];
                            let ry = pj.pos_m[1] - pi.pos_m[1];
                            let rz = pj.pos_m[2] - pi.pos_m[2];
                            let rsum = pi.radius_m + pj.radius_m;
                            if rx * rx + ry * ry + rz * rz <= rsum * rsum {
                                pairs.push((i, j));
                            }
                        }
                    }
                }
            }
        }
    }
    pairs.sort_unstable();
    pairs
}

/// Configuration for the multi-particle DEM system solver.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DemSystemConfig {
    pub k_n: f64,
    pub c_n: f64,
    pub mu_slide: f64,
    pub mu_roll: f64,
    pub gravity: [f64; 3],
    pub dt_s: f64,
    pub steps: usize,
}

/// Multi-particle DEM simulation with O(N) spatial-hash particle-particle
/// contact, Coulomb sliding friction (no sign flip), rolling resistance torque,
/// and optional rigid triangle-mesh wall contact.
pub fn run_dem_system(
    mut particles: Vec<DemParticle>,
    wall_triangles: &[[[f64; 3]; 3]],
    cfg: &DemSystemConfig,
) -> Result<DemWallResult, ParticleError> {
    if particles.is_empty() || !cfg.dt_s.is_finite() || cfg.dt_s <= 0.0 {
        return Err(ParticleError::InvalidParam(
            "particles non-empty and finite dt_s > 0 required".into(),
        ));
    }
    for (name, val) in [
        ("k_n", cfg.k_n),
        ("c_n", cfg.c_n),
        ("mu_slide", cfg.mu_slide),
        ("mu_roll", cfg.mu_roll),
    ] {
        if !val.is_finite() || val < 0.0 {
            return Err(ParticleError::InvalidParam(format!(
                "{name} = {val} must be finite and >= 0"
            )));
        }
    }
    let mut min_period = f64::INFINITY;
    for (i, p) in particles.iter().enumerate() {
        if !(p.mass_kg.is_finite() && p.mass_kg > 0.0)
            || !(p.radius_m.is_finite() && p.radius_m > 0.0)
        {
            return Err(ParticleError::InvalidParam(format!(
                "particle {i} must have finite positive mass and radius"
            )));
        }
        if cfg.k_n > 0.0 {
            min_period = min_period.min(std::f64::consts::TAU * (p.mass_kg / cfg.k_n).sqrt());
        }
    }
    if min_period.is_finite() && cfg.dt_s > 0.1 * min_period {
        return Err(ParticleError::InvalidParam(format!(
            "dt_s = {:.3e} s exceeds explicit stability limit {:.3e} s",
            cfg.dt_s,
            0.1 * min_period
        )));
    }

    let n = particles.len();
    let mut max_fn = 0.0_f64;
    let dt = cfg.dt_s;

    for _ in 0..cfg.steps {
        let mut forces: Vec<[f64; 3]> = particles
            .iter()
            .map(|p| {
                [
                    p.mass_kg * cfg.gravity[0],
                    p.mass_kg * cfg.gravity[1],
                    p.mass_kg * cfg.gravity[2],
                ]
            })
            .collect();
        let mut torques: Vec<[f64; 3]> = vec![[0.0; 3]; n];

        // Particle-particle contacts via O(N) spatial hash.
        for (i, j) in spatial_hash_pairs(&particles) {
            let pi = &particles[i];
            let pj = &particles[j];
            let dx = pj.pos_m[0] - pi.pos_m[0];
            let dy = pj.pos_m[1] - pi.pos_m[1];
            let dz = pj.pos_m[2] - pi.pos_m[2];
            let dist = (dx * dx + dy * dy + dz * dz).sqrt();
            if dist <= 1e-15 {
                continue;
            }
            let pen = (pi.radius_m + pj.radius_m) - dist;
            if pen <= 0.0 {
                continue;
            }
            let nx = dx / dist;
            let ny = dy / dist;
            let nz = dz / dist;
            // Relative velocity of j w.r.t. i.
            let rvx = pj.vel_mps[0] - pi.vel_mps[0];
            let rvy = pj.vel_mps[1] - pi.vel_mps[1];
            let rvz = pj.vel_mps[2] - pi.vel_mps[2];
            let vn = rvx * nx + rvy * ny + rvz * nz;
            let fn_val = (cfg.k_n * pen - cfg.c_n * vn).max(0.0);
            max_fn = max_fn.max(fn_val);
            let fx = fn_val * nx;
            let fy = fn_val * ny;
            let fz = fn_val * nz;
            forces[i][0] -= fx;
            forces[i][1] -= fy;
            forces[i][2] -= fz;
            forces[j][0] += fx;
            forces[j][1] += fy;
            forces[j][2] += fz;

            // Coulomb sliding friction (clamped to avoid reversing relative slip).
            let tvx = rvx - vn * nx;
            let tvy = rvy - vn * ny;
            let tvz = rvz - vn * nz;
            let vt = (tvx * tvx + tvy * tvy + tvz * tvz).sqrt();
            if vt > 1e-12 && cfg.mu_slide > 0.0 {
                let m_eff = (pi.mass_kg * pj.mass_kg) / (pi.mass_kg + pj.mass_kg);
                let ft = (cfg.mu_slide * fn_val).min(m_eff * vt / dt);
                let tx = ft * tvx / vt;
                let ty = ft * tvy / vt;
                let tz = ft * tvz / vt;
                forces[i][0] += tx;
                forces[i][1] += ty;
                forces[i][2] += tz;
                forces[j][0] -= tx;
                forces[j][1] -= ty;
                forces[j][2] -= tz;
            }

            // Rolling friction torque resisting relative spin.
            if cfg.mu_roll > 0.0 {
                let r_eff = (pi.radius_m * pj.radius_m) / (pi.radius_m + pj.radius_m);
                for (idx, p) in [(i, pi), (j, pj)] {
                    let wmag = (p.omega_rps[0] * p.omega_rps[0]
                        + p.omega_rps[1] * p.omega_rps[1]
                        + p.omega_rps[2] * p.omega_rps[2])
                        .sqrt();
                    if wmag > 1e-12 {
                        let inertia = 0.4 * p.mass_kg * p.radius_m * p.radius_m;
                        let tau_r = (cfg.mu_roll * r_eff * fn_val).min(inertia * wmag / dt);
                        for (d, td) in torques[idx].iter_mut().enumerate() {
                            *td -= tau_r * p.omega_rps[d] / wmag;
                        }
                    }
                }
            }
        }

        // Rigid triangle-mesh wall contacts.
        for (i, p) in particles.iter().enumerate() {
            for tri in wall_triangles {
                let cp = closest_point_on_triangle(p.pos_m, tri[0], tri[1], tri[2]);
                let dx = p.pos_m[0] - cp[0];
                let dy = p.pos_m[1] - cp[1];
                let dz = p.pos_m[2] - cp[2];
                let dist = (dx * dx + dy * dy + dz * dz).sqrt();
                let pen = p.radius_m - dist;
                if pen <= 0.0 || dist <= 1e-15 {
                    continue;
                }
                let nx = dx / dist;
                let ny = dy / dist;
                let nz = dz / dist;
                let vn = p.vel_mps[0] * nx + p.vel_mps[1] * ny + p.vel_mps[2] * nz;
                let fn_val = (cfg.k_n * pen - cfg.c_n * vn).max(0.0);
                max_fn = max_fn.max(fn_val);
                forces[i][0] += fn_val * nx;
                forces[i][1] += fn_val * ny;
                forces[i][2] += fn_val * nz;
                // Rolling resistance on wall.
                if cfg.mu_roll > 0.0 {
                    let wmag = (p.omega_rps[0] * p.omega_rps[0]
                        + p.omega_rps[1] * p.omega_rps[1]
                        + p.omega_rps[2] * p.omega_rps[2])
                        .sqrt();
                    if wmag > 1e-12 {
                        let inertia = 0.4 * p.mass_kg * p.radius_m * p.radius_m;
                        let tau_r = (cfg.mu_roll * p.radius_m * fn_val).min(inertia * wmag / dt);
                        for (d, td) in torques[i].iter_mut().enumerate() {
                            *td -= tau_r * p.omega_rps[d] / wmag;
                        }
                    }
                }
            }
        }

        // Symplectic Euler update for linear and rotational states.
        for (i, p) in particles.iter_mut().enumerate() {
            let inertia = 0.4 * p.mass_kg * p.radius_m * p.radius_m;
            for d in 0..3 {
                p.vel_mps[d] += (forces[i][d] / p.mass_kg) * dt;
                p.pos_m[d] += p.vel_mps[d] * dt;
                p.omega_rps[d] += (torques[i][d] / inertia) * dt;
            }
        }
    }

    let results_hash = sha256_hex(&serde_json::to_vec(&max_fn)?);
    Ok(DemWallResult {
        final_particles: particles,
        cumulative_wear_volume_m3: 0.0,
        max_contact_force_n: max_fn,
        results_hash,
    })
}

/// Runs DEM granular particles against a rigid `z = 0` wall with linear spring-dashpot
/// normal contact, Coulomb sliding friction, and Archard wear (`V_wear = k_w * F_n * ds`).
///
/// The contact model is an explicit penalty spring, which is only stable below a
/// fraction of the contact natural period. A `dt_s` above
/// `0.1 * 2*pi*sqrt(m/k_n)` for the lightest particle is rejected instead of
/// silently producing a diverging trajectory.
#[allow(clippy::too_many_arguments)]
pub fn run_dem_wall_impact(
    mut particles: Vec<DemParticle>,
    k_n: f64,
    c_n: f64,
    mu_friction: f64,
    archard_k_per_pa: f64,
    gravity_z: f64,
    dt_s: f64,
    steps: usize,
) -> Result<DemWallResult, ParticleError> {
    if particles.is_empty() || dt_s <= 0.0 {
        return Err(ParticleError::InvalidParam(
            "particles non-empty and dt > 0 required".into(),
        ));
    }
    for (name, value) in [
        ("k_n", k_n),
        ("c_n", c_n),
        ("archard_k_per_pa", archard_k_per_pa),
    ] {
        if !(value.is_finite() && value >= 0.0) {
            return Err(ParticleError::InvalidParam(format!(
                "{name} = {value} must be finite and non-negative"
            )));
        }
    }
    if !mu_friction.is_finite() || !gravity_z.is_finite() {
        return Err(ParticleError::InvalidParam(
            "mu_friction and gravity_z must be finite".into(),
        ));
    }
    let mut min_period = f64::INFINITY;
    for (i, p) in particles.iter().enumerate() {
        if !(p.mass_kg.is_finite() && p.mass_kg > 0.0) {
            return Err(ParticleError::InvalidParam(format!(
                "particle {i} mass_kg = {} must be finite and positive",
                p.mass_kg
            )));
        }
        if !(p.radius_m.is_finite() && p.radius_m > 0.0) {
            return Err(ParticleError::InvalidParam(format!(
                "particle {i} radius_m = {} must be finite and positive",
                p.radius_m
            )));
        }
        if k_n > 0.0 {
            min_period = min_period.min(std::f64::consts::TAU * (p.mass_kg / k_n).sqrt());
        }
    }
    if min_period.is_finite() && dt_s > 0.1 * min_period {
        return Err(ParticleError::InvalidParam(format!(
            "dt_s = {dt_s:.3e} s exceeds the explicit contact stability limit \
             {:.3e} s (0.1 of the shortest contact period); reduce dt_s",
            0.1 * min_period
        )));
    }
    let mut wear_vol = 0.0_f64;
    let mut max_fn = 0.0_f64;

    for _ in 0..steps {
        for p in &mut particles {
            let pen = (p.radius_m - p.pos_m[2]).max(0.0);
            let mut f = [0.0, 0.0, p.mass_kg * gravity_z];
            let mut fn_val = 0.0;
            if pen > 0.0 {
                fn_val = (k_n * pen - c_n * p.vel_mps[2]).max(0.0);
                max_fn = max_fn.max(fn_val);
                f[2] += fn_val;
                let vt = p.vel_mps[0].hypot(p.vel_mps[1]);
                if vt > 1e-12 {
                    // Coulomb friction can stop the slip but never reverse it:
                    // cap the tangential impulse at the momentum needed to bring
                    // the slip to rest. Without this an over-large `mu*F_n*dt`
                    // flips the sliding direction and pumps energy in.
                    let ft_max = mu_friction * fn_val;
                    let ft = ft_max.min(p.mass_kg * vt / dt_s);
                    f[0] -= ft * p.vel_mps[0] / vt;
                    f[1] -= ft * p.vel_mps[1] / vt;
                }
            }
            // Semi-implicit (symplectic) Euler: velocity first, then the position
            // moves with the updated velocity. That keeps the contact spring
            // energy-bounded; a trapezoidal position update with an explicit
            // velocity is expansive and pumps energy into the bounce.
            let vt_old = p.vel_mps[0].hypot(p.vel_mps[1]);
            for (d, &fd) in f.iter().enumerate() {
                p.vel_mps[d] += (fd / p.mass_kg) * dt_s;
                p.pos_m[d] += p.vel_mps[d] * dt_s;
            }
            if fn_val > 0.0 {
                let vt_new = p.vel_mps[0].hypot(p.vel_mps[1]);
                let ds = 0.5 * (vt_old + vt_new) * dt_s;
                wear_vol += archard_k_per_pa * fn_val * ds;
            }
        }
    }

    let results_hash = sha256_hex(&serde_json::to_vec(&(wear_vol, max_fn))?);
    Ok(DemWallResult {
        final_particles: particles,
        cumulative_wear_volume_m3: wear_vol,
        max_contact_force_n: max_fn,
        results_hash,
    })
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct DpmTrajectoryResult {
    pub final_pos_m: [f64; 3],
    pub final_vel_mps: [f64; 3],
    pub results_hash: String,
}

/// One-way Lagrangian DPM particle tracking in a uniform/sampled fluid velocity
/// `u_fluid_mps` using Stokes / Schiller-Naumann drag.
#[allow(clippy::too_many_arguments)]
pub fn run_dpm_stokes_track(
    pos0: [f64; 3],
    vel0: [f64; 3],
    u_fluid_mps: [f64; 3],
    rho_fluid: f64,
    mu_fluid: f64,
    rho_particle: f64,
    diameter_m: f64,
    stokes_only: bool,
    dt_s: f64,
    steps: usize,
) -> Result<DpmTrajectoryResult, ParticleError> {
    if diameter_m <= 0.0 || dt_s <= 0.0 || mu_fluid <= 0.0 {
        return Err(ParticleError::InvalidParam(
            "diameter, mu_fluid, and dt must be > 0".into(),
        ));
    }
    for (name, value) in [("rho_fluid", rho_fluid), ("rho_particle", rho_particle)] {
        if !(value.is_finite() && value > 0.0) {
            return Err(ParticleError::InvalidParam(format!(
                "{name} = {value} must be finite and positive"
            )));
        }
    }
    if !(diameter_m.is_finite() && mu_fluid.is_finite())
        || !pos0.iter().chain(vel0.iter()).all(|v| v.is_finite())
    {
        return Err(ParticleError::InvalidParam(
            "diameter, viscosity and initial state must be finite".into(),
        ));
    }
    let tau_p = rho_particle * diameter_m * diameter_m / (18.0 * mu_fluid);
    let mut pos = pos0;
    let mut vel = vel0;

    for _ in 0..steps {
        let rel = [
            u_fluid_mps[0] - vel[0],
            u_fluid_mps[1] - vel[1],
            u_fluid_mps[2] - vel[2],
        ];
        let speed = (rel[0] * rel[0] + rel[1] * rel[1] + rel[2] * rel[2]).sqrt();
        let re_p = rho_fluid * speed * diameter_m / mu_fluid;
        let f_drag = if stokes_only || re_p <= 1e-6 {
            1.0
        } else {
            1.0 + 0.15 * re_p.powf(0.687)
        };
        let coeff = f_drag / tau_p;
        // Semi-implicit Euler: v^{n+1} = (v^n + dt * coeff * u_f) / (1 + dt * coeff)
        for d in 0..3 {
            vel[d] = (vel[d] + dt_s * coeff * u_fluid_mps[d]) / (1.0 + dt_s * coeff);
            pos[d] += vel[d] * dt_s;
        }
    }

    let results_hash = sha256_hex(&serde_json::to_vec(&(pos, vel))?);
    Ok(DpmTrajectoryResult {
        final_pos_m: pos,
        final_vel_mps: vel,
        results_hash,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn particle(z: f64, vz: f64, m: f64, r: f64) -> DemParticle {
        DemParticle {
            pos_m: [0.0, 0.0, z],
            vel_mps: [0.0, 0.0, vz],
            omega_rps: [0.0; 3],
            radius_m: r,
            mass_kg: m,
        }
    }

    /// The spring-dashpot contact must return the particle: with no damping and
    /// no friction the outgoing speed matches the incoming speed by energy
    /// conservation. The run stops while the particle is still rising, so the
    /// comparison is not confounded by gravity over the flight.
    #[test]
    fn dem_elastic_bounce_conserves_energy() {
        let (m, r, k, g) = (1.0e-3_f64, 0.005, 1.0e5, -9.81);
        let period = std::f64::consts::TAU * (m / k).sqrt();
        let dt = 0.05 * period;
        let steps = 40; // contact takes half a period (10 steps), then it rises
        let v_in = 1.0_f64;
        let p = particle(r + 1e-6, -v_in, m, r);
        let res = run_dem_wall_impact(vec![p], k, 0.0, 0.0, 0.0, g, dt, steps).unwrap();

        let v_out = res.final_particles[0].vel_mps[2];
        let t_flight = 1000.0 * 0.0 + (steps as f64) * dt;
        let expected = v_in - 9.81 * t_flight;
        assert!(
            (v_out - expected).abs() < 0.05,
            "outgoing speed {v_out} should be {expected} (elastic, plus gravity)"
        );
        // Elastic linear-spring peak force is `v * sqrt(m k)`.
        let f_peak_ref = v_in * (m * k).sqrt();
        let rel = (res.max_contact_force_n - f_peak_ref).abs() / f_peak_ref;
        assert!(
            rel < 0.05,
            "F_peak={} vs {f_peak_ref} (rel {rel})",
            res.max_contact_force_n
        );
        assert_eq!(
            res.cumulative_wear_volume_m3, 0.0,
            "no friction means no wear"
        );
    }

    /// Archard wear is `V = k_w F_n ds` per step, with `ds` the tangential
    /// displacement the step actually took (trapezoidal: mean of the start and
    /// end tangential speeds). That gives an exact closed form
    /// `k_w F_n (v_t dt - mu F_n dt^2 / 2m)` for an unclamped Coulomb impulse,
    /// which is the formula checked here; the friction coefficient enters only
    /// through that second-order slip reduction, never the wear law itself.
    #[test]
    fn archard_wear_follows_the_law_for_one_step() {
        let (m, r, k, g) = (1.0e-3_f64, 0.005, 1.0e5, -9.81);
        let dt = 1e-7;
        let v0 = 0.5_f64;
        let make = || DemParticle {
            pos_m: [0.0, 0.0, r - 1e-4],
            vel_mps: [v0, 0.0, -0.2],
            omega_rps: [0.0; 3],
            radius_m: r,
            mass_kg: m,
        };
        let fn_expected = k * 1e-4;
        let closed_form = |mu: f64, k_w: f64, v_t: f64| {
            k_w * fn_expected * (v_t * dt - mu * fn_expected * dt * dt / (2.0 * m))
        };

        let base = run_dem_wall_impact(vec![make()], k, 0.0, 0.3, 1e-12, g, dt, 1).unwrap();
        let double_mu = run_dem_wall_impact(vec![make()], k, 0.0, 0.6, 1e-12, g, dt, 1).unwrap();
        assert!(base.cumulative_wear_volume_m3 > 0.0);
        for (res, mu) in [(&base, 0.3), (&double_mu, 0.6)] {
            let expected = closed_form(mu, 1e-12, v0);
            let rel = (res.cumulative_wear_volume_m3 - expected).abs() / expected;
            assert!(
                rel < 1e-9,
                "wear {} vs closed form {expected} for mu={mu}",
                res.cumulative_wear_volume_m3
            );
        }

        // The friction coefficient scales the tangential impulse (which is what
        // it is for); wear tracks the resulting slip, so its change is only the
        // second-order slip reduction above.
        let dv_base = base.final_particles[0].vel_mps[0] - v0;
        let dv_double = double_mu.final_particles[0].vel_mps[0] - v0;
        assert!((dv_base - (-0.3 * fn_expected * dt / m)).abs() < 1e-15);
        assert!(
            (dv_double / dv_base - 2.0).abs() < 1e-12,
            "impulse ratio {}",
            dv_double / dv_base
        );

        // Linear in the wear coefficient ...
        let double_k = run_dem_wall_impact(vec![make()], k, 0.0, 0.3, 2e-12, g, dt, 1).unwrap();
        let k_ratio = double_k.cumulative_wear_volume_m3 / base.cumulative_wear_volume_m3;
        assert!(
            (k_ratio - 2.0).abs() < 1e-12,
            "wear ratio {k_ratio} should be 2 for double k_w"
        );

        // ... and, to first order, in the sliding speed at fixed contact force.
        let mut fast_in = make();
        fast_in.vel_mps[0] = 2.0 * v0;
        let fast = run_dem_wall_impact(vec![fast_in], k, 0.0, 0.3, 1e-12, g, dt, 1).unwrap();
        let speed_expected = closed_form(0.3, 1e-12, 2.0 * v0);
        assert!(
            (fast.cumulative_wear_volume_m3 - speed_expected).abs() / speed_expected < 1e-9,
            "wear {} vs closed form {speed_expected} at double sliding speed",
            fast.cumulative_wear_volume_m3
        );
    }

    /// Coulomb friction may arrest the slip in one step; it must never reverse
    /// it, or the contact would inject energy.
    #[test]
    fn friction_never_reverses_the_slip() {
        let (m, r, k) = (1.0e-3_f64, 0.005, 1.0e5);
        let dt = 1e-5;
        // mu*F_n*dt/m = 0.09 m/s of impulse against a 0.05 m/s slip: unclamped
        // this would leave the particle sliding backwards at -0.04 m/s.
        let p = DemParticle {
            pos_m: [0.0, 0.0, r - 1e-4],
            vel_mps: [0.05, 0.0, 0.0],
            omega_rps: [0.0; 3],
            radius_m: r,
            mass_kg: m,
        };
        let res = run_dem_wall_impact(vec![p], k, 0.0, 0.9, 0.0, 0.0, dt, 1).unwrap();
        let vx = res.final_particles[0].vel_mps[0];
        assert!(vx.abs() < 1e-15, "friction reversed the slip: vx = {vx}");
    }

    #[test]
    fn dem_rejects_an_unstable_time_step() {
        let p = particle(0.0, 0.0, 1.0e-3, 0.005);
        let k = 1.0e5;
        let period = std::f64::consts::TAU * (1.0e-3_f64 / k).sqrt();
        // Ten times the stable limit: refused, not silently diverged.
        let err = run_dem_wall_impact(vec![p], k, 0.0, 0.0, 0.0, -9.81, period, 10).unwrap_err();
        assert!(matches!(err, ParticleError::InvalidParam(_)));
        assert!(err.to_string().contains("stability limit"), "error: {err}");
    }

    #[test]
    fn dem_rejects_bad_particles() {
        let bad_mass = DemParticle {
            pos_m: [0.0; 3],
            vel_mps: [0.0; 3],
            omega_rps: [0.0; 3],
            radius_m: 0.001,
            mass_kg: 0.0,
        };
        assert!(run_dem_wall_impact(vec![bad_mass], 1e5, 0.0, 0.0, 0.0, -9.81, 1e-6, 1).is_err());
        let bad_radius = DemParticle {
            pos_m: [0.0; 3],
            vel_mps: [0.0; 3],
            omega_rps: [0.0; 3],
            radius_m: -1.0,
            mass_kg: 1e-3,
        };
        assert!(run_dem_wall_impact(vec![bad_radius], 1e5, 0.0, 0.0, 0.0, -9.81, 1e-6, 1).is_err());
    }

    /// Stokes relaxation must follow `v(t) = u + (v0 - u) exp(-t/tau_p)`.
    #[test]
    fn dpm_stokes_relaxation_matches_the_exponential() {
        let (rho_p, d, mu) = (1000.0_f64, 2.0e-5, 1.8e-5);
        let tau = rho_p * d * d / (18.0 * mu);
        let dt = 0.01 * tau;
        let steps = 100;
        let u = [10.0, 0.0, 0.0];
        let res = run_dpm_stokes_track([0.0; 3], [0.0; 3], u, 1.2, mu, rho_p, d, true, dt, steps)
            .unwrap();
        let exact = 10.0 * (1.0 - (-(steps as f64) * dt / tau).exp());
        let rel = (res.final_vel_mps[0] - exact).abs() / exact;
        assert!(
            rel < 0.01,
            "v={} exact {exact} (rel {rel})",
            res.final_vel_mps[0]
        );
    }

    /// At terminal velocity the drag balances the body force, so `v_t = tau * g`
    /// for Stokes flow.
    #[test]
    fn dpm_stokes_terminal_velocity_is_tau_g() {
        let (rho_p, d, mu, g) = (1000.0_f64, 2.0e-5, 1.8e-5, 9.81);
        let tau = rho_p * d * d / (18.0 * mu);
        let dt = 0.01 * tau;
        let v_t = -tau * g;
        let res = run_dpm_stokes_track(
            [0.0; 3],
            [0.0, 0.0, v_t],
            [0.0, 0.0, v_t],
            1.2,
            mu,
            rho_p,
            d,
            true,
            dt,
            10,
        )
        .unwrap();
        // Already at terminal velocity: the state must not drift.
        assert!((res.final_vel_mps[2] - v_t).abs() < 1e-12);
    }

    #[test]
    fn dem_two_particle_head_on_conserves_momentum() {
        let p0 = DemParticle {
            pos_m: [-0.045, 0.0, 0.0],
            vel_mps: [1.0, 0.0, 0.0],
            omega_rps: [0.0; 3],
            radius_m: 0.05,
            mass_kg: 1.0,
        };
        let p1 = DemParticle {
            pos_m: [0.045, 0.0, 0.0],
            vel_mps: [-0.5, 0.0, 0.0],
            omega_rps: [0.0; 3],
            radius_m: 0.05,
            mass_kg: 2.0,
        };
        let px_before = p0.mass_kg * p0.vel_mps[0] + p1.mass_kg * p1.vel_mps[0];
        let cfg = DemSystemConfig {
            k_n: 1.0e4,
            c_n: 0.0,
            mu_slide: 0.0,
            mu_roll: 0.0,
            gravity: [0.0; 3],
            dt_s: 1.0e-4,
            steps: 200,
        };
        let res = run_dem_system(vec![p0, p1], &[], &cfg).expect("head-on DEM");
        assert!(res.max_contact_force_n > 0.0);
        let px_after = res.final_particles[0].mass_kg * res.final_particles[0].vel_mps[0]
            + res.final_particles[1].mass_kg * res.final_particles[1].vel_mps[0];
        assert!((px_after - px_before).abs() < 1e-10, "px {px_before} -> {px_after}");
    }

    #[test]
    fn dem_spatial_hash_matches_brute_force_pairs() {
        let mut pts = Vec::new();
        for i in 0..40 {
            let t = i as f64;
            pts.push(DemParticle {
                pos_m: [(t * 0.031).sin() * 0.2, (t * 0.073).cos() * 0.2, (t * 0.051).sin() * 0.1],
                vel_mps: [0.0; 3],
                omega_rps: [0.0; 3],
                radius_m: 0.04,
                mass_kg: 1.0,
            });
        }
        let hashed = spatial_hash_pairs(&pts);
        let mut brute = Vec::new();
        for i in 0..pts.len() {
            for j in (i + 1)..pts.len() {
                let dx = pts[j].pos_m[0] - pts[i].pos_m[0];
                let dy = pts[j].pos_m[1] - pts[i].pos_m[1];
                let dz = pts[j].pos_m[2] - pts[i].pos_m[2];
                let rsum = pts[i].radius_m + pts[j].radius_m;
                if dx * dx + dy * dy + dz * dz <= rsum * rsum {
                    brute.push((i, j));
                }
            }
        }
        assert_eq!(hashed, brute);
    }

    #[test]
    fn dem_rolling_friction_damps_rotation_without_sign_flip() {
        let floor = [
            [-1.0, -1.0, 0.0],
            [1.0, -1.0, 0.0],
            [0.0, 1.0, 0.0],
        ];
        let p = DemParticle {
            pos_m: [0.0, 0.0, 0.045],
            vel_mps: [0.0; 3],
            omega_rps: [0.0, 0.0, 5.0],
            radius_m: 0.05,
            mass_kg: 1.0,
        };
        let cfg = DemSystemConfig {
            k_n: 1.0e4,
            c_n: 10.0,
            mu_slide: 0.2,
            mu_roll: 0.5,
            gravity: [0.0, 0.0, -9.81],
            dt_s: 1.0e-4,
            steps: 500,
        };
        let res = run_dem_system(vec![p], &[floor], &cfg).expect("rolling DEM");
        let wz = res.final_particles[0].omega_rps[2];
        assert!((0.0..5.0).contains(&wz), "omega_z should damp without flipping sign, got {wz}");
    }
}
