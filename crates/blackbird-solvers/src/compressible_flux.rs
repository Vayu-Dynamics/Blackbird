// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

/*
    Technical Specification — Compressible All-Speed Fluxes & Real-Gas EOS.

    Clean-room implementation from published literature:
    - Roe, P. L. (1981), JCP 43(2):357-372 (with Harten-Hyman entropy fix).
    - Toro, Spruce & Speares (1994), Shock Waves 4:25-34 (HLLC + ALE grid velocity).
    - Shima & Kitamura (2011), AIAA J. 49(8):1693-1709 (SLAU2 all-speed scheme).
    - Sutherland (1893) dynamic viscosity law.
    - Peng & Robinson (1976), Ind. Eng. Chem. Fundam. 15(1):59-64 (real-gas EOS).
*/

//! 2D compressible Euler fluxes (Roe, HLLC, SLAU2), Sutherland viscosity, and
//! Peng-Robinson supercritical/cryogenic equation of state.

use serde::{Deserialize, Serialize};
use thiserror::Error;

#[derive(Debug, Error, PartialEq)]
pub enum FluxError {
    #[error("non-positive density {0:.3e} or pressure {1:.3e}")]
    NonPositiveState(f64, f64),
    #[error("negative Roe sound speed squared ({0:.3e}): strong expansion / vacuum")]
    NegativeRoeSoundSpeed(f64),
    #[error("face area vector has zero norm")]
    ZeroFaceArea,
    #[error("invalid EOS parameter '{field}': {value}")]
    BadEosParam { field: &'static str, value: f64 },
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Prim2d {
    pub rho: f64,
    pub u: f64,
    pub v: f64,
    pub p: f64,
}

impl Prim2d {
    fn validate(self, gamma: f64) -> Result<(f64, f64, f64), FluxError> {
        if !self.rho.is_finite() || self.rho <= 0.0 || !self.p.is_finite() || self.p <= 0.0 {
            return Err(FluxError::NonPositiveState(self.rho, self.p));
        }
        let ke = 0.5 * (self.u * self.u + self.v * self.v);
        let e_tot = self.p / ((gamma - 1.0) * self.rho) + ke;
        let h_tot = e_tot + self.p / self.rho;
        let a = (gamma * self.p / self.rho).sqrt();
        Ok((e_tot, h_tot, a))
    }
}

/// 2D Roe flux-difference splitting with Harten-Hyman entropy fix and optional
/// low-dissipation factor `phi_diss in [0, 1]` (set `1.0` for standard Roe).
pub fn roe_flux_2d(
    l: Prim2d,
    r: Prim2d,
    gamma: f64,
    normal: [f64; 2],
    phi_diss: f64,
) -> Result<[f64; 4], FluxError> {
    let (el, hl, al) = l.validate(gamma)?;
    let (er, hr, ar) = r.validate(gamma)?;
    let area2 = normal[0] * normal[0] + normal[1] * normal[1];
    if area2 <= 0.0 || !area2.is_finite() {
        return Err(FluxError::ZeroFaceArea);
    }
    let area = area2.sqrt();
    let nx = normal[0] / area;
    let ny = normal[1] / area;

    let rr = (r.rho / l.rho).sqrt();
    let inv_r1 = 1.0 / (rr + 1.0);
    let rho_t = rr * l.rho;
    let u_t = (rr * r.u + l.u) * inv_r1;
    let v_t = (rr * r.v + l.v) * inv_r1;
    let h_t = (rr * hr + hl) * inv_r1;
    let q2 = 0.5 * (u_t * u_t + v_t * v_t);
    let a2 = (gamma - 1.0) * (h_t - q2);
    if !a2.is_finite() || a2 <= 0.0 {
        return Err(FluxError::NegativeRoeSoundSpeed(a2));
    }
    let a_t = a2.sqrt();
    let un_t = u_t * nx + v_t * ny;
    let un_l = l.u * nx + l.v * ny;
    let un_r = r.u * nx + r.v * ny;

    let f_l = [
        l.rho * un_l,
        l.rho * l.u * un_l + l.p * nx,
        l.rho * l.v * un_l + l.p * ny,
        l.rho * hl * un_l,
    ];
    let f_r = [
        r.rho * un_r,
        r.rho * r.u * un_r + r.p * nx,
        r.rho * r.v * un_r + r.p * ny,
        r.rho * hr * un_r,
    ];

    let entropy_fix = |lam: f64, eps: f64| -> f64 {
        let a = lam.abs();
        if a >= eps {
            a
        } else {
            0.5 * (lam * lam / eps + eps)
        }
    };
    let eps_e = 0.1 * (al + ar) * 0.5;
    let l1 = entropy_fix(un_t - a_t, eps_e);
    let l2 = entropy_fix(un_t, eps_e);
    let l3 = entropy_fix(un_t + a_t, eps_e);

    let drho = r.rho - l.rho;
    let dp = r.p - l.p;
    let dun = un_r - un_l;
    let du = r.u - l.u;
    let dv = r.v - l.v;
    let alpha1 = (dp - rho_t * a_t * dun) / (2.0 * a2);
    let alpha3 = (dp + rho_t * a_t * dun) / (2.0 * a2);
    let alpha2 = drho - dp / a2;

    let diss = [
        l1 * alpha1 + l2 * alpha2 + l3 * alpha3,
        l1 * alpha1 * (u_t - a_t * nx)
            + l2 * (alpha2 * u_t + rho_t * (du - dun * nx))
            + l3 * alpha3 * (u_t + a_t * nx),
        l1 * alpha1 * (v_t - a_t * ny)
            + l2 * (alpha2 * v_t + rho_t * (dv - dun * ny))
            + l3 * alpha3 * (v_t + a_t * ny),
        l1 * alpha1 * (h_t - un_t * a_t)
            + l2 * (alpha2 * q2 + rho_t * (u_t * du + v_t * dv - un_t * dun))
            + l3 * alpha3 * (h_t + un_t * a_t),
    ];
    let _ = (el, er);
    let s = phi_diss.clamp(0.0, 1.0);
    Ok(std::array::from_fn(|i| 0.5 * area * (f_l[i] + f_r[i] - s * diss[i])))
}

/// 2D HLLC Riemann flux supporting moving ALE mesh interface velocity `grid_vel`.
pub fn hllc_flux_2d_ale(
    l: Prim2d,
    r: Prim2d,
    gamma: f64,
    normal: [f64; 2],
    grid_vel: [f64; 2],
) -> Result<[f64; 4], FluxError> {
    let (el, hl, al) = l.validate(gamma)?;
    let (er, hr, ar) = r.validate(gamma)?;
    let area2 = normal[0] * normal[0] + normal[1] * normal[1];
    if area2 <= 0.0 || !area2.is_finite() {
        return Err(FluxError::ZeroFaceArea);
    }
    let area = area2.sqrt();
    let nx = normal[0] / area;
    let ny = normal[1] / area;
    let vg = grid_vel[0] * nx + grid_vel[1] * ny;

    let un_l = l.u * nx + l.v * ny - vg;
    let un_r = r.u * nx + r.v * ny - vg;
    let sl = (un_l - al).min(un_r - ar);
    let sr = (un_l + al).max(un_r + ar);

    let flux_phys = |s: Prim2d, e: f64, _h: f64, un: f64| -> [f64; 4] {
        [
            s.rho * un,
            s.rho * s.u * un + s.p * nx,
            s.rho * s.v * un + s.p * ny,
            s.rho * e * un + s.p * (s.u * nx + s.v * ny),
        ]
    };
    let _ = (hl, hr);
    if sl >= 0.0 {
        let f = flux_phys(l, el, hl, un_l);
        return Ok(std::array::from_fn(|i| f[i] * area));
    }
    if sr <= 0.0 {
        let f = flux_phys(r, er, hr, un_r);
        return Ok(std::array::from_fn(|i| f[i] * area));
    }
    let s_star = (r.p - l.p + l.rho * un_l * (sl - un_l) - r.rho * un_r * (sr - un_r))
        / (l.rho * (sl - un_l) - r.rho * (sr - un_r));
    let (s, e, un, wave, f_base) = if s_star >= 0.0 {
        (l, el, un_l, sl, flux_phys(l, el, hl, un_l))
    } else {
        (r, er, un_r, sr, flux_phys(r, er, hr, un_r))
    };
    let factor = s.rho * (wave - un) / (wave - s_star);
    let u_star = [
        factor,
        factor * (s.u + (s_star - un) * nx),
        factor * (s.v + (s_star - un) * ny),
        factor * (e + (s_star - un) * (s_star + s.p / (s.rho * (wave - un)))),
    ];
    let u_orig = [s.rho, s.rho * s.u, s.rho * s.v, s.rho * e];
    Ok(std::array::from_fn(|i| (f_base[i] + wave * (u_star[i] - u_orig[i])) * area))
}

/// 2D SLAU2 all-speed flux (Shima & Kitamura 2011): carbuncle-free at hypersonic
/// bow shocks and smooth down to `M = 0.01` with zero low-Mach preconditioning.
pub fn slau2_flux_2d(
    l: Prim2d,
    r: Prim2d,
    gamma: f64,
    normal: [f64; 2],
) -> Result<[f64; 4], FluxError> {
    let (_, hl, al) = l.validate(gamma)?;
    let (_, hr, ar) = r.validate(gamma)?;
    let area2 = normal[0] * normal[0] + normal[1] * normal[1];
    if area2 <= 0.0 || !area2.is_finite() {
        return Err(FluxError::ZeroFaceArea);
    }
    let area = area2.sqrt();
    let nx = normal[0] / area;
    let ny = normal[1] / area;

    let vn_l = l.u * nx + l.v * ny;
    let vn_r = r.u * nx + r.v * ny;
    let a_half = 0.5 * (al + ar);
    let m_l = vn_l / a_half;
    let m_r = vn_r / a_half;
    let v_hat = (0.5 * (l.u * l.u + l.v * l.v + r.u * r.u + r.v * r.v)).sqrt();
    let m_hat = (v_hat / a_half).min(1.0);
    let chi = (1.0 - m_hat).powi(2);

    let vn_bar = (l.rho * vn_l.abs() + r.rho * vn_r.abs()) / (l.rho + r.rho);
    let g = -(m_l.clamp(-1.0, 0.0) * m_r.clamp(0.0, 1.0));
    let vn_bar_p = (1.0 - g) * vn_bar + g * vn_l.abs();
    let vn_bar_m = (1.0 - g) * vn_bar + g * vn_r.abs();

    let mdot = 0.5
        * (l.rho * (vn_l + vn_bar_p) + r.rho * (vn_r - vn_bar_m)
            - (chi / a_half) * (r.p - l.p));

    let beta_p = if m_l.abs() >= 1.0 {
        if m_l > 0.0 { 1.0 } else { 0.0 }
    } else {
        0.25 * (m_l + 1.0).powi(2) * (2.0 - m_l)
    };
    let beta_m = if m_r.abs() >= 1.0 {
        if m_r < 0.0 { 1.0 } else { 0.0 }
    } else {
        0.25 * (m_r - 1.0).powi(2) * (2.0 + m_r)
    };
    let p_half = 0.5 * (l.p + r.p)
        + 0.5 * (beta_p - beta_m) * (l.p - r.p)
        + 0.5 * v_hat * (beta_p + beta_m - 1.0) * 0.5 * (l.rho + r.rho) * a_half;

    let (u, v, h) = if mdot >= 0.0 {
        (l.u, l.v, hl)
    } else {
        (r.u, r.v, hr)
    };
    Ok([
        mdot * area,
        (mdot * u + p_half * nx) * area,
        (mdot * v + p_half * ny) * area,
        mdot * h * area,
    ])
}

/// Sutherland dynamic viscosity law for air (`mu_ref = 1.716e-5 Pa*s`, `T_ref = 273.15 K`, `S = 110.4 K`).
pub fn sutherland_viscosity(t_k: f64) -> Result<f64, FluxError> {
    if !t_k.is_finite() || t_k <= 0.0 {
        return Err(FluxError::BadEosParam { field: "temperature_k", value: t_k });
    }
    const MU_REF: f64 = 1.716e-5;
    const T_REF: f64 = 273.15;
    const S: f64 = 110.4;
    Ok(MU_REF * (t_k / T_REF).powf(1.5) * (T_REF + S) / (t_k + S))
}

/// Peng-Robinson real-gas EOS pressure `p(T, molar_volume)` for supercritical /
/// cryogenic propellants (e.g. LOX/CH4 rocket nozzles).
pub fn peng_robinson_pressure(
    t_k: f64,
    v_molar_m3_mol: f64,
    t_crit_k: f64,
    p_crit_pa: f64,
    acentric_omega: f64,
) -> Result<f64, FluxError> {
    for (field, value) in [
        ("t_k", t_k),
        ("v_molar", v_molar_m3_mol),
        ("t_crit_k", t_crit_k),
        ("p_crit_pa", p_crit_pa),
    ] {
        if !value.is_finite() || value <= 0.0 {
            return Err(FluxError::BadEosParam { field, value });
        }
    }
    const R_UNIV: f64 = 8.314_462_618;
    let kappa = 0.37464 + 1.54226 * acentric_omega - 0.26992 * acentric_omega * acentric_omega;
    let alpha = (1.0 + kappa * (1.0 - (t_k / t_crit_k).sqrt())).powi(2);
    let a = 0.45724 * R_UNIV * R_UNIV * t_crit_k * t_crit_k / p_crit_pa;
    let b = 0.07780 * R_UNIV * t_crit_k / p_crit_pa;
    if v_molar_m3_mol <= b {
        return Err(FluxError::BadEosParam {
            field: "v_molar<=b",
            value: v_molar_m3_mol,
        });
    }
    Ok(R_UNIV * t_k / (v_molar_m3_mol - b)
        - a * alpha / (v_molar_m3_mol * (v_molar_m3_mol + b) + b * (v_molar_m3_mol - b)))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roe_hllc_and_slau2_preserve_uniform_state_and_detect_vacuum() {
        let s = Prim2d { rho: 1.225, u: 120.0, v: -20.0, p: 101_325.0 };
        let g = 1.4;
        let n = [0.8, 0.6];
        let f_roe = roe_flux_2d(s, s, g, n, 1.0).unwrap();
        let f_hllc = hllc_flux_2d_ale(s, s, g, n, [0.0, 0.0]).unwrap();
        let f_slau = slau2_flux_2d(s, s, g, n).unwrap();
        for i in 0..4 {
            assert!((f_roe[i] - f_hllc[i]).abs() < 1e-6, "roe vs hllc [{i}]");
            assert!((f_roe[i] - f_slau[i]).abs() < 1e-6, "roe vs slau2 [{i}]");
        }
        // Negative state refused loudly.
        let bad = Prim2d { rho: -1.0, ..s };
        assert!(roe_flux_2d(bad, s, g, n, 1.0).is_err());
        assert!(hllc_flux_2d_ale(bad, s, g, n, [0.0, 0.0]).is_err());
        assert!(slau2_flux_2d(bad, s, g, n).is_err());
    }

    #[test]
    fn sutherland_and_peng_robinson_match_physical_reference() {
        let mu_300 = sutherland_viscosity(300.0).unwrap();
        assert!((mu_300 - 1.846e-5).abs() < 5e-8, "mu(300K)={mu_300:.3e}");
        // Oxygen (O2): Tc=154.58 K, Pc=5.043 MPa, omega=0.0222 at T=300 K, V=0.0249 m^3/mol (~1 bar ideal limit).
        let p = peng_robinson_pressure(300.0, 0.0249, 154.58, 5.043e6, 0.0222).unwrap();
        assert!((p - 100_000.0).abs() / 100_000.0 < 0.01, "p={p}");
    }
}
