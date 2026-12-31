// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Geometric ray-tracing, Fresnel reflectance, and paraxial ABCD optics.

use crate::OpticsError;

pub type Abcd2 = [[f64; 2]; 2];

pub fn snell_refract_angle_rad(n1: f64, n2: f64, theta_i: f64) -> Result<f64, OpticsError> {
    if n1 <= 0.0 || n2 <= 0.0 || !n1.is_finite() || !n2.is_finite() {
        return Err(OpticsError::InvalidParam {
            field: "refractive_index",
            reason: format!("n1={n1}, n2={n2} must be finite and > 0"),
        });
    }
    let sin_t = (n1 / n2) * theta_i.sin();
    if sin_t.abs() > 1.0 {
        return Err(OpticsError::TotalInternalReflection { sin_t });
    }
    Ok(sin_t.asin())
}

pub fn critical_angle_rad(n1: f64, n2: f64) -> Result<f64, OpticsError> {
    if n2 >= n1 || n1 <= 0.0 || n2 <= 0.0 {
        return Err(OpticsError::InvalidParam {
            field: "n1/n2",
            reason: "critical angle requires n1 > n2 > 0".into(),
        });
    }
    Ok((n2 / n1).asin())
}

pub fn brewster_angle_rad(n1: f64, n2: f64) -> Result<f64, OpticsError> {
    if n1 <= 0.0 || n2 <= 0.0 {
        return Err(OpticsError::InvalidParam {
            field: "n1/n2",
            reason: "refractive indices must be > 0".into(),
        });
    }
    Ok((n2 / n1).atan())
}

/// Fresnel power reflectance `(R_s, R_p)` for unpolarized interface incidence.
pub fn fresnel_reflectance_s_p(n1: f64, n2: f64, theta_i: f64) -> Result<(f64, f64), OpticsError> {
    let theta_t = match snell_refract_angle_rad(n1, n2, theta_i) {
        Ok(t) => t,
        Err(OpticsError::TotalInternalReflection { .. }) => return Ok((1.0, 1.0)),
        Err(e) => return Err(e),
    };
    let ci = theta_i.cos();
    let ct = theta_t.cos();
    let rs = ((n1 * ci - n2 * ct) / (n1 * ci + n2 * ct)).powi(2);
    let rp = ((n1 * ct - n2 * ci) / (n1 * ct + n2 * ci)).powi(2);
    Ok((rs, rp))
}

/// Thick-lens focal length from the exact lensmaker's equation.
pub fn thick_lens_focal_length_m(
    n_lens: f64,
    r1_m: f64,
    r2_m: f64,
    thickness_m: f64,
) -> Result<f64, OpticsError> {
    if n_lens <= 1.0 || r1_m == 0.0 || r2_m == 0.0 || thickness_m < 0.0 {
        return Err(OpticsError::InvalidParam {
            field: "thick_lens",
            reason: "require n_lens > 1, r1 != 0, r2 != 0, thickness >= 0".into(),
        });
    }
    let inv_f =
        (n_lens - 1.0) * (1.0 / r1_m - 1.0 / r2_m + ((n_lens - 1.0) * thickness_m) / (n_lens * r1_m * r2_m));
    if inv_f.abs() <= 1e-15 {
        return Err(OpticsError::InvalidParam {
            field: "thick_lens",
            reason: "afocal lens (1/f = 0)".into(),
        });
    }
    Ok(1.0 / inv_f)
}

pub fn abcd_free_space(distance_m: f64) -> Abcd2 {
    [[1.0, distance_m], [0.0, 1.0]]
}

pub fn abcd_thin_lens(focal_length_m: f64) -> Abcd2 {
    [[1.0, 0.0], [-1.0 / focal_length_m, 1.0]]
}

pub fn abcd_mul(m2: Abcd2, m1: Abcd2) -> Abcd2 {
    [
        [
            m2[0][0] * m1[0][0] + m2[0][1] * m1[1][0],
            m2[0][0] * m1[0][1] + m2[0][1] * m1[1][1],
        ],
        [
            m2[1][0] * m1[0][0] + m2[1][1] * m1[1][0],
            m2[1][0] * m1[0][1] + m2[1][1] * m1[1][1],
        ],
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn brewster_has_zero_p_reflectance_and_tir_returns_unit_reflectance() {
        let tb = brewster_angle_rad(1.0, 1.5).unwrap();
        let (rs, rp) = fresnel_reflectance_s_p(1.0, 1.5, tb).unwrap();
        assert!(rp < 1e-14 && rs > 0.1);
        let tc = critical_angle_rad(1.5, 1.0).unwrap();
        let (rs2, rp2) = fresnel_reflectance_s_p(1.5, 1.0, tc + 0.05).unwrap();
        assert_eq!((rs2, rp2), (1.0, 1.0));
    }

    #[test]
    fn thick_lens_and_abcd_focus_match_exact() {
        let f = thick_lens_focal_length_m(1.5, 0.1, -0.1, 0.0).unwrap();
        assert!((f - 0.1).abs() < 1e-12);
        // Collimated ray at height y=0.01 focuses to y=0 at distance f
        let sys = abcd_mul(abcd_free_space(f), abcd_thin_lens(f));
        let y_out = sys[0][0] * 0.01 + sys[0][1] * 0.0;
        assert!(y_out.abs() < 1e-15);
    }
}
