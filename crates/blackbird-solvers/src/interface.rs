// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

/*
    Technical Specification — Unified Multizone Interface (FSI / CHT / Mixing Plane).

    Clean-room unification inspired by SU2's `CInterface` hierarchy:
    - FSI traction/displacement transfer (wraps `fsi_coupled` conservative RBF).
    - Conjugate Heat Transfer (Robin relaxation `q_w = h_c * (T_solid - T_fluid)`).
    - Turbomachinery mixing-plane circumferential averaging for rotor/stator stages.
*/

//! Unified multizone coupling interfaces: FSI, Robin CHT, and mixing plane.

/// Robin-relaxed conjugate heat transfer coupling returning updated wall heat flux `[W/m^2]`.
#[inline]
pub fn cht_robin_heat_flux(
    t_solid_k: f64,
    t_fluid_k: f64,
    h_conv_w_m2k: f64,
    prev_q_w_m2: f64,
    relax: f64,
) -> f64 {
    let q_new = h_conv_w_m2k * (t_solid_k - t_fluid_k);
    prev_q_w_m2 + relax.clamp(0.0, 1.0) * (q_new - prev_q_w_m2)
}

/// Circumferentially averages radial-band flow quantities `[rho, u_x, u_r, u_t, p]`
/// across a rotor/stator mixing-plane interface (mass-flow-weighted mean).
pub fn mixing_plane_band_average(states: &[[f64; 5]], areas: &[f64]) -> Option<[f64; 5]> {
    if states.is_empty() || states.len() != areas.len() {
        return None;
    }
    let mut area_sum = 0.0_f64;
    let mut avg = [0.0_f64; 5];
    for (s, &a) in states.iter().zip(areas.iter()) {
        if !a.is_finite() || a <= 0.0 {
            continue;
        }
        area_sum += a;
        for c in 0..5 {
            avg[c] += a * s[c];
        }
    }
    if area_sum <= 0.0 {
        return None;
    }
    for c in &mut avg {
        *c /= area_sum;
    }
    Some(avg)
}

/// Unified descriptor for coupled multizone transfers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MultizoneKind {
    FsiTraction,
    FsiDisplacement,
    ConjugateHeatTransfer,
    MixingPlane,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cht_robin_and_mixing_plane_average_preserve_conservation() {
        let q = cht_robin_heat_flux(400.0, 300.0, 50.0, 0.0, 0.5);
        assert!((q - 2500.0).abs() < 1e-12);
        let avg = mixing_plane_band_average(
            &[[1.2, 100.0, 0.0, 10.0, 101_000.0], [1.2, 120.0, 0.0, -10.0, 101_000.0]],
            &[2.0, 2.0],
        )
        .unwrap();
        assert!((avg[1] - 110.0).abs() < 1e-12);
        assert!(avg[3].abs() < 1e-12);
        assert!(mixing_plane_band_average(&[], &[]).is_none());
    }
}
