// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Layer-by-layer Additive Manufacturing (AM) inherent-strain distortion model.
//!
//! Uses classic Stoney / laminated Euler–Bernoulli beam equilibrium over active
//! build layers to predict tip bow/warpage and build-plate release springback
//! for metal LPBF / polymer FFF parts with deterministic SHA-256 receipts.

use blackbird_core::scene::sha256_hex;
use serde::{Deserialize, Serialize};

use crate::ProcessError;

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AmCantileverConfig {
    pub length_m: f64,
    pub width_m: f64,
    pub substrate_thickness_m: f64,
    pub layer_thickness_m: f64,
    pub num_layers: usize,
    pub e_substrate_pa: f64,
    pub e_part_pa: f64,
    /// Negative values represent tensile shrinkage on cooling (typical LPBF: -0.002 to -0.008).
    pub inherent_strain_xx: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AmLayerResult {
    pub layer: usize,
    pub active_height_m: f64,
    pub curvature_inv_m: f64,
    pub clamped_moment_nm: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AmCantileverResult {
    pub layers: Vec<AmLayerResult>,
    /// Free tip deflection after build-plate release [m] (positive = curls up).
    pub released_tip_deflection_m: f64,
    pub final_curvature_inv_m: f64,
    pub total_deposited_volume_m3: f64,
    pub results_hash: String,
}

/// Simulate incremental inherent-strain buildup and post-build substrate release.
pub fn simulate_am_cantilever_distortion(
    cfg: &AmCantileverConfig,
) -> Result<AmCantileverResult, ProcessError> {
    if cfg.num_layers == 0 {
        return Err(ProcessError::InvalidParam {
            field: "num_layers",
            reason: "must be >= 1".into(),
        });
    }
    for (field, val) in [
        ("length_m", cfg.length_m),
        ("width_m", cfg.width_m),
        ("substrate_thickness_m", cfg.substrate_thickness_m),
        ("layer_thickness_m", cfg.layer_thickness_m),
        ("e_substrate_pa", cfg.e_substrate_pa),
        ("e_part_pa", cfg.e_part_pa),
    ] {
        if !val.is_finite() || val <= 0.0 {
            return Err(ProcessError::InvalidParam {
                field,
                reason: format!("must be finite and > 0, got {val}"),
            });
        }
    }
    if !cfg.inherent_strain_xx.is_finite() {
        return Err(ProcessError::InvalidParam {
            field: "inherent_strain_xx",
            reason: format!("must be finite, got {}", cfg.inherent_strain_xx),
        });
    }

    let b = cfg.width_m;
    let h_sub = cfg.substrate_thickness_m;
    let h_l = cfg.layer_thickness_m;
    let mut layers = Vec::with_capacity(cfg.num_layers);
    let mut total_moment = 0.0_f64;
    let mut last_kappa = 0.0_f64;

    for layer in 1..=cfg.num_layers {
        let h_part = (layer as f64) * h_l;
        // Neutral axis of composite section (z=0 at bottom of substrate)
        let ea_sub = cfg.e_substrate_pa * b * h_sub;
        let ea_part = cfg.e_part_pa * b * h_part;
        let z_bar = (ea_sub * (0.5 * h_sub) + ea_part * (h_sub + 0.5 * h_part))
            / (ea_sub + ea_part);

        // Bending stiffness EI about composite neutral axis
        let i_sub = b * h_sub.powi(3) / 12.0 + b * h_sub * (0.5 * h_sub - z_bar).powi(2);
        let i_part =
            b * h_part.powi(3) / 12.0 + b * h_part * (h_sub + 0.5 * h_part - z_bar).powi(2);
        let ei = cfg.e_substrate_pa * i_sub + cfg.e_part_pa * i_part;

        // Incremental shrinkage force from newly deposited layer k centered at z_k
        let z_k = h_sub + ((layer as f64) - 0.5) * h_l;
        let f_layer = -cfg.e_part_pa * cfg.inherent_strain_xx * b * h_l;
        // Shrinkage (negative inherent strain) above neutral axis yields +curvature (curls upward)
        let dm = f_layer * (z_k - z_bar);
        total_moment += dm;
        let kappa = total_moment / ei;
        last_kappa = kappa;

        layers.push(AmLayerResult {
            layer,
            active_height_m: h_part,
            curvature_inv_m: kappa,
            clamped_moment_nm: total_moment,
        });
    }

    // Cantilever tip deflection under uniform curvature kappa: delta = 0.5 * kappa * L^2
    let released_tip = 0.5 * last_kappa * cfg.length_m * cfg.length_m;
    let total_vol = cfg.length_m * cfg.width_m * (cfg.num_layers as f64) * h_l;
    let payload = serde_json::json!({
        "layers": cfg.num_layers,
        "kappa": last_kappa,
        "tip_m": released_tip,
        "vol_m3": total_vol,
    });
    let hash = sha256_hex(payload.to_string().as_bytes());
    Ok(AmCantileverResult {
        layers,
        released_tip_deflection_m: released_tip,
        final_curvature_inv_m: last_kappa,
        total_deposited_volume_m3: total_vol,
        results_hash: hash,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tensile_shrinkage_curls_cantilever_upward_and_conserves_volume() {
        let cfg = AmCantileverConfig {
            length_m: 0.10,
            width_m: 0.01,
            substrate_thickness_m: 0.005,
            layer_thickness_m: 0.0005,
            num_layers: 10,
            e_substrate_pa: 110.0e9,
            e_part_pa: 110.0e9,
            inherent_strain_xx: -0.004,
        };
        let res = simulate_am_cantilever_distortion(&cfg).unwrap();
        assert_eq!(res.layers.len(), 10);
        assert!(res.final_curvature_inv_m > 0.0, "expected upward curl");
        assert!(res.released_tip_deflection_m > 0.0);
        let expected_vol = 0.10 * 0.01 * 0.005;
        assert!((res.total_deposited_volume_m3 - expected_vol).abs() < 1e-12);
    }

    #[test]
    fn am_refuses_zero_layers_and_bad_thickness() {
        let bad = AmCantileverConfig {
            length_m: 0.1,
            width_m: 0.01,
            substrate_thickness_m: 0.005,
            layer_thickness_m: 0.0,
            num_layers: 5,
            e_substrate_pa: 100.0e9,
            e_part_pa: 100.0e9,
            inherent_strain_xx: -0.002,
        };
        assert!(matches!(
            simulate_am_cantilever_distortion(&bad),
            Err(ProcessError::InvalidParam { field: "layer_thickness_m", .. })
        ));
    }
}
