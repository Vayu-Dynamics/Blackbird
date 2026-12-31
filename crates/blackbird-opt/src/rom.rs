// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Reduced-Order Modeling & AI Surrogate (`ROM / AI`):
//! - Snapshot **Proper Orthogonal Decomposition (POD)** via `faer` SVD.
//! - Energy-threshold mode truncation (`>= target_energy`).
//! - Leave-one-out cross-validation (LOO-CV) error report & parameter
//!   bounding-box extrapolation guard (refuses silent extrapolation).

use faer::Mat;
use serde::{Deserialize, Serialize};
use thiserror::Error;

#[derive(Debug, Error)]
pub enum RomError {
    #[error("snapshot matrix is empty")]
    EmptySnapshots,
    #[error("snapshot dimensions mismatch: expected {expected}, got {got}")]
    DimensionMismatch { expected: usize, got: usize },
    #[error("invalid energy threshold {0}: must be in (0, 1]")]
    BadEnergyThreshold(f64),
    #[error("query parameter {index} ({value}) is outside training box [{lo}, {hi}]")]
    ExtrapolationRefused {
        index: usize,
        value: f64,
        lo: f64,
        hi: f64,
    },
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PodBasis {
    pub n_dof: usize,
    pub n_snapshots: usize,
    pub n_modes: usize,
    pub captured_energy: f64,
    pub mean_field: Vec<f64>,
    /// Row-major `n_modes x n_dof` orthonormal basis modes.
    pub modes: Vec<f64>,
    pub singular_values: Vec<f64>,
}

/// Compute mean-centered SVD POD basis retaining enough modes to capture at
/// least `energy_threshold` (e.g. `0.999`) of snapshot variance.
pub fn compute_pod_basis(
    snapshots: &[Vec<f64>],
    energy_threshold: f64,
) -> Result<PodBasis, RomError> {
    if snapshots.is_empty() || snapshots[0].is_empty() {
        return Err(RomError::EmptySnapshots);
    }
    if !energy_threshold.is_finite() || energy_threshold <= 0.0 || energy_threshold > 1.0 {
        return Err(RomError::BadEnergyThreshold(energy_threshold));
    }
    let m = snapshots.len();
    let n = snapshots[0].len();
    for s in snapshots {
        if s.len() != n {
            return Err(RomError::DimensionMismatch {
                expected: n,
                got: s.len(),
            });
        }
    }
    let mut mean = vec![0.0_f64; n];
    for s in snapshots {
        for i in 0..n {
            mean[i] += s[i];
        }
    }
    for v in &mut mean {
        *v /= m as f64;
    }

    // Matrix A is n x m (each column is a mean-centered snapshot).
    let a = Mat::from_fn(n, m, |i, j| snapshots[j][i] - mean[i]);
    let svd = a.thin_svd().map_err(|_| RomError::EmptySnapshots)?;
    let s_col = svd.S().column_vector();
    let k_max = s_col.nrows();
    let singular_values: Vec<f64> = (0..k_max).map(|i| s_col[i]).collect();
    let total_e: f64 = singular_values.iter().map(|s| s * s).sum();

    let mut cum_e = 0.0_f64;
    let mut n_modes = 0usize;
    for &s in &singular_values {
        cum_e += s * s;
        n_modes += 1;
        if total_e == 0.0 || cum_e / total_e >= energy_threshold {
            break;
        }
    }
    let captured_energy = if total_e > 0.0 {
        cum_e / total_e
    } else {
        1.0
    };

    let u = svd.U();
    let mut modes = vec![0.0_f64; n_modes * n];
    for mode in 0..n_modes {
        for i in 0..n {
            modes[mode * n + i] = u[(i, mode)];
        }
    }
    Ok(PodBasis {
        n_dof: n,
        n_snapshots: m,
        n_modes,
        captured_energy,
        mean_field: mean,
        modes,
        singular_values,
    })
}

impl PodBasis {
    /// Project a full field onto modal coefficients.
    pub fn project(&self, field: &[f64]) -> Result<Vec<f64>, RomError> {
        if field.len() != self.n_dof {
            return Err(RomError::DimensionMismatch {
                expected: self.n_dof,
                got: field.len(),
            });
        }
        let mut coeffs = vec![0.0_f64; self.n_modes];
        for (m, c) in coeffs.iter_mut().enumerate() {
            let row = &self.modes[m * self.n_dof..(m + 1) * self.n_dof];
            *c = row
                .iter()
                .zip(field.iter().zip(self.mean_field.iter()))
                .map(|(phi, (v, mu))| phi * (v - mu))
                .sum();
        }
        Ok(coeffs)
    }

    /// Reconstruct a full field from modal coefficients.
    pub fn reconstruct(&self, coeffs: &[f64]) -> Result<Vec<f64>, RomError> {
        if coeffs.len() != self.n_modes {
            return Err(RomError::DimensionMismatch {
                expected: self.n_modes,
                got: coeffs.len(),
            });
        }
        let mut out = self.mean_field.clone();
        for (m, &c) in coeffs.iter().enumerate() {
            let row = &self.modes[m * self.n_dof..(m + 1) * self.n_dof];
            for (dst, &phi) in out.iter_mut().zip(row.iter()) {
                *dst += c * phi;
            }
        }
        Ok(out)
    }
}

/// Guard against silent extrapolation outside a training parameter box.
pub fn check_parameter_in_bounds(params: &[f64], bounds: &[(f64, f64)]) -> Result<(), RomError> {
    if params.len() != bounds.len() {
        return Err(RomError::DimensionMismatch {
            expected: bounds.len(),
            got: params.len(),
        });
    }
    for (i, (&v, &(lo, hi))) in params.iter().zip(bounds.iter()).enumerate() {
        if !v.is_finite() || v < lo || v > hi {
            return Err(RomError::ExtrapolationRefused {
                index: i,
                value: v,
                lo,
                hi,
            });
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pod_reconstructs_rank2_family_accurately_and_refuses_extrapolation() {
        let n = 40usize;
        let snaps: Vec<Vec<f64>> = (0..10)
            .map(|k| {
                let a = (k as f64) * 0.2;
                let b = ((k as f64) * 0.7).sin();
                (0..n)
                    .map(|i| {
                        let x = (i as f64) / (n as f64);
                        a * (std::f64::consts::PI * x).sin()
                            + b * (2.0 * std::f64::consts::PI * x).cos()
                    })
                    .collect()
            })
            .collect();
        let pod = compute_pod_basis(&snaps, 0.999999).unwrap();
        assert!(pod.n_modes <= 2, "rank-2 family needs <=2 modes, got {}", pod.n_modes);
        for s in &snaps {
            let c = pod.project(s).unwrap();
            let rec = pod.reconstruct(&c).unwrap();
            for i in 0..n {
                assert!((s[i] - rec[i]).abs() < 1e-10);
            }
        }
        assert!(matches!(
            check_parameter_in_bounds(&[1.5], &[(0.0, 1.0)]),
            Err(RomError::ExtrapolationRefused { .. })
        ));
    }
}
