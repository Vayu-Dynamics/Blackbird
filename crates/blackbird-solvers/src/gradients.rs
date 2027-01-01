// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

/*
    Technical Specification — Lock-Free Gradients & Non-Orthogonal Viscous Correction.

    Clean-room implementation of three standard unstructured FVM techniques:
    1. Vertex/cell-centric Green-Gauss gradient integration (zero atomics, zero
       race conditions, deterministic parallel execution under `rayon`).
    2. Pre-factored Weighted Least Squares (`S_i = R_i^{-1} R_i^{-T}` computed once
       per static mesh, reducing per-iteration gradient cost to a tiny dot product).
    3. Edge-normal non-orthogonal face-gradient correction (eliminates odd-even
       decoupling and preserves exact linear gradient recovery on skewed meshes).
*/

//! Unstructured gradient reconstruction and non-orthogonal viscous correction.

use rayon::prelude::*;
use serde::{Deserialize, Serialize};
use thiserror::Error;

/// Named singularity threshold for least-squares normal-equation determinants.
pub const GRAD_LS_SINGULAR_EPS: f64 = 1.0e-28;

#[derive(Debug, Error, PartialEq)]
pub enum GradientError {
    #[error("edge {0} has zero squared length; cannot apply non-orthogonal gradient correction")]
    ZeroEdgeLength(usize),
    #[error("cell {0} has non-positive or non-finite volume {1:.3e}")]
    BadVolume(usize, f64),
    #[error("cell {0} least-squares stencil is singular (det={1:.3e})")]
    SingularStencil(usize, f64),
}

/// Gradient reconstruction scheme selection.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum GradientScheme {
    #[default]
    GreenGauss,
    WeightedLeastSquares,
}

/// Applies the exact edge-normal non-orthogonal correction to an averaged face
/// gradient `mean_grad`, restoring compact two-point accuracy along `edge_vec`.
#[inline]
pub fn correct_face_gradient_2d(
    mean_grad: [f64; 2],
    q_i: f64,
    q_j: f64,
    edge_vec: [f64; 2],
    edge_index: usize,
) -> Result<[f64; 2], GradientError> {
    let d2 = edge_vec[0] * edge_vec[0] + edge_vec[1] * edge_vec[1];
    if !d2.is_finite() || d2 <= 0.0 {
        return Err(GradientError::ZeroEdgeLength(edge_index));
    }
    let proj = mean_grad[0] * edge_vec[0] + mean_grad[1] * edge_vec[1];
    let scale = (proj - (q_j - q_i)) / d2;
    Ok([
        mean_grad[0] - scale * edge_vec[0],
        mean_grad[1] - scale * edge_vec[1],
    ])
}

/// 3D variant of [`correct_face_gradient_2d`].
#[inline]
pub fn correct_face_gradient_3d(
    mean_grad: [f64; 3],
    q_i: f64,
    q_j: f64,
    edge_vec: [f64; 3],
    edge_index: usize,
) -> Result<[f64; 3], GradientError> {
    let d2 = edge_vec[0] * edge_vec[0] + edge_vec[1] * edge_vec[1] + edge_vec[2] * edge_vec[2];
    if !d2.is_finite() || d2 <= 0.0 {
        return Err(GradientError::ZeroEdgeLength(edge_index));
    }
    let proj = mean_grad[0] * edge_vec[0] + mean_grad[1] * edge_vec[1] + mean_grad[2] * edge_vec[2];
    let scale = (proj - (q_j - q_i)) / d2;
    Ok([
        mean_grad[0] - scale * edge_vec[0],
        mean_grad[1] - scale * edge_vec[1],
        mean_grad[2] - scale * edge_vec[2],
    ])
}

/// Lock-free cell-centric Green-Gauss gradient in 2D.
/// Each cell owns its output slot and reads neighbors immutably, giving
/// deterministic results independent of `rayon` thread count.
pub fn green_gauss_2d_parallel(
    values: &[f64],
    volumes: &[f64],
    neighbor_faces: &[Vec<(usize, [f64; 2])>], // (neighbor_cell, outward_area_vec)
    boundary_faces: &[Vec<(f64, [f64; 2])>],   // (boundary_value, outward_area_vec)
) -> Result<Vec<[f64; 2]>, GradientError> {
    let n = values.len();
    (0..n)
        .into_par_iter()
        .map(|i| {
            let vol = volumes[i];
            if !vol.is_finite() || vol <= 0.0 {
                return Err(GradientError::BadVolume(i, vol));
            }
            let inv_vol = 1.0 / vol;
            let mut gx = 0.0;
            let mut gy = 0.0;
            let vi = values[i];
            for &(j, area) in &neighbor_faces[i] {
                let vf = 0.5 * (vi + values[j]);
                gx += vf * area[0];
                gy += vf * area[1];
            }
            for &(vb, area) in &boundary_faces[i] {
                gx += vb * area[0];
                gy += vb * area[1];
            }
            Ok([gx * inv_vol, gy * inv_vol])
        })
        .collect()
}

/// Pre-factored 2D Weighted Least-Squares gradient operator using Modified
/// Gram-Schmidt QR factorization (avoids squaring the condition number of
/// stretched boundary-layer stencils relative to normal equations `A^T W A`).
/// Stores only pre-computed gradient weights `(neighbor, alpha_x, alpha_y)` per
/// edge, eliminating all matrix inversions and square roots from the solver loop.
#[derive(Debug, Clone)]
pub struct WlsOperator2d {
    edges: Vec<Vec<(usize, f64, f64)>>, // (neighbor, alpha_x, alpha_y)
}

impl WlsOperator2d {
    /// Pre-factors the inverse-distance-weighted least-squares operator via
    /// Modified Gram-Schmidt QR for a static 2D mesh.
    pub fn build(centers: &[[f64; 2]], neighbors: &[Vec<usize>]) -> Result<Self, GradientError> {
        let n = centers.len();
        let mut edges = Vec::with_capacity(n);
        for i in 0..n {
            let mut valid_j = Vec::with_capacity(neighbors[i].len());
            let mut c0 = Vec::with_capacity(neighbors[i].len());
            let mut c1 = Vec::with_capacity(neighbors[i].len());
            let mut ws = Vec::with_capacity(neighbors[i].len());
            for &j in &neighbors[i] {
                let dx = centers[j][0] - centers[i][0];
                let dy = centers[j][1] - centers[i][1];
                let d2 = dx * dx + dy * dy;
                if d2 <= 0.0 || !d2.is_finite() {
                    continue;
                }
                let w = 1.0 / d2.sqrt();
                valid_j.push(j);
                c0.push(w * dx);
                c1.push(w * dy);
                ws.push(w);
            }
            let m = valid_j.len();
            if m < 2 {
                return Err(GradientError::SingularStencil(i, 0.0));
            }
            // Modified Gram-Schmidt QR of [c0, c1] = [q0, q1] * [[r00, r01], [0, r11]].
            let r00 = c0.iter().map(|v| v * v).sum::<f64>().sqrt();
            if !r00.is_finite() || r00 <= GRAD_LS_SINGULAR_EPS {
                return Err(GradientError::SingularStencil(i, r00));
            }
            let q0: Vec<f64> = c0.iter().map(|v| v / r00).collect();
            let r01: f64 = q0.iter().zip(c1.iter()).map(|(a, b)| a * b).sum();
            let u1: Vec<f64> = c1
                .iter()
                .zip(q0.iter())
                .map(|(b, a)| b - r01 * a)
                .collect();
            let r11 = u1.iter().map(|v| v * v).sum::<f64>().sqrt();
            let det_r = r00 * r11;
            if !det_r.is_finite() || det_r <= GRAD_LS_SINGULAR_EPS {
                return Err(GradientError::SingularStencil(i, det_r));
            }
            let q1: Vec<f64> = u1.iter().map(|v| v / r11).collect();

            // Back-substitution rows of R^{-1} Q^T W:
            // gy = sum (q1_k * w_k / r11) * dv_k
            // gx = sum ((q0_k - (r01/r11) * q1_k) * w_k / r00) * dv_k
            let r01_over_r11 = r01 / r11;
            let mut cell_edges = Vec::with_capacity(m);
            for k in 0..m {
                let w = ws[k];
                let ay = q1[k] * w / r11;
                let ax = (q0[k] - r01_over_r11 * q1[k]) * w / r00;
                cell_edges.push((valid_j[k], ax, ay));
            }
            edges.push(cell_edges);
        }
        Ok(Self { edges })
    }

    /// Evaluates gradients in parallel with zero locks or matrix inversions.
    pub fn compute_parallel(&self, values: &[f64]) -> Vec<[f64; 2]> {
        self.edges
            .par_iter()
            .enumerate()
            .map(|(i, cell_edges)| {
                let vi = values[i];
                let mut gx = 0.0;
                let mut gy = 0.0;
                for &(j, ax, ay) in cell_edges {
                    let dv = values[j] - vi;
                    gx += ax * dv;
                    gy += ay * dv;
                }
                [gx, gy]
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wls_recovers_exact_linear_gradient_on_skewed_and_stretched_stencils() {
        // Skewed + AR=1000 stretched stencil around cell 0.
        let centers = vec![
            [0.0, 0.0],
            [1.0, 0.6],        // skewed horizontal neighbor (skewness ~ 0.6)
            [-1.0, -0.58],
            [0.0002, 0.001],   // thin boundary-layer neighbor (AR = 1000)
            [-0.00015, -0.001],
        ];
        let neighbors = vec![
            vec![1, 2, 3, 4],
            vec![0, 3, 4],
            vec![0, 3, 4],
            vec![0, 1, 2],
            vec![0, 1, 2],
        ];
        let op = WlsOperator2d::build(&centers, &neighbors).expect("non-singular WLS");
        // Exact linear field f(x, y) = 3.5 * x - 7.25 * y + 1.1
        let values: Vec<f64> = centers
            .iter()
            .map(|&[x, y]| 3.5 * x - 7.25 * y + 1.1)
            .collect();
        let grads = op.compute_parallel(&values);
        for (i, g) in grads.iter().enumerate() {
            // Cell 0 is surrounded on all sides (well-conditioned); corner cells 1..4
            // view the origin cluster through a ~1e-3 rad sliver stencil (kappa ~ 2e3),
            // where IEEE-754 cancellation bounds achievable accuracy to ~kappa^2*eps ~ 1e-9.
            let tol = if i == 0 { 1e-12 } else { 1e-9 };
            assert!(
                (g[0] - 3.5).abs() < tol && (g[1] + 7.25).abs() < tol,
                "cell {i} skewed/AR=1000 gradient error: {g:?} (tol={tol:.1e})"
            );
        }
    }

    #[test]
    fn non_orthogonal_correction_matches_exact_edge_derivative() {
        let edge = [1.0, 0.6]; // skewed edge
        let q_i = 2.0;
        let q_j = 5.0;
        let noisy_mean = [0.0, 1.0];
        let corr = correct_face_gradient_2d(noisy_mean, q_i, q_j, edge, 0).unwrap();
        let proj = corr[0] * edge[0] + corr[1] * edge[1];
        assert!((proj - (q_j - q_i)).abs() < 1e-14);
        assert!(correct_face_gradient_2d(noisy_mean, q_i, q_j, [0.0, 0.0], 7).is_err());
    }

    #[test]
    fn green_gauss_recovers_exact_linear_field_on_unit_square() {
        let values = [1.0, 3.0, 5.0]; // f = 2x + 1 at x = 0, 1, 2
        let volumes = [1.0, 1.0, 1.0];
        let neighbor_faces = vec![
            vec![(1, [1.0, 0.0])],
            vec![(0, [-1.0, 0.0]), (2, [1.0, 0.0])],
            vec![(1, [-1.0, 0.0])],
        ];
        let boundary_faces = vec![
            vec![(0.0, [-1.0, 0.0]), (1.0, [0.0, 1.0]), (1.0, [0.0, -1.0])],
            vec![(3.0, [0.0, 1.0]), (3.0, [0.0, -1.0])],
            vec![(6.0, [1.0, 0.0]), (5.0, [0.0, 1.0]), (5.0, [0.0, -1.0])],
        ];
        let grads = green_gauss_2d_parallel(&values, &volumes, &neighbor_faces, &boundary_faces).unwrap();
        assert!((grads[1][0] - 2.0).abs() < 1e-14);
        assert!(grads[1][1].abs() < 1e-14);
    }
}
