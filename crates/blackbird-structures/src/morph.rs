// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Volumetric RBF mesh morphing & reuse (`Morphing`).
//!
//! Smoothly displaces interior mesh nodes from control-point displacements using
//! a compact-support Wendland C2 RBF kernel with linear polynomial reproduction,
//! then re-validates the morphed mesh so inverted/tangled elements are refused
//! loudly rather than silently entering a solve.

use faer::linalg::solvers::PartialPivLu;
use faer::prelude::Solve;
use faer::Mat;
use thiserror::Error;

use crate::mesh::{MeshError, StructMesh};

#[derive(Debug, Error)]
pub enum MorphError {
    #[error("control points and displacements must be non-empty and equal length ({0} vs {1})")]
    ControlMismatch(usize, usize),
    #[error("support radius must be finite and > 0, got {0}")]
    BadRadius(f64),
    #[error("RBF morphing matrix is singular (coplanar or duplicate control points)")]
    SingularSystem,
    #[error("morphed mesh failed validation: {0}")]
    InvertedMesh(#[from] MeshError),
    #[error("morphed mesh contains invalid elements: {0:?}")]
    InvalidMorphedElements(Vec<String>),
}

#[inline]
fn wendland_c2_3d(r: f64, radius: f64) -> f64 {
    let q = r / radius;
    if q >= 1.0 {
        return 0.0;
    }
    let t = 1.0 - q;
    t * t * t * t * (4.0 * q + 1.0)
}

#[inline]
fn dist3(a: [f64; 3], b: [f64; 3]) -> f64 {
    let dx = a[0] - b[0];
    let dy = a[1] - b[1];
    let dz = a[2] - b[2];
    (dx * dx + dy * dy + dz * dz).sqrt()
}

/// Morph `mesh` nodes in place from control points `ctrl_pts` with displacements
/// `ctrl_disp` and Wendland C2 `support_radius`, then validate every element.
pub fn morph_mesh_rbf(
    mesh: &StructMesh,
    ctrl_pts: &[[f64; 3]],
    ctrl_disp: &[[f64; 3]],
    support_radius: f64,
) -> Result<StructMesh, MorphError> {
    if ctrl_pts.is_empty() || ctrl_pts.len() != ctrl_disp.len() {
        return Err(MorphError::ControlMismatch(ctrl_pts.len(), ctrl_disp.len()));
    }
    if !support_radius.is_finite() || support_radius <= 0.0 {
        return Err(MorphError::BadRadius(support_radius));
    }
    let nc = ctrl_pts.len();
    let dim = nc + 4;
    let mut a = Mat::<f64>::zeros(dim, dim);
    let mut rhs = Mat::<f64>::zeros(dim, 3);
    for i in 0..nc {
        for j in 0..nc {
            a[(i, j)] = wendland_c2_3d(dist3(ctrl_pts[i], ctrl_pts[j]), support_radius);
        }
        a[(i, nc)] = 1.0;
        a[(i, nc + 1)] = ctrl_pts[i][0];
        a[(i, nc + 2)] = ctrl_pts[i][1];
        a[(i, nc + 3)] = ctrl_pts[i][2];
        a[(nc, i)] = 1.0;
        a[(nc + 1, i)] = ctrl_pts[i][0];
        a[(nc + 2, i)] = ctrl_pts[i][1];
        a[(nc + 3, i)] = ctrl_pts[i][2];
        rhs[(i, 0)] = ctrl_disp[i][0];
        rhs[(i, 1)] = ctrl_disp[i][1];
        rhs[(i, 2)] = ctrl_disp[i][2];
    }
    let coeffs = PartialPivLu::new(a.as_ref()).solve(&rhs);
    for i in 0..dim {
        for k in 0..3 {
            if !coeffs[(i, k)].is_finite() {
                return Err(MorphError::SingularSystem);
            }
        }
    }

    let mut out = mesh.clone();
    for node in &mut out.nodes {
        let mut dx = coeffs[(nc, 0)]
            + coeffs[(nc + 1, 0)] * node[0]
            + coeffs[(nc + 2, 0)] * node[1]
            + coeffs[(nc + 3, 0)] * node[2];
        let mut dy = coeffs[(nc, 1)]
            + coeffs[(nc + 1, 1)] * node[0]
            + coeffs[(nc + 2, 1)] * node[1]
            + coeffs[(nc + 3, 1)] * node[2];
        let mut dz = coeffs[(nc, 2)]
            + coeffs[(nc + 1, 2)] * node[0]
            + coeffs[(nc + 2, 2)] * node[1]
            + coeffs[(nc + 3, 2)] * node[2];
        for i in 0..nc {
            let phi = wendland_c2_3d(dist3(*node, ctrl_pts[i]), support_radius);
            dx += coeffs[(i, 0)] * phi;
            dy += coeffs[(i, 1)] * phi;
            dz += coeffs[(i, 2)] * phi;
        }
        node[0] += dx;
        node[1] += dy;
        node[2] += dz;
    }

    let report = out.validate();
    if !report.errors.is_empty() {
        return Err(MorphError::InvalidMorphedElements(report.errors));
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh::{ElementKind, ElementRecord};

    #[test]
    fn affine_morph_preserves_tet_validity_and_refuses_inversion() {
        let mesh = StructMesh {
            nodes: vec![
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.0, 0.0, 1.0],
            ],
            elements: vec![ElementRecord {
                id: 0,
                kind: ElementKind::Tet4,
                nodes: vec![0, 1, 2, 3],
                physical_tag: None,
            }],
            node_sets: Default::default(),
            element_sets: Default::default(),
        };
        let ctrl = mesh.nodes.clone();
        // Uniform stretch along X by +0.2
        let disp = vec![
            [0.0, 0.0, 0.0],
            [0.2, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
        ];
        let morphed = morph_mesh_rbf(&mesh, &ctrl, &disp, 2.0).unwrap();
        assert!((morphed.nodes[1][0] - 1.2).abs() < 1e-10);

        // Inverting node 3 below z=0 must be refused!
        let bad_disp = vec![
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            [0.0, 0.0, -2.0],
        ];
        assert!(matches!(
            morph_mesh_rbf(&mesh, &ctrl, &bad_disp, 2.0),
            Err(MorphError::InvalidMorphedElements(_))
        ));
    }
}
