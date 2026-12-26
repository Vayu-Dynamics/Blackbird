// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics). All Rights Reserved.
// Use of this file is governed by the Project Blackbird License Agreement in LICENSE.txt
// (https://github.com/Vayu-Dynamics/Blackbird), unless a separate written license from
// Kalpajit Bepary or Vayu Dynamics governs your use.

//! Structural DOF and memory estimator (Milestone 5).
//!
//! Refuses by name when the estimated dense working set exceeds the supplied
//! memory budget or a configured DOF cap, before any allocation is attempted.

use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::mesh::StructMesh;

#[derive(Debug, Error)]
pub enum DofEstimateError {
    #[error("DOF budget refusal: {reason}")]
    Refused { reason: String },
    #[error("DOF estimate input field '{field}' is invalid: {reason}")]
    InvalidInput { field: &'static str, reason: String },
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct DofEstimateRequest {
    /// Per-node DOF count (3 for solids/bars, 6 for beams/shells).
    pub dof_per_node: usize,
    /// Stated available memory for the dense matrix.
    pub available_memory_bytes: u64,
    /// Optional hard DOF cap from the caller.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_dof: Option<usize>,
    /// Bytes per matrix entry; 8 for f64.
    #[serde(default = "default_bytes_per_entry")]
    pub bytes_per_entry: u64,
}

fn default_bytes_per_entry() -> u64 {
    8
}

impl DofEstimateRequest {
    pub fn validate(&self) -> Result<(), DofEstimateError> {
        if self.dof_per_node == 0 {
            return Err(DofEstimateError::InvalidInput {
                field: "dof_per_node",
                reason: "must be at least 1".into(),
            });
        }
        if self.bytes_per_entry == 0 {
            return Err(DofEstimateError::InvalidInput {
                field: "bytes_per_entry",
                reason: "must be at least 1".into(),
            });
        }
        if self.available_memory_bytes == 0 {
            return Err(DofEstimateError::Refused {
                reason: "available_memory_bytes is 0; no matrix can be allocated".into(),
            });
        }
        if let Some(max) = self.max_dof {
            if max == 0 {
                return Err(DofEstimateError::Refused {
                    reason: "max_dof is 0; no structural solve is possible".into(),
                });
            }
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct DofEstimate {
    pub node_count: usize,
    pub element_count: usize,
    pub dof_per_node: usize,
    pub dof_total: usize,
    /// Free DOFs after the supplied constraint count.
    pub free_dof_estimate: usize,
    /// Dense square matrix bytes for `free_dof_estimate`.
    pub dense_matrix_bytes: u64,
    pub available_memory_bytes: u64,
    pub fits_memory: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub refusal: Option<String>,
    pub formula: String,
}

/// Estimates structural DOFs and refuses when the dense matrix does not fit.
pub fn estimate_structural_dofs(
    mesh: &StructMesh,
    constrained_dofs: usize,
    request: &DofEstimateRequest,
) -> Result<DofEstimate, DofEstimateError> {
    request.validate()?;
    let nodes = mesh.nodes.len();
    if nodes == 0 {
        return Err(DofEstimateError::InvalidInput {
            field: "mesh.nodes",
            reason: "mesh has no nodes".into(),
        });
    }
    let dof_total =
        nodes
            .checked_mul(request.dof_per_node)
            .ok_or_else(|| DofEstimateError::Refused {
                reason: "DOF count overflowed usize".into(),
            })?;
    if constrained_dofs > dof_total {
        return Err(DofEstimateError::InvalidInput {
            field: "constrained_dofs",
            reason: format!("{constrained_dofs} constraints exceed {dof_total} total DOFs"),
        });
    }
    let free = dof_total - constrained_dofs;
    let entries = (free as u128) * (free as u128);
    let bytes = entries
        .checked_mul(request.bytes_per_entry as u128)
        .ok_or_else(|| DofEstimateError::Refused {
            reason: "matrix byte estimate overflowed".into(),
        })?;
    let dense_matrix_bytes = u64::try_from(bytes).map_err(|_| DofEstimateError::Refused {
        reason: format!("dense matrix needs {bytes} bytes, beyond u64 range"),
    })?;
    let fits_memory = dense_matrix_bytes <= request.available_memory_bytes;
    let exceeds_cap = request.max_dof.is_some_and(|max| dof_total > max);
    let mut refusal = None;
    if exceeds_cap {
        refusal = Some(format!(
            "{dof_total} DOFs exceed the configured max_dof {}",
            request.max_dof.unwrap_or(0)
        ));
    } else if !fits_memory {
        refusal = Some(format!(
            "dense {free}x{free} f64 matrix needs {dense_matrix_bytes} bytes but only {} bytes are available (shortfall {} bytes)",
            request.available_memory_bytes,
            dense_matrix_bytes - request.available_memory_bytes
        ));
    }
    if let Some(reason) = &refusal {
        return Err(DofEstimateError::Refused {
            reason: reason.clone(),
        });
    }
    Ok(DofEstimate {
        node_count: nodes,
        element_count: mesh.elements.len(),
        dof_per_node: request.dof_per_node,
        dof_total,
        free_dof_estimate: free,
        dense_matrix_bytes,
        available_memory_bytes: request.available_memory_bytes,
        fits_memory,
        refusal,
        formula: "dof_total = nodes * dof_per_node; free = dof_total - constrained; dense_matrix_bytes = free^2 * bytes_per_entry".into(),
    })
}

/// Named refusal wrapper for a caller that only needs to check fit.
pub fn require_dof_budget(
    mesh: &StructMesh,
    constrained_dofs: usize,
    request: &DofEstimateRequest,
) -> Result<DofEstimate, DofEstimateError> {
    estimate_structural_dofs(mesh, constrained_dofs, request)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh::{ElementKind, ElementRecord};

    fn small_mesh(nodes: usize) -> StructMesh {
        StructMesh {
            nodes: (0..nodes).map(|i| [i as f64, 0.0, 0.0]).collect(),
            elements: vec![ElementRecord {
                id: 1,
                kind: ElementKind::Bar2,
                nodes: vec![0, 1],
                physical_tag: None,
            }],
            node_sets: Default::default(),
            element_sets: Default::default(),
        }
    }

    #[test]
    fn estimate_reports_exact_formula_and_fits() {
        let mesh = small_mesh(10);
        let req = DofEstimateRequest {
            dof_per_node: 3,
            available_memory_bytes: 10_000,
            max_dof: None,
            bytes_per_entry: 8,
        };
        let est = estimate_structural_dofs(&mesh, 6, &req).unwrap();
        assert_eq!(est.dof_total, 30);
        assert_eq!(est.free_dof_estimate, 24);
        assert_eq!(est.dense_matrix_bytes, 24 * 24 * 8);
        assert!(est.fits_memory);
        assert!(est.refusal.is_none());
    }

    #[test]
    fn estimate_refuses_memory_shortfall_naming_shortfall() {
        let mesh = small_mesh(100);
        let req = DofEstimateRequest {
            dof_per_node: 6,
            available_memory_bytes: 1024,
            max_dof: None,
            bytes_per_entry: 8,
        };
        let err = estimate_structural_dofs(&mesh, 0, &req).unwrap_err();
        let text = err.to_string();
        assert!(text.contains("shortfall"), "{text}");
        assert!(matches!(err, DofEstimateError::Refused { .. }));
    }

    #[test]
    fn estimate_refuses_max_dof_and_bad_constraints() {
        let mesh = small_mesh(10);
        let req = DofEstimateRequest {
            dof_per_node: 3,
            available_memory_bytes: u64::MAX,
            max_dof: Some(20),
            bytes_per_entry: 8,
        };
        let err = estimate_structural_dofs(&mesh, 0, &req).unwrap_err();
        assert!(err.to_string().contains("max_dof"));
        let req_ok = DofEstimateRequest {
            dof_per_node: 3,
            available_memory_bytes: 10_000_000,
            max_dof: None,
            bytes_per_entry: 8,
        };
        let err = estimate_structural_dofs(&mesh, 31, &req_ok).unwrap_err();
        assert!(err.to_string().contains("exceed"));
    }
}
