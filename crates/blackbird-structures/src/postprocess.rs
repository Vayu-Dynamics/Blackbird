// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics). All Rights Reserved.
// Use of this file is governed by the Project Blackbird License Agreement in LICENSE.txt
// (https://github.com/Vayu-Dynamics/Blackbird), unless a separate written license from
// Kalpajit Bepary or Vayu Dynamics governs your use.

//! Structural postprocessor (Milestone 5): deformation scaling, averaging
//! transparency, probes and display bands. Acceptance verdicts stay in
//! `failure.rs`; display bands here never decide pass/fail.
//!
//! A nodal-averaged field is only reported as `Some(value)` for nodes touched
//! by elements that carry a stress result. Unconnected nodes stay `None`
//! rather than being filled with zero.

use std::collections::{BTreeMap, BTreeSet};

use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::mesh::StructMesh;
use crate::recover::{ElementStressResult, StructResults};

#[derive(Debug, Error)]
pub enum PostprocessError {
    #[error("postprocess input field '{field}' is invalid: {reason}")]
    InvalidInput { field: &'static str, reason: String },
    #[error("node {0} is out of range for a mesh with {1} nodes")]
    NodeOutOfRange(usize, usize),
    #[error("element id {0} was not found among {1} result elements")]
    ElementNotFound(usize, usize),
    #[error("deformation scale {0} must be finite and positive")]
    InvalidScale(f64),
}

/// Deformation scale control. `Auto` scales the peak displacement to a stated
/// fraction of the model's bounding-box diagonal and reports the chosen number.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum DeformationScale {
    Real,
    Scale { factor: f64 },
    Auto { target_fraction: f64 },
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct DeformationView {
    pub requested: DeformationScale,
    pub applied_factor: f64,
    pub max_displacement_m: f64,
    pub scaled_max_displacement_m: f64,
    pub nodal_displacements_m: Vec<[f64; 3]>,
    pub note: String,
}

fn mesh_diagonal(mesh: &StructMesh) -> f64 {
    if mesh.nodes.is_empty() {
        return 0.0;
    }
    let mut min = [f64::INFINITY; 3];
    let mut max = [f64::NEG_INFINITY; 3];
    for p in &mesh.nodes {
        for axis in 0..3 {
            min[axis] = min[axis].min(p[axis]);
            max[axis] = max[axis].max(p[axis]);
        }
    }
    let d = [max[0] - min[0], max[1] - min[1], max[2] - min[2]];
    (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt()
}

/// Applies a deformation scale to saved nodal displacements. Scaling is a
/// display aid only; the unscaled displacement stays the physical result.
pub fn apply_deformation_scale(
    mesh: &StructMesh,
    results: &StructResults,
    requested: DeformationScale,
) -> Result<DeformationView, PostprocessError> {
    if results.nodal_displacements_m.len() != mesh.nodes.len() {
        return Err(PostprocessError::InvalidInput {
            field: "nodal_displacements_m",
            reason: format!(
                "{} displacement vectors for {} mesh nodes",
                results.nodal_displacements_m.len(),
                mesh.nodes.len()
            ),
        });
    }
    let max_disp = results
        .nodal_displacements_m
        .iter()
        .map(|u| (u[0] * u[0] + u[1] * u[1] + u[2] * u[2]).sqrt())
        .fold(0.0_f64, f64::max);
    let (applied_factor, note) = match requested {
        DeformationScale::Real => (1.0, "true scale (factor 1.0)".to_string()),
        DeformationScale::Scale { factor } => {
            if !factor.is_finite() || factor <= 0.0 {
                return Err(PostprocessError::InvalidScale(factor));
            }
            (factor, format!("user scale factor {factor}"))
        }
        DeformationScale::Auto { target_fraction } => {
            if !target_fraction.is_finite() || target_fraction <= 0.0 {
                return Err(PostprocessError::InvalidInput {
                    field: "target_fraction",
                    reason: format!("must be finite and positive, got {target_fraction}"),
                });
            }
            if max_disp <= f64::EPSILON {
                (
                    1.0,
                    "auto scale: zero displacement, factor 1.0 (no visual amplification)"
                        .to_string(),
                )
            } else {
                let diagonal = mesh_diagonal(mesh);
                let factor = (target_fraction * diagonal) / max_disp;
                if !factor.is_finite() || factor <= 0.0 {
                    return Err(PostprocessError::InvalidScale(factor));
                }
                (
                    factor,
                    format!(
                        "auto scale: {target_fraction} x bbox diagonal ({diagonal:.6} m) / max displacement ({max_disp:.6e} m) = {factor:.6}"
                    ),
                )
            }
        }
    };
    let nodal_displacements_m = results
        .nodal_displacements_m
        .iter()
        .map(|u| {
            [
                u[0] * applied_factor,
                u[1] * applied_factor,
                u[2] * applied_factor,
            ]
        })
        .collect();
    Ok(DeformationView {
        requested,
        applied_factor,
        max_displacement_m: max_disp,
        scaled_max_displacement_m: max_disp * applied_factor,
        nodal_displacements_m,
        note,
    })
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum AveragingPolicy {
    /// Keep element values; no nodal field.
    Elemental,
    /// Average element von Mises values at shared nodes. Each contributing
    /// element counts once.
    NodalAveraged,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct StressDisplayBand {
    pub label: String,
    pub min_pa: f64,
    pub max_pa: f64,
    pub color_rgb: [u8; 3],
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct PostprocessView {
    pub averaging: AveragingPolicy,
    pub averaging_note: String,
    pub deformation: DeformationView,
    pub element_von_mises_pa: Vec<(usize, f64)>,
    /// Nodal averaged von Mises, `None` where no element result touches the
    /// node. Always `None` in `Elemental` mode.
    pub nodal_averaged_von_mises_pa: Option<Vec<Option<f64>>>,
    pub stress_bands: Vec<StressDisplayBand>,
}

fn band_for(value: f64, bands: &[StressDisplayBand]) -> Option<&StressDisplayBand> {
    bands.iter().find(|b| value >= b.min_pa && value < b.max_pa)
}

/// Maps a value to its display band. Bands are display-only.
pub fn display_band_for(value: f64, bands: &[StressDisplayBand]) -> Option<&StressDisplayBand> {
    band_for(value, bands)
}

fn validate_bands(bands: &[StressDisplayBand]) -> Result<(), PostprocessError> {
    for (i, band) in bands.iter().enumerate() {
        if band.label.trim().is_empty() {
            return Err(PostprocessError::InvalidInput {
                field: "stress_bands",
                reason: format!("band {i} has an empty label"),
            });
        }
        if !band.min_pa.is_finite() || !band.max_pa.is_finite() || band.min_pa >= band.max_pa {
            return Err(PostprocessError::InvalidInput {
                field: "stress_bands",
                reason: format!(
                    "band {i} ('{}') needs finite min_pa < max_pa, got {}..{}",
                    band.label, band.min_pa, band.max_pa
                ),
            });
        }
    }
    Ok(())
}

/// Builds the structural post-processing view from the solver result, mesh and
/// display controls. No stress values are invented: element values come from
/// saved `element_stresses`, nodal averages only from shared-element values.
pub fn build_postprocess_view(
    mesh: &StructMesh,
    results: &StructResults,
    requested_scale: DeformationScale,
    averaging: AveragingPolicy,
    stress_bands: Vec<StressDisplayBand>,
) -> Result<PostprocessView, PostprocessError> {
    validate_bands(&stress_bands)?;
    let deformation = apply_deformation_scale(mesh, results, requested_scale)?;
    let element_von_mises_pa: Vec<(usize, f64)> = results
        .element_stresses
        .iter()
        .map(|e| (e.element_id, e.von_mises_pa))
        .collect();
    if element_von_mises_pa
        .iter()
        .any(|(_, v)| !v.is_finite() || *v < 0.0)
    {
        return Err(PostprocessError::InvalidInput {
            field: "element_stresses",
            reason: "element von Mises values must be finite and non-negative".into(),
        });
    }
    let (nodal_averaged_von_mises_pa, averaging_note) = match averaging {
        AveragingPolicy::Elemental => (
            None,
            "elemental values only; nodal averaging is off and element values are not extrapolated to nodes".to_string(),
        ),
        AveragingPolicy::NodalAveraged => {
            let mut sums = BTreeMap::<usize, (f64, usize)>::new();
            let mut known_nodes = BTreeSet::new();
            for element in &mesh.elements {
                if let Some(result) = results
                    .element_stresses
                    .iter()
                    .find(|r| r.element_id == element.id)
                {
                    for &node in &element.nodes {
                        if node >= mesh.nodes.len() {
                            return Err(PostprocessError::InvalidInput {
                                field: "mesh.elements",
                                reason: format!(
                                    "element {} references out-of-range node {node}",
                                    element.id
                                ),
                            });
                        }
                        let entry = sums.entry(node).or_insert((0.0, 0));
                        entry.0 += result.von_mises_pa;
                        entry.1 += 1;
                        known_nodes.insert(node);
                    }
                }
            }
            let mut nodal = vec![None; mesh.nodes.len()];
            for (node, (sum, count)) in sums {
                if count > 0 {
                    nodal[node] = Some(sum / count as f64);
                }
            }
            let note = format!(
                "nodal values are unweighted averages of {} element von Mises values sharing each node; {} nodes have no attached result and stay null",
                results.element_stresses.len(),
                mesh.nodes.len() - known_nodes.len()
            );
            (Some(nodal), note)
        }
    };
    Ok(PostprocessView {
        averaging,
        averaging_note,
        deformation,
        element_von_mises_pa,
        nodal_averaged_von_mises_pa,
        stress_bands,
    })
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct NodeProbe {
    pub node_id: usize,
    pub position_m: [f64; 3],
    pub displacement_m: [f64; 3],
    pub displacement_magnitude_m: f64,
    pub nodal_averaged_von_mises_pa: Option<f64>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ElementProbe {
    pub element_id: usize,
    pub axial_stress_pa: f64,
    pub von_mises_pa: f64,
    pub principal_stresses_pa: [f64; 3],
    pub tresca_pa: f64,
}

/// Probes one node; out-of-range ids are refused by name, never clamped.
pub fn probe_node(
    mesh: &StructMesh,
    results: &StructResults,
    view: &PostprocessView,
    node_id: usize,
) -> Result<NodeProbe, PostprocessError> {
    if node_id >= mesh.nodes.len() {
        return Err(PostprocessError::NodeOutOfRange(node_id, mesh.nodes.len()));
    }
    if results.nodal_displacements_m.len() != mesh.nodes.len() {
        return Err(PostprocessError::InvalidInput {
            field: "nodal_displacements_m",
            reason: "displacement count does not match mesh node count".into(),
        });
    }
    let u = results.nodal_displacements_m[node_id];
    let nodal = view
        .nodal_averaged_von_mises_pa
        .as_ref()
        .and_then(|values| values.get(node_id).copied().flatten());
    Ok(NodeProbe {
        node_id,
        position_m: mesh.nodes[node_id],
        displacement_m: u,
        displacement_magnitude_m: (u[0] * u[0] + u[1] * u[1] + u[2] * u[2]).sqrt(),
        nodal_averaged_von_mises_pa: nodal,
    })
}

/// Probes one element by id; an unknown id is refused by name.
pub fn probe_element(
    results: &StructResults,
    element_id: usize,
) -> Result<ElementProbe, PostprocessError> {
    let result: &ElementStressResult = results
        .element_stresses
        .iter()
        .find(|e| e.element_id == element_id)
        .ok_or(PostprocessError::ElementNotFound(
            element_id,
            results.element_stresses.len(),
        ))?;
    Ok(ElementProbe {
        element_id,
        axial_stress_pa: result.axial_stress_pa,
        von_mises_pa: result.von_mises_pa,
        principal_stresses_pa: result.principal_stresses_pa,
        tresca_pa: result.tresca_pa,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh::{ElementKind, ElementRecord};
    use crate::recover::LoadPathSummary;

    fn mesh_and_results() -> (StructMesh, StructResults) {
        let mesh = StructMesh {
            nodes: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]],
            elements: vec![
                ElementRecord {
                    id: 10,
                    kind: ElementKind::Bar2,
                    nodes: vec![0, 1],
                    physical_tag: None,
                },
                ElementRecord {
                    id: 11,
                    kind: ElementKind::Bar2,
                    nodes: vec![1, 2],
                    physical_tag: None,
                },
            ],
            node_sets: Default::default(),
            element_sets: Default::default(),
        };
        let results = StructResults {
            max_displacement_m: 0.02,
            max_abs_axial_stress_pa: 120.0,
            max_von_mises_pa: 120.0,
            min_safety_factor_yield: Some(2.0),
            reaction_sum_n: [0.0; 3],
            applied_load_sum_n: [0.0; 3],
            reaction_moment_sum_nm: [0.0; 3],
            applied_load_moment_sum_nm: [0.0; 3],
            nodal_displacements_m: vec![[0.0, 0.0, 0.0], [0.01, 0.0, 0.0], [0.02, 0.0, 0.0]],
            element_stresses: vec![
                ElementStressResult {
                    element_id: 10,
                    axial_strain: 0.0,
                    axial_stress_pa: 100.0,
                    von_mises_pa: 100.0,
                    principal_stresses_pa: [100.0, 0.0, 0.0],
                    tresca_pa: 50.0,
                    voigt_stress_pa: [100.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                },
                ElementStressResult {
                    element_id: 11,
                    axial_strain: 0.0,
                    axial_stress_pa: 140.0,
                    von_mises_pa: 140.0,
                    principal_stresses_pa: [140.0, 0.0, 0.0],
                    tresca_pa: 70.0,
                    voigt_stress_pa: [140.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                },
            ],
            load_path: LoadPathSummary {
                top_element_ids: vec![11],
                peak_von_mises_pa: 140.0,
                summary: "unit".into(),
            },
        };
        (mesh, results)
    }

    #[test]
    fn deformation_scale_real_user_and_auto_are_explicit() {
        let (mesh, results) = mesh_and_results();
        let real = apply_deformation_scale(&mesh, &results, DeformationScale::Real).unwrap();
        assert_eq!(real.applied_factor, 1.0);
        assert!((real.max_displacement_m - 0.02).abs() < 1e-12);

        let user =
            apply_deformation_scale(&mesh, &results, DeformationScale::Scale { factor: 10.0 })
                .unwrap();
        assert_eq!(user.nodal_displacements_m[2], [0.2, 0.0, 0.0]);
        assert!((user.scaled_max_displacement_m - 0.2).abs() < 1e-12);

        let auto = apply_deformation_scale(
            &mesh,
            &results,
            DeformationScale::Auto {
                target_fraction: 0.1,
            },
        )
        .unwrap();
        assert!(auto.applied_factor > 1.0);
        assert!(auto.note.contains("bbox diagonal"));

        let err =
            apply_deformation_scale(&mesh, &results, DeformationScale::Scale { factor: -1.0 })
                .unwrap_err();
        assert!(matches!(err, PostprocessError::InvalidScale(_)));
    }

    #[test]
    fn averaging_reports_nodal_average_and_leaves_untouched_nodes_none() {
        let (mesh, results) = mesh_and_results();
        let view = build_postprocess_view(
            &mesh,
            &results,
            DeformationScale::Real,
            AveragingPolicy::NodalAveraged,
            vec![StressDisplayBand {
                label: "low".into(),
                min_pa: 0.0,
                max_pa: 200.0,
                color_rgb: [0, 255, 0],
            }],
        )
        .unwrap();
        let nodal = view.nodal_averaged_von_mises_pa.as_ref().unwrap();
        assert_eq!(nodal[0], Some(100.0));
        assert_eq!(nodal[1], Some(120.0)); // (100 + 140) / 2
        assert_eq!(nodal[2], Some(140.0));
        assert!(view.averaging_note.contains("unweighted"));
        let band = display_band_for(120.0, &view.stress_bands).unwrap();
        assert_eq!(band.label, "low");
    }

    #[test]
    fn elemental_view_has_no_nodal_field_and_separates_bands() {
        let (mesh, results) = mesh_and_results();
        let view = build_postprocess_view(
            &mesh,
            &results,
            DeformationScale::Real,
            AveragingPolicy::Elemental,
            vec![StressDisplayBand {
                label: "safe".into(),
                min_pa: 0.0,
                max_pa: 200.0,
                color_rgb: [0, 255, 0],
            }],
        )
        .unwrap();
        assert!(view.nodal_averaged_von_mises_pa.is_none());
        assert_eq!(view.element_von_mises_pa.len(), 2);
        assert!(display_band_for(250.0, &view.stress_bands).is_none());
    }

    #[test]
    fn probes_return_saved_values_and_refuse_unknown_ids() {
        let (mesh, results) = mesh_and_results();
        let view = build_postprocess_view(
            &mesh,
            &results,
            DeformationScale::Real,
            AveragingPolicy::NodalAveraged,
            vec![],
        )
        .unwrap();
        let node = probe_node(&mesh, &results, &view, 1).unwrap();
        assert_eq!(node.displacement_m, [0.01, 0.0, 0.0]);
        assert_eq!(node.nodal_averaged_von_mises_pa, Some(120.0));
        let element = probe_element(&results, 11).unwrap();
        assert_eq!(element.von_mises_pa, 140.0);
        assert!(matches!(
            probe_node(&mesh, &results, &view, 99),
            Err(PostprocessError::NodeOutOfRange(99, 3))
        ));
        assert!(matches!(
            probe_element(&results, 99),
            Err(PostprocessError::ElementNotFound(99, 2))
        ));
    }
}
