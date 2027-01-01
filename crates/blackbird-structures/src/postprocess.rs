// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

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
    d[0].hypot(d[1]).hypot(d[2])
}

/// Validates the mesh/displacement pairing shared by deformation scaling
/// and node probing, returning the peak displacement magnitude. Counts must
/// match and every mesh node and displacement component must be finite
/// (named by node index and axis); a NaN would otherwise fold away in the
/// peak-magnitude max and surface as a plausible wrong view. Magnitudes
/// use `hypot` so large-but-finite components do not overflow spuriously,
/// and a magnitude that still overflows is refused by node.
fn validate_displacements(
    mesh: &StructMesh,
    results: &StructResults,
) -> Result<f64, PostprocessError> {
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
    for (i, node) in mesh.nodes.iter().enumerate() {
        for (axis, &value) in node.iter().enumerate() {
            if !value.is_finite() {
                return Err(PostprocessError::InvalidInput {
                    field: "mesh.nodes",
                    reason: format!(
                        "mesh node {i} axis {axis} must be finite, got {}",
                        value
                    ),
                });
            }
        }
    }
    let mut max_disp = 0.0_f64;
    for (i, u) in results.nodal_displacements_m.iter().enumerate() {
        for (axis, &value) in u.iter().enumerate() {
            if !value.is_finite() {
                return Err(PostprocessError::InvalidInput {
                    field: "nodal_displacements_m",
                    reason: format!(
                        "displacement node {i} axis {axis} must be finite, got {}",
                        value
                    ),
                });
            }
        }
        let magnitude = u[0].hypot(u[1]).hypot(u[2]);
        if !magnitude.is_finite() {
            return Err(PostprocessError::InvalidInput {
                field: "nodal_displacements_m",
                reason: format!("displacement magnitude at node {i} is not finite for {u:?}"),
            });
        }
        max_disp = max_disp.max(magnitude);
    }
    Ok(max_disp)
}

/// Applies a deformation scale to saved nodal displacements. Scaling is a
/// display aid only; the unscaled displacement stays the physical result.
pub fn apply_deformation_scale(
    mesh: &StructMesh,
    results: &StructResults,
    requested: DeformationScale,
) -> Result<DeformationView, PostprocessError> {
    let max_disp = validate_displacements(mesh, results)?;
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
    // A finite factor can still overflow a large finite displacement;
    // refuse by node/axis instead of emitting an infinite view.
    let mut nodal_displacements_m = Vec::with_capacity(results.nodal_displacements_m.len());
    for (i, u) in results.nodal_displacements_m.iter().enumerate() {
        let scaled = [
            u[0] * applied_factor,
            u[1] * applied_factor,
            u[2] * applied_factor,
        ];
        for (axis, &scaled_value) in scaled.iter().enumerate() {
            if !scaled_value.is_finite() {
                return Err(PostprocessError::InvalidInput {
                    field: "nodal_displacements_m",
                    reason: format!(
                        "scaled displacement at node {i} axis {axis} is not finite \
                         ({} x factor {applied_factor})",
                        u[axis]
                    ),
                });
            }
        }
        nodal_displacements_m.push(scaled);
    }
    let scaled_max_displacement_m = max_disp * applied_factor;
    if !scaled_max_displacement_m.is_finite() {
        return Err(PostprocessError::InvalidInput {
            field: "nodal_displacements_m",
            reason: format!(
                "scaled max displacement is not finite ({max_disp} x factor {applied_factor})"
            ),
        });
    }
    Ok(DeformationView {
        requested,
        applied_factor,
        max_displacement_m: max_disp,
        scaled_max_displacement_m,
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

/// Binds element results to mesh elements exactly, returning them keyed by
/// element id. Ids must be unique on both sides and the two id sets exactly
/// equal (order-insensitive): an unknown result id, a mesh element with no
/// result (partial results), an out-of-range node reference, or a repeated
/// node inside one element is refused by name under either averaging
/// policy, instead of silently dropping, double-counting, or mis-binding
/// a value. Element von Mises values must be finite and non-negative.
fn validate_element_binding<'a>(
    mesh: &StructMesh,
    results: &'a StructResults,
) -> Result<BTreeMap<usize, &'a ElementStressResult>, PostprocessError> {
    let mut mesh_ids = BTreeSet::new();
    for element in &mesh.elements {
        if !mesh_ids.insert(element.id) {
            return Err(PostprocessError::InvalidInput {
                field: "mesh.elements",
                reason: format!("duplicate mesh element id {}", element.id),
            });
        }
        let mut seen_nodes = BTreeSet::new();
        for &node in &element.nodes {
            if node >= mesh.nodes.len() {
                return Err(PostprocessError::InvalidInput {
                    field: "mesh.elements",
                    reason: format!(
                        "element {} references out-of-range node {node} (mesh has {} nodes)",
                        element.id,
                        mesh.nodes.len()
                    ),
                });
            }
            if !seen_nodes.insert(node) {
                return Err(PostprocessError::InvalidInput {
                    field: "mesh.elements",
                    reason: format!(
                        "element {} has repeated node {node} in its connectivity",
                        element.id
                    ),
                });
            }
        }
    }
    let mut by_id: BTreeMap<usize, &ElementStressResult> = BTreeMap::new();
    for result in &results.element_stresses {
        if by_id.insert(result.element_id, result).is_some() {
            return Err(PostprocessError::InvalidInput {
                field: "element_stresses",
                reason: format!("duplicate result element id {}", result.element_id),
            });
        }
        if !result.von_mises_pa.is_finite() || result.von_mises_pa < 0.0 {
            return Err(PostprocessError::InvalidInput {
                field: "element_stresses",
                reason: format!(
                    "element {} von Mises value must be finite and non-negative, got {}",
                    result.element_id, result.von_mises_pa
                ),
            });
        }
    }
    for &id in by_id.keys() {
        if !mesh_ids.contains(&id) {
            return Err(PostprocessError::InvalidInput {
                field: "element_stresses",
                reason: format!("unknown result element id {id} has no mesh element"),
            });
        }
    }
    for &id in &mesh_ids {
        if !by_id.contains_key(&id) {
            return Err(PostprocessError::InvalidInput {
                field: "element_stresses",
                reason: format!("missing result for mesh element id {id}"),
            });
        }
    }
    Ok(by_id)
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
    // Exact id binding is enforced under both policies, before any value
    // is displayed or averaged.
    let results_by_id = validate_element_binding(mesh, results)?;
    let element_von_mises_pa: Vec<(usize, f64)> = results
        .element_stresses
        .iter()
        .map(|e| (e.element_id, e.von_mises_pa))
        .collect();
    let (nodal_averaged_von_mises_pa, averaging_note) = match averaging {
        AveragingPolicy::Elemental => (
            None,
            "elemental values only; nodal averaging is off and element values are not extrapolated to nodes".to_string(),
        ),
        AveragingPolicy::NodalAveraged => {
            let mut sums = BTreeMap::<usize, (f64, usize)>::new();
            let mut known_nodes = BTreeSet::new();
            for element in &mesh.elements {
                // Binding was validated exact above, so every mesh element
                // has precisely one result; node refs are in range and
                // unrepeated within the element.
                let result = results_by_id[&element.id];
                for &node in &element.nodes {
                    let entry = sums.entry(node).or_insert((0.0, 0));
                    entry.0 += result.von_mises_pa;
                    entry.1 += 1;
                    known_nodes.insert(node);
                }
            }
            let mut nodal = vec![None; mesh.nodes.len()];
            for (node, (sum, count)) in sums {
                if count > 0 {
                    let average = sum / count as f64;
                    if !average.is_finite() || average < 0.0 {
                        return Err(PostprocessError::InvalidInput {
                            field: "element_stresses",
                            reason: format!(
                                "nodal average von Mises at node {node} is not finite \
                                 and non-negative (sum {sum} over {count} elements)"
                            ),
                        });
                    }
                    nodal[node] = Some(average);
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
    validate_displacements(mesh, results)?;
    // A supplied averaged field must belong to this mesh: exact length,
    // and every present value finite and non-negative. A truncated or
    // NaN-carrying view is refused instead of probing as `None`/plausible.
    let nodal = match &view.nodal_averaged_von_mises_pa {
        None => None,
        Some(values) => {
            if values.len() != mesh.nodes.len() {
                return Err(PostprocessError::InvalidInput {
                    field: "nodal_averaged_von_mises_pa",
                    reason: format!(
                        "nodal_averaged field has {} entries for {} mesh nodes",
                        values.len(),
                        mesh.nodes.len()
                    ),
                });
            }
            for (i, value) in values.iter().enumerate() {
                if let Some(v) = value {
                    if !v.is_finite() || *v < 0.0 {
                        return Err(PostprocessError::InvalidInput {
                            field: "nodal_averaged_von_mises_pa",
                            reason: format!(
                                "nodal_averaged von Mises at node {i} must be finite \
                                 and non-negative, got {v}"
                            ),
                        });
                    }
                }
            }
            values[node_id]
        }
    };
    let u = results.nodal_displacements_m[node_id];
    Ok(NodeProbe {
        node_id,
        position_m: mesh.nodes[node_id],
        displacement_m: u,
        displacement_magnitude_m: u[0].hypot(u[1]).hypot(u[2]),
        nodal_averaged_von_mises_pa: nodal,
    })
}

/// Probes one element by id; an unknown id is refused by name.
pub fn probe_element(
    results: &StructResults,
    element_id: usize,
) -> Result<ElementProbe, PostprocessError> {
    let mut matches = results
        .element_stresses
        .iter()
        .filter(|e| e.element_id == element_id);
    let result: &ElementStressResult = matches.next().ok_or(PostprocessError::ElementNotFound(
        element_id,
        results.element_stresses.len(),
    ))?;
    if matches.next().is_some() {
        return Err(PostprocessError::InvalidInput {
            field: "element_stresses",
            reason: format!("duplicate result element id {element_id}"),
        });
    }
    // Every reported value must be physically readable: axial/principal
    // finite, von Mises/Tresca finite and non-negative.
    if !result.axial_stress_pa.is_finite() {
        return Err(PostprocessError::InvalidInput {
            field: "element_stresses",
            reason: format!(
                "element {element_id} axial stress must be finite, got {}",
                result.axial_stress_pa
            ),
        });
    }
    for (axis, principal) in result.principal_stresses_pa.iter().enumerate() {
        if !principal.is_finite() {
            return Err(PostprocessError::InvalidInput {
                field: "element_stresses",
                reason: format!(
                    "element {element_id} principal stress {axis} must be finite, \
                     got {principal}"
                ),
            });
        }
    }
    for (name, value) in [
        ("von Mises", result.von_mises_pa),
        ("Tresca", result.tresca_pa),
    ] {
        if !value.is_finite() || value < 0.0 {
            return Err(PostprocessError::InvalidInput {
                field: "element_stresses",
                reason: format!(
                    "element {element_id} {name} value must be finite and \
                     non-negative, got {value}"
                ),
            });
        }
    }
    Ok(ElementProbe {
        element_id,
        axial_stress_pa: result.axial_stress_pa,
        von_mises_pa: result.von_mises_pa,
        principal_stresses_pa: result.principal_stresses_pa,
        tresca_pa: result.tresca_pa,
    })
}

/// Deterministic CSV export containing nodal displacements `[m]` and element
/// stress invariants (`von_mises_pa`, `tresca_pa`, `axial_stress_pa`).
pub fn export_results_csv(
    mesh: &StructMesh,
    results: &StructResults,
) -> Result<String, PostprocessError> {
    validate_displacements(mesh, results)?;
    let mut out = String::from("record_type,id,x_or_vm_pa,y_or_tresca_pa,z_or_axial_pa\n");
    for (nid, u) in results.nodal_displacements_m.iter().enumerate() {
        out.push_str(&format!("node,{nid},{:.8e},{:.8e},{:.8e}\n", u[0], u[1], u[2]));
    }
    for e in &results.element_stresses {
        out.push_str(&format!(
            "element,{},{:.8e},{:.8e},{:.8e}\n",
            e.element_id, e.von_mises_pa, e.tresca_pa, e.axial_stress_pa
        ));
    }
    Ok(out)
}

/// Side-by-side structured comparison summary between two structural runs.
pub fn compare_results_summary(
    label_a: &str,
    a: &StructResults,
    label_b: &str,
    b: &StructResults,
) -> serde_json::Value {
    let pct = |va: f64, vb: f64| -> Option<f64> {
        if va.is_finite() && vb.is_finite() && va.abs() > 0.0 {
            Some((vb - va) / va.abs() * 100.0)
        } else {
            None
        }
    };
    serde_json::json!({
        "run_a": label_a,
        "run_b": label_b,
        "max_displacement_a_m": a.max_displacement_m,
        "max_displacement_b_m": b.max_displacement_m,
        "displacement_diff_percent": pct(a.max_displacement_m, b.max_displacement_m),
        "max_von_mises_a_pa": a.max_von_mises_pa,
        "max_von_mises_b_pa": b.max_von_mises_pa,
        "von_mises_diff_percent": pct(a.max_von_mises_pa, b.max_von_mises_pa),
        "node_count_a": a.nodal_displacements_m.len(),
        "node_count_b": b.nodal_displacements_m.len(),
        "element_count_a": a.element_stresses.len(),
        "element_count_b": b.element_stresses.len(),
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
                    centre_von_mises_pa: Some(100.0),
                    principal_stresses_pa: [100.0, 0.0, 0.0],
                    tresca_pa: 50.0,
                    voigt_stress_pa: [100.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                },
                ElementStressResult {
                    element_id: 11,
                    axial_strain: 0.0,
                    axial_stress_pa: 140.0,
                    von_mises_pa: 140.0,
                    centre_von_mises_pa: Some(140.0),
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

    #[test]
    fn deformation_and_node_probe_refuse_nonfinite_nodes_and_displacements() {
        let (mesh, mut results) = mesh_and_results();
        results.nodal_displacements_m[1] = [0.0, f64::NAN, 0.0];
        let err = apply_deformation_scale(&mesh, &results, DeformationScale::Real).unwrap_err();
        let msg = format!("{err}");
        assert!(msg.contains("displacement node 1 axis 1"), "{msg}");
        // Probing a different, clean node still refuses: the whole field is
        // validated, not just the probed row.
        let view = PostprocessView {
            averaging: AveragingPolicy::Elemental,
            averaging_note: String::new(),
            deformation: DeformationView {
                requested: DeformationScale::Real,
                applied_factor: 1.0,
                max_displacement_m: 0.0,
                scaled_max_displacement_m: 0.0,
                nodal_displacements_m: vec![],
                note: String::new(),
            },
            element_von_mises_pa: vec![],
            nodal_averaged_von_mises_pa: None,
            stress_bands: vec![],
        };
        let err = probe_node(&mesh, &results, &view, 0).unwrap_err();
        assert!(format!("{err}").contains("displacement node 1"), "{err}");

        let (mut mesh, results) = mesh_and_results();
        mesh.nodes[2] = [f64::INFINITY, 0.0, 0.0];
        let err = apply_deformation_scale(&mesh, &results, DeformationScale::Real).unwrap_err();
        let msg = format!("{err}");
        assert!(msg.contains("mesh node 2 axis 0"), "{msg}");

        // Finite components whose magnitude overflows.
        let (mesh, mut results) = mesh_and_results();
        results.nodal_displacements_m[0] = [1.5e308, 1.5e308, 0.0];
        let err = apply_deformation_scale(&mesh, &results, DeformationScale::Real).unwrap_err();
        let msg = format!("{err}");
        assert!(msg.contains("magnitude"), "{msg}");
        assert!(msg.contains("node 0"), "{msg}");

        // Scaling that overflows to infinity is refused, not displayed.
        let (mesh, mut results) = mesh_and_results();
        results.nodal_displacements_m[2] = [1.0e308, 0.0, 0.0];
        let err =
            apply_deformation_scale(&mesh, &results, DeformationScale::Scale { factor: 10.0 })
                .unwrap_err();
        let msg = format!("{err}");
        assert!(msg.contains("scaled"), "{msg}");
        assert!(msg.contains("node 2"), "{msg}");
    }

    #[test]
    fn element_binding_is_exact_under_both_policies() {
        for policy in [AveragingPolicy::Elemental, AveragingPolicy::NodalAveraged] {
            // Duplicate mesh element id.
            let (mut mesh, results) = mesh_and_results();
            mesh.elements[1].id = 10;
            let err =
                build_postprocess_view(&mesh, &results, DeformationScale::Real, policy, vec![])
                    .unwrap_err();
            let msg = format!("{err}");
            assert!(
                msg.contains("duplicate") && msg.contains("10"),
                "{policy:?}: {msg}"
            );

            // Duplicate result element id.
            let (mesh, mut results) = mesh_and_results();
            results.element_stresses[1].element_id = 10;
            let err =
                build_postprocess_view(&mesh, &results, DeformationScale::Real, policy, vec![])
                    .unwrap_err();
            let msg = format!("{err}");
            assert!(
                msg.contains("duplicate") && msg.contains("10"),
                "{policy:?}: {msg}"
            );

            // Unknown result id (no such mesh element).
            let (mesh, mut results) = mesh_and_results();
            results.element_stresses[1].element_id = 99;
            let err =
                build_postprocess_view(&mesh, &results, DeformationScale::Real, policy, vec![])
                    .unwrap_err();
            let msg = format!("{err}");
            assert!(
                msg.contains("unknown") && msg.contains("99"),
                "{policy:?}: {msg}"
            );

            // Missing result for a mesh element (partial results refused).
            let (mesh, mut results) = mesh_and_results();
            results.element_stresses.pop();
            let err =
                build_postprocess_view(&mesh, &results, DeformationScale::Real, policy, vec![])
                    .unwrap_err();
            let msg = format!("{err}");
            assert!(
                msg.contains("missing") && msg.contains("11"),
                "{policy:?}: {msg}"
            );

            // Out-of-range node reference.
            let (mut mesh, results) = mesh_and_results();
            mesh.elements[1].nodes = vec![1, 99];
            let err =
                build_postprocess_view(&mesh, &results, DeformationScale::Real, policy, vec![])
                    .unwrap_err();
            let msg = format!("{err}");
            assert!(
                msg.contains("out-of-range") && msg.contains("99") && msg.contains("11"),
                "{policy:?}: {msg}"
            );

            // Repeated node inside one element.
            let (mut mesh, results) = mesh_and_results();
            mesh.elements[0].nodes = vec![0, 0];
            let err =
                build_postprocess_view(&mesh, &results, DeformationScale::Real, policy, vec![])
                    .unwrap_err();
            let msg = format!("{err}");
            assert!(
                msg.contains("repeated") && msg.contains("10"),
                "{policy:?}: {msg}"
            );
        }
    }

    #[test]
    fn shuffled_results_and_isolated_node_are_accepted() {
        let (mut mesh, mut results) = mesh_and_results();
        // Isolated node touched by no element.
        mesh.nodes.push([3.0, 0.0, 0.0]);
        results.nodal_displacements_m.push([0.0, 0.0, 0.0]);
        // Result order shuffled against mesh order: binding is by id.
        results.element_stresses.reverse();
        let view = build_postprocess_view(
            &mesh,
            &results,
            DeformationScale::Real,
            AveragingPolicy::NodalAveraged,
            vec![],
        )
        .unwrap();
        let nodal = view.nodal_averaged_von_mises_pa.as_ref().unwrap();
        assert_eq!(nodal, &vec![Some(100.0), Some(120.0), Some(140.0), None]);
        let probe = probe_node(&mesh, &results, &view, 3).unwrap();
        assert_eq!(probe.displacement_magnitude_m, 0.0);
        assert_eq!(probe.nodal_averaged_von_mises_pa, None);
        // Elemental policy accepts the same shuffled/isolated input.
        build_postprocess_view(
            &mesh,
            &results,
            DeformationScale::Real,
            AveragingPolicy::Elemental,
            vec![],
        )
        .unwrap();
    }

    #[test]
    fn nonfinite_nodal_average_is_refused() {
        let (mesh, mut results) = mesh_and_results();
        for e in &mut results.element_stresses {
            e.von_mises_pa = 1.7e308;
        }
        // Each value is finite, but the shared node's sum overflows.
        let err = build_postprocess_view(
            &mesh,
            &results,
            DeformationScale::Real,
            AveragingPolicy::NodalAveraged,
            vec![],
        )
        .unwrap_err();
        let msg = format!("{err}");
        assert!(msg.contains("average") && msg.contains("node 1"), "{msg}");
        // Elemental view carries the finite values without averaging.
        build_postprocess_view(
            &mesh,
            &results,
            DeformationScale::Real,
            AveragingPolicy::Elemental,
            vec![],
        )
        .unwrap();
    }

    #[test]
    fn node_probe_refuses_mismatched_or_invalid_averaged_view() {
        let (mesh, results) = mesh_and_results();
        let mut view = build_postprocess_view(
            &mesh,
            &results,
            DeformationScale::Real,
            AveragingPolicy::NodalAveraged,
            vec![],
        )
        .unwrap();
        view.nodal_averaged_von_mises_pa.as_mut().unwrap().pop();
        let err = probe_node(&mesh, &results, &view, 0).unwrap_err();
        assert!(format!("{err}").contains("nodal_averaged"), "{err}");

        for bad in [f64::NAN, -1.0] {
            let mut view = build_postprocess_view(
                &mesh,
                &results,
                DeformationScale::Real,
                AveragingPolicy::NodalAveraged,
                vec![],
            )
            .unwrap();
            view.nodal_averaged_von_mises_pa.as_mut().unwrap()[1] = Some(bad);
            let err = probe_node(&mesh, &results, &view, 0).unwrap_err();
            let msg = format!("{err}");
            assert!(
                msg.contains("nodal_averaged") && msg.contains("node 1"),
                "{msg}"
            );
        }
    }

    #[test]
    fn element_probe_refuses_duplicates_and_invalid_values() {
        let (_, mut results) = mesh_and_results();
        let dup = results.element_stresses[1].clone();
        results.element_stresses.push(dup);
        let err = probe_element(&results, 11).unwrap_err();
        let msg = format!("{err}");
        assert!(msg.contains("duplicate") && msg.contains("11"), "{msg}");

        type Mutate = Box<dyn Fn(&mut ElementStressResult)>;
        let cases: Vec<Mutate> = vec![
            Box::new(|e| e.axial_stress_pa = f64::NAN),
            Box::new(|e| e.principal_stresses_pa[1] = f64::INFINITY),
            Box::new(|e| e.von_mises_pa = f64::NAN),
            Box::new(|e| e.von_mises_pa = -1.0),
            Box::new(|e| e.tresca_pa = f64::INFINITY),
            Box::new(|e| e.tresca_pa = -1.0),
        ];
        for mutate in cases {
            let (_, mut results) = mesh_and_results();
            mutate(&mut results.element_stresses[1]);
            let err = probe_element(&results, 11).unwrap_err();
            assert!(format!("{err}").contains("11"), "{err}");
        }
    }

    #[test]
    fn csv_export_and_results_comparison_are_deterministic() {
        let (mesh, results) = mesh_and_results();
        let csv = export_results_csv(&mesh, &results).expect("csv export");
        assert!(csv.starts_with("record_type,id,x_or_vm_pa,y_or_tresca_pa,z_or_axial_pa\n"));
        assert!(csv.contains("node,0,"));
        assert!(csv.contains("element,11,"));

        let mut b = results.clone();
        b.max_displacement_m *= 1.10;
        b.max_von_mises_pa *= 0.95;
        let cmp = compare_results_summary("run_a", &results, "run_b", &b);
        assert_eq!(cmp["run_a"], "run_a");
        assert_eq!(cmp["run_b"], "run_b");
        let disp_pct = cmp["displacement_diff_percent"].as_f64().unwrap();
        assert!((disp_pct - 10.0).abs() < 1e-9, "got {disp_pct}");
        let vm_pct = cmp["von_mises_diff_percent"].as_f64().unwrap();
        assert!((vm_pct - (-5.0)).abs() < 1e-9, "got {vm_pct}");
    }
}
