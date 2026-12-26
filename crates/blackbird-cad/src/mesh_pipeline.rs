// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics). All Rights Reserved.
// Use of this file is governed by the Project Blackbird License Agreement in LICENSE.txt
// (https://github.com/Vayu-Dynamics/Blackbird), unless a separate written license from
// Kalpajit Bepary or Vayu Dynamics governs your use.

//! Milestone 4: CAD-to-mesh pipeline policy, persistent CAD-to-mesh identity,
//! mesh quality metrics, Gmsh command planning/execution and simulation-entity
//! resolution.
//!
//! This module is additive. It does not change `mesh generate/info/validate`
//! or `blackbird-structures::mesh`. It provides the policy, identity and
//! quality layer that a simulation setup can carry from a CAD document to a
//! solver mesh.
//!
//! ## Supported element matrix
//!
//! Only the six element kinds with structural formulations in this workspace
//! are accepted (`Bar2`, `Beam2`, `Tri3`, `Quad4`, `Tet4`, `Hex8`). Higher-order
//! and other topologies (`Tet10`, `Hex20`, `Wedge6`, `Pyramid5`) are refused
//! by name instead of being written into a mesh the solver cannot consume.
//!
//! ## Gmsh
//!
//! Gmsh is an external GPL process, never linked. The planner emits the exact
//! argv it would run; execution fails with an actionable error when `gmsh` is
//! absent. Local size refinements cannot be expressed in this one-command
//! STEP-to-MSH slice, so a policy carrying them is refused by name rather than
//! silently dropping them.

use std::collections::BTreeSet;
use std::path::Path;
use std::process::Command;

use serde::{Deserialize, Serialize};
use thiserror::Error;

pub const MESH_IDENTITY_SCHEMA_VERSION: &str = "bb-mesh-identity/1";
pub const GMSH_PINNED_VERSION: &str = "4.12.1";

#[derive(Debug, Error)]
pub enum MeshPipelineError {
    #[error("mesh element '{element}' is not supported: {reason}")]
    UnsupportedElement { element: String, reason: String },
    #[error("mesh policy field '{field}' is invalid: {reason}")]
    InvalidPolicy { field: &'static str, reason: String },
    #[error("mesh policy is not supported in this slice: {0}")]
    UnsupportedPolicy(String),
    #[error("mesh quality input for element {element} is invalid: {reason}")]
    InvalidQualityInput { element: usize, reason: String },
    #[error("mesh identity schema_version '{found}' is not supported (expected '{expected}')")]
    UnsupportedIdentitySchema { found: String, expected: String },
    #[error("mesh identity JSON error: {0}")]
    Json(#[from] serde_json::Error),
    #[error("external tool '{program}' is unavailable: {reason}. {hint}")]
    ToolUnavailable {
        program: String,
        reason: String,
        hint: String,
    },
    #[error("'{program}' exited with status {code}: {stderr}")]
    ExternalFailed {
        program: String,
        code: i32,
        stderr: String,
    },
    #[error("I/O error on mesh path '{path}': {source}")]
    Io {
        path: String,
        #[source]
        source: std::io::Error,
    },
}

/// Element topologies considered by the mesh policy.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq, Hash)]
#[serde(rename_all = "snake_case")]
pub enum MeshElementType {
    Bar2,
    Beam2,
    Tri3,
    Quad4,
    Tet4,
    Hex8,
    Tet10,
    Hex20,
    Wedge6,
    Pyramid5,
}

impl MeshElementType {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Bar2 => "Bar2",
            Self::Beam2 => "Beam2",
            Self::Tri3 => "Tri3",
            Self::Quad4 => "Quad4",
            Self::Tet4 => "Tet4",
            Self::Hex8 => "Hex8",
            Self::Tet10 => "Tet10",
            Self::Hex20 => "Hex20",
            Self::Wedge6 => "Wedge6",
            Self::Pyramid5 => "Pyramid5",
        }
    }

    pub fn node_count(self) -> usize {
        match self {
            Self::Bar2 | Self::Beam2 => 2,
            Self::Tri3 => 3,
            Self::Quad4 | Self::Tet4 => 4,
            Self::Hex8 => 8,
            Self::Tet10 => 10,
            Self::Hex20 => 20,
            Self::Wedge6 => 6,
            Self::Pyramid5 => 5,
        }
    }

    pub fn is_supported(self) -> bool {
        matches!(
            self,
            Self::Bar2 | Self::Beam2 | Self::Tri3 | Self::Quad4 | Self::Tet4 | Self::Hex8
        )
    }

    pub fn unsupported_reason(self) -> Option<&'static str> {
        match self {
            Self::Bar2 | Self::Beam2 | Self::Tri3 | Self::Quad4 | Self::Tet4 | Self::Hex8 => None,
            Self::Tet10 => Some(
                "no Tet10 structural formulation exists in blackbird-structures; use Tet4 with refinement",
            ),
            Self::Hex20 => Some(
                "no Hex20 structural formulation exists in blackbird-structures; use Hex8 with refinement",
            ),
            Self::Wedge6 => Some("no Wedge6 structural formulation exists in blackbird-structures"),
            Self::Pyramid5 => {
                Some("no Pyramid5 structural formulation exists in blackbird-structures")
            }
        }
    }
}

/// One row of the element support matrix.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct ElementSupportRow {
    pub element: MeshElementType,
    pub supported: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reason: Option<String>,
}

/// The complete support matrix. Every element appears exactly once.
pub fn element_support_matrix() -> Vec<ElementSupportRow> {
    [
        MeshElementType::Bar2,
        MeshElementType::Beam2,
        MeshElementType::Tri3,
        MeshElementType::Quad4,
        MeshElementType::Tet4,
        MeshElementType::Hex8,
        MeshElementType::Tet10,
        MeshElementType::Hex20,
        MeshElementType::Wedge6,
        MeshElementType::Pyramid5,
    ]
    .into_iter()
    .map(|element| ElementSupportRow {
        element,
        supported: element.is_supported(),
        reason: element.unsupported_reason().map(str::to_string),
    })
    .collect()
}

/// Refuses an unsupported element with the element name and reason.
pub fn ensure_element_supported(element: MeshElementType) -> Result<(), MeshPipelineError> {
    match element.unsupported_reason() {
        Some(reason) => Err(MeshPipelineError::UnsupportedElement {
            element: element.as_str().into(),
            reason: reason.into(),
        }),
        None => Ok(()),
    }
}

/// A local size refinement on a named selection or face id.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct LocalRefinement {
    pub target_name: String,
    pub size_m: f64,
}

/// Mesh policy carried from CAD/model setup to the mesher.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct MeshPolicy {
    pub element_family: MeshElementType,
    pub global_size_m: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_size_m: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_size_m: Option<f64>,
    /// Polynomial order. Only first-order supported families are implemented.
    #[serde(default = "default_order")]
    pub order: u8,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub local_refinements: Vec<LocalRefinement>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub curvature_angle_deg: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub growth_rate: Option<f64>,
}

fn default_order() -> u8 {
    1
}

impl MeshPolicy {
    pub fn new(element_family: MeshElementType, global_size_m: f64) -> Self {
        Self {
            element_family,
            global_size_m,
            min_size_m: None,
            max_size_m: None,
            order: 1,
            local_refinements: Vec::new(),
            curvature_angle_deg: None,
            growth_rate: None,
        }
    }

    pub fn validate(&self) -> Result<(), MeshPipelineError> {
        ensure_element_supported(self.element_family)?;
        if self.order != 1 {
            return Err(MeshPipelineError::UnsupportedPolicy(format!(
                "order {} requested for {}; first-order elements are the only ones with structural formulations",
                self.order,
                self.element_family.as_str()
            )));
        }
        let positive = |field: &'static str, value: f64| -> Result<(), MeshPipelineError> {
            if !value.is_finite() || value <= 0.0 {
                Err(MeshPipelineError::InvalidPolicy {
                    field,
                    reason: format!("must be finite and positive, got {value}"),
                })
            } else {
                Ok(())
            }
        };
        positive("global_size_m", self.global_size_m)?;
        if let Some(v) = self.min_size_m {
            positive("min_size_m", v)?;
        }
        if let Some(v) = self.max_size_m {
            positive("max_size_m", v)?;
        }
        if let (Some(lo), Some(hi)) = (self.min_size_m, self.max_size_m) {
            if lo > hi {
                return Err(MeshPipelineError::InvalidPolicy {
                    field: "min_size_m",
                    reason: format!("min {lo} exceeds max {hi}"),
                });
            }
        }
        if let Some(angle) = self.curvature_angle_deg {
            if !angle.is_finite() || angle <= 0.0 || angle >= 180.0 {
                return Err(MeshPipelineError::InvalidPolicy {
                    field: "curvature_angle_deg",
                    reason: format!("must be finite in (0, 180), got {angle}"),
                });
            }
        }
        if let Some(rate) = self.growth_rate {
            if !rate.is_finite() || rate <= 0.0 {
                return Err(MeshPipelineError::InvalidPolicy {
                    field: "growth_rate",
                    reason: format!("must be finite and positive, got {rate}"),
                });
            }
        }
        for (i, refinement) in self.local_refinements.iter().enumerate() {
            if refinement.target_name.trim().is_empty() {
                return Err(MeshPipelineError::InvalidPolicy {
                    field: "local_refinements.target_name",
                    reason: format!("entry {i} has an empty target name"),
                });
            }
            if !refinement.size_m.is_finite() || refinement.size_m <= 0.0 {
                return Err(MeshPipelineError::InvalidPolicy {
                    field: "local_refinements.size_m",
                    reason: format!(
                        "entry {i} ('{}') must be finite and positive, got {}",
                        refinement.target_name, refinement.size_m
                    ),
                });
            }
        }
        Ok(())
    }
}

/// A persistent CAD face record anchored by geometry, not by a raw kernel index.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct CadFaceRecord {
    pub face_id: String,
    pub part_id: String,
    /// Kernel-local face index when a kernel reports one; never a persistent ID.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub kernel_face_index: Option<usize>,
    pub area_m2: f64,
    pub centroid_m: [f64; 3],
    pub normal: [f64; 3],
}

impl CadFaceRecord {
    fn validate(&self) -> Result<(), String> {
        if self.face_id.trim().is_empty() {
            return Err("face_id must not be empty".into());
        }
        if self.part_id.trim().is_empty() {
            return Err(format!("face '{}' has an empty part_id", self.face_id));
        }
        if !self.area_m2.is_finite() || self.area_m2 <= 0.0 {
            return Err(format!(
                "face '{}' area_m2 must be finite and positive, got {}",
                self.face_id, self.area_m2
            ));
        }
        if !self.centroid_m.iter().all(|v| v.is_finite())
            || !self.normal.iter().all(|v| v.is_finite())
        {
            return Err(format!(
                "face '{}' has a non-finite centroid or normal",
                self.face_id
            ));
        }
        Ok(())
    }
}

/// A mesh boundary face (surface triangle/quad) tagged with its CAD face id.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct BoundaryFaceTag {
    pub mesh_entity_id: usize,
    pub face_id: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub part_id: Option<String>,
}

/// A mesh node tagged with the CAD edge or part it came from.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct NodeTag {
    pub node_id: usize,
    pub cad_entity_id: String,
}

/// Persistent CAD-to-mesh identity payload. Round-trips as versioned JSON.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct MeshIdentity {
    pub schema_version: String,
    #[serde(default)]
    pub cad_faces: Vec<CadFaceRecord>,
    #[serde(default)]
    pub boundary_faces: Vec<BoundaryFaceTag>,
    #[serde(default)]
    pub nodes: Vec<NodeTag>,
}

impl Default for MeshIdentity {
    fn default() -> Self {
        Self {
            schema_version: MESH_IDENTITY_SCHEMA_VERSION.into(),
            cad_faces: Vec::new(),
            boundary_faces: Vec::new(),
            nodes: Vec::new(),
        }
    }
}

impl MeshIdentity {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn validate(&self) -> Result<(), MeshPipelineError> {
        if self.schema_version != MESH_IDENTITY_SCHEMA_VERSION {
            return Err(MeshPipelineError::UnsupportedIdentitySchema {
                found: self.schema_version.clone(),
                expected: MESH_IDENTITY_SCHEMA_VERSION.into(),
            });
        }
        let mut face_ids = BTreeSet::new();
        for face in &self.cad_faces {
            face.validate()
                .map_err(|reason| MeshPipelineError::InvalidPolicy {
                    field: "cad_faces",
                    reason,
                })?;
            if !face_ids.insert(face.face_id.as_str()) {
                return Err(MeshPipelineError::InvalidPolicy {
                    field: "cad_faces",
                    reason: format!("duplicate CAD face id '{}'", face.face_id),
                });
            }
        }
        let mut boundary_entities = BTreeSet::new();
        for tag in &self.boundary_faces {
            if !face_ids.contains(tag.face_id.as_str()) {
                return Err(MeshPipelineError::InvalidPolicy {
                    field: "boundary_faces",
                    reason: format!(
                        "mesh entity {} references unknown CAD face '{}'",
                        tag.mesh_entity_id, tag.face_id
                    ),
                });
            }
            if !boundary_entities.insert(tag.mesh_entity_id) {
                return Err(MeshPipelineError::InvalidPolicy {
                    field: "boundary_faces",
                    reason: format!(
                        "mesh entity {} is tagged more than once",
                        tag.mesh_entity_id
                    ),
                });
            }
            if let Some(part_id) = &tag.part_id {
                let face_part = self
                    .cad_faces
                    .iter()
                    .find(|f| f.face_id == tag.face_id)
                    .map(|f| f.part_id.as_str());
                if face_part != Some(part_id.as_str()) {
                    return Err(MeshPipelineError::InvalidPolicy {
                        field: "boundary_faces.part_id",
                        reason: format!(
                            "mesh entity {} names part '{part_id}' but CAD face '{}' belongs to {:?}",
                            tag.mesh_entity_id,
                            tag.face_id,
                            face_part
                        ),
                    });
                }
            }
        }
        let mut tagged_nodes = BTreeSet::new();
        for tag in &self.nodes {
            if tag.cad_entity_id.trim().is_empty() {
                return Err(MeshPipelineError::InvalidPolicy {
                    field: "nodes.cad_entity_id",
                    reason: format!("node {} has an empty CAD entity id", tag.node_id),
                });
            }
            if !tagged_nodes.insert(tag.node_id) {
                return Err(MeshPipelineError::InvalidPolicy {
                    field: "nodes",
                    reason: format!("node {} is tagged more than once", tag.node_id),
                });
            }
        }
        Ok(())
    }

    pub fn to_json_pretty(&self) -> Result<String, MeshPipelineError> {
        self.validate()?;
        Ok(serde_json::to_string_pretty(self)?)
    }

    pub fn from_json_str(raw: &str) -> Result<Self, MeshPipelineError> {
        let identity: Self = serde_json::from_str(raw)?;
        identity.validate()?;
        Ok(identity)
    }

    /// Resolve a mesh entity id to its persistent CAD face id.
    pub fn face_id_for_mesh_entity(&self, mesh_entity_id: usize) -> Option<&str> {
        self.boundary_faces
            .iter()
            .find(|t| t.mesh_entity_id == mesh_entity_id)
            .map(|t| t.face_id.as_str())
    }

    /// Resolve a CAD face id to the mesh entities that came from it.
    pub fn mesh_entities_for_face(&self, face_id: &str) -> Vec<usize> {
        self.boundary_faces
            .iter()
            .filter(|t| t.face_id == face_id)
            .map(|t| t.mesh_entity_id)
            .collect()
    }
}

/// Quality thresholds. Formulas are documented on each geometry helper below.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct MeshQualityThresholds {
    pub max_aspect_ratio: f64,
    pub min_scaled_jacobian: f64,
    pub max_skewness: f64,
}

impl Default for MeshQualityThresholds {
    fn default() -> Self {
        Self {
            max_aspect_ratio: 5.0,
            min_scaled_jacobian: 0.2,
            max_skewness: 0.85,
        }
    }
}

impl MeshQualityThresholds {
    pub fn validate(&self) -> Result<(), MeshPipelineError> {
        for (field, value) in [
            ("max_aspect_ratio", self.max_aspect_ratio),
            ("max_skewness", self.max_skewness),
        ] {
            if !value.is_finite() || value <= 0.0 {
                return Err(MeshPipelineError::InvalidPolicy {
                    field,
                    reason: format!("must be finite and positive, got {value}"),
                });
            }
        }
        if !self.min_scaled_jacobian.is_finite() || self.min_scaled_jacobian <= 0.0 {
            return Err(MeshPipelineError::InvalidPolicy {
                field: "min_scaled_jacobian",
                reason: format!(
                    "must be finite and positive, got {}",
                    self.min_scaled_jacobian
                ),
            });
        }
        Ok(())
    }
}

/// One element handed to the quality checker. Nodes are ordered per element kind.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct QualityElementInput {
    pub id: usize,
    pub kind: MeshElementType,
    pub points: Vec<[f64; 3]>,
}

/// Per-element metrics. Absent metrics are `None`, never filled with a fake 0.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ElementQuality {
    pub element_id: usize,
    pub kind: MeshElementType,
    /// Volume (m^3) for solid elements, area (m^2) for surface elements, length
    /// (m) for bar/beam elements.
    pub measure: f64,
    pub aspect_ratio: Option<f64>,
    pub scaled_jacobian: Option<f64>,
    pub skewness: Option<f64>,
    pub violations: Vec<String>,
    pub passed: bool,
}

/// Aggregate quality report.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct MeshQualityReport {
    pub elements_checked: usize,
    pub violations: usize,
    pub passed: bool,
    pub min_scaled_jacobian: Option<f64>,
    pub max_aspect_ratio: Option<f64>,
    pub max_skewness: Option<f64>,
    pub thresholds: MeshQualityThresholds,
    pub elements: Vec<ElementQuality>,
    pub formulas: Vec<String>,
}

fn validate_points(
    element: usize,
    kind: MeshElementType,
    points: &[[f64; 3]],
) -> Result<(), MeshPipelineError> {
    if points.len() != kind.node_count() {
        return Err(MeshPipelineError::InvalidQualityInput {
            element,
            reason: format!(
                "{} expects {} nodes, got {}",
                kind.as_str(),
                kind.node_count(),
                points.len()
            ),
        });
    }
    for (i, p) in points.iter().enumerate() {
        if !p.iter().all(|v| v.is_finite()) {
            return Err(MeshPipelineError::InvalidQualityInput {
                element,
                reason: format!("node {i} has non-finite coordinates"),
            });
        }
    }
    Ok(())
}

fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    let d = [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt()
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn norm(a: [f64; 3]) -> f64 {
    dot(a, a).sqrt()
}

/// Signed volume of a tetrahedron `det(p1-p0, p2-p0, p3-p0) / 6`.
pub fn tet4_signed_volume(p: &[[f64; 3]; 4]) -> f64 {
    let a = sub(p[1], p[0]);
    let b = sub(p[2], p[0]);
    let c = sub(p[3], p[0]);
    dot(a, cross(b, c)) / 6.0
}

/// Tet4 volume and aspect ratio.
///
/// * `measure` = signed volume, `det/6`; non-positive is an inverted/degenerate violation.
/// * `aspect_ratio` = longest edge / `(6 * V * sqrt(2))^(1/3)`, so a regular
///   tetrahedron has aspect ratio 1.
/// * `scaled_jacobian` = `6 * sqrt(2) * V / (longest edge)^3` (regular tet = 1).
pub fn tet4_quality(
    id: usize,
    points: &[[f64; 3]],
    thresholds: &MeshQualityThresholds,
) -> Result<ElementQuality, MeshPipelineError> {
    validate_points(id, MeshElementType::Tet4, points)?;
    let p: [[f64; 3]; 4] = [points[0], points[1], points[2], points[3]];
    let volume = tet4_signed_volume(&p);
    let edges = [(0, 1), (0, 2), (0, 3), (1, 2), (1, 3), (2, 3)];
    let longest = edges
        .iter()
        .map(|&(a, b)| distance(p[a], p[b]))
        .fold(0.0_f64, f64::max);
    let mut violations = Vec::new();
    if !volume.is_finite() || volume <= 0.0 {
        violations.push(format!("non-positive signed volume {volume:.3e} m^3"));
        return Ok(ElementQuality {
            element_id: id,
            kind: MeshElementType::Tet4,
            measure: volume,
            aspect_ratio: None,
            scaled_jacobian: None,
            skewness: None,
            violations,
            passed: false,
        });
    }
    let aspect = if longest > 0.0 {
        longest / (6.0 * volume * std::f64::consts::SQRT_2).cbrt()
    } else {
        f64::INFINITY
    };
    let scaled_jac = if longest > 0.0 {
        6.0 * std::f64::consts::SQRT_2 * volume / longest.powi(3)
    } else {
        0.0
    };
    if aspect > thresholds.max_aspect_ratio {
        violations.push(format!(
            "aspect ratio {aspect:.3} exceeds {}",
            thresholds.max_aspect_ratio
        ));
    }
    if scaled_jac < thresholds.min_scaled_jacobian {
        violations.push(format!(
            "scaled jacobian {scaled_jac:.3} below {}",
            thresholds.min_scaled_jacobian
        ));
    }
    Ok(ElementQuality {
        element_id: id,
        kind: MeshElementType::Tet4,
        measure: volume,
        aspect_ratio: Some(aspect),
        scaled_jacobian: Some(scaled_jac),
        skewness: None,
        passed: violations.is_empty(),
        violations,
    })
}

/// Tri3 area, aspect ratio and skewness.
///
/// * `measure` = unsigned area `|cross(b-a, c-a)| / 2` (zero area is a violation).
/// * `aspect_ratio` = longest edge / shortest edge.
/// * `skewness` = `max((max_angle - 60)/120, (60 - min_angle)/60)` in [0, 1].
pub fn tri3_quality(
    id: usize,
    points: &[[f64; 3]],
    thresholds: &MeshQualityThresholds,
) -> Result<ElementQuality, MeshPipelineError> {
    validate_points(id, MeshElementType::Tri3, points)?;
    let p = [points[0], points[1], points[2]];
    let area = 0.5 * norm(cross(sub(p[1], p[0]), sub(p[2], p[0])));
    let mut violations = Vec::new();
    if !area.is_finite() || area <= 0.0 {
        violations.push(format!("zero triangle area ({area:.3e} m^2)"));
        return Ok(ElementQuality {
            element_id: id,
            kind: MeshElementType::Tri3,
            measure: area,
            aspect_ratio: None,
            scaled_jacobian: None,
            skewness: None,
            violations,
            passed: false,
        });
    }
    let edges = [
        distance(p[0], p[1]),
        distance(p[1], p[2]),
        distance(p[2], p[0]),
    ];
    let longest = edges.iter().copied().fold(0.0_f64, f64::max);
    let shortest = edges.iter().copied().fold(f64::INFINITY, f64::min);
    let aspect = if shortest > 0.0 {
        longest / shortest
    } else {
        f64::INFINITY
    };
    let angle_at = |vertex: usize, a: usize, b: usize| -> f64 {
        let va = sub(p[a], p[vertex]);
        let vb = sub(p[b], p[vertex]);
        let denom = norm(va) * norm(vb);
        if denom <= 0.0 {
            0.0
        } else {
            (dot(va, vb) / denom).clamp(-1.0, 1.0).acos().to_degrees()
        }
    };
    let angles = [angle_at(0, 1, 2), angle_at(1, 2, 0), angle_at(2, 0, 1)];
    let max_angle = angles.iter().copied().fold(0.0_f64, f64::max);
    let min_angle = angles.iter().copied().fold(f64::INFINITY, f64::min);
    let skewness = ((max_angle - 60.0) / 120.0).max((60.0 - min_angle) / 60.0);
    if aspect > thresholds.max_aspect_ratio {
        violations.push(format!(
            "aspect ratio {aspect:.3} exceeds {}",
            thresholds.max_aspect_ratio
        ));
    }
    if skewness > thresholds.max_skewness {
        violations.push(format!(
            "skewness {skewness:.3} exceeds {}",
            thresholds.max_skewness
        ));
    }
    Ok(ElementQuality {
        element_id: id,
        kind: MeshElementType::Tri3,
        measure: area,
        aspect_ratio: Some(aspect),
        scaled_jacobian: None,
        skewness: Some(skewness),
        passed: violations.is_empty(),
        violations,
    })
}

/// Quad4 area, edge-ratio aspect and 90-degree skewness.
///
/// * `measure` = sum of the two triangle areas.
/// * `aspect_ratio` = longest of the four edges / shortest.
/// * `skewness` = max |interior corner angle - 90| / 90.
pub fn quad4_quality(
    id: usize,
    points: &[[f64; 3]],
    thresholds: &MeshQualityThresholds,
) -> Result<ElementQuality, MeshPipelineError> {
    validate_points(id, MeshElementType::Quad4, points)?;
    let p = [points[0], points[1], points[2], points[3]];
    let area = 0.5
        * (norm(cross(sub(p[1], p[0]), sub(p[2], p[0])))
            + norm(cross(sub(p[2], p[0]), sub(p[3], p[0]))));
    let mut violations = Vec::new();
    if !area.is_finite() || area <= 0.0 {
        violations.push(format!("zero quad area ({area:.3e} m^2)"));
        return Ok(ElementQuality {
            element_id: id,
            kind: MeshElementType::Quad4,
            measure: area,
            aspect_ratio: None,
            scaled_jacobian: None,
            skewness: None,
            violations,
            passed: false,
        });
    }
    let edges = [
        distance(p[0], p[1]),
        distance(p[1], p[2]),
        distance(p[2], p[3]),
        distance(p[3], p[0]),
    ];
    let longest = edges.iter().copied().fold(0.0_f64, f64::max);
    let shortest = edges.iter().copied().fold(f64::INFINITY, f64::min);
    let aspect = if shortest > 0.0 {
        longest / shortest
    } else {
        f64::INFINITY
    };
    let mut max_skew = 0.0_f64;
    for i in 0..4 {
        let prev = (i + 3) % 4;
        let next = (i + 1) % 4;
        let va = sub(p[prev], p[i]);
        let vb = sub(p[next], p[i]);
        let denom = norm(va) * norm(vb);
        let angle = if denom <= 0.0 {
            0.0
        } else {
            (dot(va, vb) / denom).clamp(-1.0, 1.0).acos().to_degrees()
        };
        max_skew = max_skew.max((angle - 90.0).abs() / 90.0);
    }
    if aspect > thresholds.max_aspect_ratio {
        violations.push(format!(
            "aspect ratio {aspect:.3} exceeds {}",
            thresholds.max_aspect_ratio
        ));
    }
    if max_skew > thresholds.max_skewness {
        violations.push(format!(
            "skewness {max_skew:.3} exceeds {}",
            thresholds.max_skewness
        ));
    }
    Ok(ElementQuality {
        element_id: id,
        kind: MeshElementType::Quad4,
        measure: area,
        aspect_ratio: Some(aspect),
        scaled_jacobian: None,
        skewness: Some(max_skew),
        passed: violations.is_empty(),
        violations,
    })
}

/// Hex8 volume, edge-ratio aspect and minimum corner scaled Jacobian.
///
/// Volume is the signed sum of six tetrahedra from the element centroid to the
/// six faces (trilinear hexahedron decomposed at its centroid). The scaled
/// Jacobian is evaluated at all eight corners from the trilinear shape
/// derivatives and is the minimum over corners; 1 is an undistorted cube.
pub fn hex8_quality(
    id: usize,
    points: &[[f64; 3]],
    thresholds: &MeshQualityThresholds,
) -> Result<ElementQuality, MeshPipelineError> {
    validate_points(id, MeshElementType::Hex8, points)?;
    let p = [
        points[0], points[1], points[2], points[3], points[4], points[5], points[6], points[7],
    ];
    let natural = [
        [-1.0, -1.0, -1.0],
        [1.0, -1.0, -1.0],
        [1.0, 1.0, -1.0],
        [-1.0, 1.0, -1.0],
        [-1.0, -1.0, 1.0],
        [1.0, -1.0, 1.0],
        [1.0, 1.0, 1.0],
        [-1.0, 1.0, 1.0],
    ];
    let mut centre = [0.0_f64; 3];
    for q in p {
        for axis in 0..3 {
            centre[axis] += q[axis] / 8.0;
        }
    }
    // Outward-wound faces for the standard hex ordering; each quad is split
    // into two triangles and summed as tetrahedra from the centroid.
    let face_quads = [
        [0, 3, 2, 1],
        [4, 5, 6, 7],
        [0, 1, 5, 4],
        [1, 2, 6, 5],
        [2, 3, 7, 6],
        [3, 0, 4, 7],
    ];
    let mut volume = 0.0_f64;
    for q in face_quads {
        for tri in [[q[0], q[1], q[2]], [q[0], q[2], q[3]]] {
            let a = sub(p[tri[0]], centre);
            let b = sub(p[tri[1]], centre);
            let c = sub(p[tri[2]], centre);
            volume += dot(a, cross(b, c)) / 6.0;
        }
    }
    let mut violations = Vec::new();
    if !volume.is_finite() || volume <= 0.0 {
        violations.push(format!("non-positive signed volume {volume:.3e} m^3"));
        return Ok(ElementQuality {
            element_id: id,
            kind: MeshElementType::Hex8,
            measure: volume,
            aspect_ratio: None,
            scaled_jacobian: None,
            skewness: None,
            violations,
            passed: false,
        });
    }
    let edges = [
        (0, 1),
        (1, 2),
        (2, 3),
        (3, 0),
        (4, 5),
        (5, 6),
        (6, 7),
        (7, 4),
        (0, 4),
        (1, 5),
        (2, 6),
        (3, 7),
    ];
    let longest = edges
        .iter()
        .map(|&(a, b)| distance(p[a], p[b]))
        .fold(0.0_f64, f64::max);
    let shortest = edges
        .iter()
        .map(|&(a, b)| distance(p[a], p[b]))
        .fold(f64::INFINITY, f64::min);
    let aspect = if shortest > 0.0 {
        longest / shortest
    } else {
        f64::INFINITY
    };
    let mut min_scaled = f64::INFINITY;
    for (corner, signs) in natural.iter().enumerate() {
        let (xi, eta, zeta) = (signs[0], signs[1], signs[2]);
        let mut col0 = [0.0_f64; 3];
        let mut col1 = [0.0_f64; 3];
        let mut col2 = [0.0_f64; 3];
        for (i, node_signs) in natural.iter().enumerate() {
            let ni = node_signs[0];
            let nj = node_signs[1];
            let nk = node_signs[2];
            let dxi = 0.125 * ni * (1.0 + nj * eta) * (1.0 + nk * zeta);
            let deta = 0.125 * nj * (1.0 + ni * xi) * (1.0 + nk * zeta);
            let dzeta = 0.125 * nk * (1.0 + ni * xi) * (1.0 + nj * eta);
            for axis in 0..3 {
                col0[axis] += dxi * p[i][axis];
                col1[axis] += deta * p[i][axis];
                col2[axis] += dzeta * p[i][axis];
            }
        }
        let det = dot(col0, cross(col1, col2));
        let denom = norm(col0) * norm(col1) * norm(col2);
        let scaled = if denom > 0.0 { det / denom } else { 0.0 };
        if scaled < min_scaled {
            min_scaled = scaled;
        }
        let _ = corner;
    }
    if aspect > thresholds.max_aspect_ratio {
        violations.push(format!(
            "aspect ratio {aspect:.3} exceeds {}",
            thresholds.max_aspect_ratio
        ));
    }
    if min_scaled < thresholds.min_scaled_jacobian {
        violations.push(format!(
            "minimum scaled jacobian {min_scaled:.3} below {}",
            thresholds.min_scaled_jacobian
        ));
    }
    Ok(ElementQuality {
        element_id: id,
        kind: MeshElementType::Hex8,
        measure: volume,
        aspect_ratio: Some(aspect),
        scaled_jacobian: Some(min_scaled),
        skewness: None,
        passed: violations.is_empty(),
        violations,
    })
}

/// Bar2/Beam2 quality: length only. Cross-section area is not part of an
/// element's nodal geometry, so aspect/Jacobian are reported as absent.
pub fn bar_quality(
    id: usize,
    kind: MeshElementType,
    points: &[[f64; 3]],
) -> Result<ElementQuality, MeshPipelineError> {
    if kind != MeshElementType::Bar2 && kind != MeshElementType::Beam2 {
        return Err(MeshPipelineError::InvalidQualityInput {
            element: id,
            reason: format!("bar_quality needs Bar2 or Beam2, got {}", kind.as_str()),
        });
    }
    validate_points(id, kind, points)?;
    let length = distance(points[0], points[1]);
    let violations = if length <= 0.0 {
        vec![format!("zero element length ({length:.3e} m)")]
    } else {
        Vec::new()
    };
    Ok(ElementQuality {
        element_id: id,
        kind,
        measure: length,
        aspect_ratio: None,
        scaled_jacobian: None,
        skewness: None,
        passed: violations.is_empty(),
        violations,
    })
}

/// Assesses every supplied element and aggregates the report.
pub fn assess_mesh_quality(
    elements: &[QualityElementInput],
    thresholds: MeshQualityThresholds,
) -> Result<MeshQualityReport, MeshPipelineError> {
    thresholds.validate()?;
    let mut results = Vec::with_capacity(elements.len());
    let mut ids = BTreeSet::new();
    for el in elements {
        if !ids.insert(el.id) {
            return Err(MeshPipelineError::InvalidQualityInput {
                element: el.id,
                reason: "duplicate element id".into(),
            });
        }
        ensure_element_supported(el.kind)?;
        let quality = match el.kind {
            MeshElementType::Bar2 | MeshElementType::Beam2 => {
                bar_quality(el.id, el.kind, &el.points)?
            }
            MeshElementType::Tri3 => tri3_quality(el.id, &el.points, &thresholds)?,
            MeshElementType::Quad4 => quad4_quality(el.id, &el.points, &thresholds)?,
            MeshElementType::Tet4 => tet4_quality(el.id, &el.points, &thresholds)?,
            MeshElementType::Hex8 => hex8_quality(el.id, &el.points, &thresholds)?,
            other => {
                return Err(MeshPipelineError::UnsupportedElement {
                    element: other.as_str().into(),
                    reason: other.unsupported_reason().unwrap_or("unsupported").into(),
                });
            }
        };
        results.push(quality);
    }
    let violations = results.iter().filter(|q| !q.passed).count();
    let min_scaled = results
        .iter()
        .filter_map(|q| q.scaled_jacobian)
        .fold(None, |acc: Option<f64>, v| {
            Some(acc.map_or(v, |a| a.min(v)))
        });
    let max_aspect = results
        .iter()
        .filter_map(|q| q.aspect_ratio)
        .fold(None, |acc: Option<f64>, v| {
            Some(acc.map_or(v, |a| a.max(v)))
        });
    let max_skew = results
        .iter()
        .filter_map(|q| q.skewness)
        .fold(None, |acc: Option<f64>, v| {
            Some(acc.map_or(v, |a| a.max(v)))
        });
    Ok(MeshQualityReport {
        elements_checked: results.len(),
        violations,
        passed: violations == 0,
        min_scaled_jacobian: min_scaled,
        max_aspect_ratio: max_aspect,
        max_skewness: max_skew,
        thresholds,
        elements: results,
        formulas: vec![
            "Tet4: signed V = det(p1-p0,p2-p0,p3-p0)/6; aspect = longest edge / (6*V*sqrt(2))^(1/3); scaled Jacobian = 6*sqrt(2)*V / longest_edge^3".into(),
            "Tri3: A = |cross(b-a,c-a)|/2; aspect = longest/shortest edge; skewness = max((max_angle-60)/120,(60-min_angle)/60)".into(),
            "Quad4: A = sum of two triangle areas; aspect = longest/shortest edge; skewness = max |corner angle - 90|/90".into(),
            "Hex8: V = centroid tetrahedra sum; aspect = longest/shortest edge; scaled Jacobian = minimum over 8 corners of det(J)/(|J0||J1||J2|)".into(),
        ],
    })
}

/// Request to plan an external Gmsh STEP-to-MSH conversion.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct GmshStepRequest {
    pub input_step: String,
    pub output_msh: String,
    pub policy: MeshPolicy,
}

/// Exact external command plan. No GPL code is linked.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ExternalCommandPlan {
    pub program: String,
    pub args: Vec<String>,
    pub pinned_version: String,
    pub expected_output: String,
    pub note: String,
}

/// Plans the Gmsh command for a STEP-to-MSH conversion.
///
/// Local size refinements and curvature fields are not expressible as a plain
/// STEP→MSH argv in this slice: a policy with them is refused by name instead
/// of being dropped. Global sizing is passed as `-clmax` and `-clmin`.
pub fn plan_gmsh_step_mesh(
    request: &GmshStepRequest,
) -> Result<ExternalCommandPlan, MeshPipelineError> {
    request.policy.validate()?;
    if request.input_step.trim().is_empty() || request.output_msh.trim().is_empty() {
        return Err(MeshPipelineError::InvalidPolicy {
            field: "input_step/output_msh",
            reason: "both input STEP and output MSH paths must be non-empty".into(),
        });
    }
    if !request.policy.local_refinements.is_empty() {
        return Err(MeshPipelineError::UnsupportedPolicy(
            "local size refinements need a generated .geo field script; this slice refuses them instead of silently meshing at the global size".into(),
        ));
    }
    if request.policy.curvature_angle_deg.is_some() || request.policy.growth_rate.is_some() {
        return Err(MeshPipelineError::UnsupportedPolicy(
            "curvature angle / growth-rate fields need a generated .geo field script; refusing rather than ignoring the requested field".into(),
        ));
    }
    let effective_max = request
        .policy
        .max_size_m
        .unwrap_or(request.policy.global_size_m);
    let mut args = vec![
        request.input_step.clone(),
        "-3".into(),
        "-format".into(),
        "msh2".into(),
        "-clmax".into(),
        format!("{effective_max}"),
    ];
    if let Some(min) = request.policy.min_size_m {
        args.push("-clmin".into());
        args.push(format!("{min}"));
    }
    args.push("-o".into());
    args.push(request.output_msh.clone());
    Ok(ExternalCommandPlan {
        program: "gmsh".into(),
        args,
        pinned_version: GMSH_PINNED_VERSION.into(),
        expected_output: request.output_msh.clone(),
        note: format!(
            "external Gmsh process (never linked); policy element family {} is a request to the solver, Gmsh chooses its own volume/surface elements",
            request.policy.element_family.as_str()
        ),
    })
}

/// Runs the planned external Gmsh command. Missing executable is an actionable
/// error naming `gmsh`; a non-zero exit carries one line of stderr.
pub fn run_gmsh_plan(plan: &ExternalCommandPlan) -> Result<(), MeshPipelineError> {
    let output = Command::new(&plan.program)
        .args(&plan.args)
        .output()
        .map_err(|err| {
            if err.kind() == std::io::ErrorKind::NotFound {
                MeshPipelineError::ToolUnavailable {
                    program: plan.program.clone(),
                    reason: "not found on PATH".into(),
                    hint: format!(
                        "Install Gmsh {}+ and ensure '{}' is on PATH; external tool is never bundled.",
                        plan.pinned_version, plan.program
                    ),
                }
            } else {
                MeshPipelineError::ToolUnavailable {
                    program: plan.program.clone(),
                    reason: err.to_string(),
                    hint: "Check the executable and PATH.".into(),
                }
            }
        })?;
    if !output.status.success() {
        let stderr = String::from_utf8_lossy(&output.stderr)
            .lines()
            .next()
            .unwrap_or("no stderr output")
            .trim()
            .to_string();
        return Err(MeshPipelineError::ExternalFailed {
            program: plan.program.clone(),
            code: output.status.code().unwrap_or(-1),
            stderr,
        });
    }
    if !Path::new(&plan.expected_output).exists() {
        return Err(MeshPipelineError::Io {
            path: plan.expected_output.clone(),
            source: std::io::Error::new(
                std::io::ErrorKind::NotFound,
                "Gmsh exited successfully but wrote no output file",
            ),
        });
    }
    Ok(())
}

/// Where a simulation entity (selection/material assignment) is meant to attach.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum EntityTarget {
    PhysicalGroup { group: String },
    Component { component: String },
    CadFace { face_id: String },
}

/// A named simulation entity declaration.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct EntityReference {
    pub name: String,
    pub target: EntityTarget,
}

/// The sets a setup can actually resolve against.
#[derive(Debug, Clone, Default)]
pub struct KnownTargets {
    pub physical_groups: BTreeSet<String>,
    pub components: BTreeSet<String>,
    pub face_ids: BTreeSet<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct AttachedEntity {
    pub name: String,
    pub target_kind: String,
    pub resolved_target: String,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct UnattachedEntity {
    pub name: String,
    pub target_kind: String,
    pub requested_target: String,
    pub reason: String,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct EntityResolution {
    pub attached: Vec<AttachedEntity>,
    pub unattached: Vec<UnattachedEntity>,
    pub all_attached: bool,
}

/// Resolves named simulation entities and reports every unattached one by name.
pub fn resolve_entity_map(
    references: &[EntityReference],
    known: &KnownTargets,
) -> EntityResolution {
    let mut attached = Vec::new();
    let mut unattached = Vec::new();
    let mut names = BTreeSet::new();
    for reference in references {
        let (kind, requested, exists) = match &reference.target {
            EntityTarget::PhysicalGroup { group } => (
                "physical_group",
                group.clone(),
                known.physical_groups.contains(group),
            ),
            EntityTarget::Component { component } => (
                "component",
                component.clone(),
                known.components.contains(component),
            ),
            EntityTarget::CadFace { face_id } => (
                "cad_face",
                face_id.clone(),
                known.face_ids.contains(face_id),
            ),
        };
        if reference.name.trim().is_empty() {
            unattached.push(UnattachedEntity {
                name: "<unnamed>".into(),
                target_kind: kind.into(),
                requested_target: requested,
                reason: "entity name is empty".into(),
            });
            continue;
        }
        if !names.insert(reference.name.as_str()) {
            unattached.push(UnattachedEntity {
                name: reference.name.clone(),
                target_kind: kind.into(),
                requested_target: requested,
                reason: "duplicate entity name; a name must resolve to one target".into(),
            });
            continue;
        }
        if exists {
            attached.push(AttachedEntity {
                name: reference.name.clone(),
                target_kind: kind.into(),
                resolved_target: requested,
            });
        } else {
            unattached.push(UnattachedEntity {
                name: reference.name.clone(),
                target_kind: kind.into(),
                requested_target: requested.clone(),
                reason: format!("target '{requested}' was not found in the known {kind} set"),
            });
        }
    }
    EntityResolution {
        all_attached: unattached.is_empty(),
        attached,
        unattached,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cube_hex() -> Vec<[f64; 3]> {
        vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 1.0],
            [1.0, 1.0, 1.0],
            [0.0, 1.0, 1.0],
        ]
    }

    #[test]
    fn support_matrix_refuses_unsupported_elements_by_name() {
        let matrix = element_support_matrix();
        assert_eq!(matrix.len(), 10);
        assert_eq!(matrix.iter().filter(|r| r.supported).count(), 6);
        for element in [
            MeshElementType::Tet10,
            MeshElementType::Hex20,
            MeshElementType::Wedge6,
            MeshElementType::Pyramid5,
        ] {
            let err = ensure_element_supported(element).unwrap_err();
            assert!(matches!(err, MeshPipelineError::UnsupportedElement { .. }));
            assert!(err.to_string().contains(element.as_str()));
        }
    }

    #[test]
    fn policy_validation_refuses_bad_sizes_order_and_local_refinement() {
        let mut policy = MeshPolicy::new(MeshElementType::Tet4, 0.1);
        policy.validate().unwrap();
        policy.order = 2;
        assert!(matches!(
            policy.validate(),
            Err(MeshPipelineError::UnsupportedPolicy(_))
        ));
        policy.order = 1;
        policy.global_size_m = 0.0;
        assert!(matches!(
            policy.validate(),
            Err(MeshPipelineError::InvalidPolicy {
                field: "global_size_m",
                ..
            })
        ));
        policy.global_size_m = 0.1;
        policy.local_refinements.push(LocalRefinement {
            target_name: "wall".into(),
            size_m: 0.01,
        });
        let request = GmshStepRequest {
            input_step: "part.step".into(),
            output_msh: "part.msh".into(),
            policy,
        };
        assert!(matches!(
            plan_gmsh_step_mesh(&request),
            Err(MeshPipelineError::UnsupportedPolicy(_))
        ));
    }

    #[test]
    fn gmsh_plan_has_exact_argv_and_missing_tool_is_actionable() {
        let mut policy = MeshPolicy::new(MeshElementType::Tet4, 0.2);
        policy.min_size_m = Some(0.05);
        policy.max_size_m = Some(0.5);
        let request = GmshStepRequest {
            input_step: "wing.step".into(),
            output_msh: "wing.msh".into(),
            policy,
        };
        let plan = plan_gmsh_step_mesh(&request).unwrap();
        assert_eq!(plan.program, "gmsh");
        assert_eq!(
            plan.args,
            vec![
                "wing.step",
                "-3",
                "-format",
                "msh2",
                "-clmax",
                "0.5",
                "-clmin",
                "0.05",
                "-o",
                "wing.msh"
            ]
        );
        // Tool-gated execution probe: only asserts the error shape when the
        // host has no gmsh; no install is attempted.
        if gmsh_is_absent() {
            let err = run_gmsh_plan(&plan).unwrap_err();
            assert!(matches!(err, MeshPipelineError::ToolUnavailable { .. }));
            assert!(err.to_string().contains("gmsh"));
        }
    }

    fn gmsh_is_absent() -> bool {
        Command::new("gmsh")
            .arg("--version")
            .output()
            .map(|o| !o.status.success())
            .unwrap_or(true)
    }

    #[test]
    fn mesh_identity_round_trips_and_resolves_face_to_mesh_entities() {
        let mut identity = MeshIdentity::new();
        identity.cad_faces.push(CadFaceRecord {
            face_id: "part-0001/face/root".into(),
            part_id: "part-0001".into(),
            kernel_face_index: Some(3),
            area_m2: 2.0,
            centroid_m: [0.5, 0.5, 1.0],
            normal: [0.0, 0.0, 1.0],
        });
        identity.boundary_faces.push(BoundaryFaceTag {
            mesh_entity_id: 42,
            face_id: "part-0001/face/root".into(),
            part_id: Some("part-0001".into()),
        });
        identity.nodes.push(NodeTag {
            node_id: 7,
            cad_entity_id: "part-0001/edge/1".into(),
        });
        let json = identity.to_json_pretty().unwrap();
        let back = MeshIdentity::from_json_str(&json).unwrap();
        assert_eq!(back, identity);
        assert_eq!(
            back.face_id_for_mesh_entity(42),
            Some("part-0001/face/root")
        );
        assert_eq!(back.mesh_entities_for_face("part-0001/face/root"), vec![42]);
    }

    #[test]
    fn mesh_identity_refuses_unknown_face_and_future_schema() {
        let mut identity = MeshIdentity::new();
        identity.boundary_faces.push(BoundaryFaceTag {
            mesh_entity_id: 1,
            face_id: "missing".into(),
            part_id: None,
        });
        assert!(identity.validate().is_err());
        let err = MeshIdentity::from_json_str(
            r#"{"schema_version":"bb-mesh-identity/9","cad_faces":[],"boundary_faces":[],"nodes":[]}"#,
        )
        .unwrap_err();
        assert!(matches!(
            err,
            MeshPipelineError::UnsupportedIdentitySchema { .. }
        ));
    }

    #[test]
    fn quality_metrics_accept_regular_elements_and_flag_distorted_ones() {
        let t = MeshQualityThresholds::default();
        let tet = tet4_quality(
            1,
            &[
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.0, 0.0, 1.0],
            ],
            &t,
        )
        .unwrap();
        assert!((tet.measure - 1.0 / 6.0).abs() < 1e-12);
        assert!(tet.passed, "{tet:?}");

        let tri = tri3_quality(2, &[[0.0; 3], [1.0, 0.0, 0.0], [0.5, 0.8660254, 0.0]], &t).unwrap();
        assert!((tri.skewness.unwrap()).abs() < 1e-4, "{tri:?}");
        assert!(tri.passed, "{tri:?}");

        let skew_tri =
            tri3_quality(3, &[[0.0; 3], [1.0, 0.0, 0.0], [0.01, 0.01, 0.0]], &t).unwrap();
        assert!(!skew_tri.passed, "{skew_tri:?}");

        let quad = quad4_quality(
            4,
            &[
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [1.0, 1.0, 0.0],
                [0.0, 1.0, 0.0],
            ],
            &t,
        )
        .unwrap();
        assert!((quad.measure - 1.0).abs() < 1e-12);
        assert!(quad.passed, "{quad:?}");

        let hex = hex8_quality(5, &cube_hex(), &t).unwrap();
        assert!((hex.measure - 1.0).abs() < 1e-12, "{hex:?}");
        assert!((hex.scaled_jacobian.unwrap() - 1.0).abs() < 1e-9);
        assert!(hex.passed, "{hex:?}");

        let bar = bar_quality(6, MeshElementType::Bar2, &[[0.0; 3], [2.0, 0.0, 0.0]]).unwrap();
        assert!((bar.measure - 2.0).abs() < 1e-12);
        assert!(bar.aspect_ratio.is_none(), "bar has no section geometry");
        assert!(bar.passed);
    }

    #[test]
    fn quality_report_aggregates_violations_and_refuses_unsupported() {
        let elements = vec![
            QualityElementInput {
                id: 1,
                kind: MeshElementType::Hex8,
                points: cube_hex(),
            },
            QualityElementInput {
                id: 2,
                kind: MeshElementType::Tet4,
                points: vec![[0.0; 3], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0], [3.0, 0.0, 0.0]],
            },
        ];
        let report = assess_mesh_quality(&elements, MeshQualityThresholds::default()).unwrap();
        assert_eq!(report.elements_checked, 2);
        assert_eq!(report.violations, 1);
        assert!(!report.passed);
        assert!(report.max_aspect_ratio.is_some());
        assert!(report.min_scaled_jacobian.is_some());

        let bad = vec![QualityElementInput {
            id: 3,
            kind: MeshElementType::Tet10,
            points: vec![[0.0; 3]; 10],
        }];
        let err = assess_mesh_quality(&bad, MeshQualityThresholds::default()).unwrap_err();
        assert!(matches!(err, MeshPipelineError::UnsupportedElement { .. }));
    }

    #[test]
    fn entity_resolution_attaches_known_targets_and_reports_unattached_by_name() {
        let mut known = KnownTargets::default();
        known.physical_groups.insert("wall".into());
        known.face_ids.insert("part-0001/face/1".into());
        let refs = vec![
            EntityReference {
                name: "wall_bc".into(),
                target: EntityTarget::PhysicalGroup {
                    group: "wall".into(),
                },
            },
            EntityReference {
                name: "top_material".into(),
                target: EntityTarget::CadFace {
                    face_id: "part-0001/face/1".into(),
                },
            },
            EntityReference {
                name: "ghost".into(),
                target: EntityTarget::Component {
                    component: "missing".into(),
                },
            },
            EntityReference {
                name: "wall_bc".into(),
                target: EntityTarget::PhysicalGroup {
                    group: "wall".into(),
                },
            },
        ];
        let resolution = resolve_entity_map(&refs, &known);
        assert_eq!(resolution.attached.len(), 2);
        assert_eq!(resolution.unattached.len(), 2);
        assert!(!resolution.all_attached);
        assert!(resolution.unattached.iter().any(|u| u.name == "ghost"));
        assert!(resolution
            .unattached
            .iter()
            .any(|u| u.reason.contains("duplicate entity name")));
    }
}
