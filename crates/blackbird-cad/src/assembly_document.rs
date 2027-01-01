// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Milestone 3: persistent assembly document, mate solver, interference,
//! bill of materials and display-only exploded views.
//!
//! This module is additive to [`crate::mates`] and [`crate::assembly`]. It does
//! not replace either: the older mesh-assembly mate helper stays unchanged, and
//! the aircraft assembly builder keeps its own contract.
//!
//! ## Honest scope
//!
//! Each component instance carries a rigid transform (translation in metres
//! and extrinsic X/Y/Z rotations in degrees) plus a local bounding box. The
//! mate solver is a small dense Gauss–Newton/minimum-norm solver over the six
//! degrees of freedom of every ungrounded component. It is a **rigid-body
//! kinematic constraint solver**, not an exact B-rep mate engine: there are no
//! exact face/edge picks, no contact or clearance surfaces, and interference is
//! a transformed axis-aligned bounding-box (AABB) pre-screen, labelled as such.
//! Exact B-rep geometry and mate picking need a real kernel worker and are
//! `design-only` until one is available on the host.

use std::collections::{BTreeMap, BTreeSet};

use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use thiserror::Error;

pub const ASSEMBLY_SCHEMA_VERSION: &str = "0.1.0";
/// Dense solver limit: six variables per movable component. Refused by name
/// above this so the O(m^3) normal-equation solve cannot run unbounded.
pub const MAX_SOLVER_VARIABLES: usize = 256;
pub const MAX_SOLVER_EQUATIONS: usize = 512;
pub const SOLVER_MAX_ITERATIONS: usize = 80;
pub const SOLVER_RESIDUAL_TOL: f64 = 1e-7;

#[derive(Debug, Error)]
pub enum AssemblyError {
    #[error("assembly schema_version '{found}' is not supported (expected '{expected}')")]
    UnsupportedSchema { found: String, expected: String },
    #[error("assembly JSON error: {0}")]
    Json(#[from] serde_json::Error),
    #[error("component id is empty")]
    EmptyComponentId,
    #[error("duplicate component id '{0}'")]
    DuplicateComponentId(String),
    #[error("duplicate mate id '{0}'")]
    DuplicateMateId(String),
    #[error("component '{component}' has invalid field '{field}': {reason}")]
    InvalidComponent {
        component: String,
        field: &'static str,
        reason: String,
    },
    #[error("component '{component}' names unknown parent '{parent}'")]
    UnknownParent { component: String, parent: String },
    #[error("component hierarchy contains a cycle through '{0}'")]
    HierarchyCycle(String),
    #[error("mate '{mate}' has invalid field '{field}': {reason}")]
    InvalidMate {
        mate: String,
        field: &'static str,
        reason: String,
    },
    #[error(
        "mate '{mate}' names component index {index}, but the assembly has {count} component(s)"
    )]
    ComponentOutOfRange {
        mate: String,
        index: usize,
        count: usize,
    },
    #[error("mate solver refused: {reason}")]
    SolverTooLarge { reason: String },
    #[error("linear solve failed during mate step: {0}")]
    LinearSolve(String),
    #[error("bill of materials conflict for part number '{part_number}': {reason}")]
    BomConflict { part_number: String, reason: String },
    #[error("I/O error on assembly file '{path}': {source}")]
    Io {
        path: String,
        #[source]
        source: std::io::Error,
    },
}

/// A rigid transform in metres and degrees. Rotation is extrinsic X then Y then
/// Z, i.e. `R = Rz * Ry * Rx`, matching the document's stated convention.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct RigidTransform {
    #[serde(default)]
    pub translation_m: [f64; 3],
    #[serde(default)]
    pub rotation_deg: [f64; 3],
}

impl Default for RigidTransform {
    fn default() -> Self {
        Self {
            translation_m: [0.0; 3],
            rotation_deg: [0.0; 3],
        }
    }
}

impl RigidTransform {
    pub fn validate(&self, label: &str) -> Result<(), String> {
        for (name, values) in [
            ("translation_m", self.translation_m),
            ("rotation_deg", self.rotation_deg),
        ] {
            for (axis, value) in values.iter().enumerate() {
                if !value.is_finite() {
                    return Err(format!(
                        "{label} {name}[{axis}] must be finite, got {value}"
                    ));
                }
            }
        }
        Ok(())
    }

    /// Rotation matrix for extrinsic X, then Y, then Z (degrees).
    pub fn rotation_matrix(&self) -> [[f64; 3]; 3] {
        let [rx, ry, rz] = self.rotation_deg.map(f64::to_radians);
        let (sx, cx) = rx.sin_cos();
        let (sy, cy) = ry.sin_cos();
        let (sz, cz) = rz.sin_cos();
        [
            [cy * cz, sx * sy * cz - cx * sz, cx * sy * cz + sx * sz],
            [cy * sz, sx * sy * sz + cx * cz, cx * sy * sz - sx * cz],
            [-sy, sx * cy, cx * cy],
        ]
    }

    pub fn rotate_vector(&self, v: [f64; 3]) -> [f64; 3] {
        let r = self.rotation_matrix();
        [
            r[0][0] * v[0] + r[0][1] * v[1] + r[0][2] * v[2],
            r[1][0] * v[0] + r[1][1] * v[1] + r[1][2] * v[2],
            r[2][0] * v[0] + r[2][1] * v[1] + r[2][2] * v[2],
        ]
    }

    pub fn transform_point(&self, p: [f64; 3]) -> [f64; 3] {
        let q = self.rotate_vector(p);
        [
            q[0] + self.translation_m[0],
            q[1] + self.translation_m[1],
            q[2] + self.translation_m[2],
        ]
    }

    fn set_vars(&mut self, vars: &[f64]) {
        self.translation_m = [vars[0], vars[1], vars[2]];
        self.rotation_deg = [vars[3], vars[4], vars[5]];
    }
}

/// One component (or subassembly root) instance in the assembly tree.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct AssemblyComponent {
    pub id: String,
    pub name: String,
    #[serde(default)]
    pub part_number: String,
    /// Parent component id for a nested subassembly, `None` at the root.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub parent: Option<String>,
    #[serde(default)]
    pub grounded: bool,
    #[serde(default)]
    pub transform: RigidTransform,
    pub local_min_m: [f64; 3],
    pub local_max_m: [f64; 3],
    /// Component mass when known. Absent is reported as missing, never as zero.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mass_kg: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub material: Option<String>,
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub metadata: BTreeMap<String, String>,
}

impl AssemblyComponent {
    fn validate(&self) -> Result<(), AssemblyError> {
        if self.id.trim().is_empty() {
            return Err(AssemblyError::EmptyComponentId);
        }
        if self.name.trim().is_empty() {
            return Err(AssemblyError::InvalidComponent {
                component: self.id.clone(),
                field: "name",
                reason: "must not be empty".into(),
            });
        }
        self.transform
            .validate("transform")
            .map_err(|reason| AssemblyError::InvalidComponent {
                component: self.id.clone(),
                field: "transform",
                reason,
            })?;
        for axis in 0..3 {
            if !self.local_min_m[axis].is_finite() || !self.local_max_m[axis].is_finite() {
                return Err(AssemblyError::InvalidComponent {
                    component: self.id.clone(),
                    field: "local_min_m/local_max_m",
                    reason: format!("axis {axis} bounds must be finite"),
                });
            }
            if self.local_min_m[axis] > self.local_max_m[axis] {
                return Err(AssemblyError::InvalidComponent {
                    component: self.id.clone(),
                    field: "local_min_m/local_max_m",
                    reason: format!(
                        "axis {axis} min {} exceeds max {}",
                        self.local_min_m[axis], self.local_max_m[axis]
                    ),
                });
            }
        }
        if let Some(mass) = self.mass_kg {
            if !mass.is_finite() || mass <= 0.0 {
                return Err(AssemblyError::InvalidComponent {
                    component: self.id.clone(),
                    field: "mass_kg",
                    reason: format!("must be finite and positive, got {mass}"),
                });
            }
        }
        Ok(())
    }

    /// World-space AABB of the eight transformed local bounding-box corners.
    pub fn world_aabb(&self) -> ([f64; 3], [f64; 3]) {
        let mut min = [f64::INFINITY; 3];
        let mut max = [f64::NEG_INFINITY; 3];
        for ix in [self.local_min_m[0], self.local_max_m[0]] {
            for iy in [self.local_min_m[1], self.local_max_m[1]] {
                for iz in [self.local_min_m[2], self.local_max_m[2]] {
                    let p = self.transform.transform_point([ix, iy, iz]);
                    for axis in 0..3 {
                        min[axis] = min[axis].min(p[axis]);
                        max[axis] = max[axis].max(p[axis]);
                    }
                }
            }
        }
        (min, max)
    }
}

fn default_true() -> bool {
    true
}

/// Limit on the scalar distance (metres) or angle (degrees) of a mate.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct MateLimit {
    pub min: f64,
    pub max: f64,
}

impl MateLimit {
    fn validate(&self, mate: &str) -> Result<(), AssemblyError> {
        if !self.min.is_finite() || !self.max.is_finite() || self.min > self.max {
            return Err(AssemblyError::InvalidMate {
                mate: mate.into(),
                field: "limit",
                reason: format!(
                    "limit range [{}, {}] must be finite with min <= max",
                    self.min, self.max
                ),
            });
        }
        Ok(())
    }
}

/// The fourteen mate kinds requested by the programme.
///
/// All fourteen contribute a residual row to the kinematic solver. That makes
/// them `implemented` at the stated rigid-transform scope (not exact B-rep
/// face mates). Gear, rack-and-pinion and screw mates couple scalar rotations
/// and translations directly, with no tooth/thread geometry.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum MateKind {
    /// Align anchor points; `offset_m` is along global X after alignment
    /// (`anchor_a - anchor_b - [offset_m, 0, 0] = 0`).
    Coincident {
        a: usize,
        b: usize,
        #[serde(default)]
        anchor_a_m: [f64; 3],
        #[serde(default)]
        anchor_b_m: [f64; 3],
        #[serde(default)]
        offset_m: f64,
    },
    /// Align the anchors in Y and Z (two residuals).
    Concentric {
        a: usize,
        b: usize,
        #[serde(default)]
        anchor_a_m: [f64; 3],
        #[serde(default)]
        anchor_b_m: [f64; 3],
    },
    /// Signed separation along `axis` (in component `a`'s local frame).
    Distance {
        a: usize,
        b: usize,
        axis: [f64; 3],
        distance_m: f64,
        #[serde(default)]
        anchor_a_m: [f64; 3],
        #[serde(default)]
        anchor_b_m: [f64; 3],
        #[serde(default, skip_serializing_if = "Option::is_none")]
        limit_m: Option<MateLimit>,
    },
    /// Two local axes parallel (cross product zero, three residuals).
    Parallel {
        a: usize,
        b: usize,
        axis_a: [f64; 3],
        axis_b: [f64; 3],
    },
    /// Two local axes perpendicular (dot product zero, one residual).
    Perpendicular {
        a: usize,
        b: usize,
        axis_a: [f64; 3],
        axis_b: [f64; 3],
    },
    /// Anchor centres separated by `radius_sum_m` (one residual).
    Tangent {
        a: usize,
        b: usize,
        #[serde(default)]
        anchor_a_m: [f64; 3],
        #[serde(default)]
        anchor_b_m: [f64; 3],
        radius_sum_m: f64,
    },
    /// Angle between two local axes (dot = cos(angle), one residual).
    Angle {
        a: usize,
        b: usize,
        axis_a: [f64; 3],
        axis_b: [f64; 3],
        angle_deg: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        limit_deg: Option<MateLimit>,
    },
    /// Ground a component: its transform is held at the stored value.
    Fixed { part: usize },
    /// Mirror `a`'s anchor across `plane_origin/normal` onto `b`'s anchor
    /// (three residuals).
    Symmetry {
        a: usize,
        b: usize,
        plane_origin_m: [f64; 3],
        plane_normal: [f64; 3],
        #[serde(default)]
        anchor_a_m: [f64; 3],
        #[serde(default)]
        anchor_b_m: [f64; 3],
    },
    /// Separation between two anchors measured along `normal` equals `width_m`.
    Width {
        a: usize,
        b: usize,
        normal: [f64; 3],
        #[serde(default)]
        anchor_a_m: [f64; 3],
        #[serde(default)]
        anchor_b_m: [f64; 3],
        width_m: f64,
    },
    /// Rotation coupling `theta_a = ratio * theta_b` about local Z.
    Gear { a: usize, b: usize, ratio: f64 },
    /// `x_a = pitch_radius_m * theta_z_b`.
    RackPinion {
        a: usize,
        b: usize,
        pitch_radius_m: f64,
    },
    /// `z_b - z_a = pitch_m * theta_z_a / (2*pi)`.
    Screw { a: usize, b: usize, pitch_m: f64 },
    /// Universal/cardan shaft angle between two axes (dot = cos(angle)).
    Universal {
        a: usize,
        b: usize,
        axis_a: [f64; 3],
        axis_b: [f64; 3],
        angle_deg: f64,
    },
}

impl MateKind {
    pub fn kind_name(&self) -> &'static str {
        match self {
            Self::Coincident { .. } => "coincident",
            Self::Concentric { .. } => "concentric",
            Self::Distance { .. } => "distance",
            Self::Parallel { .. } => "parallel",
            Self::Perpendicular { .. } => "perpendicular",
            Self::Tangent { .. } => "tangent",
            Self::Angle { .. } => "angle",
            Self::Fixed { .. } => "fixed",
            Self::Symmetry { .. } => "symmetry",
            Self::Width { .. } => "width",
            Self::Gear { .. } => "gear",
            Self::RackPinion { .. } => "rack_pinion",
            Self::Screw { .. } => "screw",
            Self::Universal { .. } => "universal",
        }
    }

    fn part_indices(&self) -> Vec<usize> {
        match *self {
            Self::Fixed { part } => vec![part],
            Self::Coincident { a, b, .. }
            | Self::Concentric { a, b, .. }
            | Self::Distance { a, b, .. }
            | Self::Parallel { a, b, .. }
            | Self::Perpendicular { a, b, .. }
            | Self::Tangent { a, b, .. }
            | Self::Angle { a, b, .. }
            | Self::Symmetry { a, b, .. }
            | Self::Width { a, b, .. }
            | Self::Gear { a, b, .. }
            | Self::RackPinion { a, b, .. }
            | Self::Screw { a, b, .. }
            | Self::Universal { a, b, .. } => vec![a, b],
        }
    }

    /// Number of scalar residual equations this mate contributes.
    pub fn equation_count(&self) -> usize {
        match self {
            Self::Coincident { .. } | Self::Parallel { .. } | Self::Symmetry { .. } => 3,
            Self::Concentric { .. } => 2,
            _ => 1,
        }
    }

    fn validate(&self, mate_id: &str, part_count: usize) -> Result<(), AssemblyError> {
        for index in self.part_indices() {
            if index >= part_count {
                return Err(AssemblyError::ComponentOutOfRange {
                    mate: mate_id.into(),
                    index,
                    count: part_count,
                });
            }
        }
        let finite_vec = |field: &'static str, v: [f64; 3]| -> Result<(), AssemblyError> {
            if v.iter().all(|x| x.is_finite()) {
                Ok(())
            } else {
                Err(AssemblyError::InvalidMate {
                    mate: mate_id.into(),
                    field,
                    reason: format!("vector {v:?} must be finite"),
                })
            }
        };
        let nonzero_vec = |field: &'static str, v: [f64; 3]| -> Result<(), AssemblyError> {
            finite_vec(field, v)?;
            let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
            if n <= 1e-12 {
                Err(AssemblyError::InvalidMate {
                    mate: mate_id.into(),
                    field,
                    reason: "direction vector must be non-zero".into(),
                })
            } else {
                Ok(())
            }
        };
        let finite = |field: &'static str, v: f64| -> Result<(), AssemblyError> {
            if v.is_finite() {
                Ok(())
            } else {
                Err(AssemblyError::InvalidMate {
                    mate: mate_id.into(),
                    field,
                    reason: format!("must be finite, got {v}"),
                })
            }
        };
        match self {
            Self::Coincident {
                anchor_a_m,
                anchor_b_m,
                offset_m,
                ..
            } => {
                finite_vec("anchor_a_m", *anchor_a_m)?;
                finite_vec("anchor_b_m", *anchor_b_m)?;
                finite("offset_m", *offset_m)?;
            }
            Self::Concentric {
                anchor_a_m,
                anchor_b_m,
                ..
            } => {
                finite_vec("anchor_a_m", *anchor_a_m)?;
                finite_vec("anchor_b_m", *anchor_b_m)?;
            }
            Self::Distance {
                axis,
                distance_m,
                anchor_a_m,
                anchor_b_m,
                limit_m,
                ..
            } => {
                nonzero_vec("axis", *axis)?;
                finite("distance_m", *distance_m)?;
                finite_vec("anchor_a_m", *anchor_a_m)?;
                finite_vec("anchor_b_m", *anchor_b_m)?;
                if let Some(limit) = limit_m {
                    limit.validate(mate_id)?;
                }
            }
            Self::Parallel { axis_a, axis_b, .. } => {
                nonzero_vec("axis_a", *axis_a)?;
                nonzero_vec("axis_b", *axis_b)?;
            }
            Self::Perpendicular { axis_a, axis_b, .. } => {
                nonzero_vec("axis_a", *axis_a)?;
                nonzero_vec("axis_b", *axis_b)?;
            }
            Self::Tangent {
                anchor_a_m,
                anchor_b_m,
                radius_sum_m,
                ..
            } => {
                finite_vec("anchor_a_m", *anchor_a_m)?;
                finite_vec("anchor_b_m", *anchor_b_m)?;
                finite("radius_sum_m", *radius_sum_m)?;
                if *radius_sum_m < 0.0 {
                    return Err(AssemblyError::InvalidMate {
                        mate: mate_id.into(),
                        field: "radius_sum_m",
                        reason: "must be non-negative".into(),
                    });
                }
            }
            Self::Angle {
                axis_a,
                axis_b,
                angle_deg,
                limit_deg,
                ..
            } => {
                nonzero_vec("axis_a", *axis_a)?;
                nonzero_vec("axis_b", *axis_b)?;
                finite("angle_deg", *angle_deg)?;
                if let Some(limit) = limit_deg {
                    limit.validate(mate_id)?;
                }
            }
            Self::Fixed { .. } => {}
            Self::Symmetry {
                plane_origin_m,
                plane_normal,
                anchor_a_m,
                anchor_b_m,
                ..
            } => {
                finite_vec("plane_origin_m", *plane_origin_m)?;
                nonzero_vec("plane_normal", *plane_normal)?;
                finite_vec("anchor_a_m", *anchor_a_m)?;
                finite_vec("anchor_b_m", *anchor_b_m)?;
            }
            Self::Width {
                normal,
                anchor_a_m,
                anchor_b_m,
                width_m,
                ..
            } => {
                nonzero_vec("normal", *normal)?;
                finite_vec("anchor_a_m", *anchor_a_m)?;
                finite_vec("anchor_b_m", *anchor_b_m)?;
                finite("width_m", *width_m)?;
            }
            Self::Gear { ratio, .. } => {
                finite("ratio", *ratio)?;
                if *ratio <= 0.0 {
                    return Err(AssemblyError::InvalidMate {
                        mate: mate_id.into(),
                        field: "ratio",
                        reason: "gear ratio must be positive".into(),
                    });
                }
            }
            Self::RackPinion { pitch_radius_m, .. } => {
                finite("pitch_radius_m", *pitch_radius_m)?;
                if *pitch_radius_m <= 0.0 {
                    return Err(AssemblyError::InvalidMate {
                        mate: mate_id.into(),
                        field: "pitch_radius_m",
                        reason: "pitch radius must be positive".into(),
                    });
                }
            }
            Self::Screw { pitch_m, .. } => {
                finite("pitch_m", *pitch_m)?;
                if *pitch_m <= 0.0 {
                    return Err(AssemblyError::InvalidMate {
                        mate: mate_id.into(),
                        field: "pitch_m",
                        reason: "screw pitch must be positive".into(),
                    });
                }
            }
            Self::Universal {
                axis_a,
                axis_b,
                angle_deg,
                ..
            } => {
                nonzero_vec("axis_a", *axis_a)?;
                nonzero_vec("axis_b", *axis_b)?;
                finite("angle_deg", *angle_deg)?;
            }
        }
        Ok(())
    }
}

/// A named mate in the assembly.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct AssemblyMate {
    pub id: String,
    pub kind: MateKind,
    #[serde(default = "default_true")]
    pub enabled: bool,
}

impl AssemblyMate {
    pub fn new(id: impl Into<String>, kind: MateKind) -> Self {
        Self {
            id: id.into(),
            kind,
            enabled: true,
        }
    }
}

/// The persistent assembly document.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct AssemblyDocument {
    pub schema_version: String,
    pub name: String,
    #[serde(default)]
    pub components: Vec<AssemblyComponent>,
    #[serde(default)]
    pub mates: Vec<AssemblyMate>,
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub metadata: BTreeMap<String, String>,
}

impl AssemblyDocument {
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            schema_version: ASSEMBLY_SCHEMA_VERSION.into(),
            name: name.into(),
            components: Vec::new(),
            mates: Vec::new(),
            metadata: BTreeMap::new(),
        }
    }

    pub fn from_json_str(raw: &str) -> Result<Self, AssemblyError> {
        let doc: Self = serde_json::from_str(raw)?;
        doc.validate()?;
        Ok(doc)
    }

    pub fn load_file(path: &std::path::Path) -> Result<Self, AssemblyError> {
        let raw = std::fs::read_to_string(path).map_err(|source| AssemblyError::Io {
            path: path.display().to_string(),
            source,
        })?;
        Self::from_json_str(&raw)
    }

    pub fn to_json_pretty(&self) -> Result<String, AssemblyError> {
        Ok(serde_json::to_string_pretty(self)?)
    }

    pub fn save_file(&self, path: &std::path::Path) -> Result<(), AssemblyError> {
        self.validate()?;
        let json = self.to_json_pretty()?;
        std::fs::write(path, json).map_err(|source| AssemblyError::Io {
            path: path.display().to_string(),
            source,
        })
    }

    /// SHA-256 over the canonical JSON serialization. Same document => same hash.
    pub fn document_hash(&self) -> String {
        let bytes = serde_json::to_vec(self).unwrap_or_default();
        let digest = Sha256::digest(&bytes);
        let mut out = String::with_capacity(digest.len() * 2);
        for b in digest {
            use std::fmt::Write as _;
            let _ = write!(out, "{b:02x}");
        }
        out
    }

    pub fn next_component_id(&self) -> String {
        let taken: BTreeSet<&str> = self.components.iter().map(|c| c.id.as_str()).collect();
        let mut n = self.components.len() + 1;
        loop {
            let id = format!("comp-{n:04}");
            if !taken.contains(id.as_str()) {
                return id;
            }
            n += 1;
        }
    }

    pub fn next_mate_id(&self) -> String {
        let taken: BTreeSet<&str> = self.mates.iter().map(|m| m.id.as_str()).collect();
        let mut n = self.mates.len() + 1;
        loop {
            let id = format!("mate-{n:04}");
            if !taken.contains(id.as_str()) {
                return id;
            }
            n += 1;
        }
    }

    /// Adds a component with a generated id and returns that id.
    pub fn add_component(
        &mut self,
        name: impl Into<String>,
        part_number: impl Into<String>,
        local_min_m: [f64; 3],
        local_max_m: [f64; 3],
    ) -> Result<String, AssemblyError> {
        let id = self.next_component_id();
        let component = AssemblyComponent {
            id: id.clone(),
            name: name.into(),
            part_number: part_number.into(),
            parent: None,
            grounded: false,
            transform: RigidTransform::default(),
            local_min_m,
            local_max_m,
            mass_kg: None,
            material: None,
            metadata: BTreeMap::new(),
        };
        component.validate()?;
        self.components.push(component);
        Ok(id)
    }

    /// Adds a mate with a generated id and returns that id.
    pub fn add_mate(&mut self, kind: MateKind) -> Result<String, AssemblyError> {
        let id = self.next_mate_id();
        let mate = AssemblyMate::new(id.clone(), kind);
        mate.kind.validate(&id, self.components.len())?;
        self.mates.push(mate);
        Ok(id)
    }

    pub fn validate(&self) -> Result<(), AssemblyError> {
        if self.schema_version != ASSEMBLY_SCHEMA_VERSION {
            return Err(AssemblyError::UnsupportedSchema {
                found: self.schema_version.clone(),
                expected: ASSEMBLY_SCHEMA_VERSION.into(),
            });
        }
        if self.name.trim().is_empty() {
            return Err(AssemblyError::InvalidComponent {
                component: "<assembly>".into(),
                field: "name",
                reason: "assembly name must not be empty".into(),
            });
        }
        let mut ids = BTreeSet::new();
        for component in &self.components {
            component.validate()?;
            if !ids.insert(component.id.as_str()) {
                return Err(AssemblyError::DuplicateComponentId(component.id.clone()));
            }
        }
        for component in &self.components {
            if let Some(parent) = &component.parent {
                if parent == &component.id {
                    return Err(AssemblyError::HierarchyCycle(component.id.clone()));
                }
                if !ids.contains(parent.as_str()) {
                    return Err(AssemblyError::UnknownParent {
                        component: component.id.clone(),
                        parent: parent.clone(),
                    });
                }
            }
        }
        // Walk each parent chain; any revisit is a cycle.
        for component in &self.components {
            let mut seen = BTreeSet::new();
            let mut cursor = Some(component.id.as_str());
            while let Some(id) = cursor {
                if !seen.insert(id) {
                    return Err(AssemblyError::HierarchyCycle(id.to_string()));
                }
                cursor = self
                    .components
                    .iter()
                    .find(|c| c.id == id)
                    .and_then(|c| c.parent.as_deref());
            }
        }
        let mut mate_ids = BTreeSet::new();
        for mate in &self.mates {
            if mate.id.trim().is_empty() {
                return Err(AssemblyError::InvalidMate {
                    mate: "<unnamed>".into(),
                    field: "id",
                    reason: "mate id must not be empty".into(),
                });
            }
            if !mate_ids.insert(mate.id.as_str()) {
                return Err(AssemblyError::DuplicateMateId(mate.id.clone()));
            }
            if mate.enabled {
                mate.kind.validate(&mate.id, self.components.len())?;
            } else {
                // Still validate indices for disabled mates so a typo is not hidden.
                mate.kind.validate(&mate.id, self.components.len())?;
            }
        }
        Ok(())
    }

    /// Solves enabled mates, updates component transforms to the best solution,
    /// and returns DOF/over-constraint diagnostics.
    pub fn solve(&mut self) -> Result<MateSolveReport, AssemblyError> {
        self.validate()?;
        let transforms: Vec<RigidTransform> = self.components.iter().map(|c| c.transform).collect();

        let mut grounded = vec![false; self.components.len()];
        for (i, comp) in self.components.iter().enumerate() {
            grounded[i] = comp.grounded;
        }
        for mate in &self.mates {
            if mate.enabled {
                if let MateKind::Fixed { part } = mate.kind {
                    grounded[part] = true;
                }
            }
        }
        let free: Vec<usize> = (0..self.components.len())
            .filter(|&i| !grounded[i])
            .collect();
        if free.len() * 6 > MAX_SOLVER_VARIABLES {
            return Err(AssemblyError::SolverTooLarge {
                reason: format!(
                    "{} movable component(s) need {} variables, above the dense solver limit of {MAX_SOLVER_VARIABLES}; ground or split the assembly",
                    free.len(),
                    free.len() * 6
                ),
            });
        }

        let active_mates: Vec<&AssemblyMate> = self.mates.iter().filter(|m| m.enabled).collect();
        let equation_count: usize = active_mates.iter().map(|m| m.kind.equation_count()).sum();
        if equation_count > MAX_SOLVER_EQUATIONS {
            return Err(AssemblyError::SolverTooLarge {
                reason: format!(
                    "{equation_count} mate equations exceed the dense solver limit of {MAX_SOLVER_EQUATIONS}; remove redundant mates or split the assembly"
                ),
            });
        }

        let mut x = Vec::with_capacity(free.len() * 6);
        for &i in &free {
            x.extend_from_slice(&transforms[i].translation_m);
            x.extend_from_slice(&transforms[i].rotation_deg);
        }

        let apply = |base: &[RigidTransform], params: &[f64], free: &[usize]| {
            let mut t = base.to_vec();
            for (slot, &part) in free.iter().enumerate() {
                let start = slot * 6;
                t[part].set_vars(&params[start..start + 6]);
            }
            t
        };

        let residuals_for = |state: &[RigidTransform],
                             active: &[&AssemblyMate]|
         -> Result<Vec<f64>, AssemblyError> {
            let mut r = Vec::with_capacity(equation_count);
            for mate in active {
                mate_residuals(&mate.kind, state, &mut r)?;
            }
            Ok(r)
        };

        let norm_sq = |r: &[f64]| r.iter().map(|v| v * v).sum::<f64>();
        let mut state = apply(&transforms, &x, &free);
        let mut r = residuals_for(&state, &active_mates)?;
        let mut norm = norm_sq(&r).sqrt();
        let equations = r.len();
        let variables = x.len();
        let mut iterations = 0usize;
        let mut damping = 1e-8_f64;
        let mut last_j: Option<Vec<Vec<f64>>> = None;

        if variables > 0 && equations > 0 && norm > SOLVER_RESIDUAL_TOL {
            while iterations < SOLVER_MAX_ITERATIONS && norm > SOLVER_RESIDUAL_TOL {
                iterations += 1;
                // Forward-difference Jacobian.
                let mut jac = vec![vec![0.0_f64; variables]; equations];
                let step = 1e-6_f64;
                for col in 0..variables {
                    let mut xp = x.clone();
                    let delta = if col % 6 < 3 { step } else { step * 100.0 };
                    xp[col] += delta;
                    let state_p = apply(&transforms, &xp, &free);
                    let rp = residuals_for(&state_p, &active_mates)?;
                    for row in 0..equations {
                        jac[row][col] = (rp[row] - r[row]) / delta;
                    }
                }
                // Normal equations: (J J^T + damping I) y = r, dx = -J^T y.
                let mut a = vec![vec![0.0_f64; equations]; equations];
                for i in 0..equations {
                    for k in 0..equations {
                        let sum: f64 = jac[i]
                            .iter()
                            .zip(jac[k].iter())
                            .map(|(left, right)| left * right)
                            .sum();
                        a[i][k] = sum;
                    }
                    a[i][i] += damping;
                }
                let y = solve_linear(&mut a, &r)?;
                let mut dx = vec![0.0_f64; variables];
                for c in 0..variables {
                    let mut sum = 0.0;
                    for i in 0..equations {
                        sum += jac[i][c] * y[i];
                    }
                    dx[c] = -sum;
                }
                let mut x_trial = x.clone();
                for c in 0..variables {
                    x_trial[c] += dx[c];
                }
                let state_trial = apply(&transforms, &x_trial, &free);
                let r_trial = residuals_for(&state_trial, &active_mates)?;
                let norm_trial = norm_sq(&r_trial).sqrt();
                if norm_trial.is_finite() && norm_trial < norm {
                    x = x_trial;
                    state = state_trial;
                    r = r_trial;
                    norm = norm_trial;
                    damping = (damping * 0.3).max(1e-12);
                    last_j = Some(jac);
                } else {
                    damping = (damping * 10.0).max(1e-8);
                    if damping > 1e6 {
                        last_j = Some(jac);
                        break;
                    }
                }
            }
        } else if equations > 0 {
            // Record the Jacobian once for rank reporting even at a solution.
            let mut jac = vec![vec![0.0_f64; variables]; equations];
            let step = 1e-6_f64;
            for col in 0..variables {
                let mut xp = x.clone();
                let delta = if col % 6 < 3 { step } else { step * 100.0 };
                xp[col] += delta;
                let state_p = apply(&transforms, &xp, &free);
                let rp = residuals_for(&state_p, &active_mates)?;
                for row in 0..equations {
                    jac[row][col] = (rp[row] - r[row]) / delta;
                }
            }
            last_j = Some(jac);
        }

        let (rank, dof) = if let Some(jac) = &last_j {
            let rank = matrix_rank(jac);
            (rank, variables.saturating_sub(rank))
        } else {
            (0, variables)
        };
        let redundant_equations = equations.saturating_sub(rank);
        let converged = norm <= SOLVER_RESIDUAL_TOL;
        let over_constrained = !converged && redundant_equations > 0;
        let max_residual = r.iter().fold(0.0_f64, |acc, v| acc.max(v.abs()));

        // Write the best transform back into the document.
        for (i, transform) in state.iter().enumerate() {
            self.components[i].transform = *transform;
        }

        let mut warnings = Vec::new();
        if redundant_equations > 0 && converged {
            warnings.push(format!(
                "{redundant_equations} redundant mate equation(s) are consistent at the solution"
            ));
        }
        if over_constrained {
            warnings.push(format!(
                "over-constrained or inconsistent mates: residual norm {norm:.3e} with {redundant_equations} redundant equation(s)"
            ));
        }
        if grounded.iter().filter(|&&g| g).count() == 0 {
            warnings
                .push("no component is grounded; the assembly has free rigid-body motion".into());
        }
        warnings.extend(self.limit_warnings(&active_mates, &self.components));

        Ok(MateSolveReport {
            converged,
            iterations,
            residual_norm: norm,
            max_residual,
            rank,
            dof,
            redundant_equations,
            over_constrained,
            variables,
            equations,
            transforms: self.components.iter().map(|c| c.transform).collect(),
            warnings,
        })
    }

    fn limit_warnings(
        &self,
        active: &[&AssemblyMate],
        components: &[AssemblyComponent],
    ) -> Vec<String> {
        let mut warnings = Vec::new();
        for mate in active {
            match &mate.kind {
                MateKind::Distance {
                    a,
                    b,
                    axis,
                    anchor_a_m,
                    anchor_b_m,
                    limit_m: Some(limit),
                    ..
                } => {
                    let pa = components[*a].transform.transform_point(*anchor_a_m);
                    let pb = components[*b].transform.transform_point(*anchor_b_m);
                    let axis_world = normalize(components[*a].transform.rotate_vector(*axis));
                    let measured = dot(sub(pa, pb), axis_world);
                    if measured < limit.min || measured > limit.max {
                        warnings.push(format!(
                            "mate '{}' measured distance {measured:.6} m is outside its limit [{}, {}] m (not clamped; the limit is a reported check)",
                            mate.id, limit.min, limit.max
                        ));
                    }
                }
                MateKind::Angle {
                    a,
                    b,
                    axis_a,
                    axis_b,
                    limit_deg: Some(limit),
                    ..
                } => {
                    let da = normalize(components[*a].transform.rotate_vector(*axis_a));
                    let db = normalize(components[*b].transform.rotate_vector(*axis_b));
                    let measured = dot(da, db).clamp(-1.0, 1.0).acos().to_degrees();
                    if measured < limit.min || measured > limit.max {
                        warnings.push(format!(
                            "mate '{}' measured angle {measured:.3} deg is outside its limit [{}, {}] deg (not clamped)",
                            mate.id, limit.min, limit.max
                        ));
                    }
                }
                _ => {}
            }
        }
        warnings
    }

    /// Transformed-AABB interference pre-screen. Labelled as a pre-screen, not
    /// an exact B-rep material overlap.
    pub fn check_interference(&self) -> Vec<InterferenceHit> {
        let boxes: Vec<([f64; 3], [f64; 3])> =
            self.components.iter().map(|c| c.world_aabb()).collect();
        let mut hits = Vec::new();
        for i in 0..self.components.len() {
            for j in (i + 1)..self.components.len() {
                let mut volume = 1.0_f64;
                for axis in 0..3 {
                    let overlap = (boxes[i].1[axis].min(boxes[j].1[axis])
                        - boxes[i].0[axis].max(boxes[j].0[axis]))
                    .max(0.0);
                    volume *= overlap;
                }
                if volume > 1e-12 {
                    hits.push(InterferenceHit {
                        component_a: self.components[i].id.clone(),
                        component_b: self.components[j].id.clone(),
                        overlap_volume_m3: volume,
                        method: "transformed_aabb_pre_screen".into(),
                    });
                }
            }
        }
        hits
    }

    /// Bill of materials, grouped by part number. Missing masses are recorded
    /// as missing; the total is `None` when any component has no mass.
    pub fn bill_of_materials(&self) -> Result<BomReport, AssemblyError> {
        let mut groups: BTreeMap<String, Vec<&AssemblyComponent>> = BTreeMap::new();
        for component in &self.components {
            let key = if component.part_number.trim().is_empty() {
                format!("<unnamed:{}>", component.name)
            } else {
                component.part_number.clone()
            };
            groups.entry(key).or_default().push(component);
        }
        let mut rows = Vec::with_capacity(groups.len());
        let mut total = 0.0_f64;
        let mut all_mass_known = true;
        let mut missing = 0usize;
        for (part_number, components) in groups {
            let first = components[0];
            for other in &components[1..] {
                if other.name != first.name {
                    return Err(AssemblyError::BomConflict {
                        part_number: part_number.clone(),
                        reason: format!(
                            "components '{}' and '{}' share the part number but have different names ('{}' vs '{}')",
                            first.id, other.id, first.name, other.name
                        ),
                    });
                }
                if other.material != first.material {
                    return Err(AssemblyError::BomConflict {
                        part_number: part_number.clone(),
                        reason: format!(
                            "components '{}' and '{}' share the part number but have different materials",
                            first.id, other.id
                        ),
                    });
                }
                if let (Some(a), Some(b)) = (first.mass_kg, other.mass_kg) {
                    if (a - b).abs() > 1e-9 * a.abs().max(b.abs()).max(1.0) {
                        return Err(AssemblyError::BomConflict {
                            part_number: part_number.clone(),
                            reason: format!(
                                "components '{}' and '{}' share the part number but have different masses ({a} vs {b} kg)",
                                first.id, other.id
                            ),
                        });
                    }
                }
            }
            let mass = first.mass_kg;
            let quantity = components.len();
            let total_mass = mass.map(|m| m * quantity as f64);
            match total_mass {
                Some(m) => total += m,
                None => {
                    all_mass_known = false;
                    missing += quantity;
                }
            }
            rows.push(BomRow {
                part_number,
                name: first.name.clone(),
                quantity,
                component_ids: components.iter().map(|c| c.id.clone()).collect(),
                material: first.material.clone(),
                mass_each_kg: mass,
                total_mass_kg: total_mass,
            });
        }
        Ok(BomReport {
            rows,
            total_mass_kg: if all_mass_known { Some(total) } else { None },
            components_without_mass: missing,
            note: if all_mass_known {
                "mass total is the sum of component masses supplied by the caller (not weighed by the CAD kernel)".into()
            } else {
                format!(
                    "{missing} component(s) have no supplied mass; total_mass_kg is reported as null, not as a partial sum"
                )
            },
        })
    }

    /// Display-only exploded transforms. The document itself is not modified.
    pub fn exploded_view(&self, distance_m: f64) -> Result<ExplodedView, AssemblyError> {
        if !distance_m.is_finite() || distance_m < 0.0 {
            return Err(AssemblyError::InvalidMate {
                mate: "<exploded>".into(),
                field: "distance_m",
                reason: format!("must be finite and non-negative, got {distance_m}"),
            });
        }
        let mut centre = [0.0_f64; 3];
        let boxes: Vec<([f64; 3], [f64; 3])> =
            self.components.iter().map(|c| c.world_aabb()).collect();
        for (min, max) in &boxes {
            for axis in 0..3 {
                centre[axis] += 0.5 * (min[axis] + max[axis]);
            }
        }
        if !self.components.is_empty() {
            let count = self.components.len() as f64;
            for value in &mut centre {
                *value /= count;
            }
        }
        let mut items = Vec::with_capacity(self.components.len());
        for (component, (min, max)) in self.components.iter().zip(&boxes) {
            let c = [
                0.5 * (min[0] + max[0]),
                0.5 * (min[1] + max[1]),
                0.5 * (min[2] + max[2]),
            ];
            let mut direction = sub(c, centre);
            let len = (direction[0] * direction[0]
                + direction[1] * direction[1]
                + direction[2] * direction[2])
                .sqrt();
            if len <= 1e-12 {
                direction = [0.0, 1.0, 0.0];
            } else {
                direction = [direction[0] / len, direction[1] / len, direction[2] / len];
            }
            let mut translation = component.transform.translation_m;
            for axis in 0..3 {
                translation[axis] += direction[axis] * distance_m;
            }
            items.push(ExplodedComponent {
                id: component.id.clone(),
                translation_m: translation,
                rotation_deg: component.transform.rotation_deg,
            });
        }
        Ok(ExplodedView {
            distance_m,
            components: items,
            note: "display transforms only; the assembly document is unchanged".into(),
        })
    }
}

/// Result of the mate solver.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct MateSolveReport {
    pub converged: bool,
    pub iterations: usize,
    pub residual_norm: f64,
    pub max_residual: f64,
    /// Rank of the constraint Jacobian at the solution.
    pub rank: usize,
    /// Remaining degrees of freedom among ungrounded components.
    pub dof: usize,
    pub redundant_equations: usize,
    pub over_constrained: bool,
    pub variables: usize,
    pub equations: usize,
    pub transforms: Vec<RigidTransform>,
    pub warnings: Vec<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct InterferenceHit {
    pub component_a: String,
    pub component_b: String,
    pub overlap_volume_m3: f64,
    pub method: String,
}

/// Exact narrow-phase triangle-BVH collision result between two component meshes.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ExactInterferenceHit {
    pub component_a: String,
    pub component_b: String,
    pub colliding_triangle_pairs: usize,
    pub method: String,
}

/// Triangle mesh in world coordinates for narrow-phase interference checks.
#[derive(Debug, Clone)]
pub struct WorldTriMesh {
    pub component_id: String,
    pub vertices: Vec<[f64; 3]>,
    pub triangles: Vec<[usize; 3]>,
}

#[derive(Debug, Clone)]
struct TriBvhNode {
    min: [f64; 3],
    max: [f64; 3],
    left: Option<usize>,
    right: Option<usize>,
    tris: Vec<usize>,
}

fn tri_aabb(verts: &[[f64; 3]], t: [usize; 3]) -> ([f64; 3], [f64; 3]) {
    let mut mn = verts[t[0]];
    let mut mx = verts[t[0]];
    for &idx in &t[1..] {
        for ax in 0..3 {
            mn[ax] = mn[ax].min(verts[idx][ax]);
            mx[ax] = mx[ax].max(verts[idx][ax]);
        }
    }
    (mn, mx)
}

fn aabb_overlap(a_min: [f64; 3], a_max: [f64; 3], b_min: [f64; 3], b_max: [f64; 3]) -> bool {
    a_min[0] <= b_max[0]
        && a_max[0] >= b_min[0]
        && a_min[1] <= b_max[1]
        && a_max[1] >= b_min[1]
        && a_min[2] <= b_max[2]
        && a_max[2] >= b_min[2]
}

fn build_tri_bvh(
    verts: &[[f64; 3]],
    tris: &[[usize; 3]],
    mut indices: Vec<usize>,
    nodes: &mut Vec<TriBvhNode>,
) -> usize {
    let mut mn = [f64::INFINITY; 3];
    let mut mx = [f64::NEG_INFINITY; 3];
    for &ti in &indices {
        let (tmin, tmax) = tri_aabb(verts, tris[ti]);
        for ax in 0..3 {
            mn[ax] = mn[ax].min(tmin[ax]);
            mx[ax] = mx[ax].max(tmax[ax]);
        }
    }
    if indices.len() <= 8 {
        let id = nodes.len();
        nodes.push(TriBvhNode {
            min: mn,
            max: mx,
            left: None,
            right: None,
            tris: indices,
        });
        return id;
    }
    let ext = [mx[0] - mn[0], mx[1] - mn[1], mx[2] - mn[2]];
    let axis = if ext[1] > ext[0] && ext[1] >= ext[2] {
        1
    } else if ext[2] > ext[0] {
        2
    } else {
        0
    };
    indices.sort_by(|&a, &b| {
        let ca = (verts[tris[a][0]][axis] + verts[tris[a][1]][axis] + verts[tris[a][2]][axis]) / 3.0;
        let cb = (verts[tris[b][0]][axis] + verts[tris[b][1]][axis] + verts[tris[b][2]][axis]) / 3.0;
        ca.total_cmp(&cb)
    });
    let mid = indices.len() / 2;
    let right_idx = indices.split_off(mid);
    let left_id = build_tri_bvh(verts, tris, indices, nodes);
    let right_id = build_tri_bvh(verts, tris, right_idx, nodes);
    let id = nodes.len();
    nodes.push(TriBvhNode {
        min: mn,
        max: mx,
        left: Some(left_id),
        right: Some(right_id),
        tris: Vec::new(),
    });
    id
}

#[inline]
fn vsub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
#[inline]
fn vdot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
#[inline]
fn vcross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// Möller-style segment vs triangle intersection (used symmetrically for exact
/// 3D non-coplanar triangle-triangle collision detection).
fn seg_intersects_tri(p0: [f64; 3], p1: [f64; 3], t0: [f64; 3], t1: [f64; 3], t2: [f64; 3]) -> bool {
    let dir = vsub(p1, p0);
    let e1 = vsub(t1, t0);
    let e2 = vsub(t2, t0);
    let h = vcross(dir, e2);
    let a = vdot(e1, h);
    if a.abs() <= 1e-14 {
        return false;
    }
    let f = 1.0 / a;
    let s = vsub(p0, t0);
    let u = f * vdot(s, h);
    if !(0.0..=1.0).contains(&u) {
        return false;
    }
    let q = vcross(s, e1);
    let v = f * vdot(dir, q);
    if v < 0.0 || u + v > 1.0 {
        return false;
    }
    let t = f * vdot(e2, q);
    (0.0..=1.0).contains(&t)
}

/// Exact narrow-phase 3D triangle-triangle intersection test (symmetric edge-
/// face piercing test; fast-rejects via plane half-space separation).
pub fn triangles_intersect_exact(a: [[f64; 3]; 3], b: [[f64; 3]; 3]) -> bool {
    let nb = vcross(vsub(b[1], b[0]), vsub(b[2], b[0]));
    let da = [
        vdot(nb, vsub(a[0], b[0])),
        vdot(nb, vsub(a[1], b[0])),
        vdot(nb, vsub(a[2], b[0])),
    ];
    if (da[0] > 0.0 && da[1] > 0.0 && da[2] > 0.0) || (da[0] < 0.0 && da[1] < 0.0 && da[2] < 0.0) {
        return false;
    }
    let na = vcross(vsub(a[1], a[0]), vsub(a[2], a[0]));
    let db = [
        vdot(na, vsub(b[0], a[0])),
        vdot(na, vsub(b[1], a[0])),
        vdot(na, vsub(b[2], a[0])),
    ];
    if (db[0] > 0.0 && db[1] > 0.0 && db[2] > 0.0) || (db[0] < 0.0 && db[1] < 0.0 && db[2] < 0.0) {
        return false;
    }
    for (p, q) in [(a[0], a[1]), (a[1], a[2]), (a[2], a[0])] {
        if seg_intersects_tri(p, q, b[0], b[1], b[2]) {
            return true;
        }
    }
    for (p, q) in [(b[0], b[1]), (b[1], b[2]), (b[2], b[0])] {
        if seg_intersects_tri(p, q, a[0], a[1], a[2]) {
            return true;
        }
    }
    false
}

fn count_bvh_tri_hits(
    nodes_a: &[TriBvhNode],
    id_a: usize,
    mesh_a: &WorldTriMesh,
    nodes_b: &[TriBvhNode],
    id_b: usize,
    mesh_b: &WorldTriMesh,
) -> usize {
    let na = &nodes_a[id_a];
    let nb = &nodes_b[id_b];
    if !aabb_overlap(na.min, na.max, nb.min, nb.max) {
        return 0;
    }
    match (na.left, na.right, nb.left, nb.right) {
        (None, None, None, None) => {
            let mut hits = 0usize;
            for &ta in &na.tris {
                let ia = mesh_a.triangles[ta];
                let pa = [
                    mesh_a.vertices[ia[0]],
                    mesh_a.vertices[ia[1]],
                    mesh_a.vertices[ia[2]],
                ];
                for &tb in &nb.tris {
                    let ib = mesh_b.triangles[tb];
                    let pb = [
                        mesh_b.vertices[ib[0]],
                        mesh_b.vertices[ib[1]],
                        mesh_b.vertices[ib[2]],
                    ];
                    if triangles_intersect_exact(pa, pb) {
                        hits += 1;
                    }
                }
            }
            hits
        }
        (Some(la), Some(ra), _, _) if nb.left.is_none() => {
            count_bvh_tri_hits(nodes_a, la, mesh_a, nodes_b, id_b, mesh_b)
                + count_bvh_tri_hits(nodes_a, ra, mesh_a, nodes_b, id_b, mesh_b)
        }
        (_, _, Some(lb), Some(rb)) if na.left.is_none() => {
            count_bvh_tri_hits(nodes_a, id_a, mesh_a, nodes_b, lb, mesh_b)
                + count_bvh_tri_hits(nodes_a, id_a, mesh_a, nodes_b, rb, mesh_b)
        }
        (Some(la), Some(ra), Some(lb), Some(rb)) => {
            count_bvh_tri_hits(nodes_a, la, mesh_a, nodes_b, lb, mesh_b)
                + count_bvh_tri_hits(nodes_a, la, mesh_a, nodes_b, rb, mesh_b)
                + count_bvh_tri_hits(nodes_a, ra, mesh_a, nodes_b, lb, mesh_b)
                + count_bvh_tri_hits(nodes_a, ra, mesh_a, nodes_b, rb, mesh_b)
        }
        _ => 0,
    }
}

/// Exact narrow-phase triangle-BVH interference check across world-space
/// component meshes (eliminates AABB false positives on nested/L-shaped parts).
pub fn check_exact_triangle_interference(meshes: &[WorldTriMesh]) -> Vec<ExactInterferenceHit> {
    let mut bvhs: Vec<(Vec<TriBvhNode>, Option<usize>)> = Vec::with_capacity(meshes.len());
    for m in meshes {
        if m.triangles.is_empty() {
            bvhs.push((Vec::new(), None));
        } else {
            let mut nodes = Vec::new();
            let root = build_tri_bvh(
                &m.vertices,
                &m.triangles,
                (0..m.triangles.len()).collect(),
                &mut nodes,
            );
            bvhs.push((nodes, Some(root)));
        }
    }
    let mut hits = Vec::new();
    for i in 0..meshes.len() {
        let Some(root_i) = bvhs[i].1 else { continue };
        for j in (i + 1)..meshes.len() {
            let Some(root_j) = bvhs[j].1 else { continue };
            let pairs = count_bvh_tri_hits(&bvhs[i].0, root_i, &meshes[i], &bvhs[j].0, root_j, &meshes[j]);
            if pairs > 0 {
                hits.push(ExactInterferenceHit {
                    component_a: meshes[i].component_id.clone(),
                    component_b: meshes[j].component_id.clone(),
                    colliding_triangle_pairs: pairs,
                    method: "exact_triangle_bvh".into(),
                });
            }
        }
    }
    hits
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct BomRow {
    pub part_number: String,
    pub name: String,
    pub quantity: usize,
    pub component_ids: Vec<String>,
    pub material: Option<String>,
    pub mass_each_kg: Option<f64>,
    pub total_mass_kg: Option<f64>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct BomReport {
    pub rows: Vec<BomRow>,
    pub total_mass_kg: Option<f64>,
    pub components_without_mass: usize,
    pub note: String,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ExplodedComponent {
    pub id: String,
    pub translation_m: [f64; 3],
    pub rotation_deg: [f64; 3],
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ExplodedView {
    pub distance_m: f64,
    pub components: Vec<ExplodedComponent>,
    pub note: String,
}

fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn scale(a: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn norm(a: [f64; 3]) -> f64 {
    dot(a, a).sqrt()
}

fn normalize(a: [f64; 3]) -> [f64; 3] {
    let n = norm(a);
    if n <= 1e-300 {
        a
    } else {
        scale(a, 1.0 / n)
    }
}

fn anchor_world(t: &RigidTransform, local: [f64; 3]) -> [f64; 3] {
    t.transform_point(local)
}

fn axis_world(t: &RigidTransform, local: [f64; 3]) -> [f64; 3] {
    normalize(t.rotate_vector(local))
}

fn mate_residuals(
    kind: &MateKind,
    transforms: &[RigidTransform],
    out: &mut Vec<f64>,
) -> Result<(), AssemblyError> {
    let _ = add; // keep small helpers available for readers/tests
    match *kind {
        MateKind::Coincident {
            a,
            b,
            anchor_a_m,
            anchor_b_m,
            offset_m,
        } => {
            let pa = anchor_world(&transforms[a], anchor_a_m);
            let pb = anchor_world(&transforms[b], anchor_b_m);
            let d = sub(pa, pb);
            out.extend_from_slice(&[d[0] - offset_m, d[1], d[2]]);
        }
        MateKind::Concentric {
            a,
            b,
            anchor_a_m,
            anchor_b_m,
        } => {
            let pa = anchor_world(&transforms[a], anchor_a_m);
            let pb = anchor_world(&transforms[b], anchor_b_m);
            let d = sub(pa, pb);
            out.extend_from_slice(&[d[1], d[2]]);
        }
        MateKind::Distance {
            a,
            b,
            axis,
            distance_m,
            anchor_a_m,
            anchor_b_m,
            ..
        } => {
            let pa = anchor_world(&transforms[a], anchor_a_m);
            let pb = anchor_world(&transforms[b], anchor_b_m);
            let ax = axis_world(&transforms[a], axis);
            out.push(dot(sub(pa, pb), ax) - distance_m);
        }
        MateKind::Parallel {
            a,
            b,
            axis_a,
            axis_b,
        } => {
            let aa = axis_world(&transforms[a], axis_a);
            let ab = axis_world(&transforms[b], axis_b);
            let c = cross(aa, ab);
            out.extend_from_slice(&c);
        }
        MateKind::Perpendicular {
            a,
            b,
            axis_a,
            axis_b,
        } => {
            let aa = axis_world(&transforms[a], axis_a);
            let ab = axis_world(&transforms[b], axis_b);
            out.push(dot(aa, ab));
        }
        MateKind::Tangent {
            a,
            b,
            anchor_a_m,
            anchor_b_m,
            radius_sum_m,
        } => {
            let pa = anchor_world(&transforms[a], anchor_a_m);
            let pb = anchor_world(&transforms[b], anchor_b_m);
            out.push(norm(sub(pa, pb)) - radius_sum_m);
        }
        MateKind::Angle {
            a,
            b,
            axis_a,
            axis_b,
            angle_deg,
            ..
        } => {
            let aa = axis_world(&transforms[a], axis_a);
            let ab = axis_world(&transforms[b], axis_b);
            out.push(dot(aa, ab) - angle_deg.to_radians().cos());
        }
        MateKind::Fixed { .. } => {}
        MateKind::Symmetry {
            a,
            b,
            plane_origin_m,
            plane_normal,
            anchor_a_m,
            anchor_b_m,
        } => {
            let pa = anchor_world(&transforms[a], anchor_a_m);
            let pb = anchor_world(&transforms[b], anchor_b_m);
            let n = normalize(plane_normal);
            let signed = dot(sub(pa, plane_origin_m), n);
            let mirrored = sub(pa, scale(n, 2.0 * signed));
            let d = sub(mirrored, pb);
            out.extend_from_slice(&d);
        }
        MateKind::Width {
            a,
            b,
            normal,
            anchor_a_m,
            anchor_b_m,
            width_m,
        } => {
            let pa = anchor_world(&transforms[a], anchor_a_m);
            let pb = anchor_world(&transforms[b], anchor_b_m);
            let n = normalize(transforms[a].rotate_vector(normal));
            out.push(dot(sub(pb, pa), n) - width_m);
        }
        MateKind::Gear { a, b, ratio } => {
            out.push(transforms[a].rotation_deg[2] - ratio * transforms[b].rotation_deg[2]);
        }
        MateKind::RackPinion {
            a,
            b,
            pitch_radius_m,
        } => {
            out.push(
                transforms[a].translation_m[0]
                    - pitch_radius_m * transforms[b].rotation_deg[2].to_radians(),
            );
        }
        MateKind::Screw { a, b, pitch_m } => {
            let delta_z = transforms[b].translation_m[2] - transforms[a].translation_m[2];
            let lead =
                pitch_m * transforms[a].rotation_deg[2].to_radians() / (2.0 * std::f64::consts::PI);
            out.push(delta_z - lead);
        }
        MateKind::Universal {
            a,
            b,
            axis_a,
            axis_b,
            angle_deg,
        } => {
            let aa = axis_world(&transforms[a], axis_a);
            let ab = axis_world(&transforms[b], axis_b);
            out.push(dot(aa, ab) - angle_deg.to_radians().cos());
        }
    }
    Ok(())
}

/// Solves a small dense square system `A x = b` with partial pivoting.
fn solve_linear(a: &mut [Vec<f64>], b: &[f64]) -> Result<Vec<f64>, AssemblyError> {
    let n = b.len();
    if a.len() != n || a.iter().any(|row| row.len() != n) {
        return Err(AssemblyError::LinearSolve(
            "matrix and right-hand side dimensions disagree".into(),
        ));
    }
    let mut rhs = b.to_vec();
    for col in 0..n {
        let mut pivot = col;
        let mut pivot_abs = a[col][col].abs();
        for (row, row_slice) in a.iter().enumerate().skip(col + 1) {
            let v = row_slice[col].abs();
            if v > pivot_abs {
                pivot_abs = v;
                pivot = row;
            }
        }
        if pivot_abs <= 1e-18 || !pivot_abs.is_finite() {
            return Err(AssemblyError::LinearSolve(format!(
                "singular normal-equation matrix at column {col} (pivot {pivot_abs:.3e})"
            )));
        }
        if pivot != col {
            a.swap(pivot, col);
            rhs.swap(pivot, col);
        }
        let diag = a[col][col];
        let pivot_row = a[col].clone();
        let pivot_rhs = rhs[col];
        for row in (col + 1)..n {
            let factor = a[row][col] / diag;
            if factor == 0.0 {
                continue;
            }
            for (k, value) in a[row].iter_mut().enumerate().skip(col) {
                *value -= factor * pivot_row[k];
            }
            rhs[row] -= factor * pivot_rhs;
        }
    }
    let mut x = vec![0.0_f64; n];
    for row in (0..n).rev() {
        let mut sum = rhs[row];
        for k in (row + 1)..n {
            sum -= a[row][k] * x[k];
        }
        x[row] = sum / a[row][row];
    }
    Ok(x)
}

/// Numerical rank of an m x n matrix by row echelon with partial pivoting.
fn matrix_rank(matrix: &[Vec<f64>]) -> usize {
    if matrix.is_empty() || matrix[0].is_empty() {
        return 0;
    }
    let rows = matrix.len();
    let cols = matrix[0].len();
    let mut a = matrix.to_vec();
    let scale = a
        .iter()
        .flat_map(|row| row.iter())
        .fold(0.0_f64, |acc, v| acc.max(v.abs()));
    let tol = 1e-8 * scale.max(1.0);
    let mut rank = 0usize;
    let mut row = 0usize;
    for col in 0..cols {
        if row >= rows {
            break;
        }
        let mut pivot = row;
        let mut best = a[row][col].abs();
        for (r, row_slice) in a.iter().enumerate().skip(row + 1) {
            let v = row_slice[col].abs();
            if v > best {
                best = v;
                pivot = r;
            }
        }
        if best <= tol {
            continue;
        }
        a.swap(row, pivot);
        let diag = a[row][col];
        let pivot_row = a[row].clone();
        for r_slice in a.iter_mut().skip(row + 1) {
            let factor = r_slice[col] / diag;
            if factor == 0.0 {
                continue;
            }
            for (k, value) in r_slice.iter_mut().enumerate().take(cols).skip(col) {
                *value -= factor * pivot_row[k];
            }
        }
        rank += 1;
        row += 1;
    }
    rank
}

#[cfg(test)]
mod tests {
    use super::*;

    fn box_component(doc: &mut AssemblyDocument, name: &str, part: &str) -> usize {
        let before = doc.components.len();
        doc.add_component(name, part, [-0.5, -0.5, -0.5], [0.5, 0.5, 0.5])
            .unwrap();
        assert_eq!(doc.components.len(), before + 1);
        doc.components.len() - 1
    }

    fn two_part_doc() -> (AssemblyDocument, usize, usize) {
        let mut doc = AssemblyDocument::new("fixture");
        let a = box_component(&mut doc, "base", "P-100");
        let b = box_component(&mut doc, "slider", "P-200");
        doc.components[a].grounded = true;
        doc.components[a].transform.translation_m = [0.0, 0.0, 0.0];
        doc.components[b].transform.translation_m = [5.0, 0.0, 0.0];
        (doc, a, b)
    }

    #[test]
    fn assembly_round_trip_preserves_hash_and_mates() {
        let (mut doc, a, b) = two_part_doc();
        doc.components[b].mass_kg = Some(1.25);
        doc.components[b].material = Some("Al 7075-T6".into());
        doc.add_mate(MateKind::Coincident {
            a,
            b,
            anchor_a_m: [0.5, 0.0, 0.0],
            anchor_b_m: [-0.5, 0.0, 0.0],
            offset_m: 0.0,
        })
        .unwrap();
        let json = doc.to_json_pretty().unwrap();
        let back = AssemblyDocument::from_json_str(&json).unwrap();
        assert_eq!(back.document_hash(), doc.document_hash());
        assert_eq!(back.mates.len(), 1);
        assert_eq!(back.mates[0].id, "mate-0001");
    }

    #[test]
    fn hierarchy_parent_must_exist_and_no_cycles() {
        let (mut doc, a, b) = two_part_doc();
        doc.components[b].parent = Some("missing".into());
        assert!(matches!(
            doc.validate(),
            Err(AssemblyError::UnknownParent { .. })
        ));
        doc.components[b].parent = Some(doc.components[a].id.clone());
        doc.components[a].parent = Some(doc.components[b].id.clone());
        assert!(matches!(
            doc.validate(),
            Err(AssemblyError::HierarchyCycle(_))
        ));
    }

    #[test]
    fn coincident_and_distance_mates_solve_to_the_requested_separation() {
        let (mut doc, a, b) = two_part_doc();
        doc.add_mate(MateKind::Coincident {
            a,
            b,
            anchor_a_m: [0.5, 0.0, 0.0],
            anchor_b_m: [-0.5, 0.0, 0.0],
            offset_m: 0.0,
        })
        .unwrap();
        doc.add_mate(MateKind::Distance {
            a,
            b,
            axis: [1.0, 0.0, 0.0],
            distance_m: 2.0,
            anchor_a_m: [0.5, 0.0, 0.0],
            anchor_b_m: [-0.5, 0.0, 0.0],
            limit_m: Some(MateLimit { min: 0.0, max: 3.0 }),
        })
        .unwrap();
        let report = doc.solve().unwrap();
        // Coincident sets anchor_a.x - anchor_b.x = 0 and Distance asks for 2 m
        // along +X, which is inconsistent. The solver must report that, never
        // claim convergence. (A single distance mate is solved below.)
        assert!(!report.converged);
        assert!(report.over_constrained);
        assert!(!report.warnings.is_empty());

        // A consistent single distance mate: anchor_a.x - anchor_b.x = 2 m.
        let mut doc2 = doc.clone();
        doc2.mates.clear();
        doc2.components[b].transform.translation_m = [5.0, 0.0, 0.0];
        doc2.add_mate(MateKind::Distance {
            a,
            b,
            axis: [1.0, 0.0, 0.0],
            distance_m: 2.0,
            anchor_a_m: [0.0, 0.0, 0.0],
            anchor_b_m: [0.0, 0.0, 0.0],
            limit_m: None,
        })
        .unwrap();
        let solved = doc2.solve().unwrap();
        assert!(solved.converged, "{solved:?}");
        // a at x=0, anchor_a - anchor_b = 2 => b at x = -2.
        assert!((doc2.components[b].transform.translation_m[0] + 2.0).abs() < 1e-6);
        assert_eq!(
            solved.dof, 5,
            "one translation constrained, five DOF remain"
        );
    }

    #[test]
    fn fixed_grounding_and_conflicting_mate_are_reported_as_over_constrained() {
        let (mut doc, a, b) = two_part_doc();
        doc.components[a].grounded = false;
        doc.add_mate(MateKind::Fixed { part: a }).unwrap();
        doc.add_mate(MateKind::Coincident {
            a,
            b,
            anchor_a_m: [0.0, 0.0, 0.0],
            anchor_b_m: [0.0, 0.0, 0.0],
            offset_m: 0.0,
        })
        .unwrap();
        let report = doc.solve().unwrap();
        assert!(report.converged, "{report:?}");
        assert!((doc.components[b].transform.translation_m[0]).abs() < 1e-6);

        // Add a conflicting mate: the grounded part cannot satisfy both.
        doc.add_mate(MateKind::Distance {
            a,
            b,
            axis: [1.0, 0.0, 0.0],
            distance_m: 3.0,
            anchor_a_m: [0.0; 3],
            anchor_b_m: [0.0; 3],
            limit_m: None,
        })
        .unwrap();
        // Ground b too so neither side can move.
        doc.components[b].grounded = true;
        doc.components[b].transform.translation_m = [0.0; 3];
        let report = doc.solve().unwrap();
        assert!(!report.converged);
        assert!(report.over_constrained, "{report:?}");
    }

    #[test]
    fn redundant_consistent_mates_keep_dof_and_are_reported() {
        let (mut doc, a, b) = two_part_doc();
        for _ in 0..2 {
            doc.add_mate(MateKind::Distance {
                a,
                b,
                axis: [1.0, 0.0, 0.0],
                distance_m: 1.0,
                anchor_a_m: [0.0; 3],
                anchor_b_m: [0.0; 3],
                limit_m: None,
            })
            .unwrap();
        }
        let report = doc.solve().unwrap();
        assert!(report.converged, "{report:?}");
        assert_eq!(report.equations, 2);
        assert_eq!(report.rank, 1);
        assert_eq!(report.redundant_equations, 1);
        assert_eq!(report.dof, 5);
        assert!(!report.over_constrained);
    }

    #[test]
    fn gear_rack_pinion_screw_and_universal_mates_have_solvable_residuals() {
        let (mut doc, a, b) = two_part_doc();
        doc.components[b].transform = RigidTransform {
            translation_m: [0.0, 0.0, 0.0],
            rotation_deg: [0.0, 0.0, 15.0],
        };
        doc.add_mate(MateKind::Gear { a, b, ratio: 2.0 }).unwrap();
        let report = doc.solve().unwrap();
        assert!(report.converged, "{report:?}");
        assert!(doc.components[b].transform.rotation_deg[2].abs() < 1e-6);

        let mut doc2 = doc.clone();
        doc2.mates.clear();
        // Let the rack translate while the pinion is grounded at 40 deg.
        doc2.components[a].grounded = false;
        doc2.components[b].grounded = true;
        doc2.components[b].transform.rotation_deg = [0.0, 0.0, 40.0];
        doc2.add_mate(MateKind::RackPinion {
            a,
            b,
            pitch_radius_m: 0.1,
        })
        .unwrap();
        let rep2 = doc2.solve().unwrap();
        assert!(rep2.converged, "{rep2:?}");
        let expected = 0.1 * 40.0_f64.to_radians();
        assert!((doc2.components[a].transform.translation_m[0] - expected).abs() < 1e-6);

        let mut doc3 = two_part_doc().0;
        doc3.components[b].transform.translation_m = [0.0, 0.0, 0.5];
        doc3.add_mate(MateKind::Screw {
            a,
            b,
            pitch_m: 0.01,
        })
        .unwrap();
        let rep3 = doc3.solve().unwrap();
        assert!(rep3.converged, "{rep3:?}");

        let mut doc4 = two_part_doc().0;
        doc4.components[b].transform.rotation_deg = [0.0, 0.0, 90.0];
        doc4.add_mate(MateKind::Universal {
            a,
            b,
            axis_a: [1.0, 0.0, 0.0],
            axis_b: [1.0, 0.0, 0.0],
            angle_deg: 0.0,
        })
        .unwrap();
        let rep4 = doc4.solve().unwrap();
        assert!(rep4.converged, "{rep4:?}");
    }

    #[test]
    fn interference_is_a_transformed_aabb_prescreen() {
        let (mut doc, _a, b) = two_part_doc();
        doc.components[b].transform.translation_m = [0.25, 0.0, 0.0];
        let hits = doc.check_interference();
        assert_eq!(hits.len(), 1);
        assert!((hits[0].overlap_volume_m3 - 0.75).abs() < 1e-9);
        assert_eq!(hits[0].method, "transformed_aabb_pre_screen");
        doc.components[b].transform.translation_m = [4.0, 0.0, 0.0];
        assert!(doc.check_interference().is_empty());
    }

    #[test]
    fn bom_groups_quantities_and_reports_missing_mass_as_null() {
        let mut doc = AssemblyDocument::new("bom");
        let a1 = doc
            .add_component("bolt", "B-1", [0.0; 3], [1.0; 3])
            .unwrap();
        doc.components[0].mass_kg = Some(0.02);
        let a2 = doc
            .add_component("bolt", "B-1", [0.0; 3], [1.0; 3])
            .unwrap();
        doc.components[1].mass_kg = Some(0.02);
        doc.add_component("nut", "N-1", [0.0; 3], [1.0; 3]).unwrap();
        let bom = doc.bill_of_materials().unwrap();
        assert_eq!(bom.rows.len(), 2);
        let bolt = bom.rows.iter().find(|r| r.part_number == "B-1").unwrap();
        assert_eq!(bolt.quantity, 2);
        assert_eq!(bolt.component_ids, vec![a1, a2]);
        assert_eq!(bom.total_mass_kg, None, "nut mass unknown must not be 0");
        assert_eq!(bom.components_without_mass, 1);
        doc.components[2].mass_kg = Some(0.01);
        let bom = doc.bill_of_materials().unwrap();
        assert!((bom.total_mass_kg.unwrap() - 0.05).abs() < 1e-12);
    }

    #[test]
    fn exploded_view_is_display_only_and_document_is_unchanged() {
        let (doc, _a, b) = two_part_doc();
        let before = doc.document_hash();
        let view = doc.exploded_view(1.0).unwrap();
        assert_eq!(view.components.len(), 2);
        assert_eq!(doc.document_hash(), before);
        let moved = &view.components[b];
        assert!(moved.translation_m[0] > doc.components[b].transform.translation_m[0]);
        assert_eq!(
            view.note,
            "display transforms only; the assembly document is unchanged"
        );
    }

    #[test]
    fn invalid_mate_values_are_refused_by_name() {
        let (mut doc, a, b) = two_part_doc();
        let err = doc
            .add_mate(MateKind::Distance {
                a,
                b,
                axis: [0.0, 0.0, 0.0],
                distance_m: 1.0,
                anchor_a_m: [0.0; 3],
                anchor_b_m: [0.0; 3],
                limit_m: None,
            })
            .unwrap_err();
        assert!(matches!(
            err,
            AssemblyError::InvalidMate { field: "axis", .. }
        ));
        let err = doc
            .add_mate(MateKind::Coincident {
                a,
                b: 99,
                anchor_a_m: [0.0; 3],
                anchor_b_m: [0.0; 3],
                offset_m: 0.0,
            })
            .unwrap_err();
        assert!(matches!(
            err,
            AssemblyError::ComponentOutOfRange { index: 99, .. }
        ));
        let err = AssemblyDocument::from_json_str(r#"{"schema_version":"9.0.0","name":"x"}"#)
            .unwrap_err();
        assert!(matches!(err, AssemblyError::UnsupportedSchema { .. }));
    }

    #[test]
    fn exact_triangle_bvh_separates_nested_l_brackets_and_catches_point_one_mm_penetration() {
        let make_box = |id: &str, mn: [f64; 3], mx: [f64; 3]| WorldTriMesh {
            component_id: id.into(),
            vertices: vec![
                [mn[0], mn[1], mn[2]],
                [mx[0], mn[1], mn[2]],
                [mx[0], mx[1], mn[2]],
                [mn[0], mx[1], mn[2]],
                [mn[0], mn[1], mx[2]],
                [mx[0], mn[1], mx[2]],
                [mx[0], mx[1], mx[2]],
                [mn[0], mx[1], mx[2]],
            ],
            triangles: vec![
                [0, 2, 1], [0, 3, 2],
                [4, 5, 6], [4, 6, 7],
                [0, 1, 5], [0, 5, 4],
                [2, 3, 7], [2, 7, 6],
                [0, 4, 7], [0, 7, 3],
                [1, 2, 6], [1, 6, 5],
            ],
        };
        // Component A is an L-bracket built from two boxes occupying [0,10]x[0,2] and [0,2]x[0,10].
        // Component B sits in the open pocket [3,9]x[3,9]: AABBs overlap completely,
        // but true geometry has a full 1 mm clearance -> ZERO exact triangle hits!
        let mut arm_a = make_box("L_bracket", [0.0, 0.0, 0.0], [0.10, 0.02, 0.02]);
        let arm_b = make_box("L_bracket", [0.0, 0.0, 0.0], [0.02, 0.10, 0.02]);
        let base_v = arm_a.vertices.len();
        arm_a.vertices.extend(arm_b.vertices);
        arm_a
            .triangles
            .extend(arm_b.triangles.into_iter().map(|t| [t[0] + base_v, t[1] + base_v, t[2] + base_v]));
        let nested_clear = make_box("block", [0.03, 0.03, 0.0], [0.09, 0.09, 0.02]);
        assert!(
            check_exact_triangle_interference(&[arm_a.clone(), nested_clear]).is_empty(),
            "nested non-touching L-bracket must produce zero exact hits"
        );
        // Move block down by 10.1 mm so it penetrates the horizontal arm by 0.1 mm.
        let nested_hit = make_box("block", [0.03, 0.0199, 0.0], [0.09, 0.09, 0.02]);
        let hits = check_exact_triangle_interference(&[arm_a, nested_hit]);
        assert_eq!(hits.len(), 1);
        assert_eq!(hits[0].method, "exact_triangle_bvh");
        assert!(hits[0].colliding_triangle_pairs > 0);
    }
}
