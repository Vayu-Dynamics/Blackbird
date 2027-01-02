// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Expanded 2D parametric sketcher (Milestone 2), additive to [`crate::sketch`].
//!
//! Entities: points, line segments, circles, arcs (centre/start/end points),
//! ellipses and spline control polylines. Constraints (20 kinds): coincident,
//! horizontal, vertical, parallel, perpendicular, collinear, tangent
//! (line–circle), concentric, equal radius, equal length, symmetric,
//! midpoint, point-on-line, distance X / Y / aligned, radius, diameter, angle
//! and fixed.
//!
//! The solver is Levenberg–Marquardt over the free point coordinates and
//! circle radii, with a finite-difference Jacobian and a rank-based mobility
//! count. The report separates under-constrained (free DOF), fully
//! constrained, redundant/over-constrained (more equations than independent
//! rows) and inconsistent (did not converge) states. Profile validation
//! traces closed loops from the line segments and classifies nesting depth
//! into outer boundary / hole loops.

use std::collections::HashMap;

use serde::{Deserialize, Serialize};
use thiserror::Error;

const LM_LAMBDA_MIN: f64 = 1e-12;
const LM_LAMBDA_MAX: f64 = 1e12;
const LM_MAX_DAMPING_TRIES: usize = 40;
const MIN_RELATIVE_PIVOT_TOL: f64 = 1e-12;
const LOOP_AREA_MIN_M2: f64 = 1e-12;
/// Orthonormality tolerance for a sketch plane frame (unit and perpendicular).
const PLANE_ORTHO_TOL: f64 = 1e-9;
/// Maximum distance of a world point from the sketch plane for `world_to_local`.
pub const PLANE_OFFSET_TOL_M: f64 = 1e-6;
/// Minimum line length accepted by profile validation (metres).
pub const LINE_MIN_LEN_M: f64 = 1e-12;
/// Relative tolerance on the two radii of an arc from its centre.
const ARC_RADIUS_TOL: f64 = 1e-9;

#[derive(Debug, Error)]
pub enum AdvSketchError {
    #[error("sketch: point id {0} not found")]
    UnknownPoint(usize),
    #[error("sketch: duplicate point id {0}")]
    DuplicatePoint(usize),
    #[error("sketch: circle index {index} out of range ({count} circle(s))")]
    UnknownCircle { index: usize, count: usize },
    #[error("sketch: constraint value '{field}' is invalid ({value})")]
    BadValue { field: String, value: f64 },
    #[error("sketch: constraint value '{field}' is not finite")]
    NonFinite { field: String },
    #[error("sketch: tolerance must be finite and positive (got {0})")]
    BadTolerance(f64),
    #[error("sketch: solver did not converge (residual {0:.3e})")]
    DidNotConverge(f64),
    #[error("sketch: solver stalled (residual {residual:.3e}, damping {damping:.3e})")]
    Stalled { residual: f64, damping: f64 },
    #[error("sketch profile is not closed: point {0} has {1} incident line segment(s)")]
    OpenProfile(usize, usize),
    #[error("sketch profile has a degenerate loop (|area| {0:.3e} m^2)")]
    DegenerateLoop(f64),
    #[error("sketch: spline needs at least 3 control points (got {0})")]
    BadSpline(usize),
    #[error("sketch: negative radius result on circle {0} ({1})")]
    NegativeRadius(usize, f64),
    #[error("sketch plane kind '{0}' is not one of xy, xz, yz, custom, face")]
    UnknownPlaneKind(String),
    #[error("sketch plane frame is invalid: {0}")]
    BadPlaneFrame(String),
    #[error("sketch plane attached to a face needs a non-empty persistent face reference")]
    FacePlaneWithoutReference,
    #[error(
        "world point is {offset_m:.3e} m off the sketch plane (limit {PLANE_OFFSET_TOL_M:.1e} m)"
    )]
    PointOffPlane { offset_m: f64 },
    #[error("sketch profile line {line} is zero-length")]
    ZeroLengthLine { line: usize },
    #[error("sketch profile has duplicate {kind} entities {a} and {b}")]
    DuplicateEntity { kind: String, a: usize, b: usize },
    #[error("sketch profile curves '{a}' and '{b}' intersect")]
    SelfIntersection { a: String, b: String },
    #[error("sketch that arc {arc} is invalid: {reason}")]
    InvalidArc { arc: usize, reason: String },
    #[error("sketch profile has unsupported {kind} entity {index}; only lines, arcs and circles form closed profiles")]
    UnsupportedProfileEntity { kind: String, index: usize },
    #[error(
        "sketch constraints {a} and {b} reference the same geometry with conflicting parameters"
    )]
    OverlappingContours { a: usize, b: usize },
    #[error("exact wire extraction refused: {0}")]
    ExactWireRefused(String),
    #[error("sketch: constraint id {0} not found")]
    UnknownConstraint(u64),
    #[error("sketch: geometry reference {0} cannot be deleted while constraint {1} uses it")]
    GeometryInUse(String, u64),
    #[error("sketch: geometry {0} cannot be deleted while {1} uses it")]
    GeometryReferenced(String, String),
}

/// Attachment of a 2-D sketch to a plane in world space.
///
/// The local sketch coordinates `(x, y)` map to world space through
/// `origin_m + x * x_axis + y * y_axis`. The frame axes must be unit length
/// and orthogonal. A `face` plane carries a persistent topological face
/// reference (`face_ref`) rather than a raw kernel index; resolving that
/// reference against a document is the document layer's job.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct SketchPlane {
    /// One of `xy`, `xz`, `yz`, `custom`, `face`.
    pub kind: String,
    #[serde(default)]
    pub origin_m: [f64; 3],
    #[serde(default = "plane_default_x")]
    pub x_axis: [f64; 3],
    #[serde(default = "plane_default_y")]
    pub y_axis: [f64; 3],
    #[serde(default)]
    pub face_ref: Option<String>,
}

fn plane_default_x() -> [f64; 3] {
    [1.0, 0.0, 0.0]
}

fn plane_default_y() -> [f64; 3] {
    [0.0, 1.0, 0.0]
}

impl Default for SketchPlane {
    fn default() -> Self {
        Self::xy()
    }
}

impl SketchPlane {
    pub fn xy() -> Self {
        Self {
            kind: "xy".to_string(),
            origin_m: [0.0, 0.0, 0.0],
            x_axis: [1.0, 0.0, 0.0],
            y_axis: [0.0, 1.0, 0.0],
            face_ref: None,
        }
    }

    pub fn xz() -> Self {
        Self {
            kind: "xz".to_string(),
            origin_m: [0.0, 0.0, 0.0],
            x_axis: [1.0, 0.0, 0.0],
            y_axis: [0.0, 0.0, 1.0],
            face_ref: None,
        }
    }

    pub fn yz() -> Self {
        Self {
            kind: "yz".to_string(),
            origin_m: [0.0, 0.0, 0.0],
            x_axis: [0.0, 1.0, 0.0],
            y_axis: [0.0, 0.0, 1.0],
            face_ref: None,
        }
    }

    /// A custom orthonormal frame; refused by name if the axes are not unit
    /// and orthogonal.
    pub fn custom(
        origin_m: [f64; 3],
        x_axis: [f64; 3],
        y_axis: [f64; 3],
    ) -> Result<Self, AdvSketchError> {
        Self::from_axes("custom", origin_m, x_axis, y_axis, None)
    }

    /// A plane attached to a persistent CAD face name.
    pub fn face(
        face_ref: impl Into<String>,
        origin_m: [f64; 3],
        x_axis: [f64; 3],
        y_axis: [f64; 3],
    ) -> Result<Self, AdvSketchError> {
        let name = face_ref.into();
        if name.trim().is_empty() {
            return Err(AdvSketchError::FacePlaneWithoutReference);
        }
        Self::from_axes("face", origin_m, x_axis, y_axis, Some(name))
    }

    pub fn from_axes(
        kind: &str,
        origin_m: [f64; 3],
        x_axis: [f64; 3],
        y_axis: [f64; 3],
        face_ref: Option<String>,
    ) -> Result<Self, AdvSketchError> {
        let plane = Self {
            kind: kind.to_string(),
            origin_m,
            x_axis,
            y_axis,
            face_ref,
        };
        plane.validate()?;
        Ok(plane)
    }

    pub fn validate(&self) -> Result<(), AdvSketchError> {
        if !matches!(self.kind.as_str(), "xy" | "xz" | "yz" | "custom" | "face") {
            return Err(AdvSketchError::UnknownPlaneKind(self.kind.clone()));
        }
        if self
            .origin_m
            .iter()
            .chain(self.x_axis.iter())
            .chain(self.y_axis.iter())
            .any(|v| !v.is_finite())
        {
            return Err(AdvSketchError::BadPlaneFrame(
                "origin and axes must be finite".to_string(),
            ));
        }
        let x_len = dot3(self.x_axis, self.x_axis).sqrt();
        let y_len = dot3(self.y_axis, self.y_axis).sqrt();
        if (x_len - 1.0).abs() > PLANE_ORTHO_TOL {
            return Err(AdvSketchError::BadPlaneFrame(format!(
                "x_axis length is {x_len:.6e}, expected 1"
            )));
        }
        if (y_len - 1.0).abs() > PLANE_ORTHO_TOL {
            return Err(AdvSketchError::BadPlaneFrame(format!(
                "y_axis length is {y_len:.6e}, expected 1"
            )));
        }
        let d = dot3(self.x_axis, self.y_axis);
        if d.abs() > PLANE_ORTHO_TOL {
            return Err(AdvSketchError::BadPlaneFrame(format!(
                "x_axis and y_axis are not orthogonal (dot {d:.6e})"
            )));
        }
        let builtin = match self.kind.as_str() {
            "xy" => Some(([1.0, 0.0, 0.0], [0.0, 1.0, 0.0])),
            "xz" => Some(([1.0, 0.0, 0.0], [0.0, 0.0, 1.0])),
            "yz" => Some(([0.0, 1.0, 0.0], [0.0, 0.0, 1.0])),
            _ => None,
        };
        if let Some((x, y)) = builtin {
            if !vec3_close(self.x_axis, x) || !vec3_close(self.y_axis, y) {
                return Err(AdvSketchError::BadPlaneFrame(format!(
                    "plane kind '{}' requires its canonical axes",
                    self.kind
                )));
            }
        }
        if self.kind == "face" && self.face_ref.as_deref().is_none_or(|r| r.trim().is_empty()) {
            return Err(AdvSketchError::FacePlaneWithoutReference);
        }
        Ok(())
    }

    /// Outward plane normal `x_axis x y_axis`.
    pub fn normal_m(&self) -> Result<[f64; 3], AdvSketchError> {
        self.validate()?;
        Ok(cross3(self.x_axis, self.y_axis))
    }

    /// Local sketch `(x, y)` to world `(X, Y, Z)` in metres.
    pub fn local_to_world(&self, p: [f64; 2]) -> Result<[f64; 3], AdvSketchError> {
        self.validate()?;
        if !p.iter().all(|v| v.is_finite()) {
            return Err(AdvSketchError::NonFinite {
                field: "local_point".to_string(),
            });
        }
        Ok([
            self.origin_m[0] + p[0] * self.x_axis[0] + p[1] * self.y_axis[0],
            self.origin_m[1] + p[0] * self.x_axis[1] + p[1] * self.y_axis[1],
            self.origin_m[2] + p[0] * self.x_axis[2] + p[1] * self.y_axis[2],
        ])
    }

    /// World point to local sketch coordinates. A point off the plane by more
    /// than [`PLANE_OFFSET_TOL_M`] is refused by name, not projected.
    pub fn world_to_local(&self, p: [f64; 3]) -> Result<[f64; 2], AdvSketchError> {
        let n = self.normal_m()?;
        if p.iter().any(|v| !v.is_finite()) {
            return Err(AdvSketchError::NonFinite {
                field: "world_point".to_string(),
            });
        }
        let d = [
            p[0] - self.origin_m[0],
            p[1] - self.origin_m[1],
            p[2] - self.origin_m[2],
        ];
        let offset = dot3(d, n).abs();
        if offset > PLANE_OFFSET_TOL_M {
            return Err(AdvSketchError::PointOffPlane { offset_m: offset });
        }
        Ok([dot3(d, self.x_axis), dot3(d, self.y_axis)])
    }

    /// The plane as a shared [`crate::plane_frame::PlaneFrame`] snapshot for
    /// a derived `ExtrudeWire` operation. The snapshot carries origin and
    /// axes only; a face-attached plane is not re-resolved later.
    pub fn frame(&self) -> crate::plane_frame::PlaneFrame {
        crate::plane_frame::PlaneFrame {
            origin_m: self.origin_m,
            x_axis: self.x_axis,
            y_axis: self.y_axis,
        }
    }

    /// True only for the XY plane at the origin with canonical axes.
    pub fn is_identity_xy(&self) -> bool {
        self.kind == "xy"
            && self.origin_m.iter().all(|v| v.abs() <= PLANE_ORTHO_TOL)
            && vec3_close(self.x_axis, [1.0, 0.0, 0.0])
            && vec3_close(self.y_axis, [0.0, 1.0, 0.0])
    }
}

fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn vec3_close(a: [f64; 3], b: [f64; 3]) -> bool {
    (a[0] - b[0]).abs() <= PLANE_ORTHO_TOL
        && (a[1] - b[1]).abs() <= PLANE_ORTHO_TOL
        && (a[2] - b[2]).abs() <= PLANE_ORTHO_TOL
}

fn default_true() -> bool {
    true
}

/// A persisted parameter of a constraint, for display and editing.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct ConstraintParameter {
    pub name: String,
    pub value: f64,
}

/// Stable identity and diagnostics for one constraint in `SketchProfile`.
///
/// `SketchProfile.constraints` keeps the bare `AdvancedConstraint` payload for
/// backward compatibility; `constraint_meta` is a parallel list (same order)
/// carrying the stable id, referenced geometry ids, parameter view, validity
/// and last error message. Legacy sketches without metadata get deterministic
/// ids (`index + 1`) from [`SketchProfile::constraint_ids`].
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct ConstraintMeta {
    pub id: u64,
    #[serde(default)]
    pub references: Vec<String>,
    #[serde(default)]
    pub parameters: Vec<ConstraintParameter>,
    #[serde(default = "default_true")]
    pub valid: bool,
    #[serde(default)]
    pub error: Option<String>,
}

impl ConstraintMeta {
    pub fn fresh(id: u64, constraint: &AdvancedConstraint) -> Self {
        Self {
            id,
            references: constraint.references(),
            parameters: constraint.parameters(),
            valid: true,
            error: None,
        }
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct AdvPoint {
    pub id: usize,
    pub x: f64,
    pub y: f64,
    pub fixed: bool,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct SketchCircle {
    pub center: usize,
    pub radius_m: f64,
    /// Construction geometry is excluded from closed-profile extraction.
    #[serde(default)]
    pub construction: bool,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SketchArc {
    pub center: usize,
    pub start: usize,
    pub end: usize,
    /// Construction geometry is excluded from closed-profile extraction.
    #[serde(default)]
    pub construction: bool,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct SketchEllipse {
    pub center: usize,
    pub rx_m: f64,
    pub ry_m: f64,
    #[serde(default)]
    pub construction: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct SketchSpline {
    pub control_points: Vec<usize>,
    pub closed: bool,
    #[serde(default)]
    pub construction: bool,
}

/// Line segments reference point ids. Segments are used by profile validation
/// and by the parallel/perpendicular/collinear/angle constraints.
pub type LineRef = [usize; 2];

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum AdvancedConstraint {
    Coincident {
        a: usize,
        b: usize,
    },
    Horizontal {
        a: usize,
        b: usize,
    },
    Vertical {
        a: usize,
        b: usize,
    },
    Parallel {
        line_a: LineRef,
        line_b: LineRef,
    },
    Perpendicular {
        line_a: LineRef,
        line_b: LineRef,
    },
    Collinear {
        a: usize,
        b: usize,
        c: usize,
    },
    TangentLineCircle {
        line: LineRef,
        circle: usize,
    },
    Concentric {
        circle_a: usize,
        circle_b: usize,
    },
    EqualRadius {
        circle_a: usize,
        circle_b: usize,
    },
    EqualLength {
        line_a: LineRef,
        line_b: LineRef,
    },
    Symmetric {
        a: usize,
        b: usize,
        axis: LineRef,
    },
    Midpoint {
        point: usize,
        a: usize,
        b: usize,
    },
    PointOnLine {
        point: usize,
        line: LineRef,
    },
    DistanceX {
        a: usize,
        b: usize,
        value_m: f64,
    },
    DistanceY {
        a: usize,
        b: usize,
        value_m: f64,
    },
    Distance {
        a: usize,
        b: usize,
        value_m: f64,
    },
    Radius {
        circle: usize,
        value_m: f64,
    },
    Diameter {
        circle: usize,
        value_m: f64,
    },
    Angle {
        line_a: LineRef,
        line_b: LineRef,
        value_deg: f64,
    },
    Fixed {
        point: usize,
        x_m: f64,
        y_m: f64,
    },
}

impl AdvancedConstraint {
    pub fn kind_name(&self) -> &'static str {
        match self {
            Self::Coincident { .. } => "coincident",
            Self::Horizontal { .. } => "horizontal",
            Self::Vertical { .. } => "vertical",
            Self::Parallel { .. } => "parallel",
            Self::Perpendicular { .. } => "perpendicular",
            Self::Collinear { .. } => "collinear",
            Self::TangentLineCircle { .. } => "tangent_line_circle",
            Self::Concentric { .. } => "concentric",
            Self::EqualRadius { .. } => "equal_radius",
            Self::EqualLength { .. } => "equal_length",
            Self::Symmetric { .. } => "symmetric",
            Self::Midpoint { .. } => "midpoint",
            Self::PointOnLine { .. } => "point_on_line",
            Self::DistanceX { .. } => "distance_x",
            Self::DistanceY { .. } => "distance_y",
            Self::Distance { .. } => "distance",
            Self::Radius { .. } => "radius",
            Self::Diameter { .. } => "diameter",
            Self::Angle { .. } => "angle",
            Self::Fixed { .. } => "fixed",
        }
    }

    /// Number of residual rows this constraint contributes.
    pub fn row_count(&self) -> usize {
        match self {
            Self::Coincident { .. }
            | Self::Concentric { .. }
            | Self::Symmetric { .. }
            | Self::Midpoint { .. }
            | Self::Fixed { .. } => 2,
            _ => 1,
        }
    }

    /// Stable descriptive identifiers of the geometry this constraint uses.
    pub fn references(&self) -> Vec<String> {
        let pt = |id: usize| format!("point:{id}");
        let ln = |line: &LineRef| format!("line:{}-{}", line[0], line[1]);
        let circ = |i: usize| format!("circle:{i}");
        match self {
            Self::Coincident { a, b }
            | Self::Horizontal { a, b }
            | Self::Vertical { a, b }
            | Self::DistanceX { a, b, .. }
            | Self::DistanceY { a, b, .. }
            | Self::Distance { a, b, .. } => vec![pt(*a), pt(*b)],
            Self::Parallel { line_a, line_b }
            | Self::Perpendicular { line_a, line_b }
            | Self::EqualLength { line_a, line_b }
            | Self::Angle { line_a, line_b, .. } => vec![ln(line_a), ln(line_b)],
            Self::Collinear { a, b, c } => vec![pt(*a), pt(*b), pt(*c)],
            Self::TangentLineCircle { line, circle } => vec![ln(line), circ(*circle)],
            Self::Concentric { circle_a, circle_b } | Self::EqualRadius { circle_a, circle_b } => {
                vec![circ(*circle_a), circ(*circle_b)]
            }
            Self::Symmetric { a, b, axis } => vec![pt(*a), pt(*b), ln(axis)],
            Self::Midpoint { point, a, b } => vec![pt(*point), pt(*a), pt(*b)],
            Self::PointOnLine { point, line } => vec![pt(*point), ln(line)],
            Self::Radius { circle, .. } | Self::Diameter { circle, .. } => vec![circ(*circle)],
            Self::Fixed { point, .. } => vec![pt(*point)],
        }
    }

    /// Numeric parameter view of this constraint (driving dimensions only).
    pub fn parameters(&self) -> Vec<ConstraintParameter> {
        let one = |name: &str, value: f64| {
            vec![ConstraintParameter {
                name: name.to_string(),
                value,
            }]
        };
        match self {
            Self::DistanceX { value_m, .. }
            | Self::DistanceY { value_m, .. }
            | Self::Distance { value_m, .. }
            | Self::Radius { value_m, .. }
            | Self::Diameter { value_m, .. } => one("value_m", *value_m),
            Self::Angle { value_deg, .. } => one("value_deg", *value_deg),
            Self::Fixed { x_m, y_m, .. } => vec![
                ConstraintParameter {
                    name: "x_m".to_string(),
                    value: *x_m,
                },
                ConstraintParameter {
                    name: "y_m".to_string(),
                    value: *y_m,
                },
            ],
            _ => Vec::new(),
        }
    }

    /// True when the constraint carries a driving numeric parameter.
    pub fn is_dimension(&self) -> bool {
        !self.parameters().is_empty()
    }
}

/// A constraint's residual diagnostic from the last solve.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct ConstraintDiagnostic {
    pub constraint_id: u64,
    pub kind: String,
    pub max_residual: f64,
    pub satisfied: bool,
    pub error: Option<String>,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct SketchProfile {
    /// Stable document identity (plan 12H §8.1), assigned by
    /// `CadDocument::upsert_sketch` when the sketch is linked to a feature.
    /// Empty for an unlinked editor sketch; omitted from JSON then, so
    /// pre-§8 documents keep their bytes and load with an empty id.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub id: String,
    pub points: Vec<AdvPoint>,
    pub lines: Vec<LineRef>,
    pub circles: Vec<SketchCircle>,
    pub arcs: Vec<SketchArc>,
    pub ellipses: Vec<SketchEllipse>,
    pub splines: Vec<SketchSpline>,
    pub constraints: Vec<AdvancedConstraint>,
    /// Construction line segments: used for constraints and display, excluded
    /// from closed-profile validation and exact-wire extraction.
    #[serde(default)]
    pub construction_lines: Vec<LineRef>,
    /// Plane attachment; defaults to the XY plane at the origin.
    #[serde(default)]
    pub plane: SketchPlane,
    /// Parallel metadata for `constraints` (same index order; legacy sketches
    /// without metadata get deterministic ids `index + 1`).
    #[serde(default)]
    pub constraint_meta: Vec<ConstraintMeta>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct AdvSolveReport {
    pub converged: bool,
    pub iterations: usize,
    pub variables: usize,
    pub equations: usize,
    pub rank: usize,
    pub free_dofs: usize,
    pub redundant_equations: usize,
    pub fully_constrained: bool,
    pub over_constrained: bool,
    /// `"fully-constrained"`, `"under-constrained"`, `"over-constrained"`,
    /// `"inconsistent"` or `"solver-failure"` (numerical stall/singular step).
    pub status: String,
    /// Per-constraint residual diagnostics for the state reported here.
    #[serde(default)]
    pub diagnostics: Vec<ConstraintDiagnostic>,
}

/// One ordered curve of a closed profile loop.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum ProfileCurve {
    Line {
        start_m: [f64; 2],
        end_m: [f64; 2],
    },
    Arc {
        center_m: [f64; 2],
        radius_m: f64,
        start_deg: f64,
        end_deg: f64,
        /// True when the closed loop traverses this arc from `end_deg` to
        /// `start_deg` (clockwise); the exact wire protocol requires `false`.
        #[serde(default)]
        reversed: bool,
    },
    Circle {
        center_m: [f64; 2],
        radius_m: f64,
    },
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ProfileLoop {
    pub points: Vec<usize>,
    pub signed_area_m2: f64,
    /// Number of other loops that enclose this loop.
    pub nesting_depth: usize,
    /// `"outer"` (even depth) or `"hole"` (odd depth).
    pub kind: String,
    /// Ordered curves around this loop's boundary.
    #[serde(default)]
    pub curves: Vec<ProfileCurve>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ProfileReport {
    pub closed: bool,
    pub loops: Vec<ProfileLoop>,
    pub outer_loops: usize,
    pub hole_loops: usize,
    pub segments: usize,
}

#[derive(Clone, Copy)]
enum Var {
    Px(usize),
    Py(usize),
    Rad(usize),
}

/// Tolerance for the fixed real-valued comparisons in the sketch — convergence
/// tolerance is a caller parameter (never guessed); this is only the relative
/// pivot floor documented in the module.
fn finite_field(name: &str, v: f64) -> Result<(), AdvSketchError> {
    if v.is_finite() {
        Ok(())
    } else {
        Err(AdvSketchError::NonFinite {
            field: name.to_string(),
        })
    }
}

impl SketchProfile {
    fn point_index(&self, id: usize) -> Result<usize, AdvSketchError> {
        self.points
            .iter()
            .position(|p| p.id == id)
            .ok_or(AdvSketchError::UnknownPoint(id))
    }

    fn xy(&self, id: usize) -> Result<(f64, f64), AdvSketchError> {
        let p = self
            .points
            .iter()
            .find(|p| p.id == id)
            .ok_or(AdvSketchError::UnknownPoint(id))?;
        Ok((p.x, p.y))
    }

    fn circle(&self, idx: usize) -> Result<&SketchCircle, AdvSketchError> {
        self.circles.get(idx).ok_or(AdvSketchError::UnknownCircle {
            index: idx,
            count: self.circles.len(),
        })
    }

    /// Derives the geometric view of arc `index`: centre, radius, CCW start
    /// and end angles (degrees, `[0, 360)`) and sweep in `(0, 360)`. An arc
    /// whose start or end is coincident with the centre, whose endpoint radii
    /// disagree, or whose sweep is zero is refused by name.
    fn arc_geometry(&self, index: usize) -> Result<(f64, f64, f64, f64, f64), AdvSketchError> {
        let a = self
            .arcs
            .get(index)
            .ok_or_else(|| AdvSketchError::InvalidArc {
                arc: index,
                reason: format!("arc index out of range ({} arc(s))", self.arcs.len()),
            })?;
        let (cx, cy) = self.xy(a.center)?;
        let (sx, sy) = self.xy(a.start)?;
        let (ex, ey) = self.xy(a.end)?;
        let rs = (sx - cx).hypot(sy - cy);
        let re = (ex - cx).hypot(ey - cy);
        if !rs.is_finite() || !re.is_finite() || rs <= LINE_MIN_LEN_M {
            return Err(AdvSketchError::InvalidArc {
                arc: index,
                reason: format!("start point coincides with the centre (radius {rs:.3e})"),
            });
        }
        if (rs - re).abs() > ARC_RADIUS_TOL * rs.max(re).max(1.0) {
            return Err(AdvSketchError::InvalidArc {
                arc: index,
                reason: format!(
                    "start radius {rs:.9} m and end radius {re:.9} m differ by more than {ARC_RADIUS_TOL:.1e} relative"
                ),
            });
        }
        let mut start_deg = (sy - cy).atan2(sx - cx).to_degrees().rem_euclid(360.0);
        let mut end_deg = (ey - cy).atan2(ex - cx).to_degrees().rem_euclid(360.0);
        if start_deg >= 360.0 {
            start_deg = 0.0;
        }
        if end_deg >= 360.0 {
            end_deg = 0.0;
        }
        let sweep = (end_deg - start_deg).rem_euclid(360.0);
        if sweep <= 1e-9 || (360.0 - sweep) <= 1e-9 {
            return Err(AdvSketchError::InvalidArc {
                arc: index,
                reason: format!(
                    "start and end points are coincident or opposite (sweep {sweep:.3e} deg); a full turn is a circle"
                ),
            });
        }
        Ok((cx, cy, rs, start_deg, end_deg))
    }

    /// Validates ids, finite coordinates and positive radii/shape dimensions,
    /// without solving. Also validates the plane frame, construction line
    /// references and arc geometry.
    pub fn validate(&self) -> Result<(), AdvSketchError> {
        self.plane.validate()?;
        let mut seen = std::collections::BTreeSet::new();
        for p in &self.points {
            if !seen.insert(p.id) {
                return Err(AdvSketchError::DuplicatePoint(p.id));
            }
            finite_field("point.x", p.x)?;
            finite_field("point.y", p.y)?;
        }
        for line in &self.lines {
            self.point_index(line[0])?;
            self.point_index(line[1])?;
        }
        for line in &self.construction_lines {
            self.point_index(line[0])?;
            self.point_index(line[1])?;
        }
        for c in &self.circles {
            self.point_index(c.center)?;
            if !c.radius_m.is_finite() || c.radius_m <= 0.0 {
                return Err(AdvSketchError::BadValue {
                    field: "circle.radius_m".to_string(),
                    value: c.radius_m,
                });
            }
        }
        for (i, a) in self.arcs.iter().enumerate() {
            self.point_index(a.center)?;
            self.point_index(a.start)?;
            self.point_index(a.end)?;
            self.arc_geometry(i)?;
        }
        for e in &self.ellipses {
            self.point_index(e.center)?;
            for (field, v) in [("ellipse.rx_m", e.rx_m), ("ellipse.ry_m", e.ry_m)] {
                if !v.is_finite() || v <= 0.0 {
                    return Err(AdvSketchError::BadValue {
                        field: field.to_string(),
                        value: v,
                    });
                }
            }
        }
        for s in &self.splines {
            if s.control_points.len() < 3 {
                return Err(AdvSketchError::BadSpline(s.control_points.len()));
            }
            for id in &s.control_points {
                self.point_index(*id)?;
            }
        }
        Ok(())
    }

    fn variables(&self) -> Vec<Var> {
        let mut vars = Vec::new();
        for (i, p) in self.points.iter().enumerate() {
            if !p.fixed {
                vars.push(Var::Px(i));
                vars.push(Var::Py(i));
            }
        }
        for i in 0..self.circles.len() {
            vars.push(Var::Rad(i));
        }
        vars
    }

    fn get_var(&self, v: Var) -> f64 {
        match v {
            Var::Px(i) => self.points[i].x,
            Var::Py(i) => self.points[i].y,
            Var::Rad(i) => self.circles[i].radius_m,
        }
    }

    fn set_var(&mut self, v: Var, value: f64) {
        match v {
            Var::Px(i) => self.points[i].x = value,
            Var::Py(i) => self.points[i].y = value,
            Var::Rad(i) => self.circles[i].radius_m = value,
        }
    }

    fn check_constraint_refs(&self, c: &AdvancedConstraint) -> Result<(), AdvSketchError> {
        let check_pt =
            |id: usize| -> Result<(), AdvSketchError> { self.point_index(id).map(|_| ()) };
        let check_line = |l: &LineRef| -> Result<(), AdvSketchError> {
            check_pt(l[0])?;
            check_pt(l[1])
        };
        match c {
            AdvancedConstraint::Coincident { a, b } => {
                check_pt(*a)?;
                check_pt(*b)
            }
            AdvancedConstraint::Horizontal { a, b } | AdvancedConstraint::Vertical { a, b } => {
                check_pt(*a)?;
                check_pt(*b)
            }
            AdvancedConstraint::Parallel { line_a, line_b }
            | AdvancedConstraint::Perpendicular { line_a, line_b }
            | AdvancedConstraint::EqualLength { line_a, line_b } => {
                check_line(line_a)?;
                check_line(line_b)
            }
            AdvancedConstraint::Angle {
                line_a,
                line_b,
                value_deg,
            } => {
                check_line(line_a)?;
                check_line(line_b)?;
                finite_field("value_deg", *value_deg)
            }
            AdvancedConstraint::Collinear { a, b, c } => {
                check_pt(*a)?;
                check_pt(*b)?;
                check_pt(*c)
            }
            AdvancedConstraint::TangentLineCircle { line, circle } => {
                check_line(line)?;
                self.circle(*circle).map(|_| ())
            }
            AdvancedConstraint::Concentric { circle_a, circle_b }
            | AdvancedConstraint::EqualRadius { circle_a, circle_b } => {
                self.circle(*circle_a)?;
                self.circle(*circle_b).map(|_| ())
            }
            AdvancedConstraint::Symmetric { a, b, axis } => {
                check_pt(*a)?;
                check_pt(*b)?;
                check_line(axis)
            }
            AdvancedConstraint::Midpoint { point, a, b } => {
                check_pt(*point)?;
                check_pt(*a)?;
                check_pt(*b)
            }
            AdvancedConstraint::PointOnLine { point, line } => {
                check_pt(*point)?;
                check_line(line)
            }
            AdvancedConstraint::DistanceX { a, b, value_m }
            | AdvancedConstraint::DistanceY { a, b, value_m }
            | AdvancedConstraint::Distance { a, b, value_m } => {
                check_pt(*a)?;
                check_pt(*b)?;
                finite_field("value_m", *value_m)?;
                if matches!(c, AdvancedConstraint::Distance { .. }) && *value_m <= 0.0 {
                    return Err(AdvSketchError::BadValue {
                        field: "value_m".to_string(),
                        value: *value_m,
                    });
                }
                Ok(())
            }
            AdvancedConstraint::Radius { circle, value_m }
            | AdvancedConstraint::Diameter { circle, value_m } => {
                self.circle(*circle)?;
                if !value_m.is_finite() || *value_m <= 0.0 {
                    return Err(AdvSketchError::BadValue {
                        field: "value_m".to_string(),
                        value: *value_m,
                    });
                }
                Ok(())
            }
            AdvancedConstraint::Fixed { point, x_m, y_m } => {
                check_pt(*point)?;
                finite_field("x_m", *x_m)?;
                finite_field("y_m", *y_m)
            }
        }
    }

    fn residuals(&self) -> Result<Vec<f64>, AdvSketchError> {
        let mut res = Vec::new();
        let pt = |id: usize| -> Result<(f64, f64), AdvSketchError> { self.xy(id) };
        let cross = |a: (f64, f64), b: (f64, f64), c: (f64, f64)| -> f64 {
            (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)
        };
        let len = |a: (f64, f64), b: (f64, f64)| -> f64 { (b.0 - a.0).hypot(b.1 - a.1) };
        for c in &self.constraints {
            match c {
                AdvancedConstraint::Coincident { a, b } => {
                    let (pa, pb) = (pt(*a)?, pt(*b)?);
                    res.push(pa.0 - pb.0);
                    res.push(pa.1 - pb.1);
                }
                AdvancedConstraint::Horizontal { a, b } => {
                    let (pa, pb) = (pt(*a)?, pt(*b)?);
                    res.push(pb.1 - pa.1);
                }
                AdvancedConstraint::Vertical { a, b } => {
                    let (pa, pb) = (pt(*a)?, pt(*b)?);
                    res.push(pb.0 - pa.0);
                }
                AdvancedConstraint::Parallel { line_a, line_b } => {
                    let (a1, a2, b1, b2) = (
                        pt(line_a[0])?,
                        pt(line_a[1])?,
                        pt(line_b[0])?,
                        pt(line_b[1])?,
                    );
                    res.push((a2.0 - a1.0) * (b2.1 - b1.1) - (a2.1 - a1.1) * (b2.0 - b1.0));
                }
                AdvancedConstraint::Perpendicular { line_a, line_b } => {
                    let (a1, a2, b1, b2) = (
                        pt(line_a[0])?,
                        pt(line_a[1])?,
                        pt(line_b[0])?,
                        pt(line_b[1])?,
                    );
                    res.push((a2.0 - a1.0) * (b2.0 - b1.0) + (a2.1 - a1.1) * (b2.1 - b1.1));
                }
                AdvancedConstraint::Collinear { a, b, c: cid } => {
                    res.push(cross(pt(*a)?, pt(*b)?, pt(*cid)?));
                }
                AdvancedConstraint::TangentLineCircle { line, circle } => {
                    let (a, b) = (pt(line[0])?, pt(line[1])?);
                    let circ = self.circle(*circle)?;
                    let center = pt(circ.center)?;
                    let l = len(a, b);
                    if l <= 0.0 || !l.is_finite() {
                        return Err(AdvSketchError::BadValue {
                            field: "line_length".to_string(),
                            value: l,
                        });
                    }
                    let dist = cross(a, b, center).abs() / l;
                    res.push(dist - circ.radius_m);
                }
                AdvancedConstraint::Concentric { circle_a, circle_b } => {
                    let ca = pt(self.circle(*circle_a)?.center)?;
                    let cb = pt(self.circle(*circle_b)?.center)?;
                    res.push(ca.0 - cb.0);
                    res.push(ca.1 - cb.1);
                }
                AdvancedConstraint::EqualRadius { circle_a, circle_b } => {
                    res.push(self.circle(*circle_a)?.radius_m - self.circle(*circle_b)?.radius_m);
                }
                AdvancedConstraint::EqualLength { line_a, line_b } => {
                    let (a1, a2, b1, b2) = (
                        pt(line_a[0])?,
                        pt(line_a[1])?,
                        pt(line_b[0])?,
                        pt(line_b[1])?,
                    );
                    res.push(len(a1, a2) - len(b1, b2));
                }
                AdvancedConstraint::Symmetric { a, b, axis } => {
                    let (pa, pb) = (pt(*a)?, pt(*b)?);
                    let (c1, c2) = (pt(axis[0])?, pt(axis[1])?);
                    // Midpoint lies on the axis.
                    res.push(cross(c1, c2, ((pa.0 + pb.0) * 0.5, (pa.1 + pb.1) * 0.5)));
                    // Segment a-b is perpendicular to the axis.
                    res.push((c2.0 - c1.0) * (pb.0 - pa.0) + (c2.1 - c1.1) * (pb.1 - pa.1));
                }
                AdvancedConstraint::Midpoint { point, a, b } => {
                    let (pm, pa, pb) = (pt(*point)?, pt(*a)?, pt(*b)?);
                    res.push(pm.0 - (pa.0 + pb.0) * 0.5);
                    res.push(pm.1 - (pa.1 + pb.1) * 0.5);
                }
                AdvancedConstraint::PointOnLine { point, line } => {
                    let (p, a, b) = (pt(*point)?, pt(line[0])?, pt(line[1])?);
                    res.push(cross(a, b, p));
                }
                AdvancedConstraint::DistanceX { a, b, value_m } => {
                    let (pa, pb) = (pt(*a)?, pt(*b)?);
                    res.push((pb.0 - pa.0) - value_m);
                }
                AdvancedConstraint::DistanceY { a, b, value_m } => {
                    let (pa, pb) = (pt(*a)?, pt(*b)?);
                    res.push((pb.1 - pa.1) - value_m);
                }
                AdvancedConstraint::Distance { a, b, value_m } => {
                    res.push(len(pt(*a)?, pt(*b)?) - value_m);
                }
                AdvancedConstraint::Radius { circle, value_m } => {
                    res.push(self.circle(*circle)?.radius_m - value_m);
                }
                AdvancedConstraint::Diameter { circle, value_m } => {
                    res.push(2.0 * self.circle(*circle)?.radius_m - value_m);
                }
                AdvancedConstraint::Angle {
                    line_a,
                    line_b,
                    value_deg,
                } => {
                    let (a1, a2, b1, b2) = (
                        pt(line_a[0])?,
                        pt(line_a[1])?,
                        pt(line_b[0])?,
                        pt(line_b[1])?,
                    );
                    let va = (a2.0 - a1.0, a2.1 - a1.1);
                    let vb = (b2.0 - b1.0, b2.1 - b1.1);
                    let current = (va.0 * vb.1 - va.1 * vb.0).atan2(va.0 * vb.0 + va.1 * vb.1);
                    let target = value_deg.to_radians();
                    let mut diff = current - target;
                    while diff > std::f64::consts::PI {
                        diff -= std::f64::consts::TAU;
                    }
                    while diff <= -std::f64::consts::PI {
                        diff += std::f64::consts::TAU;
                    }
                    res.push(diff);
                }
                AdvancedConstraint::Fixed { point, x_m, y_m } => {
                    let p = pt(*point)?;
                    res.push(p.0 - x_m);
                    res.push(p.1 - y_m);
                }
            }
        }
        Ok(res)
    }

    fn max_residual(&self) -> Result<f64, AdvSketchError> {
        Ok(self
            .residuals()?
            .into_iter()
            .map(f64::abs)
            .fold(0.0_f64, f64::max))
    }

    fn jacobian(&mut self, vars: &[Var], r0: &[f64]) -> Result<Vec<Vec<f64>>, AdvSketchError> {
        let mut jac = vec![vec![0.0_f64; vars.len()]; r0.len()];
        for (col, &v) in vars.iter().enumerate() {
            let save = self.get_var(v);
            // Scale-adaptive finite-difference step preserves accuracy on both
            // micro-scale (1e-5 m) and airframe-scale (100 m) sketches.
            let eps = 1e-7_f64 * save.abs().max(1.0);
            self.set_var(v, save + eps);
            let rp = self.residuals()?;
            self.set_var(v, save);
            for row in 0..r0.len() {
                jac[row][col] = (rp[row] - r0[row]) / eps;
            }
        }
        Ok(jac)
    }

    /// Public diagnostic returning linearly dependent (redundant or conflicting)
    /// residual row indices without exposing internal solver variable handles.
    pub fn diagnose_redundant_rows(&mut self, tol: f64) -> Result<Vec<usize>, AdvSketchError> {
        let vars = self.variables();
        self.find_redundant_residual_rows(&vars, tol)
    }

    /// Identifies linearly dependent (redundant or conflicting) residual row
    /// indices using row-wise pivoting in the Jacobian matrix so callers can
    /// pinpoint the exact constraint equations that over-constrain a sketch.
    fn find_redundant_residual_rows(
        &mut self,
        vars: &[Var],
        tol: f64,
    ) -> Result<Vec<usize>, AdvSketchError> {
        let r0 = self.residuals()?;
        if r0.is_empty() || vars.is_empty() {
            return Ok(Vec::new());
        }
        let jac = self.jacobian(vars, &r0)?;
        let scale = jac
            .iter()
            .flat_map(|r| r.iter())
            .fold(0.0_f64, |m, v| m.max(v.abs()));
        let pivot_tol = if scale > 0.0 {
            tol.max(MIN_RELATIVE_PIVOT_TOL) * scale
        } else {
            tol
        };
        let n_rows = jac.len();
        let n_cols = vars.len();
        let mut rows: Vec<(usize, Vec<f64>)> = jac.into_iter().enumerate().collect();
        let mut pivot_row = 0usize;
        for col in 0..n_cols {
            if pivot_row >= n_rows {
                break;
            }
            let mut best_r = pivot_row;
            let mut best_v = rows[pivot_row].1[col].abs();
            for (r, (_, row)) in rows.iter().enumerate().skip(pivot_row + 1) {
                let v = row[col].abs();
                if v > best_v {
                    best_v = v;
                    best_r = r;
                }
            }
            if best_v <= pivot_tol {
                continue;
            }
            rows.swap(pivot_row, best_r);
            let piv = rows[pivot_row].1[col];
            let piv_vals = rows[pivot_row].1.clone();
            for (_, row) in rows.iter_mut().skip(pivot_row + 1) {
                let fac = row[col] / piv;
                if fac != 0.0 {
                    for (c, &pv) in piv_vals.iter().enumerate().skip(col) {
                        row[c] -= fac * pv;
                    }
                }
            }
            pivot_row += 1;
        }
        let mut redundant: Vec<usize> = rows.into_iter().skip(pivot_row).map(|(idx, _)| idx).collect();
        redundant.sort_unstable();
        Ok(redundant)
    }

    fn jacobian_rank(&mut self, vars: &[Var], tol: f64) -> Result<usize, AdvSketchError> {
        if vars.is_empty() {
            return Ok(0);
        }
        let r0 = self.residuals()?;
        let jac = self.jacobian(vars, &r0)?;
        let scale = jac
            .iter()
            .flat_map(|r| r.iter())
            .fold(0.0_f64, |m, v| m.max(v.abs()));
        let pivot_tol = if scale > 0.0 {
            tol.max(MIN_RELATIVE_PIVOT_TOL) * scale
        } else {
            tol
        };
        let n_vars = vars.len();
        let mut rows = jac;
        let mut rank = 0usize;
        for col in 0..n_vars {
            if rank == rows.len() {
                break;
            }
            let mut piv = rank;
            let mut best = rows[rank][col].abs();
            for (r, row) in rows.iter().enumerate().skip(rank + 1) {
                if row[col].abs() > best {
                    best = row[col].abs();
                    piv = r;
                }
            }
            if best <= pivot_tol {
                continue;
            }
            rows.swap(rank, piv);
            let head = rows[rank].clone();
            let inv = 1.0 / head[col];
            for row in rows.iter_mut().skip(rank + 1) {
                let f = row[col] * inv;
                if f != 0.0 {
                    for (j, h) in head.iter().enumerate().skip(col) {
                        row[j] -= f * h;
                    }
                }
            }
            rank += 1;
        }
        Ok(rank)
    }

    fn report(
        &self,
        vars: &[Var],
        equations: usize,
        tol: f64,
        converged: bool,
        iterations: usize,
        solver_failure: bool,
    ) -> Result<AdvSolveReport, AdvSketchError> {
        let mut copy = self.clone();
        let rank = copy.jacobian_rank(vars, tol)?;
        let free_dofs = vars.len().saturating_sub(rank);
        let redundant = equations.saturating_sub(rank);
        let over = converged && redundant > 0;
        let status = if solver_failure && !converged {
            "solver-failure"
        } else if !converged {
            "inconsistent"
        } else if free_dofs > 0 {
            "under-constrained"
        } else if over {
            "over-constrained"
        } else {
            "fully-constrained"
        };
        let ids = self.constraint_ids();
        let residuals = self.residuals()?;
        let mut diagnostics = Vec::with_capacity(self.constraints.len());
        let mut row = 0usize;
        for (i, c) in self.constraints.iter().enumerate() {
            let rows = c.row_count();
            let slice = &residuals[row.min(residuals.len())..(row + rows).min(residuals.len())];
            let max_residual = slice.iter().fold(0.0_f64, |m, v| m.max(v.abs()));
            let satisfied = converged && max_residual <= tol;
            let error = if satisfied {
                None
            } else if solver_failure {
                Some(format!(
                    "solver failed numerically before satisfying this constraint (residual {max_residual:.3e})"
                ))
            } else if converged {
                Some(format!(
                    "residual {max_residual:.3e} exceeds tolerance {tol:.1e}"
                ))
            } else {
                Some(format!(
                    "constraint not satisfied: residual {max_residual:.3e} exceeds tolerance {tol:.1e}"
                ))
            };
            diagnostics.push(ConstraintDiagnostic {
                constraint_id: ids.get(i).copied().unwrap_or((i + 1) as u64),
                kind: c.kind_name().to_string(),
                max_residual,
                satisfied,
                error,
            });
            row += rows;
        }
        Ok(AdvSolveReport {
            converged,
            iterations,
            variables: vars.len(),
            equations,
            rank,
            free_dofs,
            redundant_equations: redundant,
            fully_constrained: converged && free_dofs == 0 && redundant == 0,
            over_constrained: over,
            status: status.to_string(),
            diagnostics,
        })
    }

    /// Deterministic stable ids for the constraint list. Legacy sketches
    /// without `constraint_meta` get `index + 1`.
    pub fn constraint_ids(&self) -> Vec<u64> {
        let mut ids = Vec::with_capacity(self.constraints.len());
        let max_meta = self.constraint_meta.iter().map(|m| m.id).max().unwrap_or(0);
        let mut next = max_meta.max(self.constraints.len() as u64);
        for i in 0..self.constraints.len() {
            match self.constraint_meta.get(i) {
                Some(meta) => ids.push(meta.id),
                None => {
                    next += 1;
                    ids.push(if max_meta == 0 { (i + 1) as u64 } else { next });
                }
            }
        }
        ids
    }

    /// Ensures `constraint_meta` has one entry per constraint (fresh entries
    /// get a new unique id) and refreshes the derived references/parameters.
    pub fn ensure_constraint_meta(&mut self) {
        let mut next = self
            .constraint_meta
            .iter()
            .map(|m| m.id)
            .max()
            .unwrap_or(0)
            .max(self.constraints.len() as u64);
        while self.constraint_meta.len() < self.constraints.len() {
            next += 1;
            let idx = self.constraint_meta.len();
            let c = &self.constraints[idx];
            self.constraint_meta.push(ConstraintMeta::fresh(next, c));
        }
        for (i, c) in self.constraints.iter().enumerate() {
            if let Some(meta) = self.constraint_meta.get_mut(i) {
                meta.references = c.references();
                meta.parameters = c.parameters();
            }
        }
    }

    fn apply_meta_diagnostics(&mut self, rep: &AdvSolveReport) {
        if self.constraint_meta.len() != self.constraints.len() {
            return;
        }
        for (meta, diag) in self.constraint_meta.iter_mut().zip(&rep.diagnostics) {
            meta.id = diag.constraint_id;
            meta.valid = diag.satisfied;
            meta.error = diag.error.clone();
        }
    }

    fn check_radii(&self) -> Result<(), AdvSketchError> {
        for (i, c) in self.circles.iter().enumerate() {
            if !c.radius_m.is_finite() || c.radius_m <= 0.0 {
                return Err(AdvSketchError::NegativeRadius(i, c.radius_m));
            }
        }
        Ok(())
    }

    /// Solves all constraints by Levenberg–Marquardt. Fixed points are not
    /// moved; every circle radius is a free variable. A radius that would end
    /// at or below zero is refused by name instead of reported as a solution.
    pub fn solve(&mut self, max_iters: usize, tol: f64) -> Result<AdvSolveReport, AdvSketchError> {
        if !tol.is_finite() || tol <= 0.0 {
            return Err(AdvSketchError::BadTolerance(tol));
        }
        self.validate()?;
        for c in &self.constraints {
            self.check_constraint_refs(c)?;
        }
        self.ensure_constraint_meta();
        let vars = self.variables();
        let n_eq = self.residuals()?.len();
        if vars.is_empty() {
            let res = self.max_residual()?;
            let converged = res <= tol;
            let rep = self.report(&vars, n_eq, tol, converged, 0, false)?;
            if converged {
                self.check_radii()?;
            }
            self.apply_meta_diagnostics(&rep);
            return Ok(rep);
        }
        let mut iters = 0usize;
        let mut lambda = 1e-3_f64;
        let mut converged = false;
        let x_norm = self
            .points
            .iter()
            .map(|p| p.x.abs().max(p.y.abs()))
            .chain(self.circles.iter().map(|c| c.radius_m.abs()))
            .fold(1.0_f64, f64::max);
        let eff_tol = tol * x_norm;

        'outer: for it in 0..max_iters.max(1) {
            iters = it + 1;
            let r = self.residuals()?;
            let max_res = r.iter().fold(0.0_f64, |m, v| m.max(v.abs()));
            if max_res <= eff_tol {
                converged = true;
                break;
            }
            let cost = r.iter().map(|v| v * v).sum::<f64>().sqrt();
            let jac = self.jacobian(&vars, &r)?;
            let n_vars = vars.len();
            let mut accepted = false;
            for _ in 0..LM_MAX_DAMPING_TRIES {
                // Augmented Householder QR least-squares solve for
                // [ J ; sqrt(lambda) * I ] dx = [ -r ; 0 ] via `faer`.
                // Avoids forming normal equations J^T J (which squares the
                // condition number kappa(J)^2).
                let sqrt_lam = lambda.sqrt();
                let mut aug = faer::Mat::<f64>::zeros(n_eq + n_vars, n_vars);
                let mut rhs = faer::Mat::<f64>::zeros(n_eq + n_vars, 1);
                for row in 0..n_eq {
                    rhs[(row, 0)] = -r[row];
                    for col in 0..n_vars {
                        aug[(row, col)] = jac[row][col];
                    }
                }
                for col in 0..n_vars {
                    aug[(n_eq + col, col)] = sqrt_lam;
                }
                let sol = {
                    use faer::linalg::solvers::SolveLstsq;
                    aug.qr().solve_lstsq(&rhs)
                };
                let mut dx = vec![0.0_f64; n_vars];
                let mut step_ok = true;
                for col in 0..n_vars {
                    let v = sol[(col, 0)];
                    if !v.is_finite() {
                        step_ok = false;
                        break;
                    }
                    dx[col] = v;
                }
                if !step_ok {
                    lambda = (lambda * 10.0).min(LM_LAMBDA_MAX);
                    continue;
                }
                let step_norm = dx.iter().fold(0.0_f64, |m, v| m.max(v.abs()));
                let saved: Vec<(Var, f64)> = vars.iter().map(|&v| (v, self.get_var(v))).collect();
                for (col, &v) in vars.iter().enumerate() {
                    self.set_var(v, saved[col].1 + dx[col]);
                }
                let cost_new = self.residuals()?.iter().map(|v| v * v).sum::<f64>().sqrt();
                if cost_new.is_finite() && cost_new <= cost * (1.0 + 1e-14) {
                    lambda = (lambda * 0.3).max(LM_LAMBDA_MIN);
                    accepted = true;
                    if step_norm <= 1e-15 * x_norm {
                        break 'outer;
                    }
                    break;
                }
                for (v, val) in saved {
                    self.set_var(v, val);
                }
                lambda = (lambda * 10.0).min(LM_LAMBDA_MAX);
            }
            if !accepted {
                let res = self.max_residual()?;
                if res <= eff_tol {
                    converged = true;
                    break;
                }
                // A numerical stall is a deterministic solver status, not an
                // error: callers show `solver-failure` with the diagnostics.
                let rep = self.report(&vars, n_eq, tol, false, iters, true)?;
                self.apply_meta_diagnostics(&rep);
                return Ok(rep);
            }
        }
        let last = self.max_residual()?;
        if last <= eff_tol {
            converged = true;
        }
        if converged {
            self.check_radii()?;
        }
        let rep = self.report(&vars, n_eq, tol, converged, iters, false)?;
        self.apply_meta_diagnostics(&rep);
        Ok(rep)
    }

    /// Traces non-construction line and arc segments into closed loops, treats
    /// each non-construction circle as its own loop, orders each loop's curves,
    /// computes signed area (positive = counter-clockwise) and classifies loops
    /// by nesting depth: even depth = outer boundary, odd depth = hole.
    ///
    /// Structured defects are refused by name: zero-length or duplicate
    /// entities, invalid arcs, self-intersecting curves, open chains,
    /// degenerate loops, and non-construction ellipses/splines.
    pub fn validate_profile(&self) -> Result<ProfileReport, AdvSketchError> {
        self.validate()?;
        for (i, e) in self.ellipses.iter().enumerate() {
            if !e.construction {
                return Err(AdvSketchError::UnsupportedProfileEntity {
                    kind: "ellipse".to_string(),
                    index: i,
                });
            }
        }
        for (i, s) in self.splines.iter().enumerate() {
            if !s.construction {
                return Err(AdvSketchError::UnsupportedProfileEntity {
                    kind: "spline".to_string(),
                    index: i,
                });
            }
        }
        let is_construction_line = |line: &LineRef| -> bool {
            self.construction_lines.iter().any(|c| {
                (c[0] == line[0] && c[1] == line[1]) || (c[0] == line[1] && c[1] == line[0])
            })
        };
        let mut profile_lines: Vec<(usize, LineRef)> = Vec::new();
        for (i, line) in self.lines.iter().enumerate() {
            if !is_construction_line(line) {
                profile_lines.push((i, *line));
            }
        }
        let mut edges: Vec<ProfileEdge> = Vec::new();
        for (idx, line) in &profile_lines {
            let a = self.xy(line[0])?;
            let b = self.xy(line[1])?;
            let len = (b.0 - a.0).hypot(b.1 - a.1);
            if len <= LINE_MIN_LEN_M {
                return Err(AdvSketchError::ZeroLengthLine { line: *idx });
            }
            edges.push(ProfileEdge::Line {
                index: *idx,
                p0: line[0],
                p1: line[1],
                a,
                b,
            });
        }
        // Duplicate lines by point pair or by coordinates.
        for i in 0..edges.len() {
            for j in (i + 1)..edges.len() {
                if let (
                    ProfileEdge::Line {
                        index: i0,
                        a: a0,
                        b: b0,
                        ..
                    },
                    ProfileEdge::Line {
                        index: i1,
                        a: a1,
                        b: b1,
                        ..
                    },
                ) = (&edges[i], &edges[j])
                {
                    let same =
                        near2(*a0, *a1) && near2(*b0, *b1) || near2(*a0, *b1) && near2(*b0, *a1);
                    if same {
                        return Err(AdvSketchError::DuplicateEntity {
                            kind: "line".to_string(),
                            a: *i0,
                            b: *i1,
                        });
                    }
                }
            }
        }
        // Profile arcs (validated by `validate()`; guard construction skip).
        for i in 0..self.arcs.len() {
            if self.arcs[i].construction {
                continue;
            }
            let (cx, cy, r, start_deg, end_deg) = self.arc_geometry(i)?;
            let (a_start, a_end) = (self.arcs[i].start, self.arcs[i].end);
            let a_pt = self.xy(a_start)?;
            let b_pt = self.xy(a_end)?;
            let sweep = (end_deg - start_deg).rem_euclid(360.0);
            edges.push(ProfileEdge::Arc {
                index: i,
                s: a_start,
                e: a_end,
                cx,
                cy,
                r,
                start_deg,
                end_deg,
                sweep_deg: sweep,
                a: a_pt,
                b: b_pt,
            });
        }
        // Duplicate arcs (same endpoints or same centre/angles/radius).
        for i in 0..edges.len() {
            for j in (i + 1)..edges.len() {
                if let (
                    ProfileEdge::Arc {
                        index: i0,
                        cx: cx0,
                        cy: cy0,
                        r: r0,
                        start_deg: s0,
                        end_deg: e0,
                        ..
                    },
                    ProfileEdge::Arc {
                        index: i1,
                        cx: cx1,
                        cy: cy1,
                        r: r1,
                        start_deg: s1,
                        end_deg: e1,
                        ..
                    },
                ) = (&edges[i], &edges[j])
                {
                    if near2((*cx0, *cy0), (*cx1, *cy1))
                        && (*r0 - *r1).abs() <= PROFILE_EPS
                        && ((*s0 - *s1).abs() <= 1e-9 && (*e0 - *e1).abs() <= 1e-9
                            || (*s0 - *e1).abs() <= 1e-9 && (*e0 - *s1).abs() <= 1e-9)
                    {
                        // Only a duplicate when traversed the same way; two
                        // complementary arcs between the same endpoints form a
                        // valid lens/shape.
                        if (*s0 - *s1).abs() <= 1e-9 && (*e0 - *e1).abs() <= 1e-9 {
                            return Err(AdvSketchError::DuplicateEntity {
                                kind: "arc".to_string(),
                                a: *i0,
                                b: *i1,
                            });
                        }
                    }
                }
            }
        }
        // Profile circles: duplicate check.
        let mut profile_circles: Vec<usize> = Vec::new();
        for (i, c) in self.circles.iter().enumerate() {
            if !c.construction {
                profile_circles.push(i);
            }
        }
        for i in 0..profile_circles.len() {
            for j in (i + 1)..profile_circles.len() {
                let ci = &self.circles[profile_circles[i]];
                let cj = &self.circles[profile_circles[j]];
                let pi = self.xy(ci.center)?;
                let pj = self.xy(cj.center)?;
                if near2(pi, pj) && (ci.radius_m - cj.radius_m).abs() <= PROFILE_EPS {
                    return Err(AdvSketchError::DuplicateEntity {
                        kind: "circle".to_string(),
                        a: profile_circles[i],
                        b: profile_circles[j],
                    });
                }
            }
        }
        // Self-intersection between every pair of profile curves.
        let mut curves_geom: Vec<CurveGeom> = Vec::new();
        for e in &edges {
            match e {
                ProfileEdge::Line { a, b, .. } => curves_geom.push(CurveGeom::Seg(*a, *b)),
                ProfileEdge::Arc {
                    cx,
                    cy,
                    r,
                    start_deg,
                    sweep_deg,
                    ..
                } => {
                    curves_geom.push(CurveGeom::Arc {
                        center: (*cx, *cy),
                        radius: *r,
                        start_deg: *start_deg,
                        sweep_deg: *sweep_deg,
                    });
                }
            }
        }
        let mut descriptors: Vec<String> = edges
            .iter()
            .map(|e| match e {
                ProfileEdge::Line { index, .. } => format!("line:{index}"),
                ProfileEdge::Arc { index, .. } => format!("arc:{index}"),
            })
            .collect();
        for &ci in &profile_circles {
            let c = &self.circles[ci];
            let center = self.xy(c.center)?;
            curves_geom.push(CurveGeom::Circle {
                center,
                radius: c.radius_m,
            });
            descriptors.push(format!("circle:{ci}"));
        }
        for i in 0..curves_geom.len() {
            for j in (i + 1)..curves_geom.len() {
                let shared = shared_endpoints(&edges, i, j, &self.circles, &profile_circles);
                if curves_intersect(&curves_geom[i], &curves_geom[j], &shared) {
                    return Err(AdvSketchError::SelfIntersection {
                        a: descriptors[i].clone(),
                        b: descriptors[j].clone(),
                    });
                }
            }
        }
        // Graph walk over line/arc edge vertices (point ids).
        let mut neighbors: HashMap<usize, Vec<usize>> = HashMap::new();
        for (ei, e) in edges.iter().enumerate() {
            let (v0, v1) = match e {
                ProfileEdge::Line { p0, p1, .. } => (*p0, *p1),
                ProfileEdge::Arc { s, e: end, .. } => (*s, *end),
            };
            neighbors.entry(v0).or_default().push(ei);
            neighbors.entry(v1).or_default().push(ei);
        }
        for (&id, incident) in &neighbors {
            if incident.len() != 2 {
                return Err(AdvSketchError::OpenProfile(id, incident.len()));
            }
        }
        let mut visited = vec![false; edges.len()];
        struct RawLoop {
            points: Vec<usize>,
            curves: Vec<ProfileCurve>,
            signed_area_m2: f64,
            polygon: Vec<(f64, f64)>,
        }
        let mut raw_loops: Vec<RawLoop> = Vec::new();
        for start_edge in 0..edges.len() {
            if visited[start_edge] {
                continue;
            }
            let (start_v, _) = edge_vertices(&edges[start_edge]);
            let mut cur_v = start_v;
            let mut cur_e = start_edge;
            let mut points = vec![start_v];
            let mut curves = Vec::new();
            let mut area = 0.0_f64;
            let mut polygon: Vec<(f64, f64)> = Vec::new();
            loop {
                visited[cur_e] = true;
                let (next_v, curve, contribution, samples) =
                    self.traverse_edge(&edges[cur_e], cur_v)?;
                curves.push(curve);
                area += contribution;
                for p in samples {
                    if polygon.last().is_none_or(|q| !near2(*q, p)) {
                        polygon.push(p);
                    }
                }
                if next_v == start_v {
                    break;
                }
                points.push(next_v);
                let next_edge = neighbors[&next_v]
                    .iter()
                    .copied()
                    .find(|ei| *ei != cur_e && !visited[*ei]);
                let Some(next_edge) = next_edge else {
                    return Err(AdvSketchError::OpenProfile(next_v, 1));
                };
                cur_e = next_edge;
                cur_v = next_v;
            }
            if !area.is_finite() || area.abs() <= LOOP_AREA_MIN_M2 {
                return Err(AdvSketchError::DegenerateLoop(area));
            }
            if polygon.len() >= 2 && near2(polygon[0], *polygon.last().unwrap()) {
                polygon.pop();
            }
            raw_loops.push(RawLoop {
                points,
                curves,
                signed_area_m2: area,
                polygon,
            });
        }
        // Circle loops.
        for &ci in &profile_circles {
            let c = &self.circles[ci];
            let center = self.xy(c.center)?;
            let area = std::f64::consts::PI * c.radius_m * c.radius_m;
            let polygon = sample_full_circle(center, c.radius_m, 48);
            raw_loops.push(RawLoop {
                points: vec![c.center],
                curves: vec![ProfileCurve::Circle {
                    center_m: [center.0, center.1],
                    radius_m: c.radius_m,
                }],
                signed_area_m2: area,
                polygon,
            });
        }
        // A line/arc loop may have zero net area above the floor check; a
        // circle loop is always positive.
        // Self-intersection check integrates curves; overlapping contours
        // are curves that cross (refused above) or duplicate entities.
        let mut loops = Vec::new();
        let mut outer_loops = 0usize;
        let mut hole_loops = 0usize;
        for i in 0..raw_loops.len() {
            let probe = raw_loops[i].polygon.first().copied().unwrap_or((0.0, 0.0));
            let mut depth = 0usize;
            for (j, raw_j) in raw_loops.iter().enumerate() {
                if i == j {
                    continue;
                }
                let is_circle_j = matches!(raw_j.curves.as_slice(), [ProfileCurve::Circle { .. }]);
                let inside = if is_circle_j {
                    if let ProfileCurve::Circle { center_m, radius_m } = &raw_j.curves[0] {
                        (probe.0 - center_m[0]).hypot(probe.1 - center_m[1]) < *radius_m
                    } else {
                        false
                    }
                } else {
                    point_in_polygon(probe, &raw_j.polygon)
                };
                if inside {
                    depth += 1;
                }
            }
            let kind = if depth.is_multiple_of(2) {
                outer_loops += 1;
                "outer"
            } else {
                hole_loops += 1;
                "hole"
            };
            let raw = &raw_loops[i];
            loops.push(ProfileLoop {
                points: raw.points.clone(),
                signed_area_m2: raw.signed_area_m2,
                nesting_depth: depth,
                kind: kind.to_string(),
                curves: raw.curves.clone(),
            });
        }
        let segments = loops.iter().map(|l| l.curves.len()).sum();
        Ok(ProfileReport {
            closed: true,
            loops,
            outer_loops,
            hole_loops,
            segments,
        })
    }

    /// Extracts the sketch profile as the exact kernel's closed wire in
    /// local sketch-plane coordinates. The plane itself travels separately
    /// as the operation's frame (see [`Self::extrude_wire_operation`]), so
    /// XY, XZ, YZ, custom and offset planes all extract the same segments.
    ///
    /// Refuses by name anything the `bb-geom/1` wire protocol cannot express:
    /// an invalid plane frame, more than one contour, inner holes, clockwise
    /// arcs, or unsupported curved entities (ellipses/splines). Construction
    /// geometry is ignored. Output is validated with the same rule as the
    /// kernel protocol.
    pub fn exact_wire_segments(&self) -> Result<Vec<crate::document::WireSegment>, AdvSketchError> {
        use crate::document::WireSegment;
        self.validate()?;
        let report = self.validate_profile()?;
        if report.loops.len() != 1 || report.outer_loops != 1 || report.hole_loops != 0 {
            return Err(AdvSketchError::ExactWireRefused(format!(
                "sketch profile has {} loop(s) ({} outer, {} hole); the exact wire protocol supports exactly one outer contour and no holes",
                report.loops.len(),
                report.outer_loops,
                report.hole_loops
            )));
        }
        let loop_ = &report.loops[0];
        let mut segments = Vec::new();
        if loop_.curves.len() == 1 {
            if let ProfileCurve::Circle { center_m, radius_m } = loop_.curves[0] {
                segments.push(WireSegment::Circle {
                    center: center_m,
                    radius_m,
                });
            }
        }
        if segments.is_empty() {
            for (ci, curve) in loop_.curves.iter().enumerate() {
                match curve {
                    ProfileCurve::Line { start_m, end_m } => segments.push(WireSegment::Line {
                        start: *start_m,
                        end: *end_m,
                    }),
                    ProfileCurve::Arc {
                        center_m,
                        radius_m,
                        start_deg,
                        end_deg,
                        reversed,
                    } => {
                        if *reversed {
                            return Err(AdvSketchError::ExactWireRefused(format!(
                                "arc curve {ci} is traversed clockwise around its loop; the exact wire protocol requires counter-clockwise start_deg -> end_deg arcs"
                            )));
                        }
                        segments.push(WireSegment::Arc {
                            center: *center_m,
                            radius_m: *radius_m,
                            start_deg: *start_deg,
                            end_deg: *end_deg,
                        });
                    }
                    ProfileCurve::Circle { .. } => {
                        return Err(AdvSketchError::ExactWireRefused(
                            "a circle must be the only curve in its loop".to_string(),
                        ));
                    }
                }
            }
        }
        crate::document::validate_wire_segments("sketch profile", "profile", &segments)
            .map_err(|e| AdvSketchError::ExactWireRefused(e.to_string()))?;
        Ok(segments)
    }

    /// Builds the exact kernel `ExtrudeWire` operation for this profile with a
    /// positive finite depth, carrying a snapshot of the sketch plane as the
    /// operation frame so extrusion runs along the plane normal. Refuses
    /// non-finite/non-positive depths, an invalid plane frame, and any
    /// profile `exact_wire_segments` refuses.
    pub fn extrude_wire_operation(
        &self,
        depth_m: f64,
        symmetric: bool,
    ) -> Result<crate::document::CadOperation, AdvSketchError> {
        if !depth_m.is_finite() || depth_m <= 0.0 {
            return Err(AdvSketchError::BadValue {
                field: "extrude.depth_m".to_string(),
                value: depth_m,
            });
        }
        let segments = self.exact_wire_segments()?;
        let frame = self.plane.frame();
        frame.validate().map_err(AdvSketchError::BadPlaneFrame)?;
        Ok(crate::document::CadOperation::ExtrudeWire {
            segments,
            depth_m,
            symmetric,
            frame,
        })
    }

    fn traverse_edge(
        &self,
        edge: &ProfileEdge,
        from: usize,
    ) -> Result<TraversedEdge, AdvSketchError> {
        match edge {
            ProfileEdge::Line { p0, p1, a, b, .. } => {
                let (to, (s, e)) = if *p0 == from {
                    (*p1, (*a, *b))
                } else {
                    (*p0, (*b, *a))
                };
                let area = 0.5 * (s.0 * e.1 - e.0 * s.1);
                Ok((
                    to,
                    ProfileCurve::Line {
                        start_m: [s.0, s.1],
                        end_m: [e.0, e.1],
                    },
                    area,
                    vec![s, e],
                ))
            }
            ProfileEdge::Arc {
                s,
                e,
                cx,
                cy,
                r,
                start_deg,
                end_deg,
                sweep_deg,
                a,
                b,
                ..
            } => {
                let forward = *s == from;
                let to = if forward { *e } else { *s };
                let (start_rad, sweep_rad) = if forward {
                    (start_deg.to_radians(), sweep_deg.to_radians())
                } else {
                    (end_deg.to_radians(), -sweep_deg.to_radians())
                };
                let area = arc_area_contribution(*cx, *cy, *r, start_rad, sweep_rad);
                let n = ((sweep_rad.abs().to_degrees() / 10.0).ceil() as usize).clamp(4, 96);
                let mut samples = Vec::with_capacity(n + 1);
                for k in 0..=n {
                    let th = start_rad + sweep_rad * (k as f64 / n as f64);
                    samples.push((cx + r * th.cos(), cy + r * th.sin()));
                }
                let curve = ProfileCurve::Arc {
                    center_m: [*cx, *cy],
                    radius_m: *r,
                    start_deg: *start_deg,
                    end_deg: *end_deg,
                    reversed: !forward,
                };
                let _ = (a, b);
                Ok((to, curve, area, samples))
            }
        }
    }

    /// All constraint kinds present in this sketch, deduplicated, in a stable
    /// order.
    pub fn constraint_kinds(&self) -> Vec<&'static str> {
        let mut kinds: Vec<&'static str> = self.constraints.iter().map(|c| c.kind_name()).collect();
        kinds.sort_unstable();
        kinds.dedup();
        kinds
    }
}

/// Geometric tolerance for profile duplicate/intersection checks (metres).
const PROFILE_EPS: f64 = 1e-9;

/// One traversal step: destination point id, the curve segment, the signed
/// area contribution, and the ordered boundary samples for this edge.
type TraversedEdge = (usize, ProfileCurve, f64, Vec<(f64, f64)>);

#[derive(Debug, Clone, Copy)]
enum ProfileEdge {
    Line {
        index: usize,
        p0: usize,
        p1: usize,
        a: (f64, f64),
        b: (f64, f64),
    },
    Arc {
        index: usize,
        s: usize,
        e: usize,
        cx: f64,
        cy: f64,
        r: f64,
        start_deg: f64,
        end_deg: f64,
        sweep_deg: f64,
        a: (f64, f64),
        b: (f64, f64),
    },
}

#[derive(Debug, Clone, Copy)]
enum CurveGeom {
    Seg((f64, f64), (f64, f64)),
    Arc {
        center: (f64, f64),
        radius: f64,
        start_deg: f64,
        sweep_deg: f64,
    },
    Circle {
        center: (f64, f64),
        radius: f64,
    },
}

fn near2(a: (f64, f64), b: (f64, f64)) -> bool {
    (a.0 - b.0).abs() <= PROFILE_EPS && (a.1 - b.1).abs() <= PROFILE_EPS
}

fn edge_vertices(e: &ProfileEdge) -> (usize, usize) {
    match e {
        ProfileEdge::Line { p0, p1, .. } => (*p0, *p1),
        ProfileEdge::Arc { s, e, .. } => (*s, *e),
    }
}

fn edge_endpoint_list(e: &ProfileEdge) -> [(usize, (f64, f64)); 2] {
    match e {
        ProfileEdge::Line { p0, p1, a, b, .. } => [(*p0, *a), (*p1, *b)],
        ProfileEdge::Arc { s, e, a, b, .. } => [(*s, *a), (*e, *b)],
    }
}

fn arc_area_contribution(cx: f64, cy: f64, r: f64, start_rad: f64, sweep_rad: f64) -> f64 {
    let b = start_rad + sweep_rad;
    let sa = start_rad.sin();
    let ca = start_rad.cos();
    let sb = b.sin();
    let cb = b.cos();
    0.5 * (r * r * sweep_rad + cx * r * (sb - sa) - cy * r * (cb - ca))
}

fn sample_full_circle(center: (f64, f64), r: f64, n: usize) -> Vec<(f64, f64)> {
    (0..n)
        .map(|k| {
            let th = std::f64::consts::TAU * (k as f64) / (n as f64);
            (center.0 + r * th.cos(), center.1 + r * th.sin())
        })
        .collect()
}

fn shared_endpoints(
    edges: &[ProfileEdge],
    i: usize,
    j: usize,
    _circles: &[SketchCircle],
    _profile_circles: &[usize],
) -> Vec<(f64, f64)> {
    if i >= edges.len() || j >= edges.len() {
        return Vec::new();
    }
    let ei = edge_endpoint_list(&edges[i]);
    let ej = edge_endpoint_list(&edges[j]);
    let mut out = Vec::new();
    for (vi, pi) in ei {
        for (vj, pj) in ej {
            if vi == vj {
                out.push(if near2(pi, pj) { pi } else { pj });
            }
        }
    }
    out
}

fn point_on_arc(p: (f64, f64), center: (f64, f64), start_deg: f64, sweep_deg: f64) -> bool {
    let ang = (p.1 - center.1)
        .atan2(p.0 - center.0)
        .to_degrees()
        .rem_euclid(360.0);
    let delta = (ang - start_deg).rem_euclid(360.0);
    let tol = 1e-6;
    delta <= sweep_deg + tol || delta >= 360.0 - tol
}

fn seg_seg_hits(a: (f64, f64), b: (f64, f64), c: (f64, f64), d: (f64, f64)) -> Vec<(f64, f64)> {
    let r = (b.0 - a.0, b.1 - a.1);
    let s = (d.0 - c.0, d.1 - c.1);
    let rxs = r.0 * s.1 - r.1 * s.0;
    let qmp = (c.0 - a.0, c.1 - a.1);
    let scale = r.0.hypot(r.1).max(s.0.hypot(s.1)).max(1.0);
    let eps = 1e-12 * scale;
    if rxs.abs() > eps {
        let t = (qmp.0 * s.1 - qmp.1 * s.0) / rxs;
        let u = (qmp.0 * r.1 - qmp.1 * r.0) / rxs;
        let tol = 1e-9;
        if t >= -tol && t <= 1.0 + tol && u >= -tol && u <= 1.0 + tol {
            return vec![(a.0 + t * r.0, a.1 + t * r.1)];
        }
        return Vec::new();
    }
    let collinear = (qmp.0 * r.1 - qmp.1 * r.0).abs() <= 1e-9 * scale * scale;
    if !collinear {
        return Vec::new();
    }
    let len2 = r.0 * r.0 + r.1 * r.1;
    if len2 <= 0.0 {
        return Vec::new();
    }
    let t0 = (qmp.0 * r.0 + qmp.1 * r.1) / len2;
    let t1 = ((d.0 - a.0) * r.0 + (d.1 - a.1) * r.1) / len2;
    let lo = t0.min(t1).max(0.0);
    let hi = t0.max(t1).min(1.0);
    let tol = 1e-12;
    if hi >= lo - tol && hi <= 1.0 + tol && lo >= -tol {
        let tm = 0.5 * (lo + hi).clamp(0.0, 1.0);
        return vec![(a.0 + tm * r.0, a.1 + tm * r.1)];
    }
    Vec::new()
}

fn seg_circle_hits(
    a: (f64, f64),
    b: (f64, f64),
    center: (f64, f64),
    radius: f64,
) -> Vec<(f64, f64)> {
    let d = (b.0 - a.0, b.1 - a.1);
    let f = (a.0 - center.0, a.1 - center.1);
    let aa = d.0 * d.0 + d.1 * d.1;
    if aa <= 0.0 {
        return Vec::new();
    }
    let bb = 2.0 * (f.0 * d.0 + f.1 * d.1);
    let cc = f.0 * f.0 + f.1 * f.1 - radius * radius;
    let disc = bb * bb - 4.0 * aa * cc;
    if disc < -1e-9 * (bb * bb).max(1.0) {
        return Vec::new();
    }
    let sq = disc.max(0.0).sqrt();
    let mut out = Vec::new();
    for t in [(-bb - sq) / (2.0 * aa), (-bb + sq) / (2.0 * aa)] {
        if (-1e-9..=1.0 + 1e-9).contains(&t) {
            let p = (a.0 + t * d.0, a.1 + t * d.1);
            if !out
                .iter()
                .any(|q: &(f64, f64)| (q.0 - p.0).hypot(q.1 - p.1) <= 1e-12)
            {
                out.push(p);
            }
        }
    }
    out
}

fn circle_circle_hits(c1: (f64, f64), r1: f64, c2: (f64, f64), r2: f64) -> Vec<(f64, f64)> {
    let dx = c2.0 - c1.0;
    let dy = c2.1 - c1.1;
    let d = dx.hypot(dy);
    if d <= 1e-12 {
        return Vec::new();
    }
    if d > r1 + r2 + 1e-9 || d < (r1 - r2).abs() - 1e-9 {
        return Vec::new();
    }
    let a = (r1 * r1 - r2 * r2 + d * d) / (2.0 * d);
    let h2 = r1 * r1 - a * a;
    let h = if h2 < 0.0 { 0.0 } else { h2.sqrt() };
    let ux = dx / d;
    let uy = dy / d;
    let bx = c1.0 + a * ux;
    let by = c1.1 + a * uy;
    let p1 = (bx - h * uy, by + h * ux);
    let p2 = (bx + h * uy, by - h * ux);
    if h <= 1e-12 {
        vec![p1]
    } else {
        vec![p1, p2]
    }
}

fn curve_hits(a: &CurveGeom, b: &CurveGeom) -> Vec<(f64, f64)> {
    match (a, b) {
        (CurveGeom::Seg(p0, p1), CurveGeom::Seg(q0, q1)) => seg_seg_hits(*p0, *p1, *q0, *q1),
        (CurveGeom::Seg(p0, p1), CurveGeom::Circle { center, radius })
        | (CurveGeom::Circle { center, radius }, CurveGeom::Seg(p0, p1)) => {
            seg_circle_hits(*p0, *p1, *center, *radius)
        }
        (
            CurveGeom::Seg(p0, p1),
            CurveGeom::Arc {
                center,
                radius,
                start_deg,
                sweep_deg,
            },
        )
        | (
            CurveGeom::Arc {
                center,
                radius,
                start_deg,
                sweep_deg,
            },
            CurveGeom::Seg(p0, p1),
        ) => seg_circle_hits(*p0, *p1, *center, *radius)
            .into_iter()
            .filter(|p| point_on_arc(*p, *center, *start_deg, *sweep_deg))
            .collect(),
        (
            CurveGeom::Circle {
                center: c1,
                radius: r1,
            },
            CurveGeom::Circle {
                center: c2,
                radius: r2,
            },
        ) => circle_circle_hits(*c1, *r1, *c2, *r2),
        (
            CurveGeom::Circle {
                center: c1,
                radius: r1,
            },
            CurveGeom::Arc {
                center,
                radius,
                start_deg,
                sweep_deg,
            },
        )
        | (
            CurveGeom::Arc {
                center,
                radius,
                start_deg,
                sweep_deg,
            },
            CurveGeom::Circle {
                center: c1,
                radius: r1,
            },
        ) => circle_circle_hits(*c1, *r1, *center, *radius)
            .into_iter()
            .filter(|p| point_on_arc(*p, *center, *start_deg, *sweep_deg))
            .collect(),
        (
            CurveGeom::Arc {
                center: c1,
                radius: r1,
                start_deg: s1,
                sweep_deg: w1,
            },
            CurveGeom::Arc {
                center: c2,
                radius: r2,
                start_deg: s2,
                sweep_deg: w2,
            },
        ) => circle_circle_hits(*c1, *r1, *c2, *r2)
            .into_iter()
            .filter(|p| point_on_arc(*p, *c1, *s1, *w1) && point_on_arc(*p, *c2, *s2, *w2))
            .collect(),
    }
}

fn curves_intersect(c1: &CurveGeom, c2: &CurveGeom, shared: &[(f64, f64)]) -> bool {
    curve_hits(c1, c2)
        .iter()
        .any(|p| !shared.iter().any(|q| (p.0 - q.0).hypot(p.1 - q.1) <= 1e-7))
}

fn point_in_polygon(p: (f64, f64), poly: &[(f64, f64)]) -> bool {
    let mut inside = false;
    let mut j = poly.len().saturating_sub(1);
    for i in 0..poly.len() {
        let (xi, yi) = poly[i];
        let (xj, yj) = poly[j];
        let crosses = (yi > p.1) != (yj > p.1);
        if crosses {
            let x_at = (xj - xi) * (p.1 - yi) / (yj - yi) + xi;
            if p.0 < x_at {
                inside = !inside;
            }
        }
        j = i;
    }
    inside
}

#[allow(dead_code)]
fn solve_dense(a: &mut [Vec<f64>], b: &mut [f64]) -> Option<Vec<f64>> {
    let n = b.len();
    for k in 0..n {
        let mut piv = k;
        let mut max_v = a[k][k].abs();
        for (r, row) in a.iter().enumerate().skip(k + 1) {
            if row[k].abs() > max_v {
                max_v = row[k].abs();
                piv = r;
            }
        }
        a.swap(k, piv);
        b.swap(k, piv);
        if a[k][k].abs() <= 1e-14 {
            return None;
        }
        let diag = a[k][k];
        for i in (k + 1)..n {
            let f = a[i][k] / diag;
            let (head, tail) = a.split_at_mut(i);
            for (dst, &src) in tail[0][k..n].iter_mut().zip(head[k][k..n].iter()) {
                *dst -= f * src;
            }
            b[i] -= f * b[k];
        }
    }
    let mut x = vec![0.0_f64; n];
    for i in (0..n).rev() {
        let mut sum = b[i];
        for j in (i + 1)..n {
            sum -= a[i][j] * x[j];
        }
        if a[i][i].abs() <= 1e-14 {
            return None;
        }
        x[i] = sum / a[i][i];
    }
    Some(x)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pt(id: usize, x: f64, y: f64, fixed: bool) -> AdvPoint {
        AdvPoint { id, x, y, fixed }
    }

    #[test]
    fn rectangle_is_fully_constrained_with_zero_dof() {
        // Corner 0 fixed at origin, corner 1 horizontal + length 2, corner 2
        // offset from corner 1 by (0, 1), corner 3 offset from 0 by (0, 1) and
        // from 2 by (-2, 0).
        let mut sk = SketchProfile {
            points: vec![
                pt(0, 0.0, 0.0, true),
                pt(1, 2.0, 0.0, false),
                pt(2, 2.0, 1.0, false),
                pt(3, 0.0, 1.0, false),
            ],
            lines: vec![[0, 1], [1, 2], [2, 3], [3, 0]],
            circles: vec![],
            arcs: vec![],
            ellipses: vec![],
            splines: vec![],
            constraints: vec![
                AdvancedConstraint::Horizontal { a: 0, b: 1 },
                AdvancedConstraint::DistanceX {
                    a: 0,
                    b: 1,
                    value_m: 2.0,
                },
                AdvancedConstraint::Vertical { a: 1, b: 2 },
                AdvancedConstraint::DistanceY {
                    a: 1,
                    b: 2,
                    value_m: 1.0,
                },
                AdvancedConstraint::Vertical { a: 0, b: 3 },
                AdvancedConstraint::DistanceY {
                    a: 0,
                    b: 3,
                    value_m: 1.0,
                },
            ],
            ..Default::default()
        };
        let rep = sk.solve(200, 1e-9).expect("rectangle solves");
        assert!(rep.converged, "{rep:?}");
        assert_eq!(rep.free_dofs, 0, "{rep:?}");
        assert_eq!(rep.status, "fully-constrained");
        assert!(rep.fully_constrained);
        let prof = sk.validate_profile().expect("closed rectangle");
        assert!(prof.closed);
        assert_eq!(prof.loops.len(), 1);
        assert_eq!(prof.loops[0].kind, "outer");
        assert!(
            (prof.loops[0].signed_area_m2 - 2.0).abs() < 1e-9,
            "{prof:?}"
        );
    }

    #[test]
    fn tangent_circle_gets_its_radius_and_touches_the_line() {
        let mut sk = SketchProfile {
            points: vec![
                pt(0, 0.0, 0.0, true),
                pt(1, 4.0, 0.0, true),
                pt(2, 2.0, 3.0, false), // circle centre, free
            ],
            lines: vec![[0, 1]],
            circles: vec![SketchCircle {
                center: 2,
                radius_m: 0.4,
                construction: false,
            }],
            arcs: vec![],
            ellipses: vec![],
            splines: vec![],
            constraints: vec![
                AdvancedConstraint::TangentLineCircle {
                    line: [0, 1],
                    circle: 0,
                },
                AdvancedConstraint::DistanceX {
                    a: 0,
                    b: 2,
                    value_m: 2.0,
                },
                AdvancedConstraint::DistanceY {
                    a: 0,
                    b: 2,
                    value_m: 1.0,
                },
                AdvancedConstraint::Diameter {
                    circle: 0,
                    value_m: 2.0,
                },
            ],
            ..Default::default()
        };
        let rep = sk.solve(200, 1e-9).expect("tangent solves");
        assert!(rep.converged, "{rep:?}");
        assert!(
            (sk.circles[0].radius_m - 1.0).abs() < 1e-9,
            "{:?}",
            sk.circles
        );
        assert!((sk.points[2].y - 1.0).abs() < 1e-9);
    }

    #[test]
    fn symmetric_midpoint_and_point_on_line_hold() {
        let mut sk = SketchProfile {
            points: vec![
                pt(0, 0.0, 0.0, true),
                pt(1, 2.0, 0.0, true),
                pt(2, -1.0, 0.0, true),
                pt(3, 3.5, 1.2, false),
                pt(4, 0.4, 0.6, false),
            ],
            lines: vec![],
            circles: vec![],
            arcs: vec![],
            ellipses: vec![],
            splines: vec![],
            constraints: vec![
                AdvancedConstraint::Symmetric {
                    a: 2,
                    b: 3,
                    axis: [0, 1],
                },
                AdvancedConstraint::Midpoint {
                    point: 4,
                    a: 2,
                    b: 3,
                },
                AdvancedConstraint::PointOnLine {
                    point: 4,
                    line: [0, 1],
                },
            ],
            ..Default::default()
        };
        // Point 3 is the mirror of point 2 (-1, 0) across the x-axis, so it
        // lands at (-1, 0); point 4 is its midpoint on the axis.
        let rep = sk.solve(200, 1e-9).expect("symmetric solve");
        assert!(rep.converged, "{rep:?}");
        assert!(
            (sk.points[4].x + 1.0).abs() < 1e-9,
            "midpoint x = {}",
            sk.points[4].x
        );
        assert!(sk.points[4].y.abs() < 1e-9);
        assert!(
            (sk.points[3].x + 1.0).abs() < 1e-9,
            "mirror x = {}",
            sk.points[3].x
        );
        assert!(sk.points[3].y.abs() < 1e-9, "mirror y = {}", sk.points[3].y);
    }

    #[test]
    fn angle_parallel_and_collinear_constraints_agree() {
        let mut sk = SketchProfile {
            points: vec![
                pt(0, 0.0, 0.0, true),
                pt(1, 1.0, 0.0, true),
                pt(2, 0.0, 0.0, true),
                pt(3, 2.0, 0.3, false),
                pt(4, 1.0, 0.1, false),
                pt(5, 2.0, 0.1, false),
            ],
            lines: vec![],
            circles: vec![],
            arcs: vec![],
            ellipses: vec![],
            splines: vec![],
            constraints: vec![
                AdvancedConstraint::Angle {
                    line_a: [0, 1],
                    line_b: [2, 3],
                    value_deg: 90.0,
                },
                AdvancedConstraint::Distance {
                    a: 2,
                    b: 3,
                    value_m: 2.0,
                },
                AdvancedConstraint::Collinear { a: 0, b: 4, c: 5 },
            ],
            ..Default::default()
        };
        let rep = sk.solve(200, 1e-9).expect("angle solves");
        assert!(rep.converged, "{rep:?}");
        assert!(
            (sk.points[3].x - 0.0).abs() < 1e-7,
            "x = {}",
            sk.points[3].x
        );
        assert!(
            (sk.points[3].y - 2.0).abs() < 1e-6,
            "y = {}",
            sk.points[3].y
        );
        // Collinear points 0, 4, 5.
        let cross = sk.points[4].x * sk.points[5].y - sk.points[4].y * sk.points[5].x;
        assert!(cross.abs() < 1e-8, "cross = {cross}");
    }

    #[test]
    fn under_and_over_constrained_statuses_are_reported() {
        // Two free points with one distance: 3 DOF remain.
        let mut under = SketchProfile {
            points: vec![pt(0, 0.0, 0.0, false), pt(1, 2.3, 0.2, false)],
            constraints: vec![AdvancedConstraint::Distance {
                a: 0,
                b: 1,
                value_m: 2.0,
            }],
            ..Default::default()
        };
        let rep = under.solve(100, 1e-10).expect("under-constrained solves");
        assert!(rep.converged);
        assert_eq!(rep.free_dofs, 3, "{rep:?}");
        assert_eq!(rep.status, "under-constrained");
        assert!(!rep.fully_constrained);

        // Fully fixed pair + the same distance again is redundant, not
        // inconsistent: it converges and reports the duplicate row.
        let mut over = SketchProfile {
            points: vec![pt(0, 0.0, 0.0, true), pt(1, 2.0, 0.0, true)],
            constraints: vec![
                AdvancedConstraint::Distance {
                    a: 0,
                    b: 1,
                    value_m: 2.0,
                },
                AdvancedConstraint::Distance {
                    a: 0,
                    b: 1,
                    value_m: 2.0,
                },
            ],
            ..Default::default()
        };
        let rep = over.solve(10, 1e-9).expect("redundant still solves");
        assert!(rep.converged);
        assert!(rep.over_constrained, "{rep:?}");
        assert_eq!(rep.redundant_equations, 2, "{rep:?}");
        assert_eq!(rep.status, "over-constrained");
    }

    #[test]
    fn conflicting_constraints_report_inconsistent_not_success() {
        let mut sk = SketchProfile {
            points: vec![pt(0, 0.0, 0.0, true), pt(1, 2.0, 0.0, true)],
            constraints: vec![AdvancedConstraint::Distance {
                a: 0,
                b: 1,
                value_m: 3.0,
            }],
            ..Default::default()
        };
        let rep = sk.solve(5, 1e-9).expect("fixed-point conflict is a report");
        assert!(!rep.converged, "{rep:?}");
        assert_eq!(rep.status, "inconsistent");
        assert!(rep.free_dofs == 0);
    }

    #[test]
    fn circle_constraints_cover_concentric_equal_and_negative_radius() {
        let mut sk = SketchProfile {
            points: vec![pt(0, 0.0, 0.0, true), pt(1, 0.4, -0.3, false)],
            circles: vec![
                SketchCircle {
                    center: 0,
                    radius_m: 1.0,
                    construction: false,
                },
                SketchCircle {
                    center: 1,
                    radius_m: 0.6,
                    construction: false,
                },
            ],
            constraints: vec![
                AdvancedConstraint::Concentric {
                    circle_a: 0,
                    circle_b: 1,
                },
                AdvancedConstraint::EqualRadius {
                    circle_a: 0,
                    circle_b: 1,
                },
            ],
            ..Default::default()
        };
        let rep = sk.solve(100, 1e-9).expect("concentric solves");
        assert!(rep.converged);
        assert!((sk.points[1].x).abs() < 1e-9 && (sk.points[1].y).abs() < 1e-9);
        assert!(
            (sk.circles[0].radius_m - 0.8).abs() < 1e-9,
            "{:?}",
            sk.circles
        );
        assert!(
            (sk.circles[1].radius_m - 0.8).abs() < 1e-9,
            "{:?}",
            sk.circles
        );

        let mut bad = SketchProfile {
            points: vec![pt(0, 0.0, 0.0, true)],
            circles: vec![SketchCircle {
                center: 0,
                radius_m: 0.5,
                construction: false,
            }],
            constraints: vec![AdvancedConstraint::Radius {
                circle: 0,
                value_m: -1.0,
            }],
            ..Default::default()
        };
        assert!(matches!(
            bad.solve(10, 1e-9),
            Err(AdvSketchError::BadValue { .. })
        ));
    }

    #[test]
    fn profile_validation_classifies_holes_and_refuses_open_chains() {
        // Outer square 4 x 4 (CCW) and an inner square 2 x 2 (CCW as written,
        // still classified by nesting depth, not winding).
        let sk = SketchProfile {
            points: vec![
                pt(0, 0.0, 0.0, true),
                pt(1, 4.0, 0.0, true),
                pt(2, 4.0, 4.0, true),
                pt(3, 0.0, 4.0, true),
                pt(4, 1.0, 1.0, true),
                pt(5, 3.0, 1.0, true),
                pt(6, 3.0, 3.0, true),
                pt(7, 1.0, 3.0, true),
            ],
            lines: vec![
                [0, 1],
                [1, 2],
                [2, 3],
                [3, 0],
                [4, 5],
                [5, 6],
                [6, 7],
                [7, 4],
            ],
            ..Default::default()
        };
        let rep = sk.validate_profile().expect("two loops");
        assert!(rep.closed);
        assert_eq!(rep.loops.len(), 2);
        assert_eq!(rep.outer_loops, 1);
        assert_eq!(rep.hole_loops, 1);
        let outer = rep.loops.iter().find(|l| l.kind == "outer").unwrap();
        let hole = rep.loops.iter().find(|l| l.kind == "hole").unwrap();
        assert_eq!(outer.nesting_depth, 0);
        assert_eq!(hole.nesting_depth, 1);
        assert!((outer.signed_area_m2.abs() - 16.0).abs() < 1e-9);
        assert!((hole.signed_area_m2.abs() - 4.0).abs() < 1e-9);

        // Remove one edge: the two dangling corners have degree 1.
        let mut open = sk.clone();
        open.lines.pop();
        let err = open
            .validate_profile()
            .expect_err("open profile must refuse");
        assert!(matches!(err, AdvSketchError::OpenProfile(_, 1)), "{err}");
    }

    #[test]
    fn entities_validate_and_round_trip_as_json() {
        let sk = SketchProfile {
            points: vec![
                pt(0, 0.0, 0.0, true),
                pt(1, 1.0, 0.0, false),
                pt(2, 1.0, 1.0, false),
                pt(3, 0.0, 1.0, false),
            ],
            lines: vec![[0, 1], [1, 2]],
            circles: vec![SketchCircle {
                center: 0,
                radius_m: 2.0,
                construction: false,
            }],
            arcs: vec![SketchArc {
                center: 0,
                start: 1,
                end: 3,
                construction: false,
            }],
            ellipses: vec![SketchEllipse {
                center: 0,
                rx_m: 2.0,
                ry_m: 1.0,
                construction: false,
            }],
            splines: vec![SketchSpline {
                control_points: vec![0, 1, 2],
                closed: false,
                construction: false,
            }],
            constraints: vec![AdvancedConstraint::Radius {
                circle: 0,
                value_m: 2.0,
            }],
            ..Default::default()
        };
        sk.validate().expect("valid entities");
        let json = serde_json::to_string(&sk).expect("serialize");
        let back: SketchProfile = serde_json::from_str(&json).expect("deserialize");
        assert_eq!(back, sk);

        let mut bad_spline = sk.clone();
        bad_spline.splines[0].control_points = vec![0, 1];
        assert!(matches!(
            bad_spline.validate(),
            Err(AdvSketchError::BadSpline(2))
        ));

        let mut bad_ellipse = sk.clone();
        bad_ellipse.ellipses[0].rx_m = -1.0;
        assert!(matches!(
            bad_ellipse.validate(),
            Err(AdvSketchError::BadValue { .. })
        ));

        // Unknown field in JSON is refused, not ignored.
        let bad_json = json.replace("\"closed\":false", "\"closed\":false,\"mystery\":1");
        assert!(serde_json::from_str::<SketchProfile>(&bad_json).is_err());
    }

    #[test]
    fn all_twenty_constraint_kinds_are_named() {
        let constraints = vec![
            AdvancedConstraint::Coincident { a: 0, b: 1 },
            AdvancedConstraint::Horizontal { a: 0, b: 1 },
            AdvancedConstraint::Vertical { a: 0, b: 1 },
            AdvancedConstraint::Parallel {
                line_a: [0, 1],
                line_b: [0, 1],
            },
            AdvancedConstraint::Perpendicular {
                line_a: [0, 1],
                line_b: [0, 1],
            },
            AdvancedConstraint::Collinear { a: 0, b: 1, c: 2 },
            AdvancedConstraint::TangentLineCircle {
                line: [0, 1],
                circle: 0,
            },
            AdvancedConstraint::Concentric {
                circle_a: 0,
                circle_b: 1,
            },
            AdvancedConstraint::EqualRadius {
                circle_a: 0,
                circle_b: 1,
            },
            AdvancedConstraint::EqualLength {
                line_a: [0, 1],
                line_b: [0, 1],
            },
            AdvancedConstraint::Symmetric {
                a: 0,
                b: 1,
                axis: [0, 1],
            },
            AdvancedConstraint::Midpoint {
                point: 0,
                a: 1,
                b: 2,
            },
            AdvancedConstraint::PointOnLine {
                point: 0,
                line: [1, 2],
            },
            AdvancedConstraint::DistanceX {
                a: 0,
                b: 1,
                value_m: 1.0,
            },
            AdvancedConstraint::DistanceY {
                a: 0,
                b: 1,
                value_m: 1.0,
            },
            AdvancedConstraint::Distance {
                a: 0,
                b: 1,
                value_m: 1.0,
            },
            AdvancedConstraint::Radius {
                circle: 0,
                value_m: 1.0,
            },
            AdvancedConstraint::Diameter {
                circle: 0,
                value_m: 1.0,
            },
            AdvancedConstraint::Angle {
                line_a: [0, 1],
                line_b: [0, 1],
                value_deg: 45.0,
            },
            AdvancedConstraint::Fixed {
                point: 0,
                x_m: 0.0,
                y_m: 0.0,
            },
        ];
        let sk = SketchProfile {
            constraints,
            ..Default::default()
        };
        let kinds = sk.constraint_kinds();
        assert_eq!(kinds.len(), 20, "{kinds:?}");
    }

    #[test]
    fn missing_references_and_bad_tolerance_are_refused_by_name() {
        let mut sk = SketchProfile {
            points: vec![pt(0, 0.0, 0.0, true)],
            constraints: vec![AdvancedConstraint::Coincident { a: 0, b: 7 }],
            ..Default::default()
        };
        assert!(matches!(
            sk.solve(10, 1e-9),
            Err(AdvSketchError::UnknownPoint(7))
        ));
        let mut bad = SketchProfile {
            points: vec![pt(0, 0.0, 0.0, true)],
            constraints: vec![AdvancedConstraint::Radius {
                circle: 3,
                value_m: 1.0,
            }],
            ..Default::default()
        };
        assert!(matches!(
            bad.solve(10, 1e-9),
            Err(AdvSketchError::UnknownCircle { index: 3, .. })
        ));
        let mut tol = SketchProfile {
            points: vec![pt(0, 0.0, 0.0, true)],
            ..Default::default()
        };
        assert!(matches!(
            tol.solve(10, 0.0),
            Err(AdvSketchError::BadTolerance(_))
        ));
    }

    #[test]
    fn over_constrained_sketch_identifies_redundant_residual_rows() {
        let mut sk = SketchProfile {
            points: vec![pt(0, 0.0, 0.0, true), pt(1, 2.0, 0.0, false)],
            constraints: vec![
                AdvancedConstraint::Horizontal { a: 0, b: 1 },
                AdvancedConstraint::Distance {
                    a: 0,
                    b: 1,
                    value_m: 2.0,
                },
                // Duplicate/conflicting distance on the exact same pair
                AdvancedConstraint::Distance {
                    a: 0,
                    b: 1,
                    value_m: 3.0,
                },
            ],
            ..Default::default()
        };
        let redundant = sk.diagnose_redundant_rows(1e-9).unwrap();
        assert_eq!(
            redundant.len(),
            1,
            "expected exactly 1 redundant/conflicting residual row, got {redundant:?}"
        );
    }
}
