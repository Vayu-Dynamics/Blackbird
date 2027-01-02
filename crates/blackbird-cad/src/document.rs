// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Parametric CAD document, feature graph and persistent topological naming
//! (Milestone 2).
//!
//! This is additive to the existing mesh-based [`crate::feature_tree`]: it adds
//! a persistent, versioned document with stable feature IDs, parameters,
//! rollback/suppress, undo/redo, source-geometry preservation, explicit
//! capability labels for each feature kind, and geometry-anchored topological
//! names (never raw kernel indices).
//!
//! Geometry evaluation support is honest per operation: operations with a real
//! evaluator are `implemented`; operations that need an exact kernel boolean or
//! have no verified evaluator are `design-only` and are refused by name by
//! [`CadDocument::recompute`] — never silently approximated by a mesh boolean.
//! Display tessellation is produced from the evaluated shape and is never
//! written back as the source.

use std::collections::{BTreeMap, BTreeSet};

use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use thiserror::Error;

use crate::feature_tree::{self, FeatureNode, FeatureOp, FeatureTree};

pub use crate::plane_frame::PlaneFrame;

/// Version of the persisted document schema. Unknown versions are refused.
pub const DOCUMENT_SCHEMA_VERSION: &str = "0.1.0";
pub const MAX_FEATURES_PER_PART: usize = 4096;
pub const MAX_PARAMETERS: usize = 1024;

/// Lower-case hexadecimal SHA-256 digest, matching the workspace's hashing output.
fn hex_lower(bytes: &[u8]) -> String {
    use std::fmt::Write as _;
    let mut out = String::with_capacity(bytes.len() * 2);
    for b in bytes {
        let _ = write!(out, "{b:02x}");
    }
    out
}

#[derive(Debug, Error)]
pub enum DocumentError {
    #[error("document schema_version '{found}' is not supported (expected '{expected}')")]
    UnsupportedSchema { found: String, expected: String },
    #[error("duplicate {kind} id '{id}'")]
    DuplicateId { kind: String, id: String },
    #[error("unknown part '{0}'")]
    UnknownPart(String),
    #[error("unknown feature '{0}'")]
    UnknownFeature(String),
    #[error("feature '{feature}' depends on '{dependency}', which does not exist")]
    UnknownDependency { feature: String, dependency: String },
    #[error("feature dependency cycle detected: {0}")]
    DependencyCycle(String),
    #[error("feature '{feature}' appears before its dependency '{dependency}'; features are evaluated in order")]
    DependencyOrder { feature: String, dependency: String },
    #[error("too many features in part '{part}' ({count} > {max})")]
    TooManyFeatures {
        part: String,
        count: usize,
        max: usize,
    },
    #[error("invalid parameter '{name}': {message}")]
    InvalidParameter { name: String, message: String },
    #[error("feature '{feature}' uses operation '{op}', which is {status}: {detail}")]
    UnsupportedFeature {
        feature: String,
        op: String,
        status: String,
        detail: String,
    },
    #[error("feature '{feature}' has invalid parameter '{field}': {message}")]
    InvalidFeatureParameter {
        feature: String,
        field: String,
        message: String,
    },
    #[error("rollback index {index} is past the end of part '{part}' ({len} feature(s))")]
    BadRollback {
        part: String,
        index: usize,
        len: usize,
    },
    #[error("nothing to undo")]
    NothingToUndo,
    #[error("nothing to redo")]
    NothingToRedo,
    #[error("geometry evaluation failed for feature '{feature}': {message}")]
    Evaluation { feature: String, message: String },
    #[error("part '{0}' has no evaluable geometry")]
    NoGeometry(String),
    #[error("topological name '{name}' could not be resolved: {reason}")]
    TopologyNameLost { name: String, reason: String },
    #[error("feature '{feature}' cannot be deleted; downstream feature(s) depend on it: {}", dependents.join(", "))]
    FeatureHasDependents {
        feature: String,
        dependents: Vec<String>,
    },
    #[error("feature '{feature}' is derived from sketch '{sketch}', which is not in the document; the last valid operation is preserved")]
    SourceSketchMissing { feature: String, sketch: String },
}

/// How completely an operation is implemented today.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum SupportLevel {
    Implemented,
    DesignOnly,
}

/// One edge of a closed planar sketch profile in local sketch-plane
/// coordinates (metres); the owning operation's [`PlaneFrame`] places it in
/// world space (identity XY for a plain XY sketch).
///
/// Angles are degrees, counter-clockwise from the local +X axis. An `Arc` sweeps
/// counter-clockwise from `start_deg` to `end_deg` with a positive sweep
/// strictly below 360 degrees; a full turn is a `Circle`, which must be the
/// only segment in its wire. These profiles are evaluated by the exact kernel
/// (`recompute_exact`); the pure-Rust preview evaluator does not approximate
/// them.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum WireSegment {
    Line {
        start: [f64; 2],
        end: [f64; 2],
    },
    Arc {
        center: [f64; 2],
        radius_m: f64,
        start_deg: f64,
        end_deg: f64,
    },
    Circle {
        center: [f64; 2],
        radius_m: f64,
    },
    Ellipse {
        center: [f64; 2],
        major_radius_m: f64,
        minor_radius_m: f64,
        #[serde(default)]
        rotation_deg: f64,
    },
    Spline {
        points: Vec<[f64; 2]>,
        #[serde(default)]
        closed: bool,
    },
}

/// Maximum segment count in one curved sketch profile wire.
pub const MAX_WIRE_SEGMENTS: usize = 256;

/// Validates a closed wire profile (same rule as the `bb-geom/1` protocol):
/// finite positive radii, non-degenerate arc sweeps, a lone full circle, and a
/// closed loop within `WIRE_CLOSURE_TOL_M`.
#[allow(clippy::needless_range_loop)]
pub fn validate_wire_segments(
    feature: &str,
    field: &str,
    segments: &[WireSegment],
) -> Result<(), DocumentError> {
    const WIRE_CLOSURE_TOL_M: f64 = 1e-6;
    let bad = |message: String| DocumentError::InvalidFeatureParameter {
        feature: feature.to_string(),
        field: field.to_string(),
        message,
    };
    if segments.is_empty() {
        return Err(bad("a closed profile needs at least one segment".into()));
    }
    if segments.len() > MAX_WIRE_SEGMENTS {
        return Err(bad(format!(
            "profile has {} segments, above the limit of {MAX_WIRE_SEGMENTS}",
            segments.len()
        )));
    }
    let start_of = |segment: &WireSegment| -> Option<[f64; 2]> {
        match segment {
            WireSegment::Line { start, .. } => Some(*start),
            WireSegment::Arc {
                center,
                radius_m,
                start_deg,
                ..
            } => {
                let a = start_deg.to_radians();
                Some([
                    center[0] + radius_m * a.cos(),
                    center[1] + radius_m * a.sin(),
                ])
            }
            WireSegment::Circle { .. } | WireSegment::Ellipse { .. } => None,
            WireSegment::Spline { points, closed } => {
                if *closed { None } else { points.first().copied() }
            }
        }
    };
    let end_of = |segment: &WireSegment| -> Option<[f64; 2]> {
        match segment {
            WireSegment::Line { end, .. } => Some(*end),
            WireSegment::Arc {
                center,
                radius_m,
                end_deg,
                ..
            } => {
                let a = end_deg.to_radians();
                Some([
                    center[0] + radius_m * a.cos(),
                    center[1] + radius_m * a.sin(),
                ])
            }
            WireSegment::Circle { .. } | WireSegment::Ellipse { .. } => None,
            WireSegment::Spline { points, closed } => {
                if *closed { None } else { points.last().copied() }
            }
        }
    };
    for (i, segment) in segments.iter().enumerate() {
        match segment {
            WireSegment::Line { start, end } => {
                if start.iter().chain(end.iter()).any(|v| !v.is_finite()) {
                    return Err(bad(format!("segment {i} has a non-finite point")));
                }
                let dx = end[0] - start[0];
                let dy = end[1] - start[1];
                if (dx * dx + dy * dy).sqrt() <= 1e-12 {
                    return Err(bad(format!("segment {i} is a zero-length line")));
                }
            }
            WireSegment::Arc {
                center,
                radius_m,
                start_deg,
                end_deg,
            } => {
                if center.iter().any(|v| !v.is_finite())
                    || !radius_m.is_finite()
                    || !start_deg.is_finite()
                    || !end_deg.is_finite()
                {
                    return Err(bad(format!("segment {i} has a non-finite value")));
                }
                if *radius_m <= 0.0 {
                    return Err(bad(format!(
                        "segment {i} radius_m must be finite and positive, got {radius_m}"
                    )));
                }
                let sweep = (end_deg - start_deg).rem_euclid(360.0);
                if sweep <= 1e-9 || sweep >= 360.0 - 1e-9 {
                    return Err(bad(format!(
                        "segment {i} arc sweep must be strictly between 0 and 360 degrees; use a circle for a full turn"
                    )));
                }
            }
            WireSegment::Circle { center, radius_m } => {
                if center.iter().any(|v| !v.is_finite()) || !radius_m.is_finite() {
                    return Err(bad(format!("segment {i} has a non-finite value")));
                }
                if *radius_m <= 0.0 {
                    return Err(bad(format!(
                        "segment {i} radius_m must be finite and positive, got {radius_m}"
                    )));
                }
                if segments.len() != 1 {
                    return Err(bad(format!(
                        "segment {i} is a full circle and must be the only segment in its wire"
                    )));
                }
            }
            WireSegment::Ellipse {
                center,
                major_radius_m,
                minor_radius_m,
                rotation_deg,
            } => {
                if center.iter().any(|v| !v.is_finite())
                    || !major_radius_m.is_finite()
                    || !minor_radius_m.is_finite()
                    || !rotation_deg.is_finite()
                {
                    return Err(bad(format!("segment {i} ellipse has a non-finite value")));
                }
                if *major_radius_m <= 0.0
                    || *minor_radius_m <= 0.0
                    || *major_radius_m < *minor_radius_m
                {
                    return Err(bad(format!(
                        "segment {i} ellipse requires major_radius_m >= minor_radius_m > 0"
                    )));
                }
                if segments.len() != 1 {
                    return Err(bad(format!(
                        "segment {i} full ellipse must be the only segment in its wire"
                    )));
                }
            }
            WireSegment::Spline { points, closed } => {
                if points.len() < if *closed { 3 } else { 2 }
                    || points.iter().flatten().any(|v| !v.is_finite())
                {
                    return Err(bad(format!("segment {i} spline has invalid points")));
                }
                if *closed && segments.len() != 1 {
                    return Err(bad(format!(
                        "segment {i} closed spline must be the only segment in its wire"
                    )));
                }
            }
        }
    }
    if segments.len() == 1 {
        let is_self_closed = matches!(
            segments[0],
            WireSegment::Circle { .. }
                | WireSegment::Ellipse { .. }
                | WireSegment::Spline { closed: true, .. }
        );
        if !is_self_closed {
            return Err(bad(
                "a single line or arc does not form a closed profile; use a circle/ellipse/closed spline or add segments"
                    .into(),
            ));
        }
        return Ok(());
    }
    for i in 0..segments.len() {
        let next = (i + 1) % segments.len();
        let end = end_of(&segments[i]).expect("only circles have no endpoints");
        let start = start_of(&segments[next]).expect("only circles have no endpoints");
        let gap = ((end[0] - start[0]).powi(2) + (end[1] - start[1]).powi(2)).sqrt();
        if gap > WIRE_CLOSURE_TOL_M {
            return Err(bad(format!(
                "profile is not closed: segment {i} ends at ({:.6}, {:.6}) but segment {next} starts at ({:.6}, {:.6}) (gap {gap:.3e} m)",
                end[0], end[1], start[0], start[1]
            )));
        }
    }
    Ok(())
}

/// Operation kind. Several are deliberately design-only until an exact-kernel
/// or verified evaluator exists; they are refused by name rather than faked.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum CadOperation {
    // Primitives
    Box {
        width_m: f64,
        height_m: f64,
        depth_m: f64,
    },
    Cylinder {
        radius_m: f64,
        height_m: f64,
    },
    Sphere {
        radius_m: f64,
    },
    Cone {
        bottom_radius_m: f64,
        top_radius_m: f64,
        height_m: f64,
    },
    Torus {
        major_radius_m: f64,
        minor_radius_m: f64,
    },
    Wedge {
        width_m: f64,
        depth_m: f64,
        height_m: f64,
    },
    // Sketch-based features
    Extrude {
        polygon_xy: Vec<[f64; 2]>,
        depth_m: f64,
        symmetric: bool,
    },
    /// Curved closed-wire profile extruded along its sketch-plane normal
    /// (exact kernel only). `segments` are in local sketch coordinates;
    /// `frame` is a snapshot of the sketch plane taken when the feature
    /// was derived — it is not re-resolved against a face or datum, so
    /// editing the source sketch re-derives it. The identity XY frame
    /// (extrusion along +Z) is the serde default and is skipped when
    /// serializing, keeping existing XY documents byte-identical.
    ExtrudeWire {
        segments: Vec<WireSegment>,
        depth_m: f64,
        symmetric: bool,
        #[serde(default, skip_serializing_if = "PlaneFrame::is_identity")]
        frame: PlaneFrame,
    },
    Revolve {
        radius_m: f64,
        height_m: f64,
        segments: usize,
    },
    Loft {
        sections: Vec<Vec<[f64; 3]>>,
    },
    Sweep {
        profile_xy: Vec<[f64; 2]>,
        path_xy: Vec<[f64; 2]>,
    },
    Hole {
        diameter_m: f64,
        depth_m: f64,
    },
    CutExtrude {
        polygon_xy: Vec<[f64; 2]>,
        depth_m: f64,
    },
    Pocket {
        width_m: f64,
        depth_m: f64,
    },
    /// Sketch-profile pocket on the top face of the previous solid (exact kernel only).
    PocketAt {
        polygon_xy: Vec<[f64; 2]>,
        depth_m: f64,
        through_all: bool,
    },
    /// Curved closed-wire pocket on the top face of the previous solid (exact kernel only).
    PocketWireAt {
        segments: Vec<WireSegment>,
        depth_m: f64,
        through_all: bool,
    },
    /// Cylindrical hole on the top face of the previous solid (exact kernel only).
    HoleAt {
        center_xy_m: [f64; 2],
        diameter_m: f64,
        depth_m: f64,
        through_all: bool,
    },
    Groove {
        radius_m: f64,
        width_m: f64,
    },
    Slot {
        length_m: f64,
        width_m: f64,
    },
    Rib {
        thickness_m: f64,
        height_m: f64,
    },
    Draft {
        angle_deg: f64,
    },
    // Dress-up
    Fillet {
        radius_m: f64,
        segments: usize,
    },
    Chamfer {
        distance_m: f64,
    },
    Shell {
        thickness_m: f64,
    },
    // Patterns / transforms
    LinearPattern {
        count: usize,
        spacing_x_m: f64,
    },
    CircularPattern {
        count: usize,
        angle_deg: f64,
    },
    Mirror {
        axis: String,
    },
    Transform {
        translate_m: [f64; 3],
        rotate_deg: [f64; 3],
        scale: f64,
    },
    // Booleans (require an exact kernel worker; never a mesh boolean)
    Boolean {
        mode: String,
        tool_feature: String,
    },
    // Datums (no solid geometry; recorded for later features)
    DatumPlane {
        normal: [f64; 3],
        offset_m: f64,
    },
    DatumAxis {
        direction: [f64; 3],
    },
    DatumPoint {
        position_m: [f64; 3],
    },
    // Advanced surface features (design-only)
    SurfaceExtrude {
        profile_xy: Vec<[f64; 2]>,
        depth_m: f64,
    },
    SurfaceRevolve {
        radius_m: f64,
        height_m: f64,
    },
    SurfaceSweep {
        profile_xy: Vec<[f64; 2]>,
        path_xy: Vec<[f64; 2]>,
    },
    SurfaceLoft {
        sections: Vec<Vec<[f64; 3]>>,
    },
}

impl CadOperation {
    pub fn kind_name(&self) -> &'static str {
        match self {
            Self::Box { .. } => "box",
            Self::Cylinder { .. } => "cylinder",
            Self::Sphere { .. } => "sphere",
            Self::Cone { .. } => "cone",
            Self::Torus { .. } => "torus",
            Self::Wedge { .. } => "wedge",
            Self::Extrude { .. } => "extrude",
            Self::ExtrudeWire { .. } => "extrude_wire",
            Self::Revolve { .. } => "revolve",
            Self::Loft { .. } => "loft",
            Self::Sweep { .. } => "sweep",
            Self::Hole { .. } => "hole",
            Self::CutExtrude { .. } => "cut_extrude",
            Self::Pocket { .. } => "pocket",
            Self::PocketAt { .. } => "pocket_at",
            Self::PocketWireAt { .. } => "pocket_wire_at",
            Self::HoleAt { .. } => "hole_at",
            Self::Groove { .. } => "groove",
            Self::Slot { .. } => "slot",
            Self::Rib { .. } => "rib",
            Self::Draft { .. } => "draft",
            Self::Fillet { .. } => "fillet",
            Self::Chamfer { .. } => "chamfer",
            Self::Shell { .. } => "shell",
            Self::LinearPattern { .. } => "linear_pattern",
            Self::CircularPattern { .. } => "circular_pattern",
            Self::Mirror { .. } => "mirror",
            Self::Transform { .. } => "transform",
            Self::Boolean { .. } => "boolean",
            Self::DatumPlane { .. } => "datum_plane",
            Self::DatumAxis { .. } => "datum_axis",
            Self::DatumPoint { .. } => "datum_point",
            Self::SurfaceExtrude { .. } => "surface_extrude",
            Self::SurfaceRevolve { .. } => "surface_revolve",
            Self::SurfaceSweep { .. } => "surface_sweep",
            Self::SurfaceLoft { .. } => "surface_loft",
        }
    }

    /// Support label for this operation. Everything marked `Implemented` has a
    /// deterministic evaluator in this module or delegates to the existing
    /// pure-Rust feature evaluator; `DesignOnly` is refused by `recompute`.
    pub fn support_level(&self) -> SupportLevel {
        match self {
            Self::Box { .. }
            | Self::Cylinder { .. }
            | Self::Sphere { .. }
            | Self::Cone { .. }
            | Self::Torus { .. }
            | Self::Wedge { .. }
            | Self::Extrude { .. }
            | Self::Revolve { .. }
            | Self::Loft { .. }
            | Self::Fillet { .. }
            | Self::Chamfer { .. }
            | Self::Shell { .. }
            | Self::LinearPattern { .. }
            | Self::Transform { .. }
            | Self::DatumPlane { .. }
            | Self::DatumAxis { .. }
            | Self::DatumPoint { .. } => SupportLevel::Implemented,
            Self::Boolean { .. } => SupportLevel::DesignOnly,
            Self::Sweep { .. }
            | Self::Hole { .. }
            | Self::CutExtrude { .. }
            | Self::Pocket { .. }
            | Self::PocketAt { .. }
            | Self::PocketWireAt { .. }
            | Self::ExtrudeWire { .. }
            | Self::HoleAt { .. }
            | Self::Groove { .. }
            | Self::Slot { .. }
            | Self::Rib { .. }
            | Self::Draft { .. }
            | Self::CircularPattern { .. }
            | Self::Mirror { .. }
            | Self::SurfaceExtrude { .. }
            | Self::SurfaceRevolve { .. }
            | Self::SurfaceSweep { .. }
            | Self::SurfaceLoft { .. } => SupportLevel::DesignOnly,
        }
    }

    pub fn design_only_detail(&self) -> &'static str {
        match self {
            Self::Boolean { .. } => {
                "boolean requires the exact geometry kernel worker (bb-geom/1); no mesh boolean is substituted"
            }
            Self::CutExtrude { .. }
            | Self::Pocket { .. }
            | Self::PocketAt { .. }
            | Self::PocketWireAt { .. }
            | Self::ExtrudeWire { .. }
            | Self::Hole {
                ..
            }
            | Self::HoleAt { .. }
            | Self::Groove { .. }
            | Self::Slot { .. }
            | Self::Rib { .. } => "cutting features require the exact geometry kernel worker",
            Self::Draft { .. } => "draft has no verified evaluator yet",
            Self::CircularPattern { .. } | Self::Mirror { .. } => {
                "pattern/mirror on a solid has no verified evaluator yet"
            }
            Self::Sweep { .. }
            | Self::SurfaceExtrude { .. }
            | Self::SurfaceRevolve { .. }
            | Self::SurfaceSweep { .. }
            | Self::SurfaceLoft { .. } => "surface/sweep features are design-only",
            _ => "design-only operation",
        }
    }

    fn validate(&self, feature: &str) -> Result<(), DocumentError> {
        fn pos(feature: &str, field: &str, v: f64) -> Result<(), DocumentError> {
            if !v.is_finite() || v <= 0.0 {
                return Err(DocumentError::InvalidFeatureParameter {
                    feature: feature.to_string(),
                    field: field.to_string(),
                    message: format!("must be finite and positive, got {v}"),
                });
            }
            Ok(())
        }
        fn finite(feature: &str, field: &str, v: f64) -> Result<(), DocumentError> {
            if !v.is_finite() {
                return Err(DocumentError::InvalidFeatureParameter {
                    feature: feature.to_string(),
                    field: field.to_string(),
                    message: "must be finite".to_string(),
                });
            }
            Ok(())
        }
        match self {
            Self::Box {
                width_m,
                height_m,
                depth_m,
            } => {
                pos(feature, "width_m", *width_m)?;
                pos(feature, "height_m", *height_m)?;
                pos(feature, "depth_m", *depth_m)
            }
            Self::Cylinder { radius_m, height_m } => {
                pos(feature, "radius_m", *radius_m)?;
                pos(feature, "height_m", *height_m)
            }
            Self::Sphere { radius_m } => pos(feature, "radius_m", *radius_m),
            Self::Cone {
                bottom_radius_m,
                top_radius_m,
                height_m,
            } => {
                pos(feature, "bottom_radius_m", *bottom_radius_m)?;
                pos(feature, "height_m", *height_m)?;
                if !top_radius_m.is_finite() || *top_radius_m < 0.0 {
                    return Err(DocumentError::InvalidFeatureParameter {
                        feature: feature.to_string(),
                        field: "top_radius_m".into(),
                        message: "must be finite and non-negative".into(),
                    });
                }
                Ok(())
            }
            Self::Torus {
                major_radius_m,
                minor_radius_m,
            } => {
                pos(feature, "major_radius_m", *major_radius_m)?;
                pos(feature, "minor_radius_m", *minor_radius_m)?;
                if minor_radius_m >= major_radius_m {
                    return Err(DocumentError::InvalidFeatureParameter {
                        feature: feature.to_string(),
                        field: "minor_radius_m".into(),
                        message: "must be smaller than major_radius_m".into(),
                    });
                }
                Ok(())
            }
            Self::Wedge {
                width_m,
                depth_m,
                height_m,
            } => {
                pos(feature, "width_m", *width_m)?;
                pos(feature, "depth_m", *depth_m)?;
                pos(feature, "height_m", *height_m)
            }
            Self::Extrude {
                polygon_xy,
                depth_m,
                ..
            } => {
                if polygon_xy.len() < 3 {
                    return Err(DocumentError::InvalidFeatureParameter {
                        feature: feature.to_string(),
                        field: "polygon_xy".into(),
                        message: "needs at least 3 points".into(),
                    });
                }
                pos(feature, "depth_m", *depth_m)
            }
            Self::ExtrudeWire {
                segments,
                depth_m,
                frame,
                ..
            } => {
                validate_wire_segments(feature, "segments", segments)?;
                frame
                    .validate()
                    .map_err(|message| DocumentError::InvalidFeatureParameter {
                        feature: feature.to_string(),
                        field: "frame".into(),
                        message,
                    })?;
                pos(feature, "depth_m", *depth_m)
            }
            Self::PocketWireAt {
                segments,
                depth_m,
                through_all,
            } => {
                validate_wire_segments(feature, "segments", segments)?;
                if !*through_all {
                    pos(feature, "depth_m", *depth_m)?;
                }
                Ok(())
            }
            Self::Revolve {
                radius_m,
                height_m,
                segments,
            } => {
                pos(feature, "radius_m", *radius_m)?;
                pos(feature, "height_m", *height_m)?;
                if !(feature_tree::REVOLVE_MIN_SEGMENTS..=feature_tree::REVOLVE_MAX_SEGMENTS)
                    .contains(segments)
                {
                    return Err(DocumentError::InvalidFeatureParameter {
                        feature: feature.to_string(),
                        field: "segments".into(),
                        message: format!(
                            "must be in {}..={}",
                            feature_tree::REVOLVE_MIN_SEGMENTS,
                            feature_tree::REVOLVE_MAX_SEGMENTS
                        ),
                    });
                }
                Ok(())
            }
            Self::Loft { sections } => {
                if sections.len() < 2 {
                    return Err(DocumentError::InvalidFeatureParameter {
                        feature: feature.to_string(),
                        field: "sections".into(),
                        message: "loft needs at least 2 sections".into(),
                    });
                }
                let n = sections[0].len();
                if n < 3 || sections.iter().any(|s| s.len() != n) {
                    return Err(DocumentError::InvalidFeatureParameter {
                        feature: feature.to_string(),
                        field: "sections".into(),
                        message: "sections must all have the same count (>= 3)".into(),
                    });
                }
                for (si, section) in sections.iter().enumerate() {
                    for (pi, p) in section.iter().enumerate() {
                        for (ci, v) in p.iter().enumerate() {
                            finite(feature, &format!("sections[{si}][{pi}][{ci}]"), *v)?;
                        }
                    }
                }
                Ok(())
            }
            Self::Fillet { radius_m, segments } => {
                pos(feature, "radius_m", *radius_m)?;
                if !(1..=feature_tree::FILLET_MAX_SEGMENTS).contains(segments) {
                    return Err(DocumentError::InvalidFeatureParameter {
                        feature: feature.to_string(),
                        field: "segments".into(),
                        message: format!("must be in 1..={}", feature_tree::FILLET_MAX_SEGMENTS),
                    });
                }
                Ok(())
            }
            Self::Chamfer { distance_m } => pos(feature, "distance_m", *distance_m),
            Self::Shell { thickness_m } => pos(feature, "thickness_m", *thickness_m),
            Self::LinearPattern { count, spacing_x_m } => {
                if *count == 0 {
                    return Err(DocumentError::InvalidFeatureParameter {
                        feature: feature.to_string(),
                        field: "count".into(),
                        message: "must be at least 1".into(),
                    });
                }
                finite(feature, "spacing_x_m", *spacing_x_m)
            }
            Self::Transform {
                translate_m,
                rotate_deg,
                scale,
            } => {
                for (i, v) in translate_m.iter().enumerate() {
                    finite(feature, &format!("translate_m[{i}]"), *v)?;
                }
                for (i, v) in rotate_deg.iter().enumerate() {
                    finite(feature, &format!("rotate_deg[{i}]"), *v)?;
                }
                pos(feature, "scale", *scale)
            }
            Self::DatumPlane { normal, offset_m } => {
                let n: f64 = normal.iter().map(|v| v * v).sum::<f64>().sqrt();
                if !n.is_finite() || n == 0.0 || normal.iter().any(|v| !v.is_finite()) {
                    return Err(DocumentError::InvalidFeatureParameter {
                        feature: feature.to_string(),
                        field: "normal".into(),
                        message: "must be a finite non-zero vector".into(),
                    });
                }
                finite(feature, "offset_m", *offset_m)
            }
            Self::DatumAxis { direction } => {
                let n: f64 = direction.iter().map(|v| v * v).sum::<f64>().sqrt();
                if !n.is_finite() || n == 0.0 || direction.iter().any(|v| !v.is_finite()) {
                    return Err(DocumentError::InvalidFeatureParameter {
                        feature: feature.to_string(),
                        field: "direction".into(),
                        message: "must be a finite non-zero vector".into(),
                    });
                }
                Ok(())
            }
            Self::DatumPoint { position_m } => {
                for (i, v) in position_m.iter().enumerate() {
                    finite(feature, &format!("position_m[{i}]"), *v)?;
                }
                Ok(())
            }
            Self::Boolean { mode, tool_feature } => {
                if !matches!(mode.as_str(), "union" | "cut" | "intersect") {
                    return Err(DocumentError::InvalidFeatureParameter {
                        feature: feature.to_string(),
                        field: "mode".into(),
                        message: format!(
                            "unknown boolean mode '{mode}'; use union, cut or intersect"
                        ),
                    });
                }
                if tool_feature.trim().is_empty() {
                    return Err(DocumentError::InvalidFeatureParameter {
                        feature: feature.to_string(),
                        field: "tool_feature".into(),
                        message: "must name the tool feature for the boolean".into(),
                    });
                }
                Ok(())
            }
            Self::PocketAt {
                polygon_xy,
                depth_m,
                through_all,
            } => {
                if polygon_xy.len() < 3 {
                    return Err(DocumentError::InvalidFeatureParameter {
                        feature: feature.to_string(),
                        field: "polygon_xy".into(),
                        message: format!(
                            "a closed profile needs at least 3 points, got {}",
                            polygon_xy.len()
                        ),
                    });
                }
                if polygon_xy.iter().flatten().any(|v| !v.is_finite()) {
                    return Err(DocumentError::InvalidFeatureParameter {
                        feature: feature.to_string(),
                        field: "polygon_xy".into(),
                        message: "profile coordinates must be finite".into(),
                    });
                }
                if !*through_all {
                    pos(feature, "depth_m", *depth_m)?;
                }
                Ok(())
            }
            Self::HoleAt {
                center_xy_m,
                diameter_m,
                depth_m,
                through_all,
            } => {
                if center_xy_m.iter().any(|v| !v.is_finite()) {
                    return Err(DocumentError::InvalidFeatureParameter {
                        feature: feature.to_string(),
                        field: "center_xy_m".into(),
                        message: "must be finite".into(),
                    });
                }
                pos(feature, "diameter_m", *diameter_m)?;
                if !*through_all {
                    pos(feature, "depth_m", *depth_m)?;
                }
                Ok(())
            }
            // Design-only operations still validate the fields they carry so a
            // malformed request is refused for the right reason after the
            // design-only refusal is reported by recompute.
            Self::Sweep { .. }
            | Self::Hole { .. }
            | Self::CutExtrude { .. }
            | Self::Pocket { .. }
            | Self::Groove { .. }
            | Self::Slot { .. }
            | Self::Rib { .. }
            | Self::Draft { .. }
            | Self::CircularPattern { .. }
            | Self::Mirror { .. }
            | Self::SurfaceExtrude { .. }
            | Self::SurfaceRevolve { .. }
            | Self::SurfaceSweep { .. }
            | Self::SurfaceLoft { .. } => Ok(()),
        }
    }
}

/// One persistent feature. `id` is stable across edits; never a raw index.
///
/// Freshness (plan 12H §8.2): `stale` means the feature or an upstream
/// feature/sketch changed since the last recorded recompute that evaluated
/// it; `last_error` is the first failure that stopped that recompute.
/// Both persist, so a saved-and-reopened document still shows which
/// features need a rebuild instead of presenting old geometry as current.
/// Documents written before §8 have neither field and load as current —
/// their freshness was never recorded, and inventing staleness for them
/// would move their hashes. All §8 fields are additive with defaults and
/// omitted at their default value.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct CadFeature {
    pub id: String,
    pub name: String,
    #[serde(default)]
    pub suppressed: bool,
    pub op: CadOperation,
    #[serde(default)]
    pub dependencies: Vec<String>,
    /// Edit revision: bumped on every parameter/suppression/sketch-derived
    /// change to this feature (not on rename, which is not geometry).
    #[serde(default, skip_serializing_if = "is_zero_u64")]
    pub revision: u64,
    /// True until a recorded recompute evaluates this feature successfully.
    #[serde(default, skip_serializing_if = "is_false")]
    pub stale: bool,
    /// Named failure from the last recorded recompute, if it stopped here.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub last_error: Option<String>,
    /// Stable id of the persistent sketch this feature's operation is
    /// derived from (`CadDocument::sketches`), when sketch-linked. Editing
    /// that sketch marks this feature and everything downstream stale, and
    /// the next recorded recompute re-derives the operation from the
    /// sketch before evaluating (plan 12H §8.6).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source_sketch_id: Option<String>,
}

fn is_false(v: &bool) -> bool {
    !*v
}

/// Display/recompute state of one feature (plan 12H §8.5). Derived from
/// suppression, rollback position and the persisted freshness fields;
/// never stored separately, so it cannot disagree with them.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FeatureState {
    Current,
    Stale,
    Failed,
    Suppressed,
    RolledBack,
}

impl FeatureState {
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Current => "current",
            Self::Stale => "stale",
            Self::Failed => "failed",
            Self::Suppressed => "suppressed",
            Self::RolledBack => "rolled_back",
        }
    }
}

/// Imported source geometry. Kept untouched alongside the parametric feature
/// list so editing never destroys or rewrites the original file.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct PartSource {
    pub format: String,
    pub path: String,
    pub sha256: String,
    #[serde(default)]
    pub units: Option<String>,
    #[serde(default)]
    pub note: Option<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct PartDocument {
    pub id: String,
    pub name: String,
    #[serde(default)]
    pub source: Option<PartSource>,
    #[serde(default)]
    pub parameters: BTreeMap<String, f64>,
    #[serde(default)]
    pub features: Vec<CadFeature>,
    #[serde(default)]
    pub rollback_index: Option<usize>,
}

impl PartDocument {
    pub fn feature_ids(&self) -> BTreeSet<&str> {
        self.features.iter().map(|f| f.id.as_str()).collect()
    }

    /// State of one feature for display and staleness checks (§8.5).
    /// `None` when the feature does not exist in this part.
    pub fn feature_state(&self, feature_id: &str) -> Option<FeatureState> {
        let index = self.features.iter().position(|f| f.id == feature_id)?;
        let feature = &self.features[index];
        if self.rollback_index.is_some_and(|limit| index >= limit) {
            return Some(FeatureState::RolledBack);
        }
        if feature.suppressed {
            return Some(FeatureState::Suppressed);
        }
        if feature.last_error.is_some() {
            return Some(FeatureState::Failed);
        }
        if feature.stale {
            return Some(FeatureState::Stale);
        }
        Some(FeatureState::Current)
    }

    /// Features invalidated when `feature_id` changes, in recompute order.
    ///
    /// The evaluator is a sequential solid chain: each feature operates on
    /// (or replaces) the body the previous features produced, whether or
    /// not it declares the dependency. Declared dependants and Boolean
    /// tool users are therefore always among the successors, and every
    /// successor is downstream. Marking only declared dependants would
    /// leave e.g. a fillet "current" after its base box changed size.
    pub fn downstream_feature_ids(&self, feature_id: &str) -> Option<Vec<String>> {
        let index = self.features.iter().position(|f| f.id == feature_id)?;
        Some(
            self.features[index + 1..]
                .iter()
                .map(|f| f.id.clone())
                .collect(),
        )
    }

    /// Marks features from `from_index` onward stale and clears their
    /// recorded errors: the edit supersedes the failure they reported.
    fn mark_stale_from(&mut self, from_index: usize) {
        for feature in &mut self.features[from_index..] {
            feature.stale = true;
            feature.last_error = None;
        }
    }

    /// Validates identifiers, operation parameters, dependency references,
    /// ordering and acyclicity.
    pub fn validate(&self) -> Result<(), DocumentError> {
        if self.features.len() > MAX_FEATURES_PER_PART {
            return Err(DocumentError::TooManyFeatures {
                part: self.id.clone(),
                count: self.features.len(),
                max: MAX_FEATURES_PER_PART,
            });
        }
        if self.parameters.len() > MAX_PARAMETERS {
            return Err(DocumentError::InvalidParameter {
                name: "*".into(),
                message: format!("more than {MAX_PARAMETERS} parameters"),
            });
        }
        for (name, value) in &self.parameters {
            if !value.is_finite() {
                return Err(DocumentError::InvalidParameter {
                    name: name.clone(),
                    message: "must be finite".into(),
                });
            }
        }
        if let Some(index) = self.rollback_index {
            if index > self.features.len() {
                return Err(DocumentError::BadRollback {
                    part: self.id.clone(),
                    index,
                    len: self.features.len(),
                });
            }
        }
        let mut seen: BTreeMap<&str, usize> = BTreeMap::new();
        for (i, feature) in self.features.iter().enumerate() {
            if feature.id.trim().is_empty() {
                return Err(DocumentError::DuplicateId {
                    kind: "feature".into(),
                    id: feature.id.clone(),
                });
            }
            if seen.insert(feature.id.as_str(), i).is_some() {
                return Err(DocumentError::DuplicateId {
                    kind: "feature".into(),
                    id: feature.id.clone(),
                });
            }
        }
        for (i, feature) in self.features.iter().enumerate() {
            feature.op.validate(&feature.id)?;
            let mut unique = BTreeSet::new();
            for dep in &feature.dependencies {
                if !unique.insert(dep.as_str()) {
                    continue;
                }
                match seen.get(dep.as_str()) {
                    None => {
                        return Err(DocumentError::UnknownDependency {
                            feature: feature.id.clone(),
                            dependency: dep.clone(),
                        })
                    }
                    Some(&dep_index) if dep_index >= i => {
                        if dep_index == i {
                            return Err(DocumentError::DependencyCycle(format!(
                                "{} -> {}",
                                feature.id, dep
                            )));
                        }
                        return Err(DocumentError::DependencyOrder {
                            feature: feature.id.clone(),
                            dependency: dep.clone(),
                        });
                    }
                    _ => {}
                }
            }
            if let CadOperation::Boolean { tool_feature, .. } = &feature.op {
                if !seen.contains_key(tool_feature.as_str()) || tool_feature == &feature.id {
                    return Err(DocumentError::UnknownDependency {
                        feature: feature.id.clone(),
                        dependency: tool_feature.clone(),
                    });
                }
            }
        }
        Ok(())
    }

    pub(crate) fn active_limit(&self) -> Result<usize, DocumentError> {
        match self.rollback_index {
            None => Ok(self.features.len()),
            Some(i) if i <= self.features.len() => Ok(i),
            Some(i) => Err(DocumentError::BadRollback {
                part: self.id.clone(),
                index: i,
                len: self.features.len(),
            }),
        }
    }
}

/// A reduced solid body: evaluated triangle mesh plus exact-operation labels.
/// The triangle mesh is derived display geometry, never promoted to source.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct EvaluatedShape {
    pub positions_m: Vec<[f64; 3]>,
    pub triangles: Vec<[usize; 3]>,
    /// True when the evaluator can guarantee a watertight closed solid.
    pub closed: bool,
    pub evaluator: String,
}

impl EvaluatedShape {
    pub fn vertex_count(&self) -> usize {
        self.positions_m.len()
    }

    pub fn triangle_count(&self) -> usize {
        self.triangles.len()
    }

    pub fn signed_volume_m3(&self) -> f64 {
        feature_tree::mesh_signed_volume(&self.positions_m, &self.triangles)
    }

    pub fn bounds(&self) -> Option<([f64; 3], [f64; 3])> {
        let first = self.positions_m.first()?;
        let mut min = *first;
        let mut max = *first;
        for p in &self.positions_m {
            for i in 0..3 {
                min[i] = min[i].min(p[i]);
                max[i] = max[i].max(p[i]);
            }
        }
        Some((min, max))
    }

    fn transform(&mut self, translate: [f64; 3], rotate_deg: [f64; 3], scale: f64) {
        let [rx, ry, rz] = rotate_deg.map(f64::to_radians);
        let (sx, cx) = rx.sin_cos();
        let (sy, cy) = ry.sin_cos();
        let (sz, cz) = rz.sin_cos();
        for p in &mut self.positions_m {
            let [mut x, mut y, mut z] = *p;
            // X rotation
            let (ny, nz) = (y * cx - z * sx, y * sx + z * cx);
            y = ny;
            z = nz;
            // Y rotation
            let (nx, nz2) = (x * cy + z * sy, -x * sy + z * cy);
            x = nx;
            z = nz2;
            // Z rotation
            let (nx2, ny2) = (x * cz - y * sz, x * sz + y * cz);
            *p = [
                nx2 * scale + translate[0],
                ny2 * scale + translate[1],
                z * scale + translate[2],
            ];
        }
        if scale < 0.0 {
            for t in &mut self.triangles {
                t.swap(1, 2);
            }
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FeatureRecomputeStatus {
    pub feature_id: String,
    pub feature_name: String,
    pub operation: String,
    pub status: String,
    #[serde(default)]
    pub detail: Option<String>,
}

/// Result of recomputing one part at its current rollback/suppression state.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct RecomputeReport {
    pub part_id: String,
    pub statuses: Vec<FeatureRecomputeStatus>,
    pub shape: Option<EvaluatedShape>,
    pub active_feature_count: usize,
    pub body_hash: Option<String>,
}

/// The first feature that stopped a recorded recompute (§8.2 step 5).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FeatureFailure {
    pub feature_id: String,
    pub message: String,
}

/// Outcome of [`CadDocument::recompute_recorded`]: unlike the pure
/// [`CadDocument::recompute`], a feature failure is reported here instead
/// of discarding the partial progress, and the document's feature states
/// are updated to match (evaluated = current, failed = failed with the
/// named error, not-attempted downstream = stale).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct RecordedRecompute {
    /// Statuses for every feature; `shape` is the body before the failed
    /// feature, or the full body on success.
    pub report: RecomputeReport,
    /// First failure, if recompute stopped early.
    pub failure: Option<FeatureFailure>,
    /// Sketch-linked features whose operation was re-derived from their
    /// edited source sketch before evaluation (§8.6).
    pub synced_sketch_features: Vec<String>,
    /// Body hash of the last fully successful recorded recompute of this
    /// part, preserved across a failed one (§8.2 step 6). `None` when no
    /// recorded recompute has succeeded yet in this session.
    pub last_valid_body_hash: Option<String>,
}

/// A face as reported by a rebuild, used for geometry-anchored topological
/// naming. `stable_name` is assigned by the evaluator/history, `signature`
/// is what survives a rebuild.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct TopologyFace {
    /// Candidate name produced by the rebuild (may be an opaque id such as
    /// "Face7" which must NOT be treated as persistent).
    pub rebuild_id: String,
    /// Stable name from the previous build, if this face is matched.
    #[serde(default)]
    pub known_name: Option<String>,
    pub area_m2: f64,
    pub centroid_m: [f64; 3],
    pub normal: [f64; 3],
    #[serde(default)]
    pub adjacent_faces: usize,
    #[serde(default)]
    pub feature_id: Option<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct FaceAnchor {
    pub name: String,
    pub area_m2: f64,
    pub centroid_m: [f64; 3],
    pub normal: [f64; 3],
    pub adjacent_faces: usize,
    #[serde(default)]
    pub feature_id: Option<String>,
    /// Rebind generation: incremented each time a rebuild refreshes this
    /// anchor's geometry. Zero for an anchor that has never been rebound.
    #[serde(default, skip_serializing_if = "is_zero_u64")]
    pub generation: u64,
}

fn is_zero_u64(value: &u64) -> bool {
    *value == 0
}

/// An edge as reported by a rebuild, used for geometry-anchored persistent
/// edge naming (curve type, length, midpoint, tangent, adjacent faces).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct TopologyEdge {
    pub rebuild_id: String,
    pub curve_type: String,
    pub length_m: f64,
    pub midpoint_m: [f64; 3],
    pub tangent: [f64; 3],
    #[serde(default)]
    pub adjacent_faces: usize,
    #[serde(default)]
    pub feature_id: Option<String>,
}

/// A vertex as reported by a rebuild, used for persistent vertex naming.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct TopologyVertex {
    pub rebuild_id: String,
    pub position_m: [f64; 3],
    #[serde(default)]
    pub adjacent_edges: usize,
    #[serde(default)]
    pub adjacent_faces: usize,
    #[serde(default)]
    pub feature_id: Option<String>,
}

/// Persistent edge anchor: curve type, length, midpoint, tangent and
/// adjacency, plus the feature that created it and a rebind generation.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct EdgeAnchor {
    pub name: String,
    pub curve_type: String,
    pub length_m: f64,
    pub midpoint_m: [f64; 3],
    pub tangent: [f64; 3],
    pub adjacent_faces: usize,
    #[serde(default)]
    pub feature_id: Option<String>,
    #[serde(default, skip_serializing_if = "is_zero_u64")]
    pub generation: u64,
}

/// Persistent vertex anchor: position and adjacency, plus feature origin and
/// rebind generation.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct VertexAnchor {
    pub name: String,
    pub position_m: [f64; 3],
    pub adjacent_edges: usize,
    pub adjacent_faces: usize,
    #[serde(default)]
    pub feature_id: Option<String>,
    #[serde(default, skip_serializing_if = "is_zero_u64")]
    pub generation: u64,
}

/// Persistent names live in the document, keyed by name -> geometry anchor.
/// Face anchors keep their original `anchors` map so existing documents parse
/// and hash unchanged; edge and vertex anchors are additive and omitted when
/// empty.
#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct TopologicalNameStore {
    #[serde(default)]
    pub anchors: BTreeMap<String, FaceAnchor>,
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub edge_anchors: BTreeMap<String, EdgeAnchor>,
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub vertex_anchors: BTreeMap<String, VertexAnchor>,
}

fn ensure_finite_named(name: &str, field: &str, v: [f64; 3]) -> Result<(), DocumentError> {
    for (axis, c) in v.iter().enumerate() {
        if !c.is_finite() {
            return Err(DocumentError::TopologyNameLost {
                name: name.to_string(),
                reason: format!("{field}[{axis}] must be finite, got {c}"),
            });
        }
    }
    Ok(())
}

impl TopologicalNameStore {
    pub fn anchor_face(
        &mut self,
        name: impl Into<String>,
        face: &TopologyFace,
    ) -> Result<(), DocumentError> {
        let name = name.into();
        if name.trim().is_empty() {
            return Err(DocumentError::TopologyNameLost {
                name,
                reason: "name must not be empty".into(),
            });
        }
        if self.edge_anchors.contains_key(&name) || self.vertex_anchors.contains_key(&name) {
            return Err(DocumentError::TopologyNameLost {
                name,
                reason: "name is already used by an edge or vertex anchor".into(),
            });
        }
        ensure_finite_named(&name, "area_m2", [face.area_m2, 0.0, 0.0])?;
        ensure_finite_named(&name, "centroid_m", face.centroid_m)?;
        ensure_finite_named(&name, "normal", face.normal)?;
        self.anchors.insert(
            name.clone(),
            FaceAnchor {
                name,
                area_m2: face.area_m2,
                centroid_m: face.centroid_m,
                normal: face.normal,
                adjacent_faces: face.adjacent_faces,
                feature_id: face.feature_id.clone(),
                generation: 0,
            },
        );
        Ok(())
    }

    /// Anchors a persistent edge name to an edge signature. Refuses an empty
    /// or duplicate name and non-finite geometry by name.
    pub fn anchor_edge(
        &mut self,
        name: impl Into<String>,
        edge: &TopologyEdge,
    ) -> Result<(), DocumentError> {
        let name = name.into();
        if name.trim().is_empty() {
            return Err(DocumentError::TopologyNameLost {
                name,
                reason: "name must not be empty".into(),
            });
        }
        if self.anchors.contains_key(&name) || self.vertex_anchors.contains_key(&name) {
            return Err(DocumentError::TopologyNameLost {
                name,
                reason: "name is already used by a face or vertex anchor; names are unique across faces, edges and vertices".into(),
            });
        }
        if edge.curve_type.trim().is_empty() {
            return Err(DocumentError::TopologyNameLost {
                name,
                reason: "edge curve_type must not be empty".into(),
            });
        }
        ensure_finite_named(&name, "length_m", [edge.length_m, 0.0, 0.0])?;
        if edge.length_m <= 0.0 {
            return Err(DocumentError::TopologyNameLost {
                name,
                reason: format!("edge length_m must be positive, got {}", edge.length_m),
            });
        }
        ensure_finite_named(&name, "midpoint_m", edge.midpoint_m)?;
        ensure_finite_named(&name, "tangent", edge.tangent)?;
        self.edge_anchors.insert(
            name.clone(),
            EdgeAnchor {
                name,
                curve_type: edge.curve_type.clone(),
                length_m: edge.length_m,
                midpoint_m: edge.midpoint_m,
                tangent: edge.tangent,
                adjacent_faces: edge.adjacent_faces,
                feature_id: edge.feature_id.clone(),
                generation: 0,
            },
        );
        Ok(())
    }

    /// Anchors a persistent vertex name to a vertex signature. Refuses an
    /// empty or duplicate name and non-finite position by name.
    pub fn anchor_vertex(
        &mut self,
        name: impl Into<String>,
        vertex: &TopologyVertex,
    ) -> Result<(), DocumentError> {
        let name = name.into();
        if name.trim().is_empty() {
            return Err(DocumentError::TopologyNameLost {
                name,
                reason: "name must not be empty".into(),
            });
        }
        if self.anchors.contains_key(&name) || self.edge_anchors.contains_key(&name) {
            return Err(DocumentError::TopologyNameLost {
                name,
                reason: "name is already used by a face or edge anchor; names are unique across faces, edges and vertices".into(),
            });
        }
        ensure_finite_named(&name, "position_m", vertex.position_m)?;
        self.vertex_anchors.insert(
            name.clone(),
            VertexAnchor {
                name,
                position_m: vertex.position_m,
                adjacent_edges: vertex.adjacent_edges,
                adjacent_faces: vertex.adjacent_faces,
                feature_id: vertex.feature_id.clone(),
                generation: 0,
            },
        );
        Ok(())
    }
}

/// Outcome of resolving a stored name against a new rebuild.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "outcome", rename_all = "snake_case")]
pub enum NameResolution {
    Resolved {
        name: String,
        rebuild_id: String,
        score: f64,
    },
    Ambiguous {
        name: String,
        candidates: Vec<String>,
    },
    Lost {
        name: String,
        reason: String,
    },
}

/// Geometric similarity thresholds for matching a rebuilt face to an anchor.
/// Scale-relative on area/centroid, absolute on normal and adjacency. A face
/// that moves further than this is reported as lost/changed rather than bound
/// to a different face.
pub const NAME_AREA_REL_TOL: f64 = 0.05;
pub const NAME_CENTROID_ABS_TOL_M: f64 = 1e-3;
pub const NAME_NORMAL_ABS_TOL: f64 = 0.02;
const AMBIGUITY_MARGIN: f64 = 0.15;

/// One-time migration for anchors stored before the 2026-12-26 OCCT
/// reversed-face normal fix (plan 12H slice C3): the embedded driver used
/// to flip `BRepGProp_Face.Normal` a second time for `TopAbs_REVERSED`
/// faces, so pre-fix anchors for reversed faces carry an inward normal.
/// `face_distance` therefore also accepts an exactly-opposite normal, but
/// only when area and centroid are near-exact (far tighter than the
/// general tolerances above, which are unchanged) and adjacency/feature
/// match as before. The score penalty exceeds `AMBIGUITY_MARGIN`, so a
/// true-normal candidate always beats a legacy candidate instead of
/// making the name ambiguous. Once a legacy anchor resolves, the
/// topological-rebind refresh rewrites its stored normal to the corrected
/// outward one, so the migration self-heals after one rebuild.
const LEGACY_OPPOSITE_NORMAL_AREA_REL_TOL: f64 = 1e-6;
const LEGACY_OPPOSITE_NORMAL_CENTROID_ABS_TOL_M: f64 = 1e-6;
const LEGACY_OPPOSITE_NORMAL_SCORE_PENALTY: f64 = 0.5;

/// Geometric thresholds for matching a rebuilt edge to an edge anchor.
pub const NAME_EDGE_LENGTH_REL_TOL: f64 = 0.05;
pub const NAME_EDGE_MIDPOINT_ABS_TOL_M: f64 = 1e-3;
pub const NAME_EDGE_TANGENT_ABS_TOL: f64 = 0.02;
/// Geometric tolerance for matching a rebuilt vertex to a vertex anchor.
pub const NAME_VERTEX_POS_ABS_TOL_M: f64 = 1e-3;

fn max_abs_diff(a: [f64; 3], b: [f64; 3]) -> f64 {
    (0..3).map(|i| (a[i] - b[i]).abs()).fold(0.0_f64, f64::max)
}

fn feature_origin_score(face_feature: &Option<String>, anchor_feature: &Option<String>) -> f64 {
    match (face_feature, anchor_feature) {
        (Some(a), Some(b)) => {
            if a == b {
                0.0
            } else {
                1.0
            }
        }
        (None, None) => 0.0,
        _ => 1.0,
    }
}

fn face_distance(anchor: &FaceAnchor, face: &TopologyFace) -> Option<f64> {
    if !face.area_m2.is_finite()
        || !anchor.area_m2.is_finite()
        || face.area_m2 <= 0.0
        || anchor.area_m2 <= 0.0
        || face.centroid_m.iter().any(|v| !v.is_finite())
        || anchor.centroid_m.iter().any(|v| !v.is_finite())
        || face.normal.iter().any(|v| !v.is_finite())
        || anchor.normal.iter().any(|v| !v.is_finite())
    {
        return None;
    }
    let area_rel = (face.area_m2 - anchor.area_m2).abs() / anchor.area_m2.max(face.area_m2);
    if area_rel > NAME_AREA_REL_TOL {
        return None;
    }
    let centroid = max_abs_diff(face.centroid_m, anchor.centroid_m);
    if centroid > NAME_CENTROID_ABS_TOL_M {
        return None;
    }
    if face.adjacent_faces != anchor.adjacent_faces {
        return None;
    }
    let normal = max_abs_diff(face.normal, anchor.normal);
    let (normal_diff, legacy_penalty) = if normal <= NAME_NORMAL_ABS_TOL {
        (normal, 0.0)
    } else {
        // Legacy opposite-normal migration (see
        // LEGACY_OPPOSITE_NORMAL_* above): only for a near-exact
        // area/centroid match, never as a general tolerance relaxation.
        let opposite = max_abs_diff(
            face.normal,
            [-anchor.normal[0], -anchor.normal[1], -anchor.normal[2]],
        );
        if opposite > NAME_NORMAL_ABS_TOL
            || area_rel > LEGACY_OPPOSITE_NORMAL_AREA_REL_TOL
            || centroid > LEGACY_OPPOSITE_NORMAL_CENTROID_ABS_TOL_M
        {
            return None;
        }
        (opposite, LEGACY_OPPOSITE_NORMAL_SCORE_PENALTY)
    };
    let feature = feature_origin_score(&face.feature_id, &anchor.feature_id);
    Some(
        area_rel * 4.0
            + centroid / NAME_CENTROID_ABS_TOL_M * 0.1
            + normal_diff * 2.0
            + feature
            + legacy_penalty,
    )
}

fn edge_distance(anchor: &EdgeAnchor, edge: &TopologyEdge) -> Option<f64> {
    if !edge.length_m.is_finite()
        || !anchor.length_m.is_finite()
        || edge.length_m <= 0.0
        || anchor.length_m <= 0.0
        || edge.midpoint_m.iter().any(|v| !v.is_finite())
        || anchor.midpoint_m.iter().any(|v| !v.is_finite())
        || edge.tangent.iter().any(|v| !v.is_finite())
        || anchor.tangent.iter().any(|v| !v.is_finite())
    {
        return None;
    }
    if edge.curve_type != anchor.curve_type {
        return None;
    }
    let length_rel = (edge.length_m - anchor.length_m).abs() / anchor.length_m.max(edge.length_m);
    if length_rel > NAME_EDGE_LENGTH_REL_TOL {
        return None;
    }
    let midpoint = max_abs_diff(edge.midpoint_m, anchor.midpoint_m);
    if midpoint > NAME_EDGE_MIDPOINT_ABS_TOL_M {
        return None;
    }
    let tangent = max_abs_diff(edge.tangent, anchor.tangent);
    if tangent > NAME_EDGE_TANGENT_ABS_TOL {
        return None;
    }
    if edge.adjacent_faces != anchor.adjacent_faces {
        return None;
    }
    let feature = feature_origin_score(&edge.feature_id, &anchor.feature_id);
    Some(length_rel * 4.0 + midpoint / NAME_EDGE_MIDPOINT_ABS_TOL_M * 0.1 + tangent * 2.0 + feature)
}

fn vertex_distance(anchor: &VertexAnchor, vertex: &TopologyVertex) -> Option<f64> {
    if vertex.position_m.iter().any(|v| !v.is_finite())
        || anchor.position_m.iter().any(|v| !v.is_finite())
    {
        return None;
    }
    let dist = max_abs_diff(vertex.position_m, anchor.position_m);
    if dist > NAME_VERTEX_POS_ABS_TOL_M {
        return None;
    }
    if vertex.adjacent_edges != anchor.adjacent_edges
        || vertex.adjacent_faces != anchor.adjacent_faces
    {
        return None;
    }
    let feature = feature_origin_score(&vertex.feature_id, &anchor.feature_id);
    Some(dist / NAME_VERTEX_POS_ABS_TOL_M * 0.1 + feature)
}

fn resolve_scored(
    name: &str,
    scored: &mut Vec<(usize, f64)>,
    rebuild_ids: &[String],
) -> NameResolution {
    scored.sort_by(|a, b| a.1.total_cmp(&b.1));
    match scored.as_slice() {
        [] => NameResolution::Lost {
            name: name.to_string(),
            reason: "no rebuilt entity matches the stored geometry anchor".into(),
        },
        [(index, score)] => NameResolution::Resolved {
            name: name.to_string(),
            rebuild_id: rebuild_ids[*index].clone(),
            score: *score,
        },
        [(first_index, first_score), (second_index, second_score), ..] => {
            if second_score - first_score < AMBIGUITY_MARGIN {
                NameResolution::Ambiguous {
                    name: name.to_string(),
                    candidates: vec![
                        rebuild_ids[*first_index].clone(),
                        rebuild_ids[*second_index].clone(),
                    ],
                }
            } else {
                NameResolution::Resolved {
                    name: name.to_string(),
                    rebuild_id: rebuild_ids[*first_index].clone(),
                    score: *first_score,
                }
            }
        }
    }
}

/// Bijection enforcement (PLAN_55 rank 4): resolution is per-name, so two
/// stored names with similar anchors could both resolve onto the same
/// rebuilt entity and downstream code would bind two boundary conditions to
/// one face believing they are distinct. Any rebuild id claimed by more
/// than one Resolved name demotes every claimant to `Ambiguous` (candidates
/// carries the contested id); no claimant is refreshed or bound. Overlapping
/// selections on one entity must be modelled as one name until the model
/// grows explicit aliasing.
fn enforce_name_bijection(results: &mut [NameResolution]) {
    let mut claims: BTreeMap<String, Vec<usize>> = BTreeMap::new();
    for (index, resolution) in results.iter().enumerate() {
        if let NameResolution::Resolved { rebuild_id, .. } = resolution {
            claims.entry(rebuild_id.clone()).or_default().push(index);
        }
    }
    for (rebuild_id, indices) in claims {
        if indices.len() < 2 {
            continue;
        }
        for index in indices {
            let name = match &results[index] {
                NameResolution::Resolved { name, .. } => name.clone(),
                _ => continue,
            };
            results[index] = NameResolution::Ambiguous {
                name,
                candidates: vec![rebuild_id.clone()],
            };
        }
    }
}

/// A stored anchor whose embedded name disagrees with its store key (or is
/// empty) is hand-edited/corrupt: resolution reports it Lost by key name
/// instead of trusting either spelling.
fn anchor_integrity_lost(key: &str, anchor_name: &str) -> Option<NameResolution> {
    if key.trim().is_empty() || anchor_name != key {
        Some(NameResolution::Lost {
            name: key.to_string(),
            reason: format!(
                "stored anchor name '{anchor_name}' does not match its store key '{key}'; refusing to resolve a hand-edited anchor"
            ),
        })
    } else {
        None
    }
}

/// Resolves every stored face anchor against a rebuild's faces. Resolution
/// uses multiple candidates and refuses ambiguous matches; an unmatched
/// anchor is `Lost`, never silently rebound by list position.
pub fn resolve_topological_names(
    store: &TopologicalNameStore,
    faces: &[TopologyFace],
) -> Vec<NameResolution> {
    let rebuild_ids: Vec<String> = faces.iter().map(|f| f.rebuild_id.clone()).collect();
    let mut results = Vec::with_capacity(store.anchors.len());
    for (name, anchor) in &store.anchors {
        if let Some(lost) = anchor_integrity_lost(name, &anchor.name) {
            results.push(lost);
            continue;
        }
        let mut scored: Vec<(usize, f64)> = faces
            .iter()
            .enumerate()
            .filter_map(|(i, face)| face_distance(anchor, face).map(|score| (i, score)))
            .collect();
        let matched = scored.len();
        let resolution = resolve_scored(name, &mut scored, &rebuild_ids);
        results.push(match (resolution, matched) {
            (NameResolution::Lost { name, .. }, 0) => NameResolution::Lost {
                name,
                reason: "no rebuilt face matches the stored area, centroid, normal and adjacency"
                    .into(),
            },
            (other, _) => other,
        });
    }
    enforce_name_bijection(&mut results);
    results
}

/// Resolves stored edge anchors against a rebuild's edges by curve type,
/// length, midpoint, tangent, adjacency and feature origin. A parameter
/// change that moves an edge past tolerance reports `Lost`, never a rebind.
pub fn resolve_edge_names(
    store: &TopologicalNameStore,
    edges: &[TopologyEdge],
) -> Vec<NameResolution> {
    let rebuild_ids: Vec<String> = edges.iter().map(|e| e.rebuild_id.clone()).collect();
    let mut results = Vec::with_capacity(store.edge_anchors.len());
    for (name, anchor) in &store.edge_anchors {
        if let Some(lost) = anchor_integrity_lost(name, &anchor.name) {
            results.push(lost);
            continue;
        }
        let mut scored: Vec<(usize, f64)> = edges
            .iter()
            .enumerate()
            .filter_map(|(i, edge)| edge_distance(anchor, edge).map(|score| (i, score)))
            .collect();
        let matched = scored.len();
        let resolution = resolve_scored(name, &mut scored, &rebuild_ids);
        results.push(match (resolution, matched) {
            (NameResolution::Lost { name, .. }, 0) => NameResolution::Lost {
                name,
                reason: "no rebuilt edge matches the stored curve type, length, midpoint, tangent and adjacency"
                    .into(),
            },
            (other, _) => other,
        });
    }
    enforce_name_bijection(&mut results);
    results
}

/// Resolves stored vertex anchors against a rebuild's vertices by position,
/// adjacency and feature origin.
pub fn resolve_vertex_names(
    store: &TopologicalNameStore,
    vertices: &[TopologyVertex],
) -> Vec<NameResolution> {
    let rebuild_ids: Vec<String> = vertices.iter().map(|v| v.rebuild_id.clone()).collect();
    let mut results = Vec::with_capacity(store.vertex_anchors.len());
    for (name, anchor) in &store.vertex_anchors {
        if let Some(lost) = anchor_integrity_lost(name, &anchor.name) {
            results.push(lost);
            continue;
        }
        let mut scored: Vec<(usize, f64)> = vertices
            .iter()
            .enumerate()
            .filter_map(|(i, vertex)| vertex_distance(anchor, vertex).map(|score| (i, score)))
            .collect();
        let matched = scored.len();
        let resolution = resolve_scored(name, &mut scored, &rebuild_ids);
        results.push(match (resolution, matched) {
            (NameResolution::Lost { name, .. }, 0) => NameResolution::Lost {
                name,
                reason: "no rebuilt vertex matches the stored position and adjacency".into(),
            },
            (other, _) => other,
        });
    }
    enforce_name_bijection(&mut results);
    results
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct CadDocument {
    pub schema_version: String,
    pub name: String,
    pub parts: Vec<PartDocument>,
    #[serde(default)]
    pub active_part: Option<String>,
    #[serde(default)]
    pub topological_names: TopologicalNameStore,
    /// Material, mesh, boundary-condition and result configuration attached
    /// to the CAD model. Absent in old documents; serialized only when present
    /// so old document hashes do not move.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub engineering: Option<crate::document_kernel::EngineeringModel>,
    /// Persistent sketches (entities, constraints, plane attachment), plan
    /// 12H §6.2: sketch state used to live only in the UI editor and was
    /// lost on save/reopen. Additive and compatible: absent in old
    /// documents (defaults to empty) and omitted when empty, so existing
    /// document bytes/hashes do not move. Index 0 is the UI panel's active
    /// sketch; further entries are preserved untouched by the panel.
    /// Deliberately outside the undo snapshot: sketch edits have their own
    /// editor undo stack, and a document undo must not revert the sketch.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub sketches: Vec<crate::sketch_advanced::SketchProfile>,
    pub next_serial: u64,
    /// Last fully successful recorded recompute per part (plan 12H §8.2
    /// step 6: preserve the last valid model). Runtime only — a reopened
    /// document has no evaluated body until it recomputes, and persisting
    /// a mesh as if it were source geometry is exactly what this document
    /// model refuses to do.
    #[serde(skip)]
    last_valid_reports: BTreeMap<String, RecomputeReport>,
    #[serde(skip)]
    undo_stack: Vec<CadDocumentState>,
    #[serde(skip)]
    redo_stack: Vec<CadDocumentState>,
}

#[derive(Debug, Clone, PartialEq)]
struct CadDocumentState {
    parts: Vec<PartDocument>,
    active_part: Option<String>,
    topological_names: TopologicalNameStore,
    engineering: Option<crate::document_kernel::EngineeringModel>,
    next_serial: u64,
}

impl CadDocument {
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            schema_version: DOCUMENT_SCHEMA_VERSION.to_string(),
            name: name.into(),
            parts: Vec::new(),
            active_part: None,
            topological_names: TopologicalNameStore::default(),
            engineering: None,
            sketches: Vec::new(),
            next_serial: 1,
            last_valid_reports: BTreeMap::new(),
            undo_stack: Vec::new(),
            redo_stack: Vec::new(),
        }
    }

    fn allocate_id(&mut self, kind: &str) -> String {
        let serial = self.next_serial;
        self.next_serial += 1;
        format!("{kind}-{serial:04}")
    }

    fn snapshot(&self) -> CadDocumentState {
        CadDocumentState {
            parts: self.parts.clone(),
            active_part: self.active_part.clone(),
            topological_names: self.topological_names.clone(),
            engineering: self.engineering.clone(),
            next_serial: self.next_serial,
        }
    }

    pub(crate) fn push_undo(&mut self) {
        self.undo_stack.push(self.snapshot());
        self.redo_stack.clear();
        const MAX_UNDO: usize = 128;
        if self.undo_stack.len() > MAX_UNDO {
            self.undo_stack.remove(0);
        }
    }

    fn restore(&mut self, state: CadDocumentState) {
        self.parts = state.parts;
        self.active_part = state.active_part;
        self.topological_names = state.topological_names;
        self.engineering = state.engineering;
        self.next_serial = state.next_serial;
    }

    pub fn save_json(&self) -> Result<String, DocumentError> {
        serde_json::to_string_pretty(self).map_err(|e| DocumentError::InvalidParameter {
            name: "document".into(),
            message: format!("could not serialize: {e}"),
        })
    }

    pub fn load_json(json: &str) -> Result<Self, DocumentError> {
        // Refuse duplicate JSON keys on the raw text, before serde's
        // last-wins parse silently drops the earlier occurrence (part
        // parameters and topological-name anchors are maps, so a second
        // entry would replace the first). Guarding here covers every
        // caller -- CLI, GUI and tests -- not just callers that
        // pre-check. `blackbird-cad` already depends on
        // `blackbird-core`, which re-exports the scanner for exactly
        // this purpose, so no new crate edge is needed.
        if let Some((key, line, column)) = blackbird_core::duplicate_json_key(json) {
            return Err(DocumentError::InvalidParameter {
                name: "document".into(),
                message: format!(
                    "document contains duplicate JSON key `{key}` at line {line}, \
                     column {column}: serde keeps only the last occurrence, so the \
                     earlier `{key}` would be silently dropped; keep exactly one \
                     `{key}` per object"
                ),
            });
        }
        let document: Self =
            serde_json::from_str(json).map_err(|e| DocumentError::InvalidParameter {
                name: "document".into(),
                message: format!("could not parse document JSON: {e}"),
            })?;
        document.validate()?;
        Ok(document)
    }

    pub fn validate(&self) -> Result<(), DocumentError> {
        if self.schema_version != DOCUMENT_SCHEMA_VERSION {
            return Err(DocumentError::UnsupportedSchema {
                found: self.schema_version.clone(),
                expected: DOCUMENT_SCHEMA_VERSION.to_string(),
            });
        }
        let mut seen = BTreeSet::new();
        for part in &self.parts {
            if part.id.trim().is_empty() || !seen.insert(part.id.as_str()) {
                return Err(DocumentError::DuplicateId {
                    kind: "part".into(),
                    id: part.id.clone(),
                });
            }
            part.validate()?;
        }
        if let Some(active) = &self.active_part {
            if !self.parts.iter().any(|p| &p.id == active) {
                return Err(DocumentError::UnknownPart(active.clone()));
            }
        }
        if let Some(engineering) = &self.engineering {
            engineering.validate()?;
        }
        Ok(())
    }

    /// Attaches or replaces the engineering configuration (material, mesh,
    /// boundary conditions, result reference). Undoable; validated before
    /// mutation so a refused configuration leaves the document untouched.
    pub fn set_engineering_model(
        &mut self,
        engineering: crate::document_kernel::EngineeringModel,
    ) -> Result<(), DocumentError> {
        engineering.validate()?;
        self.push_undo();
        self.engineering = Some(engineering);
        Ok(())
    }

    /// Anchors a persistent face name to an exact-kernel face signature.
    pub fn anchor_kernel_face(
        &mut self,
        name: &str,
        face: &crate::kernel::KernelFace,
        feature_id: Option<String>,
    ) -> Result<(), DocumentError> {
        let topology_face = TopologyFace {
            rebuild_id: format!("F{}", face.kernel_id),
            known_name: None,
            area_m2: face.area_m2,
            centroid_m: face.centroid_m,
            normal: face.normal,
            adjacent_faces: face.adjacent_face_ids.len(),
            feature_id,
        };
        self.push_undo();
        self.topological_names.anchor_face(name, &topology_face)
    }

    /// Anchors a persistent edge name to an exact-kernel edge signature.
    /// The rebuild id stored is `E<kernel_id>`; names are unique across
    /// faces, edges and vertices.
    pub fn anchor_kernel_edge(
        &mut self,
        name: &str,
        edge: &crate::kernel::KernelEdge,
        feature_id: Option<String>,
    ) -> Result<(), DocumentError> {
        let topology_edge = TopologyEdge {
            rebuild_id: format!("E{}", edge.kernel_id),
            curve_type: edge.curve_type.clone(),
            length_m: edge.length_m,
            midpoint_m: edge.midpoint_m,
            tangent: edge.tangent,
            adjacent_faces: edge.face_ids.len(),
            feature_id,
        };
        self.push_undo();
        self.topological_names.anchor_edge(name, &topology_edge)
    }

    /// Anchors a persistent vertex name to a vertex signature. Refuses an
    /// empty or duplicate name and non-finite position by name.
    pub fn anchor_topology_vertex(
        &mut self,
        name: &str,
        vertex: &TopologyVertex,
    ) -> Result<(), DocumentError> {
        self.push_undo();
        self.topological_names.anchor_vertex(name, vertex)
    }

    /// SHA-256 over the canonical serialized document (undo stacks excluded).
    pub fn document_hash(&self) -> String {
        let canonical = serde_json::to_string(self).unwrap_or_default();
        let digest = Sha256::digest(canonical.as_bytes());
        hex_lower(digest.as_slice())
    }

    pub fn add_part(&mut self, name: impl Into<String>) -> String {
        self.push_undo();
        let id = self.allocate_id("part");
        self.parts.push(PartDocument {
            id: id.clone(),
            name: name.into(),
            source: None,
            parameters: BTreeMap::new(),
            features: Vec::new(),
            rollback_index: None,
        });
        if self.active_part.is_none() {
            self.active_part = Some(id.clone());
        }
        id
    }

    pub fn part(&self, id: &str) -> Result<&PartDocument, DocumentError> {
        self.parts
            .iter()
            .find(|p| p.id == id)
            .ok_or_else(|| DocumentError::UnknownPart(id.to_string()))
    }

    fn part_mut(&mut self, id: &str) -> Result<&mut PartDocument, DocumentError> {
        self.parts
            .iter_mut()
            .find(|p| p.id == id)
            .ok_or_else(|| DocumentError::UnknownPart(id.to_string()))
    }

    /// Attaches imported source geometry without touching the file on disk.
    pub fn attach_source(
        &mut self,
        part_id: &str,
        source: PartSource,
    ) -> Result<(), DocumentError> {
        self.push_undo();
        let part = self.part_mut(part_id)?;
        part.source = Some(source);
        Ok(())
    }

    pub fn set_parameter(
        &mut self,
        part_id: &str,
        name: &str,
        value: f64,
    ) -> Result<(), DocumentError> {
        if name.trim().is_empty() {
            return Err(DocumentError::InvalidParameter {
                name: name.to_string(),
                message: "name must not be empty".into(),
            });
        }
        if !value.is_finite() {
            return Err(DocumentError::InvalidParameter {
                name: name.to_string(),
                message: "value must be finite".into(),
            });
        }
        let part = self.part(part_id)?;
        if !part.parameters.contains_key(name) && part.parameters.len() >= MAX_PARAMETERS {
            return Err(DocumentError::InvalidParameter {
                name: name.to_string(),
                message: format!("more than {MAX_PARAMETERS} parameters"),
            });
        }
        self.push_undo();
        let part = self.part_mut(part_id)?;
        part.parameters.insert(name.to_string(), value);
        Ok(())
    }

    pub fn add_feature(
        &mut self,
        part_id: &str,
        name: impl Into<String>,
        op: CadOperation,
        dependencies: Vec<String>,
    ) -> Result<String, DocumentError> {
        let feature_id = format!("feat-{:04}", self.next_serial);
        let feature = CadFeature {
            id: feature_id.clone(),
            name: name.into(),
            suppressed: false,
            op,
            dependencies,
            revision: 0,
            // Never evaluated: stale until a recorded recompute runs it.
            // Earlier features are unaffected by an append.
            stale: true,
            last_error: None,
            source_sketch_id: None,
        };
        // Validate on a temporary copy before mutating so a refused feature
        // leaves the document (and undo stack) untouched.
        let part_index = self
            .parts
            .iter()
            .position(|p| p.id == part_id)
            .ok_or_else(|| DocumentError::UnknownPart(part_id.to_string()))?;
        let mut candidate = self.parts[part_index].clone();
        candidate.features.push(feature);
        candidate.validate()?;
        self.push_undo();
        self.next_serial += 1;
        self.parts[part_index] = candidate;
        Ok(feature_id)
    }

    pub fn remove_feature(
        &mut self,
        part_id: &str,
        feature_id: &str,
    ) -> Result<CadFeature, DocumentError> {
        let index = {
            let part = self.part(part_id)?;
            part.features
                .iter()
                .position(|f| f.id == feature_id)
                .ok_or_else(|| DocumentError::UnknownFeature(feature_id.to_string()))?
        };
        let part = self.part(part_id)?;
        // Dependants are declared dependencies *and* Boolean tool users:
        // deleting a tool feature the Boolean still names would leave an
        // invalid document that only fails at the next recompute.
        let dependents: Vec<String> = part
            .features
            .iter()
            .filter(|f| {
                f.dependencies.iter().any(|d| d == feature_id)
                    || matches!(&f.op, CadOperation::Boolean { tool_feature, .. } if tool_feature == feature_id)
            })
            .map(|f| f.id.clone())
            .collect();
        if !dependents.is_empty() {
            return Err(DocumentError::FeatureHasDependents {
                feature: feature_id.to_string(),
                dependents,
            });
        }
        self.push_undo();
        let part = self.part_mut(part_id)?;
        // Rollback is a count of active features: removing one before the
        // rollback point shifts the point down by one, wherever it sits.
        if let Some(rollback) = &mut part.rollback_index {
            if *rollback > index {
                *rollback -= 1;
            }
        }
        let removed = part.features.remove(index);
        // Successors operated on the body this feature produced.
        part.mark_stale_from(index);
        Ok(removed)
    }

    pub fn set_suppressed(
        &mut self,
        part_id: &str,
        feature_id: &str,
        suppressed: bool,
    ) -> Result<(), DocumentError> {
        // Validate before pushing undo: a refused edit must not pollute
        // the undo stack with a snapshot of the unchanged document.
        let part = self.part(part_id)?;
        let index = part
            .features
            .iter()
            .position(|f| f.id == feature_id)
            .ok_or_else(|| DocumentError::UnknownFeature(feature_id.to_string()))?;
        if part.features[index].suppressed == suppressed {
            return Ok(());
        }
        self.push_undo();
        let part = self.part_mut(part_id)?;
        part.features[index].suppressed = suppressed;
        part.features[index].revision += 1;
        // The body downstream features operate on changes either way.
        part.mark_stale_from(index);
        Ok(())
    }

    pub fn set_rollback(
        &mut self,
        part_id: &str,
        index: Option<usize>,
    ) -> Result<(), DocumentError> {
        let part = self.part(part_id)?;
        let len = part.features.len();
        if let Some(i) = index {
            if i > len {
                return Err(DocumentError::BadRollback {
                    part: part_id.to_string(),
                    index: i,
                    len,
                });
            }
        }
        let old = part.rollback_index;
        if old == index {
            return Ok(());
        }
        self.push_undo();
        let part = self.part_mut(part_id)?;
        part.rollback_index = index;
        // Features crossing the rollback boundary in either direction
        // change the evaluated body; everything from the earlier of the
        // two boundaries onward is stale.
        let from = old.unwrap_or(len).min(index.unwrap_or(len));
        part.mark_stale_from(from);
        Ok(())
    }

    pub fn rename_feature(
        &mut self,
        part_id: &str,
        feature_id: &str,
        name: &str,
    ) -> Result<(), DocumentError> {
        if name.trim().is_empty() {
            return Err(DocumentError::InvalidFeatureParameter {
                feature: feature_id.to_string(),
                field: "name".into(),
                message: "must not be empty".into(),
            });
        }
        // Validate before pushing undo (see set_suppressed). A rename is
        // not geometry: it neither bumps the revision nor marks stale.
        let part = self.part(part_id)?;
        let index = part
            .features
            .iter()
            .position(|f| f.id == feature_id)
            .ok_or_else(|| DocumentError::UnknownFeature(feature_id.to_string()))?;
        if part.features[index].name == name {
            return Ok(());
        }
        self.push_undo();
        self.part_mut(part_id)?.features[index].name = name.to_string();
        Ok(())
    }

    /// Edit-parameters path (§8.5): replaces a feature's operation after
    /// validating the whole candidate part, so a refused edit leaves the
    /// document and undo stack untouched. Bumps the feature revision and
    /// marks it and everything downstream stale. A manual operation
    /// replacement severs any source-sketch link: the operation is no
    /// longer derived from that sketch, and silently re-deriving it on
    /// the next recompute would undo the user's edit.
    pub fn replace_feature_op(
        &mut self,
        part_id: &str,
        feature_id: &str,
        op: CadOperation,
    ) -> Result<(), DocumentError> {
        let part_index = self
            .parts
            .iter()
            .position(|p| p.id == part_id)
            .ok_or_else(|| DocumentError::UnknownPart(part_id.to_string()))?;
        let mut candidate = self.parts[part_index].clone();
        let index = candidate
            .features
            .iter()
            .position(|f| f.id == feature_id)
            .ok_or_else(|| DocumentError::UnknownFeature(feature_id.to_string()))?;
        candidate.features[index].op = op;
        candidate.validate()?;
        self.push_undo();
        let part = &mut self.parts[part_index];
        part.features[index].op = candidate.features[index].op.clone();
        part.features[index].source_sketch_id = None;
        part.features[index].revision += 1;
        part.mark_stale_from(index);
        Ok(())
    }

    /// Inserts or replaces a persistent sketch, returning its stable id
    /// (§8.1). An empty id is assigned (`sketch-XXXX`); an unlinked sketch
    /// whose content already exists in the document adopts that entry's
    /// identity instead of duplicating it. When the stored content
    /// actually changes, every feature derived from this sketch — and
    /// everything downstream of it — is marked stale (§8.2 step 1–3).
    /// Sketches stay outside the undo snapshot, as in §6.2.
    pub fn upsert_sketch(&mut self, mut profile: crate::sketch_advanced::SketchProfile) -> String {
        if profile.id.is_empty() {
            // Same content already persisted (e.g. the panel synced the
            // editor sketch into slot 0 before extruding it): adopt that
            // entry so the link points at the one persistent copy.
            let existing_index = self.sketches.iter().position(|s| {
                let mut probe = profile.clone();
                probe.id = s.id.clone();
                *s == probe
            });
            if let Some(index) = existing_index {
                if self.sketches[index].id.is_empty() {
                    let id = self.allocate_id("sketch");
                    self.sketches[index].id = id;
                }
                return self.sketches[index].id.clone();
            }
            profile.id = self.allocate_id("sketch");
            let id = profile.id.clone();
            self.sketches.push(profile);
            return id;
        }
        let id = profile.id.clone();
        match self.sketches.iter_mut().find(|s| s.id == id) {
            Some(existing) => {
                if *existing != profile {
                    *existing = profile;
                    self.mark_sketch_dependents_stale(&id);
                }
            }
            None => {
                self.sketches.push(profile);
                // A feature may already link to this id (its source
                // sketch was missing): the restored sketch is new input.
                self.mark_sketch_dependents_stale(&id);
            }
        }
        id
    }

    fn mark_sketch_dependents_stale(&mut self, sketch_id: &str) {
        for part in &mut self.parts {
            if let Some(index) = part
                .features
                .iter()
                .position(|f| f.source_sketch_id.as_deref() == Some(sketch_id))
            {
                part.mark_stale_from(index);
            }
        }
    }

    /// Re-derives the operation of every active sketch-linked feature in
    /// the part from its source sketch, preserving the feature's own
    /// depth/symmetry (§8.6: edit sketch → downstream recompute).
    /// Returns the ids whose operation actually changed.
    ///
    /// Stops at the first failure (§8.2 step 5): that feature keeps its
    /// last valid operation, is marked failed with the named reason, and
    /// it plus everything downstream is stale. Suppressed and rolled-back
    /// features are not synced — a broken sketch behind a suppressed
    /// feature must not block the active model; they sync when they
    /// become active again.
    pub fn sync_linked_sketch_features(
        &mut self,
        part_id: &str,
    ) -> Result<Vec<String>, DocumentError> {
        let part_index = self
            .parts
            .iter()
            .position(|p| p.id == part_id)
            .ok_or_else(|| DocumentError::UnknownPart(part_id.to_string()))?;
        let limit = self.parts[part_index].active_limit()?;
        let mut changed = Vec::new();
        for index in 0..limit {
            let (feature_id, sketch_id, depth_m, symmetric) = {
                let feature = &self.parts[part_index].features[index];
                if feature.suppressed {
                    continue;
                }
                let Some(sketch_id) = feature.source_sketch_id.clone() else {
                    continue;
                };
                match &feature.op {
                    CadOperation::ExtrudeWire {
                        depth_m, symmetric, ..
                    } => (feature.id.clone(), sketch_id, *depth_m, *symmetric),
                    other => {
                        let err = DocumentError::Evaluation {
                            feature: feature.id.clone(),
                            message: format!(
                                "feature is linked to sketch '{sketch_id}' but its operation '{}' is not sketch-derived; refusing to guess a re-derivation",
                                other.kind_name()
                            ),
                        };
                        self.record_feature_failure(part_index, index, &err.to_string());
                        return Err(err);
                    }
                }
            };
            let derived = match self.sketches.iter().find(|s| s.id == sketch_id) {
                Some(sketch) => sketch.extrude_wire_operation(depth_m, symmetric),
                None => {
                    let err = DocumentError::SourceSketchMissing {
                        feature: feature_id,
                        sketch: sketch_id,
                    };
                    self.record_feature_failure(part_index, index, &err.to_string());
                    return Err(err);
                }
            };
            match derived {
                Ok(op) => {
                    let part = &mut self.parts[part_index];
                    if part.features[index].op != op {
                        part.features[index].op = op;
                        part.features[index].revision += 1;
                        part.mark_stale_from(index);
                        changed.push(feature_id);
                    }
                    part.features[index].last_error = None;
                }
                Err(e) => {
                    let err = DocumentError::Evaluation {
                        feature: feature_id,
                        message: format!(
                            "source sketch '{sketch_id}' no longer derives a valid feature: {e}; last valid operation preserved"
                        ),
                    };
                    self.record_feature_failure(part_index, index, &err.to_string());
                    return Err(err);
                }
            }
        }
        Ok(changed)
    }

    fn record_feature_failure(&mut self, part_index: usize, index: usize, message: &str) {
        let part = &mut self.parts[part_index];
        part.mark_stale_from(index);
        part.features[index].last_error = Some(message.to_string());
    }

    /// State of one feature (§8.5), or a named error for an unknown
    /// part/feature.
    pub fn feature_state(
        &self,
        part_id: &str,
        feature_id: &str,
    ) -> Result<FeatureState, DocumentError> {
        self.part(part_id)?
            .feature_state(feature_id)
            .ok_or_else(|| DocumentError::UnknownFeature(feature_id.to_string()))
    }

    /// Last fully successful recorded recompute of a part, preserved
    /// across later failed recomputes (§8.2 step 6).
    pub fn last_valid_report(&self, part_id: &str) -> Option<&RecomputeReport> {
        self.last_valid_reports.get(part_id)
    }

    /// Records a successful recompute performed outside
    /// [`Self::recompute_recorded`] (the exact-kernel path, which is
    /// read-only over the document): active features become current.
    /// Callers must only call this after that recompute actually
    /// succeeded over the current document state.
    pub fn record_external_recompute_success(
        &mut self,
        part_id: &str,
    ) -> Result<(), DocumentError> {
        let part = self.part_mut(part_id)?;
        let limit = part.active_limit()?;
        for feature in &mut part.features[..limit] {
            feature.stale = false;
            feature.last_error = None;
        }
        Ok(())
    }

    pub fn undo(&mut self) -> Result<(), DocumentError> {
        let Some(state) = self.undo_stack.pop() else {
            return Err(DocumentError::NothingToUndo);
        };
        self.redo_stack.push(self.snapshot());
        self.restore(state);
        // The preserved last-valid body described the pre-undo document.
        self.last_valid_reports.clear();
        Ok(())
    }

    pub fn redo(&mut self) -> Result<(), DocumentError> {
        let Some(state) = self.redo_stack.pop() else {
            return Err(DocumentError::NothingToRedo);
        };
        self.undo_stack.push(self.snapshot());
        self.restore(state);
        self.last_valid_reports.clear();
        Ok(())
    }

    pub fn can_undo(&self) -> bool {
        !self.undo_stack.is_empty()
    }

    pub fn can_redo(&self) -> bool {
        !self.redo_stack.is_empty()
    }

    /// Recomputes one part into a reduced triangle shape (display/evaluation
    /// geometry). Unsupported (design-only) features are named refusals, not
    /// approximations. Pure: feature freshness states are not updated;
    /// use [`Self::recompute_recorded`] for the §8.2 dirty/recompute cycle.
    pub fn recompute(&self, part_id: &str) -> Result<RecomputeReport, DocumentError> {
        let (report, failure) = self.recompute_partial(part_id)?;
        match failure {
            Some((_, err)) => Err(err),
            None => Ok(report),
        }
    }

    /// The §8.2 recompute cycle: re-derive sketch-linked features from
    /// their edited sketches, evaluate in dependency (feature) order,
    /// stop at the first failure, and record the outcome on the features
    /// themselves — evaluated features become current, the failed feature
    /// carries the named error, and not-attempted downstream features
    /// stay stale. A failed recompute never replaces the preserved
    /// last-valid report. Document-level invalidity (unknown part,
    /// broken dependency graph) is still a plain `Err`: there is no
    /// meaningful partial evaluation of an invalid document.
    pub fn recompute_recorded(
        &mut self,
        part_id: &str,
    ) -> Result<RecordedRecompute, DocumentError> {
        // Validate before syncing so an invalid document is refused
        // without mutating any feature operation.
        self.part(part_id)?.validate()?;
        let synced = match self.sync_linked_sketch_features(part_id) {
            Ok(changed) => changed,
            Err(err) => {
                // Sync already recorded the failed feature + stale
                // downstream; report current states, preserve last valid.
                let part = self.part(part_id)?;
                let statuses = part
                    .features
                    .iter()
                    .map(|f| {
                        let state = part.feature_state(&f.id).unwrap_or(FeatureState::Stale);
                        status(f, f.op.kind_name(), state.as_str(), f.last_error.clone())
                    })
                    .collect();
                let (feature_id, message) = match &err {
                    DocumentError::Evaluation { feature, message } => {
                        (feature.clone(), message.clone())
                    }
                    DocumentError::SourceSketchMissing { feature, .. } => {
                        (feature.clone(), err.to_string())
                    }
                    _ => (String::new(), err.to_string()),
                };
                return Ok(RecordedRecompute {
                    report: RecomputeReport {
                        part_id: part_id.to_string(),
                        statuses,
                        shape: None,
                        active_feature_count: 0,
                        body_hash: None,
                    },
                    failure: Some(FeatureFailure {
                        feature_id,
                        message,
                    }),
                    synced_sketch_features: Vec::new(),
                    last_valid_body_hash: self
                        .last_valid_reports
                        .get(part_id)
                        .and_then(|r| r.body_hash.clone()),
                });
            }
        };
        let (report, failure) = self.recompute_partial(part_id)?;
        let part_index = self
            .parts
            .iter()
            .position(|p| p.id == part_id)
            .ok_or_else(|| DocumentError::UnknownPart(part_id.to_string()))?;
        let limit = self.parts[part_index].active_limit()?;
        let failure_out = match &failure {
            None => {
                for feature in &mut self.parts[part_index].features[..limit] {
                    feature.stale = false;
                    feature.last_error = None;
                }
                self.last_valid_reports
                    .insert(part_id.to_string(), report.clone());
                None
            }
            Some((failed_id, err)) => {
                let part = &mut self.parts[part_index];
                if let Some(index) = part.features.iter().position(|f| &f.id == failed_id) {
                    for feature in &mut part.features[..index] {
                        feature.stale = false;
                        feature.last_error = None;
                    }
                    part.mark_stale_from(index);
                    part.features[index].last_error = Some(err.to_string());
                }
                Some(FeatureFailure {
                    feature_id: failed_id.clone(),
                    message: err.to_string(),
                })
            }
        };
        Ok(RecordedRecompute {
            report,
            failure: failure_out,
            synced_sketch_features: synced,
            last_valid_body_hash: self
                .last_valid_reports
                .get(part_id)
                .and_then(|r| r.body_hash.clone()),
        })
    }

    /// Evaluation core shared by `recompute` and `recompute_recorded`.
    /// A feature failure stops evaluation (§8.2 step 5) but keeps the
    /// partial report: statuses up to the failure, the body before the
    /// failed feature, and `stale` statuses for everything downstream
    /// that was not attempted.
    fn recompute_partial(
        &self,
        part_id: &str,
    ) -> Result<(RecomputeReport, Option<(String, DocumentError)>), DocumentError> {
        let part = self.part(part_id)?;
        part.validate()?;
        let limit = part.active_limit()?;
        let mut tree = FeatureTree::default();
        let mut statuses = Vec::new();
        let mut active = 0usize;
        let mut last_shape: Option<EvaluatedShape> = None;
        let mut neighbor_map: BTreeMap<String, String> = BTreeMap::new();
        let mut failure: Option<(String, DocumentError)> = None;

        for (index, feature) in part.features.iter().enumerate() {
            let op_name = feature.op.kind_name();
            if index >= limit {
                statuses.push(status(feature, op_name, "rolled_back", None));
                continue;
            }
            if feature.suppressed {
                statuses.push(status(feature, op_name, "suppressed", None));
                continue;
            }
            if let Some((failed_id, _)) = &failure {
                statuses.push(status(
                    feature,
                    op_name,
                    "stale",
                    Some(format!(
                        "not recomputed: upstream feature '{failed_id}' failed"
                    )),
                ));
                continue;
            }
            if feature.op.support_level() == SupportLevel::DesignOnly {
                let err = DocumentError::UnsupportedFeature {
                    feature: feature.id.clone(),
                    op: op_name.to_string(),
                    status: "design-only".into(),
                    detail: feature.op.design_only_detail().to_string(),
                };
                statuses.push(status(feature, op_name, "failed", Some(err.to_string())));
                failure = Some((feature.id.clone(), err));
                continue;
            }
            match &feature.op {
                CadOperation::DatumPlane { .. }
                | CadOperation::DatumAxis { .. }
                | CadOperation::DatumPoint { .. } => {
                    statuses.push(status(feature, op_name, "datum", None));
                    continue;
                }
                CadOperation::Transform {
                    translate_m,
                    rotate_deg,
                    scale,
                } => {
                    match &mut last_shape {
                        Some(shape) => {
                            shape.transform(*translate_m, *rotate_deg, *scale);
                            statuses.push(status(feature, op_name, "evaluated", None));
                            active += 1;
                        }
                        None => {
                            let err = DocumentError::Evaluation {
                                feature: feature.id.clone(),
                                message: "transform requires an earlier active solid feature"
                                    .into(),
                            };
                            statuses.push(status(
                                feature,
                                op_name,
                                "failed",
                                Some(err.to_string()),
                            ));
                            failure = Some((feature.id.clone(), err));
                        }
                    }
                    continue;
                }
                _ => {}
            }

            match Self::primitive_mesh(&feature.op) {
                Ok(Some(shape)) => {
                    last_shape = Some(shape);
                    statuses.push(status(feature, op_name, "evaluated", None));
                    active += 1;
                    continue;
                }
                Ok(None) => {}
                Err(err) => {
                    statuses.push(status(feature, op_name, "failed", Some(err.to_string())));
                    failure = Some((feature.id.clone(), err));
                    continue;
                }
            }
            // Sequential pure-Rust features evaluated through the existing
            // FeatureTree evaluator. Evaluated nodes stay in the tree so a
            // later pattern/dress-up feature sees the solid it operates on.
            let node = match map_to_feature_node(feature) {
                Ok(node) => node,
                Err(err) => {
                    statuses.push(status(feature, op_name, "failed", Some(err.to_string())));
                    failure = Some((feature.id.clone(), err));
                    continue;
                }
            };
            tree.features.push(node);
            tree.rollback_index = None;
            let evaluated = match tree.evaluate() {
                Ok(evaluated) => evaluated,
                Err(e) => {
                    // The failed node stays out of any later evaluation:
                    // evaluation stops here, downstream is stale.
                    tree.features.pop();
                    let err = DocumentError::Evaluation {
                        feature: feature.id.clone(),
                        message: e.to_string(),
                    };
                    statuses.push(status(feature, op_name, "failed", Some(err.to_string())));
                    failure = Some((feature.id.clone(), err));
                    continue;
                }
            };
            last_shape = Some(EvaluatedShape {
                positions_m: evaluated.positions,
                triangles: evaluated.triangles,
                closed: true,
                evaluator: "blackbird-cad feature_tree (pure-Rust mesh evaluator)".into(),
            });
            for dep in &feature.dependencies {
                neighbor_map.insert(dep.clone(), feature.id.clone());
            }
            statuses.push(status(feature, op_name, "evaluated", None));
            active += 1;
        }

        let body_hash = last_shape.as_ref().map(|shape| {
            let mut hasher = Sha256::new();
            for p in &shape.positions_m {
                for v in p {
                    hasher.update(v.to_bits().to_le_bytes());
                }
            }
            for t in &shape.triangles {
                for v in t {
                    hasher.update((*v as u64).to_le_bytes());
                }
            }
            hex_lower(hasher.finalize().as_slice())
        });

        Ok((
            RecomputeReport {
                part_id: part.id.clone(),
                statuses,
                shape: last_shape,
                active_feature_count: active,
                body_hash,
            },
            failure,
        ))
    }

    /// Recomputes every part and returns a map part id -> report.
    pub fn recompute_all(&self) -> Result<BTreeMap<String, RecomputeReport>, DocumentError> {
        let mut out = BTreeMap::new();
        for part in &self.parts {
            out.insert(part.id.clone(), self.recompute(&part.id)?);
        }
        Ok(out)
    }
}

fn status(
    feature: &CadFeature,
    operation: &str,
    state: &str,
    detail: Option<String>,
) -> FeatureRecomputeStatus {
    FeatureRecomputeStatus {
        feature_id: feature.id.clone(),
        feature_name: feature.name.clone(),
        operation: operation.to_string(),
        status: state.to_string(),
        detail,
    }
}

#[allow(dead_code)]
fn map_error(feature: &CadFeature, message: impl Into<String>) -> DocumentError {
    DocumentError::Evaluation {
        feature: feature.id.clone(),
        message: message.into(),
    }
}

/// Maps a supported document feature to the existing pure-Rust feature tree
/// operation. Supported primitives missing from `FeatureOp` (sphere, cone,
/// torus, wedge) are built as closed triangle meshes separately by
/// [`recompute`] — see the `unwrap_or` path below.
fn map_to_feature_node(feature: &CadFeature) -> Result<FeatureNode, DocumentError> {
    let op = match &feature.op {
        CadOperation::Box {
            width_m,
            height_m,
            depth_m,
        } => FeatureOp::ExtrudeBox {
            width_m: *width_m,
            height_m: *height_m,
            depth_m: *depth_m,
        },
        CadOperation::Cylinder { radius_m, height_m } => FeatureOp::RevolveCylinder {
            radius_m: *radius_m,
            height_m: *height_m,
            segments: 24,
        },
        CadOperation::Extrude {
            polygon_xy,
            depth_m,
            symmetric,
        } => {
            let mut poly = polygon_xy.clone();
            if *symmetric {
                // Symmetric extrude is not a FeatureOp; shift the polygon
                // depth is handled by refusing here rather than manufacturing
                // a different body. Symmetric is design-only in this slice.
                return Err(DocumentError::UnsupportedFeature {
                    feature: feature.id.clone(),
                    op: "extrude".into(),
                    status: "design-only".into(),
                    detail: "symmetric extrude is not implemented in the pure-Rust evaluator"
                        .into(),
                });
            }
            let _ = &mut poly;
            FeatureOp::ExtrudeProfile {
                polygon_xy: poly,
                depth_m: *depth_m,
            }
        }
        CadOperation::Revolve {
            radius_m,
            height_m,
            segments,
        } => FeatureOp::RevolveCylinder {
            radius_m: *radius_m,
            height_m: *height_m,
            segments: *segments,
        },
        CadOperation::Loft { sections } => FeatureOp::Loft {
            sections: sections.clone(),
        },
        CadOperation::Fillet { radius_m, segments } => FeatureOp::Fillet {
            radius_m: *radius_m,
            segments: *segments,
        },
        CadOperation::Chamfer { distance_m } => FeatureOp::Chamfer {
            distance_m: *distance_m,
        },
        CadOperation::Shell { thickness_m } => FeatureOp::Shell {
            thickness_m: *thickness_m,
        },
        CadOperation::LinearPattern { count, spacing_x_m } => FeatureOp::LinearPattern {
            count: *count,
            spacing_x_m: *spacing_x_m,
        },
        // Primitive and datum/other operations either use their own mesh
        // builder below or are refused by `recompute` before this point.
        other => {
            return Err(DocumentError::Evaluation {
                feature: feature.id.clone(),
                message: format!(
                    "operation '{}' has no sequential feature-tree mapping",
                    other.kind_name()
                ),
            })
        }
    };
    Ok(FeatureNode {
        id: feature.id.clone(),
        suppressed: false,
        op,
    })
}

impl CadDocument {
    /// Builds a closed primitive mesh for sphere/cone/torus/wedge, which the
    /// existing `FeatureTree` does not provide. Used by recompute so those
    /// primitives are real geometry rather than placeholder labels.
    pub fn primitive_mesh(op: &CadOperation) -> Result<Option<EvaluatedShape>, DocumentError> {
        let shape = match op {
            CadOperation::Sphere { radius_m } => uv_sphere(*radius_m, 24, 16),
            CadOperation::Cone {
                bottom_radius_m,
                top_radius_m,
                height_m,
            } => cone_mesh(*bottom_radius_m, *top_radius_m, *height_m, 24),
            CadOperation::Torus {
                major_radius_m,
                minor_radius_m,
            } => torus_mesh(*major_radius_m, *minor_radius_m, 24, 12),
            CadOperation::Wedge {
                width_m,
                depth_m,
                height_m,
            } => wedge_mesh(*width_m, *depth_m, *height_m),
            _ => return Ok(None),
        };
        Ok(Some(shape))
    }
}

fn make_shape(
    positions: Vec<[f64; 3]>,
    triangles: Vec<[usize; 3]>,
    evaluator: &str,
) -> EvaluatedShape {
    EvaluatedShape {
        positions_m: positions,
        triangles,
        closed: true,
        evaluator: evaluator.to_string(),
    }
}

fn uv_sphere(radius: f64, longitude: usize, latitude: usize) -> EvaluatedShape {
    let lon = longitude.max(3);
    let lat = latitude.max(2);
    let mut positions = Vec::new();
    for j in 0..=lat {
        let theta = std::f64::consts::PI * j as f64 / lat as f64;
        for i in 0..lon {
            let phi = 2.0 * std::f64::consts::PI * i as f64 / lon as f64;
            positions.push([
                radius * theta.sin() * phi.cos(),
                radius * theta.sin() * phi.sin(),
                radius * theta.cos(),
            ]);
        }
    }
    let mut triangles = Vec::new();
    for j in 0..lat {
        for i in 0..lon {
            let next = (i + 1) % lon;
            let a = j * lon + i;
            let b = j * lon + next;
            let c = (j + 1) * lon + i;
            let d = (j + 1) * lon + next;
            if j > 0 {
                triangles.push([a, c, b]);
            }
            if j + 1 < lat {
                triangles.push([b, c, d]);
            }
        }
    }
    make_shape(positions, triangles, "document primitive sphere (UV mesh)")
}

fn cone_mesh(bottom_r: f64, top_r: f64, height: f64, segments: usize) -> EvaluatedShape {
    let n = segments.max(3);
    let mut positions = Vec::new();
    // bottom ring, top ring, bottom centre, top centre
    for i in 0..n {
        let a = 2.0 * std::f64::consts::PI * i as f64 / n as f64;
        positions.push([bottom_r * a.cos(), bottom_r * a.sin(), 0.0]);
    }
    for i in 0..n {
        let a = 2.0 * std::f64::consts::PI * i as f64 / n as f64;
        positions.push([top_r * a.cos(), top_r * a.sin(), height]);
    }
    let bottom_centre = positions.len();
    positions.push([0.0, 0.0, 0.0]);
    let top_centre = positions.len();
    positions.push([0.0, 0.0, height]);
    let mut triangles = Vec::new();
    for i in 0..n {
        let j = (i + 1) % n;
        let bi = i;
        let bj = j;
        let ti = n + i;
        let tj = n + j;
        if top_r > 0.0 {
            triangles.push([bi, bj, tj]);
            triangles.push([bi, tj, ti]);
        } else {
            triangles.push([bi, bj, top_centre]);
        }
        triangles.push([bj, bi, bottom_centre]);
        if top_r > 0.0 {
            triangles.push([ti, tj, top_centre]);
        }
    }
    make_shape(
        positions,
        triangles,
        "document primitive cone (frustum mesh)",
    )
}

fn torus_mesh(
    major_r: f64,
    minor_r: f64,
    major_segments: usize,
    minor_segments: usize,
) -> EvaluatedShape {
    let nu = major_segments.max(3);
    let nv = minor_segments.max(3);
    let mut positions = Vec::new();
    for i in 0..nu {
        let u = 2.0 * std::f64::consts::PI * i as f64 / nu as f64;
        for j in 0..nv {
            let v = 2.0 * std::f64::consts::PI * j as f64 / nv as f64;
            let r = major_r + minor_r * v.cos();
            positions.push([r * u.cos(), r * u.sin(), minor_r * v.sin()]);
        }
    }
    let mut triangles = Vec::new();
    for i in 0..nu {
        let ni = (i + 1) % nu;
        for j in 0..nv {
            let nj = (j + 1) % nv;
            let a = i * nv + j;
            let b = ni * nv + j;
            let c = ni * nv + nj;
            let d = i * nv + nj;
            triangles.push([a, b, c]);
            triangles.push([a, c, d]);
        }
    }
    make_shape(positions, triangles, "document primitive torus (mesh)")
}

fn wedge_mesh(width: f64, depth: f64, height: f64) -> EvaluatedShape {
    // Right triangular prism: cross-section in XZ with a sloping face from
    // (0, height) to (width, 0), extruded along Y by depth.
    let positions = vec![
        [0.0, 0.0, 0.0],
        [width, 0.0, 0.0],
        [0.0, 0.0, height],
        [0.0, depth, 0.0],
        [width, depth, 0.0],
        [0.0, depth, height],
    ];
    // outward winding (positive signed volume)
    let triangles = vec![
        [0, 1, 2],
        [3, 5, 4],
        [0, 4, 1],
        [0, 3, 4],
        [0, 5, 3],
        [0, 2, 5],
        [1, 5, 2],
        [1, 4, 5],
    ];
    make_shape(
        positions,
        triangles,
        "document primitive wedge (triangular prism mesh)",
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn doc_with_box() -> (CadDocument, String, String) {
        let mut doc = CadDocument::new("doc");
        let part = doc.add_part("Part1");
        let feat = doc
            .add_feature(
                &part,
                "Base",
                CadOperation::Box {
                    width_m: 1.0,
                    height_m: 2.0,
                    depth_m: 3.0,
                },
                vec![],
            )
            .unwrap();
        (doc, part, feat)
    }

    #[test]
    fn document_round_trip_preserves_ids_parameters_and_hash() {
        let (mut doc, part, feat) = doc_with_box();
        doc.set_parameter(&part, "L", 2.0).unwrap();
        doc.set_parameter(&part, "pad", 2.5).unwrap();
        let json = doc.save_json().unwrap();
        let back = CadDocument::load_json(&json).unwrap();
        assert_eq!(back.document_hash(), doc.document_hash());
        assert_eq!(back.parts.len(), 1);
        assert_eq!(back.parts[0].features[0].id, feat);
        assert_eq!(back.parts[0].parameters.get("L"), Some(&2.0));
        assert!(!back.can_undo(), "undo history is not persisted");
        assert!(!back.can_redo());
    }

    #[test]
    fn unknown_schema_and_unknown_fields_are_refused() {
        let (doc, _, _) = doc_with_box();
        let mut value: serde_json::Value = serde_json::from_str(&doc.save_json().unwrap()).unwrap();
        value["schema_version"] = serde_json::json!("9.9.9");
        let err = CadDocument::load_json(&value.to_string()).unwrap_err();
        assert!(matches!(err, DocumentError::UnsupportedSchema { .. }));

        let mut value: serde_json::Value = serde_json::from_str(&doc.save_json().unwrap()).unwrap();
        value["parts"][0]["features"][0]["mystery"] = serde_json::json!(1);
        let err = CadDocument::load_json(&value.to_string()).unwrap_err();
        assert!(err.to_string().contains("mystery"), "{err}");
    }

    #[test]
    fn load_json_refuses_duplicate_keys_by_name() {
        let (doc, _, _) = doc_with_box();
        let json = doc.save_json().unwrap();
        // Duplicate a top-level key in the raw text: serde would keep
        // only the last `schema_version` and silently drop the first.
        let dup = json.replacen(
            "\"schema_version\"",
            "\"schema_version\": \"0.1.0\", \"schema_version\"",
            1,
        );
        assert_ne!(dup, json, "fixture must actually duplicate the key");
        let err = CadDocument::load_json(&dup).unwrap_err();
        let text = err.to_string();
        assert!(text.contains("duplicate JSON key `schema_version`"), "{text}");
        assert!(text.contains("line "), "{text}");
        assert!(text.contains("column "), "{text}");
        // The unduplicated document still loads.
        CadDocument::load_json(&json).unwrap();
    }

    #[test]
    fn box_recompute_is_a_closed_solid_with_exact_volume_and_bounds() {
        let (doc, part, _) = doc_with_box();
        let report = doc.recompute(&part).unwrap();
        assert_eq!(report.active_feature_count, 1);
        let shape = report.shape.expect("evaluated shape");
        assert!(shape.closed);
        assert!((shape.signed_volume_m3() - 6.0).abs() < 1e-9);
        let (min, max) = shape.bounds().unwrap();
        assert_eq!(min, [0.0, 0.0, 0.0]);
        assert_eq!(max, [1.0, 2.0, 3.0]);
        assert!(report.body_hash.is_some());
    }

    #[test]
    fn suppress_and_rollback_change_active_features_and_restore_identity() {
        let (mut doc, part, feat) = doc_with_box();
        let pat = doc
            .add_feature(
                &part,
                "Pattern",
                CadOperation::LinearPattern {
                    count: 2,
                    spacing_x_m: 4.0,
                },
                vec![feat.clone()],
            )
            .unwrap();
        let full = doc.recompute(&part).unwrap();
        assert_eq!(full.active_feature_count, 2);
        let full_hash = full.body_hash.clone();

        doc.set_suppressed(&part, &pat, true).unwrap();
        let suppressed = doc.recompute(&part).unwrap();
        assert_eq!(suppressed.active_feature_count, 1);
        assert_ne!(suppressed.body_hash, full_hash);
        assert_eq!(
            suppressed
                .statuses
                .iter()
                .find(|s| s.feature_id == pat)
                .unwrap()
                .status,
            "suppressed"
        );

        doc.set_suppressed(&part, &pat, false).unwrap();
        doc.set_rollback(&part, Some(1)).unwrap();
        let rolled = doc.recompute(&part).unwrap();
        assert_eq!(rolled.active_feature_count, 1);
        assert_eq!(
            rolled
                .statuses
                .iter()
                .find(|s| s.feature_id == pat)
                .unwrap()
                .status,
            "rolled_back"
        );
        doc.set_rollback(&part, None).unwrap();
        assert_eq!(doc.recompute(&part).unwrap().body_hash, full_hash);
        let err = doc.set_rollback(&part, Some(99)).unwrap_err();
        assert!(matches!(err, DocumentError::BadRollback { .. }));
    }

    #[test]
    fn undo_and_redo_restore_document_state() {
        let (mut doc, part, feat) = doc_with_box();
        let before = doc.document_hash();
        doc.rename_feature(&part, &feat, "Renamed").unwrap();
        let renamed = doc.document_hash();
        assert_ne!(before, renamed);
        doc.undo().unwrap();
        assert_eq!(doc.document_hash(), before);
        doc.redo().unwrap();
        assert_eq!(doc.document_hash(), renamed);
        doc.undo().unwrap();
        doc.set_parameter(&part, "x", 1.0).unwrap();
        assert!(!doc.can_redo(), "a new edit clears redo history");
        assert!(matches!(doc.redo(), Err(DocumentError::NothingToRedo)));
    }

    #[test]
    fn design_only_features_are_refused_by_name_not_faked() {
        let mut doc = CadDocument::new("doc");
        let part = doc.add_part("Part1");
        let base = doc
            .add_feature(
                &part,
                "Base",
                CadOperation::Box {
                    width_m: 1.0,
                    height_m: 1.0,
                    depth_m: 1.0,
                },
                vec![],
            )
            .unwrap();
        let tool = doc
            .add_feature(
                &part,
                "Tool",
                CadOperation::Cylinder {
                    radius_m: 0.2,
                    height_m: 1.0,
                },
                vec![],
            )
            .unwrap();
        doc.add_feature(
            &part,
            "Cut",
            CadOperation::Boolean {
                mode: "cut".into(),
                tool_feature: tool.clone(),
            },
            vec![base, tool],
        )
        .unwrap();
        let err = doc.recompute(&part).unwrap_err();
        match err {
            DocumentError::UnsupportedFeature {
                feature,
                op,
                status,
                detail,
            } => {
                assert_eq!(op, "boolean");
                assert_eq!(status, "design-only");
                assert!(detail.contains("exact geometry kernel"));
                assert!(!feature.is_empty());
            }
            other => panic!("expected UnsupportedFeature, got {other:?}"),
        }
    }

    #[test]
    fn dependency_order_cycle_and_unknown_references_are_refused() {
        let mut doc = CadDocument::new("doc");
        let part = doc.add_part("Part1");
        let err = doc
            .add_feature(
                &part,
                "Bad",
                CadOperation::Box {
                    width_m: 1.0,
                    height_m: 1.0,
                    depth_m: 1.0,
                },
                vec!["feat-9999".into()],
            )
            .unwrap_err();
        assert!(matches!(err, DocumentError::UnknownDependency { .. }));
        // Refused feature must not have been added.
        assert!(doc.part(&part).unwrap().features.is_empty());

        let first = doc
            .add_feature(
                &part,
                "First",
                CadOperation::Box {
                    width_m: 1.0,
                    height_m: 1.0,
                    depth_m: 1.0,
                },
                vec![],
            )
            .unwrap();
        let second = doc
            .add_feature(
                &part,
                "Second",
                CadOperation::Box {
                    width_m: 1.0,
                    height_m: 1.0,
                    depth_m: 1.0,
                },
                vec![first.clone()],
            )
            .unwrap();
        // Removing a dependency that has dependents is refused by name,
        // naming the dependants that block the delete (§8.5).
        let err = doc.remove_feature(&part, &first).unwrap_err();
        assert!(
            matches!(&err, DocumentError::FeatureHasDependents { dependents, .. } if dependents == &vec![second.clone()]),
            "{err}"
        );
        // A dependency naming itself is a cycle. The id this edit would get is
        // the next serial, so naming it in `dependencies` is a self-cycle.
        let self_id = format!("feat-{:04}", doc.next_serial);
        let err = doc.add_feature(
            &part,
            "Cycle",
            CadOperation::Box {
                width_m: 1.0,
                height_m: 1.0,
                depth_m: 1.0,
            },
            vec![self_id],
        );
        assert!(
            matches!(err, Err(DocumentError::DependencyCycle(_))),
            "{err:?}"
        );
        assert_eq!(
            doc.part(&part).unwrap().features.len(),
            2,
            "refused edit must not add or consume an id"
        );
        let _ = second;
        assert!(doc.remove_feature(&part, &second).is_ok());
        assert!(doc.remove_feature(&part, &first).is_ok());
    }

    #[test]
    fn invalid_parameters_are_refused_naming_feature_and_field() {
        let mut doc = CadDocument::new("doc");
        let part = doc.add_part("Part1");
        let err = doc
            .add_feature(
                &part,
                "Bad",
                CadOperation::Cylinder {
                    radius_m: -1.0,
                    height_m: 1.0,
                },
                vec![],
            )
            .unwrap_err();
        match err {
            DocumentError::InvalidFeatureParameter { feature, field, .. } => {
                assert_eq!(feature, "feat-0002");
                assert_eq!(field, "radius_m");
            }
            other => panic!("expected InvalidFeatureParameter, got {other:?}"),
        }
        assert!(doc.part(&part).unwrap().features.is_empty());
        // add_part is one undo entry; the refused feature edit adds none.
        assert_eq!(
            doc.undo_stack.len(),
            1,
            "a refused edit must not push undo state"
        );
    }

    #[test]
    fn primitives_sphere_cone_torus_wedge_are_closed_positive_volume() {
        for op in [
            CadOperation::Sphere { radius_m: 1.0 },
            CadOperation::Cone {
                bottom_radius_m: 1.0,
                top_radius_m: 0.5,
                height_m: 2.0,
            },
            CadOperation::Torus {
                major_radius_m: 2.0,
                minor_radius_m: 0.5,
            },
            CadOperation::Wedge {
                width_m: 1.0,
                depth_m: 2.0,
                height_m: 3.0,
            },
        ] {
            let shape = CadDocument::primitive_mesh(&op).unwrap().unwrap();
            assert!(shape.closed);
            assert!(!shape.triangles.is_empty());
            assert!(
                shape.signed_volume_m3() > 0.0,
                "{} should have positive volume, got {}",
                op.kind_name(),
                shape.signed_volume_m3()
            );
        }
        let wedge = CadDocument::primitive_mesh(&CadOperation::Wedge {
            width_m: 1.0,
            depth_m: 2.0,
            height_m: 3.0,
        })
        .unwrap()
        .unwrap();
        assert!((wedge.signed_volume_m3() - 3.0).abs() < 1e-9);
    }

    #[test]
    fn imported_source_is_preserved_alongside_features() {
        let (mut doc, part, _) = doc_with_box();
        let source = PartSource {
            format: "step".into(),
            path: "inputs/source.step".into(),
            sha256: "abc123".into(),
            units: Some("m".into()),
            note: None,
        };
        doc.attach_source(&part, source.clone()).unwrap();
        let json = doc.save_json().unwrap();
        let back = CadDocument::load_json(&json).unwrap();
        assert_eq!(back.part(&part).unwrap().source, Some(source));
        // Adding an edit feature does not touch the source record.
        doc.add_feature(
            &part,
            "Chamfer",
            CadOperation::Chamfer { distance_m: 0.01 },
            vec![],
        )
        .unwrap();
        assert_eq!(
            doc.part(&part).unwrap().source.as_ref().unwrap().path,
            "inputs/source.step"
        );
    }

    fn face(
        id: &str,
        area: f64,
        centroid: [f64; 3],
        normal: [f64; 3],
        adjacent: usize,
    ) -> TopologyFace {
        TopologyFace {
            rebuild_id: id.into(),
            known_name: None,
            area_m2: area,
            centroid_m: centroid,
            normal,
            adjacent_faces: adjacent,
            feature_id: Some("feat-1".into()),
        }
    }

    #[test]
    fn topological_names_survive_rebuild_and_report_lost_or_ambiguous() {
        let faces = vec![
            face("Face1", 1.0, [0.0, 0.0, 0.0], [0.0, 0.0, -1.0], 4),
            face("Face2", 1.0, [0.0, 0.0, 1.0], [0.0, 0.0, 1.0], 4),
            face("Face3", 2.0, [0.5, 0.0, 0.5], [1.0, 0.0, 0.0], 4),
        ];
        let mut store = TopologicalNameStore::default();
        store.anchor_face("bottom", &faces[0]).unwrap();
        store.anchor_face("side", &faces[2]).unwrap();

        // Rebuild renames the raw ids (Face7...) but geometry is unchanged.
        let mut rebuilt: Vec<TopologyFace> = faces.clone();
        rebuilt[0].rebuild_id = "Face7".into();
        rebuilt[2].rebuild_id = "Face9".into();
        let results = resolve_topological_names(&store, &rebuilt);
        let by_name: BTreeMap<_, _> = results
            .iter()
            .map(|r| match r {
                NameResolution::Resolved {
                    name, rebuild_id, ..
                } => (name.clone(), rebuild_id.clone()),
                other => panic!("unexpected resolution {other:?}"),
            })
            .collect();
        assert_eq!(by_name.get("bottom").map(String::as_str), Some("Face7"));
        assert_eq!(by_name.get("side").map(String::as_str), Some("Face9"));

        // Editing the side face's area past tolerance makes it Lost — never
        // rebound to another face.
        let mut changed = rebuilt.clone();
        changed[2].area_m2 = 2.5;
        changed[2].centroid_m = [0.8, 0.0, 0.5];
        let results = resolve_topological_names(&store, &changed);
        assert!(results
            .iter()
            .any(|r| matches!(r, NameResolution::Lost { name, .. } if name == "side")));

        // Two identical candidates make the name Ambiguous, not first-match.
        let ambiguous = vec![
            face("Face1", 1.0, [0.0, 0.0, 0.0], [0.0, 0.0, -1.0], 4),
            face("Face2", 1.0, [0.0, 0.0, 0.0], [0.0, 0.0, -1.0], 4),
        ];
        let results = resolve_topological_names(&store, &ambiguous);
        assert!(results
            .iter()
            .any(|r| matches!(r, NameResolution::Ambiguous { name, .. } if name == "bottom")));
    }

    #[test]
    fn two_names_claiming_one_entity_are_both_ambiguous_bijection() {
        // Face: two anchors with (near-)identical signatures both match the
        // single rebuilt face. Neither may resolve onto it.
        let f = face("Face1", 1.0, [0.0, 0.0, 0.5], [0.0, 0.0, 1.0], 4);
        let mut store = TopologicalNameStore::default();
        store.anchor_face("support", &f).unwrap();
        store.anchor_face("pressure", &f).unwrap();
        let results = resolve_topological_names(&store, std::slice::from_ref(&f));
        assert_eq!(results.len(), 2);
        for r in &results {
            assert!(
                matches!(r, NameResolution::Ambiguous { candidates, .. } if candidates == &vec!["Face1".to_string()]),
                "{r:?}"
            );
        }
        // Edge and vertex kinds enforce the same bijection.
        let edge = TopologyEdge {
            rebuild_id: "E1".into(),
            curve_type: "line".into(),
            length_m: 2.0,
            midpoint_m: [1.0, 0.0, 0.0],
            tangent: [1.0, 0.0, 0.0],
            adjacent_faces: 2,
            feature_id: Some("feat-1".into()),
        };
        let mut store = TopologicalNameStore::default();
        store.anchor_edge("edge_a", &edge).unwrap();
        store.anchor_edge("edge_b", &edge).unwrap();
        let results = resolve_edge_names(&store, &[edge]);
        assert!(results
            .iter()
            .all(|r| matches!(r, NameResolution::Ambiguous { .. })));
        let vertex = TopologyVertex {
            rebuild_id: "V1".into(),
            position_m: [0.0, 0.0, 0.0],
            adjacent_edges: 3,
            adjacent_faces: 3,
            feature_id: Some("feat-1".into()),
        };
        let mut store = TopologicalNameStore::default();
        store.anchor_vertex("corner_a", &vertex).unwrap();
        store.anchor_vertex("corner_b", &vertex).unwrap();
        let results = resolve_vertex_names(&store, &[vertex]);
        assert!(results
            .iter()
            .all(|r| matches!(r, NameResolution::Ambiguous { .. })));
    }

    #[test]
    fn anchor_key_name_mismatch_resolves_lost_by_name() {
        // Hand-edited store: map key and embedded anchor name disagree.
        let f = face("Face1", 1.0, [0.0, 0.0, 0.5], [0.0, 0.0, 1.0], 4);
        let mut store = TopologicalNameStore::default();
        store.anchor_face("support", &f).unwrap();
        store.anchors.get_mut("support").unwrap().name = "tampered".into();
        let results = resolve_topological_names(&store, std::slice::from_ref(&f));
        assert_eq!(results.len(), 1);
        match &results[0] {
            NameResolution::Lost { name, reason } => {
                assert_eq!(name, "support");
                assert!(reason.contains("tampered"), "{reason}");
            }
            other => panic!("expected Lost, got {other:?}"),
        }
    }

    #[test]
    fn topological_names_round_trip_in_document_json() {
        let (mut doc, _, _) = doc_with_box();
        let f = face("Face1", 1.0, [0.0, 0.0, 0.0], [0.0, 0.0, -1.0], 4);
        doc.topological_names.anchor_face("bottom", &f).unwrap();
        let back = CadDocument::load_json(&doc.save_json().unwrap()).unwrap();
        assert!(back.topological_names.anchors.contains_key("bottom"));
        assert_eq!(
            back.topological_names.anchors["bottom"].area_m2,
            doc.topological_names.anchors["bottom"].area_m2
        );
    }

    #[test]
    fn edge_and_vertex_anchor_apis_and_document_round_trip() {
        let (mut doc, _, _) = doc_with_box();
        let edge = crate::kernel::KernelEdge {
            kernel_id: 5,
            curve_type: "line".into(),
            length_m: 2.0,
            midpoint_m: [1.0, 0.0, 0.0],
            tangent: [1.0, 0.0, 0.0],
            face_ids: vec![1, 2],
        };
        doc.anchor_kernel_edge("bottom_edge", &edge, Some("feature-0001".into()))
            .unwrap();
        let vertex = TopologyVertex {
            rebuild_id: "V5".into(),
            position_m: [0.0, 0.0, 0.0],
            adjacent_edges: 3,
            adjacent_faces: 3,
            feature_id: Some("feature-0001".into()),
        };
        doc.anchor_topology_vertex("corner", &vertex).unwrap();

        // Names are unique across faces, edges and vertices.
        let f = face("Face1", 1.0, [0.0, 0.0, 0.0], [0.0, 0.0, -1.0], 4);
        assert!(doc
            .topological_names
            .anchor_face("bottom_edge", &f)
            .is_err());
        assert!(doc.topological_names.anchor_face("corner", &f).is_err());

        let json = doc.save_json().unwrap();
        let back = CadDocument::load_json(&json).unwrap();
        assert_eq!(back.topological_names.edge_anchors.len(), 1);
        assert_eq!(back.topological_names.vertex_anchors.len(), 1);
        let back_edge = &back.topological_names.edge_anchors["bottom_edge"];
        assert_eq!(back_edge.curve_type, "line");
        assert_eq!(back_edge.length_m, 2.0);
        assert_eq!(back_edge.adjacent_faces, 2);
        assert_eq!(back_edge.feature_id.as_deref(), Some("feature-0001"));
        assert_eq!(back_edge.generation, 0);
        assert_eq!(
            back.topological_names.vertex_anchors["corner"].position_m,
            [0.0, 0.0, 0.0]
        );
        // Additive fields keep the original face anchor map key name.
        assert!(json.contains("\"anchors\""), "{json}");
    }

    #[test]
    fn transform_moves_and_scales_evaluated_shape() {
        let (mut doc, part, _) = doc_with_box();
        doc.add_feature(
            &part,
            "Move",
            CadOperation::Transform {
                translate_m: [10.0, 0.0, 0.0],
                rotate_deg: [0.0, 0.0, 0.0],
                scale: 2.0,
            },
            vec![],
        )
        .unwrap();
        let shape = doc.recompute(&part).unwrap().shape.unwrap();
        let (min, max) = shape.bounds().unwrap();
        assert!((min[0] - 10.0).abs() < 1e-9);
        assert!((max[0] - 12.0).abs() < 1e-9);
        // volume scales by 2^3 = 8 -> 48
        assert!((shape.signed_volume_m3() - 48.0).abs() < 1e-6);
    }

    #[test]
    fn curved_wire_profiles_validate_round_trip_and_refuse_in_preview() {
        let mut doc = CadDocument::new("doc");
        let part = doc.add_part("Part1");
        let base = doc
            .add_feature(
                &part,
                "Base",
                CadOperation::ExtrudeWire {
                    segments: vec![WireSegment::Circle {
                        center: [0.02, 0.02],
                        radius_m: 0.02,
                    }],
                    depth_m: 0.01,
                    symmetric: false,
                    frame: PlaneFrame::identity(),
                },
                vec![],
            )
            .unwrap();
        doc.add_feature(
            &part,
            "Pocket",
            CadOperation::PocketWireAt {
                segments: vec![WireSegment::Circle {
                    center: [0.02, 0.02],
                    radius_m: 0.005,
                }],
                depth_m: 0.003,
                through_all: false,
            },
            vec![base.clone()],
        )
        .unwrap();

        // Operation metadata is explicit and design-only for the preview.
        assert_eq!(
            CadOperation::ExtrudeWire {
                segments: vec![],
                depth_m: 0.01,
                symmetric: false,
                frame: PlaneFrame::identity(),
            }
            .kind_name(),
            "extrude_wire"
        );
        assert_eq!(
            CadOperation::PocketWireAt {
                segments: vec![],
                depth_m: 0.003,
                through_all: false,
            }
            .kind_name(),
            "pocket_wire_at"
        );
        assert_eq!(
            CadOperation::ExtrudeWire {
                segments: vec![],
                depth_m: 0.01,
                symmetric: false,
                frame: PlaneFrame::identity(),
            }
            .support_level(),
            SupportLevel::DesignOnly
        );

        // JSON round-trip preserves segments, ids and hash.
        let json = doc.save_json().unwrap();
        let back = CadDocument::load_json(&json).unwrap();
        assert_eq!(back.document_hash(), doc.document_hash());

        // The pure-Rust preview evaluator refuses by name rather than faking arcs.
        match doc.recompute(&part).unwrap_err() {
            DocumentError::UnsupportedFeature {
                op, status, detail, ..
            } => {
                assert_eq!(op, "extrude_wire");
                assert_eq!(status, "design-only");
                assert!(detail.contains("exact geometry kernel"), "{detail}");
            }
            other => panic!("expected UnsupportedFeature, got {other:?}"),
        }
    }

    #[test]
    fn extrude_wire_frame_is_additive_and_identity_is_byte_compatible() {
        // Old JSON without a frame field loads as the identity XY frame.
        let old: CadOperation = serde_json::from_str(
            r#"{"kind":"extrude_wire","segments":[{"kind":"circle","center":[0.0,0.0],"radius_m":0.01}],"depth_m":0.02,"symmetric":false}"#,
        )
        .unwrap();
        match &old {
            CadOperation::ExtrudeWire { frame, .. } => assert!(frame.is_identity()),
            other => panic!("unexpected operation {other:?}"),
        }
        // An identity frame serializes without the field, byte-identical
        // to the pre-frame document format.
        assert_eq!(
            serde_json::to_string(&old).unwrap(),
            r#"{"kind":"extrude_wire","segments":[{"kind":"circle","center":[0.0,0.0],"radius_m":0.01}],"depth_m":0.02,"symmetric":false}"#
        );
        // A non-identity frame round-trips through JSON.
        let xz: CadOperation = serde_json::from_str(
            r#"{"kind":"extrude_wire","segments":[{"kind":"circle","center":[0.0,0.0],"radius_m":0.01}],"depth_m":0.02,"symmetric":true,"frame":{"origin_m":[0.0,0.0,0.0],"x_axis":[1.0,0.0,0.0],"y_axis":[0.0,0.0,1.0]}}"#,
        )
        .unwrap();
        match &xz {
            CadOperation::ExtrudeWire { frame, .. } => {
                assert_eq!(*frame, PlaneFrame::xz());
            }
            other => panic!("unexpected operation {other:?}"),
        }
        let back: CadOperation =
            serde_json::from_str(&serde_json::to_string(&xz).unwrap()).unwrap();
        assert_eq!(back, xz);
    }

    #[test]
    fn invalid_extrude_wire_frames_are_refused_without_mutating_the_document() {
        let circle = || {
            vec![WireSegment::Circle {
                center: [0.0, 0.0],
                radius_m: 0.01,
            }]
        };
        let mut non_unit = PlaneFrame::identity();
        non_unit.x_axis = [2.0, 0.0, 0.0];
        let mut non_orthogonal = PlaneFrame::identity();
        non_orthogonal.y_axis = [1.0, 0.0, 0.0];
        let mut nan_origin = PlaneFrame::identity();
        nan_origin.origin_m = [f64::NAN, 0.0, 0.0];
        for (frame, needle) in [
            (non_unit, "x_axis length"),
            (non_orthogonal, "not orthogonal"),
            (nan_origin, "finite"),
        ] {
            let mut doc = CadDocument::new("doc");
            let part = doc.add_part("Part1");
            let err = doc
                .add_feature(
                    &part,
                    "BadFrame",
                    CadOperation::ExtrudeWire {
                        segments: circle(),
                        depth_m: 0.01,
                        symmetric: false,
                        frame,
                    },
                    vec![],
                )
                .unwrap_err();
            match err {
                DocumentError::InvalidFeatureParameter { field, message, .. } => {
                    assert_eq!(field, "frame");
                    assert!(message.contains(needle), "{message} vs {needle}");
                }
                other => panic!("expected InvalidFeatureParameter, got {other:?}"),
            }
            assert!(doc.part(&part).unwrap().features.is_empty());
        }
    }

    #[test]
    fn malformed_wire_profiles_are_refused_by_the_document() {
        let mut doc = CadDocument::new("doc");
        let part = doc.add_part("Part1");
        let err = doc
            .add_feature(
                &part,
                "BadWire",
                CadOperation::ExtrudeWire {
                    segments: vec![
                        WireSegment::Line {
                            start: [0.0, 0.0],
                            end: [0.02, 0.0],
                        },
                        WireSegment::Line {
                            start: [0.02, 0.0],
                            end: [0.02, 0.02],
                        },
                    ],
                    depth_m: 0.01,
                    symmetric: false,
                    frame: PlaneFrame::identity(),
                },
                vec![],
            )
            .unwrap_err();
        match err {
            DocumentError::InvalidFeatureParameter {
                feature,
                field,
                message,
            } => {
                assert_eq!(feature, "feat-0002");
                assert_eq!(field, "segments");
                assert!(message.contains("not closed"), "{message}");
            }
            other => panic!("expected InvalidFeatureParameter, got {other:?}"),
        }
        assert!(doc.part(&part).unwrap().features.is_empty());
        // A through-all curved pocket needs no positive depth.
        let ok = doc.add_feature(
            &part,
            "ThroughPocket",
            CadOperation::PocketWireAt {
                segments: vec![WireSegment::Circle {
                    center: [0.0, 0.0],
                    radius_m: 0.005,
                }],
                depth_m: 0.0,
                through_all: true,
            },
            vec![],
        );
        assert!(ok.is_ok(), "{ok:?}");
    }

    #[test]
    fn recorded_recompute_clears_stale_and_edits_invalidate_downstream() {
        let (mut doc, part, base) = doc_with_box();
        let pat = doc
            .add_feature(
                &part,
                "Pattern",
                CadOperation::LinearPattern {
                    count: 2,
                    spacing_x_m: 4.0,
                },
                vec![base.clone()],
            )
            .unwrap();
        // Never evaluated: both stale, downstream of base is the pattern.
        assert_eq!(
            doc.feature_state(&part, &base).unwrap(),
            FeatureState::Stale
        );
        assert_eq!(
            doc.part(&part).unwrap().downstream_feature_ids(&base),
            Some(vec![pat.clone()])
        );
        let outcome = doc.recompute_recorded(&part).unwrap();
        assert!(outcome.failure.is_none());
        let first_hash = outcome.last_valid_body_hash.clone().unwrap();
        assert_eq!(
            doc.feature_state(&part, &base).unwrap(),
            FeatureState::Current
        );
        assert_eq!(
            doc.feature_state(&part, &pat).unwrap(),
            FeatureState::Current
        );

        // Editing the base invalidates it and everything downstream.
        doc.replace_feature_op(
            &part,
            &base,
            CadOperation::Box {
                width_m: 2.0,
                height_m: 2.0,
                depth_m: 3.0,
            },
        )
        .unwrap();
        assert_eq!(
            doc.feature_state(&part, &base).unwrap(),
            FeatureState::Stale
        );
        assert_eq!(doc.feature_state(&part, &pat).unwrap(), FeatureState::Stale);
        assert_eq!(doc.part(&part).unwrap().features[0].revision, 1);

        let outcome = doc.recompute_recorded(&part).unwrap();
        assert!(outcome.failure.is_none());
        assert_ne!(outcome.last_valid_body_hash.unwrap(), first_hash);
        assert_eq!(
            doc.feature_state(&part, &pat).unwrap(),
            FeatureState::Current
        );

        // Rename is not geometry: no staleness, no revision bump.
        doc.rename_feature(&part, &base, "BasePlate").unwrap();
        assert_eq!(
            doc.feature_state(&part, &base).unwrap(),
            FeatureState::Current
        );
        assert_eq!(doc.part(&part).unwrap().features[0].revision, 1);
        // An invalid replacement is refused without mutating or dirtying.
        assert!(doc
            .replace_feature_op(
                &part,
                &base,
                CadOperation::Box {
                    width_m: -1.0,
                    height_m: 2.0,
                    depth_m: 3.0,
                },
            )
            .is_err());
        assert_eq!(
            doc.feature_state(&part, &base).unwrap(),
            FeatureState::Current
        );
    }

    #[test]
    fn recorded_recompute_stops_at_first_failure_and_preserves_last_valid() {
        let (mut doc, part, base) = doc_with_box();
        let pat = doc
            .add_feature(
                &part,
                "Pattern",
                CadOperation::LinearPattern {
                    count: 2,
                    spacing_x_m: 4.0,
                },
                vec![base.clone()],
            )
            .unwrap();
        let ok = doc.recompute_recorded(&part).unwrap();
        let valid_hash = ok.last_valid_body_hash.clone().unwrap();

        // A design-only Boolean after the pattern, with a feature behind it.
        let cut = doc
            .add_feature(
                &part,
                "Cut",
                CadOperation::Boolean {
                    mode: "cut".into(),
                    tool_feature: base.clone(),
                },
                vec![pat.clone()],
            )
            .unwrap();
        let after = doc
            .add_feature(
                &part,
                "After",
                CadOperation::LinearPattern {
                    count: 2,
                    spacing_x_m: 9.0,
                },
                vec![cut.clone()],
            )
            .unwrap();

        let outcome = doc.recompute_recorded(&part).unwrap();
        let failure = outcome.failure.expect("boolean must stop recompute");
        assert_eq!(failure.feature_id, cut);
        assert!(
            failure.message.contains("design-only"),
            "{}",
            failure.message
        );
        // Partial body is the body before the failed feature; the
        // preserved last-valid hash is untouched.
        assert_eq!(
            outcome.report.body_hash.as_deref(),
            Some(valid_hash.as_str())
        );
        assert_eq!(
            outcome.last_valid_body_hash.as_deref(),
            Some(valid_hash.as_str())
        );
        assert_eq!(
            doc.last_valid_report(&part).unwrap().body_hash.as_deref(),
            Some(valid_hash.as_str())
        );
        let status_of = |id: &str| {
            outcome
                .report
                .statuses
                .iter()
                .find(|s| s.feature_id == id)
                .unwrap()
                .status
                .clone()
        };
        assert_eq!(status_of(&base), "evaluated");
        assert_eq!(status_of(&cut), "failed");
        assert_eq!(status_of(&after), "stale");
        assert_eq!(
            doc.feature_state(&part, &base).unwrap(),
            FeatureState::Current
        );
        assert_eq!(
            doc.feature_state(&part, &cut).unwrap(),
            FeatureState::Failed
        );
        assert_eq!(
            doc.feature_state(&part, &after).unwrap(),
            FeatureState::Stale
        );
        assert!(doc.part(&part).unwrap().features[2]
            .last_error
            .as_deref()
            .unwrap()
            .contains("exact geometry kernel"));
        // The pure recompute keeps its error contract.
        assert!(matches!(
            doc.recompute(&part),
            Err(DocumentError::UnsupportedFeature { .. })
        ));
        // Freshness persists across save/reopen.
        let reloaded = CadDocument::load_json(&doc.save_json().unwrap()).unwrap();
        assert_eq!(
            reloaded.feature_state(&part, &cut).unwrap(),
            FeatureState::Failed
        );
        assert_eq!(
            reloaded.feature_state(&part, &after).unwrap(),
            FeatureState::Stale
        );
    }

    #[test]
    fn delete_refuses_boolean_tool_users_and_rollback_shifts_with_removal() {
        let (mut doc, part, base) = doc_with_box();
        let tool = doc
            .add_feature(
                &part,
                "Tool",
                CadOperation::Cylinder {
                    radius_m: 0.2,
                    height_m: 1.0,
                },
                vec![],
            )
            .unwrap();
        // No declared dependency on the tool: only the Boolean names it.
        let cut = doc
            .add_feature(
                &part,
                "Cut",
                CadOperation::Boolean {
                    mode: "cut".into(),
                    tool_feature: tool.clone(),
                },
                vec![base.clone()],
            )
            .unwrap();
        let err = doc.remove_feature(&part, &tool).unwrap_err();
        assert!(
            matches!(&err, DocumentError::FeatureHasDependents { dependents, .. } if dependents == &vec![cut.clone()]),
            "{err}"
        );
        assert_eq!(doc.part(&part).unwrap().features.len(), 3);

        // Rollback is an active-feature count: removing a feature before
        // the rollback point shifts it down wherever it sits.
        let (mut doc, part, base) = doc_with_box();
        for name in ["Second", "Third"] {
            doc.add_feature(
                &part,
                name,
                CadOperation::LinearPattern {
                    count: 2,
                    spacing_x_m: 4.0,
                },
                vec![],
            )
            .unwrap();
        }
        doc.set_rollback(&part, Some(2)).unwrap();
        doc.remove_feature(&part, &base).unwrap();
        assert_eq!(doc.part(&part).unwrap().rollback_index, Some(1));
        // Successors of the removed feature are stale.
        assert!(doc.part(&part).unwrap().features.iter().all(|f| f.stale));
    }

    #[test]
    fn refused_edits_do_not_pollute_undo_and_pre_section8_json_loads_current() {
        let (mut doc, part, base) = doc_with_box();
        doc.rename_feature(&part, &base, "Renamed").unwrap();
        assert!(doc.rename_feature(&part, "feat-9999", "Nope").is_err());
        assert!(doc.rename_feature(&part, &base, "  ").is_err());
        assert!(doc.set_suppressed(&part, "feat-9999", true).is_err());
        // One undo reaches the rename, not a snapshot of a refused edit.
        doc.undo().unwrap();
        assert_eq!(doc.part(&part).unwrap().features[0].name, "Base");

        // A pre-§8 document (no freshness/link fields) loads as current
        // with revision 0, and re-saving it does not invent the fields
        // for untouched features beyond the recorded stale flag.
        let mut value: serde_json::Value = serde_json::from_str(&doc.save_json().unwrap()).unwrap();
        let feature = &mut value["parts"][0]["features"][0];
        for key in ["revision", "stale", "last_error", "source_sketch_id"] {
            feature.as_object_mut().unwrap().remove(key);
        }
        let loaded = CadDocument::load_json(&value.to_string()).unwrap();
        assert_eq!(
            loaded.feature_state(&part, &base).unwrap(),
            FeatureState::Current
        );
        assert_eq!(loaded.part(&part).unwrap().features[0].revision, 0);
    }
}
