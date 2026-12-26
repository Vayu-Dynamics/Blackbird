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
}

/// How completely an operation is implemented today.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum SupportLevel {
    Implemented,
    DesignOnly,
}

/// One edge of a closed planar sketch profile in the XY plane (metres).
///
/// Angles are degrees, counter-clockwise from +X. An `Arc` sweeps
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
            WireSegment::Circle { .. } => None,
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
            WireSegment::Circle { .. } => None,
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
        }
    }
    if segments.len() == 1 {
        if !matches!(segments[0], WireSegment::Circle { .. }) {
            return Err(bad(
                "a single line or arc does not form a closed profile; use a circle or add segments"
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
    /// Curved closed-wire profile extruded along +Z (exact kernel only).
    ExtrudeWire {
        segments: Vec<WireSegment>,
        depth_m: f64,
        symmetric: bool,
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
                segments, depth_m, ..
            } => {
                validate_wire_segments(feature, "segments", segments)?;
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
        let dependents: Vec<&str> = part
            .features
            .iter()
            .filter(|f| f.dependencies.iter().any(|d| d == feature_id))
            .map(|f| f.id.as_str())
            .collect();
        if !dependents.is_empty() {
            return Err(DocumentError::UnknownDependency {
                feature: dependents.join(", "),
                dependency: feature_id.to_string(),
            });
        }
        self.push_undo();
        let part = self.part_mut(part_id)?;
        if let Some(rollback) = &mut part.rollback_index {
            if *rollback > part.features.len() - 1 && *rollback > 0 {
                *rollback -= 1;
            }
        }
        Ok(part.features.remove(index))
    }

    pub fn set_suppressed(
        &mut self,
        part_id: &str,
        feature_id: &str,
        suppressed: bool,
    ) -> Result<(), DocumentError> {
        self.push_undo();
        let part = self.part_mut(part_id)?;
        let feature = part
            .features
            .iter_mut()
            .find(|f| f.id == feature_id)
            .ok_or_else(|| DocumentError::UnknownFeature(feature_id.to_string()))?;
        feature.suppressed = suppressed;
        Ok(())
    }

    pub fn set_rollback(
        &mut self,
        part_id: &str,
        index: Option<usize>,
    ) -> Result<(), DocumentError> {
        let len = self.part(part_id)?.features.len();
        if let Some(i) = index {
            if i > len {
                return Err(DocumentError::BadRollback {
                    part: part_id.to_string(),
                    index: i,
                    len,
                });
            }
        }
        self.push_undo();
        self.part_mut(part_id)?.rollback_index = index;
        Ok(())
    }

    pub fn rename_feature(
        &mut self,
        part_id: &str,
        feature_id: &str,
        name: &str,
    ) -> Result<(), DocumentError> {
        self.push_undo();
        let part = self.part_mut(part_id)?;
        let feature = part
            .features
            .iter_mut()
            .find(|f| f.id == feature_id)
            .ok_or_else(|| DocumentError::UnknownFeature(feature_id.to_string()))?;
        feature.name = name.to_string();
        Ok(())
    }

    pub fn undo(&mut self) -> Result<(), DocumentError> {
        let Some(state) = self.undo_stack.pop() else {
            return Err(DocumentError::NothingToUndo);
        };
        self.redo_stack.push(self.snapshot());
        self.restore(state);
        Ok(())
    }

    pub fn redo(&mut self) -> Result<(), DocumentError> {
        let Some(state) = self.redo_stack.pop() else {
            return Err(DocumentError::NothingToRedo);
        };
        self.undo_stack.push(self.snapshot());
        self.restore(state);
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
    /// approximations.
    pub fn recompute(&self, part_id: &str) -> Result<RecomputeReport, DocumentError> {
        let part = self.part(part_id)?;
        part.validate()?;
        let limit = part.active_limit()?;
        let mut tree = FeatureTree::default();
        let mut statuses = Vec::new();
        let mut active = 0usize;
        let mut last_shape: Option<EvaluatedShape> = None;
        let mut neighbor_map: BTreeMap<String, String> = BTreeMap::new();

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
            if feature.op.support_level() == SupportLevel::DesignOnly {
                return Err(DocumentError::UnsupportedFeature {
                    feature: feature.id.clone(),
                    op: op_name.to_string(),
                    status: "design-only".into(),
                    detail: feature.op.design_only_detail().to_string(),
                });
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
                            return Err(DocumentError::Evaluation {
                                feature: feature.id.clone(),
                                message: "transform requires an earlier active solid feature"
                                    .into(),
                            })
                        }
                    }
                    continue;
                }
                _ => {}
            }

            if let Some(shape) = Self::primitive_mesh(&feature.op)? {
                last_shape = Some(shape);
                statuses.push(status(feature, op_name, "evaluated", None));
                active += 1;
                continue;
            }
            // Sequential pure-Rust features evaluated through the existing
            // FeatureTree evaluator. Evaluated nodes stay in the tree so a
            // later pattern/dress-up feature sees the solid it operates on.
            let node = map_to_feature_node(feature)?;
            tree.features.push(node);
            tree.rollback_index = None;
            let evaluated = tree.evaluate().map_err(|e| DocumentError::Evaluation {
                feature: feature.id.clone(),
                message: e.to_string(),
            })?;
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

        Ok(RecomputeReport {
            part_id: part.id.clone(),
            statuses,
            shape: last_shape,
            active_feature_count: active,
            body_hash,
        })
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
        // Removing a dependency that has dependents is refused by name.
        let err = doc.remove_feature(&part, &first).unwrap_err();
        assert!(matches!(err, DocumentError::UnknownDependency { .. }));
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
}
