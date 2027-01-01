// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Versioned JSON protocol between Blackbird and an external geometry kernel
//! worker (`bb-geom/1`).
//!
//! One request object describes one operation. Paths are absolute local paths
//! chosen by the Rust caller inside a per-request temp directory; the worker
//! only reads those paths and writes the requested outputs plus one response
//! object. Unknown fields are refused by name.

use serde::{Deserialize, Serialize};

use super::error::KernelError;

pub use crate::plane_frame::PlaneFrame;

pub const PROTOCOL_ID: &str = "bb-geom/1";
pub const DEFAULT_TIMEOUT_MS: u64 = 120_000;
pub const MIN_TIMEOUT_MS: u64 = 1;
pub const MAX_TIMEOUT_MS: u64 = 3_600_000;
pub const DEFAULT_MAX_OUTPUT_BYTES: u64 = 512 * 1024 * 1024;

fn default_timeout_ms() -> u64 {
    DEFAULT_TIMEOUT_MS
}

fn default_max_output_bytes() -> u64 {
    DEFAULT_MAX_OUTPUT_BYTES
}

/// Caps and timeouts for one request.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct RequestLimits {
    #[serde(default = "default_timeout_ms")]
    pub timeout_ms: u64,
    #[serde(default = "default_max_output_bytes")]
    pub max_output_bytes: u64,
}

impl Default for RequestLimits {
    fn default() -> Self {
        Self {
            timeout_ms: DEFAULT_TIMEOUT_MS,
            max_output_bytes: DEFAULT_MAX_OUTPUT_BYTES,
        }
    }
}

impl RequestLimits {
    fn validate(&self) -> Result<(), KernelError> {
        if !(MIN_TIMEOUT_MS..=MAX_TIMEOUT_MS).contains(&self.timeout_ms) {
            return Err(KernelError::InvalidRequest {
                field: "limits.timeout_ms".into(),
                message: format!(
                    "must be in {MIN_TIMEOUT_MS}..={MAX_TIMEOUT_MS} ms, got {}",
                    self.timeout_ms
                ),
            });
        }
        if self.max_output_bytes == 0 {
            return Err(KernelError::InvalidRequest {
                field: "limits.max_output_bytes".into(),
                message: "must be greater than zero".into(),
            });
        }
        Ok(())
    }
}

/// Where the worker writes its outputs. A request that produces a STEP or STL
/// must name the path; nothing is guessed from the working directory.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Default)]
#[serde(deny_unknown_fields)]
pub struct OutputSpec {
    #[serde(default)]
    pub step_path: Option<String>,
    #[serde(default)]
    pub stl_path: Option<String>,
}

/// Tessellation resolution in SI units (metres, radians).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct TessellationOptions {
    pub linear_deflection_m: f64,
    pub angular_deflection_rad: f64,
}

impl Default for TessellationOptions {
    fn default() -> Self {
        Self {
            linear_deflection_m: 0.001,
            angular_deflection_rad: 0.25,
        }
    }
}

impl TessellationOptions {
    fn validate(&self) -> Result<(), KernelError> {
        if !self.linear_deflection_m.is_finite() || self.linear_deflection_m <= 0.0 {
            return Err(KernelError::InvalidRequest {
                field: "tessellation.linear_deflection_m".into(),
                message: "must be finite and positive".into(),
            });
        }
        if !self.angular_deflection_rad.is_finite() || self.angular_deflection_rad <= 0.0 {
            return Err(KernelError::InvalidRequest {
                field: "tessellation.angular_deflection_rad".into(),
                message: "must be finite and positive".into(),
            });
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum BooleanOp {
    Union,
    Cut,
    Intersect,
}

impl BooleanOp {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Union => "union",
            Self::Cut => "cut",
            Self::Intersect => "intersect",
        }
    }
}

/// One edge of a closed planar sketch profile in local sketch-plane
/// coordinates (metres); the operation's [`PlaneFrame`] places it in world
/// space (identity XY for a plain XY sketch).
///
/// Angles are degrees, counter-clockwise from the local +X axis. An `Arc` sweeps
/// counter-clockwise from `start_deg` to `end_deg` with a positive sweep
/// strictly below 360 degrees; a full turn is a `Circle`. A `Circle` must be
/// the only segment in its wire (it is already closed).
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

/// One kernel operation. The tag `op` is reserved for the operation name; the
/// boolean mode lives in `mode` so the JSON has no duplicate keys.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "op", rename_all = "snake_case", deny_unknown_fields)]
pub enum GeometryOperation {
    Capabilities,
    Health,
    MakeBox {
        width_m: f64,
        height_m: f64,
        depth_m: f64,
    },
    MakeCylinder {
        radius_m: f64,
        height_m: f64,
    },
    Boolean {
        mode: BooleanOp,
        base_step: String,
        tool_step: String,
    },
    Fillet {
        input_step: String,
        radius_m: f64,
        #[serde(default)]
        edge_ids: Option<Vec<usize>>,
    },
    Chamfer {
        input_step: String,
        distance_m: f64,
        #[serde(default)]
        edge_ids: Option<Vec<usize>>,
    },
    Shell {
        input_step: String,
        thickness_m: f64,
        #[serde(default)]
        opening_face_ids: Option<Vec<usize>>,
    },
    /// Sketch profile (closed polygon in the XY plane, metres) extruded along +Z.
    ExtrudeProfile {
        profile_xy_m: Vec<[f64; 2]>,
        depth_m: f64,
        #[serde(default)]
        symmetric: bool,
    },
    /// Curved sketch profile (a closed wire of lines/arcs or a single circle
    /// in local sketch-plane coordinates, metres) extruded along the frame
    /// normal `x_axis x y_axis`. `frame` is a snapshot of the sketch plane;
    /// the identity XY frame (extrusion along +Z) is the serde default and
    /// is skipped when serializing, so existing requests stay byte-identical.
    ExtrudeWire {
        segments: Vec<WireSegment>,
        depth_m: f64,
        #[serde(default)]
        symmetric: bool,
        #[serde(default, skip_serializing_if = "PlaneFrame::is_identity")]
        frame: PlaneFrame,
    },
    /// Subtractive curved-profile pocket cut downward from the base solid's top
    /// (maximum Z) face.
    PocketWire {
        base_step: String,
        segments: Vec<WireSegment>,
        depth_m: f64,
        #[serde(default)]
        through_all: bool,
    },
    /// Subtractive pocket: the profile is placed on the XY plane at the base
    /// solid's top (maximum Z) and cut downward. `through_all` ignores depth
    /// and cuts through the whole solid.
    Pocket {
        base_step: String,
        profile_xy_m: Vec<[f64; 2]>,
        depth_m: f64,
        #[serde(default)]
        through_all: bool,
    },
    /// Cylindrical hole cut from the top face of the base solid.
    Hole {
        base_step: String,
        center_xy_m: [f64; 2],
        diameter_m: f64,
        depth_m: f64,
        #[serde(default)]
        through_all: bool,
    },
    TransformSolid {
        input_step: String,
        translate_m: [f64; 3],
        rotate_deg: [f64; 3],
        scale: f64,
    },
    MirrorSolid {
        input_step: String,
        /// One of `xy`, `xz`, `yz` (plane through the origin).
        plane: String,
    },
    LinearPatternSolid {
        input_step: String,
        count: usize,
        spacing_m: [f64; 3],
    },
    RevolveProfile {
        profile_xy_m: Vec<[f64; 2]>,
        axis_origin_m: [f64; 3],
        axis_dir: [f64; 3],
        angle_deg: f64,
    },
    SweepProfile {
        profile_xy_m: Vec<[f64; 2]>,
        spine_points_m: Vec<[f64; 3]>,
    },
    LoftProfiles {
        profiles: Vec<Vec<[f64; 3]>>,
        #[serde(default = "default_true")]
        ruled: bool,
    },
    DraftSolid {
        input_step: String,
        angle_deg: f64,
        neutral_origin_m: [f64; 3],
        neutral_normal: [f64; 3],
        pull_dir: [f64; 3],
        #[serde(default)]
        face_ids: Option<Vec<usize>>,
    },
    Tessellate {
        input_step: String,
    },
    Measure {
        input_step: String,
    },
}

fn default_true() -> bool {
    true
}

impl GeometryOperation {
    pub fn name(&self) -> &'static str {
        match self {
            Self::Capabilities => "capabilities",
            Self::Health => "health",
            Self::MakeBox { .. } => "make_box",
            Self::MakeCylinder { .. } => "make_cylinder",
            Self::Boolean { .. } => "boolean",
            Self::Fillet { .. } => "fillet",
            Self::Chamfer { .. } => "chamfer",
            Self::Shell { .. } => "shell",
            Self::ExtrudeProfile { .. } => "extrude_profile",
            Self::ExtrudeWire { .. } => "extrude_wire",
            Self::PocketWire { .. } => "pocket_wire",
            Self::Pocket { .. } => "pocket",
            Self::Hole { .. } => "hole",
            Self::TransformSolid { .. } => "transform_solid",
            Self::MirrorSolid { .. } => "mirror_solid",
            Self::LinearPatternSolid { .. } => "linear_pattern_solid",
            Self::RevolveProfile { .. } => "revolve_profile",
            Self::SweepProfile { .. } => "sweep_profile",
            Self::LoftProfiles { .. } => "loft_profiles",
            Self::DraftSolid { .. } => "draft_solid",
            Self::Tessellate { .. } => "tessellate",
            Self::Measure { .. } => "measure",
        }
    }

    /// Whether a successful response must carry a STEP output file.
    pub fn requires_step_output(&self) -> bool {
        matches!(
            self,
            Self::MakeBox { .. }
                | Self::MakeCylinder { .. }
                | Self::Boolean { .. }
                | Self::Fillet { .. }
                | Self::Chamfer { .. }
                | Self::Shell { .. }
                | Self::ExtrudeProfile { .. }
                | Self::ExtrudeWire { .. }
                | Self::PocketWire { .. }
                | Self::Pocket { .. }
                | Self::Hole { .. }
                | Self::TransformSolid { .. }
                | Self::MirrorSolid { .. }
                | Self::LinearPatternSolid { .. }
                | Self::RevolveProfile { .. }
                | Self::SweepProfile { .. }
                | Self::LoftProfiles { .. }
                | Self::DraftSolid { .. }
        )
    }

    /// Whether a successful response must carry an STL tessellation.
    pub fn requires_stl_output(&self) -> bool {
        matches!(self, Self::Tessellate { .. })
    }

    fn validate(&self, output: &OutputSpec) -> Result<(), KernelError> {
        fn positive(field: &str, value: f64) -> Result<(), KernelError> {
            if !value.is_finite() || value <= 0.0 {
                return Err(KernelError::InvalidRequest {
                    field: field.into(),
                    message: format!("must be finite and positive, got {value}"),
                });
            }
            Ok(())
        }
        fn non_empty(field: &str, value: &str) -> Result<(), KernelError> {
            if value.trim().is_empty() {
                return Err(KernelError::InvalidRequest {
                    field: field.into(),
                    message: "must be a non-empty path".into(),
                });
            }
            Ok(())
        }
        match self {
            Self::Capabilities | Self::Health => Ok(()),
            Self::MakeBox {
                width_m,
                height_m,
                depth_m,
            } => {
                positive("operation.width_m", *width_m)?;
                positive("operation.height_m", *height_m)?;
                positive("operation.depth_m", *depth_m)?;
                require_step_output(output)
            }
            Self::MakeCylinder { radius_m, height_m } => {
                positive("operation.radius_m", *radius_m)?;
                positive("operation.height_m", *height_m)?;
                require_step_output(output)
            }
            Self::Boolean {
                base_step,
                tool_step,
                ..
            } => {
                non_empty("operation.base_step", base_step)?;
                non_empty("operation.tool_step", tool_step)?;
                require_step_output(output)
            }
            Self::Fillet {
                input_step,
                radius_m,
                ..
            } => {
                non_empty("operation.input_step", input_step)?;
                positive("operation.radius_m", *radius_m)?;
                require_step_output(output)
            }
            Self::Chamfer {
                input_step,
                distance_m,
                ..
            } => {
                non_empty("operation.input_step", input_step)?;
                positive("operation.distance_m", *distance_m)?;
                require_step_output(output)
            }
            Self::Shell {
                input_step,
                thickness_m,
                ..
            } => {
                non_empty("operation.input_step", input_step)?;
                positive("operation.thickness_m", *thickness_m)?;
                require_step_output(output)
            }
            Self::ExtrudeProfile {
                profile_xy_m,
                depth_m,
                ..
            } => {
                validate_profile_xy(profile_xy_m)?;
                positive("operation.depth_m", *depth_m)?;
                require_step_output(output)
            }
            Self::ExtrudeWire {
                segments,
                depth_m,
                frame,
                ..
            } => {
                validate_wire_segments("operation.segments", segments)?;
                frame
                    .validate()
                    .map_err(|message| KernelError::InvalidRequest {
                        field: "operation.frame".into(),
                        message,
                    })?;
                positive("operation.depth_m", *depth_m)?;
                require_step_output(output)
            }
            Self::PocketWire {
                base_step,
                segments,
                depth_m,
                through_all,
            } => {
                non_empty("operation.base_step", base_step)?;
                validate_wire_segments("operation.segments", segments)?;
                if !*through_all {
                    positive("operation.depth_m", *depth_m)?;
                }
                require_step_output(output)
            }
            Self::Pocket {
                base_step,
                profile_xy_m,
                depth_m,
                through_all,
            } => {
                non_empty("operation.base_step", base_step)?;
                validate_profile_xy(profile_xy_m)?;
                if !*through_all {
                    positive("operation.depth_m", *depth_m)?;
                }
                require_step_output(output)
            }
            Self::Hole {
                base_step,
                center_xy_m,
                diameter_m,
                depth_m,
                through_all,
            } => {
                non_empty("operation.base_step", base_step)?;
                if center_xy_m.iter().any(|v| !v.is_finite()) {
                    return Err(KernelError::InvalidRequest {
                        field: "operation.center_xy_m".into(),
                        message: "must be finite".into(),
                    });
                }
                positive("operation.diameter_m", *diameter_m)?;
                if !*through_all {
                    positive("operation.depth_m", *depth_m)?;
                }
                require_step_output(output)
            }
            Self::TransformSolid {
                input_step,
                translate_m,
                rotate_deg,
                scale,
            } => {
                non_empty("operation.input_step", input_step)?;
                if translate_m
                    .iter()
                    .chain(rotate_deg.iter())
                    .any(|v| !v.is_finite())
                {
                    return Err(KernelError::InvalidRequest {
                        field: "operation.translate_m/rotate_deg".into(),
                        message: "must be finite".into(),
                    });
                }
                if !scale.is_finite() || *scale == 0.0 {
                    return Err(KernelError::InvalidRequest {
                        field: "operation.scale".into(),
                        message: format!("must be finite and non-zero, got {scale}"),
                    });
                }
                require_step_output(output)
            }
            Self::MirrorSolid { input_step, plane } => {
                non_empty("operation.input_step", input_step)?;
                if !matches!(plane.as_str(), "xy" | "xz" | "yz") {
                    return Err(KernelError::InvalidRequest {
                        field: "operation.plane".into(),
                        message: format!("must be xy, xz or yz, got '{plane}'"),
                    });
                }
                require_step_output(output)
            }
            Self::LinearPatternSolid {
                input_step,
                count,
                spacing_m,
            } => {
                non_empty("operation.input_step", input_step)?;
                if *count < 2 || *count > 64 {
                    return Err(KernelError::InvalidRequest {
                        field: "operation.count".into(),
                        message: format!("must be in 2..=64, got {count}"),
                    });
                }
                if spacing_m.iter().any(|v| !v.is_finite()) {
                    return Err(KernelError::InvalidRequest {
                        field: "operation.spacing_m".into(),
                        message: "must be finite".into(),
                    });
                }
                require_step_output(output)
            }
            Self::RevolveProfile {
                profile_xy_m,
                axis_origin_m,
                axis_dir,
                angle_deg,
            } => {
                validate_profile_xy(profile_xy_m)?;
                let len2: f64 = axis_dir.iter().map(|v| v * v).sum();
                if axis_origin_m.iter().any(|v| !v.is_finite())
                    || axis_dir.iter().any(|v| !v.is_finite())
                    || len2 <= 0.0
                {
                    return Err(KernelError::InvalidRequest {
                        field: "operation.axis_dir".into(),
                        message: "axis_origin_m and axis_dir must be finite with non-zero axis_dir".into(),
                    });
                }
                if !angle_deg.is_finite() || *angle_deg <= 0.0 || *angle_deg > 360.0 {
                    return Err(KernelError::InvalidRequest {
                        field: "operation.angle_deg".into(),
                        message: format!("must be in (0, 360], got {angle_deg}"),
                    });
                }
                require_step_output(output)
            }
            Self::SweepProfile {
                profile_xy_m,
                spine_points_m,
            } => {
                validate_profile_xy(profile_xy_m)?;
                if spine_points_m.len() < 2
                    || spine_points_m.iter().flatten().any(|v| !v.is_finite())
                {
                    return Err(KernelError::InvalidRequest {
                        field: "operation.spine_points_m".into(),
                        message: "need at least 2 finite 3D spine points".into(),
                    });
                }
                require_step_output(output)
            }
            Self::LoftProfiles { profiles, .. } => {
                if profiles.len() < 2 {
                    return Err(KernelError::InvalidRequest {
                        field: "operation.profiles".into(),
                        message: "loft requires at least 2 closed profiles".into(),
                    });
                }
                for (pi, prof) in profiles.iter().enumerate() {
                    if prof.len() < 3 || prof.iter().flatten().any(|v| !v.is_finite()) {
                        return Err(KernelError::InvalidRequest {
                            field: "operation.profiles".into(),
                            message: format!("profile {pi} needs at least 3 finite 3D points"),
                        });
                    }
                }
                require_step_output(output)
            }
            Self::DraftSolid {
                input_step,
                angle_deg,
                neutral_origin_m,
                neutral_normal,
                pull_dir,
                ..
            } => {
                non_empty("operation.input_step", input_step)?;
                if !angle_deg.is_finite() || angle_deg.abs() == 0.0 || angle_deg.abs() >= 89.0 {
                    return Err(KernelError::InvalidRequest {
                        field: "operation.angle_deg".into(),
                        message: format!("must satisfy 0 < |angle_deg| < 89, got {angle_deg}"),
                    });
                }
                let n2: f64 = neutral_normal.iter().map(|v| v * v).sum();
                let p2: f64 = pull_dir.iter().map(|v| v * v).sum();
                if neutral_origin_m.iter().any(|v| !v.is_finite())
                    || neutral_normal.iter().any(|v| !v.is_finite())
                    || pull_dir.iter().any(|v| !v.is_finite())
                    || n2 <= 0.0
                    || p2 <= 0.0
                {
                    return Err(KernelError::InvalidRequest {
                        field: "operation.neutral_normal".into(),
                        message: "neutral/pull vectors must be finite and non-zero".into(),
                    });
                }
                require_step_output(output)
            }
            Self::Tessellate { input_step } => {
                non_empty("operation.input_step", input_step)?;
                match &output.stl_path {
                    Some(path) if !path.trim().is_empty() => Ok(()),
                    _ => Err(KernelError::InvalidRequest {
                        field: "output.stl_path".into(),
                        message: "tessellate requires a non-empty output.stl_path".into(),
                    }),
                }
            }
            Self::Measure { input_step } => non_empty("operation.input_step", input_step),
        }
    }
}

fn validate_profile_xy(profile: &[[f64; 2]]) -> Result<(), KernelError> {
    if profile.len() < 3 {
        return Err(KernelError::InvalidRequest {
            field: "operation.profile_xy_m".into(),
            message: format!(
                "a closed profile needs at least 3 points, got {}",
                profile.len()
            ),
        });
    }
    if profile.iter().flatten().any(|v| !v.is_finite()) {
        return Err(KernelError::InvalidRequest {
            field: "operation.profile_xy_m".into(),
            message: "profile coordinates must be finite".into(),
        });
    }
    Ok(())
}

/// Maximum segment count in one curved sketch profile wire.
pub const MAX_WIRE_SEGMENTS: usize = 256;

fn wire_error(field: &str, message: impl Into<String>) -> KernelError {
    KernelError::InvalidRequest {
        field: field.into(),
        message: message.into(),
    }
}

fn wire_segment_start(segment: &WireSegment) -> Option<[f64; 2]> {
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
}

fn wire_segment_end(segment: &WireSegment) -> Option<[f64; 2]> {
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
}

/// Validates a closed wire profile: finite positive radii, non-degenerate arc
/// sweeps, a lone full circle, and a closed loop (each segment's start meets
/// the previous segment's end within [`WIRE_CLOSURE_TOL_M`]).
#[allow(clippy::needless_range_loop)]
pub fn validate_wire_segments(field: &str, segments: &[WireSegment]) -> Result<(), KernelError> {
    const WIRE_CLOSURE_TOL_M: f64 = 1e-6;
    if segments.is_empty() {
        return Err(wire_error(
            field,
            "a closed profile needs at least one segment",
        ));
    }
    if segments.len() > MAX_WIRE_SEGMENTS {
        return Err(wire_error(
            field,
            format!(
                "profile has {} segments, above the limit of {MAX_WIRE_SEGMENTS}",
                segments.len()
            ),
        ));
    }
    for (i, segment) in segments.iter().enumerate() {
        match segment {
            WireSegment::Line { start, end } => {
                if start.iter().chain(end.iter()).any(|v| !v.is_finite()) {
                    return Err(wire_error(
                        field,
                        format!("segment {i} has a non-finite point"),
                    ));
                }
                let dx = end[0] - start[0];
                let dy = end[1] - start[1];
                if (dx * dx + dy * dy).sqrt() <= 1e-12 {
                    return Err(wire_error(
                        field,
                        format!("segment {i} is a zero-length line"),
                    ));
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
                    return Err(wire_error(
                        field,
                        format!("segment {i} has a non-finite value"),
                    ));
                }
                if *radius_m <= 0.0 {
                    return Err(wire_error(
                        field,
                        format!("segment {i} radius_m must be finite and positive, got {radius_m}"),
                    ));
                }
                let sweep = (end_deg - start_deg).rem_euclid(360.0);
                if sweep <= 1e-9 || sweep >= 360.0 - 1e-9 {
                    return Err(wire_error(
                        field,
                        format!(
                            "segment {i} arc sweep must be strictly between 0 and 360 degrees; use a circle for a full turn"
                        ),
                    ));
                }
            }
            WireSegment::Circle { center, radius_m } => {
                if center.iter().any(|v| !v.is_finite()) || !radius_m.is_finite() {
                    return Err(wire_error(
                        field,
                        format!("segment {i} has a non-finite value"),
                    ));
                }
                if *radius_m <= 0.0 {
                    return Err(wire_error(
                        field,
                        format!("segment {i} radius_m must be finite and positive, got {radius_m}"),
                    ));
                }
                if segments.len() != 1 {
                    return Err(wire_error(
                        field,
                        format!(
                            "segment {i} is a full circle and must be the only segment in its wire"
                        ),
                    ));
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
                    return Err(wire_error(field, format!("segment {i} ellipse has a non-finite value")));
                }
                if *major_radius_m <= 0.0 || *minor_radius_m <= 0.0 || *major_radius_m < *minor_radius_m {
                    return Err(wire_error(
                        field,
                        format!("segment {i} ellipse requires major_radius_m >= minor_radius_m > 0"),
                    ));
                }
                if segments.len() != 1 {
                    return Err(wire_error(field, format!("segment {i} full ellipse must be lone segment")));
                }
            }
            WireSegment::Spline { points, closed } => {
                if points.len() < if *closed { 3 } else { 2 }
                    || points.iter().flatten().any(|v| !v.is_finite())
                {
                    return Err(wire_error(field, format!("segment {i} spline has invalid points")));
                }
                if *closed && segments.len() != 1 {
                    return Err(wire_error(field, format!("segment {i} closed spline must be lone segment")));
                }
            }
        }
    }
    if segments.len() == 1 {
        // A lone arc or line is not a closed loop.
        let is_self_closed = matches!(
            segments[0],
            WireSegment::Circle { .. }
                | WireSegment::Ellipse { .. }
                | WireSegment::Spline { closed: true, .. }
        );
        if !is_self_closed {
            return Err(wire_error(
                field,
                "a single line or arc does not form a closed profile; use a circle/ellipse/closed spline or add segments",
            ));
        }
        return Ok(());
    }
    for i in 0..segments.len() {
        let next = (i + 1) % segments.len();
        let end = wire_segment_end(&segments[i]).expect("only circles have no endpoints");
        let start = wire_segment_start(&segments[next]).expect("only circles have no endpoints");
        let gap = ((end[0] - start[0]).powi(2) + (end[1] - start[1]).powi(2)).sqrt();
        if gap > WIRE_CLOSURE_TOL_M {
            return Err(wire_error(
                field,
                format!(
                    "profile is not closed: segment {i} ends at ({:.6}, {:.6}) but segment {next} starts at ({:.6}, {:.6}) (gap {gap:.3e} m)",
                    end[0], end[1], start[0], start[1]
                ),
            ));
        }
    }
    Ok(())
}

fn require_step_output(output: &OutputSpec) -> Result<(), KernelError> {
    match &output.step_path {
        Some(path) if !path.trim().is_empty() => Ok(()),
        _ => Err(KernelError::InvalidRequest {
            field: "output.step_path".into(),
            message: "operation requires a non-empty output.step_path".into(),
        }),
    }
}

/// One kernel request. `protocol` must equal [`PROTOCOL_ID`].
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct GeometryRequest {
    pub protocol: String,
    pub request_id: String,
    pub operation: GeometryOperation,
    #[serde(default)]
    pub output: OutputSpec,
    #[serde(default)]
    pub tessellation: Option<TessellationOptions>,
    #[serde(default)]
    pub limits: RequestLimits,
}

impl GeometryRequest {
    pub fn new(request_id: impl Into<String>, operation: GeometryOperation) -> Self {
        Self {
            protocol: PROTOCOL_ID.to_string(),
            request_id: request_id.into(),
            operation,
            output: OutputSpec::default(),
            tessellation: None,
            limits: RequestLimits::default(),
        }
    }

    pub fn validate(&self) -> Result<(), KernelError> {
        if self.protocol != PROTOCOL_ID {
            return Err(KernelError::InvalidRequest {
                field: "protocol".into(),
                message: format!(
                    "expected '{PROTOCOL_ID}', got '{}'; unknown protocol versions are refused",
                    self.protocol
                ),
            });
        }
        if self.request_id.trim().is_empty() {
            return Err(KernelError::InvalidRequest {
                field: "request_id".into(),
                message: "must not be empty".into(),
            });
        }
        self.limits.validate()?;
        if let Some(tess) = &self.tessellation {
            tess.validate()?;
        }
        self.operation.validate(&self.output)
    }
}

/// Optional principal measurements reported by the backend (SI units).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Default)]
#[serde(deny_unknown_fields)]
pub struct MeasuredProperties {
    #[serde(default)]
    pub volume_m3: Option<f64>,
    #[serde(default)]
    pub area_m2: Option<f64>,
    #[serde(default)]
    pub bbox_min_m: Option<[f64; 3]>,
    #[serde(default)]
    pub bbox_max_m: Option<[f64; 3]>,
}

/// What a backend reports it can do. Booleans are capability claims; the
/// backend must still refuse an operation it cannot perform.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct KernelCapabilities {
    pub make_box: bool,
    pub make_cylinder: bool,
    pub boolean: bool,
    pub fillet: bool,
    pub chamfer: bool,
    pub shell: bool,
    pub step_import: bool,
    pub step_export: bool,
    pub tessellation: bool,
    pub measurement: bool,
    #[serde(default)]
    pub extrude_profile: bool,
    #[serde(default)]
    pub extrude_wire: bool,
    #[serde(default)]
    pub pocket: bool,
    #[serde(default)]
    pub pocket_wire: bool,
    #[serde(default)]
    pub hole: bool,
    #[serde(default)]
    pub transform: bool,
    #[serde(default)]
    pub mirror: bool,
    #[serde(default)]
    pub pattern: bool,
    #[serde(default)]
    pub revolve: bool,
    #[serde(default)]
    pub sweep: bool,
    #[serde(default)]
    pub loft: bool,
    #[serde(default)]
    pub draft: bool,
    #[serde(default)]
    pub topology: bool,
    #[serde(default)]
    pub formats: Vec<String>,
}

impl KernelCapabilities {
    pub fn supports_operation(&self, op: &GeometryOperation) -> bool {
        match op {
            GeometryOperation::Capabilities | GeometryOperation::Health => true,
            GeometryOperation::MakeBox { .. } => self.make_box,
            GeometryOperation::MakeCylinder { .. } => self.make_cylinder,
            GeometryOperation::Boolean { .. } => self.boolean,
            GeometryOperation::Fillet { .. } => self.fillet,
            GeometryOperation::Chamfer { .. } => self.chamfer,
            GeometryOperation::Shell { .. } => self.shell,
            GeometryOperation::ExtrudeProfile { .. } => self.extrude_profile,
            GeometryOperation::ExtrudeWire { .. } => self.extrude_wire,
            GeometryOperation::PocketWire { .. } => self.pocket_wire,
            GeometryOperation::Pocket { .. } | GeometryOperation::Hole { .. } => {
                self.pocket && self.hole
            }
            GeometryOperation::TransformSolid { .. } => self.transform,
            GeometryOperation::MirrorSolid { .. } => self.mirror,
            GeometryOperation::LinearPatternSolid { .. } => self.pattern,
            GeometryOperation::RevolveProfile { .. } => self.revolve,
            GeometryOperation::SweepProfile { .. } => self.sweep,
            GeometryOperation::LoftProfiles { .. } => self.loft,
            GeometryOperation::DraftSolid { .. } => self.draft,
            GeometryOperation::Tessellate { .. } => self.tessellation && self.step_import,
            GeometryOperation::Measure { .. } => self.measurement && self.step_import,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct ResponseError {
    pub code: String,
    pub message: String,
    #[serde(default)]
    pub field: Option<String>,
}

/// One kernel response. A response with `ok == true` carries no error and
/// must carry the output the request asked for; `ok == false` carries an error.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct GeometryResponse {
    pub protocol: String,
    pub request_id: String,
    pub backend: String,
    #[serde(default)]
    pub backend_version: Option<String>,
    pub ok: bool,
    #[serde(default)]
    pub capabilities: Option<KernelCapabilities>,
    #[serde(default)]
    pub output_step: Option<String>,
    #[serde(default)]
    pub output_tessellation: Option<String>,
    #[serde(default)]
    pub tessellation_triangles: Option<usize>,
    #[serde(default)]
    pub measured: Option<MeasuredProperties>,
    /// Solid boundary topology reported by the kernel for persistent naming.
    /// Absent for old workers; an absent report is `None`, never invented.
    #[serde(default)]
    pub topology: Option<KernelTopology>,
    /// Triangle-to-source-face provenance for `output_tessellation`
    /// (plan 12H §7.1). Additive: absent for old workers and for backends
    /// that cannot report it, which is the explicit unavailable state —
    /// picking then refuses by name instead of guessing face identity.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tessellation_provenance: Option<TessellationProvenance>,
    #[serde(default)]
    pub error: Option<ResponseError>,
}

/// Provenance of a tessellation: `triangle_face_ids[i]` is the kernel face
/// id (as in [`KernelFace::kernel_id`]) of the B-rep face whose triangulation
/// emitted triangle `i` of the tessellation output, in output order. The
/// producer must emit triangles face by face in exactly this order; a
/// consumer must never infer this mapping from ordering heuristics.
/// Validated in [`GeometryResponse::validate_for`]: length must equal
/// `tessellation_triangles`, and every id must name a face of the topology
/// reported in the same response, binding provenance to that geometry.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct TessellationProvenance {
    pub triangle_face_ids: Vec<usize>,
}

/// One kernel face with a geometric signature used for persistent naming.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct KernelFace {
    pub kernel_id: usize,
    pub surface_type: String,
    pub area_m2: f64,
    pub centroid_m: [f64; 3],
    pub normal: [f64; 3],
    #[serde(default)]
    pub edge_ids: Vec<usize>,
    #[serde(default)]
    pub adjacent_face_ids: Vec<usize>,
}

/// One kernel edge with a geometric signature used for selection.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct KernelEdge {
    pub kernel_id: usize,
    pub curve_type: String,
    pub length_m: f64,
    pub midpoint_m: [f64; 3],
    pub tangent: [f64; 3],
    #[serde(default)]
    pub face_ids: Vec<usize>,
}

/// Boundary topology + validity report for a solid.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct KernelTopology {
    pub valid: bool,
    pub solid_count: usize,
    pub volume_m3: f64,
    pub area_m2: f64,
    pub bbox_min_m: [f64; 3],
    pub bbox_max_m: [f64; 3],
    #[serde(default)]
    pub faces: Vec<KernelFace>,
    #[serde(default)]
    pub edges: Vec<KernelEdge>,
}

impl GeometryResponse {
    pub fn error(
        request: &GeometryRequest,
        backend: &str,
        version: Option<String>,
        code: impl Into<String>,
        message: impl Into<String>,
        field: Option<String>,
    ) -> Self {
        Self {
            protocol: PROTOCOL_ID.to_string(),
            request_id: request.request_id.clone(),
            backend: backend.to_string(),
            backend_version: version,
            ok: false,
            capabilities: None,
            output_step: None,
            output_tessellation: None,
            tessellation_triangles: None,
            measured: None,
            topology: None,
            tessellation_provenance: None,
            error: Some(ResponseError {
                code: code.into(),
                message: message.into(),
                field,
            }),
        }
    }

    /// Checks the protocol envelope, the request/response match, and output
    /// consistency. Files are checked separately by the runner.
    pub fn validate_for(&self, request: &GeometryRequest) -> Result<(), KernelError> {
        if self.protocol != PROTOCOL_ID {
            return Err(KernelError::Protocol(format!(
                "response protocol '{}' does not match '{PROTOCOL_ID}'",
                self.protocol
            )));
        }
        if self.request_id != request.request_id {
            return Err(KernelError::Protocol(format!(
                "response request_id '{}' does not match request '{}'",
                self.request_id, request.request_id
            )));
        }
        if self.backend.trim().is_empty() {
            return Err(KernelError::Protocol(
                "response names an empty backend".into(),
            ));
        }
        if self.ok {
            if let Some(err) = &self.error {
                return Err(KernelError::Protocol(format!(
                    "response has ok=true but also error '{}'",
                    err.code
                )));
            }
            if request.operation.requires_step_output() && self.output_step.is_none() {
                return Err(KernelError::InvalidOutput(format!(
                    "operation '{}' succeeded without an output_step",
                    request.operation.name()
                )));
            }
            if request.operation.requires_stl_output() && self.output_tessellation.is_none() {
                return Err(KernelError::InvalidOutput(format!(
                    "operation '{}' succeeded without an output_tessellation",
                    request.operation.name()
                )));
            }
            if let Some(measured) = &self.measured {
                validate_measured(measured)?;
            }
            if let Some(topology) = &self.topology {
                validate_topology(topology)?;
            }
            if let Some(provenance) = &self.tessellation_provenance {
                validate_tessellation_provenance(self, provenance)?;
            }
        } else {
            match &self.error {
                Some(err) if !err.code.trim().is_empty() => {}
                Some(_) => {
                    return Err(KernelError::Protocol(
                        "response error has an empty code".into(),
                    ))
                }
                None => {
                    return Err(KernelError::Protocol(
                        "response has ok=false without an error object".into(),
                    ))
                }
            }
        }
        Ok(())
    }

    /// Turns a backend-side refusal response into a typed [`KernelError`].
    pub fn into_error(&self, operation: &str) -> KernelError {
        let (code, message, field) = match &self.error {
            Some(err) => (err.code.clone(), err.message.clone(), err.field.clone()),
            None => (
                "protocol".to_string(),
                "backend returned ok=false without an error".to_string(),
                None,
            ),
        };
        if code.eq_ignore_ascii_case("unsupported") {
            KernelError::Unsupported {
                backend: self.backend.clone(),
                operation: operation.to_string(),
                detail: if let Some(field) = field {
                    format!("{message} (field '{field}')")
                } else {
                    message
                },
            }
        } else {
            KernelError::Backend {
                code,
                message,
                field,
            }
        }
    }
}

fn validate_tessellation_provenance(
    response: &GeometryResponse,
    provenance: &TessellationProvenance,
) -> Result<(), KernelError> {
    if response.output_tessellation.is_none() {
        return Err(KernelError::InvalidOutput(
            "tessellation_provenance reported without an output_tessellation".into(),
        ));
    }
    let Some(triangles) = response.tessellation_triangles else {
        return Err(KernelError::InvalidOutput(
            "tessellation_provenance reported without tessellation_triangles;              its length cannot be checked against the tessellation"
                .into(),
        ));
    };
    if provenance.triangle_face_ids.len() != triangles {
        return Err(KernelError::InvalidOutput(format!(
            "tessellation_provenance has {} triangle face ids for {triangles} tessellation triangles",
            provenance.triangle_face_ids.len()
        )));
    }
    let Some(topology) = &response.topology else {
        return Err(KernelError::InvalidOutput(
            "tessellation_provenance reported without topology; its face ids              cannot be bound to the geometry they came from"
                .into(),
        ));
    };
    for (index, face_id) in provenance.triangle_face_ids.iter().enumerate() {
        if !topology.faces.iter().any(|face| face.kernel_id == *face_id) {
            return Err(KernelError::InvalidOutput(format!(
                "tessellation_provenance triangle {index} names kernel face id {face_id},                  which is not a face of the reported topology"
            )));
        }
    }
    Ok(())
}

fn validate_topology(topology: &KernelTopology) -> Result<(), KernelError> {
    let finite = |values: &[f64]| values.iter().all(|v| v.is_finite());
    if !(topology.volume_m3.is_finite() && topology.volume_m3 >= 0.0) {
        return Err(KernelError::InvalidOutput(format!(
            "topology.volume_m3 must be finite and non-negative, got {}",
            topology.volume_m3
        )));
    }
    if !(topology.area_m2.is_finite() && topology.area_m2 >= 0.0) {
        return Err(KernelError::InvalidOutput(format!(
            "topology.area_m2 must be finite and non-negative, got {}",
            topology.area_m2
        )));
    }
    if !finite(&topology.bbox_min_m) || !finite(&topology.bbox_max_m) {
        return Err(KernelError::InvalidOutput(
            "topology bounding box has a non-finite coordinate".into(),
        ));
    }
    // Topology identity integrity (PLAN_55_60 §4.1): kernel ids are the
    // only face/edge identity downstream (picking provenance, persistent
    // names, structural face binding all key on them), so they must be
    // positive and unique within this topology, and every cross-reference
    // must name an entity of this same topology. A duplicate id would let
    // two distinct faces share one identity (first-match anchoring would
    // silently pick one); a dangling reference would inflate the adjacency
    // counts persistent-name matching signatures rely on. Refuse here, at
    // the protocol boundary, rather than repairing or guessing downstream.
    let mut face_ids: Vec<usize> = Vec::with_capacity(topology.faces.len());
    for face in &topology.faces {
        if face.kernel_id == 0 {
            return Err(KernelError::InvalidOutput(
                "topology face kernel_id 0 is invalid; bb-geom/1 kernel ids are positive".into(),
            ));
        }
        if face_ids.contains(&face.kernel_id) {
            return Err(KernelError::InvalidOutput(format!(
                "topology reports duplicate face kernel_id {}; face identity is ambiguous",
                face.kernel_id
            )));
        }
        face_ids.push(face.kernel_id);
        if !finite(&face.centroid_m)
            || !finite(&face.normal)
            || !(face.area_m2.is_finite() && face.area_m2 >= 0.0)
        {
            return Err(KernelError::InvalidOutput(format!(
                "topology face {} has a non-finite or negative area, or a non-finite centroid or normal",
                face.kernel_id
            )));
        }
    }
    let mut edge_ids: Vec<usize> = Vec::with_capacity(topology.edges.len());
    for edge in &topology.edges {
        if edge.kernel_id == 0 {
            return Err(KernelError::InvalidOutput(
                "topology edge kernel_id 0 is invalid; bb-geom/1 kernel ids are positive".into(),
            ));
        }
        if edge_ids.contains(&edge.kernel_id) {
            return Err(KernelError::InvalidOutput(format!(
                "topology reports duplicate edge kernel_id {}; edge identity is ambiguous",
                edge.kernel_id
            )));
        }
        edge_ids.push(edge.kernel_id);
        if !finite(&edge.midpoint_m)
            || !finite(&edge.tangent)
            || !(edge.length_m.is_finite() && edge.length_m >= 0.0)
        {
            return Err(KernelError::InvalidOutput(format!(
                "topology edge {} has a non-finite or negative length, or a non-finite midpoint or tangent",
                edge.kernel_id
            )));
        }
    }
    // Cross-references must stay inside this topology, without repeats;
    // a face is never its own neighbour.
    let check_refs = |owner: &str, field: &str, refs: &[usize], known: &[usize]| {
        let mut seen: Vec<usize> = Vec::with_capacity(refs.len());
        for id in refs {
            if seen.contains(id) {
                return Err(KernelError::InvalidOutput(format!(
                    "{owner} repeats {field} id {id}; topology cross-references must not repeat"
                )));
            }
            seen.push(*id);
            if !known.contains(id) {
                return Err(KernelError::InvalidOutput(format!(
                    "{owner} names {field} id {id}, which is not in the reported topology"
                )));
            }
        }
        Ok(())
    };
    for face in &topology.faces {
        check_refs(
            &format!("topology face {}", face.kernel_id),
            "edge",
            &face.edge_ids,
            &edge_ids,
        )?;
        if face.adjacent_face_ids.contains(&face.kernel_id) {
            return Err(KernelError::InvalidOutput(format!(
                "topology face {} lists itself as an adjacent face",
                face.kernel_id
            )));
        }
        check_refs(
            &format!("topology face {}", face.kernel_id),
            "adjacent face",
            &face.adjacent_face_ids,
            &face_ids,
        )?;
    }
    for edge in &topology.edges {
        check_refs(
            &format!("topology edge {}", edge.kernel_id),
            "face",
            &edge.face_ids,
            &face_ids,
        )?;
    }
    Ok(())
}

fn validate_measured(measured: &MeasuredProperties) -> Result<(), KernelError> {
    if let Some(value) = measured.volume_m3 {
        if !value.is_finite() {
            return Err(KernelError::InvalidOutput(
                "measured.volume_m3 is not finite".into(),
            ));
        }
    }
    if let Some(value) = measured.area_m2 {
        if !value.is_finite() {
            return Err(KernelError::InvalidOutput(
                "measured.area_m2 is not finite".into(),
            ));
        }
    }
    for (name, value) in [
        ("measured.bbox_min_m", measured.bbox_min_m),
        ("measured.bbox_max_m", measured.bbox_max_m),
    ] {
        if let Some(point) = value {
            if point.iter().any(|v| !v.is_finite()) {
                return Err(KernelError::InvalidOutput(format!(
                    "{name} contains a non-finite coordinate"
                )));
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn box_request() -> GeometryRequest {
        let mut request = GeometryRequest::new(
            "req-1",
            GeometryOperation::MakeBox {
                width_m: 1.0,
                height_m: 2.0,
                depth_m: 3.0,
            },
        );
        request.output = OutputSpec {
            step_path: Some("C:/tmp/box.step".into()),
            stl_path: None,
        };
        request
    }

    #[test]
    fn request_round_trips_and_has_the_expected_json_shape() {
        let request = box_request();
        let json = serde_json::to_string(&request).unwrap();
        let value: serde_json::Value = serde_json::from_str(&json).unwrap();
        assert_eq!(value["protocol"], "bb-geom/1");
        assert_eq!(value["operation"]["op"], "make_box");
        assert_eq!(value["operation"]["width_m"], 1.0);
        assert_eq!(value["output"]["step_path"], "C:/tmp/box.step");
        let back: GeometryRequest = serde_json::from_str(&json).unwrap();
        assert_eq!(back, request);
        back.validate().unwrap();
    }

    #[test]
    fn authorization_like_unknown_fields_are_refused_by_name() {
        let json = r#"{
            "protocol": "bb-geom/1",
            "request_id": "x",
            "operation": { "op": "make_box", "width_m": 1.0, "height_m": 1.0, "depth_m": 1.0 },
            "output": { "step_path": "a.step" },
            "surprise_field": 1
        }"#;
        let err = serde_json::from_str::<GeometryRequest>(json).unwrap_err();
        assert!(err.to_string().contains("surprise_field"), "{err}");
    }

    #[test]
    fn unknown_protocol_version_is_refused() {
        let mut request = box_request();
        request.protocol = "bb-geom/2".into();
        let err = request.validate().unwrap_err();
        match err {
            KernelError::InvalidRequest { field, message } => {
                assert_eq!(field, "protocol");
                assert!(message.contains("bb-geom/2"));
            }
            other => panic!("expected InvalidRequest, got {other:?}"),
        }
    }

    #[test]
    fn non_positive_dimensions_are_refused_naming_the_field() {
        let mut request = box_request();
        request.operation = GeometryOperation::MakeBox {
            width_m: 0.0,
            height_m: 1.0,
            depth_m: 1.0,
        };
        let err = request.validate().unwrap_err();
        assert!(
            matches!(err, KernelError::InvalidRequest { ref field, .. } if field == "operation.width_m")
        );

        let mut request = box_request();
        request.operation = GeometryOperation::MakeBox {
            width_m: f64::NAN,
            height_m: 1.0,
            depth_m: 1.0,
        };
        assert!(matches!(
            request.validate().unwrap_err(),
            KernelError::InvalidRequest { ref field, .. } if field == "operation.width_m"
        ));
    }

    #[test]
    fn missing_step_output_is_refused_before_any_backend_runs() {
        let mut request = box_request();
        request.output = OutputSpec::default();
        let err = request.validate().unwrap_err();
        assert!(
            matches!(err, KernelError::InvalidRequest { ref field, .. } if field == "output.step_path")
        );
    }

    #[test]
    fn tessellation_requires_stl_and_positive_deflections() {
        let mut request = GeometryRequest::new(
            "t",
            GeometryOperation::Tessellate {
                input_step: "in.step".into(),
            },
        );
        assert!(matches!(
            request.validate().unwrap_err(),
            KernelError::InvalidRequest { ref field, .. } if field == "output.stl_path"
        ));
        request.output.stl_path = Some("out.stl".into());
        request.tessellation = Some(TessellationOptions {
            linear_deflection_m: 0.0,
            angular_deflection_rad: 0.2,
        });
        assert!(matches!(
            request.validate().unwrap_err(),
            KernelError::InvalidRequest { ref field, .. } if field == "tessellation.linear_deflection_m"
        ));
        request.tessellation = Some(TessellationOptions {
            linear_deflection_m: 0.001,
            angular_deflection_rad: 0.2,
        });
        request.validate().unwrap();
    }

    #[test]
    fn response_request_id_mismatch_is_a_protocol_error() {
        let request = box_request();
        let mut response = GeometryResponse {
            protocol: PROTOCOL_ID.into(),
            request_id: "other".into(),
            backend: "mock".into(),
            backend_version: Some("1".into()),
            ok: true,
            capabilities: None,
            output_step: Some("C:/tmp/box.step".into()),
            output_tessellation: None,
            tessellation_triangles: None,
            measured: None,
            topology: None,
            tessellation_provenance: None,
            error: None,
        };
        assert!(matches!(
            response.validate_for(&request).unwrap_err(),
            KernelError::Protocol(_)
        ));
        response.request_id = "req-1".into();
        response.validate_for(&request).unwrap();
    }

    #[test]
    fn success_without_required_output_or_with_error_is_refused() {
        let request = box_request();
        let mut response = GeometryResponse {
            protocol: PROTOCOL_ID.into(),
            request_id: "req-1".into(),
            backend: "mock".into(),
            backend_version: None,
            ok: true,
            capabilities: None,
            output_step: None,
            output_tessellation: None,
            tessellation_triangles: None,
            measured: None,
            topology: None,
            tessellation_provenance: None,
            error: None,
        };
        assert!(matches!(
            response.validate_for(&request).unwrap_err(),
            KernelError::InvalidOutput(_)
        ));
        response.output_step = Some("C:/tmp/box.step".into());
        response.error = Some(ResponseError {
            code: "x".into(),
            message: "boom".into(),
            field: None,
        });
        assert!(matches!(
            response.validate_for(&request).unwrap_err(),
            KernelError::Protocol(_)
        ));
    }

    #[test]
    fn failure_without_error_object_is_refused_and_unsupported_maps_to_error() {
        let request = box_request();
        let mut response = GeometryResponse {
            protocol: PROTOCOL_ID.into(),
            request_id: "req-1".into(),
            backend: "freecad".into(),
            backend_version: None,
            ok: false,
            capabilities: None,
            output_step: None,
            output_tessellation: None,
            tessellation_triangles: None,
            measured: None,
            topology: None,
            tessellation_provenance: None,
            error: None,
        };
        assert!(matches!(
            response.validate_for(&request).unwrap_err(),
            KernelError::Protocol(_)
        ));
        response.error = Some(ResponseError {
            code: "unsupported".into(),
            message: "no fillet".into(),
            field: Some("operation".into()),
        });
        response.validate_for(&request).unwrap();
        let err = response.into_error("fillet");
        assert!(matches!(err, KernelError::Unsupported { .. }));
    }

    #[test]
    fn non_finite_measured_values_are_refused() {
        let request = box_request();
        let mut response = GeometryResponse {
            protocol: PROTOCOL_ID.into(),
            request_id: "req-1".into(),
            backend: "mock".into(),
            backend_version: None,
            ok: true,
            capabilities: None,
            output_step: Some("C:/tmp/box.step".into()),
            output_tessellation: None,
            tessellation_triangles: None,
            measured: Some(MeasuredProperties {
                volume_m3: Some(f64::INFINITY),
                ..Default::default()
            }),
            topology: None,
            tessellation_provenance: None,
            error: None,
        };
        assert!(matches!(
            response.validate_for(&request).unwrap_err(),
            KernelError::InvalidOutput(_)
        ));
        response.measured = Some(MeasuredProperties {
            bbox_max_m: Some([0.0, f64::NAN, 1.0]),
            ..Default::default()
        });
        assert!(matches!(
            response.validate_for(&request).unwrap_err(),
            KernelError::InvalidOutput(_)
        ));
    }

    #[test]
    fn output_size_and_timeout_limits_are_validated() {
        let mut request = box_request();
        request.limits = RequestLimits {
            timeout_ms: 0,
            max_output_bytes: 1024,
        };
        assert!(matches!(
            request.validate().unwrap_err(),
            KernelError::InvalidRequest { ref field, .. } if field == "limits.timeout_ms"
        ));
        request.limits = RequestLimits {
            timeout_ms: 1000,
            max_output_bytes: 0,
        };
        assert!(matches!(
            request.validate().unwrap_err(),
            KernelError::InvalidRequest { ref field, .. } if field == "limits.max_output_bytes"
        ));
    }

    fn wire_request(op: GeometryOperation) -> GeometryRequest {
        let mut request = GeometryRequest::new("req-wire", op);
        request.output = OutputSpec {
            step_path: Some("C:/tmp/wire.step".into()),
            stl_path: None,
        };
        request
    }

    fn stadium_segments() -> Vec<WireSegment> {
        vec![
            WireSegment::Line {
                start: [0.0, 0.0],
                end: [0.02, 0.0],
            },
            WireSegment::Arc {
                center: [0.02, 0.01],
                radius_m: 0.01,
                start_deg: -90.0,
                end_deg: 90.0,
            },
            WireSegment::Line {
                start: [0.02, 0.02],
                end: [0.0, 0.02],
            },
            WireSegment::Arc {
                center: [0.0, 0.01],
                radius_m: 0.01,
                start_deg: 90.0,
                end_deg: 270.0,
            },
        ]
    }

    #[test]
    fn curved_wire_operations_round_trip_and_validate() {
        let request = wire_request(GeometryOperation::ExtrudeWire {
            segments: stadium_segments(),
            depth_m: 0.01,
            symmetric: false,
            frame: PlaneFrame::identity(),
        });
        let json = serde_json::to_string(&request).unwrap();
        let value: serde_json::Value = serde_json::from_str(&json).unwrap();
        assert_eq!(value["operation"]["op"], "extrude_wire");
        assert_eq!(value["operation"]["segments"][1]["kind"], "arc");
        let back: GeometryRequest = serde_json::from_str(&json).unwrap();
        assert_eq!(back, request);
        back.validate().unwrap();

        let circle = wire_request(GeometryOperation::PocketWire {
            base_step: "base.step".into(),
            segments: vec![WireSegment::Circle {
                center: [0.01, 0.01],
                radius_m: 0.005,
            }],
            depth_m: 0.003,
            through_all: false,
        });
        circle.validate().unwrap();
        let back: GeometryRequest =
            serde_json::from_str(&serde_json::to_string(&circle).unwrap()).unwrap();
        assert_eq!(back, circle);

        // Capability gating names the new flags.
        let caps = KernelCapabilities {
            make_box: true,
            make_cylinder: true,
            boolean: true,
            fillet: true,
            chamfer: true,
            shell: true,
            step_import: true,
            step_export: true,
            tessellation: true,
            measurement: true,
            extrude_profile: true,
            extrude_wire: true,
            pocket: true,
            pocket_wire: false,
            hole: true,
            transform: true,
            mirror: true,
            pattern: true,
            revolve: false,
            sweep: false,
            loft: false,
            draft: false,
            topology: true,
            formats: vec![],
        };
        assert!(caps.supports_operation(&GeometryOperation::ExtrudeWire {
            segments: stadium_segments(),
            depth_m: 0.01,
            symmetric: false,
            frame: PlaneFrame::identity(),
        }));
        assert!(!caps.supports_operation(&GeometryOperation::PocketWire {
            base_step: "base.step".into(),
            segments: vec![WireSegment::Circle {
                center: [0.0, 0.0],
                radius_m: 0.005,
            }],
            depth_m: 0.003,
            through_all: false,
        }));
    }

    #[test]
    fn extrude_wire_frame_round_trips_and_invalid_frames_are_refused_by_name() {
        // XZ frame serializes, deserializes and validates.
        let request = wire_request(GeometryOperation::ExtrudeWire {
            segments: stadium_segments(),
            depth_m: 0.02,
            symmetric: false,
            frame: PlaneFrame::xz(),
        });
        request.validate().unwrap();
        let json = serde_json::to_string(&request).unwrap();
        let value: serde_json::Value = serde_json::from_str(&json).unwrap();
        assert_eq!(
            value["operation"]["frame"]["y_axis"],
            serde_json::json!([0.0, 0.0, 1.0])
        );
        let back: GeometryRequest = serde_json::from_str(&json).unwrap();
        assert_eq!(back, request);

        // Old request JSON without a frame field loads as identity, and an
        // identity frame serializes without the field (byte-compatible).
        let old_op: GeometryOperation = serde_json::from_str(
            r#"{"op":"extrude_wire","segments":[{"kind":"circle","center":[0.0,0.0],"radius_m":0.01}],"depth_m":0.02,"symmetric":false}"#,
        )
        .unwrap();
        match &old_op {
            GeometryOperation::ExtrudeWire { frame, .. } => assert!(frame.is_identity()),
            other => panic!("unexpected operation {other:?}"),
        }
        assert_eq!(
            serde_json::to_string(&old_op).unwrap(),
            r#"{"op":"extrude_wire","segments":[{"kind":"circle","center":[0.0,0.0],"radius_m":0.01}],"depth_m":0.02,"symmetric":false}"#
        );

        // Invalid frames fail protocol validation naming operation.frame.
        let mut non_unit = PlaneFrame::identity();
        non_unit.y_axis = [0.0, 0.5, 0.0];
        let mut non_orthogonal = PlaneFrame::identity();
        non_orthogonal.y_axis = [1.0, 0.0, 0.0];
        let mut nan_origin = PlaneFrame::identity();
        nan_origin.origin_m = [0.0, 0.0, f64::NAN];
        for (frame, needle) in [
            (non_unit, "y_axis length"),
            (non_orthogonal, "not orthogonal"),
            (nan_origin, "finite"),
        ] {
            let request = wire_request(GeometryOperation::ExtrudeWire {
                segments: stadium_segments(),
                depth_m: 0.02,
                symmetric: false,
                frame,
            });
            match request.validate().unwrap_err() {
                KernelError::InvalidRequest { field, message } => {
                    assert_eq!(field, "operation.frame");
                    assert!(message.contains(needle), "{message} vs {needle}");
                }
                other => panic!("expected InvalidRequest, got {other:?}"),
            }
        }
    }

    #[test]
    fn malformed_wire_profiles_are_refused_naming_the_segments_field() {
        let check = |segments: Vec<WireSegment>, needle: &str| {
            let mut request = wire_request(GeometryOperation::ExtrudeWire {
                segments,
                depth_m: 0.01,
                symmetric: false,
                frame: PlaneFrame::identity(),
            });
            let err = request.validate().unwrap_err();
            match err {
                KernelError::InvalidRequest { field, message } => {
                    assert_eq!(field, "operation.segments");
                    assert!(message.contains(needle), "{message} vs {needle}");
                }
                other => panic!("expected InvalidRequest, got {other:?}"),
            }
            let _ = &mut request;
        };

        // Empty profile.
        check(vec![], "at least one segment");
        // Unclosed three-line loop.
        check(
            vec![
                WireSegment::Line {
                    start: [0.0, 0.0],
                    end: [0.02, 0.0],
                },
                WireSegment::Line {
                    start: [0.02, 0.0],
                    end: [0.02, 0.02],
                },
                WireSegment::Line {
                    start: [0.02, 0.02],
                    end: [0.0, 0.02],
                },
            ],
            "not closed",
        );
        // A single line is not a loop.
        check(
            vec![WireSegment::Line {
                start: [0.0, 0.0],
                end: [0.02, 0.0],
            }],
            "single line or arc",
        );
        // A full circle must stand alone.
        check(
            vec![
                WireSegment::Circle {
                    center: [0.0, 0.0],
                    radius_m: 0.01,
                },
                WireSegment::Line {
                    start: [0.01, 0.0],
                    end: [0.01, 0.002],
                },
            ],
            "only segment",
        );
        // Zero-radius circle.
        check(
            vec![WireSegment::Circle {
                center: [0.0, 0.0],
                radius_m: 0.0,
            }],
            "radius_m must be finite and positive",
        );
        // Zero-length line.
        check(
            vec![WireSegment::Line {
                start: [0.0, 0.0],
                end: [0.0, 0.0],
            }],
            "zero-length line",
        );
        // Arc sweep of zero.
        check(
            vec![WireSegment::Arc {
                center: [0.0, 0.0],
                radius_m: 0.01,
                start_deg: 30.0,
                end_deg: 30.0,
            }],
            "sweep must be strictly between",
        );
        // Non-finite arc value.
        let request = wire_request(GeometryOperation::ExtrudeWire {
            segments: vec![WireSegment::Arc {
                center: [0.0, 0.0],
                radius_m: f64::NAN,
                start_deg: 0.0,
                end_deg: 90.0,
            }],
            depth_m: 0.01,
            symmetric: false,
            frame: PlaneFrame::identity(),
        });
        assert!(matches!(
            request.validate().unwrap_err(),
            KernelError::InvalidRequest { ref field, .. } if field == "operation.segments"
        ));
    }

    #[test]
    fn tessellation_provenance_is_additive_and_validated() {
        // Old worker response JSON (no provenance field) still loads, as the
        // explicit unavailable state.
        let old: GeometryResponse = serde_json::from_str(
            r#"{"protocol":"bb-geom/1","request_id":"req-1","backend":"occt-python-external",
                "ok":true,"output_tessellation":"/tmp/a.stl","tessellation_triangles":2}"#,
        )
        .unwrap();
        assert!(old.tessellation_provenance.is_none());

        let mut request = GeometryRequest::new(
            "req-1",
            GeometryOperation::Tessellate {
                input_step: "/tmp/a.step".into(),
            },
        );
        request.output = OutputSpec {
            step_path: None,
            stl_path: Some("/tmp/a.stl".into()),
        };
        let face = |kernel_id: usize| KernelFace {
            kernel_id,
            surface_type: "Plane".into(),
            area_m2: 1.0,
            centroid_m: [0.0; 3],
            normal: [0.0, 0.0, 1.0],
            edge_ids: vec![],
            adjacent_face_ids: vec![],
        };
        let mut response = GeometryResponse {
            protocol: PROTOCOL_ID.into(),
            request_id: "req-1".into(),
            backend: "occt-python-external".into(),
            backend_version: None,
            ok: true,
            capabilities: None,
            output_step: None,
            output_tessellation: Some("/tmp/a.stl".into()),
            tessellation_triangles: Some(2),
            measured: None,
            topology: Some(KernelTopology {
                valid: true,
                solid_count: 1,
                volume_m3: 1.0,
                area_m2: 6.0,
                bbox_min_m: [0.0; 3],
                bbox_max_m: [1.0; 3],
                faces: vec![face(1), face(2)],
                edges: vec![],
            }),
            tessellation_provenance: Some(TessellationProvenance {
                triangle_face_ids: vec![2, 1],
            }),
            error: None,
        };
        response.validate_for(&request).unwrap();

        // Length mismatch, unknown face id, and unbound (no topology)
        // provenance are each refused; none is truncated or repaired.
        response.tessellation_provenance = Some(TessellationProvenance {
            triangle_face_ids: vec![1],
        });
        assert!(matches!(
            response.validate_for(&request).unwrap_err(),
            KernelError::InvalidOutput(_)
        ));
        response.tessellation_provenance = Some(TessellationProvenance {
            triangle_face_ids: vec![1, 99],
        });
        assert!(matches!(
            response.validate_for(&request).unwrap_err(),
            KernelError::InvalidOutput(_)
        ));
        response.tessellation_provenance = Some(TessellationProvenance {
            triangle_face_ids: vec![1, 2],
        });
        response.topology = None;
        assert!(matches!(
            response.validate_for(&request).unwrap_err(),
            KernelError::InvalidOutput(_)
        ));
    }

    #[test]
    fn topology_identity_must_be_positive_unique_and_self_contained() {
        // PLAN_55_60 §4.1: duplicate/zero kernel ids make face identity
        // ambiguous, and cross-references outside the reported topology
        // (or repeated, or self-adjacency) corrupt the adjacency counts
        // persistent-name matching relies on. Each is refused by name at
        // the protocol boundary; none is repaired by first-match.
        let mut request = GeometryRequest::new(
            "req-topo",
            GeometryOperation::MakeBox {
                width_m: 0.1,
                height_m: 0.1,
                depth_m: 0.1,
            },
        );
        request.output = OutputSpec {
            step_path: Some("/tmp/a.step".into()),
            stl_path: None,
        };
        let face = |kernel_id: usize| KernelFace {
            kernel_id,
            surface_type: "Plane".into(),
            area_m2: 1.0,
            centroid_m: [0.0; 3],
            normal: [0.0, 0.0, 1.0],
            edge_ids: vec![1],
            adjacent_face_ids: vec![],
        };
        let edge = |kernel_id: usize| KernelEdge {
            kernel_id,
            curve_type: "Line".into(),
            length_m: 1.0,
            midpoint_m: [0.0; 3],
            tangent: [1.0, 0.0, 0.0],
            face_ids: vec![1, 2],
        };
        let topology = |faces: Vec<KernelFace>, edges: Vec<KernelEdge>| KernelTopology {
            valid: true,
            solid_count: 1,
            volume_m3: 1.0,
            area_m2: 6.0,
            bbox_min_m: [0.0; 3],
            bbox_max_m: [1.0; 3],
            faces,
            edges,
        };
        let response = |topology: KernelTopology| GeometryResponse {
            protocol: PROTOCOL_ID.into(),
            request_id: "req-topo".into(),
            backend: "occt-python-external".into(),
            backend_version: None,
            ok: true,
            capabilities: None,
            output_step: Some("/tmp/a.step".into()),
            output_tessellation: None,
            tessellation_triangles: None,
            measured: None,
            topology: Some(topology),
            tessellation_provenance: None,
            error: None,
        };
        let valid_faces = || {
            let mut a = face(1);
            a.adjacent_face_ids = vec![2];
            let mut b = face(2);
            b.adjacent_face_ids = vec![1];
            vec![a, b]
        };
        // A self-contained topology passes.
        response(topology(valid_faces(), vec![edge(1)]))
            .validate_for(&request)
            .unwrap();

        let refused = |topology: KernelTopology, needle: &str| {
            let err = response(topology).validate_for(&request).unwrap_err();
            assert!(
                matches!(err, KernelError::InvalidOutput(_)) && err.to_string().contains(needle),
                "expected refusal naming '{needle}', got: {err}"
            );
        };
        // Duplicate and zero face ids: two faces, one identity.
        refused(
            topology(vec![face(1), face(1)], vec![edge(1)]),
            "duplicate face kernel_id 1",
        );
        refused(
            topology(vec![face(0), face(2)], vec![edge(1)]),
            "face kernel_id 0",
        );
        // Duplicate and zero edge ids.
        refused(
            topology(valid_faces(), vec![edge(1), edge(1)]),
            "duplicate edge kernel_id 1",
        );
        refused(topology(valid_faces(), vec![edge(0)]), "edge kernel_id 0");
        // Dangling cross-references in each direction.
        let mut dangling_edge_ref = valid_faces();
        dangling_edge_ref[0].edge_ids = vec![99];
        refused(
            topology(dangling_edge_ref, vec![edge(1)]),
            "names edge id 99",
        );
        let mut dangling_adjacent = valid_faces();
        dangling_adjacent[0].adjacent_face_ids = vec![99];
        refused(
            topology(dangling_adjacent, vec![edge(1)]),
            "names adjacent face id 99",
        );
        let mut dangling_face_ref = edge(1);
        dangling_face_ref.face_ids = vec![1, 99];
        refused(
            topology(valid_faces(), vec![dangling_face_ref]),
            "names face id 99",
        );
        // Repeated reference and self-adjacency.
        let mut repeated = valid_faces();
        repeated[0].adjacent_face_ids = vec![2, 2];
        refused(topology(repeated, vec![edge(1)]), "repeats");
        let mut selfish = valid_faces();
        selfish[0].adjacent_face_ids = vec![1];
        refused(topology(selfish, vec![edge(1)]), "itself");
        // Negative signature magnitudes are not physical measurements.
        let mut negative_area = valid_faces();
        negative_area[0].area_m2 = -1.0;
        refused(topology(negative_area, vec![edge(1)]), "negative area");
        let mut negative_length = edge(1);
        negative_length.length_m = -1.0;
        refused(
            topology(valid_faces(), vec![negative_length]),
            "negative length",
        );
    }
}
