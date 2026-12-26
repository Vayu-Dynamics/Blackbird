// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics). All Rights Reserved.
// Use of this file is governed by the Project Blackbird License Agreement in LICENSE.txt
// (https://github.com/Vayu-Dynamics/Blackbird), unless a separate written license from
// Kalpajit Bepary or Vayu Dynamics governs your use.

//! Shared sketch-plane frame for wire extrusion (plan §8.3).
//!
//! One type is used by both the persisted document operation
//! (`CadOperation::ExtrudeWire`) and the `bb-geom/1` kernel protocol
//! operation (`GeometryOperation::ExtrudeWire`), so the frame a sketch
//! derives is byte-for-byte the frame the kernel receives. Local wire
//! coordinates `(u, v)` map to world space through
//! `origin_m + u * x_axis + v * y_axis`; extrusion runs along the normal
//! `x_axis x y_axis`.
//!
//! The frame stored on an operation is a snapshot taken when the feature
//! was derived from its sketch. It is not re-resolved against a face or
//! datum afterwards; editing the source sketch re-derives the operation
//! (and its frame) through the linked-feature sync.
//!
//! Serde is additive: an operation without a `frame` field loads as the
//! identity XY frame, and an identity frame is skipped when serializing,
//! so existing XY documents and kernel requests stay byte-identical.

use serde::{Deserialize, Serialize};

/// Orthonormality tolerance for a plane frame (unit axes, perpendicular),
/// matching `SketchPlane::validate`.
pub const PLANE_FRAME_ORTHO_TOL: f64 = 1e-9;

fn default_x_axis() -> [f64; 3] {
    [1.0, 0.0, 0.0]
}

fn default_y_axis() -> [f64; 3] {
    [0.0, 1.0, 0.0]
}

/// Orthonormal sketch-plane frame in world space (metres).
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct PlaneFrame {
    #[serde(default)]
    pub origin_m: [f64; 3],
    #[serde(default = "default_x_axis")]
    pub x_axis: [f64; 3],
    #[serde(default = "default_y_axis")]
    pub y_axis: [f64; 3],
}

impl Default for PlaneFrame {
    fn default() -> Self {
        Self::identity()
    }
}

impl PlaneFrame {
    /// The XY plane at the world origin: local `(u, v)` is world
    /// `(u, v, 0)` and extrusion runs along `+Z`.
    pub const fn identity() -> Self {
        Self {
            origin_m: [0.0, 0.0, 0.0],
            x_axis: [1.0, 0.0, 0.0],
            y_axis: [0.0, 1.0, 0.0],
        }
    }

    /// The XZ plane at the world origin (normal `-Y`).
    pub const fn xz() -> Self {
        Self {
            origin_m: [0.0, 0.0, 0.0],
            x_axis: [1.0, 0.0, 0.0],
            y_axis: [0.0, 0.0, 1.0],
        }
    }

    /// The YZ plane at the world origin (normal `+X`).
    pub const fn yz() -> Self {
        Self {
            origin_m: [0.0, 0.0, 0.0],
            x_axis: [0.0, 1.0, 0.0],
            y_axis: [0.0, 0.0, 1.0],
        }
    }

    /// True only for the exact identity XY frame. This is the
    /// skip-serializing predicate: a near-identity frame is still written
    /// out so no offset or tilt is silently dropped on save.
    pub fn is_identity(&self) -> bool {
        *self == Self::identity()
    }

    /// Refuses by name a frame whose origin or axes are non-finite, whose
    /// axes are not unit length, or whose axes are not orthogonal. The
    /// frame is never normalised or projected into validity.
    pub fn validate(&self) -> Result<(), String> {
        if self
            .origin_m
            .iter()
            .chain(self.x_axis.iter())
            .chain(self.y_axis.iter())
            .any(|v| !v.is_finite())
        {
            return Err("frame origin_m and axes must be finite".to_string());
        }
        let x_len = dot3(self.x_axis, self.x_axis).sqrt();
        if (x_len - 1.0).abs() > PLANE_FRAME_ORTHO_TOL {
            return Err(format!("frame x_axis length is {x_len:.6e}, expected 1"));
        }
        let y_len = dot3(self.y_axis, self.y_axis).sqrt();
        if (y_len - 1.0).abs() > PLANE_FRAME_ORTHO_TOL {
            return Err(format!("frame y_axis length is {y_len:.6e}, expected 1"));
        }
        let d = dot3(self.x_axis, self.y_axis);
        if d.abs() > PLANE_FRAME_ORTHO_TOL {
            return Err(format!(
                "frame x_axis and y_axis are not orthogonal (dot {d:.6e})"
            ));
        }
        Ok(())
    }

    /// Plane normal `x_axis x y_axis` (unit length for a valid frame).
    pub fn normal(&self) -> [f64; 3] {
        [
            self.x_axis[1] * self.y_axis[2] - self.x_axis[2] * self.y_axis[1],
            self.x_axis[2] * self.y_axis[0] - self.x_axis[0] * self.y_axis[2],
            self.x_axis[0] * self.y_axis[1] - self.x_axis[1] * self.y_axis[0],
        ]
    }

    /// Local sketch `(u, v)` to world `(X, Y, Z)` in metres.
    pub fn local_to_world(&self, p: [f64; 2]) -> [f64; 3] {
        [
            self.origin_m[0] + p[0] * self.x_axis[0] + p[1] * self.y_axis[0],
            self.origin_m[1] + p[0] * self.x_axis[1] + p[1] * self.y_axis[1],
            self.origin_m[2] + p[0] * self.x_axis[2] + p[1] * self.y_axis[2],
        ]
    }
}

fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn builtin_frames_are_valid_with_expected_normals() {
        for frame in [PlaneFrame::identity(), PlaneFrame::xz(), PlaneFrame::yz()] {
            frame.validate().unwrap();
        }
        assert_eq!(PlaneFrame::identity().normal(), [0.0, 0.0, 1.0]);
        assert_eq!(PlaneFrame::xz().normal(), [0.0, -1.0, 0.0]);
        assert_eq!(PlaneFrame::yz().normal(), [1.0, 0.0, 0.0]);
        assert!(PlaneFrame::identity().is_identity());
        assert!(!PlaneFrame::xz().is_identity());
    }

    #[test]
    fn invalid_frames_are_refused_by_name() {
        let mut non_unit = PlaneFrame::identity();
        non_unit.x_axis = [2.0, 0.0, 0.0];
        assert!(non_unit.validate().unwrap_err().contains("x_axis length"));

        let mut non_orthogonal = PlaneFrame::identity();
        non_orthogonal.y_axis = [1.0, 0.0, 0.0];
        assert!(non_orthogonal
            .validate()
            .unwrap_err()
            .contains("not orthogonal"));

        let mut nan_origin = PlaneFrame::identity();
        nan_origin.origin_m = [0.0, f64::NAN, 0.0];
        assert!(nan_origin.validate().unwrap_err().contains("finite"));
    }

    #[test]
    fn partial_frame_json_defaults_to_identity_axes() {
        let frame: PlaneFrame = serde_json::from_str(r#"{"origin_m":[0.0,0.0,0.03]}"#).unwrap();
        assert_eq!(frame.origin_m, [0.0, 0.0, 0.03]);
        assert_eq!(frame.x_axis, [1.0, 0.0, 0.0]);
        assert_eq!(frame.y_axis, [0.0, 1.0, 0.0]);
        assert!(!frame.is_identity());
    }
}
