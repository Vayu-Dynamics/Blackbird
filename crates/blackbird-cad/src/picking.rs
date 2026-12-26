// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics). All Rights Reserved.
// Use of this file is governed by the Project Blackbird License Agreement in LICENSE.txt
// (https://github.com/Vayu-Dynamics/Blackbird), unless a separate written license from
// Kalpajit Bepary or Vayu Dynamics governs your use.

/*
    Technical Specification — Provenance-Backed Viewport-to-B-Rep Face Picking.

    Identity invariant:
    - Every display triangle must map 1-to-1 to the exact kernel face ID that emitted
      it via `TessellationProvenance`. Hits without provenance fail explicitly with
      `PickError::ProvenanceUnavailable`; list index or proximity heuristics are forbidden.
    - Boundary hits shared by multiple distinct faces are classified ambiguous and refused.
*/

//! Viewport-to-B-rep face picking core (plan 12H §7, slice C1).
//!
//! A displayed tessellation triangle is only pickable when the kernel that
//! produced it also produced *provenance*: for every triangle, in the exact
//! order the triangles are stored here, the kernel face id of the B-rep face
//! whose triangulation emitted it ([`TessellationProvenance`]). Face identity
//! is never guessed from triangle ordering, face-list position, centroid
//! proximity or any other heuristic: without provenance, picking refuses by
//! name ([`PickError::ProvenanceUnavailable`]).
//!
//! This module is the headless core only. It takes a model-space ray (the UI
//! unprojects pointer coordinates with its camera, e.g.
//! `blackbird_ui::camera::OrbitCamera::ray_from_uv`) and returns the closest
//! valid hit. The CAD panel's exact-tessellation pick viewport wires real
//! clicks to this core (`CadPanelState::pick_at_uv` in blackbird-ui, slice
//! C2); the main wgpu viewport still renders the aero `DisplaySnapshot` and
//! is not a CAD picking surface. The named-selection end of the chain is
//! `CadTopologySelectionState::apply_face_pick` in blackbird-ui.
//!
//! Honest limits of this slice:
//! - Face kind only. Edge/vertex/body filters refuse by name; their display
//!   geometry and provenance do not exist yet.
//! - Brute-force triangle scan, no acceleration structure. Fine for
//!   bracket-scale tessellations; revisit before large assemblies.
//! - Both triangle sides are pickable (a display mesh may be viewed from
//!   inside, and the STL loader may flip winding); `front_face` reports the
//!   side actually hit instead of culling back faces.
//! - A hit exactly on an edge shared by two different faces (or on two
//!   coincident faces) is ambiguous and refuses by name rather than picking
//!   whichever triangle happens to be first.

use serde::{Deserialize, Serialize};

use crate::kernel::protocol::TessellationProvenance;
use crate::selection::SelectionKind;

/// Barycentric slack so a click exactly on a triangle edge still registers.
/// Named and tiny: it widens each triangle by ~1e-9 of its own size, it does
/// not move hits between faces (the ambiguity check below catches that).
pub const PICK_BARYCENTRIC_EPSILON: f64 = 1e-9;

/// Two hits from different faces closer than this along the ray (metres) are
/// the same surface point for picking purposes: ambiguous, never guessed.
pub const PICK_TIE_EPSILON_M: f64 = 1e-9;

/// A model-space pick ray. Direction is stored unit-length so hit distances
/// are metres along the ray.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PickRay {
    pub origin_m: [f64; 3],
    pub direction: [f64; 3],
}

impl PickRay {
    /// Refuses a non-finite origin/direction or a zero direction by name;
    /// never substitutes a default ray.
    pub fn new(origin_m: [f64; 3], direction: [f64; 3]) -> Result<Self, PickError> {
        if origin_m.iter().any(|v| !v.is_finite()) {
            return Err(PickError::InvalidRay(format!(
                "origin {origin_m:?} is not finite"
            )));
        }
        if direction.iter().any(|v| !v.is_finite()) {
            return Err(PickError::InvalidRay(format!(
                "direction {direction:?} is not finite"
            )));
        }
        let len = (direction[0] * direction[0]
            + direction[1] * direction[1]
            + direction[2] * direction[2])
            .sqrt();
        if len == 0.0 {
            return Err(PickError::InvalidRay("direction is the zero vector".into()));
        }
        Ok(Self {
            origin_m,
            direction: [direction[0] / len, direction[1] / len, direction[2] / len],
        })
    }
}

/// A display tessellation plus the identity it is allowed to be picked
/// against. `geometry_revision` is the caller's stamp for the exact geometry
/// the triangles came from (the exact recompute `body_hash`); a pick against
/// any other revision is refused, so stale triangles cannot select a face of
/// newer geometry.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PickableTessellation {
    pub part_id: String,
    pub geometry_revision: String,
    pub positions_m: Vec<[f64; 3]>,
    pub triangles: Vec<[usize; 3]>,
    /// `None` is the explicit unavailable state: the producing kernel did
    /// not report which face emitted each triangle (e.g. FreeCAD/mock
    /// tessellation, or an OCCT face without triangulation). Picking such a
    /// tessellation refuses by name.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub provenance: Option<TessellationProvenance>,
}

/// One resolved face pick.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FacePick {
    pub part_id: String,
    pub geometry_revision: String,
    /// Kernel face id from provenance (positive; bb-geom/1 topology ids).
    pub kernel_face_id: usize,
    /// `F<kernel_face_id>`, the id shape named selections and topological
    /// rebinding already use (`kernel_faces_as_topology`).
    pub kernel_id: String,
    pub triangle_index: usize,
    /// Distance from the ray origin to the hit, metres, always positive.
    pub distance_m: f64,
    pub point_m: [f64; 3],
    /// Barycentric coordinates `[w, u, v]` of the hit in its triangle.
    pub barycentric: [f64; 3],
    /// True when the ray met the triangle's winding side.
    pub front_face: bool,
}

/// Every refusal is named; there is no generic "pick failed" and no fallback
/// identity.
#[derive(Debug, Clone, PartialEq)]
pub enum PickError {
    InvalidRay(String),
    /// Only face picking is implemented; other kinds have no display
    /// geometry/provenance yet.
    UnsupportedKind {
        kind: SelectionKind,
    },
    PartMismatch {
        expected: String,
        actual: String,
    },
    StaleRevision {
        expected: String,
        actual: String,
    },
    /// The tessellation carries no triangle-to-face provenance.
    ProvenanceUnavailable {
        part_id: String,
        geometry_revision: String,
    },
    /// Provenance exists but does not line up with the triangles.
    InvalidProvenance(String),
    /// The tessellation itself is malformed (bad indices, non-finite data).
    InvalidTessellation(String),
    /// Two different faces are hit at (nearly) the same distance.
    AmbiguousHit {
        kernel_face_ids: Vec<usize>,
        distance_m: f64,
    },
}

impl std::fmt::Display for PickError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            PickError::InvalidRay(detail) => write!(f, "picking_invalid_ray: {detail}"),
            PickError::UnsupportedKind { kind } => write!(
                f,
                "picking_unsupported_kind: {kind:?} picking is not implemented; only Face has display provenance"
            ),
            PickError::PartMismatch { expected, actual } => write!(
                f,
                "picking_part_mismatch: tessellation is part '{actual}', pick was for part '{expected}'"
            ),
            PickError::StaleRevision { expected, actual } => write!(
                f,
                "picking_stale_revision: tessellation geometry revision '{actual}' does not match current revision '{expected}'; recompute before picking"
            ),
            PickError::ProvenanceUnavailable {
                part_id,
                geometry_revision,
            } => write!(
                f,
                "picking_provenance_unavailable: tessellation of part '{part_id}' at revision '{geometry_revision}' carries no triangle-to-face provenance; face identity will not be guessed"
            ),
            PickError::InvalidProvenance(detail) => {
                write!(f, "picking_invalid_provenance: {detail}")
            }
            PickError::InvalidTessellation(detail) => {
                write!(f, "picking_invalid_tessellation: {detail}")
            }
            PickError::AmbiguousHit {
                kernel_face_ids,
                distance_m,
            } => write!(
                f,
                "picking_ambiguous_hit: faces {kernel_face_ids:?} are all hit at {distance_m} m; click away from the shared edge"
            ),
        }
    }
}

impl std::error::Error for PickError {}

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

/// Picks the closest B-rep face hit by `ray` in `tessellation`.
///
/// `expected_part_id` / `expected_revision` are the caller's current part and
/// geometry revision; a mismatch refuses before any triangle is tested, so a
/// stale display mesh can never select a face of the current geometry.
/// Returns `Ok(None)` for a clean miss.
pub fn pick_face(
    tessellation: &PickableTessellation,
    expected_part_id: &str,
    expected_revision: &str,
    ray: &PickRay,
    kind_filter: SelectionKind,
) -> Result<Option<FacePick>, PickError> {
    if kind_filter != SelectionKind::Face {
        return Err(PickError::UnsupportedKind { kind: kind_filter });
    }
    if tessellation.part_id != expected_part_id {
        return Err(PickError::PartMismatch {
            expected: expected_part_id.to_string(),
            actual: tessellation.part_id.clone(),
        });
    }
    if expected_revision.is_empty() || tessellation.geometry_revision != expected_revision {
        return Err(PickError::StaleRevision {
            expected: expected_revision.to_string(),
            actual: tessellation.geometry_revision.clone(),
        });
    }
    let provenance =
        tessellation
            .provenance
            .as_ref()
            .ok_or_else(|| PickError::ProvenanceUnavailable {
                part_id: tessellation.part_id.clone(),
                geometry_revision: tessellation.geometry_revision.clone(),
            })?;
    if provenance.triangle_face_ids.len() != tessellation.triangles.len() {
        return Err(PickError::InvalidProvenance(format!(
            "{} triangle face ids for {} triangles; provenance does not describe this tessellation",
            provenance.triangle_face_ids.len(),
            tessellation.triangles.len()
        )));
    }
    if let Some(index) = provenance.triangle_face_ids.iter().position(|id| *id == 0) {
        return Err(PickError::InvalidProvenance(format!(
            "triangle {index} names kernel face id 0; bb-geom/1 kernel face ids are positive"
        )));
    }
    for (index, position) in tessellation.positions_m.iter().enumerate() {
        if position.iter().any(|v| !v.is_finite()) {
            return Err(PickError::InvalidTessellation(format!(
                "position {index} {position:?} is not finite"
            )));
        }
    }

    // Möller–Trumbore, both sides. A zero determinant is a degenerate or
    // ray-parallel triangle: it cannot be hit, it is not floored into one.
    let mut best: Option<FacePick> = None;
    let mut tied_face_ids: Vec<usize> = Vec::new();
    for (triangle_index, triangle) in tessellation.triangles.iter().enumerate() {
        let mut vertices = [[0.0; 3]; 3];
        for (slot, vertex_index) in triangle.iter().enumerate() {
            vertices[slot] = *tessellation.positions_m.get(*vertex_index).ok_or_else(|| {
                PickError::InvalidTessellation(format!(
                    "triangle {triangle_index} references vertex {vertex_index} of {} positions",
                    tessellation.positions_m.len()
                ))
            })?;
        }
        let [a, b, c] = vertices;
        let edge1 = sub(b, a);
        let edge2 = sub(c, a);
        let pvec = cross(ray.direction, edge2);
        let det = dot(edge1, pvec);
        if det == 0.0 {
            continue;
        }
        let inv_det = 1.0 / det;
        let tvec = sub(ray.origin_m, a);
        let u = dot(tvec, pvec) * inv_det;
        if !(-PICK_BARYCENTRIC_EPSILON..=1.0 + PICK_BARYCENTRIC_EPSILON).contains(&u) {
            continue;
        }
        let qvec = cross(tvec, edge1);
        let v = dot(ray.direction, qvec) * inv_det;
        if v < -PICK_BARYCENTRIC_EPSILON || u + v > 1.0 + PICK_BARYCENTRIC_EPSILON {
            continue;
        }
        let distance_m = dot(edge2, qvec) * inv_det;
        if distance_m <= 0.0 || !distance_m.is_finite() {
            continue;
        }
        let kernel_face_id = provenance.triangle_face_ids[triangle_index];
        match &best {
            None => {
                best = Some(make_pick(
                    tessellation,
                    ray,
                    triangle_index,
                    kernel_face_id,
                    distance_m,
                    u,
                    v,
                    edge1,
                    edge2,
                ));
                tied_face_ids.clear();
            }
            Some(current) if distance_m < current.distance_m - PICK_TIE_EPSILON_M => {
                best = Some(make_pick(
                    tessellation,
                    ray,
                    triangle_index,
                    kernel_face_id,
                    distance_m,
                    u,
                    v,
                    edge1,
                    edge2,
                ));
                tied_face_ids.clear();
            }
            Some(current)
                if (distance_m - current.distance_m).abs() <= PICK_TIE_EPSILON_M
                    && kernel_face_id != current.kernel_face_id =>
            {
                if !tied_face_ids.contains(&kernel_face_id) {
                    tied_face_ids.push(kernel_face_id);
                }
            }
            Some(_) => {}
        }
    }

    match best {
        None => Ok(None),
        Some(pick) if tied_face_ids.is_empty() => Ok(Some(pick)),
        Some(pick) => {
            let mut kernel_face_ids = vec![pick.kernel_face_id];
            kernel_face_ids.extend(tied_face_ids);
            kernel_face_ids.sort_unstable();
            Err(PickError::AmbiguousHit {
                kernel_face_ids,
                distance_m: pick.distance_m,
            })
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn make_pick(
    tessellation: &PickableTessellation,
    ray: &PickRay,
    triangle_index: usize,
    kernel_face_id: usize,
    distance_m: f64,
    u: f64,
    v: f64,
    edge1: [f64; 3],
    edge2: [f64; 3],
) -> FacePick {
    FacePick {
        part_id: tessellation.part_id.clone(),
        geometry_revision: tessellation.geometry_revision.clone(),
        kernel_face_id,
        kernel_id: format!("F{kernel_face_id}"),
        triangle_index,
        distance_m,
        point_m: [
            ray.origin_m[0] + ray.direction[0] * distance_m,
            ray.origin_m[1] + ray.direction[1] * distance_m,
            ray.origin_m[2] + ray.direction[2] * distance_m,
        ],
        barycentric: [1.0 - u - v, u, v],
        front_face: dot(ray.direction, cross(edge1, edge2)) < 0.0,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Two unit quads facing +Z at z=0 (face 7) and z=-1 (face 9), plus a
    /// degenerate triangle (face 11). Triangle order deliberately does not
    /// match face-id order.
    fn tessellation() -> PickableTessellation {
        PickableTessellation {
            part_id: "bracket".into(),
            geometry_revision: "rev-1".into(),
            positions_m: vec![
                // quad A, z = 0
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [1.0, 1.0, 0.0],
                [0.0, 1.0, 0.0],
                // quad B, z = -1
                [0.0, 0.0, -1.0],
                [1.0, 0.0, -1.0],
                [1.0, 1.0, -1.0],
                [0.0, 1.0, -1.0],
            ],
            triangles: vec![
                [4, 5, 6], // B first on purpose
                [4, 6, 7],
                [0, 1, 2], // A
                [0, 2, 3],
                [0, 0, 1], // degenerate
            ],
            provenance: Some(TessellationProvenance {
                triangle_face_ids: vec![9, 9, 7, 7, 11],
            }),
        }
    }

    fn ray(origin: [f64; 3], direction: [f64; 3]) -> PickRay {
        PickRay::new(origin, direction).unwrap()
    }

    #[test]
    fn closest_hit_wins_and_reports_provenance_face() {
        let tess = tessellation();
        let pick = pick_face(
            &tess,
            "bracket",
            "rev-1",
            &ray([0.25, 0.25, 2.0], [0.0, 0.0, -1.0]),
            SelectionKind::Face,
        )
        .unwrap()
        .unwrap();
        assert_eq!(pick.kernel_face_id, 7);
        assert_eq!(pick.kernel_id, "F7");
        assert_eq!(pick.distance_m, 2.0);
        assert_eq!(pick.point_m, [0.25, 0.25, 0.0]);
        assert!(pick.front_face);
    }

    #[test]
    fn miss_returns_none_and_backface_is_pickable() {
        let tess = tessellation();
        let miss = pick_face(
            &tess,
            "bracket",
            "rev-1",
            &ray([2.0, 2.0, 2.0], [0.0, 0.0, -1.0]),
            SelectionKind::Face,
        )
        .unwrap();
        assert!(miss.is_none());
        // From below, quad B is closest and seen from its back side.
        let pick = pick_face(
            &tess,
            "bracket",
            "rev-1",
            &ray([0.25, 0.25, -3.0], [0.0, 0.0, 1.0]),
            SelectionKind::Face,
        )
        .unwrap()
        .unwrap();
        assert_eq!(pick.kernel_face_id, 9);
        assert!(!pick.front_face);
        // Hits behind the origin are not hits.
        let behind = pick_face(
            &tess,
            "bracket",
            "rev-1",
            &ray([0.25, 0.25, 2.0], [0.0, 0.0, 1.0]),
            SelectionKind::Face,
        )
        .unwrap();
        assert!(behind.is_none());
    }

    #[test]
    fn missing_provenance_is_refused_by_name() {
        let mut tess = tessellation();
        tess.provenance = None;
        let err = pick_face(
            &tess,
            "bracket",
            "rev-1",
            &ray([0.25, 0.25, 2.0], [0.0, 0.0, -1.0]),
            SelectionKind::Face,
        )
        .unwrap_err();
        assert!(matches!(err, PickError::ProvenanceUnavailable { .. }));
        assert!(err.to_string().contains("picking_provenance_unavailable"));
    }

    #[test]
    fn stale_revision_and_part_mismatch_are_refused_by_name() {
        let tess = tessellation();
        let r = ray([0.25, 0.25, 2.0], [0.0, 0.0, -1.0]);
        let err = pick_face(&tess, "bracket", "rev-2", &r, SelectionKind::Face).unwrap_err();
        assert!(matches!(err, PickError::StaleRevision { .. }));
        assert!(err.to_string().contains("picking_stale_revision"));
        let err = pick_face(&tess, "other", "rev-1", &r, SelectionKind::Face).unwrap_err();
        assert!(matches!(err, PickError::PartMismatch { .. }));
    }

    #[test]
    fn malformed_provenance_and_tessellation_are_refused_by_name() {
        let r = ray([0.25, 0.25, 2.0], [0.0, 0.0, -1.0]);
        let mut tess = tessellation();
        tess.provenance = Some(TessellationProvenance {
            triangle_face_ids: vec![7, 7],
        });
        let err = pick_face(&tess, "bracket", "rev-1", &r, SelectionKind::Face).unwrap_err();
        assert!(matches!(err, PickError::InvalidProvenance(_)));

        let mut tess = tessellation();
        tess.provenance = Some(TessellationProvenance {
            triangle_face_ids: vec![9, 9, 0, 7, 11],
        });
        let err = pick_face(&tess, "bracket", "rev-1", &r, SelectionKind::Face).unwrap_err();
        assert!(matches!(err, PickError::InvalidProvenance(_)));

        let mut tess = tessellation();
        tess.triangles[2] = [0, 1, 99];
        let err = pick_face(&tess, "bracket", "rev-1", &r, SelectionKind::Face).unwrap_err();
        assert!(matches!(err, PickError::InvalidTessellation(_)));
    }

    #[test]
    fn edge_filter_and_bad_ray_are_refused_by_name() {
        let tess = tessellation();
        let err = pick_face(
            &tess,
            "bracket",
            "rev-1",
            &ray([0.25, 0.25, 2.0], [0.0, 0.0, -1.0]),
            SelectionKind::Edge,
        )
        .unwrap_err();
        assert!(matches!(err, PickError::UnsupportedKind { .. }));
        assert!(matches!(
            PickRay::new([0.0; 3], [0.0; 3]).unwrap_err(),
            PickError::InvalidRay(_)
        ));
        assert!(matches!(
            PickRay::new([f64::NAN, 0.0, 0.0], [0.0, 0.0, -1.0]).unwrap_err(),
            PickError::InvalidRay(_)
        ));
    }

    #[test]
    fn coincident_faces_are_ambiguous_not_guessed() {
        let mut tess = tessellation();
        // Move quad B onto quad A's plane: same surface, different face.
        for position in &mut tess.positions_m[4..] {
            position[2] = 0.0;
        }
        let err = pick_face(
            &tess,
            "bracket",
            "rev-1",
            &ray([0.25, 0.25, 2.0], [0.0, 0.0, -1.0]),
            SelectionKind::Face,
        )
        .unwrap_err();
        match err {
            PickError::AmbiguousHit {
                kernel_face_ids, ..
            } => assert_eq!(kernel_face_ids, vec![7, 9]),
            other => panic!("expected ambiguous hit, got {other:?}"),
        }
    }
}
