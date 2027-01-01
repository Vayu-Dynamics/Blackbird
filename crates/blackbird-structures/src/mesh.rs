// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! FEA mesh types, Route A in-code generators, Route B external Gmsh `.msh`
//! intake, CAD surface conversion, and mandatory mesh validation.

use std::collections::{BTreeMap, HashMap, HashSet};
use std::path::Path;
use std::process::Command;

use blackbird_cad::{CadUnits, ValidatedMesh};
use blackbird_core::scene::{MeshPhysicalGroup, MeshSpec};
use blackbird_core::{MaterialAssignment, NamedSelection, SelectionTarget};
use serde::{Deserialize, Serialize};
use thiserror::Error;

#[derive(Debug, Error)]
pub enum MeshError {
    #[error("I/O error on mesh '{path}': {source}")]
    Io {
        path: String,
        #[source]
        source: std::io::Error,
    },
    #[error("Gmsh CLI ('gmsh') is not installed or failed to launch: {0}. Install Gmsh and ensure 'gmsh' is on PATH.")]
    GmshUnavailable(String),
    #[error("Gmsh exited with status {code}: {stderr}")]
    GmshFailed { code: i32, stderr: String },
    #[error("Gmsh worker was cancelled while meshing '{path}'")]
    GmshCancelled { path: String },
    #[error("Gmsh worker timed out after {timeout_s:.3} s while meshing '{path}'")]
    GmshTimeout { path: String, timeout_s: f64 },
    #[error("Gmsh .msh parse error: {0}")]
    MshParse(String),
    #[error("mesh validation failed: {0}")]
    InvalidMesh(String),
    /// §10.6 resource cap: the produced mesh is larger than the caller's
    /// element/node budget. Refused by name with the actual count and the
    /// limit, never truncated or silently accepted.
    #[error("mesh resource limit exceeded: {actual} {kind} > max_{kind} {limit}; coarsen the mesh size or raise the cap explicitly")]
    ResourceLimitExceeded {
        /// `"elements"` or `"nodes"`.
        kind: &'static str,
        actual: usize,
        limit: usize,
    },
}

/// Default §10.6 element budget for one produced volume mesh. Matches the
/// mesh-study per-level default (`MeshStudyConfig::max_elements`).
pub const DEFAULT_MAX_MESH_ELEMENTS: usize = 250_000;
/// Default §10.6 node budget for one produced volume mesh. A Tet4 mesh
/// carries roughly one node per five to six elements in the interior, so
/// 150_000 nodes sits well above the node count a 250_000-element mesh
/// normally produces while still bounding a surface-heavy or otherwise
/// pathological mesh before it reaches the solver.
pub const DEFAULT_MAX_MESH_NODES: usize = 150_000;

/// Hard resource caps (§10.6) on one produced mesh. Checked against the
/// actual node/element counts as soon as a mesh exists, before heavier
/// validation or solving spends work on an oversized mesh.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MeshResourceLimits {
    pub max_elements: usize,
    pub max_nodes: usize,
}

impl Default for MeshResourceLimits {
    fn default() -> Self {
        Self {
            max_elements: DEFAULT_MAX_MESH_ELEMENTS,
            max_nodes: DEFAULT_MAX_MESH_NODES,
        }
    }
}

impl MeshResourceLimits {
    /// Default limits with per-field overrides (e.g. the persisted
    /// `MeshSettings::max_elements` / `max_nodes` caps); `None` keeps the
    /// documented default for that field.
    pub fn with_overrides(max_elements: Option<usize>, max_nodes: Option<usize>) -> Self {
        let defaults = Self::default();
        Self {
            max_elements: max_elements.unwrap_or(defaults.max_elements),
            max_nodes: max_nodes.unwrap_or(defaults.max_nodes),
        }
    }

    /// Refuses a zero cap by field name: a zero budget can never be met
    /// and almost always means a mis-set configuration, not intent.
    pub fn validate(&self) -> Result<(), MeshError> {
        if self.max_elements == 0 {
            return Err(MeshError::InvalidMesh(
                "mesh resource limit field 'max_elements' must be > 0".into(),
            ));
        }
        if self.max_nodes == 0 {
            return Err(MeshError::InvalidMesh(
                "mesh resource limit field 'max_nodes' must be > 0".into(),
            ));
        }
        Ok(())
    }

    /// Checks actual counts against the caps. Elements are reported
    /// first when both caps are exceeded (the element budget is the
    /// primary mesh-study limit); either refusal is the typed
    /// [`MeshError::ResourceLimitExceeded`].
    pub fn check(&self, node_count: usize, element_count: usize) -> Result<(), MeshError> {
        self.validate()?;
        if element_count > self.max_elements {
            return Err(MeshError::ResourceLimitExceeded {
                kind: "elements",
                actual: element_count,
                limit: self.max_elements,
            });
        }
        if node_count > self.max_nodes {
            return Err(MeshError::ResourceLimitExceeded {
                kind: "nodes",
                actual: node_count,
                limit: self.max_nodes,
            });
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum ElementKind {
    Bar2,
    Beam2,
    Tri3,
    Tri6,
    Quad4,
    Tet4,
    Tet10,
    Hex8,
}

impl ElementKind {
    pub fn expected_node_count(self) -> usize {
        match self {
            Self::Bar2 | Self::Beam2 => 2,
            Self::Tri3 => 3,
            Self::Tri6 => 6,
            Self::Quad4 | Self::Tet4 => 4,
            Self::Tet10 => 10,
            Self::Hex8 => 8,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct ElementRecord {
    pub id: usize,
    pub kind: ElementKind,
    pub nodes: Vec<usize>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub physical_tag: Option<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Default)]
#[serde(deny_unknown_fields)]
pub struct StructMesh {
    pub nodes: Vec<[f64; 3]>,
    pub elements: Vec<ElementRecord>,
    #[serde(default)]
    pub node_sets: HashMap<String, Vec<usize>>,
    #[serde(default)]
    pub element_sets: HashMap<String, Vec<usize>>,
}

/// Measure at or below this magnitude is degenerate. This is the same
/// threshold [`StructMesh::validate`] uses, so quality and validation
/// never disagree about which elements are degenerate.
pub const MESH_QUALITY_DEGENERATE_MEASURE_EPS: f64 = 1e-15;
/// Aspect ratio (longest edge / shortest edge) above this is warned about.
pub const MESH_QUALITY_ASPECT_RATIO_WARN: f64 = 10.0;
/// Tet4 mean-ratio quality below this is warned about.
pub const MESH_QUALITY_TET_MEAN_RATIO_WARN: f64 = 0.1;
/// Hex8 scaled Jacobian below this is warned about. This is a
/// display/warning threshold only (0.2 is a common poor-element cutoff
/// for the scaled Jacobian): it is not a validation gate and never
/// changes [`StructMesh::validate`] behaviour.
pub const MESH_QUALITY_HEX8_SCALED_JACOBIAN_WARN: f64 = 0.2;
/// Tri3 mean-ratio quality below this is warned about. This is a
/// display/warning threshold only: it is not a validation gate and
/// never changes [`StructMesh::validate`] behaviour.
pub const MESH_QUALITY_TRI_MEAN_RATIO_WARN: f64 = 0.2;
/// Quad4 scaled Jacobian below this is warned about. This is a
/// display/warning threshold only (0.2 is a common poor-element cutoff
/// for the scaled Jacobian): it is not a validation gate and never
/// changes [`StructMesh::validate`] behaviour.
pub const MESH_QUALITY_QUAD4_SCALED_JACOBIAN_WARN: f64 = 0.2;
/// Tri3/Quad4 skewness above this is warned about. This is a
/// display/warning threshold only, matching the CAD mesh pipeline's
/// default `max_skewness` (0.85): it is not a validation gate and
/// never changes [`StructMesh::validate`] behaviour.
pub const MESH_QUALITY_SKEWNESS_WARN: f64 = 0.85;

/// Pure mesh-quality summary (plan 12H §10.2) plus the global
/// characteristic size (§10.4). Produced by [`StructMesh::quality_report`];
/// it never panics on malformed input — bad elements are counted and
/// skipped instead.
///
/// Definitions:
/// - Element measures follow [`StructMesh::validate`]: Bar2/Beam2 length,
///   Tri3 area, Quad4 diagonal-cross area, Tet4 signed volume, Hex8
///   5-tet-decomposition approximate signed volume.
/// - Volume statistics are over the *signed* volumes of measured
///   (well-formed, finite) Tet4/Hex8 elements, so inverted elements pull
///   the mean down and show up in the minimum.
///   `total_positive_volume_m3` sums only positive signed volumes;
///   `total_signed_volume_m3` sums all of them.
/// - Aspect ratio is longest edge / shortest edge over the element's
///   edges (Tet4 6, Hex8 12, Tri3 3, Quad4 4 perimeter edges; Bar2/Beam2
///   are not measured). Elements with a zero-length edge have no finite
///   aspect ratio and are excluded from the statistics (counted
///   degenerate instead).
/// - Tet4 mean-ratio quality is `q = 12 * (3V)^(2/3) / sum(edge_len^2)`
///   for positive-volume tets only, in `(0, 1]`, with 1 = equilateral.
///   Inverted and degenerate tets are excluded from `q` and counted in
///   `inverted_count` / `degenerate_count`.
/// - `degenerate_count` counts elements whose measure magnitude is
///   `<= MESH_QUALITY_DEGENERATE_MEASURE_EPS` (for signed volumes the
///   magnitude, so an inverted element is not double-counted) or that
///   have a zero-length measured edge. `inverted_count` counts Tet4/Hex8
///   elements with signed volume `< -MESH_QUALITY_DEGENERATE_MEASURE_EPS`,
///   plus Hex8 elements that are only locally inverted or degenerate:
///   minimum Jacobian determinant over the 8 corners and the 2x2x2 Gauss
///   points `<= MESH_QUALITY_DEGENERATE_MEASURE_EPS` even when the
///   approximate signed volume is still positive (counted once), plus
///   Quad4 elements whose minimum sampled signed Jacobian (4 corners +
///   2x2 Gauss points, projected on the diagonal-cross normal — the
///   exact sign test `quad4_shell_mass` refuses on) is `<= 0` while
///   the diagonal-cross area stays positive: a bowtie or concave
///   corner the area alone cannot catch.
///   `nonfinite_count` counts elements referencing a non-finite node
///   coordinate or producing a non-finite measure/edge.
///   `malformed_count` counts elements with the wrong node count for
///   their kind or an out-of-range node index. Malformed and non-finite
///   elements are excluded from every statistic.
/// - Hex8 scaled Jacobian is the element shape quality in `[-1, 1]`:
///   at each of the 8 corners, `det([a b c]) / (|a| |b| |c|)` where
///   `a`, `b`, `c` are the three edge vectors meeting at that corner,
///   each oriented along the positive natural axis (`xi`, `eta`,
///   `zeta`) it runs parallel to, so a perfect unit cube scores `+1`
///   at every corner. The element value is the minimum over its
///   corners: `1` is a perfect cube, `0` is degenerate (coplanar
///   corner edges), and a negative value is inverted at that corner.
///   Inverted Hex8 elements are measured (their negative value is the
///   point), unlike Tet4 `q`; elements with a zero-length or
///   non-finite corner edge are excluded from the statistics (counted
///   via `degenerate_count` / `nonfinite_count` instead), so the
///   report never carries a NaN here. This is a corner-only metric:
///   interior distortion between corners is not sampled, so a good
///   scaled Jacobian does not prove the element is valid — the
///   sampled Jacobian determinant in [`StructMesh::validate`] still
///   governs inversion refusal. Values below
///   [`MESH_QUALITY_HEX8_SCALED_JACOBIAN_WARN`] only warn.
/// - Tri3 mean-ratio quality is `q = 4 * sqrt(3) * area /
///   sum(edge_len^2)` over the 3 edges, in `(0, 1]`, with 1 =
///   equilateral. Unlike edge aspect ratio it also catches skew: a
///   sliver with two long near-parallel edges scores near 0. Only
///   triangles with area above
///   `MESH_QUALITY_DEGENERATE_MEASURE_EPS` are measured; degenerate
///   triangles are excluded from `q` and counted in
///   `degenerate_count`. Values below
///   [`MESH_QUALITY_TRI_MEAN_RATIO_WARN`] only warn.
/// - Quad4 scaled Jacobian is the element shape quality in `[-1, 1]`
///   for perimeter node order. With the reference normal
///   `n = cross(p2 - p0, p3 - p1)` (the diagonal cross product, twice
///   the signed area vector of a planar quad), each corner `i` scores
///   `dot(cross(u, v), n / |n|) / (|u| |v|)`, where `u` and `v` are
///   the edge vectors from corner `i` to its next and previous
///   perimeter neighbours; the element value is the minimum over its
///   4 corners. A unit square in counter-clockwise order scores `+1`,
///   a rhombus scores the sine of its acute corner angle (so skew
///   that aspect ratio misses is caught), a concave corner scores
///   negative, and warping out of plane reduces the value. This is a
///   corner-only metric: distortion between corners is not sampled,
///   so a good scaled Jacobian does not prove the element is valid.
///   Elements whose reference normal is zero or non-finite (including
///   a bowtie, whose diagonal cross product vanishes) or that have a
///   zero-length or non-finite corner edge are excluded from the
///   statistics (counted via `degenerate_count` / `nonfinite_count`
///   instead), so the report never carries a NaN here. Values below
///   [`MESH_QUALITY_QUAD4_SCALED_JACOBIAN_WARN`] only warn.
/// - Tri3/Quad4 skewness is the angle-based shape quality in
///   `[0, 1]`, 0 = ideal, using the same definitions as the CAD mesh
///   pipeline (`blackbird-cad` `tri3_quality` / `quad4_quality`) so
///   the two reports never disagree on a surface element: Tri3
///   skewness is `max((max_angle - 60) / 120, (60 - min_angle) / 60)`
///   over its 3 corner angles in degrees (equilateral = 0), measured
///   only when the area is above
///   `MESH_QUALITY_DEGENERATE_MEASURE_EPS`; Quad4 skewness is
///   `max |corner_angle - 90| / 90` over its 4 perimeter corner
///   angles (square = 0, a 10-degree rhombus = 80/90). Corner angles
///   are the unsigned angle between the two edge vectors, in
///   `[0, 180]` degrees, so a concave Quad4 corner (reflex interior
///   angle) is reported by its smaller angle and can score deceptively
///   low; the Quad4 scaled Jacobian above is the metric that catches
///   concavity, and the two must be read together. Elements with a
///   zero-length or non-finite corner edge are excluded from the
///   statistics (counted via `degenerate_count` / `nonfinite_count`
///   instead), so the report never carries a NaN here. Values above
///   [`MESH_QUALITY_SKEWNESS_WARN`] only warn.
/// - Minimum Jacobian determinant (§10.2) is reported separately for
///   Tet4 and Hex8 because the two determinants are not the same
///   quantity and must not be pooled. For a Tet4 the Jacobian of the
///   affine map from the reference tet is constant, so its
///   determinant is the single exact value `det(J) = 6 * signed
///   volume` in m^3: the sign is the orientation (negative =
///   inverted, zero = degenerate), and a positive value scales with
///   element size, so no absolute positive warn threshold is
///   invented for it. It is measured for exactly the well-formed,
///   finite Tet4 elements that enter the volume statistics above
///   (inverted and degenerate tets included; their non-positive
///   determinant is the point), provided `6 * volume` itself is
///   finite. For a Hex8 the per-element value is the minimum sampled
///   `det(J)` over the 8 corners and the 2x2x2 Gauss points, using
///   the natural-coordinate Jacobian of `element.rs` (the same
///   sampling [`StructMesh::validate`] refuses on): its units are
///   m^3 per unit natural-coordinate volume (a unit cube scores
///   `0.125 = (1/2)^3`, since each natural axis spans `[-1, 1]`), so
///   it too scales with element size and earns no absolute positive
///   warn threshold. The sampled minimum is *not* a proof of
///   positivity everywhere in the element — only at those 16 sample
///   points; distortion between sample points is not seen. It is
///   measured for well-formed, finite Hex8 elements whose sampled
///   minimum is finite (inverted elements included). For both kinds
///   the report carries the minimum over measured elements and the
///   first element attaining it on ties; malformed and non-finite
///   elements are excluded, so the report never carries a NaN here.
///   A minimum `<= MESH_QUALITY_DEGENERATE_MEASURE_EPS` only warns
///   (inverted/degenerate; for Hex8, at the sample points) and never
///   changes [`StructMesh::validate`] behaviour.
/// - Line-element length statistics are over the lengths (the element
///   measure) of measured (well-formed, finite) Bar2/Beam2 elements.
///   Degenerate zero-length lines are included, mirroring the measured
///   surface/volume statistics (whose minimum area/volume can likewise
///   be 0), so the minimum can be 0 and `shortest_line_element_id`
///   names such an element; it is also counted in `degenerate_count`.
///   Malformed and non-finite lines are excluded from every statistic
///   (counted in `malformed_count` / `nonfinite_count` instead).
///   `longest_line_element_id` / `shortest_line_element_id` are the
///   first elements attaining the maximum/minimum on ties. Length
///   alone says nothing about slenderness or buckling without the
///   cross-section, so no warning threshold is invented for it and
///   [`StructMesh::validate`] is untouched by these statistics.
/// - Boundary-face coverage is purely topological: a face of a
///   well-formed Tet4/Hex8 element (correct node count and in-range
///   node indices; coordinate finiteness, degeneracy, and inversion do
///   not affect this count and are reported separately) is a boundary
///   face when it belongs to exactly one volume element, and a
///   non-manifold face when it belongs to more than two. Tet4 faces are
///   its 4 node triples; Hex8 faces are the 6 node quadruples of the
///   [`HEX8_NODE_SIGNS`] ordering (the `element.rs` `HEX_SIGNS`
///   convention). A boundary face is covered only when its sorted
///   node-set exactly matches a well-formed Tri3 (tet face) or Quad4
///   (hex face) surface element in the same mesh: exact node-set match
///   only, with no geometric tolerance, so a geometrically coincident
///   surface element on different nodes does not cover it. Duplicate
///   surface elements do not double-count coverage, and a surface
///   element matching an internal (shared) or non-manifold face covers
///   nothing. Malformed volume and surface elements are excluded.
///   Uncovered boundary faces and non-manifold faces only warn; they
///   never change [`StructMesh::validate`] behaviour. A mesh with no
///   volume elements has no boundary faces and earns no such warning.
/// - `characteristic_size_m` is `h = (total_positive_volume_m3 /
///   volume_element_count)^(1/3)`, `None` when there is no positive
///   volume. It is a single global isotropic size: it assumes the
///   positive volume is spread evenly over the volume elements and says
///   nothing about local grading, anisotropy, or boundary-layer spacing.
/// - `element_counts_by_kind` keys are the snake-case kind names
///   (`bar2`, `beam2`, `tri3`, `quad4`, `tet4`, `hex8`); only kinds
///   present in the mesh appear, and malformed elements are included.
/// - Physical-group coverage counts every element, malformed and
///   non-finite included, mirroring `element_counts_by_kind`. The
///   pre-existing totals keep their meaning: any `Some(physical_tag)`
///   counts in `physical_tagged_element_count` and `None` counts in
///   `untagged_element_count`. `physical_group_element_counts` breaks
///   the tagged total down by named group: a tag that is empty or
///   whitespace-only is not a named group, so such elements are
///   counted in `blank_physical_tag_count` instead of under a blank
///   map key, and
///   `physical_group_element_counts.values().sum() +
///   blank_physical_tag_count == physical_tagged_element_count`
///   always holds for a report this code produces. A non-blank tag is
///   used as the map key exactly as recorded, with no trimming, so
///   `" wall "` and `"wall"` are distinct groups — silently merging
///   them would hide a tagging inconsistency. Blank tags only warn;
///   they never change [`StructMesh::validate`] behaviour.
/// - `unreferenced_node_count` counts nodes that no element's node
///   list references. Only in-range references count (an out-of-range
///   id references nothing), but a reference from a malformed element
///   (wrong node count, non-finite coordinates) still counts: the
///   element does name the node, and its malformation is reported
///   separately. Membership in a node set alone does not count as a
///   reference — element reference is the solver-relevant relation,
///   so a node held only by a set is still unreferenced here. Such
///   nodes only warn; they never change [`StructMesh::validate`]
///   behaviour. In a legacy report written before these fields
///   existed they default to empty/0, which for
///   `unreferenced_node_count` is indistinguishable from a recorded
///   0; readers must not present that default as proof that every
///   node is referenced (see the UI's legacy detection via the
///   physical-group reconciliation above).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Default)]
pub struct MeshQualityReport {
    pub node_count: usize,
    pub element_count: usize,
    #[serde(default)]
    pub element_counts_by_kind: BTreeMap<String, usize>,
    /// Measured (well-formed, finite) Tet4/Hex8 elements.
    pub volume_element_count: usize,
    pub total_signed_volume_m3: f64,
    pub total_positive_volume_m3: f64,
    pub min_element_volume_m3: Option<f64>,
    pub max_element_volume_m3: Option<f64>,
    pub mean_element_volume_m3: Option<f64>,
    /// Measured (well-formed, finite) Tri3/Quad4 elements.
    pub surface_element_count: usize,
    pub min_surface_area_m2: Option<f64>,
    pub max_surface_area_m2: Option<f64>,
    pub mean_surface_area_m2: Option<f64>,
    /// Elements that contributed an aspect ratio.
    pub aspect_measured_count: usize,
    pub aspect_ratio_min: Option<f64>,
    pub aspect_ratio_max: Option<f64>,
    pub aspect_ratio_mean: Option<f64>,
    /// Element id with the largest aspect ratio (first on ties).
    pub worst_aspect_element_id: Option<usize>,
    /// Elements with aspect ratio above [`MESH_QUALITY_ASPECT_RATIO_WARN`].
    pub poor_aspect_count: usize,
    /// Positive-volume Tet4 elements that contributed a mean-ratio `q`.
    pub tet_quality_measured_count: usize,
    pub tet_quality_min: Option<f64>,
    pub tet_quality_mean: Option<f64>,
    /// Tet4 element id with the smallest `q` (first on ties).
    pub worst_tet_id: Option<usize>,
    /// Tets with `q` below [`MESH_QUALITY_TET_MEAN_RATIO_WARN`].
    pub poor_tet_quality_count: usize,
    /// Hex8 elements that contributed a scaled Jacobian (finite nodes,
    /// no zero-length corner edge; inverted elements included).
    #[serde(default)]
    pub hex8_scaled_jacobian_measured_count: usize,
    #[serde(default)]
    pub hex8_scaled_jacobian_min: Option<f64>,
    #[serde(default)]
    pub hex8_scaled_jacobian_mean: Option<f64>,
    /// Hex8 element id with the smallest scaled Jacobian (first on ties).
    #[serde(default)]
    pub worst_hex8_scaled_jacobian_element_id: Option<usize>,
    /// Hex8 elements with scaled Jacobian below
    /// [`MESH_QUALITY_HEX8_SCALED_JACOBIAN_WARN`] (warning only).
    #[serde(default)]
    pub poor_hex8_scaled_jacobian_count: usize,
    /// Tri3 elements that contributed a mean-ratio `q` (area above the
    /// degenerate threshold; degenerate triangles excluded).
    #[serde(default)]
    pub tri_quality_measured_count: usize,
    #[serde(default)]
    pub tri_quality_min: Option<f64>,
    #[serde(default)]
    pub tri_quality_mean: Option<f64>,
    /// Tri3 element id with the smallest `q` (first on ties).
    #[serde(default)]
    pub worst_tri_id: Option<usize>,
    /// Triangles with `q` below [`MESH_QUALITY_TRI_MEAN_RATIO_WARN`]
    /// (warning only).
    #[serde(default)]
    pub poor_tri_quality_count: usize,
    /// Quad4 elements that contributed a scaled Jacobian (finite
    /// nodes, non-zero reference normal, no zero-length corner edge;
    /// concave elements included).
    #[serde(default)]
    pub quad4_scaled_jacobian_measured_count: usize,
    #[serde(default)]
    pub quad4_scaled_jacobian_min: Option<f64>,
    #[serde(default)]
    pub quad4_scaled_jacobian_mean: Option<f64>,
    /// Quad4 element id with the smallest scaled Jacobian (first on
    /// ties).
    #[serde(default)]
    pub worst_quad4_scaled_jacobian_element_id: Option<usize>,
    /// Quad4 elements with scaled Jacobian below
    /// [`MESH_QUALITY_QUAD4_SCALED_JACOBIAN_WARN`] (warning only).
    #[serde(default)]
    pub poor_quad4_scaled_jacobian_count: usize,
    /// Tri3 elements that contributed a skewness (area above the
    /// degenerate threshold; degenerate triangles excluded).
    #[serde(default)]
    pub tri_skewness_measured_count: usize,
    #[serde(default)]
    pub tri_skewness_max: Option<f64>,
    #[serde(default)]
    pub tri_skewness_mean: Option<f64>,
    /// Tri3 element id with the largest skewness (first on ties).
    #[serde(default)]
    pub worst_tri_skewness_element_id: Option<usize>,
    /// Triangles with skewness above [`MESH_QUALITY_SKEWNESS_WARN`]
    /// (warning only).
    #[serde(default)]
    pub poor_tri_skewness_count: usize,
    /// Quad4 elements that contributed a skewness (finite nodes, no
    /// zero-length corner edge).
    #[serde(default)]
    pub quad4_skewness_measured_count: usize,
    #[serde(default)]
    pub quad4_skewness_max: Option<f64>,
    #[serde(default)]
    pub quad4_skewness_mean: Option<f64>,
    /// Quad4 element id with the largest skewness (first on ties).
    #[serde(default)]
    pub worst_quad4_skewness_element_id: Option<usize>,
    /// Quad4 elements with skewness above
    /// [`MESH_QUALITY_SKEWNESS_WARN`] (warning only).
    #[serde(default)]
    pub poor_quad4_skewness_count: usize,
    /// Tet4 elements that contributed a Jacobian determinant
    /// (well-formed and finite, the volume-statistics eligibility;
    /// inverted/degenerate included). See the type-level definitions.
    #[serde(default)]
    pub tet4_jacobian_det_measured_count: usize,
    /// Minimum Tet4 `det(J) = 6 * signed volume` in m^3 over measured
    /// Tet4 elements (constant per element; negative = inverted).
    #[serde(default)]
    pub tet4_jacobian_det_min: Option<f64>,
    /// Tet4 element id with the smallest Jacobian determinant (first
    /// on ties).
    #[serde(default)]
    pub worst_tet4_jacobian_det_element_id: Option<usize>,
    /// Hex8 elements that contributed a sampled Jacobian determinant
    /// (well-formed and finite, with a finite sampled minimum;
    /// inverted included). See the type-level definitions.
    #[serde(default)]
    pub hex8_jacobian_det_measured_count: usize,
    /// Minimum over measured Hex8 elements of each element's minimum
    /// sampled `det(J)` (8 corners + 2x2x2 Gauss points), in m^3 per
    /// unit natural-coordinate volume. Sampled only: positivity at
    /// the sample points does not prove positivity everywhere.
    #[serde(default)]
    pub hex8_jacobian_det_min: Option<f64>,
    /// Hex8 element id with the smallest sampled Jacobian determinant
    /// (first on ties).
    #[serde(default)]
    pub worst_hex8_jacobian_det_element_id: Option<usize>,
    /// Tet10 elements that contributed a sampled minimum scaled Jacobian.
    #[serde(default)]
    pub tet10_scaled_jacobian_measured_count: usize,
    #[serde(default)]
    pub tet10_scaled_jacobian_min: Option<f64>,
    #[serde(default)]
    pub tet10_scaled_jacobian_mean: Option<f64>,
    #[serde(default)]
    pub worst_tet10_scaled_jacobian_element_id: Option<usize>,
    /// Tet10 elements with scaled Jacobian below [`MESH_QUALITY_HEX8_SCALED_JACOBIAN_WARN`].
    #[serde(default)]
    pub poor_tet10_scaled_jacobian_count: usize,
    /// Frobenius Jacobian condition number (`||J||_F * ||J^-1||_F >= 3.0`)
    /// aggregated across measured `Tet4`, `Tet10`, and `Hex8` elements.
    #[serde(default)]
    pub jacobian_condition_measured_count: usize,
    #[serde(default)]
    pub jacobian_condition_max: Option<f64>,
    #[serde(default)]
    pub jacobian_condition_mean: Option<f64>,
    #[serde(default)]
    pub worst_condition_element_id: Option<usize>,
    /// Fixed-bin histogram of scaled Jacobians across measured `Hex8`/`Tet10`/`Quad4`:
    /// `[< 0.0, 0.0..0.2, 0.2..0.5, 0.5..0.8, >= 0.8]`.
    #[serde(default)]
    pub scaled_jacobian_histogram: [usize; 5],
    /// Fixed-bin histogram of aspect ratios across measured elements:
    /// `[< 2.0, 2.0..5.0, 5.0..10.0, 10.0..50.0, >= 50.0]`.
    #[serde(default)]
    pub aspect_ratio_histogram: [usize; 5],
    /// Measured (well-formed, finite) Bar2/Beam2 elements, including
    /// degenerate zero-length lines (length 0).
    #[serde(default)]
    pub line_element_count: usize,
    #[serde(default)]
    pub min_line_length_m: Option<f64>,
    #[serde(default)]
    pub max_line_length_m: Option<f64>,
    #[serde(default)]
    pub mean_line_length_m: Option<f64>,
    /// Bar2/Beam2 element id with the longest length (first on ties).
    #[serde(default)]
    pub longest_line_element_id: Option<usize>,
    /// Bar2/Beam2 element id with the shortest length (first on ties).
    #[serde(default)]
    pub shortest_line_element_id: Option<usize>,
    /// Faces of well-formed Tet4/Hex8 elements (correct node count,
    /// in-range node indices) belonging to exactly one volume element.
    /// Topological only: no geometric test. See the type-level
    /// definitions for the face conventions and exclusions.
    #[serde(default)]
    pub boundary_face_count: usize,
    /// Boundary faces whose sorted node-set exactly matches a
    /// well-formed Tri3 (tet face) or Quad4 (hex face) surface element
    /// in the same mesh. Exact node-set match only, no geometric
    /// tolerance; duplicate surface elements do not double-count.
    #[serde(default)]
    pub covered_boundary_face_count: usize,
    /// `boundary_face_count - covered_boundary_face_count`.
    #[serde(default)]
    pub uncovered_boundary_face_count: usize,
    /// Faces shared by more than two well-formed volume elements,
    /// which indicates a broken (non-manifold) volume mesh. Such faces
    /// are neither boundary nor covered, even if a surface element
    /// matches their node-set.
    #[serde(default)]
    pub non_manifold_face_count: usize,
    pub degenerate_count: usize,
    pub inverted_count: usize,
    pub nonfinite_count: usize,
    pub malformed_count: usize,
    pub characteristic_size_m: Option<f64>,
    pub node_set_count: usize,
    pub element_set_count: usize,
    pub physical_tagged_element_count: usize,
    pub untagged_element_count: usize,
    /// Per-physical-group element counts keyed by the exact
    /// non-blank `physical_tag` string (no trimming; `" wall "` and
    /// `"wall"` are distinct). Every element counts, malformed and
    /// non-finite included. Empty/whitespace-only tags are not named
    /// groups and are counted in `blank_physical_tag_count` instead,
    /// so `values().sum() + blank_physical_tag_count ==
    /// physical_tagged_element_count`. Defaults to empty in legacy
    /// reports written before this field existed.
    #[serde(default)]
    pub physical_group_element_counts: BTreeMap<String, usize>,
    /// Elements whose `physical_tag` is `Some` but empty or
    /// whitespace-only. They still count in
    /// `physical_tagged_element_count` (its meaning is unchanged)
    /// but belong to no named group. Defaults to 0 in legacy
    /// reports.
    #[serde(default)]
    pub blank_physical_tag_count: usize,
    /// Nodes referenced by no element's node list (in-range
    /// references only; a malformed element's in-range references
    /// still count, node-set membership alone does not). Defaults
    /// to 0 in legacy reports, where 0 is indistinguishable from a
    /// recorded "every node referenced".
    #[serde(default)]
    pub unreferenced_node_count: usize,
    /// Human-readable poor-quality warnings with counts; empty when clean.
    #[serde(default)]
    pub warnings: Vec<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct MeshValidationReport {
    pub valid: bool,
    pub node_count: usize,
    pub element_count: usize,
    pub min_jacobian_or_measure: f64,
    pub errors: Vec<String>,
    pub warnings: Vec<String>,
}

impl StructMesh {
    pub fn from_cad_surface(cad: &ValidatedMesh) -> Result<Self, MeshError> {
        if !cad.report.valid_for_solver {
            return Err(MeshError::InvalidMesh(
                "CAD surface mesh is not valid_for_solver".to_string(),
            ));
        }
        let nodes = cad.vertices_m.clone();
        let elements = cad
            .triangles
            .iter()
            .enumerate()
            .map(|(id, &[a, b, c])| ElementRecord {
                id,
                kind: ElementKind::Tri3,
                nodes: vec![a, b, c],
                physical_tag: Some("surface".to_string()),
            })
            .collect();
        let mesh = Self {
            nodes,
            elements,
            node_sets: HashMap::new(),
            element_sets: HashMap::new(),
        };
        let report = mesh.validate();
        if !report.valid {
            return Err(MeshError::InvalidMesh(report.errors.join("; ")));
        }
        Ok(mesh)
    }

    /// Loads a CAD surface file (STL/PLY/OBJ/3MF, units given explicitly
    /// and never guessed), validates it via `blackbird-cad`, and converts
    /// the validated surface to a triangle `StructMesh`.
    ///
    /// I/O failures from `blackbird-cad` map to [`MeshError::Io`]; every
    /// other CAD error (parse, unsupported format, unknown units) maps to
    /// [`MeshError::InvalidMesh`] carrying the CAD error's [`Display`]
    /// text, so no new error variant is needed.
    pub fn from_cad_file(path: &Path, units: CadUnits) -> Result<Self, MeshError> {
        let validated =
            blackbird_cad::load_and_validate_mesh(path, units).map_err(|err| match err {
                blackbird_cad::CadError::Io {
                    path: cad_path,
                    source,
                } => MeshError::Io {
                    path: cad_path,
                    source,
                },
                other => MeshError::InvalidMesh(other.to_string()),
            })?;
        Self::from_cad_surface(&validated)
    }

    pub fn validate(&self) -> MeshValidationReport {
        let mut errors = Vec::new();
        let warnings = Vec::new();
        let mut min_measure = f64::INFINITY;

        if self.nodes.is_empty() {
            errors.push("mesh has 0 nodes".to_string());
        }
        if self.elements.is_empty() {
            errors.push("mesh has 0 elements".to_string());
        }

        for (i, n) in self.nodes.iter().enumerate() {
            if !n.iter().all(|v| v.is_finite()) {
                errors.push(format!("node {i} has non-finite coordinates"));
                break;
            }
        }

        // Loads and results name elements by `id`, so a duplicated id makes
        // a load's target (and a result row) ambiguous.
        let mut seen_ids = std::collections::HashSet::new();
        for el in &self.elements {
            if !seen_ids.insert(el.id) {
                errors.push(format!(
                    "element id {} appears more than once; element ids must be unique",
                    el.id
                ));
                break;
            }
        }

        for el in &self.elements {
            let expected = el.kind.expected_node_count();
            if el.nodes.len() != expected {
                errors.push(format!(
                    "element {} ({:?}) has {} nodes, expected {expected}",
                    el.id,
                    el.kind,
                    el.nodes.len()
                ));
                continue;
            }
            if el.nodes.iter().any(|&nid| nid >= self.nodes.len()) {
                errors.push(format!("element {} references out-of-range node", el.id));
                continue;
            }
            let measure = match el.kind {
                ElementKind::Bar2 | ElementKind::Beam2 => {
                    let a = self.nodes[el.nodes[0]];
                    let b = self.nodes[el.nodes[1]];
                    ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2) + (b[2] - a[2]).powi(2)).sqrt()
                }
                ElementKind::Tri3 | ElementKind::Tri6 => {
                    let a = self.nodes[el.nodes[0]];
                    let b = self.nodes[el.nodes[1]];
                    let c = self.nodes[el.nodes[2]];
                    let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
                    let ac = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
                    let cr = [
                        ab[1] * ac[2] - ab[2] * ac[1],
                        ab[2] * ac[0] - ab[0] * ac[2],
                        ab[0] * ac[1] - ab[1] * ac[0],
                    ];
                    0.5 * (cr[0] * cr[0] + cr[1] * cr[1] + cr[2] * cr[2]).sqrt()
                }
                ElementKind::Quad4 => {
                    let p: Vec<[f64; 3]> = el.nodes.iter().map(|&i| self.nodes[i]).collect();
                    let d1 = [p[2][0] - p[0][0], p[2][1] - p[0][1], p[2][2] - p[0][2]];
                    let d2 = [p[3][0] - p[1][0], p[3][1] - p[1][1], p[3][2] - p[1][2]];
                    let cr = [
                        d1[1] * d2[2] - d1[2] * d2[1],
                        d1[2] * d2[0] - d1[0] * d2[2],
                        d1[0] * d2[1] - d1[1] * d2[0],
                    ];
                    0.5 * (cr[0] * cr[0] + cr[1] * cr[1] + cr[2] * cr[2]).sqrt()
                }
                ElementKind::Tet4 | ElementKind::Tet10 => {
                    let a = self.nodes[el.nodes[0]];
                    let b = self.nodes[el.nodes[1]];
                    let c = self.nodes[el.nodes[2]];
                    let d = self.nodes[el.nodes[3]];
                    let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
                    let ac = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
                    let ad = [d[0] - a[0], d[1] - a[1], d[2] - a[2]];
                    let cr = [
                        ab[1] * ac[2] - ab[2] * ac[1],
                        ab[2] * ac[0] - ab[0] * ac[2],
                        ab[0] * ac[1] - ab[1] * ac[0],
                    ];
                    (cr[0] * ad[0] + cr[1] * ad[1] + cr[2] * ad[2]) / 6.0
                }
                ElementKind::Hex8 => hex8_approx_volume(&self.nodes, &el.nodes),
            };
            // For Hex8 and Tet10, let the scale-aware Jacobian certificates
            // (`1e-12 * L^3`) decide micro-scale positivity instead of the
            // absolute `1e-15 m^3` floor so valid `1e-6 m` solids pass.
            let measure_eps = match el.kind {
                ElementKind::Hex8 | ElementKind::Tet10 => 0.0,
                _ => MESH_QUALITY_DEGENERATE_MEASURE_EPS,
            };
            if !measure.is_finite() || measure <= measure_eps {
                errors.push(format!(
                    "element {} ({:?}) is degenerate or inverted (measure={measure:.3e})",
                    el.id, el.kind
                ));
            } else if el.kind == ElementKind::Quad4 {
                // The diagonal-cross area can stay positive for a
                // bowtie (self-intersecting perimeter) or a concave
                // corner, where the bilinear map folds and the signed
                // Jacobian changes sign — exactly what quad4_shell_mass
                // refuses. Sample the same corners + Gauss points with
                // the same sign-only test, so a mesh cannot validate
                // clean and then fail (or silently mass) downstream.
                // Only reached when the area passed, so an element
                // never earns both errors.
                let pts: Vec<[f64; 3]> = el.nodes.iter().map(|&i| self.nodes[i]).collect();
                let min_signed = quad4_min_signed_jacobian(&pts);
                if !min_signed.is_finite() || min_signed <= 0.0 {
                    errors.push(format!(
                        "element {} is a bowtie or locally inverted Quad4 \
                         (min sampled signed Jacobian={min_signed:.3e})",
                        el.id
                    ));
                }
            } else if el.kind == ElementKind::Tet10 {
                let pts: [[f64; 3]; 10] = std::array::from_fn(|i| self.nodes[el.nodes[i]]);
                if let Err(err) = crate::element::tet10_validate_jacobian(pts) {
                    errors.push(format!(
                        "element {} is a locally inverted or degenerate Tet10 ({err})",
                        el.id
                    ));
                }
            } else if el.kind == ElementKind::Hex8 {
                // Use the exact same sound Bernstein-27 + octasection certificate
                // as element assembly/volume/mass so StructMesh::validate() and
                // solver paths can never disagree on interior-inverted Hex8s.
                let pts: [[f64; 3]; 8] = std::array::from_fn(|i| self.nodes[el.nodes[i]]);
                if let Err(err) = crate::element::hex8_certify_jacobian(&pts) {
                    errors.push(format!(
                        "element {} is a locally inverted or degenerate Hex8 ({err})",
                        el.id
                    ));
                }
            }
            if measure < min_measure {
                min_measure = measure;
            }
        }

        if min_measure == f64::INFINITY {
            min_measure = 0.0;
        }

        MeshValidationReport {
            valid: errors.is_empty(),
            node_count: self.nodes.len(),
            element_count: self.elements.len(),
            min_jacobian_or_measure: min_measure,
            errors,
            warnings,
        }
    }

    /// Computes the §10.2 quality report and §10.4 characteristic size.
    /// Pure (no I/O) and total: malformed or non-finite elements are
    /// counted and skipped, never panicked on. See [`MeshQualityReport`]
    /// for the exact definitions.
    pub fn quality_report(&self) -> MeshQualityReport {
        let mut report = MeshQualityReport {
            node_count: self.nodes.len(),
            element_count: self.elements.len(),
            node_set_count: self.node_sets.len(),
            element_set_count: self.element_sets.len(),
            ..MeshQualityReport::default()
        };
        let mut volumes = StatAccum::default();
        let mut areas = StatAccum::default();
        let mut aspects = StatAccum::default();
        let mut tet_q = StatAccum::default();
        let mut hex8_sj = StatAccum::default();
        let mut tet10_sj = StatAccum::default();
        let mut jac_cond = StatAccum::default();
        let mut tri_q = StatAccum::default();
        let mut quad4_sj = StatAccum::default();
        let mut tri_skew = StatAccum::default();
        let mut quad4_skew = StatAccum::default();
        let mut tet4_jacobian_det = StatAccum::default();
        let mut hex8_jacobian_det = StatAccum::default();
        // Elements at/below the degenerate eps, for the warnings
        // only; no poor-count fields are invented for a quantity
        // whose positive magnitude is size-dependent.
        let mut poor_tet4_jacobian_det_count = 0_usize;
        let mut poor_hex8_jacobian_det_count = 0_usize;
        let mut line_lengths = StatAccum::default();
        // Nodes named by some element's node list. Marked for every
        // element before the malformed/non-finite skips below, so a
        // malformed element's in-range references still count; an
        // out-of-range id references nothing. Node sets deliberately
        // do not mark a node (see the type-level definitions).
        let mut referenced_nodes = vec![false; self.nodes.len()];

        for el in &self.elements {
            *report
                .element_counts_by_kind
                .entry(element_kind_key(el.kind).to_string())
                .or_insert(0) += 1;
            // Physical-group coverage mirrors element_counts_by_kind:
            // every element counts, malformed/non-finite included.
            // Any Some(tag) stays "tagged" (the totals' meaning is
            // unchanged); a blank tag is no named group and is
            // counted separately, a non-blank tag keys the map
            // exactly as recorded, untrimmed.
            match &el.physical_tag {
                Some(tag) => {
                    report.physical_tagged_element_count += 1;
                    if tag.trim().is_empty() {
                        report.blank_physical_tag_count += 1;
                    } else {
                        *report
                            .physical_group_element_counts
                            .entry(tag.clone())
                            .or_insert(0) += 1;
                    }
                }
                None => report.untagged_element_count += 1,
            }
            for &nid in &el.nodes {
                if let Some(referenced) = referenced_nodes.get_mut(nid) {
                    *referenced = true;
                }
            }

            if el.nodes.len() != el.kind.expected_node_count()
                || el.nodes.iter().any(|&nid| nid >= self.nodes.len())
            {
                report.malformed_count += 1;
                continue;
            }
            let pts: Vec<[f64; 3]> = el.nodes.iter().map(|&i| self.nodes[i]).collect();
            if pts.iter().any(|p| !p.iter().all(|v| v.is_finite())) {
                report.nonfinite_count += 1;
                continue;
            }

            let measure = element_measure(el.kind, &pts);
            let edges = element_edge_lengths(el.kind, &pts);
            if !measure.is_finite() || edges.iter().any(|e| !e.is_finite()) {
                report.nonfinite_count += 1;
                continue;
            }

            let is_volume = matches!(
                el.kind,
                ElementKind::Tet4 | ElementKind::Tet10 | ElementKind::Hex8
            );
            // Scale-aware degenerate tolerance so valid micro-scale elements
            // (e.g. 10 um Tet4 with volume ~1.6e-16 m^3) are never falsely
            // flagged degenerate or inverted by an absolute 1e-15 cutoff.
            let max_edge = edges.iter().copied().fold(0.0_f64, f64::max);
            let measure_eps = if max_edge > 0.0 {
                if is_volume {
                    1e-12 * max_edge * max_edge * max_edge
                } else if matches!(
                    el.kind,
                    ElementKind::Tri3 | ElementKind::Tri6 | ElementKind::Quad4
                ) {
                    1e-12 * max_edge * max_edge
                } else {
                    1e-12 * max_edge
                }
            } else {
                0.0
            };
            // A Hex8 can be locally inverted (non-positive sampled
            // Jacobian determinant) while its approximate signed volume
            // stays positive; that counts as inverted too, once.
            // Computed once and reused for the Jacobian-determinant
            // statistics below, so the inverted count and the
            // reported minimum can never disagree on the sample set.
            let hex8_min_det =
                (el.kind == ElementKind::Hex8).then(|| hex8_min_sampled_jacobian_det(&pts));
            let hex8_cert_failed = el.kind == ElementKind::Hex8 && {
                let arr: [[f64; 3]; 8] = std::array::from_fn(|i| pts[i]);
                crate::element::hex8_certify_jacobian(&arr).is_err()
            };
            let locally_inverted_hex8 = hex8_cert_failed
                || hex8_min_det.is_some_and(|min_det| min_det <= measure_eps);
            // A Quad4 bowtie/concave corner keeps a positive
            // diagonal-cross area while its sampled signed Jacobian
            // flips sign; count it inverted once, matching validate.
            // Gated on the area passing so a degenerate (zero-area,
            // e.g. symmetric bowtie) quad stays degenerate-only and
            // the diagonal-cross reference is non-zero.
            let locally_inverted_quad4 = el.kind == ElementKind::Quad4
                && measure > measure_eps
                && quad4_min_signed_jacobian(&pts) <= 0.0;
            let inverted = (is_volume && measure < -measure_eps)
                || locally_inverted_hex8
                || locally_inverted_quad4;
            if inverted {
                report.inverted_count += 1;
            }
            let zero_edge = edges.contains(&0.0);
            if measure.abs() <= measure_eps || zero_edge {
                report.degenerate_count += 1;
            }

            if is_volume {
                report.volume_element_count += 1;
                report.total_signed_volume_m3 += measure;
                if measure > 0.0 {
                    report.total_positive_volume_m3 += measure;
                }
                volumes.push(measure);
            } else if matches!(
                el.kind,
                ElementKind::Tri3 | ElementKind::Tri6 | ElementKind::Quad4
            ) {
                report.surface_element_count += 1;
                areas.push(measure);
            } else if matches!(el.kind, ElementKind::Bar2 | ElementKind::Beam2) {
                // The measure is the line length. Degenerate
                // zero-length lines stay in the statistics (minimum
                // 0), mirroring measured surface/volume elements;
                // they are also counted degenerate above.
                if report
                    .min_line_length_m
                    .is_none_or(|current_min| measure < current_min)
                {
                    report.shortest_line_element_id = Some(el.id);
                }
                if report
                    .max_line_length_m
                    .is_none_or(|current_max| measure > current_max)
                {
                    report.longest_line_element_id = Some(el.id);
                }
                line_lengths.push(measure);
                report.min_line_length_m = line_lengths.min();
                report.max_line_length_m = line_lengths.max();
            }

            // Aspect ratio: Bar2/Beam2 have no edges here and are
            // unmeasured; a zero-length edge makes the ratio infinite,
            // so such elements stay out of the statistics.
            if !edges.is_empty() && !zero_edge {
                let longest = edges.iter().copied().fold(f64::MIN, f64::max);
                let shortest = edges.iter().copied().fold(f64::MAX, f64::min);
                let aspect = longest / shortest;
                if aspect.is_finite() {
                    if report
                        .aspect_ratio_max
                        .is_none_or(|current_max| aspect > current_max)
                    {
                        report.worst_aspect_element_id = Some(el.id);
                    }
                    aspects.push(aspect);
                    report.aspect_ratio_max = aspects.max();
                    let bin = if aspect < 2.0 {
                        0
                    } else if aspect < 5.0 {
                        1
                    } else if aspect < 10.0 {
                        2
                    } else if aspect < 50.0 {
                        3
                    } else {
                        4
                    };
                    report.aspect_ratio_histogram[bin] += 1;
                    if aspect > MESH_QUALITY_ASPECT_RATIO_WARN {
                        report.poor_aspect_count += 1;
                    }
                }
            }

            if el.kind == ElementKind::Tet4 && measure > MESH_QUALITY_DEGENERATE_MEASURE_EPS {
                let sum_edge_sq: f64 = edges.iter().map(|e| e * e).sum();
                if sum_edge_sq > 0.0 {
                    let q = 12.0 * (3.0 * measure).powf(2.0 / 3.0) / sum_edge_sq;
                    if q.is_finite() {
                        if report
                            .tet_quality_min
                            .is_none_or(|current_min| q < current_min)
                        {
                            report.worst_tet_id = Some(el.id);
                        }
                        tet_q.push(q);
                        report.tet_quality_min = tet_q.min();
                        if q < MESH_QUALITY_TET_MEAN_RATIO_WARN {
                            report.poor_tet_quality_count += 1;
                        }
                    }
                }
            }

            if el.kind == ElementKind::Hex8 {
                if let Some(scaled_jacobian) = hex8_scaled_jacobian(&pts) {
                    if report
                        .hex8_scaled_jacobian_min
                        .is_none_or(|current_min| scaled_jacobian < current_min)
                    {
                        report.worst_hex8_scaled_jacobian_element_id = Some(el.id);
                    }
                    hex8_sj.push(scaled_jacobian);
                    report.hex8_scaled_jacobian_min = hex8_sj.min();
                    let bin = if scaled_jacobian < 0.0 {
                        0
                    } else if scaled_jacobian < 0.2 {
                        1
                    } else if scaled_jacobian < 0.5 {
                        2
                    } else if scaled_jacobian < 0.8 {
                        3
                    } else {
                        4
                    };
                    report.scaled_jacobian_histogram[bin] += 1;
                    if scaled_jacobian < MESH_QUALITY_HEX8_SCALED_JACOBIAN_WARN {
                        report.poor_hex8_scaled_jacobian_count += 1;
                    }
                }
                let arr: [[f64; 3]; 8] = std::array::from_fn(|i| pts[i]);
                if let Some(cond) = crate::element::hex8_jacobian_condition(arr) {
                    if report
                        .jacobian_condition_max
                        .is_none_or(|current_max| cond > current_max)
                    {
                        report.worst_condition_element_id = Some(el.id);
                    }
                    jac_cond.push(cond);
                    report.jacobian_condition_max = jac_cond.max();
                }
            }

            if el.kind == ElementKind::Tet10 {
                let arr: [[f64; 3]; 10] = std::array::from_fn(|i| pts[i]);
                if let Some(scaled_jacobian) = crate::element::tet10_scaled_jacobian_min(arr) {
                    if report
                        .tet10_scaled_jacobian_min
                        .is_none_or(|current_min| scaled_jacobian < current_min)
                    {
                        report.worst_tet10_scaled_jacobian_element_id = Some(el.id);
                    }
                    tet10_sj.push(scaled_jacobian);
                    report.tet10_scaled_jacobian_min = tet10_sj.min();
                    let bin = if scaled_jacobian < 0.0 {
                        0
                    } else if scaled_jacobian < 0.2 {
                        1
                    } else if scaled_jacobian < 0.5 {
                        2
                    } else if scaled_jacobian < 0.8 {
                        3
                    } else {
                        4
                    };
                    report.scaled_jacobian_histogram[bin] += 1;
                    if scaled_jacobian < MESH_QUALITY_HEX8_SCALED_JACOBIAN_WARN {
                        report.poor_tet10_scaled_jacobian_count += 1;
                    }
                }
                if let Some(cond) = crate::element::tet10_jacobian_condition(arr) {
                    if report
                        .jacobian_condition_max
                        .is_none_or(|current_max| cond > current_max)
                    {
                        report.worst_condition_element_id = Some(el.id);
                    }
                    jac_cond.push(cond);
                    report.jacobian_condition_max = jac_cond.max();
                }
            }

            if el.kind == ElementKind::Tet4 {
                let arr: [[f64; 3]; 4] = std::array::from_fn(|i| pts[i]);
                if let Some(cond) = crate::element::tet4_jacobian_condition(arr) {
                    if report
                        .jacobian_condition_max
                        .is_none_or(|current_max| cond > current_max)
                    {
                        report.worst_condition_element_id = Some(el.id);
                    }
                    jac_cond.push(cond);
                    report.jacobian_condition_max = jac_cond.max();
                }
            }

            if el.kind == ElementKind::Tri3 && measure > MESH_QUALITY_DEGENERATE_MEASURE_EPS {
                let sum_edge_sq: f64 = edges.iter().map(|e| e * e).sum();
                if sum_edge_sq > 0.0 {
                    // Clamped to 1, its mathematical maximum
                    // (equilateral), against floating-point overshoot.
                    let q = (4.0 * 3.0_f64.sqrt() * measure / sum_edge_sq).min(1.0);
                    if q.is_finite() {
                        if report
                            .tri_quality_min
                            .is_none_or(|current_min| q < current_min)
                        {
                            report.worst_tri_id = Some(el.id);
                        }
                        tri_q.push(q);
                        report.tri_quality_min = tri_q.min();
                        if q < MESH_QUALITY_TRI_MEAN_RATIO_WARN {
                            report.poor_tri_quality_count += 1;
                        }
                    }
                }
            }

            if el.kind == ElementKind::Quad4 {
                if let Some(scaled_jacobian) = quad4_scaled_jacobian(&pts) {
                    if report
                        .quad4_scaled_jacobian_min
                        .is_none_or(|current_min| scaled_jacobian < current_min)
                    {
                        report.worst_quad4_scaled_jacobian_element_id = Some(el.id);
                    }
                    quad4_sj.push(scaled_jacobian);
                    report.quad4_scaled_jacobian_min = quad4_sj.min();
                    if scaled_jacobian < MESH_QUALITY_QUAD4_SCALED_JACOBIAN_WARN {
                        report.poor_quad4_scaled_jacobian_count += 1;
                    }
                }
            }

            if el.kind == ElementKind::Tri3 && measure > MESH_QUALITY_DEGENERATE_MEASURE_EPS {
                if let Some(skewness) = tri3_skewness(&pts) {
                    if report
                        .tri_skewness_max
                        .is_none_or(|current_max| skewness > current_max)
                    {
                        report.worst_tri_skewness_element_id = Some(el.id);
                    }
                    tri_skew.push(skewness);
                    report.tri_skewness_max = tri_skew.max();
                    if skewness > MESH_QUALITY_SKEWNESS_WARN {
                        report.poor_tri_skewness_count += 1;
                    }
                }
            }

            if el.kind == ElementKind::Quad4 {
                if let Some(skewness) = quad4_skewness(&pts) {
                    if report
                        .quad4_skewness_max
                        .is_none_or(|current_max| skewness > current_max)
                    {
                        report.worst_quad4_skewness_element_id = Some(el.id);
                    }
                    quad4_skew.push(skewness);
                    report.quad4_skewness_max = quad4_skew.max();
                    if skewness > MESH_QUALITY_SKEWNESS_WARN {
                        report.poor_quad4_skewness_count += 1;
                    }
                }
            }

            // Tet4 Jacobian determinant: constant per element,
            // det(J) = 6 * signed volume. Same eligibility as the
            // volume statistics (this point is only reached by
            // well-formed, finite elements), so inverted/degenerate
            // tets are measured; a non-finite determinant (overflow
            // in 6 * volume) is excluded, never recorded as inf/NaN.
            if el.kind == ElementKind::Tet4 {
                let det = 6.0 * measure;
                if det.is_finite() {
                    if report
                        .tet4_jacobian_det_min
                        .is_none_or(|current_min| det < current_min)
                    {
                        report.worst_tet4_jacobian_det_element_id = Some(el.id);
                    }
                    tet4_jacobian_det.push(det);
                    report.tet4_jacobian_det_min = tet4_jacobian_det.min();
                    if det <= MESH_QUALITY_DEGENERATE_MEASURE_EPS {
                        poor_tet4_jacobian_det_count += 1;
                    }
                }
            }

            // Hex8 Jacobian determinant: the element's minimum
            // sampled det(J) over corners + Gauss points, already
            // computed above for the inverted count. A non-finite
            // sampled minimum is excluded, never recorded.
            if let Some(min_det) = hex8_min_det.filter(|det| det.is_finite()) {
                if report
                    .hex8_jacobian_det_min
                    .is_none_or(|current_min| min_det < current_min)
                {
                    report.worst_hex8_jacobian_det_element_id = Some(el.id);
                }
                hex8_jacobian_det.push(min_det);
                report.hex8_jacobian_det_min = hex8_jacobian_det.min();
                if min_det <= MESH_QUALITY_DEGENERATE_MEASURE_EPS {
                    poor_hex8_jacobian_det_count += 1;
                }
            }
        }

        report.min_element_volume_m3 = volumes.min();
        report.max_element_volume_m3 = volumes.max();
        report.mean_element_volume_m3 = volumes.mean();
        report.min_surface_area_m2 = areas.min();
        report.max_surface_area_m2 = areas.max();
        report.mean_surface_area_m2 = areas.mean();
        report.aspect_measured_count = aspects.count;
        report.aspect_ratio_min = aspects.min();
        report.aspect_ratio_max = aspects.max();
        report.aspect_ratio_mean = aspects.mean();
        report.tet_quality_measured_count = tet_q.count;
        report.tet_quality_min = tet_q.min();
        report.tet_quality_mean = tet_q.mean();
        report.hex8_scaled_jacobian_measured_count = hex8_sj.count;
        report.hex8_scaled_jacobian_min = hex8_sj.min();
        report.hex8_scaled_jacobian_mean = hex8_sj.mean();
        report.tet10_scaled_jacobian_measured_count = tet10_sj.count;
        report.tet10_scaled_jacobian_min = tet10_sj.min();
        report.tet10_scaled_jacobian_mean = tet10_sj.mean();
        report.jacobian_condition_measured_count = jac_cond.count;
        report.jacobian_condition_max = jac_cond.max();
        report.jacobian_condition_mean = jac_cond.mean();
        report.tri_quality_measured_count = tri_q.count;
        report.tri_quality_min = tri_q.min();
        report.tri_quality_mean = tri_q.mean();
        report.quad4_scaled_jacobian_measured_count = quad4_sj.count;
        report.quad4_scaled_jacobian_min = quad4_sj.min();
        report.quad4_scaled_jacobian_mean = quad4_sj.mean();
        report.tri_skewness_measured_count = tri_skew.count;
        report.tri_skewness_max = tri_skew.max();
        report.tri_skewness_mean = tri_skew.mean();
        report.quad4_skewness_measured_count = quad4_skew.count;
        report.quad4_skewness_max = quad4_skew.max();
        report.quad4_skewness_mean = quad4_skew.mean();
        report.tet4_jacobian_det_measured_count = tet4_jacobian_det.count;
        report.tet4_jacobian_det_min = tet4_jacobian_det.min();
        report.hex8_jacobian_det_measured_count = hex8_jacobian_det.count;
        report.hex8_jacobian_det_min = hex8_jacobian_det.min();
        (
            report.boundary_face_count,
            report.covered_boundary_face_count,
            report.uncovered_boundary_face_count,
            report.non_manifold_face_count,
        ) = boundary_face_coverage(self);
        report.unreferenced_node_count = referenced_nodes
            .iter()
            .filter(|&&referenced| !referenced)
            .count();
        report.line_element_count = line_lengths.count;
        report.min_line_length_m = line_lengths.min();
        report.max_line_length_m = line_lengths.max();
        report.mean_line_length_m = line_lengths.mean();

        if report.total_positive_volume_m3 > 0.0 && report.volume_element_count > 0 {
            report.characteristic_size_m = Some(
                (report.total_positive_volume_m3 / report.volume_element_count as f64)
                    .powf(1.0 / 3.0),
            );
        }

        if report.inverted_count > 0 {
            report.warnings.push(format!(
                "{} inverted element(s) (signed volume < -{:.0e}, \
                 locally inverted/degenerate Hex8 Jacobian determinant <= {:.0e}, \
                 or bowtie/locally inverted Quad4 sampled signed Jacobian <= 0)",
                report.inverted_count,
                MESH_QUALITY_DEGENERATE_MEASURE_EPS,
                MESH_QUALITY_DEGENERATE_MEASURE_EPS
            ));
        }
        if report.degenerate_count > 0 {
            report.warnings.push(format!(
                "{} degenerate element(s) (measure magnitude <= {:.0e} or zero-length edge)",
                report.degenerate_count, MESH_QUALITY_DEGENERATE_MEASURE_EPS
            ));
        }
        if report.nonfinite_count > 0 {
            report.warnings.push(format!(
                "{} element(s) with non-finite coordinates or measure",
                report.nonfinite_count
            ));
        }
        if report.malformed_count > 0 {
            report.warnings.push(format!(
                "{} malformed element(s) (wrong node count or out-of-range node)",
                report.malformed_count
            ));
        }
        if report.poor_aspect_count > 0 {
            report.warnings.push(format!(
                "{} element(s) with aspect ratio > {} (worst element {:?}, max {:.3})",
                report.poor_aspect_count,
                MESH_QUALITY_ASPECT_RATIO_WARN,
                report.worst_aspect_element_id,
                report.aspect_ratio_max.unwrap_or(f64::NAN)
            ));
        }
        if report.poor_tet_quality_count > 0 {
            report.warnings.push(format!(
                "{} Tet4 element(s) with mean-ratio quality q < {} (worst tet {:?}, min q {:.4})",
                report.poor_tet_quality_count,
                MESH_QUALITY_TET_MEAN_RATIO_WARN,
                report.worst_tet_id,
                report.tet_quality_min.unwrap_or(f64::NAN)
            ));
        }
        if report.poor_hex8_scaled_jacobian_count > 0 {
            report.warnings.push(format!(
                "{} Hex8 element(s) with scaled Jacobian < {} (worst element {:?}, min {:.4})",
                report.poor_hex8_scaled_jacobian_count,
                MESH_QUALITY_HEX8_SCALED_JACOBIAN_WARN,
                report.worst_hex8_scaled_jacobian_element_id,
                report.hex8_scaled_jacobian_min.unwrap_or(f64::NAN)
            ));
        }
        if report.poor_tri_quality_count > 0 {
            report.warnings.push(format!(
                "{} Tri3 element(s) with mean-ratio quality q < {} (worst tri {:?}, min q {:.4})",
                report.poor_tri_quality_count,
                MESH_QUALITY_TRI_MEAN_RATIO_WARN,
                report.worst_tri_id,
                report.tri_quality_min.unwrap_or(f64::NAN)
            ));
        }
        if report.poor_quad4_scaled_jacobian_count > 0 {
            report.warnings.push(format!(
                "{} Quad4 element(s) with scaled Jacobian < {} (worst element {:?}, min {:.4})",
                report.poor_quad4_scaled_jacobian_count,
                MESH_QUALITY_QUAD4_SCALED_JACOBIAN_WARN,
                report.worst_quad4_scaled_jacobian_element_id,
                report.quad4_scaled_jacobian_min.unwrap_or(f64::NAN)
            ));
        }
        if report.poor_tri_skewness_count > 0 {
            report.warnings.push(format!(
                "{} Tri3 element(s) with skewness > {} (worst tri {:?}, max skewness {:.4})",
                report.poor_tri_skewness_count,
                MESH_QUALITY_SKEWNESS_WARN,
                report.worst_tri_skewness_element_id,
                report.tri_skewness_max.unwrap_or(f64::NAN)
            ));
        }
        if report.poor_quad4_skewness_count > 0 {
            report.warnings.push(format!(
                "{} Quad4 element(s) with skewness > {} (worst element {:?}, max skewness {:.4})",
                report.poor_quad4_skewness_count,
                MESH_QUALITY_SKEWNESS_WARN,
                report.worst_quad4_skewness_element_id,
                report.quad4_skewness_max.unwrap_or(f64::NAN)
            ));
        }
        if poor_tet4_jacobian_det_count > 0 {
            report.warnings.push(format!(
                "{} Tet4 element(s) with Jacobian determinant <= {:.0e} \
                 (worst tet {:?}, min det {:.3e} m^3; determinant <= eps \
                 indicates an inverted/degenerate Tet4, whose Jacobian \
                 determinant is constant over the element)",
                poor_tet4_jacobian_det_count,
                MESH_QUALITY_DEGENERATE_MEASURE_EPS,
                report.worst_tet4_jacobian_det_element_id,
                report.tet4_jacobian_det_min.unwrap_or(f64::NAN)
            ));
        }
        if poor_hex8_jacobian_det_count > 0 {
            report.warnings.push(format!(
                "{} Hex8 element(s) with sampled Jacobian determinant <= {:.0e} \
                 (worst element {:?}, min sampled det {:.3e}; determinant \
                 <= eps indicates inverted/degenerate at the corner/Gauss \
                 sample points)",
                poor_hex8_jacobian_det_count,
                MESH_QUALITY_DEGENERATE_MEASURE_EPS,
                report.worst_hex8_jacobian_det_element_id,
                report.hex8_jacobian_det_min.unwrap_or(f64::NAN)
            ));
        }
        if report.uncovered_boundary_face_count > 0 {
            report.warnings.push(format!(
                "{} uncovered boundary face(s) with no matching Tri3/Quad4 \
                 surface element ({} of {} boundary faces covered; exact \
                 node-set match only)",
                report.uncovered_boundary_face_count,
                report.covered_boundary_face_count,
                report.boundary_face_count
            ));
        }
        if report.non_manifold_face_count > 0 {
            report.warnings.push(format!(
                "{} non-manifold face(s) shared by more than 2 volume elements",
                report.non_manifold_face_count
            ));
        }
        if report.blank_physical_tag_count > 0 {
            report.warnings.push(format!(
                "{} element(s) carry a blank (empty or whitespace-only) \
                 physical tag; a blank tag is not a named physical group",
                report.blank_physical_tag_count
            ));
        }
        if report.unreferenced_node_count > 0 {
            report.warnings.push(format!(
                "{} node(s) are not referenced by any element \
                 (node-set membership alone does not count as an \
                 element reference)",
                report.unreferenced_node_count
            ));
        }

        report
    }
}

/// Running count/sum/min/max for quality statistics; empty means `None`.
#[derive(Debug, Default)]
struct StatAccum {
    count: usize,
    sum: f64,
    min: f64,
    max: f64,
}

impl StatAccum {
    fn push(&mut self, value: f64) {
        if self.count == 0 {
            self.min = value;
            self.max = value;
        } else {
            self.min = self.min.min(value);
            self.max = self.max.max(value);
        }
        self.count += 1;
        self.sum += value;
    }

    fn min(&self) -> Option<f64> {
        (self.count > 0).then_some(self.min)
    }

    fn max(&self) -> Option<f64> {
        (self.count > 0).then_some(self.max)
    }

    fn mean(&self) -> Option<f64> {
        (self.count > 0).then_some(self.sum / self.count as f64)
    }
}

fn element_kind_key(kind: ElementKind) -> &'static str {
    match kind {
        ElementKind::Bar2 => "bar2",
        ElementKind::Beam2 => "beam2",
        ElementKind::Tri3 => "tri3",
        ElementKind::Tri6 => "tri6",
        ElementKind::Quad4 => "quad4",
        ElementKind::Tet4 => "tet4",
        ElementKind::Tet10 => "tet10",
        ElementKind::Hex8 => "hex8",
    }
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

fn norm(a: [f64; 3]) -> f64 {
    (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt()
}

/// Signed Tet4 volume for points `[a, b, c, d]`.
fn tet_signed_volume(pts: &[[f64; 3]]) -> f64 {
    let cr = cross(sub(pts[1], pts[0]), sub(pts[2], pts[0]));
    let ad = sub(pts[3], pts[0]);
    (cr[0] * ad[0] + cr[1] * ad[1] + cr[2] * ad[2]) / 6.0
}

/// Element measure with the same definitions as [`StructMesh::validate`]:
/// length (Bar2/Beam2), area (Tri3/Quad4), signed volume (Tet4/Hex8).
/// `pts` must hold exactly the kind's expected node count.
fn element_measure(kind: ElementKind, pts: &[[f64; 3]]) -> f64 {
    match kind {
        ElementKind::Bar2 | ElementKind::Beam2 => norm(sub(pts[1], pts[0])),
        ElementKind::Tri3 | ElementKind::Tri6 => {
            0.5 * norm(cross(sub(pts[1], pts[0]), sub(pts[2], pts[0])))
        }
        ElementKind::Quad4 => 0.5 * norm(cross(sub(pts[2], pts[0]), sub(pts[3], pts[1]))),
        ElementKind::Tet4 | ElementKind::Tet10 => tet_signed_volume(&pts[..4]),
        ElementKind::Hex8 => hex8_approx_volume_points(pts),
    }
}

/// Edge lengths for aspect-ratio / Tet4-quality measurement. Bar2/Beam2
/// return no edges (unmeasured); Quad4 uses its 4 perimeter edges.
fn element_edge_lengths(kind: ElementKind, pts: &[[f64; 3]]) -> Vec<f64> {
    let pairs: &[(usize, usize)] = match kind {
        ElementKind::Bar2 | ElementKind::Beam2 => &[],
        ElementKind::Tri3 | ElementKind::Tri6 => &[(0, 1), (1, 2), (2, 0)],
        ElementKind::Quad4 => &[(0, 1), (1, 2), (2, 3), (3, 0)],
        ElementKind::Tet4 | ElementKind::Tet10 => &[(0, 1), (0, 2), (0, 3), (1, 2), (1, 3), (2, 3)],
        ElementKind::Hex8 => &[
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
        ],
    };
    pairs
        .iter()
        .map(|&(a, b)| norm(sub(pts[b], pts[a])))
        .collect()
}

fn hex8_approx_volume_points(pts: &[[f64; 3]]) -> f64 {
    // Sum 5-tet decomposition signed volumes for positive Jacobian check.
    let tets = [
        [0, 1, 3, 4],
        [1, 2, 3, 6],
        [1, 4, 5, 6],
        [3, 4, 6, 7],
        [1, 3, 4, 6],
    ];
    tets.iter()
        .map(|t| tet_signed_volume(&[pts[t[0]], pts[t[1]], pts[t[2]], pts[t[3]]]))
        .sum()
}

fn hex8_approx_volume(nodes: &[[f64; 3]], idx: &[usize]) -> f64 {
    let pts: Vec<[f64; 3]> = idx.iter().map(|&i| nodes[i]).collect();
    hex8_approx_volume_points(&pts)
}

/// Tet4 faces as local node-index triples (each omits one corner).
const TET4_FACES: [[usize; 3]; 4] = [[0, 1, 2], [0, 1, 3], [0, 2, 3], [1, 2, 3]];

/// Hex8 faces as local node-index quadruples in [`HEX8_NODE_SIGNS`]
/// order (the `element.rs` `HEX_SIGNS` convention: bottom ring
/// `0,1,2,3` at `zeta = -1`, top ring `4,5,6,7` at `zeta = +1`, node
/// `i + 4` above node `i`): `zeta-`, `zeta+`, `eta-`, `eta+`, `xi-`,
/// `xi+`. Consistent with the 12 Hex8 edges in
/// `element_edge_lengths`.
const HEX8_FACES: [[usize; 4]; 6] = [
    [0, 1, 2, 3],
    [4, 5, 6, 7],
    [0, 1, 5, 4],
    [3, 2, 6, 7],
    [0, 3, 7, 4],
    [1, 2, 6, 5],
];

/// Boundary-face coverage of the volume mesh as `(boundary, covered,
/// uncovered, non_manifold)`; see [`MeshQualityReport`] for the exact
/// definitions. Well-formed means correct node count and in-range
/// node indices only, so this is a separate topological pass over the
/// element records: malformed elements are excluded, while
/// non-finite, degenerate, or inverted elements still contribute
/// their faces (those faults are counted separately in the report).
/// A face repeated within one element (repeated node indices) counts
/// once for that element, so sharing is always between distinct
/// volume elements.
fn boundary_face_coverage(mesh: &StructMesh) -> (usize, usize, usize, usize) {
    let well_formed = |el: &ElementRecord| {
        el.nodes.len() == el.kind.expected_node_count()
            && el.nodes.iter().all(|&nid| nid < mesh.nodes.len())
    };
    let sorted_set = |nodes: &[usize]| {
        let mut set = nodes.to_vec();
        set.sort_unstable();
        set
    };

    // Well-formed surface node-sets; a set, so duplicate surface
    // elements cannot double-count coverage.
    let surface_sets: HashSet<Vec<usize>> = mesh
        .elements
        .iter()
        .filter(|el| {
            matches!(
                el.kind,
                ElementKind::Tri3 | ElementKind::Tri6 | ElementKind::Quad4
            )
        })
        .filter(|el| well_formed(el))
        .map(|el| sorted_set(&el.nodes))
        .collect();

    // Distinct volume elements owning each face node-set.
    let mut face_owners: HashMap<Vec<usize>, usize> = HashMap::new();
    for el in &mesh.elements {
        if !matches!(el.kind, ElementKind::Tet4 | ElementKind::Hex8) || !well_formed(el) {
            continue;
        }
        let mut faces: HashSet<Vec<usize>> = HashSet::new();
        match el.kind {
            ElementKind::Tet4 => {
                for face in TET4_FACES {
                    faces.insert(sorted_set(&face.map(|i| el.nodes[i])));
                }
            }
            ElementKind::Hex8 => {
                for face in HEX8_FACES {
                    faces.insert(sorted_set(&face.map(|i| el.nodes[i])));
                }
            }
            _ => unreachable!("filtered to Tet4/Hex8 above"),
        }
        for face in faces {
            *face_owners.entry(face).or_insert(0) += 1;
        }
    }

    let mut boundary = 0;
    let mut covered = 0;
    let mut non_manifold = 0;
    for (face, owners) in &face_owners {
        match owners {
            1 => {
                boundary += 1;
                if surface_sets.contains(face) {
                    covered += 1;
                }
            }
            2 => {}
            _ => non_manifold += 1,
        }
    }
    (boundary, covered, boundary - covered, non_manifold)
}

/// Hex8 node signs in natural coordinates, in element node order. This is
/// the shared convention of `element.rs` (`HEX_SIGNS`, private there, so
/// replicated here): node order `[(-,-,-), (+,-,-), (+,+,-), (-,+,-),
/// (-,-,+), (+,-,+), (+,+,+), (-,+,+)]`.
const HEX8_NODE_SIGNS: [[f64; 3]; 8] = [
    [-1.0, -1.0, -1.0],
    [1.0, -1.0, -1.0],
    [1.0, 1.0, -1.0],
    [-1.0, 1.0, -1.0],
    [-1.0, -1.0, 1.0],
    [1.0, -1.0, 1.0],
    [1.0, 1.0, 1.0],
    [-1.0, 1.0, 1.0],
];

/// Minimum Hex8 Jacobian determinant sampled at the 8 corners (natural
/// coordinates `±1`) and the 2x2x2 Gauss points (`±1/sqrt(3)`, the points
/// assembly integrates at). A non-positive minimum means the element is
/// locally inverted or degenerate somewhere even if its approximate
/// signed volume is positive. Same Jacobian construction as
/// `element.rs::hex8_jacobian_det`: `J[row=nat][col=phys] =
/// sum_a dN_a/dnat_row * pts[a][col]`, determinant of that matrix.
/// `pts` must hold exactly 8 points in [`HEX8_NODE_SIGNS`] order.
fn hex8_min_sampled_jacobian_det(pts: &[[f64; 3]]) -> f64 {
    debug_assert_eq!(pts.len(), 8);
    let gauss = 1.0 / 3.0_f64.sqrt();
    let mut min_det = f64::INFINITY;
    for scale in [1.0, gauss] {
        for signs in HEX8_NODE_SIGNS {
            let (xi, eta, zeta) = (scale * signs[0], scale * signs[1], scale * signs[2]);
            let mut jac = [[0.0_f64; 3]; 3];
            for (a, [sx, sy, sz]) in HEX8_NODE_SIGNS.iter().enumerate() {
                let d_nat = [
                    0.125 * sx * (1.0 + sy * eta) * (1.0 + sz * zeta),
                    0.125 * sy * (1.0 + sx * xi) * (1.0 + sz * zeta),
                    0.125 * sz * (1.0 + sx * xi) * (1.0 + sy * eta),
                ];
                for r in 0..3 {
                    for c in 0..3 {
                        jac[r][c] += d_nat[r] * pts[a][c];
                    }
                }
            }
            let cr = cross(jac[1], jac[2]);
            let det = jac[0][0] * cr[0] + jac[0][1] * cr[1] + jac[0][2] * cr[2];
            if det < min_det {
                min_det = det;
            }
        }
    }
    min_det
}

/// Corner neighbours of each Hex8 node in [`HEX8_NODE_SIGNS`] order:
/// for node `i`, the nodes reached by flipping only the `xi`, only the
/// `eta`, and only the `zeta` sign, in that order.
const HEX8_CORNER_NEIGHBOURS: [[usize; 3]; 8] = [
    [1, 3, 4],
    [0, 2, 5],
    [3, 1, 6],
    [2, 0, 7],
    [5, 7, 0],
    [4, 6, 1],
    [7, 5, 2],
    [6, 4, 3],
];

/// Hex8 scaled Jacobian: the minimum over the 8 corners of
/// `det([a b c]) / (|a| |b| |c|)`, where `a`, `b`, `c` are the corner's
/// three edge vectors oriented along the positive `xi`/`eta`/`zeta`
/// natural axes (the raw neighbour-minus-corner vector runs along the
/// positive axis only when the corner's sign on that axis is negative,
/// hence the `-sign` factor). That orientation makes a perfect unit
/// cube score `+1` at every corner and a mirrored element score
/// negative. `None` when any corner edge is zero-length or non-finite,
/// so callers exclude the element instead of recording a NaN. The
/// result is clamped to `[-1, 1]`, its mathematical range (Hadamard's
/// inequality), against floating-point overshoot. Corner-only: see
/// [`MeshQualityReport`]. `pts` must hold exactly 8 points in
/// [`HEX8_NODE_SIGNS`] order.
fn hex8_scaled_jacobian(pts: &[[f64; 3]]) -> Option<f64> {
    debug_assert_eq!(pts.len(), 8);
    let mut min_scaled = f64::INFINITY;
    for (corner, signs) in HEX8_NODE_SIGNS.iter().enumerate() {
        let mut axes = [[0.0_f64; 3]; 3];
        for axis in 0..3 {
            let neighbour = HEX8_CORNER_NEIGHBOURS[corner][axis];
            let edge = sub(pts[neighbour], pts[corner]);
            axes[axis] = [
                -signs[axis] * edge[0],
                -signs[axis] * edge[1],
                -signs[axis] * edge[2],
            ];
        }
        let lengths = [norm(axes[0]), norm(axes[1]), norm(axes[2])];
        if lengths.iter().any(|len| !len.is_finite() || *len == 0.0) {
            return None;
        }
        let cr = cross(axes[1], axes[2]);
        let det = axes[0][0] * cr[0] + axes[0][1] * cr[1] + axes[0][2] * cr[2];
        let scaled = det / (lengths[0] * lengths[1] * lengths[2]);
        if !scaled.is_finite() {
            return None;
        }
        if scaled < min_scaled {
            min_scaled = scaled;
        }
    }
    Some(min_scaled.clamp(-1.0, 1.0))
}

/// Minimum sampled signed Quad4 Jacobian (4 corners + 2x2 Gauss
/// points, projected on the diagonal-cross reference normal) — the
/// exact quantity `element::quad4_shell_mass` refuses on when it is
/// `<= 0`, shared rather than re-derived so validate/quality and the
/// formulation can never disagree on a bowtie or concave corner.
/// Sign-only, no quality threshold: a skewed/warped quad whose
/// samples stay positive is poor quality, not inverted, and a
/// globally clockwise ordering stays positive because the reference
/// flips with it. Sampled guarantee only, not a proof for every
/// interior point of a warped element. `pts` must hold exactly 4
/// points in perimeter order with a non-zero diagonal cross product
/// (callers gate on the area first).
fn quad4_min_signed_jacobian(pts: &[[f64; 3]]) -> f64 {
    debug_assert_eq!(pts.len(), 4);
    let reference = cross(sub(pts[2], pts[0]), sub(pts[3], pts[1]));
    let quad: [[f64; 3]; 4] = [pts[0], pts[1], pts[2], pts[3]];
    crate::element::quad4_min_sampled_signed_jacobian(&quad, reference).0
}

/// Quad4 scaled Jacobian: the minimum over the 4 corners of
/// `dot(cross(u, v), n / |n|) / (|u| |v|)`, where `u` and `v` are the
/// edge vectors from the corner to its next and previous perimeter
/// neighbours and `n = cross(p2 - p0, p3 - p1)` is the diagonal-cross
/// reference normal. That normal makes a counter-clockwise unit
/// square score `+1` at every corner, a rhombus score the sine of its
/// acute corner angle, and a concave corner score negative. `None`
/// when the reference normal is zero-length or non-finite (including
/// a bowtie, whose diagonals are parallel so the cross product
/// vanishes) or any corner edge is zero-length or non-finite, so
/// callers exclude the element instead of recording a NaN. The result
/// is clamped to `[-1, 1]`, its mathematical range, against
/// floating-point overshoot. Corner-only: see [`MeshQualityReport`].
/// `pts` must hold exactly 4 points in perimeter order.
fn quad4_scaled_jacobian(pts: &[[f64; 3]]) -> Option<f64> {
    debug_assert_eq!(pts.len(), 4);
    let reference = cross(sub(pts[2], pts[0]), sub(pts[3], pts[1]));
    let reference_len = norm(reference);
    if !reference_len.is_finite() || reference_len == 0.0 {
        return None;
    }
    let unit_reference = [
        reference[0] / reference_len,
        reference[1] / reference_len,
        reference[2] / reference_len,
    ];
    let mut min_scaled = f64::INFINITY;
    for corner in 0..4 {
        let next = sub(pts[(corner + 1) % 4], pts[corner]);
        let prev = sub(pts[(corner + 3) % 4], pts[corner]);
        let lengths = [norm(next), norm(prev)];
        if lengths.iter().any(|len| !len.is_finite() || *len == 0.0) {
            return None;
        }
        let cr = cross(next, prev);
        let dot = cr[0] * unit_reference[0] + cr[1] * unit_reference[1] + cr[2] * unit_reference[2];
        let scaled = dot / (lengths[0] * lengths[1]);
        if !scaled.is_finite() {
            return None;
        }
        if scaled < min_scaled {
            min_scaled = scaled;
        }
    }
    Some(min_scaled.clamp(-1.0, 1.0))
}

/// Unsigned angle in degrees, in `[0, 180]`, at `pts[corner]`
/// between the edge vectors to `pts[a]` and `pts[b]`. `None` when
/// either edge is zero-length or non-finite, so callers exclude the
/// element instead of recording a NaN.
fn corner_angle_deg(pts: &[[f64; 3]], corner: usize, a: usize, b: usize) -> Option<f64> {
    let va = sub(pts[a], pts[corner]);
    let vb = sub(pts[b], pts[corner]);
    let denom = norm(va) * norm(vb);
    if !denom.is_finite() || denom == 0.0 {
        return None;
    }
    let dot = va[0] * vb[0] + va[1] * vb[1] + va[2] * vb[2];
    let cos = dot / denom;
    if !cos.is_finite() {
        return None;
    }
    Some(cos.clamp(-1.0, 1.0).acos().to_degrees())
}

/// Tri3 skewness `max((max_angle - 60) / 120, (60 - min_angle) / 60)`
/// over the 3 corner angles in degrees, in `[0, 1]` with 0 =
/// equilateral: the CAD mesh pipeline's definition, so the two
/// reports agree. `None` when any corner edge is zero-length or
/// non-finite. Clamped to `[0, 1]`, its mathematical range, against
/// floating-point overshoot. `pts` must hold exactly 3 points.
fn tri3_skewness(pts: &[[f64; 3]]) -> Option<f64> {
    debug_assert_eq!(pts.len(), 3);
    let angles = [
        corner_angle_deg(pts, 0, 1, 2)?,
        corner_angle_deg(pts, 1, 2, 0)?,
        corner_angle_deg(pts, 2, 0, 1)?,
    ];
    let max_angle = angles.iter().copied().fold(f64::MIN, f64::max);
    let min_angle = angles.iter().copied().fold(f64::MAX, f64::min);
    let skewness = ((max_angle - 60.0) / 120.0).max((60.0 - min_angle) / 60.0);
    skewness.is_finite().then(|| skewness.clamp(0.0, 1.0))
}

/// Quad4 skewness `max |corner_angle - 90| / 90` over the 4
/// perimeter corner angles in degrees, in `[0, 1]` with 0 = square:
/// the CAD mesh pipeline's definition, so the two reports agree.
/// Corner angles are unsigned (`[0, 180]`), so a concave corner is
/// reported by its smaller angle and can score deceptively low; the
/// Quad4 scaled Jacobian is the concavity metric. `None` when any
/// corner edge is zero-length or non-finite. Clamped to `[0, 1]`,
/// its mathematical range, against floating-point overshoot. `pts`
/// must hold exactly 4 points in perimeter order.
fn quad4_skewness(pts: &[[f64; 3]]) -> Option<f64> {
    debug_assert_eq!(pts.len(), 4);
    let mut max_skew = 0.0_f64;
    for corner in 0..4 {
        let angle = corner_angle_deg(pts, corner, (corner + 3) % 4, (corner + 1) % 4)?;
        max_skew = max_skew.max((angle - 90.0).abs() / 90.0);
    }
    max_skew.is_finite().then(|| max_skew.clamp(0.0, 1.0))
}

/// Extrudes an arbitrary 2D quad profile mesh `(nodes_2d, quads)` along a 3D
/// sweep vector `sweep_vec` into `n_layers` valid positive-Jacobian `Hex8`
/// solids (enables thin-walled spars, ribs, L-sections, and hollow ducts).
pub fn generate_hex8_swept_profile(
    nodes_2d: &[[f64; 2]],
    quads: &[[usize; 4]],
    sweep_vec: [f64; 3],
    n_layers: usize,
) -> Result<StructMesh, MeshError> {
    if nodes_2d.is_empty() || quads.is_empty() || n_layers == 0 {
        return Err(MeshError::InvalidMesh(
            "swept hex profile requires non-empty nodes, quads, and n_layers > 0".into(),
        ));
    }
    let sweep_len = (sweep_vec[0] * sweep_vec[0]
        + sweep_vec[1] * sweep_vec[1]
        + sweep_vec[2] * sweep_vec[2])
        .sqrt();
    if !sweep_len.is_finite() || sweep_len <= 0.0 {
        return Err(MeshError::InvalidMesh(
            "sweep_vec must be finite with positive length".into(),
        ));
    }
    let n_prof = nodes_2d.len();
    let mut nodes = Vec::with_capacity(n_prof * (n_layers + 1));
    let mut node_sets: HashMap<String, Vec<usize>> = HashMap::new();
    for layer in 0..=n_layers {
        let t = (layer as f64) / (n_layers as f64);
        for &[x, y] in nodes_2d {
            let nid = nodes.len();
            nodes.push([
                x + t * sweep_vec[0],
                y + t * sweep_vec[1],
                t * sweep_vec[2],
            ]);
            if layer == 0 {
                node_sets.entry("sweep_start".into()).or_default().push(nid);
            }
            if layer == n_layers {
                node_sets.entry("sweep_end".into()).or_default().push(nid);
            }
        }
    }
    let mut elements = Vec::with_capacity(quads.len() * n_layers);
    for layer in 0..n_layers {
        let base0 = layer * n_prof;
        let base1 = (layer + 1) * n_prof;
        for &[a, b, c, d] in quads {
            if a >= n_prof || b >= n_prof || c >= n_prof || d >= n_prof {
                return Err(MeshError::InvalidMesh(
                    "quad index out of range in swept hex profile".into(),
                ));
            }
            // Ensure CCW winding in xy so extrusion along +z gives positive Jacobian.
            let ux = nodes_2d[b][0] - nodes_2d[a][0];
            let uy = nodes_2d[b][1] - nodes_2d[a][1];
            let vx = nodes_2d[c][0] - nodes_2d[a][0];
            let vy = nodes_2d[c][1] - nodes_2d[a][1];
            let (n0, n1, n2, n3) = if ux * vy - uy * vx >= 0.0 {
                (a, b, c, d)
            } else {
                (a, d, c, b)
            };
            elements.push(ElementRecord {
                id: elements.len() + 1,
                kind: ElementKind::Hex8,
                nodes: vec![
                    base0 + n0,
                    base0 + n1,
                    base0 + n2,
                    base0 + n3,
                    base1 + n0,
                    base1 + n1,
                    base1 + n2,
                    base1 + n3,
                ],
                physical_tag: Some("swept_solid".into()),
            });
        }
    }
    let mesh = StructMesh {
        nodes,
        elements,
        node_sets,
        element_sets: HashMap::new(),
    };
    let rep = mesh.validate();
    if !rep.valid {
        return Err(MeshError::InvalidMesh(rep.errors.join("; ")));
    }
    Ok(mesh)
}

/// Generates a structured 3D Hex8 box mesh `[0, lx] x [0, ly] x [0, lz]`.
pub fn generate_hex8_box(
    lx: f64,
    ly: f64,
    lz: f64,
    nx: usize,
    ny: usize,
    nz: usize,
) -> Result<StructMesh, MeshError> {
    if nx == 0 || ny == 0 || nz == 0 || lx <= 0.0 || ly <= 0.0 || lz <= 0.0 {
        return Err(MeshError::InvalidMesh(
            "box dimensions and subdivisions must be positive".to_string(),
        ));
    }
    let mut nodes = Vec::with_capacity((nx + 1) * (ny + 1) * (nz + 1));
    let mut node_sets: HashMap<String, Vec<usize>> = HashMap::new();
    let idx = |i: usize, j: usize, k: usize| -> usize { (k * (ny + 1) + j) * (nx + 1) + i };

    for k in 0..=nz {
        for j in 0..=ny {
            for i in 0..=nx {
                let nid = nodes.len();
                nodes.push([
                    lx * (i as f64) / (nx as f64),
                    ly * (j as f64) / (ny as f64),
                    lz * (k as f64) / (nz as f64),
                ]);
                if i == 0 {
                    node_sets.entry("x_min".to_string()).or_default().push(nid);
                }
                if i == nx {
                    node_sets.entry("x_max".to_string()).or_default().push(nid);
                }
            }
        }
    }

    let mut elements = Vec::with_capacity(nx * ny * nz);
    for k in 0..nz {
        for j in 0..ny {
            for i in 0..nx {
                let n0 = idx(i, j, k);
                let n1 = idx(i + 1, j, k);
                let n2 = idx(i + 1, j + 1, k);
                let n3 = idx(i, j + 1, k);
                let n4 = idx(i, j, k + 1);
                let n5 = idx(i + 1, j, k + 1);
                let n6 = idx(i + 1, j + 1, k + 1);
                let n7 = idx(i, j + 1, k + 1);
                elements.push(ElementRecord {
                    id: elements.len(),
                    kind: ElementKind::Hex8,
                    nodes: vec![n0, n1, n2, n3, n4, n5, n6, n7],
                    physical_tag: Some("solid".to_string()),
                });
            }
        }
    }

    Ok(StructMesh {
        nodes,
        elements,
        node_sets,
        element_sets: HashMap::new(),
    })
}

/// Runs external Gmsh (`gmsh <geo> -3 -format msh2 -o <out.msh>`), never linked.
pub fn run_gmsh_external(geo_path: &Path, out_msh: &Path, dim: u8) -> Result<(), MeshError> {
    let dim_flag = match dim {
        1 => "-1",
        2 => "-2",
        _ => "-3",
    };
    let output = Command::new("gmsh")
        .arg(geo_path)
        .arg(dim_flag)
        .arg("-format")
        .arg("msh2")
        .arg("-o")
        .arg(out_msh)
        .output()
        .map_err(|e| MeshError::GmshUnavailable(e.to_string()))?;

    if !output.status.success() {
        return Err(MeshError::GmshFailed {
            code: output.status.code().unwrap_or(-1),
            stderr: String::from_utf8_lossy(&output.stderr).to_string(),
        });
    }
    Ok(())
}

/// Parses an ASCII Gmsh `.msh` (v2.2) file and validates it.
pub fn parse_gmsh_msh2(raw: &str) -> Result<StructMesh, MeshError> {
    let mut lines = raw.lines().map(str::trim);
    let mut nodes: Vec<[f64; 3]> = Vec::new();
    let mut node_id_map: HashMap<usize, usize> = HashMap::new();
    let mut elements: Vec<ElementRecord> = Vec::new();
    let mut phys_names: HashMap<usize, String> = HashMap::new();

    while let Some(line) = lines.next() {
        match line {
            "$MeshFormat" => {
                // The header line is "<version> <file-type> <data-size>".
                // We only parse ASCII v2.x; a v4 file has a different
                // section layout and must be rejected here rather than
                // silently producing an empty mesh.
                let row = lines
                    .next()
                    .ok_or_else(|| MeshError::MshParse("missing $MeshFormat body".into()))?;
                let parts: Vec<&str> = row.split_whitespace().collect();
                if parts.is_empty() {
                    return Err(MeshError::MshParse("empty $MeshFormat body".into()));
                }
                let version = parts[0];
                let major = version
                    .split('.')
                    .next()
                    .and_then(|s| s.parse::<u32>().ok())
                    .ok_or_else(|| {
                        MeshError::MshParse(format!("bad $MeshFormat version: {version}"))
                    })?;
                if major != 2 {
                    return Err(MeshError::MshParse(format!(
                        "unsupported Gmsh file format {version}: only ASCII v2.x is \
                         supported (regenerate with `gmsh -format msh2`)"
                    )));
                }
                if parts.len() >= 2 && parts[1] != "0" {
                    return Err(MeshError::MshParse(
                        "only ASCII Gmsh files are supported (binary file type given)".into(),
                    ));
                }
                // Consume to $EndMeshFormat.
                for row in lines.by_ref() {
                    if row == "$EndMeshFormat" {
                        break;
                    }
                }
            }
            "$PhysicalNames" => {
                let count: usize = lines
                    .next()
                    .ok_or_else(|| MeshError::MshParse("missing $PhysicalNames count".into()))?
                    .parse()
                    .map_err(|_| MeshError::MshParse("invalid $PhysicalNames count".into()))?;
                for _ in 0..count {
                    let row = lines
                        .next()
                        .ok_or_else(|| MeshError::MshParse("truncated $PhysicalNames".into()))?;
                    let parts: Vec<&str> = row.split_whitespace().collect();
                    if parts.len() >= 3 {
                        if let Ok(tag) = parts[1].parse::<usize>() {
                            phys_names.insert(tag, parts[2].trim_matches('"').to_string());
                        }
                    }
                }
            }
            "$Nodes" => {
                let count: usize = lines
                    .next()
                    .ok_or_else(|| MeshError::MshParse("missing $Nodes count".into()))?
                    .parse()
                    .map_err(|_| MeshError::MshParse("invalid $Nodes count".into()))?;
                for _ in 0..count {
                    let row = lines
                        .next()
                        .ok_or_else(|| MeshError::MshParse("truncated $Nodes".into()))?;
                    let p: Vec<&str> = row.split_whitespace().collect();
                    if p.len() < 4 {
                        return Err(MeshError::MshParse(format!("bad node line: {row}")));
                    }
                    let gid: usize = p[0]
                        .parse()
                        .map_err(|_| MeshError::MshParse("bad node id".into()))?;
                    let x: f64 = p[1]
                        .parse()
                        .map_err(|_| MeshError::MshParse("bad x".into()))?;
                    let y: f64 = p[2]
                        .parse()
                        .map_err(|_| MeshError::MshParse("bad y".into()))?;
                    let z: f64 = p[3]
                        .parse()
                        .map_err(|_| MeshError::MshParse("bad z".into()))?;
                    node_id_map.insert(gid, nodes.len());
                    nodes.push([x, y, z]);
                }
            }
            "$Elements" => {
                let count: usize = lines
                    .next()
                    .ok_or_else(|| MeshError::MshParse("missing $Elements count".into()))?
                    .parse()
                    .map_err(|_| MeshError::MshParse("invalid $Elements count".into()))?;
                for _ in 0..count {
                    let row = lines
                        .next()
                        .ok_or_else(|| MeshError::MshParse("truncated $Elements".into()))?;
                    let nums: Vec<usize> = row
                        .split_whitespace()
                        .map(|s| s.parse::<usize>())
                        .collect::<Result<Vec<_>, _>>()
                        .map_err(|_| MeshError::MshParse(format!("bad element line: {row}")))?;
                    if nums.len() < 4 {
                        return Err(MeshError::MshParse(format!("short element line: {row}")));
                    }
                    let el_type = nums[1];
                    let n_tags = nums[2];
                    let phys_tag = if n_tags > 0 && nums.len() > 3 {
                        phys_names.get(&nums[3]).cloned()
                    } else {
                        None
                    };
                    let conn_start = 3 + n_tags;
                    let kind = match el_type {
                        1 => ElementKind::Bar2,
                        2 => ElementKind::Tri3,
                        3 => ElementKind::Quad4,
                        4 => ElementKind::Tet4,
                        5 => ElementKind::Hex8,
                        9 => ElementKind::Tri6,
                        11 => ElementKind::Tet10,
                        15 => continue, // point node marker
                        other => {
                            return Err(MeshError::MshParse(format!(
                                "unsupported Gmsh element type {other}"
                            )));
                        }
                    };
                    let mapped: Vec<usize> = nums[conn_start..]
                        .iter()
                        .map(|gid| {
                            node_id_map
                                .get(gid)
                                .copied()
                                .ok_or_else(|| MeshError::MshParse(format!("unknown node {gid}")))
                        })
                        .collect::<Result<Vec<_>, _>>()?;
                    elements.push(ElementRecord {
                        id: elements.len(),
                        kind,
                        nodes: mapped,
                        physical_tag: phys_tag,
                    });
                }
            }
            _ => {}
        }
    }

    let mesh = StructMesh {
        nodes,
        elements,
        node_sets: HashMap::new(),
        element_sets: HashMap::new(),
    };
    let report = mesh.validate();
    if !report.valid {
        return Err(MeshError::InvalidMesh(report.errors.join("; ")));
    }
    Ok(mesh)
}

/// Parses a Gmsh ASCII `.msh` v4.1 file (block-structured `$Nodes` / `$Elements`)
/// into a validated [`StructMesh`], supporting `Tet4`, `Tet10`, `Hex8`, `Tri3`,
/// `Tri6`, and `Quad4`.
pub fn parse_gmsh_msh4(raw: &str) -> Result<StructMesh, MeshError> {
    let lines: Vec<&str> = raw.lines().map(str::trim).collect();
    let mut i = 0usize;
    let mut nodes: Vec<[f64; 3]> = Vec::new();
    let mut node_id_map: HashMap<usize, usize> = HashMap::new();
    let mut elements: Vec<ElementRecord> = Vec::new();
    while i < lines.len() {
        match lines[i] {
            "$MeshFormat" => {
                i += 1;
                let hdr = lines.get(i).copied().unwrap_or("");
                if !hdr.starts_with("4.1") && !hdr.starts_with("4.") {
                    return Err(MeshError::MshParse(format!(
                        "expected Gmsh MSH 4.x format, got '{hdr}'"
                    )));
                }
                while i < lines.len() && lines[i] != "$EndMeshFormat" {
                    i += 1;
                }
            }
            "$Nodes" => {
                i += 1;
                let hdr: Vec<&str> = lines.get(i).copied().unwrap_or("").split_whitespace().collect();
                if hdr.len() < 4 {
                    return Err(MeshError::MshParse("invalid MSH 4.1 $Nodes header".into()));
                }
                let num_blocks: usize = hdr[0]
                    .parse()
                    .map_err(|_| MeshError::MshParse("bad MSH 4.1 $Nodes block count".into()))?;
                i += 1;
                for _ in 0..num_blocks {
                    let bh: Vec<&str> =
                        lines.get(i).copied().unwrap_or("").split_whitespace().collect();
                    if bh.len() < 4 {
                        return Err(MeshError::MshParse("invalid MSH 4.1 node block header".into()));
                    }
                    let count: usize = bh[3]
                        .parse()
                        .map_err(|_| MeshError::MshParse("bad MSH 4.1 node block count".into()))?;
                    i += 1;
                    let mut tags = Vec::with_capacity(count);
                    for _ in 0..count {
                        let tag: usize = lines
                            .get(i)
                            .copied()
                            .unwrap_or("")
                            .parse()
                            .map_err(|_| MeshError::MshParse("bad MSH 4.1 node tag".into()))?;
                        tags.push(tag);
                        i += 1;
                    }
                    for tag in tags {
                        let c: Vec<&str> =
                            lines.get(i).copied().unwrap_or("").split_whitespace().collect();
                        if c.len() < 3 {
                            return Err(MeshError::MshParse("bad MSH 4.1 node coords".into()));
                        }
                        let x: f64 = c[0].parse().map_err(|_| MeshError::MshParse("bad x".into()))?;
                        let y: f64 = c[1].parse().map_err(|_| MeshError::MshParse("bad y".into()))?;
                        let z: f64 = c[2].parse().map_err(|_| MeshError::MshParse("bad z".into()))?;
                        node_id_map.insert(tag, nodes.len());
                        nodes.push([x, y, z]);
                        i += 1;
                    }
                }
                while i < lines.len() && lines[i] != "$EndNodes" {
                    i += 1;
                }
            }
            "$Elements" => {
                i += 1;
                let hdr: Vec<&str> = lines.get(i).copied().unwrap_or("").split_whitespace().collect();
                if hdr.len() < 4 {
                    return Err(MeshError::MshParse("invalid MSH 4.1 $Elements header".into()));
                }
                let num_blocks: usize = hdr[0]
                    .parse()
                    .map_err(|_| MeshError::MshParse("bad MSH 4.1 $Elements block count".into()))?;
                i += 1;
                for _ in 0..num_blocks {
                    let bh: Vec<&str> =
                        lines.get(i).copied().unwrap_or("").split_whitespace().collect();
                    if bh.len() < 4 {
                        return Err(MeshError::MshParse("invalid MSH 4.1 element block header".into()));
                    }
                    let etype: usize = bh[2]
                        .parse()
                        .map_err(|_| MeshError::MshParse("bad MSH 4.1 element type".into()))?;
                    let count: usize = bh[3]
                        .parse()
                        .map_err(|_| MeshError::MshParse("bad MSH 4.1 element count".into()))?;
                    i += 1;
                    let kind = match etype {
                        2 => Some(ElementKind::Tri3),
                        3 => Some(ElementKind::Quad4),
                        4 => Some(ElementKind::Tet4),
                        5 => Some(ElementKind::Hex8),
                        9 => Some(ElementKind::Tri6),
                        11 => Some(ElementKind::Tet10),
                        _ => None,
                    };
                    for _ in 0..count {
                        let toks: Vec<&str> =
                            lines.get(i).copied().unwrap_or("").split_whitespace().collect();
                        if let Some(k) = kind {
                            let need = k.expected_node_count();
                            if toks.len() < 1 + need {
                                return Err(MeshError::MshParse(format!(
                                    "MSH 4.1 element {k:?} needs {need} nodes"
                                )));
                            }
                            let mapped = toks[1..1 + need]
                                .iter()
                                .map(|s| {
                                    let gid: usize = s
                                        .parse()
                                        .map_err(|_| MeshError::MshParse("bad elem node".into()))?;
                                    node_id_map
                                        .get(&gid)
                                        .copied()
                                        .ok_or_else(|| MeshError::MshParse(format!("unknown node {gid}")))
                                })
                                .collect::<Result<Vec<_>, _>>()?;
                            elements.push(ElementRecord {
                                id: elements.len(),
                                kind: k,
                                nodes: mapped,
                                physical_tag: None,
                            });
                        }
                        i += 1;
                    }
                }
                while i < lines.len() && lines[i] != "$EndElements" {
                    i += 1;
                }
            }
            _ => {}
        }
        i += 1;
    }
    let mesh = StructMesh {
        nodes,
        elements,
        node_sets: HashMap::new(),
        element_sets: HashMap::new(),
    };
    let report = mesh.validate();
    if !report.valid {
        return Err(MeshError::InvalidMesh(report.errors.join("; ")));
    }
    Ok(mesh)
}

/// Auto-dispatches between Gmsh ASCII `.msh` v2.2 and v4.1.
pub fn parse_gmsh_msh_auto(raw: &str) -> Result<StructMesh, MeshError> {
    let mut lines = raw.lines().map(str::trim);
    while let Some(line) = lines.next() {
        if line == "$MeshFormat" {
            let ver = lines.next().unwrap_or("");
            return if ver.starts_with("4.") {
                parse_gmsh_msh4(raw)
            } else {
                parse_gmsh_msh2(raw)
            };
        }
    }
    Err(MeshError::MshParse("missing $MeshFormat header".into()))
}

pub fn load_gmsh_msh2(path: &Path) -> Result<StructMesh, MeshError> {
    let raw = std::fs::read_to_string(path).map_err(|source| MeshError::Io {
        path: path.display().to_string(),
        source,
    })?;
    parse_gmsh_msh2(&raw)
}

/// Gmsh version verified on the Linux VM; a different installed version
/// is a warning, never a failure.
pub const GMSH_PINNED_VERSION: &str = "4.12.1";

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct MeshReceipt {
    /// Exact argv run (including "gmsh" as argv[0]).
    pub gmsh_argv: Vec<String>,
    /// `gmsh --version` output as actually run.
    pub gmsh_runtime_version: String,
    /// Always `GMSH_PINNED_VERSION`.
    pub gmsh_pinned_version: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub version_mismatch_warning: Option<String>,
    pub geo_path: String,
    pub msh_path: String,
    /// Always `"msh2"`.
    pub format: String,
    pub node_count: usize,
    pub element_count: usize,
    /// Sorted, deduplicated physical groups found in the mesh.
    pub physical_groups: Vec<String>,
    /// Material assignments whose selections target a physical group in
    /// this mesh, as recorded (selection → material). A record, not a
    /// solve: Gmsh does not consume materials. The material name is
    /// recorded verbatim; it is not validated against the materials
    /// library here (structures has no materials-DB access).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub material_assignments: Vec<(String, String)>,
}

/// Runs `gmsh --version` via the external Gmsh process.
pub fn gmsh_version() -> Result<String, MeshError> {
    let output = Command::new("gmsh")
        .arg("--version")
        .output()
        .map_err(|e| MeshError::GmshUnavailable(e.to_string()))?;

    if !output.status.success() {
        return Err(MeshError::GmshFailed {
            code: output.status.code().unwrap_or(-1),
            stderr: String::from_utf8_lossy(&output.stderr).to_string(),
        });
    }

    let stdout = String::from_utf8_lossy(&output.stdout);
    let trimmed = stdout.trim();
    if !trimmed.is_empty() {
        return Ok(trimmed.to_string());
    }
    Ok(String::from_utf8_lossy(&output.stderr).trim().to_string())
}

/// Rejects physical-group names that would break the generated `.geo`.
///
/// Names are interpolated into a double-quoted Gmsh string literal
/// (`Physical Volume("<name>") = {1};`), so a `"` or a backslash would
/// escape out of the literal and a control character (newline, carriage
/// return, tab, ...) would split the line. An empty name is useless.
/// Gmsh would fail loudly on the broken file, never silently corrupt —
/// this check only fails earlier, with the name and the reason.
fn validate_geo_group_name(name: &str) -> Result<(), MeshError> {
    if name.is_empty() {
        return Err(MeshError::InvalidMesh(
            "physical group name must not be empty".to_string(),
        ));
    }
    if let Some(bad) = name
        .chars()
        .find(|c| *c == '"' || *c == '\\' || c.is_control())
    {
        return Err(MeshError::InvalidMesh(format!(
            "physical group name {name:?} contains character {bad:?}, which cannot appear in a .geo string literal"
        )));
    }
    Ok(())
}

/// Generates the `.geo` text for a unit box from the scene mesh spec.
pub fn generate_box_geo(spec: &MeshSpec) -> Result<String, MeshError> {
    use blackbird_core::scene::MeshSizeField;

    let (h_max, h_min) = match &spec.size_field {
        MeshSizeField::Uniform { h_max, h_min } => (*h_max, *h_min),
    };

    if !h_max.is_finite() || h_max <= 0.0 {
        return Err(MeshError::InvalidMesh(format!(
            "invalid h_max {h_max}: must be finite and > 0"
        )));
    }
    if let Some(h_min_value) = h_min {
        if !h_min_value.is_finite() || h_min_value <= 0.0 || h_min_value > h_max {
            return Err(MeshError::InvalidMesh(format!(
                "invalid h_min {h_min_value}: must be finite, > 0, and <= h_max {h_max}"
            )));
        }
    }
    for group in &spec.physical_groups {
        if group.dimension != 3 {
            return Err(MeshError::InvalidMesh(format!(
                "physical group {:?} has dimension {}: only dimension-3 physical groups are supported by the box generator",
                group.name, group.dimension
            )));
        }
        validate_geo_group_name(&group.name)?;
    }

    let mut geo = String::new();
    geo.push_str("SetFactory(\"OpenCASCADE\");\n");
    geo.push_str("Box(1) = {0, 0, 0, 1, 1, 1};\n");
    for group in &spec.physical_groups {
        geo.push_str(&format!("Physical Volume(\"{}\") = {{1}};\n", group.name));
    }
    geo.push_str(&format!("Mesh.CharacteristicLengthMax = {h_max};\n"));
    if let Some(h_min_value) = h_min {
        geo.push_str(&format!("Mesh.CharacteristicLengthMin = {h_min_value};\n"));
    }
    Ok(geo)
}

/// Returns the sorted, deduplicated `physical_tag` values present on any element.
pub fn physical_groups_of(mesh: &StructMesh) -> Vec<String> {
    let mut groups: Vec<String> = Vec::new();
    for element in &mesh.elements {
        if let Some(tag) = &element.physical_tag {
            if !groups.contains(tag) {
                groups.push(tag.clone());
            }
        }
    }
    groups.sort();
    groups.dedup();
    groups
}

/// Checks that every declared physical group appears in the mesh.
pub fn verify_physical_groups(
    mesh: &StructMesh,
    declared: &[MeshPhysicalGroup],
) -> Result<(), MeshError> {
    let found = physical_groups_of(mesh);
    for group in declared {
        if !found.iter().any(|name| name == &group.name) {
            return Err(MeshError::InvalidMesh(format!(
                "declared physical group {:?} (dimension {}) not found in mesh; groups actually found: {:?}",
                group.name, group.dimension, found
            )));
        }
    }
    Ok(())
}

/// End-to-end mesh contract: writes the box `.geo`, runs external Gmsh,
/// parses the `.msh2` output back, verifies physical groups, and returns
/// the mesh together with a receipt recording how it was produced.
///
/// `named_selections` / `material_assignments` are the scene's F12
/// fields: assignments whose selection targets a physical group declared
/// in `spec` are echoed in the receipt as (selection, material) pairs.
/// Assignments targeting aircraft components are not mesh data and are
/// never echoed here.
pub fn generate_mesh(
    spec: &MeshSpec,
    geo_path: &Path,
    out_msh: &Path,
    named_selections: &[NamedSelection],
    material_assignments: &[MaterialAssignment],
) -> Result<(StructMesh, MeshReceipt), MeshError> {
    let geo_text = generate_box_geo(spec)?;
    std::fs::write(geo_path, &geo_text).map_err(|source| MeshError::Io {
        path: geo_path.display().to_string(),
        source,
    })?;

    let gmsh_runtime_version = gmsh_version()?;

    let gmsh_argv = vec![
        "gmsh".to_string(),
        geo_path.display().to_string(),
        "-3".to_string(),
        "-format".to_string(),
        "msh2".to_string(),
        "-o".to_string(),
        out_msh.display().to_string(),
    ];
    run_gmsh_external(geo_path, out_msh, 3)?;

    let mesh = load_gmsh_msh2(out_msh)?;
    verify_physical_groups(&mesh, &spec.physical_groups)?;

    let version_mismatch_warning = if gmsh_runtime_version != GMSH_PINNED_VERSION {
        Some(format!(
            "gmsh runtime version '{gmsh_runtime_version}' does not match pinned version '{GMSH_PINNED_VERSION}'"
        ))
    } else {
        None
    };

    let receipt = MeshReceipt {
        gmsh_argv,
        gmsh_runtime_version,
        gmsh_pinned_version: GMSH_PINNED_VERSION.to_string(),
        version_mismatch_warning,
        geo_path: geo_path.display().to_string(),
        msh_path: out_msh.display().to_string(),
        format: "msh2".to_string(),
        node_count: mesh.nodes.len(),
        element_count: mesh.elements.len(),
        physical_groups: physical_groups_of(&mesh),
        material_assignments: group_material_assignments(
            spec,
            named_selections,
            material_assignments,
        ),
    };

    Ok((mesh, receipt))
}

/// Material assignments whose selections target a physical group
/// declared in `spec`, as (selection, material) pairs in scene order.
/// Component-targeted assignments and assignments naming a selection
/// that does not exist are not mesh data and are skipped.
fn group_material_assignments(
    spec: &MeshSpec,
    named_selections: &[NamedSelection],
    material_assignments: &[MaterialAssignment],
) -> Vec<(String, String)> {
    material_assignments
        .iter()
        .filter_map(|assignment| {
            let selection = named_selections
                .iter()
                .find(|sel| sel.name == assignment.selection)?;
            let SelectionTarget::PhysicalGroup { group } = &selection.target else {
                return None;
            };
            if !spec
                .physical_groups
                .iter()
                .any(|declared| &declared.name == group)
            {
                return None;
            }
            Some((assignment.selection.clone(), assignment.material.clone()))
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    use blackbird_core::scene::MeshSizeField;

    #[test]
    fn mesh_resource_limits_refuse_oversized_meshes_by_kind() {
        let limits = MeshResourceLimits::default();
        assert_eq!(limits.max_elements, 250_000);
        assert_eq!(limits.max_nodes, 150_000);
        limits.check(150_000, 250_000).unwrap();

        let err = limits.check(10, 250_001).unwrap_err();
        assert!(
            matches!(
                err,
                MeshError::ResourceLimitExceeded {
                    kind: "elements",
                    actual: 250_001,
                    limit: 250_000
                }
            ),
            "{err:?}"
        );
        assert!(err.to_string().contains("max_elements"), "{err}");

        let err = limits.check(150_001, 10).unwrap_err();
        assert!(
            matches!(
                err,
                MeshError::ResourceLimitExceeded {
                    kind: "nodes",
                    actual: 150_001,
                    limit: 150_000
                }
            ),
            "{err:?}"
        );
        assert!(err.to_string().contains("max_nodes"), "{err}");

        // Overrides replace only the named cap; zero caps are refused.
        let custom = MeshResourceLimits::with_overrides(Some(1_000), None);
        assert_eq!(custom.max_elements, 1_000);
        assert_eq!(custom.max_nodes, DEFAULT_MAX_MESH_NODES);
        let zero = MeshResourceLimits::with_overrides(Some(0), None);
        assert!(matches!(
            zero.check(0, 0).unwrap_err(),
            MeshError::InvalidMesh(_)
        ));
    }

    #[test]
    fn duplicate_element_ids_are_invalid() {
        // Loads and results name elements by id; a duplicate makes the
        // target of a load (and the meaning of a result row) ambiguous.
        let mesh = StructMesh {
            nodes: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]],
            elements: vec![
                ElementRecord {
                    id: 7,
                    kind: ElementKind::Beam2,
                    nodes: vec![0, 1],
                    physical_tag: None,
                },
                ElementRecord {
                    id: 7,
                    kind: ElementKind::Beam2,
                    nodes: vec![1, 2],
                    physical_tag: None,
                },
            ],
            node_sets: Default::default(),
            element_sets: Default::default(),
        };
        let rep = mesh.validate();
        assert!(!rep.valid);
        assert!(
            rep.errors.iter().any(|e| e.contains("element id 7")),
            "{:?}",
            rep.errors
        );
    }

    #[test]
    fn generates_and_validates_hex8_box() {
        let mesh = generate_hex8_box(1.0, 0.2, 0.2, 4, 2, 2).unwrap();
        let rep = mesh.validate();
        assert!(rep.valid, "errors: {:?}", rep.errors);
        assert_eq!(rep.element_count, 16);
    }

    #[test]
    fn parses_gmsh_msh2_ascii() {
        let sample = "\
$MeshFormat
2.2 0 8
$EndMeshFormat
$PhysicalNames
1
2 10 \"plate\"
$EndPhysicalNames
$Nodes
4
1 0.0 0.0 0.0
2 1.0 0.0 0.0
3 1.0 1.0 0.0
4 0.0 1.0 0.0
$EndNodes
$Elements
2
1 2 2 10 1 1 2 3
2 2 2 10 1 1 3 4
$EndElements
";
        let mesh = parse_gmsh_msh2(sample).unwrap();
        assert_eq!(mesh.nodes.len(), 4);
        assert_eq!(mesh.elements.len(), 2);
        assert_eq!(mesh.elements[0].physical_tag.as_deref(), Some("plate"));
    }

    #[test]
    fn rejects_gmsh_v4_format_loudly() {
        // A v4 file has a different section layout; before the version
        // check it parsed to an empty mesh and validated as "valid".
        let sample = "\
$MeshFormat
4.1 0 8
$EndMeshFormat
$Nodes
1 4 1 4
1 1 0
4
1 0.0 0.0 0.0
2 1.0 0.0 0.0
3 1.0 1.0 0.0
4 0.0 1.0 0.0
$EndNodes
";
        let err = parse_gmsh_msh2(sample).expect_err("v4 must fail");
        let msg = err.to_string();
        assert!(msg.contains("4.1"), "error should name the version: {msg}");
    }

    #[test]
    fn rejects_binary_gmsh_format_loudly() {
        let sample = "$MeshFormat\n2.2 1 8\n$EndMeshFormat\n";
        let err = parse_gmsh_msh2(sample).expect_err("binary must fail");
        assert!(err.to_string().contains("ASCII"), "got: {err}");
    }

    #[test]
    fn box_geo_contains_h_max_and_physical_lines() {
        let spec = MeshSpec {
            size_field: MeshSizeField::Uniform {
                h_max: 0.5,
                h_min: None,
            },
            physical_groups: vec![MeshPhysicalGroup {
                name: "solid".to_string(),
                dimension: 3,
            }],
        };
        let geo = generate_box_geo(&spec).unwrap();
        assert!(geo.contains("Box(1) = {0, 0, 0, 1, 1, 1}"));
        assert!(geo.contains("Physical Volume(\"solid\") = {1}"));
        assert!(geo.contains("Mesh.CharacteristicLengthMax = 0.5"));
    }

    #[test]
    fn box_geo_rejects_non_volume_group() {
        let spec = MeshSpec {
            size_field: MeshSizeField::Uniform {
                h_max: 0.5,
                h_min: None,
            },
            physical_groups: vec![MeshPhysicalGroup {
                name: "wall".to_string(),
                dimension: 2,
            }],
        };
        let err = generate_box_geo(&spec).unwrap_err();
        assert!(err.to_string().contains("wall"));
    }

    #[test]
    fn box_geo_rejects_group_name_with_quote() {
        let spec = MeshSpec {
            size_field: MeshSizeField::Uniform {
                h_max: 0.5,
                h_min: None,
            },
            physical_groups: vec![MeshPhysicalGroup {
                name: "so\"lid".to_string(),
                dimension: 3,
            }],
        };
        let err = generate_box_geo(&spec).unwrap_err();
        // The name is Debug-formatted in the message, so the quote is
        // escaped there; assert on the stable wording instead.
        assert!(err
            .to_string()
            .contains("cannot appear in a .geo string literal"));
        assert!(err.to_string().contains("so"));
    }

    #[test]
    fn box_geo_rejects_group_name_with_newline_and_backslash() {
        for bad in ["so\nlid", "so\rlid", "so\\lid"] {
            let spec = MeshSpec {
                size_field: MeshSizeField::Uniform {
                    h_max: 0.5,
                    h_min: None,
                },
                physical_groups: vec![MeshPhysicalGroup {
                    name: bad.to_string(),
                    dimension: 3,
                }],
            };
            assert!(generate_box_geo(&spec).is_err(), "name {bad:?}");
        }
    }

    #[test]
    fn box_geo_rejects_empty_group_name() {
        let spec = MeshSpec {
            size_field: MeshSizeField::Uniform {
                h_max: 0.5,
                h_min: None,
            },
            physical_groups: vec![MeshPhysicalGroup {
                name: String::new(),
                dimension: 3,
            }],
        };
        let err = generate_box_geo(&spec).unwrap_err();
        assert!(err.to_string().contains("must not be empty"));
    }

    #[test]
    fn box_geo_rejects_nonpositive_h_max() {
        let spec = MeshSpec {
            size_field: MeshSizeField::Uniform {
                h_max: 0.0,
                h_min: None,
            },
            physical_groups: vec![MeshPhysicalGroup {
                name: "solid".to_string(),
                dimension: 3,
            }],
        };
        assert!(generate_box_geo(&spec).is_err());
    }

    #[test]
    fn mesh_receipt_serializes_with_argv_and_version() {
        let receipt = MeshReceipt {
            gmsh_argv: vec![
                "gmsh".to_string(),
                "case.geo".to_string(),
                "-3".to_string(),
                "-format".to_string(),
                "msh2".to_string(),
                "-o".to_string(),
                "case.msh".to_string(),
            ],
            gmsh_runtime_version: "4.12.1".to_string(),
            gmsh_pinned_version: "4.12.1".to_string(),
            version_mismatch_warning: None,
            geo_path: "case.geo".to_string(),
            msh_path: "case.msh".to_string(),
            format: "msh2".to_string(),
            node_count: 341,
            element_count: 1140,
            physical_groups: vec!["solid".to_string()],
            material_assignments: vec![("solid".to_string(), "Ti-6Al-4V".to_string())],
        };
        let json = serde_json::to_string_pretty(&receipt).unwrap();
        assert!(json.contains("\"gmsh\""));
        assert!(json.contains("\"4.12.1\""));
        assert!(json.contains("\"msh2\""));
        assert!(json.contains("341"));
        assert!(json.contains("Ti-6Al-4V"));
    }

    #[test]
    fn verify_physical_groups_reports_missing_group_by_name() {
        let sample = "\
$MeshFormat
2.2 0 8
$EndMeshFormat
$PhysicalNames
1
2 10 \"plate\"
$EndPhysicalNames
$Nodes
4
1 0.0 0.0 0.0
2 1.0 0.0 0.0
3 1.0 1.0 0.0
4 0.0 1.0 0.0
$EndNodes
$Elements
2
1 2 2 10 1 1 2 3
2 2 2 10 1 1 3 4
$EndElements
";
        let mesh = parse_gmsh_msh2(sample).unwrap();
        let declared = vec![MeshPhysicalGroup {
            name: "solid".to_string(),
            dimension: 3,
        }];
        let err = verify_physical_groups(&mesh, &declared).unwrap_err();
        assert!(err.to_string().contains("solid"));
    }

    #[test]
    fn generate_mesh_box_end_to_end_with_real_gmsh() {
        match std::process::Command::new("gmsh").arg("--version").output() {
            Ok(_) => {}
            Err(_) => {
                eprintln!("skipping generate_mesh integration test: gmsh not installed");
                return;
            }
        }
        let spec = MeshSpec {
            size_field: MeshSizeField::Uniform {
                h_max: 0.5,
                h_min: None,
            },
            physical_groups: vec![MeshPhysicalGroup {
                name: "solid".to_string(),
                dimension: 3,
            }],
        };
        let dir =
            std::env::temp_dir().join(format!("blackbird_mesh_contract_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let (mesh, receipt) = generate_mesh(
            &spec,
            &dir.join("case.geo"),
            &dir.join("case.msh"),
            &[],
            &[],
        )
        .unwrap();
        assert!(!mesh.nodes.is_empty());
        assert!(!mesh.elements.is_empty());
        assert!(receipt.physical_groups.contains(&"solid".to_string()));
        assert_eq!(receipt.gmsh_pinned_version.as_str(), GMSH_PINNED_VERSION);
        assert!(!receipt.gmsh_runtime_version.is_empty());
        assert_eq!(receipt.format.as_str(), "msh2");
        assert!(receipt.material_assignments.is_empty());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn generate_mesh_echoes_group_material_assignments() {
        match std::process::Command::new("gmsh").arg("--version").output() {
            Ok(_) => {}
            Err(_) => {
                eprintln!("skipping generate_mesh integration test: gmsh not installed");
                return;
            }
        }
        let spec = MeshSpec {
            size_field: MeshSizeField::Uniform {
                h_max: 0.5,
                h_min: None,
            },
            physical_groups: vec![MeshPhysicalGroup {
                name: "solid".to_string(),
                dimension: 3,
            }],
        };
        let selections = vec![
            NamedSelection {
                name: "solid_sel".to_string(),
                target: SelectionTarget::PhysicalGroup {
                    group: "solid".to_string(),
                },
            },
            // Component-targeted assignments are not mesh data: this
            // one must NOT appear in the receipt.
            NamedSelection {
                name: "wing_sel".to_string(),
                target: SelectionTarget::AircraftComponent {
                    component: "main_wing".to_string(),
                },
            },
        ];
        let assignments = vec![
            MaterialAssignment {
                selection: "solid_sel".to_string(),
                material: "Ti-6Al-4V".to_string(),
            },
            MaterialAssignment {
                selection: "wing_sel".to_string(),
                material: "Al 7075-T6".to_string(),
            },
        ];
        let dir = std::env::temp_dir().join(format!("blackbird_mesh_f12_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let (_mesh, receipt) = generate_mesh(
            &spec,
            &dir.join("case.geo"),
            &dir.join("case.msh"),
            &selections,
            &assignments,
        )
        .unwrap();
        // Gmsh 4.12.1 produces slightly different interior Delaunay counts
        // across Windows (339 nodes) and Linux (341 nodes, 1140 tets) builds.
        assert!(
            (339..=341).contains(&receipt.node_count),
            "unexpected node_count {}",
            receipt.node_count
        );
        assert!(
            (1100..=1200).contains(&receipt.element_count),
            "unexpected element_count {}",
            receipt.element_count
        );
        assert_eq!(
            receipt.material_assignments,
            vec![("solid_sel".to_string(), "Ti-6Al-4V".to_string())]
        );
        let _ = std::fs::remove_dir_all(&dir);
    }

    fn tet_mesh(nodes: Vec<[f64; 3]>) -> StructMesh {
        StructMesh {
            nodes,
            elements: vec![ElementRecord {
                id: 42,
                kind: ElementKind::Tet4,
                nodes: vec![0, 1, 2, 3],
                physical_tag: None,
            }],
            node_sets: Default::default(),
            element_sets: Default::default(),
        }
    }

    #[test]
    fn quality_equilateral_tet_has_unit_q_and_aspect() {
        // Unit-edge equilateral tet: V = sqrt(2)/12, all 6 edges = 1,
        // so q = 12*(3V)^(2/3)/6 = 1 and aspect = 1 by construction.
        let mesh = tet_mesh(vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.5, 3.0_f64.sqrt() / 2.0, 0.0],
            [0.5, 3.0_f64.sqrt() / 6.0, (2.0_f64 / 3.0).sqrt()],
        ]);
        let rep = mesh.quality_report();
        let expected_volume = 2.0_f64.sqrt() / 12.0;
        assert_eq!(rep.node_count, 4);
        assert_eq!(rep.element_count, 1);
        assert_eq!(rep.element_counts_by_kind.get("tet4"), Some(&1));
        assert_eq!(rep.volume_element_count, 1);
        assert!((rep.total_signed_volume_m3 - expected_volume).abs() < 1e-12);
        assert!((rep.total_positive_volume_m3 - expected_volume).abs() < 1e-12);
        assert!((rep.mean_element_volume_m3.unwrap() - expected_volume).abs() < 1e-12);
        assert!((rep.aspect_ratio_min.unwrap() - 1.0).abs() < 1e-12);
        assert!((rep.aspect_ratio_max.unwrap() - 1.0).abs() < 1e-12);
        assert_eq!(rep.worst_aspect_element_id, Some(42));
        assert!((rep.tet_quality_min.unwrap() - 1.0).abs() < 1e-12);
        assert!((rep.tet_quality_mean.unwrap() - 1.0).abs() < 1e-12);
        assert_eq!(rep.worst_tet_id, Some(42));
        assert!(
            (rep.characteristic_size_m.unwrap() - expected_volume.powf(1.0 / 3.0)).abs() < 1e-12
        );
        assert_eq!(rep.untagged_element_count, 1);
        // No surface elements: all 4 tet faces are uncovered boundary.
        assert_eq!(rep.boundary_face_count, 4);
        assert_eq!(rep.uncovered_boundary_face_count, 4);
        assert_eq!(rep.warnings.len(), 1, "{:?}", rep.warnings);
        assert!(rep.warnings[0].contains("uncovered boundary"));
        // Report round-trips through serde unchanged.
        let back: MeshQualityReport =
            serde_json::from_str(&serde_json::to_string(&rep).unwrap()).unwrap();
        assert_eq!(back, rep);
    }

    #[test]
    fn quality_stretched_tet_has_hand_computed_aspect_and_q() {
        // Corners (0,0,0),(10,0,0),(0,1,0),(0,0,1): V = 10/6.
        // Edges: 10, 1, 1, sqrt(101), sqrt(101), sqrt(2), so aspect =
        // sqrt(101)/1 and sum(edge^2) = 100+1+1+101+101+2 = 306, giving
        // q = 12*(3*(10/6))^(2/3)/306 = 12*5^(2/3)/306.
        let mesh = tet_mesh(vec![
            [0.0, 0.0, 0.0],
            [10.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
        ]);
        let rep = mesh.quality_report();
        assert!((rep.total_positive_volume_m3 - 10.0 / 6.0).abs() < 1e-12);
        assert!((rep.aspect_ratio_max.unwrap() - 101.0_f64.sqrt()).abs() < 1e-12);
        let expected_q = 12.0 * 5.0_f64.powf(2.0 / 3.0) / 306.0;
        assert!((rep.tet_quality_min.unwrap() - expected_q).abs() < 1e-12);
        assert!(expected_q < 1.0 && expected_q > MESH_QUALITY_TET_MEAN_RATIO_WARN);
        // Aspect sqrt(101) > 10 warns; q stays above the warn threshold.
        // The 4 uncovered tet boundary faces warn too.
        assert_eq!(rep.poor_aspect_count, 1);
        assert_eq!(rep.poor_tet_quality_count, 0);
        assert_eq!(rep.warnings.len(), 2, "{:?}", rep.warnings);
        assert!(
            rep.warnings[0].contains("aspect ratio"),
            "{:?}",
            rep.warnings
        );
    }

    #[test]
    fn quality_inverted_tet_is_counted_and_excluded_from_q() {
        // Swapping two corners of the unit corner tet flips V to -1/6.
        let mesh = tet_mesh(vec![
            [0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0],
        ]);
        let rep = mesh.quality_report();
        assert_eq!(rep.inverted_count, 1);
        assert_eq!(rep.degenerate_count, 0, "inverted is not double-counted");
        assert!((rep.total_signed_volume_m3 + 1.0 / 6.0).abs() < 1e-12);
        assert_eq!(rep.total_positive_volume_m3, 0.0);
        assert!((rep.min_element_volume_m3.unwrap() + 1.0 / 6.0).abs() < 1e-12);
        assert_eq!(rep.tet_quality_measured_count, 0);
        assert!(rep.tet_quality_min.is_none());
        assert!(rep.worst_tet_id.is_none());
        assert!(rep.characteristic_size_m.is_none(), "no positive volume");
        // Edges are 1,1,1,sqrt(2),sqrt(2),sqrt(2): aspect still measured.
        assert!((rep.aspect_ratio_max.unwrap() - 2.0_f64.sqrt()).abs() < 1e-12);
        assert!(rep.warnings.iter().any(|w| w.contains("inverted")));
    }

    #[test]
    fn quality_degenerate_and_nonfinite_tets_are_counted() {
        // Coplanar corners: V = 0 exactly.
        let flat = tet_mesh(vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [1.0, 1.0, 0.0],
        ]);
        let rep = flat.quality_report();
        assert_eq!(rep.degenerate_count, 1);
        assert_eq!(rep.inverted_count, 0);
        assert!(rep.tet_quality_min.is_none());
        assert!(rep.characteristic_size_m.is_none());
        assert!(rep.warnings.iter().any(|w| w.contains("degenerate")));

        let nan = tet_mesh(vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, f64::NAN, 0.0],
            [0.0, 0.0, 1.0],
        ]);
        let rep = nan.quality_report();
        assert_eq!(rep.nonfinite_count, 1);
        assert_eq!(rep.volume_element_count, 0, "non-finite is skipped");
        assert!(rep.mean_element_volume_m3.is_none());
        assert!(rep.aspect_ratio_max.is_none());
    }

    #[test]
    fn quality_malformed_elements_are_counted_without_panicking() {
        let mesh = StructMesh {
            nodes: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
            elements: vec![
                ElementRecord {
                    id: 1,
                    kind: ElementKind::Tet4,
                    nodes: vec![0, 1, 2, 99],
                    physical_tag: Some("solid".into()),
                },
                ElementRecord {
                    id: 2,
                    kind: ElementKind::Tet4,
                    nodes: vec![0, 1, 2],
                    physical_tag: None,
                },
            ],
            node_sets: Default::default(),
            element_sets: Default::default(),
        };
        let rep = mesh.quality_report();
        assert_eq!(rep.malformed_count, 2);
        assert_eq!(rep.element_count, 2);
        assert_eq!(rep.element_counts_by_kind.get("tet4"), Some(&2));
        assert_eq!(rep.volume_element_count, 0);
        assert_eq!(rep.physical_tagged_element_count, 1);
        assert_eq!(rep.untagged_element_count, 1);
        assert!(rep.characteristic_size_m.is_none());
        assert!(rep.warnings.iter().any(|w| w.contains("malformed")));
    }

    #[test]
    fn quality_hex8_box_matches_analytic_volume_and_h() {
        // 2 x 1 x 1 box in 2 unit cubes: total volume 2, mean element
        // volume 1, h = (2/2)^(1/3) = 1, cube aspect = 1.
        let mesh = generate_hex8_box(2.0, 1.0, 1.0, 2, 1, 1).unwrap();
        let rep = mesh.quality_report();
        assert_eq!(rep.element_counts_by_kind.get("hex8"), Some(&2));
        assert_eq!(rep.volume_element_count, 2);
        assert!((rep.total_signed_volume_m3 - 2.0).abs() < 1e-12);
        assert!((rep.total_positive_volume_m3 - 2.0).abs() < 1e-12);
        assert!((rep.min_element_volume_m3.unwrap() - 1.0).abs() < 1e-12);
        assert!((rep.max_element_volume_m3.unwrap() - 1.0).abs() < 1e-12);
        assert!((rep.characteristic_size_m.unwrap() - 1.0).abs() < 1e-12);
        assert!((rep.aspect_ratio_max.unwrap() - 1.0).abs() < 1e-12);
        assert_eq!(rep.physical_tagged_element_count, 2);
        assert_eq!(rep.node_set_count, 2, "x_min and x_max");
        assert_eq!(rep.element_set_count, 0);
        // Two cubes sharing one face: 10 boundary faces, none covered
        // (no Quad4 surface elements), so exactly one warning.
        assert_eq!(rep.boundary_face_count, 10);
        assert_eq!(rep.uncovered_boundary_face_count, 10);
        assert_eq!(rep.warnings.len(), 1, "{:?}", rep.warnings);
        assert!(rep.warnings[0].contains("uncovered boundary"));
    }

    fn hex8_mesh(nodes: Vec<[f64; 3]>) -> StructMesh {
        StructMesh {
            nodes,
            elements: vec![ElementRecord {
                id: 42,
                kind: ElementKind::Hex8,
                nodes: (0..8).collect(),
                physical_tag: None,
            }],
            node_sets: Default::default(),
            element_sets: Default::default(),
        }
    }

    fn unit_hex8_nodes() -> Vec<[f64; 3]> {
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
    fn locally_inverted_hex8_is_caught_by_validate_and_quality() {
        // Same fixture as numerical_benchmarks: node 6 pulled to
        // (0, 0, 1). The 5-tet approximate volume is +1/3, so the old
        // measure-only check passed it; the Jacobian determinant is
        // -0.125 at the (+,+,+) corner (0 at the (+,-,+) and (-,+,+)
        // corners) and about -3.05e-2 at the (+,+,+) Gauss point, so
        // both sample sets catch it.
        let mut nodes = unit_hex8_nodes();
        nodes[6] = [0.0, 0.0, 1.0];
        assert!(
            hex8_approx_volume_points(&nodes) > 0.0,
            "fixture must keep a positive approximate volume"
        );
        assert!((hex8_min_sampled_jacobian_det(&nodes) + 0.125).abs() < 1e-12);

        let mesh = hex8_mesh(nodes);
        let rep = mesh.validate();
        assert!(!rep.valid, "locally inverted Hex8 must not validate");
        assert_eq!(rep.errors.len(), 1, "{:?}", rep.errors);
        assert!(
            rep.errors[0].contains("element 42")
                && rep.errors[0].contains("locally inverted or degenerate Hex8")
                && rep.errors[0].contains("-1.250e-1"),
            "{:?}",
            rep.errors
        );

        let quality = mesh.quality_report();
        assert_eq!(quality.inverted_count, 1);
        assert_eq!(quality.degenerate_count, 0);
        assert!(quality.warnings.iter().any(|w| w.contains("inverted")));
    }

    #[test]
    fn seed42_interior_inverted_hex8_is_refused_by_validate_and_quality() {
        let nodes = vec![
            [-0.353, -0.509, -1.559],
            [0.705, -1.876, -0.812],
            [2.209, 1.928, -0.617],
            [-0.538, 0.400, -1.235],
            [-2.248, -0.271, 1.696],
            [-0.277, 0.070, 1.383],
            [1.263, -0.278, 0.356],
            [-0.207, 0.494, 2.214],
        ];
        // Confirm the old 16-sample check passes it.
        assert!(hex8_min_sampled_jacobian_det(&nodes) > 0.09);
        let mesh = hex8_mesh(nodes);
        let rep = mesh.validate();
        assert!(!rep.valid, "seed-42 interior-inverted Hex8 must fail validate()");
        assert!(rep.errors.iter().any(|e| e.contains("Hex8")), "{:?}", rep.errors);
        let quality = mesh.quality_report();
        assert_eq!(quality.inverted_count, 1);
    }

    #[test]
    fn quality_report_tracks_tet10_scaled_jacobian_condition_and_histograms() {
        let mid = |a: [f64; 3], b: [f64; 3]| {
            [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1]), 0.5 * (a[2] + b[2])]
        };
        let (c0, c1, c2, c3) = ([0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]);
        let nodes = vec![
            c0,
            c1,
            c2,
            c3,
            mid(c0, c1),
            mid(c1, c2),
            mid(c2, c0),
            mid(c0, c3),
            mid(c2, c3),
            mid(c1, c3),
        ];
        let mesh = StructMesh {
            nodes,
            elements: vec![ElementRecord {
                id: 7,
                kind: ElementKind::Tet10,
                nodes: (0..10).collect(),
                physical_tag: None,
            }],
            node_sets: Default::default(),
            element_sets: Default::default(),
        };
        let q = mesh.quality_report();
        assert_eq!(q.tet10_scaled_jacobian_measured_count, 1);
        assert!(q.tet10_scaled_jacobian_min.unwrap() > 0.5);
        assert_eq!(q.worst_tet10_scaled_jacobian_element_id, Some(7));
        assert_eq!(q.jacobian_condition_measured_count, 1);
        assert!((q.jacobian_condition_max.unwrap() - 3.0).abs() < 1e-10);
        assert_eq!(q.scaled_jacobian_histogram.iter().sum::<usize>(), 1);
        assert_eq!(q.aspect_ratio_histogram.iter().sum::<usize>(), 1);

        let hex_q = hex8_mesh(unit_hex8_nodes()).quality_report();
        assert!((hex_q.jacobian_condition_max.unwrap() - 3.0).abs() < 1e-10);
        assert_eq!(hex_q.scaled_jacobian_histogram[4], 1);
    }

    #[test]
    fn hex8_metamorphic_parity_across_validate_volume_stiffness_mass() {
        let base = unit_hex8_nodes();
        let adv = [
            [-0.353, -0.509, -1.559],
            [0.705, -1.876, -0.812],
            [2.209, 1.928, -0.617],
            [-0.538, 0.400, -1.235],
            [-2.248, -0.271, 1.696],
            [-0.277, 0.070, 1.383],
            [1.263, -0.278, 0.356],
            [-0.207, 0.494, 2.214],
        ];
        let theta = 0.63_f64;
        let (ct, st) = (theta.cos(), theta.sin());
        for s in [1e-6_f64, 1.0, 1e3] {
            let xform = |p: [f64; 3]| -> [f64; 3] {
                [
                    (ct * p[0] - st * p[1]) * s + 12.0 * s,
                    (st * p[0] + ct * p[1]) * s - 4.0 * s,
                    p[2] * s + 7.0 * s,
                ]
            };
            let ok_nodes: Vec<[f64; 3]> = base.iter().copied().map(xform).collect();
            let ok_arr: [[f64; 3]; 8] = std::array::from_fn(|i| ok_nodes[i]);
            assert!(hex8_mesh(ok_nodes).validate().valid);
            assert!(crate::element::hex8_volume(ok_arr).is_ok());
            assert!(crate::element::hex8_stiffness_3d(ok_arr, 210e9, 0.3).is_ok());
            assert!(crate::element::hex8_mass_3d(ok_arr, 7850.0).is_ok());

            let bad_nodes: Vec<[f64; 3]> = adv.iter().copied().map(xform).collect();
            let bad_arr: [[f64; 3]; 8] = std::array::from_fn(|i| bad_nodes[i]);
            assert!(!hex8_mesh(bad_nodes).validate().valid);
            assert!(crate::element::hex8_volume(bad_arr).is_err());
            assert!(crate::element::hex8_stiffness_3d(bad_arr, 210e9, 0.3).is_err());
            assert!(crate::element::hex8_mass_3d(bad_arr, 7850.0).is_err());
        }
    }

    #[test]
    fn distorted_valid_hex8_still_validates_clean() {
        // Non-axis-aligned warped hex; every sampled Jacobian
        // determinant is positive (hand-checked minimum about 0.099
        // at the (+,+,-) corner).
        let mesh = hex8_mesh(vec![
            [0.0, 0.0, 0.0],
            [1.2, 0.1, 0.05],
            [1.1, 1.0, 0.15],
            [0.1, 0.9, -0.05],
            [0.15, -0.05, 1.1],
            [1.3, 0.0, 1.2],
            [1.2, 1.1, 1.05],
            [0.0, 1.0, 0.95],
        ]);
        let rep = mesh.validate();
        assert!(rep.valid, "errors: {:?}", rep.errors);
        assert_eq!(mesh.quality_report().inverted_count, 0);
    }

    #[test]
    fn mirrored_hex8_is_invalid_and_counted_once() {
        // x -> 1 - x flips orientation everywhere: approximate volume
        // -1 and every sampled determinant -0.125. One validation
        // error and one inverted count, not two.
        let nodes: Vec<[f64; 3]> = unit_hex8_nodes()
            .into_iter()
            .map(|p| [1.0 - p[0], p[1], p[2]])
            .collect();
        let mesh = hex8_mesh(nodes);
        let rep = mesh.validate();
        assert!(!rep.valid);
        assert_eq!(rep.errors.len(), 1, "{:?}", rep.errors);
        assert_eq!(mesh.quality_report().inverted_count, 1);
    }

    #[test]
    fn structured_hex8_box_has_no_locally_inverted_elements() {
        // Guards the sampled-Jacobian sign convention against the
        // generator's node ordering.
        let mesh = generate_hex8_box(1.0, 0.2, 0.2, 4, 2, 2).unwrap();
        let rep = mesh.validate();
        assert!(rep.valid, "errors: {:?}", rep.errors);
        assert_eq!(mesh.quality_report().inverted_count, 0);
    }

    #[test]
    fn bowtie_and_concave_quad4_are_caught_by_validate_and_quality() {
        // Same fixtures as element::quad4_bowtie_and_concave_are_refused:
        // the asymmetric bowtie's diagonal-cross area is 1.0 and the
        // concave quad's is 1.5, so the old area-only validate passed
        // both even though quad4_shell_mass refuses them. The signed
        // Jacobian (projected on the diagonal-cross normal) is negative
        // at sampled corners, so validate must refuse by element id and
        // quality must count each once as inverted, not degenerate.
        for nodes in [
            vec![
                [0.0, 0.0, 0.0],
                [2.0, 2.0, 0.0],
                [2.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
            ],
            vec![
                [0.0, 0.0, 0.0],
                [2.0, 0.0, 0.0],
                [1.0, 0.5, 0.0],
                [0.0, 2.0, 0.0],
            ],
        ] {
            let mesh = quad_mesh(nodes);
            let rep = mesh.validate();
            assert!(!rep.valid, "bowtie/concave Quad4 must not validate");
            assert_eq!(rep.errors.len(), 1, "{:?}", rep.errors);
            assert!(
                rep.errors[0].contains("element 42")
                    && rep.errors[0].contains("bowtie or locally inverted Quad4"),
                "{:?}",
                rep.errors
            );
            let quality = mesh.quality_report();
            assert_eq!(quality.inverted_count, 1);
            assert_eq!(quality.degenerate_count, 0);
            assert!(quality.warnings.iter().any(|w| w.contains("inverted")));
        }

        // Poor but valid (skewed/warped, sampled signed Jacobians all
        // positive) and globally clockwise orderings still validate
        // clean and are not counted inverted: the refusal is for a
        // sign flip, not poor quality or orientation.
        for nodes in [
            vec![
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [1.8, 0.25, 0.15],
                [0.1, 1.0, 0.0],
            ],
            vec![
                [0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [1.0, 1.0, 0.0],
                [1.0, 0.0, 0.0],
            ],
        ] {
            let mesh = quad_mesh(nodes);
            let rep = mesh.validate();
            assert!(rep.valid, "errors: {:?}", rep.errors);
            assert_eq!(mesh.quality_report().inverted_count, 0);
        }
    }

    #[test]
    fn quality_hex8_scaled_jacobian_unit_cube_is_one() {
        // Perfect unit cube: at every corner the three natural-axis
        // edge vectors are (1,0,0), (0,1,0), (0,0,1) up to the corner
        // orientation, so det = 1 and each length is 1: scaled
        // Jacobian exactly +1 (the sign convention guard).
        let rep = hex8_mesh(unit_hex8_nodes()).quality_report();
        assert_eq!(rep.hex8_scaled_jacobian_measured_count, 1);
        assert!((rep.hex8_scaled_jacobian_min.unwrap() - 1.0).abs() < 1e-12);
        assert!((rep.hex8_scaled_jacobian_mean.unwrap() - 1.0).abs() < 1e-12);
        assert_eq!(rep.worst_hex8_scaled_jacobian_element_id, Some(42));
        assert_eq!(rep.poor_hex8_scaled_jacobian_count, 0);
        // The cube's 6 boundary faces have no Quad4 surface elements.
        assert_eq!(rep.boundary_face_count, 6);
        assert_eq!(rep.uncovered_boundary_face_count, 6);
        assert_eq!(rep.warnings.len(), 1, "{:?}", rep.warnings);
        assert!(rep.warnings[0].contains("uncovered boundary"));
    }

    #[test]
    fn quality_hex8_scaled_jacobian_sheared_hex_matches_hand_value() {
        // Shear x' = x + y turns the cube into a parallelepiped whose
        // corner edge vectors are a = (1,0,0), b = (1,1,0),
        // c = (0,0,1) at every corner. det([a b c]) = 1 (the shear
        // preserves volume) and |a| |b| |c| = 1 * sqrt(2) * 1, so the
        // scaled Jacobian is 1/sqrt(2) everywhere.
        let nodes: Vec<[f64; 3]> = unit_hex8_nodes()
            .into_iter()
            .map(|p| [p[0] + p[1], p[1], p[2]])
            .collect();
        let rep = hex8_mesh(nodes).quality_report();
        let expected = 1.0 / 2.0_f64.sqrt();
        assert_eq!(rep.hex8_scaled_jacobian_measured_count, 1);
        assert!((rep.hex8_scaled_jacobian_min.unwrap() - expected).abs() < 1e-12);
        assert!((rep.hex8_scaled_jacobian_mean.unwrap() - expected).abs() < 1e-12);
        assert_eq!(rep.poor_hex8_scaled_jacobian_count, 0);
    }

    #[test]
    fn quality_hex8_scaled_jacobian_poor_shear_warns_but_still_validates() {
        // Shear x' = x + 5y: as above det = 1 and
        // |a| |b| |c| = sqrt(26), so scaled Jacobian = 1/sqrt(26)
        // ~= 0.196 < 0.2 warn threshold. Warning only: the element is
        // a valid parallelepiped and validate() still passes it.
        let nodes: Vec<[f64; 3]> = unit_hex8_nodes()
            .into_iter()
            .map(|p| [p[0] + 5.0 * p[1], p[1], p[2]])
            .collect();
        let mesh = hex8_mesh(nodes);
        assert!(mesh.validate().valid, "warn threshold is not a gate");
        let rep = mesh.quality_report();
        let expected = 1.0 / 26.0_f64.sqrt();
        assert!(expected < MESH_QUALITY_HEX8_SCALED_JACOBIAN_WARN);
        assert!((rep.hex8_scaled_jacobian_min.unwrap() - expected).abs() < 1e-12);
        assert_eq!(rep.poor_hex8_scaled_jacobian_count, 1);
        assert!(
            rep.warnings.iter().any(
                |w| w.contains("scaled Jacobian < 0.2") && w.contains("worst element Some(42)")
            ),
            "{:?}",
            rep.warnings
        );
    }

    #[test]
    fn quality_hex8_scaled_jacobian_mirrored_hex_is_negative() {
        // x -> 1 - x mirrors the cube: every corner determinant flips
        // sign while lengths stay 1, so the scaled Jacobian is -1 and
        // the inverted element is still measured (unlike Tet4 q).
        let nodes: Vec<[f64; 3]> = unit_hex8_nodes()
            .into_iter()
            .map(|p| [1.0 - p[0], p[1], p[2]])
            .collect();
        let rep = hex8_mesh(nodes).quality_report();
        assert_eq!(rep.inverted_count, 1);
        assert_eq!(rep.hex8_scaled_jacobian_measured_count, 1);
        assert!((rep.hex8_scaled_jacobian_min.unwrap() + 1.0).abs() < 1e-12);
        assert!((rep.hex8_scaled_jacobian_mean.unwrap() + 1.0).abs() < 1e-12);
        assert_eq!(rep.worst_hex8_scaled_jacobian_element_id, Some(42));
        assert_eq!(rep.poor_hex8_scaled_jacobian_count, 1);
    }

    #[test]
    fn quality_hex8_scaled_jacobian_worst_is_first_on_ties() {
        // Two mirrored cubes (both -1): the first in element order
        // stays worst even though its id is larger.
        let nodes: Vec<[f64; 3]> = unit_hex8_nodes()
            .into_iter()
            .map(|p| [1.0 - p[0], p[1], p[2]])
            .collect();
        let mesh = StructMesh {
            nodes,
            elements: [9_usize, 3]
                .into_iter()
                .map(|id| ElementRecord {
                    id,
                    kind: ElementKind::Hex8,
                    nodes: (0..8).collect(),
                    physical_tag: None,
                })
                .collect(),
            node_sets: Default::default(),
            element_sets: Default::default(),
        };
        let rep = mesh.quality_report();
        assert_eq!(rep.hex8_scaled_jacobian_measured_count, 2);
        assert_eq!(rep.worst_hex8_scaled_jacobian_element_id, Some(9));
        assert_eq!(rep.poor_hex8_scaled_jacobian_count, 2);
    }

    #[test]
    fn quality_hex8_scaled_jacobian_degenerate_and_nonfinite_excluded() {
        // Node 1 collapsed onto node 0: zero-length corner edges, so
        // no scaled Jacobian is recorded (never NaN) and the element
        // is counted degenerate instead.
        let mut nodes = unit_hex8_nodes();
        nodes[1] = nodes[0];
        let rep = hex8_mesh(nodes).quality_report();
        assert_eq!(rep.degenerate_count, 1);
        assert_eq!(rep.hex8_scaled_jacobian_measured_count, 0);
        assert!(rep.hex8_scaled_jacobian_min.is_none());
        assert!(rep.hex8_scaled_jacobian_mean.is_none());
        assert!(rep.worst_hex8_scaled_jacobian_element_id.is_none());
        assert_eq!(rep.poor_hex8_scaled_jacobian_count, 0);
        assert!(!serde_json::to_string(&rep).unwrap().contains("NaN"));

        // Non-finite node: counted nonfinite, likewise unmeasured.
        let mut nodes = unit_hex8_nodes();
        nodes[0][0] = f64::NAN;
        let rep = hex8_mesh(nodes).quality_report();
        assert_eq!(rep.nonfinite_count, 1);
        assert_eq!(rep.hex8_scaled_jacobian_measured_count, 0);
        assert!(rep.hex8_scaled_jacobian_min.is_none());
    }

    #[test]
    fn quality_hex8_scaled_jacobian_old_json_without_fields_loads() {
        // A report written before the scaled-Jacobian fields existed
        // must load with them defaulted (unmeasured), not fail.
        let rep = hex8_mesh(unit_hex8_nodes()).quality_report();
        let mut value = serde_json::to_value(&rep).unwrap();
        let object = value.as_object_mut().unwrap();
        for field in [
            "hex8_scaled_jacobian_measured_count",
            "hex8_scaled_jacobian_min",
            "hex8_scaled_jacobian_mean",
            "worst_hex8_scaled_jacobian_element_id",
            "poor_hex8_scaled_jacobian_count",
        ] {
            assert!(object.remove(field).is_some(), "field {field} present");
        }
        let back: MeshQualityReport = serde_json::from_value(value).unwrap();
        assert_eq!(back.hex8_scaled_jacobian_measured_count, 0);
        assert!(back.hex8_scaled_jacobian_min.is_none());
        assert!(back.hex8_scaled_jacobian_mean.is_none());
        assert!(back.worst_hex8_scaled_jacobian_element_id.is_none());
        assert_eq!(back.poor_hex8_scaled_jacobian_count, 0);
        assert_eq!(back.node_count, rep.node_count);
    }

    #[test]
    fn quality_tet4_jacobian_det_unit_tet_is_one() {
        // Unit corner tet: signed volume 1/6, and the Tet4 Jacobian
        // determinant is the constant det(J) = 6 * V = 1 m^3.
        let rep = tet_mesh(vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
        ])
        .quality_report();
        assert_eq!(rep.tet4_jacobian_det_measured_count, 1);
        assert!((rep.tet4_jacobian_det_min.unwrap() - 1.0).abs() < 1e-12);
        assert_eq!(rep.worst_tet4_jacobian_det_element_id, Some(42));
        assert_eq!(rep.hex8_jacobian_det_measured_count, 0);
        assert!(rep.hex8_jacobian_det_min.is_none());
        assert!(
            !rep.warnings
                .iter()
                .any(|w| w.contains("Jacobian determinant <=")),
            "{:?}",
            rep.warnings
        );
    }

    #[test]
    fn quality_tet4_jacobian_det_mirrored_tet_is_negative_and_warns() {
        // Swapping two corners flips the signed volume to -1/6, so
        // det(J) = -1: the inverted tet is still measured (unlike
        // Tet4 q) and the determinant warning names it.
        let rep = tet_mesh(vec![
            [0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0],
        ])
        .quality_report();
        assert_eq!(rep.inverted_count, 1);
        assert_eq!(rep.tet4_jacobian_det_measured_count, 1);
        assert!((rep.tet4_jacobian_det_min.unwrap() + 1.0).abs() < 1e-12);
        assert_eq!(rep.worst_tet4_jacobian_det_element_id, Some(42));
        assert!(
            rep.warnings.iter().any(|w| {
                w.contains("1 Tet4 element(s) with Jacobian determinant <= 1e-15")
                    && w.contains("worst tet Some(42)")
                    && w.contains("min det -1.000e0 m^3")
                    && w.contains("inverted/degenerate")
            }),
            "{:?}",
            rep.warnings
        );
    }

    #[test]
    fn quality_hex8_jacobian_det_unit_cube_is_one_eighth() {
        // Unit cube from natural coordinates [-1, 1]^3: each natural
        // axis maps to 1/2 m, so det(J) = (1/2)^3 = 0.125 at every
        // corner and Gauss point (the sign/scale convention guard;
        // the mirrored fixture below reads -0.125).
        let rep = hex8_mesh(unit_hex8_nodes()).quality_report();
        assert_eq!(rep.hex8_jacobian_det_measured_count, 1);
        assert!((rep.hex8_jacobian_det_min.unwrap() - 0.125).abs() < 1e-12);
        assert_eq!(rep.worst_hex8_jacobian_det_element_id, Some(42));
        assert_eq!(rep.tet4_jacobian_det_measured_count, 0);
        assert!(rep.tet4_jacobian_det_min.is_none());
        assert!(
            !rep.warnings
                .iter()
                .any(|w| w.contains("sampled Jacobian determinant <=")),
            "{:?}",
            rep.warnings
        );
    }

    #[test]
    fn quality_hex8_jacobian_det_locally_inverted_is_negative_and_warns() {
        // Same fixture as locally_inverted_hex8_is_caught_by_validate_
        // and_quality: node 6 pulled to (0, 0, 1), approximate volume
        // still positive, minimum sampled det(J) = -0.125 at the
        // (+,+,+) corner.
        let mut nodes = unit_hex8_nodes();
        nodes[6] = [0.0, 0.0, 1.0];
        let rep = hex8_mesh(nodes).quality_report();
        assert_eq!(rep.inverted_count, 1);
        assert_eq!(rep.hex8_jacobian_det_measured_count, 1);
        assert!((rep.hex8_jacobian_det_min.unwrap() + 0.125).abs() < 1e-12);
        assert_eq!(rep.worst_hex8_jacobian_det_element_id, Some(42));
        assert!(
            rep.warnings.iter().any(|w| {
                w.contains("1 Hex8 element(s) with sampled Jacobian determinant <= 1e-15")
                    && w.contains("worst element Some(42)")
                    && w.contains("min sampled det -1.250e-1")
                    && w.contains("inverted/degenerate at the corner/Gauss sample points")
            }),
            "{:?}",
            rep.warnings
        );
    }

    #[test]
    fn quality_jacobian_det_worst_is_first_on_ties_and_nonfinite_excluded() {
        // Two mirrored unit tets (both det = -1): the first in
        // element order stays worst even though its id is larger.
        let mesh = StructMesh {
            nodes: vec![
                [0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 0.0, 1.0],
            ],
            elements: [9_usize, 3]
                .into_iter()
                .map(|id| ElementRecord {
                    id,
                    kind: ElementKind::Tet4,
                    nodes: vec![0, 1, 2, 3],
                    physical_tag: None,
                })
                .collect(),
            node_sets: Default::default(),
            element_sets: Default::default(),
        };
        let rep = mesh.quality_report();
        assert_eq!(rep.tet4_jacobian_det_measured_count, 2);
        assert_eq!(rep.worst_tet4_jacobian_det_element_id, Some(9));

        // Non-finite nodes are counted nonfinite and never measured,
        // so no NaN reaches the report.
        let rep = tet_mesh(vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, f64::NAN, 0.0],
            [0.0, 0.0, 1.0],
        ])
        .quality_report();
        assert_eq!(rep.nonfinite_count, 1);
        assert_eq!(rep.tet4_jacobian_det_measured_count, 0);
        assert!(rep.tet4_jacobian_det_min.is_none());
        assert!(rep.worst_tet4_jacobian_det_element_id.is_none());
        assert!(!serde_json::to_string(&rep).unwrap().contains("NaN"));

        let mut nodes = unit_hex8_nodes();
        nodes[0][0] = f64::NAN;
        let rep = hex8_mesh(nodes).quality_report();
        assert_eq!(rep.nonfinite_count, 1);
        assert_eq!(rep.hex8_jacobian_det_measured_count, 0);
        assert!(rep.hex8_jacobian_det_min.is_none());
        assert!(rep.worst_hex8_jacobian_det_element_id.is_none());
    }

    #[test]
    fn quality_jacobian_det_empty_and_surface_only_meshes_are_unmeasured() {
        for mesh in [
            StructMesh::default(),
            tri_mesh(vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]]),
        ] {
            let rep = mesh.quality_report();
            assert_eq!(rep.tet4_jacobian_det_measured_count, 0);
            assert!(rep.tet4_jacobian_det_min.is_none());
            assert!(rep.worst_tet4_jacobian_det_element_id.is_none());
            assert_eq!(rep.hex8_jacobian_det_measured_count, 0);
            assert!(rep.hex8_jacobian_det_min.is_none());
            assert!(rep.worst_hex8_jacobian_det_element_id.is_none());
            assert!(
                !rep.warnings
                    .iter()
                    .any(|w| w.contains("Jacobian determinant")),
                "{:?}",
                rep.warnings
            );
        }
    }

    #[test]
    fn quality_jacobian_det_old_json_without_fields_loads() {
        // A report written before the Jacobian-determinant fields
        // existed must load with them defaulted (unmeasured), not
        // fail.
        let rep = hex8_mesh(unit_hex8_nodes()).quality_report();
        let mut value = serde_json::to_value(&rep).unwrap();
        let object = value.as_object_mut().unwrap();
        for field in [
            "tet4_jacobian_det_measured_count",
            "tet4_jacobian_det_min",
            "worst_tet4_jacobian_det_element_id",
            "hex8_jacobian_det_measured_count",
            "hex8_jacobian_det_min",
            "worst_hex8_jacobian_det_element_id",
        ] {
            assert!(object.remove(field).is_some(), "field {field} present");
        }
        let back: MeshQualityReport = serde_json::from_value(value).unwrap();
        assert_eq!(back.tet4_jacobian_det_measured_count, 0);
        assert!(back.tet4_jacobian_det_min.is_none());
        assert!(back.worst_tet4_jacobian_det_element_id.is_none());
        assert_eq!(back.hex8_jacobian_det_measured_count, 0);
        assert!(back.hex8_jacobian_det_min.is_none());
        assert!(back.worst_hex8_jacobian_det_element_id.is_none());
        assert_eq!(back.node_count, rep.node_count);
    }

    fn tri_mesh(nodes: Vec<[f64; 3]>) -> StructMesh {
        StructMesh {
            nodes,
            elements: vec![ElementRecord {
                id: 42,
                kind: ElementKind::Tri3,
                nodes: vec![0, 1, 2],
                physical_tag: None,
            }],
            node_sets: Default::default(),
            element_sets: Default::default(),
        }
    }

    fn quad_mesh(nodes: Vec<[f64; 3]>) -> StructMesh {
        StructMesh {
            nodes,
            elements: vec![ElementRecord {
                id: 42,
                kind: ElementKind::Quad4,
                nodes: vec![0, 1, 2, 3],
                physical_tag: None,
            }],
            node_sets: Default::default(),
            element_sets: Default::default(),
        }
    }

    #[test]
    fn quality_tri_mean_ratio_equilateral_is_one() {
        // Unit-edge equilateral triangle: area = sqrt(3)/4 and
        // sum(edge^2) = 3, so q = 4*sqrt(3)*(sqrt(3)/4)/3 = 1.
        let rep = tri_mesh(vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.5, 3.0_f64.sqrt() / 2.0, 0.0],
        ])
        .quality_report();
        assert_eq!(rep.tri_quality_measured_count, 1);
        assert!((rep.tri_quality_min.unwrap() - 1.0).abs() < 1e-12);
        assert!((rep.tri_quality_mean.unwrap() - 1.0).abs() < 1e-12);
        assert_eq!(rep.worst_tri_id, Some(42));
        assert_eq!(rep.poor_tri_quality_count, 0);
        assert!(rep.warnings.is_empty(), "{:?}", rep.warnings);
    }

    #[test]
    fn quality_tri_mean_ratio_right_isosceles_matches_hand_value() {
        // Legs 1, hypotenuse sqrt(2): area = 1/2 and
        // sum(edge^2) = 1 + 1 + 2 = 4, so
        // q = 4*sqrt(3)*(1/2)/4 = sqrt(3)/2.
        let rep =
            tri_mesh(vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]]).quality_report();
        let expected = 3.0_f64.sqrt() / 2.0;
        assert_eq!(rep.tri_quality_measured_count, 1);
        assert!((rep.tri_quality_min.unwrap() - expected).abs() < 1e-12);
        assert!((rep.tri_quality_mean.unwrap() - expected).abs() < 1e-12);
        assert_eq!(rep.poor_tri_quality_count, 0);
    }

    #[test]
    fn quality_tri_mean_ratio_sliver_warns_but_still_validates() {
        // Base 1, apex height 0.01: area = 0.005 and
        // sum(edge^2) = 1 + 2*(0.5^2 + 0.01^2) = 1.5002, so
        // q = 4*sqrt(3)*0.005/1.5002 ~= 0.0231 < 0.2 warn threshold.
        // Warning only: the area is far above the degenerate
        // threshold and validate() still passes it.
        let mesh = tri_mesh(vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.5, 0.01, 0.0]]);
        assert!(mesh.validate().valid, "warn threshold is not a gate");
        let rep = mesh.quality_report();
        let expected = 4.0 * 3.0_f64.sqrt() * 0.005 / 1.5002;
        assert!(expected < MESH_QUALITY_TRI_MEAN_RATIO_WARN);
        assert!((rep.tri_quality_min.unwrap() - expected).abs() < 1e-12);
        assert_eq!(rep.poor_tri_quality_count, 1);
        assert!(
            rep.warnings
                .iter()
                .any(|w| w.contains("mean-ratio quality q < 0.2")
                    && w.contains("worst tri Some(42)")),
            "{:?}",
            rep.warnings
        );
    }

    #[test]
    fn quality_tri_mean_ratio_degenerate_excluded() {
        // Collinear corners: area = 0 exactly, so no q is recorded
        // (never NaN) and the element is counted degenerate instead.
        let rep =
            tri_mesh(vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]]).quality_report();
        assert_eq!(rep.degenerate_count, 1);
        assert_eq!(rep.tri_quality_measured_count, 0);
        assert!(rep.tri_quality_min.is_none());
        assert!(rep.tri_quality_mean.is_none());
        assert!(rep.worst_tri_id.is_none());
        assert_eq!(rep.poor_tri_quality_count, 0);
        assert!(!serde_json::to_string(&rep).unwrap().contains("NaN"));
    }

    #[test]
    fn quality_tri_skewness_equilateral_is_zero() {
        let rep = tri_mesh(vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.5, 3.0_f64.sqrt() / 2.0, 0.0],
        ])
        .quality_report();
        assert_eq!(rep.tri_skewness_measured_count, 1);
        assert!(rep.tri_skewness_max.unwrap().abs() < 1e-12);
        assert!(rep.tri_skewness_mean.unwrap().abs() < 1e-12);
        assert_eq!(rep.worst_tri_skewness_element_id, Some(42));
        assert_eq!(rep.poor_tri_skewness_count, 0);
    }

    #[test]
    fn quality_tri_skewness_right_isosceles_matches_hand_value() {
        // Corner angles 90/45/45 degrees, so skewness =
        // max((90-60)/120, (60-45)/60) = max(0.25, 0.25) = 0.25.
        let rep =
            tri_mesh(vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]]).quality_report();
        assert_eq!(rep.tri_skewness_measured_count, 1);
        assert!((rep.tri_skewness_max.unwrap() - 0.25).abs() < 1e-12);
        assert_eq!(rep.poor_tri_skewness_count, 0);
    }

    #[test]
    fn quality_tri_skewness_sliver_warns_but_still_validates() {
        // Base 1, apex height 0.01: base angles atan(0.01/0.5)
        // ~= 1.146 degrees, so skewness ~= (60-1.146)/60 ~= 0.981
        // > 0.85 warn threshold. Warning only: validate() passes.
        let mesh = tri_mesh(vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.5, 0.01, 0.0]]);
        assert!(mesh.validate().valid, "warn threshold is not a gate");
        let rep = mesh.quality_report();
        let expected = (60.0 - (0.01_f64 / 0.5).atan().to_degrees()) / 60.0;
        assert!(expected > MESH_QUALITY_SKEWNESS_WARN);
        assert!((rep.tri_skewness_max.unwrap() - expected).abs() < 1e-9);
        assert_eq!(rep.poor_tri_skewness_count, 1);
        assert!(
            rep.warnings
                .iter()
                .any(|w| w.contains("Tri3 element(s) with skewness > 0.85")
                    && w.contains("worst tri Some(42)")),
            "{:?}",
            rep.warnings
        );
    }

    #[test]
    fn quality_tri_skewness_degenerate_excluded() {
        let rep =
            tri_mesh(vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0]]).quality_report();
        assert_eq!(rep.tri_skewness_measured_count, 0);
        assert!(rep.tri_skewness_max.is_none());
        assert!(rep.worst_tri_skewness_element_id.is_none());
        assert!(!serde_json::to_string(&rep).unwrap().contains("NaN"));
    }

    #[test]
    fn quality_quad4_skewness_square_is_zero() {
        let rep = quad_mesh(vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
        ])
        .quality_report();
        assert_eq!(rep.quad4_skewness_measured_count, 1);
        assert!(rep.quad4_skewness_max.unwrap().abs() < 1e-12);
        assert_eq!(rep.poor_quad4_skewness_count, 0);
    }

    #[test]
    fn quality_quad4_skewness_rhombus_warns_but_still_validates() {
        // 10-degree rhombus (unit edges): corner angles 10/170, so
        // skewness = 80/90 ~= 0.889 > 0.85, while every edge is
        // unit length (aspect ratio 1). Warning only.
        let a = 10.0_f64.to_radians();
        let mesh = quad_mesh(vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0 + a.cos(), a.sin(), 0.0],
            [a.cos(), a.sin(), 0.0],
        ]);
        assert!(mesh.validate().valid, "warn threshold is not a gate");
        let rep = mesh.quality_report();
        assert!((rep.quad4_skewness_max.unwrap() - 80.0 / 90.0).abs() < 1e-9);
        assert_eq!(rep.poor_quad4_skewness_count, 1);
        assert!(
            rep.warnings
                .iter()
                .any(|w| w.contains("Quad4 element(s) with skewness > 0.85")),
            "{:?}",
            rep.warnings
        );
    }

    #[test]
    fn quality_quad4_skewness_zero_edge_excluded() {
        // Repeated corner: zero-length corner edges, so no skewness
        // is recorded (never NaN).
        let rep = quad_mesh(vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
        ])
        .quality_report();
        assert_eq!(rep.quad4_skewness_measured_count, 0);
        assert!(rep.quad4_skewness_max.is_none());
        assert!(!serde_json::to_string(&rep).unwrap().contains("NaN"));
    }

    #[test]
    fn quality_quad4_scaled_jacobian_unit_square_is_one() {
        // Counter-clockwise unit square: the reference normal is
        // cross((1,1,0), (-1,1,0)) = (0,0,2) and at every corner the
        // edge cross product is (0,0,1) with unit lengths, so the
        // scaled Jacobian is exactly +1 (the sign convention guard).
        let rep = quad_mesh(vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
        ])
        .quality_report();
        assert_eq!(rep.quad4_scaled_jacobian_measured_count, 1);
        assert!((rep.quad4_scaled_jacobian_min.unwrap() - 1.0).abs() < 1e-12);
        assert!((rep.quad4_scaled_jacobian_mean.unwrap() - 1.0).abs() < 1e-12);
        assert_eq!(rep.worst_quad4_scaled_jacobian_element_id, Some(42));
        assert_eq!(rep.poor_quad4_scaled_jacobian_count, 0);
        assert!(rep.warnings.is_empty(), "{:?}", rep.warnings);
    }

    #[test]
    fn quality_quad4_scaled_jacobian_rhombus_catches_skew_aspect_misses() {
        // Unit-edge rhombus with 10-degree acute corners: every edge
        // is 1, so aspect ratio is 1.0 and sees nothing wrong, but
        // each corner scores sin(corner angle) and the minimum is
        // sin(10 degrees) ~= 0.17365 < 0.2 warn threshold. Warning
        // only: validate() still passes it.
        let angle = 10.0_f64.to_radians();
        let mesh = quad_mesh(vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0 + angle.cos(), angle.sin(), 0.0],
            [angle.cos(), angle.sin(), 0.0],
        ]);
        assert!(mesh.validate().valid, "warn threshold is not a gate");
        let rep = mesh.quality_report();
        assert!((rep.aspect_ratio_max.unwrap() - 1.0).abs() < 1e-12);
        assert_eq!(rep.poor_aspect_count, 0);
        let expected = angle.sin();
        assert!(expected < MESH_QUALITY_QUAD4_SCALED_JACOBIAN_WARN);
        assert_eq!(rep.quad4_scaled_jacobian_measured_count, 1);
        assert!((rep.quad4_scaled_jacobian_min.unwrap() - expected).abs() < 1e-12);
        assert!((rep.quad4_scaled_jacobian_mean.unwrap() - expected).abs() < 1e-12);
        assert_eq!(rep.poor_quad4_scaled_jacobian_count, 1);
        assert!(
            rep.warnings.iter().any(
                |w| w.contains("scaled Jacobian < 0.2") && w.contains("worst element Some(42)")
            ),
            "{:?}",
            rep.warnings
        );
    }

    #[test]
    fn quality_quad4_scaled_jacobian_concave_is_negative() {
        // Dart (0,0), (2,0), (1,0.5), (0,2): the reference normal is
        // cross((1,0.5,0), (-2,2,0)) = (0,0,3). At the concave corner
        // (1,0.5) the edge vectors are (-1,1.5,0) and (1,-0.5,0),
        // whose cross product is (0,0,-1) with lengths sqrt(3.25) and
        // sqrt(1.25), scoring -1/sqrt(4.0625) ~= -0.4961; the other
        // corners score 1, 1/(2*sqrt(1.25)) and 1/sqrt(3.25), so the
        // concave corner is the minimum.
        let rep = quad_mesh(vec![
            [0.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [1.0, 0.5, 0.0],
            [0.0, 2.0, 0.0],
        ])
        .quality_report();
        let expected = -1.0 / 4.0625_f64.sqrt();
        assert_eq!(rep.quad4_scaled_jacobian_measured_count, 1);
        assert!((rep.quad4_scaled_jacobian_min.unwrap() - expected).abs() < 1e-12);
        assert_eq!(rep.worst_quad4_scaled_jacobian_element_id, Some(42));
        assert_eq!(rep.poor_quad4_scaled_jacobian_count, 1);
    }

    #[test]
    fn quality_quad4_scaled_jacobian_warped_matches_hand_value() {
        // Unit square with corner 2 lifted to z = 1. The reference
        // normal is cross((1,1,1), (-1,1,0)) = (-1,-1,2), of length
        // sqrt(6). Corners 0 and 2 score 2/sqrt(6) (corner 0: cross
        // (0,0,1), unit lengths; corner 2: cross (-1,-1,1), lengths
        // sqrt(2) each) and corners 1 and 3 score 3/sqrt(12), so the
        // minimum is 2/sqrt(6) ~= 0.8165 < 1: warping is caught.
        let rep = quad_mesh(vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 1.0],
            [0.0, 1.0, 0.0],
        ])
        .quality_report();
        let expected = 2.0 / 6.0_f64.sqrt();
        assert!(expected < 1.0);
        assert_eq!(rep.quad4_scaled_jacobian_measured_count, 1);
        assert!((rep.quad4_scaled_jacobian_min.unwrap() - expected).abs() < 1e-12);
        assert!((rep.quad4_scaled_jacobian_mean.unwrap() - expected).abs() < 1e-12);
        assert_eq!(rep.poor_quad4_scaled_jacobian_count, 0);
    }

    #[test]
    fn quality_quad4_scaled_jacobian_bowtie_excluded() {
        // Bowtie (0,0), (1,1), (1,0), (0,1): the diagonals (1,0) and
        // (-1,0) are parallel, so the reference normal and the
        // diagonal-cross area are both zero. No scaled Jacobian is
        // recorded (never NaN) and the element is counted degenerate.
        let rep = quad_mesh(vec![
            [0.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
        ])
        .quality_report();
        assert_eq!(rep.degenerate_count, 1);
        assert_eq!(rep.quad4_scaled_jacobian_measured_count, 0);
        assert!(rep.quad4_scaled_jacobian_min.is_none());
        assert!(rep.quad4_scaled_jacobian_mean.is_none());
        assert!(rep.worst_quad4_scaled_jacobian_element_id.is_none());
        assert_eq!(rep.poor_quad4_scaled_jacobian_count, 0);
        assert!(!serde_json::to_string(&rep).unwrap().contains("NaN"));
    }

    #[test]
    fn quality_shell_old_json_without_fields_loads() {
        // A report written before the Tri3/Quad4 fields existed must
        // load with them defaulted (unmeasured), not fail.
        let rep = quad_mesh(vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
        ])
        .quality_report();
        let mut value = serde_json::to_value(&rep).unwrap();
        let object = value.as_object_mut().unwrap();
        for field in [
            "tri_quality_measured_count",
            "tri_quality_min",
            "tri_quality_mean",
            "worst_tri_id",
            "poor_tri_quality_count",
            "quad4_scaled_jacobian_measured_count",
            "quad4_scaled_jacobian_min",
            "quad4_scaled_jacobian_mean",
            "worst_quad4_scaled_jacobian_element_id",
            "poor_quad4_scaled_jacobian_count",
        ] {
            assert!(object.remove(field).is_some(), "field {field} present");
        }
        let back: MeshQualityReport = serde_json::from_value(value).unwrap();
        assert_eq!(back.tri_quality_measured_count, 0);
        assert!(back.tri_quality_min.is_none());
        assert!(back.tri_quality_mean.is_none());
        assert!(back.worst_tri_id.is_none());
        assert_eq!(back.poor_tri_quality_count, 0);
        assert_eq!(back.quad4_scaled_jacobian_measured_count, 0);
        assert!(back.quad4_scaled_jacobian_min.is_none());
        assert!(back.quad4_scaled_jacobian_mean.is_none());
        assert!(back.worst_quad4_scaled_jacobian_element_id.is_none());
        assert_eq!(back.poor_quad4_scaled_jacobian_count, 0);
        assert_eq!(back.node_count, rep.node_count);
    }

    #[test]
    fn quality_line_lengths_hand_computed_with_first_id_on_ties() {
        // Bar2 (0,0,0)->(3,4,0) has length 5 (3-4-5 triangle), Beam2
        // (0,0,0)->(0,0,2) has length 2, and a second Bar2 of length 5
        // ties for longest: the first id wins. Mean = (5+2+5)/3 = 4.
        let mesh = StructMesh {
            nodes: vec![
                [0.0, 0.0, 0.0],
                [3.0, 4.0, 0.0],
                [0.0, 0.0, 2.0],
                [5.0, 0.0, 0.0],
            ],
            elements: vec![
                ElementRecord {
                    id: 10,
                    kind: ElementKind::Bar2,
                    nodes: vec![0, 1],
                    physical_tag: None,
                },
                ElementRecord {
                    id: 11,
                    kind: ElementKind::Beam2,
                    nodes: vec![0, 2],
                    physical_tag: None,
                },
                ElementRecord {
                    id: 12,
                    kind: ElementKind::Bar2,
                    nodes: vec![0, 3],
                    physical_tag: None,
                },
            ],
            node_sets: Default::default(),
            element_sets: Default::default(),
        };
        let rep = mesh.quality_report();
        assert_eq!(rep.line_element_count, 3);
        assert_eq!(rep.min_line_length_m, Some(2.0));
        assert_eq!(rep.max_line_length_m, Some(5.0));
        assert_eq!(rep.mean_line_length_m, Some(4.0));
        assert_eq!(rep.longest_line_element_id, Some(10), "first on ties");
        assert_eq!(rep.shortest_line_element_id, Some(11));
        assert_eq!(rep.degenerate_count, 0);
        assert_eq!(rep.aspect_measured_count, 0, "lines have no aspect ratio");
        assert!(rep.warnings.is_empty(), "{:?}", rep.warnings);
    }

    #[test]
    fn quality_line_zero_length_degenerate_is_measured() {
        // A zero-length Bar2 (both ends on one node) is degenerate,
        // but like a measured degenerate surface/volume element it
        // stays in the length statistics: minimum 0, named by the
        // shortest id. Mean = (0 + 2) / 2 = 1. validate() is
        // untouched and still refuses it.
        let mesh = StructMesh {
            nodes: vec![[1.0, 1.0, 1.0], [1.0, 1.0, 3.0]],
            elements: vec![
                ElementRecord {
                    id: 20,
                    kind: ElementKind::Bar2,
                    nodes: vec![0, 0],
                    physical_tag: None,
                },
                ElementRecord {
                    id: 21,
                    kind: ElementKind::Beam2,
                    nodes: vec![0, 1],
                    physical_tag: None,
                },
            ],
            node_sets: Default::default(),
            element_sets: Default::default(),
        };
        assert!(!mesh.validate().valid, "zero-length line is refused");
        let rep = mesh.quality_report();
        assert_eq!(rep.line_element_count, 2);
        assert_eq!(rep.min_line_length_m, Some(0.0));
        assert_eq!(rep.max_line_length_m, Some(2.0));
        assert_eq!(rep.mean_line_length_m, Some(1.0));
        assert_eq!(rep.shortest_line_element_id, Some(20));
        assert_eq!(rep.longest_line_element_id, Some(21));
        assert_eq!(rep.degenerate_count, 1);
        assert!(
            rep.warnings.iter().any(|w| w.contains("degenerate")),
            "{:?}",
            rep.warnings
        );
    }

    #[test]
    fn quality_line_malformed_and_nonfinite_excluded() {
        // Only the well-formed finite Bar2 of length 3 is measured.
        // A one-node Bar2 and an out-of-range Beam2 are malformed; a
        // Beam2 touching a NaN node is non-finite. All three still
        // appear in element_counts_by_kind.
        let mesh = StructMesh {
            nodes: vec![[0.0, 0.0, 0.0], [3.0, 0.0, 0.0], [f64::NAN, 0.0, 0.0]],
            elements: vec![
                ElementRecord {
                    id: 30,
                    kind: ElementKind::Bar2,
                    nodes: vec![0, 1],
                    physical_tag: None,
                },
                ElementRecord {
                    id: 31,
                    kind: ElementKind::Bar2,
                    nodes: vec![0],
                    physical_tag: None,
                },
                ElementRecord {
                    id: 32,
                    kind: ElementKind::Beam2,
                    nodes: vec![0, 99],
                    physical_tag: None,
                },
                ElementRecord {
                    id: 33,
                    kind: ElementKind::Beam2,
                    nodes: vec![0, 2],
                    physical_tag: None,
                },
            ],
            node_sets: Default::default(),
            element_sets: Default::default(),
        };
        let rep = mesh.quality_report();
        assert_eq!(rep.line_element_count, 1);
        assert_eq!(rep.min_line_length_m, Some(3.0));
        assert_eq!(rep.max_line_length_m, Some(3.0));
        assert_eq!(rep.mean_line_length_m, Some(3.0));
        assert_eq!(rep.longest_line_element_id, Some(30));
        assert_eq!(rep.shortest_line_element_id, Some(30));
        assert_eq!(rep.malformed_count, 2);
        assert_eq!(rep.nonfinite_count, 1);
        assert_eq!(rep.element_counts_by_kind.get("bar2"), Some(&2));
        assert_eq!(rep.element_counts_by_kind.get("beam2"), Some(&2));
        assert!(!serde_json::to_string(&rep).unwrap().contains("NaN"));
    }

    #[test]
    fn quality_line_no_line_elements_and_old_json_without_fields_loads() {
        // No Bar2/Beam2 at all: count 0 and every length field None.
        let rep =
            tri_mesh(vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]]).quality_report();
        assert_eq!(rep.line_element_count, 0);
        assert!(rep.min_line_length_m.is_none());
        assert!(rep.max_line_length_m.is_none());
        assert!(rep.mean_line_length_m.is_none());
        assert!(rep.longest_line_element_id.is_none());
        assert!(rep.shortest_line_element_id.is_none());

        // A report written before the line fields existed must load
        // with them defaulted (unmeasured), not fail.
        let mesh = StructMesh {
            nodes: vec![[0.0, 0.0, 0.0], [3.0, 4.0, 0.0]],
            elements: vec![ElementRecord {
                id: 40,
                kind: ElementKind::Bar2,
                nodes: vec![0, 1],
                physical_tag: None,
            }],
            node_sets: Default::default(),
            element_sets: Default::default(),
        };
        let rep = mesh.quality_report();
        assert_eq!(rep.max_line_length_m, Some(5.0));
        let mut value = serde_json::to_value(&rep).unwrap();
        let object = value.as_object_mut().unwrap();
        for field in [
            "line_element_count",
            "min_line_length_m",
            "max_line_length_m",
            "mean_line_length_m",
            "longest_line_element_id",
            "shortest_line_element_id",
        ] {
            assert!(object.remove(field).is_some(), "field {field} present");
        }
        let back: MeshQualityReport = serde_json::from_value(value).unwrap();
        assert_eq!(back.line_element_count, 0);
        assert!(back.min_line_length_m.is_none());
        assert!(back.max_line_length_m.is_none());
        assert!(back.mean_line_length_m.is_none());
        assert!(back.longest_line_element_id.is_none());
        assert!(back.shortest_line_element_id.is_none());
        assert_eq!(back.node_count, rep.node_count);
    }

    fn boundary_mesh(nodes: Vec<[f64; 3]>, elements: Vec<(ElementKind, Vec<usize>)>) -> StructMesh {
        StructMesh {
            nodes,
            elements: elements
                .into_iter()
                .enumerate()
                .map(|(id, (kind, nodes))| ElementRecord {
                    id,
                    kind,
                    nodes,
                    physical_tag: None,
                })
                .collect(),
            node_sets: Default::default(),
            element_sets: Default::default(),
        }
    }

    fn corner_tet_nodes() -> Vec<[f64; 3]> {
        vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
        ]
    }

    #[test]
    fn quality_boundary_single_tet_all_faces_uncovered() {
        let mesh = boundary_mesh(
            corner_tet_nodes(),
            vec![(ElementKind::Tet4, vec![0, 1, 2, 3])],
        );
        // Coverage is a warning only: validation is unchanged.
        assert!(mesh.validate().valid);
        let rep = mesh.quality_report();
        assert_eq!(rep.boundary_face_count, 4);
        assert_eq!(rep.covered_boundary_face_count, 0);
        assert_eq!(rep.uncovered_boundary_face_count, 4);
        assert_eq!(rep.non_manifold_face_count, 0);
        assert_eq!(rep.warnings.len(), 1, "{:?}", rep.warnings);
        assert!(rep.warnings[0].contains("4 uncovered boundary face(s)"));
    }

    #[test]
    fn quality_boundary_tet_with_matching_tri3_surface_is_covered() {
        // The tet's 4 faces as Tri3 elements, one in shuffled node
        // order and one duplicated: exact node-set match covers each
        // boundary face once, duplicates do not double-count.
        let mesh = boundary_mesh(
            corner_tet_nodes(),
            vec![
                (ElementKind::Tet4, vec![0, 1, 2, 3]),
                (ElementKind::Tri3, vec![2, 0, 1]),
                (ElementKind::Tri3, vec![0, 1, 3]),
                (ElementKind::Tri3, vec![0, 2, 3]),
                (ElementKind::Tri3, vec![1, 2, 3]),
                (ElementKind::Tri3, vec![1, 2, 3]),
            ],
        );
        let rep = mesh.quality_report();
        assert_eq!(rep.boundary_face_count, 4);
        assert_eq!(rep.covered_boundary_face_count, 4);
        assert_eq!(rep.uncovered_boundary_face_count, 0);
        assert_eq!(rep.non_manifold_face_count, 0);
        assert!(rep.warnings.is_empty(), "{:?}", rep.warnings);
    }

    #[test]
    fn quality_boundary_shared_tet_face_is_not_boundary() {
        // Two tets sharing face {0,1,2} from opposite sides: 8 faces
        // minus the shared face counted for both = 6 boundary faces.
        // A Tri3 on the shared (internal) face covers nothing.
        let mut nodes = corner_tet_nodes();
        nodes.push([0.0, 0.0, -1.0]);
        let mesh = boundary_mesh(
            nodes,
            vec![
                (ElementKind::Tet4, vec![0, 1, 2, 3]),
                (ElementKind::Tet4, vec![0, 2, 1, 4]),
                (ElementKind::Tri3, vec![0, 1, 2]),
            ],
        );
        let rep = mesh.quality_report();
        assert_eq!(rep.boundary_face_count, 6);
        assert_eq!(rep.covered_boundary_face_count, 0);
        assert_eq!(rep.uncovered_boundary_face_count, 6);
        assert_eq!(rep.non_manifold_face_count, 0);
    }

    #[test]
    fn quality_boundary_single_hex8_and_one_matching_quad4() {
        let rep = hex8_mesh(unit_hex8_nodes()).quality_report();
        assert_eq!(rep.boundary_face_count, 6);
        assert_eq!(rep.covered_boundary_face_count, 0);
        assert_eq!(rep.uncovered_boundary_face_count, 6);
        assert_eq!(rep.non_manifold_face_count, 0);

        // One Quad4 on the bottom face {0,1,2,3} (shuffled, plus a
        // duplicate) covers exactly that one of the 6 faces.
        let mesh = boundary_mesh(
            unit_hex8_nodes(),
            vec![
                (ElementKind::Hex8, (0..8).collect()),
                (ElementKind::Quad4, vec![2, 1, 0, 3]),
                (ElementKind::Quad4, vec![0, 1, 2, 3]),
            ],
        );
        let rep = mesh.quality_report();
        assert_eq!(rep.boundary_face_count, 6);
        assert_eq!(rep.covered_boundary_face_count, 1);
        assert_eq!(rep.uncovered_boundary_face_count, 5);
        assert_eq!(rep.non_manifold_face_count, 0);
        assert!(
            rep.warnings
                .iter()
                .any(|w| w.contains("5 uncovered boundary face(s)")),
            "{:?}",
            rep.warnings
        );
    }

    #[test]
    fn quality_boundary_non_manifold_face_is_counted_and_warned() {
        // Three tets sharing face {0,1,2}: that face is non-manifold
        // (3 owners), the other 3 faces of each tet are boundary.
        let mut nodes = corner_tet_nodes();
        nodes.push([0.0, 0.0, -1.0]);
        nodes.push([1.0, 1.0, 1.0]);
        let mesh = boundary_mesh(
            nodes,
            vec![
                (ElementKind::Tet4, vec![0, 1, 2, 3]),
                (ElementKind::Tet4, vec![0, 2, 1, 4]),
                (ElementKind::Tet4, vec![0, 1, 2, 5]),
                // A surface element on the non-manifold face covers
                // nothing: it is not a boundary face.
                (ElementKind::Tri3, vec![0, 1, 2]),
            ],
        );
        let rep = mesh.quality_report();
        assert_eq!(rep.boundary_face_count, 9);
        assert_eq!(rep.covered_boundary_face_count, 0);
        assert_eq!(rep.uncovered_boundary_face_count, 9);
        assert_eq!(rep.non_manifold_face_count, 1);
        assert!(
            rep.warnings
                .iter()
                .any(|w| w.contains("1 non-manifold face(s)")),
            "{:?}",
            rep.warnings
        );
    }

    #[test]
    fn quality_boundary_malformed_elements_excluded_and_pure_surface_quiet() {
        // Malformed volume elements (wrong node count, out-of-range
        // node) contribute no faces; malformed surface elements cover
        // nothing. Only the one well-formed tet counts.
        let mesh = boundary_mesh(
            corner_tet_nodes(),
            vec![
                (ElementKind::Tet4, vec![0, 1, 2, 3]),
                (ElementKind::Tet4, vec![0, 1, 2]),
                (ElementKind::Tet4, vec![0, 1, 2, 99]),
                (ElementKind::Hex8, vec![0, 1, 2, 3]),
                (ElementKind::Tri3, vec![0, 1]),
                (ElementKind::Tri3, vec![0, 1, 99]),
            ],
        );
        let rep = mesh.quality_report();
        assert_eq!(rep.malformed_count, 5);
        assert_eq!(rep.boundary_face_count, 4);
        assert_eq!(rep.covered_boundary_face_count, 0);
        assert_eq!(rep.uncovered_boundary_face_count, 4);
        assert_eq!(rep.non_manifold_face_count, 0);

        // A pure surface mesh has no boundary faces and no warning.
        let rep =
            tri_mesh(vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]]).quality_report();
        assert_eq!(rep.boundary_face_count, 0);
        assert_eq!(rep.covered_boundary_face_count, 0);
        assert_eq!(rep.uncovered_boundary_face_count, 0);
        assert_eq!(rep.non_manifold_face_count, 0);
        assert!(rep.warnings.is_empty(), "{:?}", rep.warnings);
    }

    #[test]
    fn quality_boundary_old_json_without_fields_loads() {
        // A report written before the boundary fields existed must
        // load with them defaulted to 0, not fail.
        let rep = boundary_mesh(
            corner_tet_nodes(),
            vec![(ElementKind::Tet4, vec![0, 1, 2, 3])],
        )
        .quality_report();
        assert_eq!(rep.boundary_face_count, 4);
        let mut value = serde_json::to_value(&rep).unwrap();
        let object = value.as_object_mut().unwrap();
        for field in [
            "boundary_face_count",
            "covered_boundary_face_count",
            "uncovered_boundary_face_count",
            "non_manifold_face_count",
        ] {
            assert!(object.remove(field).is_some(), "field {field} present");
        }
        let back: MeshQualityReport = serde_json::from_value(value).unwrap();
        assert_eq!(back.boundary_face_count, 0);
        assert_eq!(back.covered_boundary_face_count, 0);
        assert_eq!(back.uncovered_boundary_face_count, 0);
        assert_eq!(back.non_manifold_face_count, 0);
        assert_eq!(back.volume_element_count, rep.volume_element_count);
    }

    #[test]
    fn quality_physical_group_counts_reconcile_blank_untagged_and_malformed() {
        // Named groups, a blank tag in both spellings, an untagged
        // element, and a malformed element carrying a named tag.
        // Physical-group coverage counts every element, malformed
        // included, mirroring element_counts_by_kind; the tagged /
        // untagged totals keep their meaning (any Some(tag) is
        // tagged), and map + blank reconciles to the tagged total.
        let tri = |id: usize, physical_tag: Option<&str>| ElementRecord {
            id,
            kind: ElementKind::Tri3,
            nodes: vec![0, 1, 2],
            physical_tag: physical_tag.map(str::to_string),
        };
        let mesh = StructMesh {
            nodes: vec![
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.0, 0.0, 1.0],
                [1.0, 0.0, 1.0],
                [0.0, 1.0, 1.0],
            ],
            elements: vec![
                tri(0, Some("solid")),
                tri(1, Some("solid")),
                // Non-blank tags key the map exactly, untrimmed:
                // " wall " is its own group, not merged into "wall".
                tri(2, Some(" wall ")),
                // Malformed (out-of-range node) but still counted
                // in its named group.
                ElementRecord {
                    id: 3,
                    kind: ElementKind::Tet4,
                    nodes: vec![3, 4, 5, 99],
                    physical_tag: Some("solid".into()),
                },
                tri(4, Some("")),
                tri(5, Some("  \t")),
                tri(6, None),
            ],
            node_sets: Default::default(),
            element_sets: Default::default(),
        };
        let rep = mesh.quality_report();
        assert_eq!(rep.element_count, 7);
        assert_eq!(rep.malformed_count, 1);
        assert_eq!(rep.physical_tagged_element_count, 6);
        assert_eq!(rep.untagged_element_count, 1);
        assert_eq!(
            rep.physical_group_element_counts,
            BTreeMap::from([(" wall ".to_string(), 1), ("solid".to_string(), 3)])
        );
        assert_eq!(rep.blank_physical_tag_count, 2);
        // Reconciliation: every tagged element is in exactly one
        // named group or in the blank-tag count.
        let grouped: usize = rep.physical_group_element_counts.values().sum();
        assert_eq!(
            grouped + rep.blank_physical_tag_count,
            rep.physical_tagged_element_count
        );
        assert_eq!(rep.unreferenced_node_count, 0);
        assert!(
            rep.warnings
                .iter()
                .any(|w| w.contains("2 element(s) carry a blank")),
            "{:?}",
            rep.warnings
        );
        // Report round-trips through serde unchanged.
        let back: MeshQualityReport =
            serde_json::from_str(&serde_json::to_string(&rep).unwrap()).unwrap();
        assert_eq!(back, rep);
    }

    #[test]
    fn quality_unreferenced_nodes_ignore_node_sets_and_bad_ids() {
        // Node 3 is referenced only by a malformed element (wrong
        // node count, plus an out-of-range id): that in-range
        // reference still counts. Node 4 is held only by a node
        // set, which is not an element reference, so it alone is
        // unreferenced. The out-of-range id 99 references nothing
        // and must not panic.
        let mut mesh = StructMesh {
            nodes: vec![
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [0.0, 0.0, 1.0],
                [2.0, 2.0, 2.0],
            ],
            elements: vec![
                ElementRecord {
                    id: 0,
                    kind: ElementKind::Tri3,
                    nodes: vec![0, 1, 2],
                    physical_tag: None,
                },
                ElementRecord {
                    id: 1,
                    kind: ElementKind::Tet4,
                    nodes: vec![3, 99],
                    physical_tag: None,
                },
            ],
            node_sets: Default::default(),
            element_sets: Default::default(),
        };
        mesh.node_sets.insert("orphan".to_string(), vec![4]);
        let rep = mesh.quality_report();
        assert_eq!(rep.malformed_count, 1);
        assert_eq!(rep.unreferenced_node_count, 1);
        assert!(
            rep.warnings
                .iter()
                .any(|w| w.contains("1 node(s) are not referenced by any element")),
            "{:?}",
            rep.warnings
        );

        // Every node referenced: recorded 0 and no such warning.
        let rep =
            tri_mesh(vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]]).quality_report();
        assert_eq!(rep.unreferenced_node_count, 0);
        assert!(rep.warnings.is_empty(), "{:?}", rep.warnings);

        // Empty mesh: no groups, no blank tags, no unreferenced
        // nodes, no warnings.
        let empty = StructMesh::default().quality_report();
        assert!(empty.physical_group_element_counts.is_empty());
        assert_eq!(empty.blank_physical_tag_count, 0);
        assert_eq!(empty.unreferenced_node_count, 0);
        assert!(empty.warnings.is_empty(), "{:?}", empty.warnings);
    }

    #[test]
    fn quality_physical_group_and_unreferenced_old_json_without_fields_loads() {
        // A report written before these fields existed must load
        // with them defaulted (empty map, 0, 0), not fail. The
        // defaulted unreferenced 0 is indistinguishable from a
        // recorded 0 — readers must not treat it as proof.
        let mesh = StructMesh {
            nodes: vec![
                [0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0],
                [0.0, 1.0, 0.0],
                [2.0, 2.0, 2.0],
            ],
            elements: vec![ElementRecord {
                id: 0,
                kind: ElementKind::Tri3,
                nodes: vec![0, 1, 2],
                physical_tag: Some("solid".into()),
            }],
            node_sets: Default::default(),
            element_sets: Default::default(),
        };
        let rep = mesh.quality_report();
        assert_eq!(
            rep.physical_group_element_counts,
            BTreeMap::from([("solid".to_string(), 1)])
        );
        assert_eq!(rep.unreferenced_node_count, 1);
        let mut value = serde_json::to_value(&rep).unwrap();
        let object = value.as_object_mut().unwrap();
        for field in [
            "physical_group_element_counts",
            "blank_physical_tag_count",
            "unreferenced_node_count",
        ] {
            assert!(object.remove(field).is_some(), "field {field} present");
        }
        let back: MeshQualityReport = serde_json::from_value(value).unwrap();
        assert!(back.physical_group_element_counts.is_empty());
        assert_eq!(back.blank_physical_tag_count, 0);
        assert_eq!(back.unreferenced_node_count, 0);
        assert_eq!(
            back.physical_tagged_element_count,
            rep.physical_tagged_element_count
        );
    }

    #[test]
    fn quality_surface_areas_and_empty_mesh() {
        // 3-4-5 triangle (area 6, aspect 5/3) plus unit square quad
        // (area 1, aspect 1): mean area 3.5.
        let mesh = StructMesh {
            nodes: vec![
                [0.0, 0.0, 0.0],
                [3.0, 0.0, 0.0],
                [0.0, 4.0, 0.0],
                [1.0, 1.0, 0.0],
                [2.0, 1.0, 0.0],
                [2.0, 2.0, 0.0],
                [1.0, 2.0, 0.0],
            ],
            elements: vec![
                ElementRecord {
                    id: 0,
                    kind: ElementKind::Tri3,
                    nodes: vec![0, 1, 2],
                    physical_tag: None,
                },
                ElementRecord {
                    id: 1,
                    kind: ElementKind::Quad4,
                    nodes: vec![3, 4, 5, 6],
                    physical_tag: None,
                },
            ],
            node_sets: Default::default(),
            element_sets: Default::default(),
        };
        let rep = mesh.quality_report();
        assert_eq!(rep.surface_element_count, 2);
        assert!((rep.min_surface_area_m2.unwrap() - 1.0).abs() < 1e-12);
        assert!((rep.max_surface_area_m2.unwrap() - 6.0).abs() < 1e-12);
        assert!((rep.mean_surface_area_m2.unwrap() - 3.5).abs() < 1e-12);
        assert!((rep.aspect_ratio_max.unwrap() - 5.0 / 3.0).abs() < 1e-12);
        assert_eq!(rep.worst_aspect_element_id, Some(0));
        // 3-4-5 triangle q = 4*sqrt(3)*6/(9+16+25); unit square
        // scaled Jacobian = 1.
        assert_eq!(rep.tri_quality_measured_count, 1);
        assert!((rep.tri_quality_min.unwrap() - 4.0 * 3.0_f64.sqrt() * 6.0 / 50.0).abs() < 1e-12);
        assert_eq!(rep.quad4_scaled_jacobian_measured_count, 1);
        assert!((rep.quad4_scaled_jacobian_min.unwrap() - 1.0).abs() < 1e-12);
        assert!(rep.characteristic_size_m.is_none(), "no volume elements");

        let empty = StructMesh::default().quality_report();
        assert_eq!(empty.node_count, 0);
        assert_eq!(empty.element_count, 0);
        assert!(empty.element_counts_by_kind.is_empty());
        assert!(empty.min_element_volume_m3.is_none());
        assert!(empty.mean_surface_area_m2.is_none());
        assert!(empty.aspect_ratio_max.is_none());
        assert!(empty.tet_quality_min.is_none());
        assert_eq!(empty.hex8_scaled_jacobian_measured_count, 0);
        assert!(empty.hex8_scaled_jacobian_min.is_none());
        assert_eq!(empty.tri_quality_measured_count, 0);
        assert!(empty.tri_quality_min.is_none());
        assert_eq!(empty.quad4_scaled_jacobian_measured_count, 0);
        assert!(empty.quad4_scaled_jacobian_min.is_none());
        assert_eq!(empty.line_element_count, 0);
        assert!(empty.min_line_length_m.is_none());
        assert!(empty.max_line_length_m.is_none());
        assert!(empty.mean_line_length_m.is_none());
        assert!(empty.longest_line_element_id.is_none());
        assert!(empty.shortest_line_element_id.is_none());
        assert!(empty.characteristic_size_m.is_none());
        assert_eq!(empty.degenerate_count, 0);
        assert!(empty.warnings.is_empty());
    }

    #[test]
    fn micro_scale_10um_tet4_quality_report_is_valid() {
        let s = 1.0e-5_f64; // 10 microns -> volume ~1.67e-16 m^3 (< 1e-15!)
        let mesh = StructMesh {
            nodes: vec![[0.0, 0.0, 0.0], [s, 0.0, 0.0], [0.0, s, 0.0], [0.0, 0.0, s]],
            elements: vec![ElementRecord {
                id: 0,
                kind: ElementKind::Tet4,
                nodes: vec![0, 1, 2, 3],
                physical_tag: None,
            }],
            node_sets: HashMap::new(),
            element_sets: HashMap::new(),
        };
        let rep = mesh.quality_report();
        assert_eq!(rep.degenerate_count, 0, "valid 10um Tet4 must not be degenerate: {rep:?}");
        assert_eq!(rep.inverted_count, 0, "valid 10um Tet4 must not be inverted: {rep:?}");
    }

    #[test]
    fn swept_l_section_hex8_validates_clean_with_exact_volume() {
        // L-shaped cross-section made of 3 unit quads: area = 3.0 m^2.
        // Swept along z = 5.0 m in 4 layers -> 12 valid Hex8 elements, exact V = 15.0 m^3.
        let pts_2d = vec![
            [0.0, 0.0], [1.0, 0.0], [2.0, 0.0],
            [0.0, 1.0], [1.0, 1.0], [2.0, 1.0],
            [0.0, 2.0], [1.0, 2.0],
        ];
        let quads = vec![
            [0, 1, 4, 3],
            [1, 2, 5, 4],
            [3, 4, 7, 6],
        ];
        let mesh = generate_hex8_swept_profile(&pts_2d, &quads, [0.0, 0.0, 5.0], 4).unwrap();
        assert_eq!(mesh.elements.len(), 12);
        let q = mesh.quality_report();
        assert_eq!(q.inverted_count, 0);
        assert_eq!(q.degenerate_count, 0);
        assert!(
            (q.total_signed_volume_m3 - 15.0).abs() < 1e-10,
            "vol={}",
            q.total_signed_volume_m3
        );
    }

    #[test]
    fn gmsh_msh4_parses_tet4_and_matches_auto_dispatch() {
        let msh4 = "\
$MeshFormat
4.1 0 8
$EndMeshFormat
$Nodes
1 4 1 4
3 1 0 4
1
2
3
4
0.0 0.0 0.0
1.0 0.0 0.0
0.0 1.0 0.0
0.0 0.0 1.0
$EndNodes
$Elements
1 1 1 1
3 1 4 1
1 1 2 3 4
$EndElements
";
        let m = parse_gmsh_msh_auto(msh4).unwrap();
        assert_eq!(m.nodes.len(), 4);
        assert_eq!(m.elements.len(), 1);
        assert_eq!(m.elements[0].kind, ElementKind::Tet4);
        assert_eq!(m.elements[0].nodes, vec![0, 1, 2, 3]);
    }
}
