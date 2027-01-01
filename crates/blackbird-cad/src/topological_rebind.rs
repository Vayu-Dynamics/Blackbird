// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

/*
    Technical Specification — Persistent Topological Naming & Rebuild Rebinding.

    Matching contract:
    - Resolves stored face, edge, and vertex anchors against rebuilt B-rep topology
      using geometric signatures (area, centroid, normal, adjacency, curve length,
      midpoint, tangent, and originating feature ID).
    - Never binds by kernel list index. Lost or ambiguous entities preserve their
      previous anchor and emit explicit diagnostics to block downstream analysis.
*/

//! Persistent topological naming across exact-kernel rebuilds (M2).
//!
//! Stored names are resolved against the fresh faces, edges and vertices by
//! geometry (area, centroid, normal, adjacency, feature, and for edges curve
//! type, length, midpoint, tangent) and resolved anchors are refreshed with a
//! bump of their rebind generation. A name is never bound by list position;
//! lost/ambiguous anchors stay unchanged and are reported.

use serde::{Deserialize, Serialize};

use crate::document::{
    resolve_edge_names, resolve_topological_names, resolve_vertex_names, NameResolution,
    TopologicalNameStore, TopologyEdge, TopologyFace, TopologyVertex,
};

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct RebuildNamingReport {
    pub resolutions: Vec<NameResolution>,
    pub resolved: usize,
    pub ambiguous: usize,
    pub lost: usize,
    /// Resolved names whose stored anchor geometry changed in this rebuild.
    pub rebound: usize,
    pub lost_names: Vec<String>,
    pub ambiguous_names: Vec<String>,
    #[serde(default)]
    pub edge_resolutions: Vec<NameResolution>,
    #[serde(default)]
    pub edge_resolved: usize,
    #[serde(default)]
    pub edge_ambiguous: usize,
    #[serde(default)]
    pub edge_lost: usize,
    #[serde(default)]
    pub edge_rebound: usize,
    #[serde(default)]
    pub edge_lost_names: Vec<String>,
    #[serde(default)]
    pub edge_ambiguous_names: Vec<String>,
    #[serde(default)]
    pub vertex_resolutions: Vec<NameResolution>,
    #[serde(default)]
    pub vertex_resolved: usize,
    #[serde(default)]
    pub vertex_ambiguous: usize,
    #[serde(default)]
    pub vertex_lost: usize,
    #[serde(default)]
    pub vertex_rebound: usize,
    #[serde(default)]
    pub vertex_lost_names: Vec<String>,
    #[serde(default)]
    pub vertex_ambiguous_names: Vec<String>,
}

fn find_resolved<'a>(resolutions: &'a [NameResolution], name: &str) -> Option<&'a str> {
    resolutions.iter().find_map(|resolution| match resolution {
        NameResolution::Resolved {
            name: n,
            rebuild_id,
            ..
        } if n == name => Some(rebuild_id.as_str()),
        _ => None,
    })
}

fn find_outcome<'a>(resolutions: &'a [NameResolution], name: &str) -> Option<&'a NameResolution> {
    resolutions.iter().find(|resolution| match resolution {
        NameResolution::Resolved { name: n, .. }
        | NameResolution::Ambiguous { name: n, .. }
        | NameResolution::Lost { name: n, .. } => n == name,
    })
}

impl RebuildNamingReport {
    pub fn all_resolved(&self) -> bool {
        self.ambiguous == 0
            && self.lost == 0
            && self.edge_ambiguous == 0
            && self.edge_lost == 0
            && self.vertex_ambiguous == 0
            && self.vertex_lost == 0
    }

    pub fn rebuild_id_for(&self, name: &str) -> Option<&str> {
        find_resolved(&self.resolutions, name)
    }

    pub fn outcome_for(&self, name: &str) -> Option<&NameResolution> {
        find_outcome(&self.resolutions, name)
    }

    pub fn edge_rebuild_id_for(&self, name: &str) -> Option<&str> {
        find_resolved(&self.edge_resolutions, name)
    }

    pub fn edge_outcome_for(&self, name: &str) -> Option<&NameResolution> {
        find_outcome(&self.edge_resolutions, name)
    }

    pub fn vertex_rebuild_id_for(&self, name: &str) -> Option<&str> {
        find_resolved(&self.vertex_resolutions, name)
    }

    pub fn vertex_outcome_for(&self, name: &str) -> Option<&NameResolution> {
        find_outcome(&self.vertex_resolutions, name)
    }

    /// Every name that blocks downstream analysis after this rebuild:
    /// ambiguous (including bijection violations) and lost, across faces,
    /// edges and vertices. Empty iff `all_resolved()`.
    pub fn blocking_names(&self) -> Vec<String> {
        let mut names: Vec<String> = Vec::new();
        for list in [
            &self.ambiguous_names,
            &self.lost_names,
            &self.edge_ambiguous_names,
            &self.edge_lost_names,
            &self.vertex_ambiguous_names,
            &self.vertex_lost_names,
        ] {
            names.extend(list.iter().cloned());
        }
        names
    }
}

/// Resolves every face name in `store` against a rebuild's faces and refreshes
/// the anchors of resolved names to the matched geometry. Lost and ambiguous
/// anchors are kept so a later matching rebuild can resolve them again.
///
/// This is the face-only convenience wrapper; use
/// [`rebind_topology_after_rebuild`] when the rebuild also reports edges or
/// vertices.
pub fn rebind_names_after_rebuild(
    store: &mut TopologicalNameStore,
    faces: &[TopologyFace],
) -> RebuildNamingReport {
    rebind_impl(store, faces, Some(&[]), Some(&[]))
}

/// Faces+edges rebind for exact-kernel reports, whose topology carries no
/// vertices: vertex anchors are **not assessed** (left untouched, absent
/// from the report) rather than falsely reported Lost against an empty
/// vertex list. This is the production entry point used by
/// `CadDocument::rebind_names_from_exact_report`.
pub fn rebind_faces_edges_after_rebuild(
    store: &mut TopologicalNameStore,
    faces: &[TopologyFace],
    edges: &[TopologyEdge],
) -> RebuildNamingReport {
    rebind_impl(store, faces, Some(edges), None)
}

/// Resolves every stored face, edge and vertex name against a rebuild and
/// refreshes each resolved anchor to the matched geometry, bumping its
/// `generation`. Lost and ambiguous anchors are left unchanged and reported
/// by name; nothing is ever rebound by list position.
pub fn rebind_topology_after_rebuild(
    store: &mut TopologicalNameStore,
    faces: &[TopologyFace],
    edges: &[TopologyEdge],
    vertices: &[TopologyVertex],
) -> RebuildNamingReport {
    rebind_impl(store, faces, Some(edges), Some(vertices))
}

fn rebind_impl(
    store: &mut TopologicalNameStore,
    faces: &[TopologyFace],
    edges: Option<&[TopologyEdge]>,
    vertices: Option<&[TopologyVertex]>,
) -> RebuildNamingReport {
    let resolutions = resolve_topological_names(store, faces);
    let (mut resolved, mut ambiguous, mut lost, mut rebound) = (0usize, 0usize, 0usize, 0usize);
    let mut lost_names = Vec::new();
    let mut ambiguous_names = Vec::new();

    for resolution in &resolutions {
        match resolution {
            NameResolution::Resolved {
                name, rebuild_id, ..
            } => {
                resolved += 1;
                let Some(face) = faces.iter().find(|f| f.rebuild_id == *rebuild_id) else {
                    continue;
                };
                let Some(anchor) = store.anchors.get_mut(name) else {
                    continue;
                };
                let changed = anchor.area_m2.to_bits() != face.area_m2.to_bits()
                    || anchor.centroid_m != face.centroid_m
                    || anchor.normal != face.normal
                    || anchor.adjacent_faces != face.adjacent_faces
                    || anchor.feature_id != face.feature_id;
                if changed {
                    anchor.area_m2 = face.area_m2;
                    anchor.centroid_m = face.centroid_m;
                    anchor.normal = face.normal;
                    anchor.adjacent_faces = face.adjacent_faces;
                    anchor.feature_id = face.feature_id.clone();
                    anchor.generation = anchor.generation.saturating_add(1);
                    rebound += 1;
                }
            }
            NameResolution::Ambiguous { name, .. } => {
                ambiguous += 1;
                ambiguous_names.push(name.clone());
            }
            NameResolution::Lost { name, .. } => {
                lost += 1;
                lost_names.push(name.clone());
            }
        }
    }

    let edge_resolutions = edges.map_or_else(Vec::new, |edges| resolve_edge_names(store, edges));
    let edges = edges.unwrap_or(&[]);
    let (mut edge_resolved, mut edge_ambiguous, mut edge_lost, mut edge_rebound) =
        (0usize, 0usize, 0usize, 0usize);
    let mut edge_lost_names = Vec::new();
    let mut edge_ambiguous_names = Vec::new();
    for resolution in &edge_resolutions {
        match resolution {
            NameResolution::Resolved {
                name, rebuild_id, ..
            } => {
                edge_resolved += 1;
                let Some(edge) = edges.iter().find(|e| e.rebuild_id == *rebuild_id) else {
                    continue;
                };
                let Some(anchor) = store.edge_anchors.get_mut(name) else {
                    continue;
                };
                let changed = anchor.curve_type != edge.curve_type
                    || anchor.length_m.to_bits() != edge.length_m.to_bits()
                    || anchor.midpoint_m != edge.midpoint_m
                    || anchor.tangent != edge.tangent
                    || anchor.adjacent_faces != edge.adjacent_faces
                    || anchor.feature_id != edge.feature_id;
                if changed {
                    anchor.curve_type = edge.curve_type.clone();
                    anchor.length_m = edge.length_m;
                    anchor.midpoint_m = edge.midpoint_m;
                    anchor.tangent = edge.tangent;
                    anchor.adjacent_faces = edge.adjacent_faces;
                    anchor.feature_id = edge.feature_id.clone();
                    anchor.generation = anchor.generation.saturating_add(1);
                    edge_rebound += 1;
                }
            }
            NameResolution::Ambiguous { name, .. } => {
                edge_ambiguous += 1;
                edge_ambiguous_names.push(name.clone());
            }
            NameResolution::Lost { name, .. } => {
                edge_lost += 1;
                edge_lost_names.push(name.clone());
            }
        }
    }

    let vertex_resolutions =
        vertices.map_or_else(Vec::new, |vertices| resolve_vertex_names(store, vertices));
    let vertices = vertices.unwrap_or(&[]);
    let (mut vertex_resolved, mut vertex_ambiguous, mut vertex_lost, mut vertex_rebound) =
        (0usize, 0usize, 0usize, 0usize);
    let mut vertex_lost_names = Vec::new();
    let mut vertex_ambiguous_names = Vec::new();
    for resolution in &vertex_resolutions {
        match resolution {
            NameResolution::Resolved {
                name, rebuild_id, ..
            } => {
                vertex_resolved += 1;
                let Some(vertex) = vertices.iter().find(|v| v.rebuild_id == *rebuild_id) else {
                    continue;
                };
                let Some(anchor) = store.vertex_anchors.get_mut(name) else {
                    continue;
                };
                let changed = anchor.position_m != vertex.position_m
                    || anchor.adjacent_edges != vertex.adjacent_edges
                    || anchor.adjacent_faces != vertex.adjacent_faces
                    || anchor.feature_id != vertex.feature_id;
                if changed {
                    anchor.position_m = vertex.position_m;
                    anchor.adjacent_edges = vertex.adjacent_edges;
                    anchor.adjacent_faces = vertex.adjacent_faces;
                    anchor.feature_id = vertex.feature_id.clone();
                    anchor.generation = anchor.generation.saturating_add(1);
                    vertex_rebound += 1;
                }
            }
            NameResolution::Ambiguous { name, .. } => {
                vertex_ambiguous += 1;
                vertex_ambiguous_names.push(name.clone());
            }
            NameResolution::Lost { name, .. } => {
                vertex_lost += 1;
                vertex_lost_names.push(name.clone());
            }
        }
    }

    RebuildNamingReport {
        resolutions,
        resolved,
        ambiguous,
        lost,
        rebound,
        lost_names,
        ambiguous_names,
        edge_resolutions,
        edge_resolved,
        edge_ambiguous,
        edge_lost,
        edge_rebound,
        edge_lost_names,
        edge_ambiguous_names,
        vertex_resolutions,
        vertex_resolved,
        vertex_ambiguous,
        vertex_lost,
        vertex_rebound,
        vertex_lost_names,
        vertex_ambiguous_names,
    }
}

/// Feature-lineage persistent naming key combining originating feature ID,
/// creation role tag (e.g. `"bore_wall"`, `"end_cap"`), and optional instance
/// ordinal so symmetric twin features created by distinct ops never collide.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
pub struct LineageKey {
    pub origin_feature_id: String,
    pub role_tag: String,
    pub ordinal: usize,
}

impl LineageKey {
    pub fn canonical_id(&self) -> String {
        format!("{}:{}:{}", self.origin_feature_id, self.role_tag, self.ordinal)
    }
}

/// Generates a valid AutoCAD R12 ASCII DXF flat-pattern drawing for a bent
/// sheet-metal part using K-factor bend allowance:
///   `BA = (pi / 180) * bend_angle_deg * (inside_radius_m + k_factor * thickness_m)`.
///
/// Writes outer cut profile onto layer `CUT_OUTER` and neutral bend centerlines
/// onto layer `BEND_LINE`.
pub fn export_sheet_metal_flat_dxf(
    flange_lengths_m: &[f64],
    bend_angles_deg: &[f64],
    width_m: f64,
    thickness_m: f64,
    inside_radius_m: f64,
    k_factor: f64,
) -> Result<(String, f64), &'static str> {
    if flange_lengths_m.len() < 2
        || bend_angles_deg.len() + 1 != flange_lengths_m.len()
        || !(width_m.is_finite()
            && width_m > 0.0
            && thickness_m.is_finite()
            && thickness_m > 0.0
            && inside_radius_m.is_finite()
            && inside_radius_m >= 0.0
            && k_factor.is_finite()
            && (0.0..=1.0).contains(&k_factor))
    {
        return Err("invalid sheet-metal flat-pattern parameters");
    }
    let mut x = 0.0_f64;
    let mut bend_xs = Vec::with_capacity(bend_angles_deg.len());
    for (i, &fl) in flange_lengths_m.iter().enumerate() {
        if !fl.is_finite() || fl <= 0.0 {
            return Err("flange lengths must be finite and positive");
        }
        x += fl;
        if let Some(&ang_deg) = bend_angles_deg.get(i) {
            if !ang_deg.is_finite() || ang_deg <= 0.0 || ang_deg >= 180.0 {
                return Err("bend angles must be strictly in (0, 180) degrees");
            }
            let ba = ang_deg.to_radians() * (inside_radius_m + k_factor * thickness_m);
            bend_xs.push(x + 0.5 * ba);
            x += ba;
        }
    }
    let total_len = x;
    let mut dxf = String::from("0\nSECTION\n2\nENTITIES\n");
    let add_line = |buf: &mut String, layer: &str, x0: f64, y0: f64, x1: f64, y1: f64| {
        buf.push_str(&format!(
            "0\nLINE\n8\n{layer}\n10\n{x0:.6}\n20\n{y0:.6}\n11\n{x1:.6}\n21\n{y1:.6}\n"
        ));
    };
    add_line(&mut dxf, "CUT_OUTER", 0.0, 0.0, total_len, 0.0);
    add_line(&mut dxf, "CUT_OUTER", total_len, 0.0, total_len, width_m);
    add_line(&mut dxf, "CUT_OUTER", total_len, width_m, 0.0, width_m);
    add_line(&mut dxf, "CUT_OUTER", 0.0, width_m, 0.0, 0.0);
    for bx in bend_xs {
        add_line(&mut dxf, "BEND_LINE", bx, 0.0, bx, width_m);
    }
    dxf.push_str("0\nENDSEC\n0\nEOF\n");
    Ok((dxf, total_len))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::document::{EdgeAnchor, TopologicalNameStore};

    fn face(id: &str, area: f64, centroid: [f64; 3]) -> TopologyFace {
        TopologyFace {
            rebuild_id: id.into(),
            known_name: None,
            area_m2: area,
            centroid_m: centroid,
            normal: [0.0, 0.0, 1.0],
            adjacent_faces: 4,
            feature_id: Some("feature-0001".into()),
        }
    }

    fn store_with_top_face() -> TopologicalNameStore {
        let mut store = TopologicalNameStore::default();
        let top = face("Face1", 1.0, [0.0, 0.0, 0.5]);
        store.anchor_face("top", &top).unwrap();
        store
    }

    fn edge(id: &str, length: f64, midpoint: [f64; 3]) -> TopologyEdge {
        TopologyEdge {
            rebuild_id: id.into(),
            curve_type: "line".into(),
            length_m: length,
            midpoint_m: midpoint,
            tangent: [1.0, 0.0, 0.0],
            adjacent_faces: 2,
            feature_id: Some("feature-0001".into()),
        }
    }

    fn vertex(id: &str, position: [f64; 3]) -> TopologyVertex {
        TopologyVertex {
            rebuild_id: id.into(),
            position_m: position,
            adjacent_edges: 3,
            adjacent_faces: 3,
            feature_id: Some("feature-0001".into()),
        }
    }

    fn store_with_edge_and_vertex() -> TopologicalNameStore {
        let mut store = TopologicalNameStore::default();
        store
            .anchor_edge("bottom_edge", &edge("Edge1", 2.0, [1.0, 0.0, 0.0]))
            .unwrap();
        store
            .anchor_vertex("corner", &vertex("Vertex1", [0.0, 0.0, 0.0]))
            .unwrap();
        store
    }

    #[test]
    fn names_resolve_by_geometry_not_by_rebuild_id() {
        let mut store = store_with_top_face();
        let moved_id = face("FaceZZ", 1.0, [0.0, 0.0, 0.5]);
        let report = rebind_names_after_rebuild(&mut store, &[moved_id]);
        assert!(report.all_resolved());
        assert_eq!(
            (
                report.resolved,
                report.ambiguous,
                report.lost,
                report.rebound
            ),
            (1, 0, 0, 0)
        );
        assert_eq!(report.rebuild_id_for("top"), Some("FaceZZ"));
        assert!(matches!(
            report.outcome_for("top"),
            Some(NameResolution::Resolved { rebuild_id, .. }) if rebuild_id == "FaceZZ"
        ));
    }

    #[test]
    fn small_geometry_edits_resolve_and_refresh_the_anchor() {
        let mut store = store_with_top_face();
        let edited = face("Face9", 1.02, [0.0005, -0.0004, 0.5002]);
        let report = rebind_names_after_rebuild(&mut store, &[edited]);
        assert_eq!((report.resolved, report.rebound), (1, 1));
        assert_eq!(report.rebuild_id_for("top"), Some("Face9"));
        let anchor = store.anchors.get("top").unwrap();
        assert_eq!(anchor.area_m2, 1.02);
        assert_eq!(anchor.centroid_m, [0.0005, -0.0004, 0.5002]);
        assert_eq!(anchor.generation, 1);
    }

    #[test]
    fn a_deleted_or_moved_face_is_lost_not_rebound_to_another_face() {
        let mut store = store_with_top_face();
        let other = TopologyFace {
            rebuild_id: "Face2".into(),
            known_name: None,
            area_m2: 2.0,
            centroid_m: [1.0, 0.0, 0.0],
            normal: [1.0, 0.0, 0.0],
            adjacent_faces: 4,
            feature_id: None,
        };
        let report = rebind_names_after_rebuild(&mut store, &[other]);
        assert!(!report.all_resolved());
        assert_eq!((report.resolved, report.lost), (0, 1));
        assert_eq!(report.lost_names, vec!["top".to_string()]);
        assert!(matches!(
            report.outcome_for("top"),
            Some(NameResolution::Lost { name, .. }) if name == "top"
        ));
        assert_eq!(store.anchors.get("top").unwrap().area_m2, 1.0);
    }

    #[test]
    fn two_identical_faces_make_the_name_ambiguous() {
        let mut store = store_with_top_face();
        let a = face("FaceA", 1.0, [0.0, 0.0, 0.5]);
        let b = face("FaceB", 1.0, [0.0, 0.0, 0.5]);
        let report = rebind_names_after_rebuild(&mut store, &[a, b]);
        assert!(!report.all_resolved());
        assert_eq!((report.resolved, report.ambiguous), (0, 1));
        assert_eq!(report.ambiguous_names, vec!["top".to_string()]);
        assert_eq!(report.rebuild_id_for("top"), None);
        match report.outcome_for("top") {
            Some(NameResolution::Ambiguous { candidates, .. }) => assert_eq!(candidates.len(), 2),
            other => panic!("expected ambiguous, got {other:?}"),
        }
    }

    #[test]
    fn a_later_matching_rebuild_resolves_a_previously_lost_name() {
        let mut store = store_with_top_face();
        let other = TopologyFace {
            rebuild_id: "Face2".into(),
            known_name: None,
            area_m2: 2.0,
            centroid_m: [1.0, 0.0, 0.0],
            normal: [1.0, 0.0, 0.0],
            adjacent_faces: 4,
            feature_id: None,
        };
        assert_eq!(rebind_names_after_rebuild(&mut store, &[other]).lost, 1);
        let restored = face("Face77", 1.0, [0.0, 0.0, 0.5]);
        let second = rebind_names_after_rebuild(&mut store, &[restored]);
        assert!(second.all_resolved());
        assert_eq!(second.rebuild_id_for("top"), Some("Face77"));
    }

    #[test]
    fn edge_and_vertex_names_resolve_by_geometry_with_generation_bumps() {
        let mut store = store_with_edge_and_vertex();
        let moved_edge = edge("EdgeX", 2.0, [1.0, 0.0, 0.0]);
        let moved_vertex = vertex("VertexY", [0.0, 0.0, 0.0]);
        let report = rebind_topology_after_rebuild(&mut store, &[], &[moved_edge], &[moved_vertex]);
        assert!(report.all_resolved());
        assert_eq!(
            (report.edge_resolved, report.edge_lost, report.edge_rebound),
            (1, 0, 0)
        );
        assert_eq!(report.edge_rebuild_id_for("bottom_edge"), Some("EdgeX"));
        assert_eq!(store.edge_anchors["bottom_edge"].generation, 0);
        assert_eq!(
            (
                report.vertex_resolved,
                report.vertex_lost,
                report.vertex_rebound
            ),
            (1, 0, 0)
        );
        assert_eq!(report.vertex_rebuild_id_for("corner"), Some("VertexY"));

        // A small edit within tolerance refreshes the anchor and bumps generation.
        let edited = edge("EdgeZ", 2.01, [1.0001, 0.0, 0.0]);
        let report = rebind_topology_after_rebuild(&mut store, &[], &[edited], &[]);
        assert_eq!((report.edge_resolved, report.edge_rebound), (1, 1));
        assert_eq!(report.edge_rebuild_id_for("bottom_edge"), Some("EdgeZ"));
        assert_eq!(store.edge_anchors["bottom_edge"].generation, 1);
        assert_eq!(store.edge_anchors["bottom_edge"].length_m, 2.01);
    }

    #[test]
    fn an_edge_parameter_change_past_tolerance_is_lost_not_rebound() {
        let mut store = store_with_edge_and_vertex();
        // Length changed 20% (well past the 5% tolerance) while the midpoint
        // stays put: the edge must be lost, not rebound to a different edge.
        let longer = edge("EdgeL", 2.4, [1.0, 0.0, 0.0]);
        let report = rebind_topology_after_rebuild(&mut store, &[], &[longer], &[]);
        assert!(!report.all_resolved());
        assert_eq!((report.edge_resolved, report.edge_lost), (0, 1));
        assert_eq!(report.edge_lost_names, vec!["bottom_edge".to_string()]);
        assert!(matches!(
            report.edge_outcome_for("bottom_edge"),
            Some(NameResolution::Lost { name, .. }) if name == "bottom_edge"
        ));
        // The anchor is kept unchanged so a later matching rebuild can resolve it.
        assert_eq!(store.edge_anchors["bottom_edge"].length_m, 2.0);
        assert_eq!(store.edge_anchors["bottom_edge"].generation, 0);

        // Curve type mismatch also loses the edge.
        let mut curved = edge("EdgeC", 2.0, [1.0, 0.0, 0.0]);
        curved.curve_type = "circle".into();
        let report = rebind_topology_after_rebuild(&mut store, &[], &[curved], &[]);
        assert_eq!(report.edge_lost, 1);
    }

    #[test]
    fn a_moved_or_deleted_vertex_is_lost() {
        let mut store = store_with_edge_and_vertex();
        let far = vertex("VertexF", [0.5, 0.0, 0.0]);
        let report = rebind_topology_after_rebuild(&mut store, &[], &[], &[far]);
        assert_eq!((report.vertex_resolved, report.vertex_lost), (0, 1));
        assert_eq!(report.vertex_lost_names, vec!["corner".to_string()]);
        assert_eq!(store.vertex_anchors["corner"].position_m, [0.0, 0.0, 0.0]);
    }

    #[test]
    fn duplicate_edges_make_the_edge_name_ambiguous() {
        let mut store = store_with_edge_and_vertex();
        let a = edge("EdgeA", 2.0, [1.0, 0.0, 0.0]);
        let b = edge("EdgeB", 2.0, [1.0, 0.0, 0.0]);
        let report = rebind_topology_after_rebuild(&mut store, &[], &[a, b], &[]);
        assert!(!report.all_resolved());
        assert_eq!((report.edge_resolved, report.edge_ambiguous), (0, 1));
        assert_eq!(report.edge_ambiguous_names, vec!["bottom_edge".to_string()]);
        match report.edge_outcome_for("bottom_edge") {
            Some(NameResolution::Ambiguous { candidates, .. }) => assert_eq!(candidates.len(), 2),
            other => panic!("expected ambiguous, got {other:?}"),
        }
    }

    #[test]
    fn names_are_unique_across_faces_edges_and_vertices() {
        let mut store = store_with_top_face();
        let err = store
            .anchor_edge("top", &edge("Edge1", 2.0, [1.0, 0.0, 0.0]))
            .unwrap_err();
        let msg = format!("{err}");
        assert!(msg.contains("top"), "{msg}");
        let err = store
            .anchor_vertex("top", &vertex("Vertex1", [0.0, 0.0, 0.0]))
            .unwrap_err();
        let msg = format!("{err}");
        assert!(msg.contains("top"), "{msg}");
        store
            .anchor_edge("edge_a", &edge("Edge1", 2.0, [1.0, 0.0, 0.0]))
            .unwrap();
        let err = store
            .anchor_vertex("edge_a", &vertex("Vertex1", [0.0, 0.0, 0.0]))
            .unwrap_err();
        assert!(format!("{err}").contains("edge_a"));
        let err = store
            .anchor_face("edge_a", &face("Face1", 1.0, [0.0, 0.0, 0.5]))
            .unwrap_err();
        assert!(format!("{err}").contains("edge_a"));
    }

    #[test]
    fn malformed_edge_and_vertex_anchors_are_refused_by_name() {
        let mut store = TopologicalNameStore::default();
        let mut bad_edge = edge("Edge1", 2.0, [1.0, 0.0, 0.0]);
        bad_edge.length_m = 0.0;
        let err = store.anchor_edge("e", &bad_edge).unwrap_err();
        assert!(format!("{err}").contains("length_m"));
        let mut bad_edge = edge("Edge1", 2.0, [1.0, 0.0, 0.0]);
        bad_edge.tangent = [f64::NAN, 0.0, 0.0];
        let err = store.anchor_edge("e", &bad_edge).unwrap_err();
        assert!(format!("{err}").contains("tangent"));
        let mut bad_vertex = vertex("Vertex1", [0.0, 0.0, 0.0]);
        bad_vertex.position_m = [f64::INFINITY, 0.0, 0.0];
        let err = store.anchor_vertex("v", &bad_vertex).unwrap_err();
        assert!(format!("{err}").contains("position_m"));
        assert!(store.anchors.is_empty());
        assert!(store.edge_anchors.is_empty());
        assert!(store.vertex_anchors.is_empty());
    }

    #[test]
    fn bijection_violation_rebinds_neither_name_and_keeps_anchors() {
        let mut store = store_with_top_face();
        let top = face("Face1", 1.0, [0.0, 0.0, 0.5]);
        store.anchor_face("pressure", &top).unwrap();
        // Slightly edited geometry: a (wrong) resolution would refresh both
        // anchors and bump generations; bijection refusal must not.
        let edited = face("Face9", 1.02, [0.0005, 0.0, 0.5]);
        let report = rebind_names_after_rebuild(&mut store, &[edited]);
        assert!(!report.all_resolved());
        assert_eq!((report.resolved, report.ambiguous, report.rebound), (0, 2, 0));
        assert_eq!(report.ambiguous_names, vec!["pressure".to_string(), "top".to_string()]);
        for name in ["top", "pressure"] {
            let anchor = store.anchors.get(name).unwrap();
            assert_eq!(anchor.area_m2, 1.0);
            assert_eq!(anchor.generation, 0);
        }
    }

    fn store_with_legacy_inward_normal_anchor() -> TopologicalNameStore {
        // Pre-C3-fix anchor: a reversed face stored with its inward normal.
        let mut store = TopologicalNameStore::default();
        let mut stored = face("Face1", 1.0, [0.0, 0.0, 0.5]);
        stored.normal = [0.0, 0.0, -1.0];
        store.anchor_face("top", &stored).unwrap();
        store
    }

    #[test]
    fn legacy_opposite_normal_anchor_resolves_and_refreshes() {
        let mut store = store_with_legacy_inward_normal_anchor();
        // Post-fix rebuild: same face, corrected outward normal.
        let rebuilt = face("Face9", 1.0, [0.0, 0.0, 0.5]);
        let report = rebind_names_after_rebuild(&mut store, &[rebuilt]);
        assert!(report.all_resolved(), "{report:?}");
        assert_eq!((report.resolved, report.rebound), (1, 1));
        assert_eq!(report.rebuild_id_for("top"), Some("Face9"));
        // The refresh self-heals the stored normal and bumps generation.
        let anchor = store.anchors.get("top").unwrap();
        assert_eq!(anchor.normal, [0.0, 0.0, 1.0]);
        assert_eq!(anchor.generation, 1);
    }

    #[test]
    fn legacy_opposite_normal_with_moved_centroid_does_not_resolve() {
        let mut store = store_with_legacy_inward_normal_anchor();
        // Centroid moved 5e-4 m: inside the general 1e-3 m tolerance but
        // far outside the legacy near-exact 1e-6 m requirement, so the
        // opposite normal must not resolve through the migration path.
        let rebuilt = face("Face9", 1.0, [0.0005, 0.0, 0.5]);
        let report = rebind_names_after_rebuild(&mut store, &[rebuilt]);
        assert_eq!((report.resolved, report.lost), (0, 1));
        assert_eq!(report.lost_names, vec!["top".to_string()]);
        // Anchor is left unchanged for a later matching rebuild.
        let anchor = store.anchors.get("top").unwrap();
        assert_eq!(anchor.normal, [0.0, 0.0, -1.0]);
        assert_eq!(anchor.generation, 0);
    }

    #[test]
    fn exact_normal_candidate_beats_legacy_opposite_normal_candidate() {
        let mut store = store_with_legacy_inward_normal_anchor();
        // Both candidates match area/centroid/adjacency/feature exactly;
        // one carries the stored (legacy inward) normal, the other the
        // opposite (corrected) normal. The exact-normal candidate's score
        // must win by more than the ambiguity margin, not tie as ambiguous.
        let mut exact = face("FaceExact", 1.0, [0.0, 0.0, 0.5]);
        exact.normal = [0.0, 0.0, -1.0];
        let legacy = face("FaceLegacy", 1.0, [0.0, 0.0, 0.5]);
        let report = rebind_names_after_rebuild(&mut store, &[legacy, exact]);
        assert!(report.all_resolved(), "{report:?}");
        assert_eq!((report.resolved, report.ambiguous), (1, 0));
        assert_eq!(report.rebuild_id_for("top"), Some("FaceExact"));
    }

    #[test]
    fn edge_and_vertex_anchors_save_reopen_with_generation() {
        let mut store = store_with_edge_and_vertex();
        let edited = edge("Edge9", 2.01, [1.0001, 0.0, 0.0]);
        let _ = rebind_topology_after_rebuild(&mut store, &[], &[edited], &[]);
        assert_eq!(store.edge_anchors["bottom_edge"].generation, 1);

        let json = serde_json::to_string(&store).unwrap();
        let back: TopologicalNameStore = serde_json::from_str(&json).unwrap();
        assert_eq!(back, store);
        let edge_anchor: &EdgeAnchor = &back.edge_anchors["bottom_edge"];
        assert_eq!(edge_anchor.generation, 1);
        assert_eq!(edge_anchor.curve_type, "line");
        assert_eq!(back.vertex_anchors["corner"].generation, 0);

        // Old JSON without edge/vertex anchors and without generations parses
        // with defaults, so previously saved documents keep their content.
        let legacy = r#"{"anchors":{"top":{"name":"top","area_m2":1.0,"centroid_m":[0.0,0.0,0.5],"normal":[0.0,0.0,1.0],"adjacent_faces":4}}}"#;
        let parsed: TopologicalNameStore = serde_json::from_str(legacy).unwrap();
        assert!(parsed.anchors["top"].generation == 0);
        assert!(parsed.edge_anchors.is_empty());
        assert!(parsed.vertex_anchors.is_empty());
        let reserialized = serde_json::to_string(&parsed).unwrap();
        // Omitted-when-empty maps and zero generations keep old JSON stable.
        assert!(!reserialized.contains("edge_anchors"), "{reserialized}");
        assert!(!reserialized.contains("generation"), "{reserialized}");
    }

    #[test]
    fn lineage_key_separates_symmetric_twins_and_flat_dxf_computes_exact_bend_allowance() {
        let a = LineageKey {
            origin_feature_id: "hole_left".into(),
            role_tag: "bore_wall".into(),
            ordinal: 0,
        };
        let b = LineageKey {
            origin_feature_id: "hole_right".into(),
            role_tag: "bore_wall".into(),
            ordinal: 0,
        };
        assert_ne!(a.canonical_id(), b.canonical_id());

        let (dxf, total_len) =
            export_sheet_metal_flat_dxf(&[0.05, 0.03], &[90.0], 0.04, 0.002, 0.003, 0.4).unwrap();
        let expected_ba = std::f64::consts::FRAC_PI_2 * (0.003 + 0.4 * 0.002);
        assert!((total_len - (0.08 + expected_ba)).abs() < 1e-12);
        assert!(dxf.contains("CUT_OUTER"));
        assert!(dxf.contains("BEND_LINE"));
        assert!(dxf.contains("EOF"));
    }
}
