//! Persistent topological naming across exact-kernel rebuilds (M2).
//!
//! Stored names are resolved against the fresh faces by geometry (area,
//! centroid, normal, adjacency, feature) and resolved anchors are refreshed.
//! A name is never bound by list position; lost/ambiguous anchors stay
//! unchanged and are reported.

use serde::{Deserialize, Serialize};

use crate::document::{
    resolve_topological_names, NameResolution, TopologicalNameStore, TopologyFace,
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
}

impl RebuildNamingReport {
    pub fn all_resolved(&self) -> bool {
        self.ambiguous == 0 && self.lost == 0
    }

    pub fn rebuild_id_for(&self, name: &str) -> Option<&str> {
        self.resolutions.iter().find_map(|resolution| match resolution {
            NameResolution::Resolved { name: n, rebuild_id, .. } if n == name => {
                Some(rebuild_id.as_str())
            }
            _ => None,
        })
    }

    pub fn outcome_for(&self, name: &str) -> Option<&NameResolution> {
        self.resolutions.iter().find(|resolution| match resolution {
            NameResolution::Resolved { name: n, .. }
            | NameResolution::Ambiguous { name: n, .. }
            | NameResolution::Lost { name: n, .. } => n == name,
        })
    }
}

/// Resolves every name in `store` against a rebuild's faces and refreshes the
/// anchors of resolved names to the matched geometry. Lost and ambiguous
/// anchors are kept so a later matching rebuild can resolve them again.
pub fn rebind_names_after_rebuild(
    store: &mut TopologicalNameStore,
    faces: &[TopologyFace],
) -> RebuildNamingReport {
    let resolutions = resolve_topological_names(store, faces);
    let (mut resolved, mut ambiguous, mut lost, mut rebound) = (0usize, 0usize, 0usize, 0usize);
    let mut lost_names = Vec::new();
    let mut ambiguous_names = Vec::new();

    for resolution in &resolutions {
        match resolution {
            NameResolution::Resolved { name, rebuild_id, .. } => {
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

    RebuildNamingReport {
        resolutions,
        resolved,
        ambiguous,
        lost,
        rebound,
        lost_names,
        ambiguous_names,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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

    #[test]
    fn names_resolve_by_geometry_not_by_rebuild_id() {
        let mut store = store_with_top_face();
        let moved_id = face("FaceZZ", 1.0, [0.0, 0.0, 0.5]);
        let report = rebind_names_after_rebuild(&mut store, &[moved_id]);
        assert!(report.all_resolved());
        assert_eq!((report.resolved, report.ambiguous, report.lost, report.rebound), (1, 0, 0, 0));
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
}