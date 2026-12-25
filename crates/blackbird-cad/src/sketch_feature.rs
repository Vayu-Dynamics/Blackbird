//! Sketch profile -> `CadDocument` feature bridge (M2).
//!
//! Inserts a validated [`SketchProfile`] into a [`CadDocument`] as a
//! `CadOperation::ExtrudeWire` feature (and optionally resolves its sketch
//! plane name through a [`TopologicalNameStore`]) without duplicating the
//! wire validator or adding a second document schema. Multi-loop/hole and
//! non-XY sketches fail loudly through [`SketchProfile::extrude_wire_operation`].

use crate::document::{CadDocument, CadOperation, DocumentError};
use crate::sketch_advanced::{AdvSketchError, SketchProfile};

/// Error adding a sketch profile as a document feature.
#[derive(Debug, thiserror::Error)]
pub enum SketchFeatureError {
    #[error("{0}")]
    Sketch(#[from] AdvSketchError),
    #[error("{0}")]
    Document(#[from] DocumentError),
}

/// Validates `profile`, derives its exact `ExtrudeWire` operation, and adds it
/// to `part_id` inside `doc`. Returns the new persistent feature id.
pub fn add_sketch_extrude_feature(
    doc: &mut CadDocument,
    part_id: &str,
    name: impl Into<String>,
    profile: &SketchProfile,
    depth_m: f64,
    symmetric: bool,
    dependencies: Vec<String>,
) -> Result<String, SketchFeatureError> {
    let op: CadOperation = profile.extrude_wire_operation(depth_m, symmetric)?;
    let feature_id = doc.add_feature(part_id, name, op, dependencies)?;
    Ok(feature_id)
}

/// Replaces the operation of an existing sketch-extrude feature by validating
/// the updated `profile` first. Returns an error without mutating `doc` when
/// the profile or depth is invalid or the feature id is unknown.
pub fn update_sketch_extrude_feature(
    doc: &mut CadDocument,
    part_id: &str,
    feature_id: &str,
    profile: &SketchProfile,
    depth_m: f64,
    symmetric: bool,
) -> Result<(), SketchFeatureError> {
    let op = profile.extrude_wire_operation(depth_m, symmetric)?;
    // Validate the document/feature before mutating.
    let part = doc.part(part_id)?;
    let exists = part.features.iter().any(|f| f.id == feature_id);
    if !exists {
        return Err(SketchFeatureError::Document(DocumentError::UnknownFeature(
            feature_id.to_string(),
        )));
    }
    let part_mut = doc
        .parts
        .iter_mut()
        .find(|p| p.id == part_id)
        .ok_or_else(|| SketchFeatureError::Document(DocumentError::UnknownPart(part_id.into())))?;
    let feat = part_mut
        .features
        .iter_mut()
        .find(|f| f.id == feature_id)
        .ok_or_else(|| {
            SketchFeatureError::Document(DocumentError::UnknownFeature(feature_id.into()))
        })?;
    feat.op = op;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sketch_advanced::{AdvPoint, SketchPlane};

    fn rect_profile(w: f64, h: f64) -> SketchProfile {
        SketchProfile {
            points: vec![
                AdvPoint {
                    id: 0,
                    x: 0.0,
                    y: 0.0,
                    fixed: false,
                },
                AdvPoint {
                    id: 1,
                    x: w,
                    y: 0.0,
                    fixed: false,
                },
                AdvPoint {
                    id: 2,
                    x: w,
                    y: h,
                    fixed: false,
                },
                AdvPoint {
                    id: 3,
                    x: 0.0,
                    y: h,
                    fixed: false,
                },
            ],
            lines: vec![[0, 1], [1, 2], [2, 3], [3, 0]],
            ..Default::default()
        }
    }

    #[test]
    fn valid_sketch_adds_an_extrude_wire_feature_and_round_trips_json() {
        let mut doc = CadDocument::new("m2-sketch");
        let part_id = doc.add_part("Bracket");
        let fid = add_sketch_extrude_feature(
            &mut doc,
            &part_id,
            "Base Sketch",
            &rect_profile(0.1, 0.05),
            0.02,
            false,
            vec![],
        )
        .unwrap();
        let saved = doc.save_json().unwrap();
        let reloaded = CadDocument::load_json(&saved).unwrap();
        let feat = reloaded
            .part(&part_id)
            .unwrap()
            .features
            .iter()
            .find(|f| f.id == fid)
            .unwrap();
        assert_eq!(feat.op.kind_name(), "extrude_wire");
        assert!(
            matches!(feat.op, CadOperation::ExtrudeWire { ref segments, depth_m, .. } if segments.len() == 4 && (depth_m - 0.02).abs() < 1e-12)
        );
    }

    #[test]
    fn non_xy_plane_sketch_is_refused_without_mutating_the_document() {
        let mut doc = CadDocument::new("m2-refuse");
        let part_id = doc.add_part("Part");
        let mut profile = rect_profile(0.1, 0.05);
        profile.plane = SketchPlane::xz();
        let err =
            add_sketch_extrude_feature(&mut doc, &part_id, "Bad", &profile, 0.02, false, vec![])
                .unwrap_err();
        assert!(err.to_string().to_lowercase().contains("xy"));
        assert!(doc.part(&part_id).unwrap().features.is_empty());
    }

    #[test]
    fn update_replaces_sketch_geometry_and_refuses_unknown_feature() {
        let mut doc = CadDocument::new("m2-update");
        let part_id = doc.add_part("Part");
        let fid = add_sketch_extrude_feature(
            &mut doc,
            &part_id,
            "Base",
            &rect_profile(0.1, 0.05),
            0.02,
            false,
            vec![],
        )
        .unwrap();
        update_sketch_extrude_feature(
            &mut doc,
            &part_id,
            &fid,
            &rect_profile(0.2, 0.1),
            0.03,
            true,
        )
        .unwrap();
        let feat = &doc.part(&part_id).unwrap().features[0];
        assert!(
            matches!(feat.op, CadOperation::ExtrudeWire { depth_m, symmetric: true, .. } if (depth_m - 0.03).abs() < 1e-12)
        );
        assert!(update_sketch_extrude_feature(
            &mut doc,
            &part_id,
            "feat-9999",
            &rect_profile(0.1, 0.05),
            0.02,
            false
        )
        .is_err());
    }
}
