// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics). All Rights Reserved.
// Use of this file is governed by the Project Blackbird License Agreement in LICENSE.txt
// (https://github.com/Vayu-Dynamics/Blackbird), unless a separate written license from
// Kalpajit Bepary or Vayu Dynamics governs your use.

//! Sketch profile -> `CadDocument` feature bridge (M2).
//!
//! Inserts a validated [`SketchProfile`] into a [`CadDocument`] as a
//! `CadOperation::ExtrudeWire` feature (and optionally resolves its sketch
//! plane name through a [`TopologicalNameStore`]) without duplicating the
//! wire validator or adding a second document schema. The sketch plane
//! (XY, XZ, YZ, custom or offset) travels as the operation's frame
//! snapshot; multi-loop/hole sketches and invalid plane frames fail loudly
//! through [`SketchProfile::extrude_wire_operation`].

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
///
/// The profile becomes a persistent document sketch (§8.1) and the feature
/// is linked to it by stable sketch id (§8.2/§8.6): editing that sketch
/// later marks the feature and everything downstream stale, and the next
/// recorded recompute re-derives the operation from the edited sketch
/// instead of silently keeping the copied segments. Validation happens
/// before any mutation, so a refused profile leaves `doc` untouched.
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
    // Refuse an unknown part before persisting the sketch.
    doc.part(part_id)?;
    let sketch_id = doc.upsert_sketch(profile.clone());
    let feature_id = doc.add_feature(part_id, name, op, dependencies)?;
    let part = doc
        .parts
        .iter_mut()
        .find(|p| p.id == part_id)
        .ok_or_else(|| SketchFeatureError::Document(DocumentError::UnknownPart(part_id.into())))?;
    if let Some(feature) = part.features.iter_mut().find(|f| f.id == feature_id) {
        feature.source_sketch_id = Some(sketch_id);
    }
    Ok(feature_id)
}

/// Replaces the operation of an existing sketch-extrude feature by validating
/// the updated `profile` first. Returns an error without mutating `doc` when
/// the profile or depth is invalid or the feature id is unknown.
///
/// The profile is persisted and linked (as in
/// [`add_sketch_extrude_feature`]), the edit is undoable, the feature
/// revision is bumped, and the feature plus everything downstream is
/// marked stale until the next recorded recompute — previously this
/// mutated the operation in place with no undo and no invalidation, so
/// downstream geometry kept presenting as current.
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
    let index = part
        .features
        .iter()
        .position(|f| f.id == feature_id)
        .ok_or_else(|| {
            SketchFeatureError::Document(DocumentError::UnknownFeature(feature_id.to_string()))
        })?;
    doc.push_undo();
    let sketch_id = doc.upsert_sketch(profile.clone());
    let part_mut = doc
        .parts
        .iter_mut()
        .find(|p| p.id == part_id)
        .ok_or_else(|| SketchFeatureError::Document(DocumentError::UnknownPart(part_id.into())))?;
    part_mut.features[index].op = op;
    part_mut.features[index].source_sketch_id = Some(sketch_id);
    part_mut.features[index].revision += 1;
    for feature in &mut part_mut.features[index..] {
        feature.stale = true;
        feature.last_error = None;
    }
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
    fn xz_plane_sketch_extrudes_with_xz_frame_and_round_trips_json() {
        let mut doc = CadDocument::new("d2-xz");
        let part_id = doc.add_part("Part");
        let mut profile = rect_profile(0.1, 0.05);
        profile.plane = SketchPlane::xz();
        let fid = add_sketch_extrude_feature(
            &mut doc,
            &part_id,
            "XZ Base",
            &profile,
            0.02,
            false,
            vec![],
        )
        .unwrap();
        let feat = doc
            .part(&part_id)
            .unwrap()
            .features
            .iter()
            .find(|f| f.id == fid)
            .unwrap();
        match &feat.op {
            CadOperation::ExtrudeWire { frame, .. } => {
                assert_eq!(*frame, crate::plane_frame::PlaneFrame::xz());
            }
            other => panic!("unexpected operation {other:?}"),
        }
        // The frame survives save/reopen and is covered by the document
        // hash (hash is over the serialized document).
        let saved = doc.save_json().unwrap();
        assert!(saved.contains("\"frame\""), "{saved}");
        let reloaded = CadDocument::load_json(&saved).unwrap();
        assert_eq!(reloaded.document_hash(), doc.document_hash());
        match &reloaded.part(&part_id).unwrap().features[0].op {
            CadOperation::ExtrudeWire { frame, .. } => {
                assert_eq!(*frame, crate::plane_frame::PlaneFrame::xz());
            }
            other => panic!("unexpected operation {other:?}"),
        }
    }

    #[test]
    fn invalid_plane_frame_sketch_is_refused_without_mutating_the_document() {
        let mut doc = CadDocument::new("d2-refuse");
        let part_id = doc.add_part("Part");
        let mut profile = rect_profile(0.1, 0.05);
        // Hand-built invalid frame (non-unit x_axis) bypassing the
        // SketchPlane constructors, as a corrupt saved sketch could.
        profile.plane = SketchPlane {
            kind: "custom".to_string(),
            origin_m: [0.0, 0.0, 0.0],
            x_axis: [2.0, 0.0, 0.0],
            y_axis: [0.0, 1.0, 0.0],
            face_ref: None,
        };
        let err =
            add_sketch_extrude_feature(&mut doc, &part_id, "Bad", &profile, 0.02, false, vec![])
                .unwrap_err();
        assert!(err.to_string().contains("x_axis"), "{err}");
        assert!(doc.part(&part_id).unwrap().features.is_empty());
        assert!(doc.sketches.is_empty());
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

    #[test]
    fn sketch_edit_marks_linked_feature_and_downstream_stale_then_rederives() {
        use crate::document::{CadOperation, FeatureState};
        let mut doc = CadDocument::new("m2-link");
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
        // The sketch is persistent with a stable id, and the feature
        // links to it; both survive save/reopen.
        assert_eq!(doc.sketches.len(), 1);
        let sketch_id = doc.sketches[0].id.clone();
        assert!(!sketch_id.is_empty());
        assert_eq!(
            doc.part(&part_id).unwrap().features[0]
                .source_sketch_id
                .as_deref(),
            Some(sketch_id.as_str())
        );
        let downstream = doc
            .add_feature(
                &part_id,
                "Pattern",
                CadOperation::LinearPattern {
                    count: 2,
                    spacing_x_m: 0.3,
                },
                vec![fid.clone()],
            )
            .unwrap();
        let mut doc = CadDocument::load_json(&doc.save_json().unwrap()).unwrap();
        assert_eq!(doc.sketches[0].id, sketch_id);

        // Editing the persistent sketch (same id, wider rectangle)
        // invalidates the linked feature and everything downstream.
        let mut edited = rect_profile(0.2, 0.05);
        edited.id = sketch_id.clone();
        assert_eq!(doc.upsert_sketch(edited), sketch_id);
        assert_eq!(
            doc.feature_state(&part_id, &fid).unwrap(),
            FeatureState::Stale
        );
        assert_eq!(
            doc.feature_state(&part_id, &downstream).unwrap(),
            FeatureState::Stale
        );

        // Sync re-derives the operation from the edited sketch,
        // preserving depth; a second sync is a no-op.
        let changed = doc.sync_linked_sketch_features(&part_id).unwrap();
        assert_eq!(changed, vec![fid.clone()]);
        let feat = &doc.part(&part_id).unwrap().features[0];
        assert!(matches!(
            &feat.op,
            CadOperation::ExtrudeWire { segments, depth_m, .. }
                if (*depth_m - 0.02).abs() < 1e-12
                    && segments.iter().any(|s| matches!(s, crate::document::WireSegment::Line { end, .. } if (end[0] - 0.2).abs() < 1e-12))
        ));
        assert!(doc
            .sync_linked_sketch_features(&part_id)
            .unwrap()
            .is_empty());
    }

    #[test]
    fn broken_or_missing_source_sketch_preserves_last_valid_operation() {
        use crate::document::FeatureState;
        let mut doc = CadDocument::new("m2-broken");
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
        let sketch_id = doc.sketches[0].id.clone();
        let valid_op = doc.part(&part_id).unwrap().features[0].op.clone();

        // Break the sketch: drop one line so the profile is open.
        let mut broken = rect_profile(0.1, 0.05);
        broken.id = sketch_id.clone();
        broken.lines.pop();
        doc.upsert_sketch(broken);
        let err = doc.sync_linked_sketch_features(&part_id).unwrap_err();
        assert!(
            err.to_string().contains("last valid operation preserved"),
            "{err}"
        );
        assert_eq!(doc.part(&part_id).unwrap().features[0].op, valid_op);
        assert_eq!(
            doc.feature_state(&part_id, &fid).unwrap(),
            FeatureState::Failed
        );

        // Recorded recompute reports the same failure instead of
        // evaluating the stale copied segments as if current.
        let outcome = doc.recompute_recorded(&part_id).unwrap();
        assert_eq!(outcome.failure.unwrap().feature_id, fid);
        assert_eq!(doc.part(&part_id).unwrap().features[0].op, valid_op);

        // A deleted source sketch is a named refusal, op still preserved.
        doc.sketches.clear();
        let err = doc.sync_linked_sketch_features(&part_id).unwrap_err();
        assert!(
            matches!(err, DocumentError::SourceSketchMissing { .. }),
            "{err}"
        );
        assert_eq!(doc.part(&part_id).unwrap().features[0].op, valid_op);
    }
}
