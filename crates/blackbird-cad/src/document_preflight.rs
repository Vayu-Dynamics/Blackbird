// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Headless document preflight (slice 09 §5.2, packet PR-23 step 1):
//! the checks that are a pure function of a saved [`CadDocument`],
//! shared by CLI today and the UI panel when it switches over.
//! Checks that need panel state, a live kernel, or a mesh are named
//! `not_checked` diagnostics — never silently dropped, never passed.
//! Behaviour never keys off the document name.

use serde::Serialize;

use crate::document::CadDocument;

/// One preflight issue. `severity` is `blocker`, `warning`, or
/// `not_checked`.
#[derive(Debug, Clone, Serialize, PartialEq)]
pub struct DocumentPreflightIssue {
    pub code: String,
    pub severity: String,
    pub message: String,
    pub path: Option<String>,
}

impl DocumentPreflightIssue {
    fn blocker(code: &str, message: impl Into<String>, path: &str) -> Self {
        Self {
            code: code.into(),
            severity: "blocker".into(),
            message: message.into(),
            path: Some(path.into()),
        }
    }
    fn not_checked(code: &str, message: impl Into<String>) -> Self {
        Self {
            code: code.into(),
            severity: "not_checked".into(),
            message: message.into(),
            path: None,
        }
    }
}

/// Structured preflight verdict. `ok` iff no blockers; `not_checked`
/// items do not pass or fail the document, they state their limit.
#[derive(Debug, Clone, Serialize, PartialEq)]
pub struct DocumentPreflightReport {
    pub ok: bool,
    pub blockers: Vec<DocumentPreflightIssue>,
    pub warnings: Vec<DocumentPreflightIssue>,
    pub not_checked: Vec<DocumentPreflightIssue>,
}

/// Run every document-only structural preflight check.
///
/// Blockers: no parts, no engineering model, missing material, missing
/// mesh settings, missing structural setup, no fixed faces, no load
/// (neither force face nor face loads), and any fixed/load face name
/// with no persistent topological anchor in the document.
pub fn document_preflight(doc: &CadDocument) -> DocumentPreflightReport {
    let mut blockers = Vec::new();
    let warnings = Vec::new();
    let mut not_checked = vec![
        DocumentPreflightIssue::not_checked(
            "kernel_recompute_not_checked",
            "exact-kernel recompute and topology rebind need a live kernel; not run headlessly",
        ),
        DocumentPreflightIssue::not_checked(
            "mesh_quality_not_checked",
            "no mesh exists in the document; mesh quality is checked by `mesh quality` on a .msh file",
        ),
        DocumentPreflightIssue::not_checked(
            "material_record_not_checked",
            "material name presence is checked; the material record itself is resolved at solve time",
        ),
    ];

    if doc.parts.is_empty() {
        blockers.push(DocumentPreflightIssue::blocker(
            "document_no_parts",
            "document has no parts to analyse",
            "parts",
        ));
    }
    let Some(engineering) = &doc.engineering else {
        blockers.push(DocumentPreflightIssue::blocker(
            "engineering_missing",
            "document carries no engineering model (material/mesh/structural setup)",
            "engineering",
        ));
        return finish(blockers, warnings, not_checked);
    };
    if engineering
        .material
        .as_deref()
        .is_none_or(|m| m.trim().is_empty())
    {
        blockers.push(DocumentPreflightIssue::blocker(
            "material_missing",
            "no material selected in the engineering model",
            "engineering.material",
        ));
    }
    if engineering.mesh.is_none() {
        blockers.push(DocumentPreflightIssue::blocker(
            "mesh_settings_missing",
            "no mesh settings in the engineering model",
            "engineering.mesh",
        ));
    }
    let Some(structural) = &engineering.structural else {
        blockers.push(DocumentPreflightIssue::blocker(
            "structural_setup_missing",
            "no structural setup (supports/loads) in the engineering model",
            "engineering.structural",
        ));
        return finish(blockers, warnings, not_checked);
    };
    if structural.fixed_face_names.is_empty() {
        blockers.push(DocumentPreflightIssue::blocker(
            "support_missing",
            "no fixed faces: the model is unconstrained",
            "engineering.structural.fixed_face_names",
        ));
    }
    if structural.force_face_name.is_none() && structural.face_loads.is_empty() {
        blockers.push(DocumentPreflightIssue::blocker(
            "load_missing",
            "no load: neither a force face nor any face load is set",
            "engineering.structural",
        ));
    }
    // Every referenced face must resolve to a persistent anchor stored
    // in the document; a dangling name would bind to nothing (or the
    // wrong face) at mesh time.
    let anchors = &doc.topological_names.anchors;
    let mut referenced: Vec<(&str, &str)> = structural
        .fixed_face_names
        .iter()
        .map(|n| (n.as_str(), "engineering.structural.fixed_face_names"))
        .collect();
    if let Some(force) = &structural.force_face_name {
        referenced.push((force.as_str(), "engineering.structural.force_face_name"));
    }
    for load in &structural.face_loads {
        referenced.push((load.face_name.as_str(), "engineering.structural.face_loads"));
    }
    for (name, path) in referenced {
        if !anchors.contains_key(name) {
            blockers.push(DocumentPreflightIssue::blocker(
                "face_name_unresolved",
                format!("face name '{name}' has no persistent topological anchor in the document"),
                path,
            ));
        }
    }
    if doc.topological_names.anchors.is_empty() {
        not_checked.push(DocumentPreflightIssue::not_checked(
            "topology_names_empty",
            "document stores no topological face anchors; face binding cannot be verified",
        ));
    }
    finish(blockers, warnings, not_checked)
}

fn finish(
    blockers: Vec<DocumentPreflightIssue>,
    warnings: Vec<DocumentPreflightIssue>,
    not_checked: Vec<DocumentPreflightIssue>,
) -> DocumentPreflightReport {
    DocumentPreflightReport {
        ok: blockers.is_empty(),
        blockers,
        warnings,
        not_checked,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::document::TopologyFace;
    use crate::document_kernel::{EngineeringModel, MeshSettings, StructuralSetup};

    fn doc_with(engineering: Option<EngineeringModel>) -> CadDocument {
        let mut doc = CadDocument::new("fixture");
        doc.add_part("body");
        doc.engineering = engineering;
        doc
    }

    fn full_engineering() -> EngineeringModel {
        EngineeringModel {
            schema_version: crate::document_kernel::ENGINEERING_SCHEMA_VERSION.into(),
            material: Some("Al 7075-T6".into()),
            mesh: Some(MeshSettings {
                global_size_m: 0.005,
                min_size_m: None,
                max_size_m: None,
                element_family: "tet4".into(),
                growth_rate: None,
                curvature_refinement: false,
                local_refinements: vec![],
                max_elements: None,
                max_nodes: None,
                element_order: 1,
            }),
            structural: Some(StructuralSetup {
                fixed_face_names: vec!["bottom".into()],
                force_face_name: Some("tip".into()),
                force_direction: [0.0, 0.0, -1.0],
                force_magnitude_n: 100.0,
                face_loads: vec![],
            }),
            last_analysis: None,
        }
    }

    fn anchor(doc: &mut CadDocument, name: &str) {
        doc.topological_names
            .anchor_face(
                name,
                &TopologyFace {
                    rebuild_id: "F1".into(),
                    known_name: None,
                    area_m2: 0.01,
                    centroid_m: [0.0, 0.0, 0.0],
                    normal: [0.0, 0.0, 1.0],
                    adjacent_faces: 4,
                    feature_id: None,
                },
            )
            .unwrap();
    }

    #[test]
    fn missing_engineering_blocks_by_name() {
        let report = document_preflight(&doc_with(None));
        assert!(!report.ok);
        assert_eq!(report.blockers[0].code, "engineering_missing");
        assert!(!report.not_checked.is_empty());
    }

    #[test]
    fn missing_material_support_load_each_block() {
        let mut eng = full_engineering();
        eng.material = None;
        eng.structural.as_mut().unwrap().fixed_face_names.clear();
        eng.structural.as_mut().unwrap().force_face_name = None;
        let report = document_preflight(&doc_with(Some(eng)));
        let codes: Vec<&str> = report.blockers.iter().map(|b| b.code.as_str()).collect();
        assert!(codes.contains(&"material_missing"), "{codes:?}");
        assert!(codes.contains(&"support_missing"), "{codes:?}");
        assert!(codes.contains(&"load_missing"), "{codes:?}");
    }

    #[test]
    fn unresolved_face_name_blocks_and_anchored_passes() {
        let mut doc = doc_with(Some(full_engineering()));
        let report = document_preflight(&doc);
        assert!(!report.ok);
        assert!(report
            .blockers
            .iter()
            .all(|b| b.code == "face_name_unresolved"));
        anchor(&mut doc, "bottom");
        anchor(&mut doc, "tip");
        let report = document_preflight(&doc);
        assert!(report.ok, "{:?}", report.blockers);
        assert!(!report.not_checked.is_empty());
    }
}
