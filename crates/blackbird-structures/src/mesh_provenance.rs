// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Geometry-to-mesh association record (plan 12H §10.1).
//!
//! A [`MeshProvenance`] is a standalone, serialisable record of what a
//! [`StructMesh`] is and where it came from: caller-supplied source-part and
//! geometry identity (never invented — `None` when the caller does not know),
//! a mesh hash computed deterministically from the mesh content, element-kind
//! distribution, physical groups with per-group element counts, node/element
//! set names with counts, and every boundary (surface Tri3/Quad4) element
//! traced to its physical group and, only where the caller supplies a known
//! group-to-CAD-face mapping, to a CAD kernel face id.
//!
//! Honesty rules (§10.1: "If some mappings cannot be preserved, represent
//! them as unavailable. Never invent provenance."):
//! - `source_part_id`, `geometry_revision`, `geometry_hash` and
//!   `mesh_revision` are copied verbatim from [`MeshProvenanceInputs`]; this
//!   module never derives or guesses them.
//! - A boundary element's CAD face is [`CadFaceAssociation::Known`] only when
//!   the caller supplied that element's physical group in
//!   `cad_face_by_physical_group` (e.g. from `step_mesh::FaceMeshMapping`
//!   bindings, `surface_group -> kernel_face_id`). Otherwise it is explicitly
//!   [`CadFaceAssociation::Unavailable`]. Raw Gmsh entity numbers are not
//!   recorded at all: they are not stable across remeshing or geometry
//!   regeneration, so recording them as identity would be false provenance.
//! - A caller-supplied CAD-face mapping naming a physical group that is not
//!   in the mesh is refused by name rather than recorded, so a stale mapping
//!   from a previous mesh cannot silently attach to this one.
//!
//! The mesh hash follows the existing house approach (`recover.rs`
//! `StructScene::canonical_hash`): SHA-256 (`blackbird_core::scene::sha256_hex`)
//! over the canonical `serde_json` serialisation of the mesh, with the
//! `node_sets`/`element_sets` maps written in sorted key order (they are
//! `HashMap`s, whose iteration order varies per process). Elements are
//! additionally sorted by id in the canonical form, so the hash — and the
//! whole record — is independent of element storage order. Node order is
//! significant, because connectivity indexes into it. Non-finite node
//! coordinates are refused before hashing: `serde_json` writes them as
//! `null`, which would let distinct meshes collide on one hash.
//!
//! [`MeshProvenance::validate_against`] re-derives every mesh-derived field
//! from a given mesh and refuses by field name when the record disagrees
//! (stale provenance after a remesh or edit). It cannot re-derive the
//! caller-supplied identity fields or CAD-face associations from the mesh
//! alone; for those it only checks internal consistency (a boundary
//! element's association must match its physical group's). Verifying a
//! `Known` face id against live CAD remains the caller's job (e.g.
//! `FaceMeshMapping::validate_against`).
//!
//! The record is embedded additively (`#[serde(default)]`, skipped when
//! `None`, so pre-existing files load exactly as before) in
//! `workflow::WorkflowResults` — populated from the actual solved scene
//! mesh and re-validated against that embedded mesh on load — and in
//! `mesh_study::MeshStudyLevelResult`, carried per refinement level from
//! the level's workflow run. It is not embedded in `StructScene` or
//! `MeshReceipt`.

use std::collections::{BTreeMap, BTreeSet};

use blackbird_core::scene::sha256_hex;
use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::mesh::{ElementKind, ElementRecord, StructMesh};

/// Schema tag written into every [`MeshProvenance`] record.
pub const MESH_PROVENANCE_SCHEMA: &str = "blackbird.mesh_provenance.v1";

fn default_schema() -> String {
    MESH_PROVENANCE_SCHEMA.to_string()
}

/// Refusals from provenance construction and validation; every message names
/// the field, group, or element at fault.
#[derive(Debug, Error, Clone, PartialEq)]
pub enum MeshProvenanceError {
    #[error("mesh provenance field '{field}' must not be empty when supplied")]
    EmptyIdentityField { field: &'static str },
    #[error("mesh has 0 {field}; provenance for an empty mesh is meaningless")]
    EmptyMesh { field: &'static str },
    #[error("node {node} has non-finite coordinates; refusing to hash a mesh serde_json would write as null")]
    NonFiniteNode { node: usize },
    #[error(
        "element id {element_id} appears more than once; boundary tracing by id would be ambiguous"
    )]
    DuplicateElementId { element_id: usize },
    #[error(
        "cad_face_by_physical_group names physical group '{group}', which is not in this mesh \
         (groups present: {present:?}); refusing a stale CAD-face association"
    )]
    UnknownPhysicalGroup { group: String, present: Vec<String> },
    #[error(
        "stale mesh provenance: recorded {field} = {recorded}, but the given mesh has {actual}; \
         regenerate the provenance record for this mesh"
    )]
    StaleProvenance {
        field: &'static str,
        recorded: String,
        actual: String,
    },
    #[error(
        "unsupported mesh provenance schema '{0}'; this build reads '{MESH_PROVENANCE_SCHEMA}'"
    )]
    UnsupportedSchema(String),
    #[error("mesh provenance serialisation failed: {0}")]
    Serialisation(String),
}

/// Caller-supplied identity inputs for [`MeshProvenance::from_mesh`]. Every
/// field is optional and copied verbatim; leave a field `None`/empty when it
/// is not known rather than guessing. Supplied strings must be non-empty
/// after trimming (refused by field name otherwise).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct MeshProvenanceInputs {
    /// Source part this mesh was generated from, if known.
    pub source_part_id: Option<String>,
    /// Geometry revision label of the source geometry, if known.
    pub geometry_revision: Option<String>,
    /// Hash of the source geometry (caller's hashing scheme), if known.
    pub geometry_hash: Option<String>,
    /// Mesh revision label, if the caller versions meshes. The content hash
    /// is always computed regardless; this is only the caller's label.
    pub mesh_revision: Option<String>,
    /// Known physical-group -> CAD kernel face id associations, e.g. built
    /// from `step_mesh::FaceMeshMapping` bindings. Groups absent from this
    /// map get [`CadFaceAssociation::Unavailable`]; groups named here but
    /// absent from the mesh are refused.
    pub cad_face_by_physical_group: BTreeMap<String, usize>,
}

/// Association of a physical group / boundary element with a CAD face.
/// Serialises as `{"status":"unavailable"}` or
/// `{"status":"known","kernel_face_id":N}` so "unavailable" is explicit in
/// the JSON, never a missing key or an invented id.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq, Default)]
#[serde(tag = "status", rename_all = "snake_case")]
pub enum CadFaceAssociation {
    #[default]
    Unavailable,
    Known {
        kernel_face_id: usize,
    },
}

/// One physical group present in the mesh, with its element counts.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct PhysicalGroupProvenance {
    pub name: String,
    /// All elements carrying this group's tag.
    pub element_count: usize,
    /// Of those, surface (Tri3/Quad4) boundary elements.
    pub boundary_element_count: usize,
    #[serde(default)]
    pub cad_face: CadFaceAssociation,
}

/// One named node/element set present in the mesh, with its member count.
/// Member ids themselves stay in the mesh; the record pins name + count so
/// a renamed or resized set makes the record stale.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct NamedSetProvenance {
    pub name: String,
    pub count: usize,
}

/// One boundary (surface Tri3/Quad4) element traced to its physical group
/// and CAD face where known.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct BoundaryElementProvenance {
    pub element_id: usize,
    pub kind: ElementKind,
    /// The element's physical tag, `None` when untagged.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub physical_group: Option<String>,
    #[serde(default)]
    pub cad_face: CadFaceAssociation,
}

/// Serialisable geometry-to-mesh association record for one [`StructMesh`].
/// All collections are deterministically ordered (`BTreeMap` / sorted vecs),
/// so equal meshes produce byte-identical JSON.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct MeshProvenance {
    #[serde(default = "default_schema")]
    pub schema: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source_part_id: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub geometry_revision: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub geometry_hash: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mesh_revision: Option<String>,
    /// SHA-256 hex of the canonical mesh serialisation (see module docs).
    pub mesh_hash: String,
    pub node_count: usize,
    pub element_count: usize,
    /// Snake-case kind name (`bar2`, `beam2`, `tri3`, `quad4`, `tet4`,
    /// `hex8`, matching `MeshQualityReport::element_counts_by_kind`) to
    /// count; only kinds present appear.
    #[serde(default)]
    pub element_counts_by_kind: BTreeMap<String, usize>,
    /// Physical groups present, sorted by name.
    #[serde(default)]
    pub physical_groups: Vec<PhysicalGroupProvenance>,
    /// Elements with no physical tag; they trace to no group and no CAD face.
    #[serde(default)]
    pub untagged_element_count: usize,
    /// Node sets present, sorted by name.
    #[serde(default)]
    pub node_sets: Vec<NamedSetProvenance>,
    /// Element sets present, sorted by name.
    #[serde(default)]
    pub element_sets: Vec<NamedSetProvenance>,
    /// Boundary (Tri3/Quad4) elements, sorted by element id.
    #[serde(default)]
    pub boundary_elements: Vec<BoundaryElementProvenance>,
}

/// Snake-case kind key, identical to the private `element_kind_key` in
/// `mesh.rs` used by `MeshQualityReport::element_counts_by_kind`.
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

fn is_boundary(kind: ElementKind) -> bool {
    matches!(
        kind,
        ElementKind::Tri3 | ElementKind::Tri6 | ElementKind::Quad4
    )
}

fn check_identity_field(
    field: &'static str,
    value: &Option<String>,
) -> Result<(), MeshProvenanceError> {
    if let Some(value) = value {
        if value.trim().is_empty() {
            return Err(MeshProvenanceError::EmptyIdentityField { field });
        }
    }
    Ok(())
}

/// Mesh-derived facts shared by construction and stale-checking, so the two
/// can never drift apart.
struct MeshFacts {
    mesh_hash: String,
    element_counts_by_kind: BTreeMap<String, usize>,
    /// group name -> (element_count, boundary_element_count)
    groups: BTreeMap<String, (usize, usize)>,
    untagged_element_count: usize,
    node_sets: Vec<NamedSetProvenance>,
    element_sets: Vec<NamedSetProvenance>,
    /// (element_id, kind, physical_group), sorted by element id.
    boundary: Vec<(usize, ElementKind, Option<String>)>,
}

fn mesh_facts(mesh: &StructMesh) -> Result<MeshFacts, MeshProvenanceError> {
    if mesh.nodes.is_empty() {
        return Err(MeshProvenanceError::EmptyMesh { field: "nodes" });
    }
    if mesh.elements.is_empty() {
        return Err(MeshProvenanceError::EmptyMesh { field: "elements" });
    }
    for (node, coords) in mesh.nodes.iter().enumerate() {
        if !coords.iter().all(|v| v.is_finite()) {
            return Err(MeshProvenanceError::NonFiniteNode { node });
        }
    }
    let mut seen_ids = BTreeSet::new();
    for element in &mesh.elements {
        if !seen_ids.insert(element.id) {
            return Err(MeshProvenanceError::DuplicateElementId {
                element_id: element.id,
            });
        }
    }

    // Canonical hash input, mirroring `StructScene::canonical_hash`: sorted
    // set-map keys, plus elements sorted by id. Node order is kept.
    #[derive(Serialize)]
    struct CanonicalMesh<'a> {
        nodes: &'a [[f64; 3]],
        elements: Vec<&'a ElementRecord>,
        node_sets: BTreeMap<&'a str, &'a [usize]>,
        element_sets: BTreeMap<&'a str, &'a [usize]>,
    }
    let mut elements: Vec<&ElementRecord> = mesh.elements.iter().collect();
    elements.sort_by_key(|element| element.id);
    let canonical = CanonicalMesh {
        nodes: &mesh.nodes,
        elements,
        node_sets: mesh
            .node_sets
            .iter()
            .map(|(name, ids)| (name.as_str(), ids.as_slice()))
            .collect(),
        element_sets: mesh
            .element_sets
            .iter()
            .map(|(name, ids)| (name.as_str(), ids.as_slice()))
            .collect(),
    };
    let bytes = serde_json::to_vec(&canonical)
        .map_err(|err| MeshProvenanceError::Serialisation(err.to_string()))?;
    let mesh_hash = sha256_hex(&bytes);

    let mut element_counts_by_kind: BTreeMap<String, usize> = BTreeMap::new();
    let mut groups: BTreeMap<String, (usize, usize)> = BTreeMap::new();
    let mut untagged_element_count = 0usize;
    let mut boundary: Vec<(usize, ElementKind, Option<String>)> = Vec::new();
    for element in &mesh.elements {
        *element_counts_by_kind
            .entry(element_kind_key(element.kind).to_string())
            .or_insert(0) += 1;
        match &element.physical_tag {
            Some(tag) => {
                let entry = groups.entry(tag.clone()).or_insert((0, 0));
                entry.0 += 1;
                if is_boundary(element.kind) {
                    entry.1 += 1;
                }
            }
            None => untagged_element_count += 1,
        }
        if is_boundary(element.kind) {
            boundary.push((element.id, element.kind, element.physical_tag.clone()));
        }
    }
    boundary.sort_by_key(|(element_id, _, _)| *element_id);

    let named_sets = |sets: &std::collections::HashMap<String, Vec<usize>>| {
        let mut out: Vec<NamedSetProvenance> = sets
            .iter()
            .map(|(name, ids)| NamedSetProvenance {
                name: name.clone(),
                count: ids.len(),
            })
            .collect();
        out.sort_by(|a, b| a.name.cmp(&b.name));
        out
    };

    Ok(MeshFacts {
        mesh_hash,
        element_counts_by_kind,
        groups,
        untagged_element_count,
        node_sets: named_sets(&mesh.node_sets),
        element_sets: named_sets(&mesh.element_sets),
        boundary,
    })
}

impl MeshProvenance {
    /// Builds the record for `mesh` from caller-supplied identity inputs.
    /// Refuses (by name) an empty/non-finite/duplicate-id mesh, empty
    /// supplied identity strings, and CAD-face mappings for groups that are
    /// not in the mesh.
    pub fn from_mesh(
        mesh: &StructMesh,
        inputs: &MeshProvenanceInputs,
    ) -> Result<Self, MeshProvenanceError> {
        check_identity_field("source_part_id", &inputs.source_part_id)?;
        check_identity_field("geometry_revision", &inputs.geometry_revision)?;
        check_identity_field("geometry_hash", &inputs.geometry_hash)?;
        check_identity_field("mesh_revision", &inputs.mesh_revision)?;
        let facts = mesh_facts(mesh)?;
        for group in inputs.cad_face_by_physical_group.keys() {
            if !facts.groups.contains_key(group) {
                return Err(MeshProvenanceError::UnknownPhysicalGroup {
                    group: group.clone(),
                    present: facts.groups.keys().cloned().collect(),
                });
            }
        }
        let cad_face_for = |group: &Option<String>| match group {
            Some(name) => match inputs.cad_face_by_physical_group.get(name) {
                Some(&kernel_face_id) => CadFaceAssociation::Known { kernel_face_id },
                None => CadFaceAssociation::Unavailable,
            },
            None => CadFaceAssociation::Unavailable,
        };
        Ok(Self {
            schema: default_schema(),
            source_part_id: inputs.source_part_id.clone(),
            geometry_revision: inputs.geometry_revision.clone(),
            geometry_hash: inputs.geometry_hash.clone(),
            mesh_revision: inputs.mesh_revision.clone(),
            mesh_hash: facts.mesh_hash,
            node_count: mesh.nodes.len(),
            element_count: mesh.elements.len(),
            element_counts_by_kind: facts.element_counts_by_kind,
            physical_groups: facts
                .groups
                .iter()
                .map(
                    |(name, &(element_count, boundary_element_count))| PhysicalGroupProvenance {
                        name: name.clone(),
                        element_count,
                        boundary_element_count,
                        cad_face: cad_face_for(&Some(name.clone())),
                    },
                )
                .collect(),
            untagged_element_count: facts.untagged_element_count,
            node_sets: facts.node_sets,
            element_sets: facts.element_sets,
            boundary_elements: facts
                .boundary
                .into_iter()
                .map(
                    |(element_id, kind, physical_group)| BoundaryElementProvenance {
                        element_id,
                        kind,
                        cad_face: cad_face_for(&physical_group),
                        physical_group,
                    },
                )
                .collect(),
        })
    }

    /// Checks this record still describes `mesh`. Every mesh-derived field
    /// is re-derived and compared; the first disagreement is refused as
    /// [`MeshProvenanceError::StaleProvenance`] naming the field, the
    /// recorded value, and the mesh's actual value. Caller-supplied identity
    /// fields cannot be re-derived from the mesh and are not checked here
    /// (see module docs); CAD-face associations are checked only for
    /// internal consistency with their physical group.
    pub fn validate_against(&self, mesh: &StructMesh) -> Result<(), MeshProvenanceError> {
        if self.schema != MESH_PROVENANCE_SCHEMA {
            return Err(MeshProvenanceError::UnsupportedSchema(self.schema.clone()));
        }
        let facts = mesh_facts(mesh)?;
        let stale = |field: &'static str, recorded: String, actual: String| {
            MeshProvenanceError::StaleProvenance {
                field,
                recorded,
                actual,
            }
        };
        if self.mesh_hash != facts.mesh_hash {
            return Err(stale("mesh_hash", self.mesh_hash.clone(), facts.mesh_hash));
        }
        if self.node_count != mesh.nodes.len() {
            return Err(stale(
                "node_count",
                self.node_count.to_string(),
                mesh.nodes.len().to_string(),
            ));
        }
        if self.element_count != mesh.elements.len() {
            return Err(stale(
                "element_count",
                self.element_count.to_string(),
                mesh.elements.len().to_string(),
            ));
        }
        if self.element_counts_by_kind != facts.element_counts_by_kind {
            return Err(stale(
                "element_counts_by_kind",
                format!("{:?}", self.element_counts_by_kind),
                format!("{:?}", facts.element_counts_by_kind),
            ));
        }
        let recorded_groups: BTreeMap<&str, (usize, usize)> = self
            .physical_groups
            .iter()
            .map(|group| {
                (
                    group.name.as_str(),
                    (group.element_count, group.boundary_element_count),
                )
            })
            .collect();
        let actual_groups: BTreeMap<&str, (usize, usize)> = facts
            .groups
            .iter()
            .map(|(name, &counts)| (name.as_str(), counts))
            .collect();
        if recorded_groups != actual_groups {
            return Err(stale(
                "physical_groups",
                format!("{recorded_groups:?}"),
                format!("{actual_groups:?}"),
            ));
        }
        if self.untagged_element_count != facts.untagged_element_count {
            return Err(stale(
                "untagged_element_count",
                self.untagged_element_count.to_string(),
                facts.untagged_element_count.to_string(),
            ));
        }
        if self.node_sets != facts.node_sets {
            return Err(stale(
                "node_sets",
                format!("{:?}", self.node_sets),
                format!("{:?}", facts.node_sets),
            ));
        }
        if self.element_sets != facts.element_sets {
            return Err(stale(
                "element_sets",
                format!("{:?}", self.element_sets),
                format!("{:?}", facts.element_sets),
            ));
        }
        let recorded_boundary: Vec<(usize, ElementKind, Option<String>)> = self
            .boundary_elements
            .iter()
            .map(|boundary| {
                (
                    boundary.element_id,
                    boundary.kind,
                    boundary.physical_group.clone(),
                )
            })
            .collect();
        if recorded_boundary != facts.boundary {
            return Err(stale(
                "boundary_elements",
                format!("{recorded_boundary:?}"),
                format!("{:?}", facts.boundary),
            ));
        }
        // Internal consistency: a boundary element's CAD-face association
        // must be the one recorded for its physical group (Unavailable when
        // untagged). A hand-edited record inventing a face id for one
        // element is refused here even though the mesh alone cannot prove
        // the group-level association.
        let group_faces: BTreeMap<&str, CadFaceAssociation> = self
            .physical_groups
            .iter()
            .map(|group| (group.name.as_str(), group.cad_face))
            .collect();
        for boundary in &self.boundary_elements {
            let expected = match &boundary.physical_group {
                Some(name) => group_faces
                    .get(name.as_str())
                    .copied()
                    .unwrap_or(CadFaceAssociation::Unavailable),
                None => CadFaceAssociation::Unavailable,
            };
            if boundary.cad_face != expected {
                return Err(stale(
                    "boundary_elements.cad_face",
                    format!("element {} -> {:?}", boundary.element_id, boundary.cad_face),
                    format!("physical group association {expected:?}"),
                ));
            }
        }
        Ok(())
    }

    /// Convenience mirror of `MeshStudyReport::is_stale_for`: `true` when
    /// [`Self::validate_against`] refuses this record for `mesh`.
    pub fn is_stale_for(&self, mesh: &StructMesh) -> bool {
        self.validate_against(mesh).is_err()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashMap;

    fn sample_mesh() -> StructMesh {
        let nodes = vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [1.0, 1.0, 0.0],
            [1.0, 1.0, 1.0],
        ];
        let elements = vec![
            ElementRecord {
                id: 0,
                kind: ElementKind::Tet4,
                nodes: vec![0, 1, 2, 3],
                physical_tag: Some("solid".to_string()),
            },
            ElementRecord {
                id: 1,
                kind: ElementKind::Tri3,
                nodes: vec![0, 1, 2],
                physical_tag: Some("face_a".to_string()),
            },
            ElementRecord {
                id: 2,
                kind: ElementKind::Tri3,
                nodes: vec![1, 4, 2],
                physical_tag: None,
            },
            ElementRecord {
                id: 3,
                kind: ElementKind::Quad4,
                nodes: vec![1, 4, 5, 3],
                physical_tag: Some("face_a".to_string()),
            },
        ];
        let mut node_sets = HashMap::new();
        node_sets.insert("fixed".to_string(), vec![0, 2]);
        node_sets.insert("tip".to_string(), vec![5]);
        let mut element_sets = HashMap::new();
        element_sets.insert("skin".to_string(), vec![1, 2, 3]);
        StructMesh {
            nodes,
            elements,
            node_sets,
            element_sets,
        }
    }

    fn inputs_with_face() -> MeshProvenanceInputs {
        MeshProvenanceInputs {
            source_part_id: Some("bracket".to_string()),
            geometry_revision: Some("rev-3".to_string()),
            geometry_hash: Some("geom-hash-abc".to_string()),
            mesh_revision: None,
            cad_face_by_physical_group: BTreeMap::from([("face_a".to_string(), 7usize)]),
        }
    }

    #[test]
    fn provenance_records_counts_groups_sets_and_boundary_trace() {
        let mesh = sample_mesh();
        let record = MeshProvenance::from_mesh(&mesh, &inputs_with_face()).unwrap();
        assert_eq!(record.schema, MESH_PROVENANCE_SCHEMA);
        assert_eq!(record.source_part_id.as_deref(), Some("bracket"));
        assert_eq!(record.geometry_revision.as_deref(), Some("rev-3"));
        assert_eq!(record.geometry_hash.as_deref(), Some("geom-hash-abc"));
        assert_eq!(record.mesh_revision, None);
        assert_eq!(record.node_count, 6);
        assert_eq!(record.element_count, 4);
        assert_eq!(record.element_counts_by_kind["tet4"], 1);
        assert_eq!(record.element_counts_by_kind["tri3"], 2);
        assert_eq!(record.element_counts_by_kind["quad4"], 1);
        assert_eq!(record.untagged_element_count, 1);
        // Groups sorted by name, with per-group counts.
        let group_names: Vec<&str> = record
            .physical_groups
            .iter()
            .map(|group| group.name.as_str())
            .collect();
        assert_eq!(group_names, vec!["face_a", "solid"]);
        let face_a = &record.physical_groups[0];
        assert_eq!(face_a.element_count, 2);
        assert_eq!(face_a.boundary_element_count, 2);
        assert_eq!(
            face_a.cad_face,
            CadFaceAssociation::Known { kernel_face_id: 7 }
        );
        assert_eq!(
            record.physical_groups[1].cad_face,
            CadFaceAssociation::Unavailable
        );
        // Sets sorted by name with counts.
        assert_eq!(
            record.node_sets,
            vec![
                NamedSetProvenance {
                    name: "fixed".to_string(),
                    count: 2
                },
                NamedSetProvenance {
                    name: "tip".to_string(),
                    count: 1
                },
            ]
        );
        assert_eq!(record.element_sets[0].count, 3);
        // Boundary elements sorted by id, traced to group and CAD face.
        let boundary_ids: Vec<usize> = record
            .boundary_elements
            .iter()
            .map(|boundary| boundary.element_id)
            .collect();
        assert_eq!(boundary_ids, vec![1, 2, 3]);
        assert_eq!(
            record.boundary_elements[0].physical_group.as_deref(),
            Some("face_a")
        );
        assert_eq!(
            record.boundary_elements[0].cad_face,
            CadFaceAssociation::Known { kernel_face_id: 7 }
        );
        assert_eq!(record.boundary_elements[2].kind, ElementKind::Quad4);
        record.validate_against(&mesh).unwrap();
        assert!(!record.is_stale_for(&mesh));
    }

    #[test]
    fn unavailable_cad_association_is_explicit_never_invented() {
        let mesh = sample_mesh();
        // No identity inputs at all: nothing is invented.
        let record = MeshProvenance::from_mesh(&mesh, &MeshProvenanceInputs::default()).unwrap();
        assert_eq!(record.source_part_id, None);
        assert_eq!(record.geometry_revision, None);
        assert_eq!(record.geometry_hash, None);
        for group in &record.physical_groups {
            assert_eq!(group.cad_face, CadFaceAssociation::Unavailable);
        }
        // Untagged boundary element 2 traces to no group and no face.
        let untagged = &record.boundary_elements[1];
        assert_eq!(untagged.element_id, 2);
        assert_eq!(untagged.physical_group, None);
        assert_eq!(untagged.cad_face, CadFaceAssociation::Unavailable);
        // "unavailable" is explicit in the serialised form.
        let json = serde_json::to_string(&record).unwrap();
        assert!(json.contains(r#""status":"unavailable""#), "{json}");
        assert!(!json.contains("kernel_face_id"), "{json}");
        // Round-trip is exact.
        let back: MeshProvenance = serde_json::from_str(&json).unwrap();
        assert_eq!(back, record);
    }

    #[test]
    fn provenance_is_deterministic_regardless_of_storage_order() {
        let mesh = sample_mesh();
        let first = MeshProvenance::from_mesh(&mesh, &inputs_with_face()).unwrap();
        let second = MeshProvenance::from_mesh(&mesh, &inputs_with_face()).unwrap();
        assert_eq!(first, second);
        assert_eq!(
            serde_json::to_string(&first).unwrap(),
            serde_json::to_string(&second).unwrap()
        );
        assert_eq!(first.mesh_hash.len(), 64);
        // Same mesh with elements stored in reverse order: same record.
        let mut reordered = mesh.clone();
        reordered.elements.reverse();
        let third = MeshProvenance::from_mesh(&reordered, &inputs_with_face()).unwrap();
        assert_eq!(first, third);
        // A moved node is a different mesh and must hash differently.
        let mut moved = mesh.clone();
        moved.nodes[5][0] = 1.5;
        let fourth = MeshProvenance::from_mesh(&moved, &inputs_with_face()).unwrap();
        assert_ne!(first.mesh_hash, fourth.mesh_hash);
    }

    #[test]
    fn stale_provenance_is_refused_by_field_name() {
        let mesh = sample_mesh();
        let record = MeshProvenance::from_mesh(&mesh, &inputs_with_face()).unwrap();
        // Mutated mesh (node moved): hash disagreement is named.
        let mut moved = mesh.clone();
        moved.nodes[0][2] = 0.25;
        let err = record.validate_against(&moved).unwrap_err();
        assert!(
            matches!(
                err,
                MeshProvenanceError::StaleProvenance {
                    field: "mesh_hash",
                    ..
                }
            ),
            "{err}"
        );
        assert!(record.is_stale_for(&moved));
        // Retagged element: also stale (hash covers tags).
        let mut retagged = mesh.clone();
        retagged.elements[1].physical_tag = Some("face_b".to_string());
        assert!(record.is_stale_for(&retagged));
        // Hand-edited record counts are caught even against the true mesh.
        let mut tampered = record.clone();
        tampered.node_count = 99;
        let err = tampered.validate_against(&mesh).unwrap_err();
        assert!(err.to_string().contains("node_count"), "{err}");
        // Hand-invented CAD face on one boundary element is caught by the
        // internal-consistency check.
        let mut invented = record.clone();
        invented.boundary_elements[1].cad_face = CadFaceAssociation::Known { kernel_face_id: 42 };
        let err = invented.validate_against(&mesh).unwrap_err();
        assert!(err.to_string().contains("cad_face"), "{err}");
    }

    #[test]
    fn construction_refuses_bad_inputs_by_name() {
        let mesh = sample_mesh();
        // CAD-face mapping for a group not in the mesh: stale association.
        let stale_inputs = MeshProvenanceInputs {
            cad_face_by_physical_group: BTreeMap::from([("face_gone".to_string(), 1usize)]),
            ..MeshProvenanceInputs::default()
        };
        let err = MeshProvenance::from_mesh(&mesh, &stale_inputs).unwrap_err();
        assert!(err.to_string().contains("face_gone"), "{err}");
        // Empty supplied identity string.
        let empty_inputs = MeshProvenanceInputs {
            source_part_id: Some("  ".to_string()),
            ..MeshProvenanceInputs::default()
        };
        let err = MeshProvenance::from_mesh(&mesh, &empty_inputs).unwrap_err();
        assert!(err.to_string().contains("source_part_id"), "{err}");
        // Non-finite node coordinates.
        let mut bad = mesh.clone();
        bad.nodes[3][1] = f64::NAN;
        let err = MeshProvenance::from_mesh(&bad, &MeshProvenanceInputs::default()).unwrap_err();
        assert!(err.to_string().contains("node 3"), "{err}");
        // Duplicate element ids.
        let mut dup = mesh.clone();
        dup.elements[3].id = 1;
        let err = MeshProvenance::from_mesh(&dup, &MeshProvenanceInputs::default()).unwrap_err();
        assert!(err.to_string().contains("element id 1"), "{err}");
        // Empty mesh.
        let err =
            MeshProvenance::from_mesh(&StructMesh::default(), &MeshProvenanceInputs::default())
                .unwrap_err();
        assert!(err.to_string().contains("nodes"), "{err}");
    }

    #[test]
    fn legacy_json_without_optional_fields_still_loads() {
        // A record missing every optional/defaulted field parses, with
        // identity unknown and associations unavailable — not invented.
        let legacy = r#"{"mesh_hash":"abc","node_count":6,"element_count":4}"#;
        let record: MeshProvenance = serde_json::from_str(legacy).unwrap();
        assert_eq!(record.schema, MESH_PROVENANCE_SCHEMA);
        assert_eq!(record.source_part_id, None);
        assert!(record.physical_groups.is_empty());
        assert!(record.boundary_elements.is_empty());
    }
}
