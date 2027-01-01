// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Milestone 8: headless CAD/CAE workspace model for the UI.
//!
//! Role boundary: [`WorkspaceId`] is the **CAD/CAE sub-mode selector**
//! inside the top-level `crate::workspace::Workspace::Model` tab — it is not a
//! replacement for the 6-tab shell in `crate::workspace`.
//!
//! This is a UI data model only: it describes the additive CAD/CAE
//! workspaces and holds selection state; it performs no geometry, meshing or
//! solver work. Actions are library/CLI-equivalent identifiers for the UI
//! shell to dispatch. The pre-existing shell workspace/action-registry model
//! lives unchanged in `crate::workspace`.

use blackbird_cad::document::NameResolution;
use serde::{Deserialize, Serialize};

pub const WORKSPACE_STATE_SCHEMA: &str = "bb-ui-workspace/1";

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq, Hash)]
#[serde(rename_all = "snake_case")]
pub enum WorkspaceId {
    PartDesign,
    SurfaceDesign,
    Assembly,
    Materials,
    SimulationSetup,
    StructuralResults,
    MeshInspection,
}

impl WorkspaceId {
    pub fn all() -> [Self; 7] {
        [
            Self::PartDesign,
            Self::SurfaceDesign,
            Self::Assembly,
            Self::Materials,
            Self::SimulationSetup,
            Self::StructuralResults,
            Self::MeshInspection,
        ]
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct WorkspaceDescriptor {
    pub id: WorkspaceId,
    pub title: String,
    pub status_label: String,
    pub available_actions: Vec<String>,
    pub note: String,
}

/// Descriptors for every CAD/CAE workspace. Status labels are honest: `built`
/// for the data model/headless capability, `design-only` where the underlying
/// engine is not yet wired on this host.
pub fn workspace_descriptors() -> Vec<WorkspaceDescriptor> {
    vec![
        WorkspaceDescriptor {
            id: WorkspaceId::PartDesign,
            title: "Part Design".into(),
            status_label: "built".into(),
            available_actions: vec![
                "document.new".into(),
                "sketch.edit".into(),
                "feature.add".into(),
                "document.recompute".into(),
            ],
            note: "Sketch, feature tree and document outliner call blackbird-cad document/kernel APIs; no solver logic here.".into(),
        },
        WorkspaceDescriptor {
            id: WorkspaceId::SurfaceDesign,
            title: "Surface Design".into(),
            status_label: "design-only".into(),
            available_actions: vec!["surface.list_unsupported".into()],
            note: "Surface operations remain design-only until a kernel backend proves them; refused by name, never silently approximated.".into(),
        },
        WorkspaceDescriptor {
            id: WorkspaceId::Assembly,
            title: "Assembly".into(),
            status_label: "built".into(),
            available_actions: vec![
                "assembly.add_component".into(),
                "assembly.add_mate".into(),
                "assembly.solve".into(),
                "assembly.check_interference".into(),
                "assembly.explode".into(),
            ],
            note: "Tree, mates, DOF, interference and display-only explode come from blackbird-cad::assembly_document.".into(),
        },
        WorkspaceDescriptor {
            id: WorkspaceId::Materials,
            title: "Materials".into(),
            status_label: "built".into(),
            available_actions: vec![
                "materials.search".into(),
                "materials.inspect".into(),
                "materials.provenance".into(),
                "materials.temperature_lookup".into(),
            ],
            note: "Physical properties are shown separately from appearance; provenance and temperature tables come from the material DB, no simulation logic.".into(),
        },
        WorkspaceDescriptor {
            id: WorkspaceId::SimulationSetup,
            title: "Simulation Setup".into(),
            status_label: "built".into(),
            available_actions: vec![
                "selection.resolve".into(),
                "material.assign".into(),
                "mesh.policy".into(),
                "boundary.add".into(),
                "load.add".into(),
            ],
            note: "CAD tree -> material -> BC/load -> mesh policy; unattached entities are reported by name.".into(),
        },
        WorkspaceDescriptor {
            id: WorkspaceId::StructuralResults,
            title: "Structural Results".into(),
            status_label: "built".into(),
            available_actions: vec![
                "results.deformation_scale".into(),
                "results.averaging".into(),
                "results.probe".into(),
                "results.bands".into(),
                "results.receipt".into(),
            ],
            note: "Deformation scale, probe, averaging and display bands come from blackbird-structures::postprocess; acceptance stays in failure.rs.".into(),
        },
        WorkspaceDescriptor {
            id: WorkspaceId::MeshInspection,
            title: "Mesh Inspection".into(),
            status_label: "built".into(),
            available_actions: vec![
                "mesh.quality".into(),
                "mesh.identity".into(),
                "mesh.selection".into(),
            ],
            note: "Quality metrics, face identity and selections come from blackbird-cad::mesh_pipeline; no solver logic.".into(),
        },
    ]
}

/// Analysis freshness state displayed in the CAD/CAE GUI so stale results
/// are never presented as belonging to modified geometry or loads.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "state", rename_all = "snake_case")]
pub enum AnalysisStatus {
    #[default]
    NoAnalysis,
    Current {
        geometry_hash: String,
        setup_hash: String,
    },
    Stale {
        reason: String,
    },
    /// Hash-driven stale state: bound hashes are retained so reverting an
    /// edit (or a result-install normalisation) flips the badge back to
    /// Current instead of staying stale forever.
    StaleBound {
        reason: String,
        geometry_hash: String,
        setup_hash: String,
    },
    Failed {
        reason: String,
    },
    /// Loaded without provenance: freshness cannot be checked, never Current.
    Unverified {
        reason: String,
    },
}

impl AnalysisStatus {
    /// Bidirectional hash-driven freshness: Current -> StaleBound when
    /// geometry or setup hashes change, and StaleBound -> Current when the
    /// hashes return to the bound values (an edit reverted). Unchanged
    /// hashes never flip the state.
    pub fn invalidate_if_changed(&mut self, geometry_hash: &str, setup_hash: &str) {
        match self {
            Self::Current {
                geometry_hash: old_g,
                setup_hash: old_s,
            } => {
                let reason = if old_g != geometry_hash {
                    "Geometry changed since last analysis; recompute required."
                } else if old_s != setup_hash {
                    "Material, mesh, or boundary conditions changed since last analysis."
                } else {
                    return;
                };
                *self = Self::StaleBound {
                    reason: reason.into(),
                    geometry_hash: old_g.clone(),
                    setup_hash: old_s.clone(),
                };
            }
            Self::StaleBound {
                geometry_hash: bound_g,
                setup_hash: bound_s,
                ..
            } if bound_g == geometry_hash && bound_s == setup_hash => {
                *self = Self::Current {
                    geometry_hash: geometry_hash.to_string(),
                    setup_hash: setup_hash.to_string(),
                };
            }
            _ => {}
        }
    }

    pub fn is_stale(&self) -> bool {
        matches!(self, Self::Stale { .. } | Self::StaleBound { .. })
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TopologyEntityKind {
    Face,
    Edge,
    Vertex,
    Body,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SelectionResolveStatus {
    Resolved,
    Ambiguous,
    Lost,
}

/// Persistent engineering selection attached to a CAD document name
/// (e.g., `FixedSupport_01`, `LoadFace_01`, `PressureFace_01`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PersistentSelection {
    pub name: String,
    pub kind: TopologyEntityKind,
    pub kernel_id: Option<String>,
    pub status: SelectionResolveStatus,
}

/// Headless-testable viewport topology selection state.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct CadTopologySelectionState {
    pub active_items: Vec<(TopologyEntityKind, String)>,
    pub named_selections: Vec<PersistentSelection>,
}

impl CadTopologySelectionState {
    pub fn select(&mut self, kind: TopologyEntityKind, kernel_id: impl Into<String>, multi: bool) {
        let id = kernel_id.into();
        if !multi {
            self.active_items.clear();
        }
        if !self.active_items.iter().any(|(k, i)| *k == kind && i == &id) {
            self.active_items.push((kind, id));
        }
    }

    pub fn clear(&mut self) {
        self.active_items.clear();
    }

    /// Applies a resolved viewport face pick (plan 12H §7) as the active
    /// selection. The pick already carries provenance-checked kernel face
    /// identity; this only records it in the same shape manual kernel-ID
    /// entry produces, so `assign_name` and B1 preflight see no difference.
    /// The viewport click that produces a pick is the CAD panel's exact-
    /// tessellation pick viewport (`CadPanelState::pick_at_uv`).
    pub fn apply_face_pick(&mut self, pick: &blackbird_cad::picking::FacePick, multi: bool) {
        self.select(TopologyEntityKind::Face, pick.kernel_id.clone(), multi);
    }

    /// Assign a persistent engineering name to the currently selected entity.
    /// Fail-closed on overwrite: reusing a name that is already `Resolved`
    /// to a *different* entity refuses instead of silently rebinding it
    /// (use [`Self::assign_name_confirmed`] after explicit user
    /// confirmation). Re-assigning the same entity, or re-picking a name
    /// whose selection is `Ambiguous`/`Lost`, needs no confirmation.
    pub fn assign_name(&mut self, name: impl Into<String>) -> Result<(), String> {
        self.assign_name_inner(name, false)
    }

    /// [`Self::assign_name`] with overwrite of a `Resolved` selection
    /// explicitly confirmed by the user.
    pub fn assign_name_confirmed(&mut self, name: impl Into<String>) -> Result<(), String> {
        self.assign_name_inner(name, true)
    }

    fn assign_name_inner(
        &mut self,
        name: impl Into<String>,
        overwrite_confirmed: bool,
    ) -> Result<(), String> {
        let n = name.into();
        if n.trim().is_empty() {
            return Err("persistent selection name must not be empty".into());
        }
        let Some((kind, id)) = self.active_items.first().cloned() else {
            return Err("select a topology entity before assigning a persistent name".into());
        };
        if !overwrite_confirmed {
            if let Some(existing) = self.named_selections.iter().find(|s| s.name == n) {
                if existing.status == SelectionResolveStatus::Resolved
                    && (existing.kind != kind || existing.kernel_id.as_deref() != Some(&id))
                {
                    return Err(format!(
                        "selection_name_overwrite_refused: '{n}' is already Resolved to \
                         {:?} '{}'; assigning it to {kind:?} '{id}' would silently \
                         rebind it — confirm the overwrite explicitly",
                        existing.kind,
                        existing.kernel_id.as_deref().unwrap_or("none"),
                    ));
                }
            }
        }
        if let Some(existing) = self.named_selections.iter_mut().find(|s| s.name == n) {
            existing.kind = kind;
            existing.kernel_id = Some(id);
            existing.status = SelectionResolveStatus::Resolved;
        } else {
            self.named_selections.push(PersistentSelection {
                name: n,
                kind,
                kernel_id: Some(id),
                status: SelectionResolveStatus::Resolved,
            });
        }
        Ok(())
    }

    /// Applies a topological rebind outcome to named selections (PLAN_55
    /// rank 4): Resolved updates status + kernel id to the rebuilt entity,
    /// Ambiguous/Lost set the status and clear the kernel id so preflight
    /// blocks by name instead of binding a stale id. Face resolutions only
    /// touch Face selections and edge resolutions only Edge selections, so
    /// a hand-edited cross-kind name collision cannot cross-wire kinds.
    /// Selections with no resolution (no persisted anchor) are untouched —
    /// UI naming reaching the anchor store is a separate gap, and inventing
    /// a status for them here would be a guess.
    pub fn apply_rebind_resolutions(
        &mut self,
        face_resolutions: &[NameResolution],
        edge_resolutions: &[NameResolution],
    ) {
        for (kind, resolutions) in [
            (TopologyEntityKind::Face, face_resolutions),
            (TopologyEntityKind::Edge, edge_resolutions),
        ] {
            for resolution in resolutions {
                let (name, status, kernel_id) = match resolution {
                    NameResolution::Resolved {
                        name, rebuild_id, ..
                    } => (
                        name,
                        SelectionResolveStatus::Resolved,
                        Some(rebuild_id.clone()),
                    ),
                    NameResolution::Ambiguous { name, .. } => {
                        (name, SelectionResolveStatus::Ambiguous, None)
                    }
                    NameResolution::Lost { name, .. } => {
                        (name, SelectionResolveStatus::Lost, None)
                    }
                };
                if let Some(sel) = self
                    .named_selections
                    .iter_mut()
                    .find(|sel| sel.kind == kind && &sel.name == name)
                {
                    sel.status = status;
                    sel.kernel_id = kernel_id;
                }
            }
        }
    }

    pub fn mark_resolution(&mut self, name: &str, status: SelectionResolveStatus) -> bool {
        if let Some(sel) = self.named_selections.iter_mut().find(|s| s.name == name) {
            sel.status = status;
            if status != SelectionResolveStatus::Resolved {
                sel.kernel_id = None;
            }
            return true;
        }
        false
    }

    /// Validated boundary-condition / load creation against a persistent named
    /// topology selection (Phase Five). Refuses empty names, unknown, `Ambiguous`,
    /// or `Lost` selections, incompatible entity kinds, and non-finite/zero loads.
    pub fn create_boundary_condition(
        &self,
        bc_name: impl Into<String>,
        selection_name: &str,
        kind: BoundaryConditionKind,
        magnitude: Option<f64>,
        direction: Option<[f64; 3]>,
    ) -> Result<BoundaryConditionSpec, String> {
        let bc_name = bc_name.into();
        if bc_name.trim().is_empty() {
            return Err("boundary condition name must not be empty".into());
        }
        let sel = self
            .named_selections
            .iter()
            .find(|s| s.name == selection_name)
            .ok_or_else(|| {
                format!("unknown persistent selection '{selection_name}'")
            })?;
        match sel.status {
            SelectionResolveStatus::Resolved => {}
            SelectionResolveStatus::Ambiguous => {
                return Err(format!(
                    "selection '{selection_name}' is Ambiguous and cannot carry a boundary condition"
                ));
            }
            SelectionResolveStatus::Lost => {
                return Err(format!(
                    "selection '{selection_name}' is Lost and cannot carry a boundary condition"
                ));
            }
        }
        match kind {
            BoundaryConditionKind::UniformPressure | BoundaryConditionKind::SurfaceTraction => {
                if sel.kind != TopologyEntityKind::Face {
                    return Err(format!(
                        "{kind:?} requires a Face selection, but '{selection_name}' is {:?}",
                        sel.kind
                    ));
                }
            }
            BoundaryConditionKind::FixedSupport | BoundaryConditionKind::TotalForce => {
                if !matches!(
                    sel.kind,
                    TopologyEntityKind::Face | TopologyEntityKind::Edge | TopologyEntityKind::Vertex
                ) {
                    return Err(format!(
                        "{kind:?} cannot attach to {:?}",
                        sel.kind
                    ));
                }
            }
        }
        if kind != BoundaryConditionKind::FixedSupport {
            let mag = magnitude.ok_or_else(|| format!("{kind:?} requires a magnitude"))?;
            if !mag.is_finite() || mag == 0.0 {
                return Err(format!(
                    "{kind:?} magnitude must be finite and non-zero (got {mag})"
                ));
            }
        }
        if matches!(
            kind,
            BoundaryConditionKind::TotalForce | BoundaryConditionKind::SurfaceTraction
        ) {
            let d = direction.ok_or_else(|| format!("{kind:?} requires a direction vector"))?;
            if d.iter().any(|v| !v.is_finite()) {
                return Err(format!(
                    "{kind:?} direction must be finite (got {d:?})"
                ));
            }
            let len = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
            if len <= 1e-12 {
                return Err(format!(
                    "{kind:?} direction must be non-zero (got {d:?})"
                ));
            }
        }
        Ok(BoundaryConditionSpec {
            name: bc_name,
            selection_name: selection_name.to_string(),
            kind,
            magnitude,
            direction,
        })
    }
}

/// Supported boundary-condition / load kinds exposed by the CAD/CAE UI model.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum BoundaryConditionKind {
    FixedSupport,
    TotalForce,
    UniformPressure,
    SurfaceTraction,
}

/// Validated BC/load specification anchored to a persistent selection name.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BoundaryConditionSpec {
    pub name: String,
    pub selection_name: String,
    pub kind: BoundaryConditionKind,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub magnitude: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub direction: Option<[f64; 3]>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct StructuralResultViewState {
    #[serde(default = "default_scale")]
    pub deformation_scale: f64,
    #[serde(default)]
    pub averaging: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub probe_node: Option<usize>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub probe_element: Option<usize>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub receipt_path: Option<String>,
}

fn default_scale() -> f64 {
    1.0
}

impl Default for StructuralResultViewState {
    fn default() -> Self {
        Self {
            deformation_scale: 1.0,
            averaging: "elemental".into(),
            probe_node: None,
            probe_element: None,
            receipt_path: None,
        }
    }
}

impl StructuralResultViewState {
    fn validate(&self) -> Result<(), String> {
        if !self.deformation_scale.is_finite() || self.deformation_scale <= 0.0 {
            return Err(format!(
                "deformation_scale must be finite and positive, got {}",
                self.deformation_scale
            ));
        }
        if !matches!(self.averaging.as_str(), "elemental" | "nodal_averaged") {
            return Err(format!(
                "averaging '{}' must be 'elemental' or 'nodal_averaged'",
                self.averaging
            ));
        }
        Ok(())
    }
}

/// Serializable workspace state. Paths are plain strings owned by the UI shell;
/// the model never reads files or runs a solve.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct WorkspaceState {
    pub schema_version: String,
    pub active: WorkspaceId,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub part_document_path: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub assembly_path: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub selected_material: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mesh_policy_json: Option<String>,
    #[serde(default)]
    pub structural_results: StructuralResultViewState,
    #[serde(default)]
    pub expanded_tree_nodes: Vec<String>,
}

impl Default for WorkspaceState {
    fn default() -> Self {
        Self {
            schema_version: WORKSPACE_STATE_SCHEMA.into(),
            active: WorkspaceId::PartDesign,
            part_document_path: None,
            assembly_path: None,
            selected_material: None,
            mesh_policy_json: None,
            structural_results: StructuralResultViewState::default(),
            expanded_tree_nodes: Vec::new(),
        }
    }
}

impl WorkspaceState {
    pub fn validate(&self) -> Result<(), String> {
        if self.schema_version != WORKSPACE_STATE_SCHEMA {
            return Err(format!(
                "workspace schema_version '{}' is not supported (expected '{WORKSPACE_STATE_SCHEMA}')",
                self.schema_version
            ));
        }
        self.structural_results.validate()?;
        if let Some(name) = &self.selected_material {
            if name.trim().is_empty() {
                return Err("selected_material must not be empty when present".into());
            }
        }
        Ok(())
    }

    pub fn set_active(&mut self, id: WorkspaceId) {
        self.active = id;
    }

    pub fn to_json_pretty(&self) -> Result<String, String> {
        self.validate()?;
        serde_json::to_string_pretty(self).map_err(|e| e.to_string())
    }

    pub fn from_json_str(raw: &str) -> Result<Self, String> {
        let state: Self = serde_json::from_str(raw).map_err(|e| e.to_string())?;
        state.validate()?;
        Ok(state)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_workspace_has_a_unique_descriptor_with_honest_label() {
        let descriptors = workspace_descriptors();
        assert_eq!(descriptors.len(), WorkspaceId::all().len());
        let mut ids = std::collections::BTreeSet::new();
        for d in &descriptors {
            assert!(ids.insert(format!("{:?}", d.id)));
            assert!(!d.title.is_empty());
            assert!(
                matches!(
                    d.status_label.as_str(),
                    "built" | "design-only" | "prototype"
                ),
                "unexpected status label {}",
                d.status_label
            );
            assert!(!d.available_actions.is_empty());
        }
        let surface = descriptors
            .iter()
            .find(|d| d.id == WorkspaceId::SurfaceDesign)
            .unwrap();
        assert_eq!(surface.status_label, "design-only");
    }

    #[test]
    fn workspace_state_round_trips_and_refuses_bad_values() {
        let mut state = WorkspaceState::default();
        state.set_active(WorkspaceId::StructuralResults);
        state.part_document_path = Some("cases/demo/doc.json".into());
        state.selected_material = Some("Al 7075-T6".into());
        state.structural_results.averaging = "nodal_averaged".into();
        state.structural_results.probe_node = Some(12);
        state.expanded_tree_nodes.push("part-0001".into());
        let json = state.to_json_pretty().unwrap();
        let back = WorkspaceState::from_json_str(&json).unwrap();
        assert_eq!(back, state);

        let mut bad = state.clone();
        bad.structural_results.deformation_scale = -2.0;
        assert!(bad.validate().unwrap_err().contains("deformation_scale"));
        bad = state.clone();
        bad.schema_version = "bb-ui-workspace/9".into();
        assert!(bad.validate().is_err());
        assert!(WorkspaceState::from_json_str(
            r#"{"schema_version":"bb-ui-workspace/9","active":"part_design"}"#
        )
        .is_err());
        let unknown = r#"{"schema_version":"bb-ui-workspace/1","active":"part_design","bogus":true}"#;
        assert!(WorkspaceState::from_json_str(unknown).is_err());
    }

    #[test]
    fn analysis_status_detects_stale_geometry_and_setup() {
        let mut status = AnalysisStatus::Current {
            geometry_hash: "g1".into(),
            setup_hash: "s1".into(),
        };
        status.invalidate_if_changed("g1", "s1");
        assert!(!status.is_stale());
        status.invalidate_if_changed("g2", "s1");
        assert!(status.is_stale());

        let mut status2 = AnalysisStatus::Current {
            geometry_hash: "g1".into(),
            setup_hash: "s1".into(),
        };
        status2.invalidate_if_changed("g1", "s2");
        assert!(status2.is_stale());

        // Bidirectional: edit flips Current -> stale and revert flips back;
        // unchanged hashes never flip.
        let mut status3 = AnalysisStatus::Current {
            geometry_hash: "g1".into(),
            setup_hash: "s1".into(),
        };
        status3.invalidate_if_changed("g1", "s1");
        assert!(!status3.is_stale());
        status3.invalidate_if_changed("g1", "s2");
        assert!(status3.is_stale());
        status3.invalidate_if_changed("g1", "s2");
        assert!(status3.is_stale());
        status3.invalidate_if_changed("g1", "s1");
        assert!(!status3.is_stale());
        assert!(matches!(
            status3,
            AnalysisStatus::Current { ref geometry_hash, ref setup_hash }
                if geometry_hash == "g1" && setup_hash == "s1"
        ));
        status3.invalidate_if_changed("g2", "s1");
        assert!(status3.is_stale());
        status3.invalidate_if_changed("g1", "s1");
        assert!(!status3.is_stale());
    }

    #[test]
    fn topology_selection_assigns_and_tracks_resolution() {
        let mut sel = CadTopologySelectionState::default();
        assert!(sel.assign_name("FixedSupport_01").is_err());
        sel.select(TopologyEntityKind::Face, "F0", false);
        sel.select(TopologyEntityKind::Face, "F3", true);
        assert_eq!(sel.active_items.len(), 2);
        sel.assign_name("FixedSupport_01").unwrap();
        assert_eq!(sel.named_selections[0].status, SelectionResolveStatus::Resolved);
        assert!(sel.mark_resolution("FixedSupport_01", SelectionResolveStatus::Lost));
        assert_eq!(sel.named_selections[0].status, SelectionResolveStatus::Lost);
        assert!(sel.named_selections[0].kernel_id.is_none());
        sel.clear();
        assert!(sel.active_items.is_empty());
    }

    #[test]
    fn assign_name_refuses_silent_overwrite_of_resolved_selection() {
        let mut sel = CadTopologySelectionState::default();
        sel.select(TopologyEntityKind::Face, "F7", false);
        sel.assign_name("FixedSupport_01").unwrap();
        // Same entity again: fine. Different entity: refused, unchanged.
        sel.assign_name("FixedSupport_01").unwrap();
        sel.select(TopologyEntityKind::Face, "F9", false);
        let err = sel.assign_name("FixedSupport_01").unwrap_err();
        assert!(err.contains("selection_name_overwrite_refused"), "{err}");
        assert_eq!(
            sel.named_selections[0].kernel_id.as_deref(),
            Some("F7"),
            "refused overwrite must not rebind"
        );
        // Explicit confirmation rebinds.
        sel.assign_name_confirmed("FixedSupport_01").unwrap();
        assert_eq!(sel.named_selections[0].kernel_id.as_deref(), Some("F9"));
        // Re-picking a Lost name needs no confirmation.
        assert!(sel.mark_resolution("FixedSupport_01", SelectionResolveStatus::Lost));
        sel.select(TopologyEntityKind::Face, "F7", false);
        sel.assign_name("FixedSupport_01").unwrap();
        assert_eq!(sel.named_selections[0].status, SelectionResolveStatus::Resolved);
    }

    #[test]
    fn apply_rebind_resolutions_updates_status_and_kernel_id() {
        use blackbird_cad::document::NameResolution;
        let mut sel = CadTopologySelectionState::default();
        sel.select(TopologyEntityKind::Face, "F1", false);
        sel.assign_name("support").unwrap();
        sel.select(TopologyEntityKind::Face, "F2", false);
        sel.assign_name("load").unwrap();
        sel.select(TopologyEntityKind::Edge, "E1", false);
        sel.assign_name("tip_edge").unwrap();
        let face_resolutions = vec![
            NameResolution::Resolved {
                name: "support".into(),
                rebuild_id: "F7".into(),
                score: 0.0,
            },
            NameResolution::Ambiguous {
                name: "load".into(),
                candidates: vec!["F7".into()],
            },
            // A face resolution must not touch the edge selection of a
            // different kind even if names collide in a hand-edited store.
            NameResolution::Lost {
                name: "tip_edge".into(),
                reason: "gone".into(),
            },
        ];
        let edge_resolutions = vec![NameResolution::Resolved {
            name: "tip_edge".into(),
            rebuild_id: "E9".into(),
            score: 0.0,
        }];
        sel.apply_rebind_resolutions(&face_resolutions, &edge_resolutions);
        let by_name = |n: &str| sel.named_selections.iter().find(|s| s.name == n).unwrap();
        assert_eq!(by_name("support").status, SelectionResolveStatus::Resolved);
        assert_eq!(by_name("support").kernel_id.as_deref(), Some("F7"));
        assert_eq!(by_name("load").status, SelectionResolveStatus::Ambiguous);
        assert!(by_name("load").kernel_id.is_none());
        assert_eq!(by_name("tip_edge").status, SelectionResolveStatus::Resolved);
        assert_eq!(by_name("tip_edge").kernel_id.as_deref(), Some("E9"));
    }

    #[test]
    fn boundary_condition_creation_validates_selection_status_kind_and_load() {
        let mut sel = CadTopologySelectionState::default();
        sel.select(TopologyEntityKind::Face, "Face_A", false);
        sel.assign_name("FixedSupport_01").unwrap();
        sel.select(TopologyEntityKind::Edge, "Edge_B", false);
        sel.assign_name("TipEdge_01").unwrap();

        let sup = sel
            .create_boundary_condition(
                "BaseFix",
                "FixedSupport_01",
                BoundaryConditionKind::FixedSupport,
                None,
                None,
            )
            .unwrap();
        assert_eq!(sup.selection_name, "FixedSupport_01");

        let load = sel
            .create_boundary_condition(
                "TopPress",
                "FixedSupport_01",
                BoundaryConditionKind::UniformPressure,
                Some(2500.0),
                None,
            )
            .unwrap();
        assert_eq!(load.magnitude, Some(2500.0));

        // Wrong kind: pressure on an edge.
        assert!(sel
            .create_boundary_condition(
                "BadPress",
                "TipEdge_01",
                BoundaryConditionKind::UniformPressure,
                Some(100.0),
                None,
            )
            .unwrap_err()
            .contains("Face"));

        // Unknown selection.
        assert!(sel
            .create_boundary_condition(
                "UnknownSel",
                "MissingFace",
                BoundaryConditionKind::FixedSupport,
                None,
                None,
            )
            .unwrap_err()
            .contains("unknown persistent selection"));

        // Ambiguous & Lost selections blocked.
        sel.mark_resolution("FixedSupport_01", SelectionResolveStatus::Ambiguous);
        assert!(sel
            .create_boundary_condition(
                "Amb",
                "FixedSupport_01",
                BoundaryConditionKind::FixedSupport,
                None,
                None,
            )
            .unwrap_err()
            .contains("Ambiguous"));
        sel.mark_resolution("FixedSupport_01", SelectionResolveStatus::Lost);
        assert!(sel
            .create_boundary_condition(
                "Lost",
                "FixedSupport_01",
                BoundaryConditionKind::FixedSupport,
                None,
                None,
            )
            .unwrap_err()
            .contains("Lost"));

        // Invalid load magnitude / direction.
        assert!(sel
            .create_boundary_condition(
                "ZeroForce",
                "TipEdge_01",
                BoundaryConditionKind::TotalForce,
                Some(0.0),
                Some([0.0, -1.0, 0.0]),
            )
            .unwrap_err()
            .contains("non-zero"));
        assert!(sel
            .create_boundary_condition(
                "ZeroDir",
                "TipEdge_01",
                BoundaryConditionKind::TotalForce,
                Some(10.0),
                Some([0.0, 0.0, 0.0]),
            )
            .unwrap_err()
            .contains("non-zero"));
    }
}
