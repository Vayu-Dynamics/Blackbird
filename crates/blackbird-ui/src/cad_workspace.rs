//! Milestone 8: headless CAD/CAE workspace model for the UI.
//!
//! This is a UI data model only: it describes the additive CAD/CAE
//! workspaces and holds selection state; it performs no geometry, meshing or
//! solver work. Actions are library/CLI-equivalent identifiers for the UI
//! shell to dispatch. The pre-existing shell workspace/action-registry model
//! lives unchanged in `crate::workspace`.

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
}
