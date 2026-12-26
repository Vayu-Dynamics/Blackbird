// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics). All Rights Reserved.
// Use of this file is governed by the Project Blackbird License Agreement in LICENSE.txt
// (https://github.com/Vayu-Dynamics/Blackbird), unless a separate written license from
// Kalpajit Bepary or Vayu Dynamics governs your use.

/*
    Technical Specification — End-to-End CAD-to-FEA Structural Workflow.

    Stage pipeline (`WorkflowStage::ORDER`):
    - ValidateConfig -> RecomputeExact -> VolumeMesh -> FaceAssociation -> Material ->
      BoundaryConditions -> Solve -> Equilibrium -> FailureAssessment -> ResultPersistence.
    - Consistent nodal forces integrate `TotalForce`, `UniformPressure`, and `Traction`
      over `Tri3`/`Quad4` boundary groups and verify both force and moment equilibrium.
    - `run_structural_workflow_with_ledger` records the exact failing stage at the raise
      site; earlier stages remain `Completed` and later stages remain `Pending`.
*/

//! One integrated engineering workflow: exact CAD -> Gmsh volume mesh ->
//! material -> supports and loads on mapped CAD faces -> linear static solve
//! -> failure/factor-of-safety assessment -> persisted results.
//!
//! Every stage consumes the real output of the previous one. A missing kernel,
//! Gmsh, material, face mapping or non-equilibrium solution stops the workflow
//! with a named error; nothing is fabricated or silently substituted.

use std::path::{Path, PathBuf};

use blackbird_cad::document::{CadDocument, CadOperation, DocumentError, NameResolution};
use blackbird_cad::document_kernel::{
    AnalysisRecord, EngineeringModel, ExactRecomputeReport, MeshSettings, StructuralSetup,
    SurfaceLoadKind, ENGINEERING_SCHEMA_VERSION,
};
use blackbird_cad::kernel::{GeometryKernel, KernelTopology};
use blackbird_core::cancel::CancelToken;
use blackbird_core::scene::CURRENT_SCHEMA_VERSION;
use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::assemble::{ConstraintPreset, PointLoad};
use crate::failure::{
    assess_failure, ElementStressDemand, FailureError, FailurePolicy, FailureReport,
};
use crate::material::{load_material, MaterialError};
use crate::mesh::MeshError;
use crate::recover::{
    run_struct_scene, RecoverError, StructAnalysisKind, StructRunOutput, StructScene,
};
use crate::step_mesh::{
    generate_volume_mesh_from_step_cancellable, integrate_surface_load,
    map_cad_faces_to_surface_groups, surface_area, FaceMeshBinding, StepVolumeMesh, SurfaceLoad,
    DEFAULT_MESH_TIMEOUT,
};

#[derive(Debug, Error)]
pub enum WorkflowError {
    #[error(transparent)]
    Document(#[from] DocumentError),
    #[error(transparent)]
    Mesh(#[from] MeshError),
    #[error(transparent)]
    Material(#[from] MaterialError),
    #[error(transparent)]
    Recover(#[from] RecoverError),
    #[error(transparent)]
    Failure(#[from] FailureError),
    #[error("workflow needs an engineering model with {0}")]
    MissingConfig(&'static str),
    #[error("persistent face name '{name}' could not be resolved: {reason}")]
    UnresolvedFace { name: String, reason: String },
    #[error("boundary condition targets an empty node set for face '{face}'")]
    EmptyFaceNodes { face: String },
    #[error("force face load direction must be finite and non-zero (got {0:?})")]
    BadLoadDirection([f64; 3]),
    #[error("surface load on face '{name}' is invalid: {reason}")]
    InvalidLoad { name: String, reason: String },
    #[error("solution is not in moment equilibrium: residual {residual:?} N*m exceeds tolerance {tolerance:.3e} N*m (reactions {reaction:?} N*m, applied {applied:?} N*m)")]
    NotInMomentEquilibrium {
        residual: [f64; 3],
        reaction: [f64; 3],
        applied: [f64; 3],
        tolerance: f64,
    },
    #[error("solution is not in equilibrium: residual {residual:?} N exceeds tolerance {tolerance:.3e} N (reactions {reaction:?} N, applied {applied:?} N)")]
    NotInEquilibrium {
        residual: [f64; 3],
        reaction: [f64; 3],
        applied: [f64; 3],
        tolerance: f64,
    },
    #[error("I/O error writing workflow results '{path}': {source}")]
    Io {
        path: String,
        #[source]
        source: std::io::Error,
    },
    #[error("invalid workflow results '{path}': {reason}")]
    InvalidResults { path: String, reason: String },
}

/// Ordered stages of one integrated structural workflow run.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq, Hash)]
#[serde(rename_all = "kebab-case")]
pub enum WorkflowStage {
    ValidateConfig,
    RecomputeExact,
    VolumeMesh,
    FaceAssociation,
    Material,
    BoundaryConditions,
    Solve,
    Equilibrium,
    FailureAssessment,
    ResultPersistence,
}

impl WorkflowStage {
    /// Every stage in execution order.
    pub const ORDER: [WorkflowStage; 10] = [
        Self::ValidateConfig,
        Self::RecomputeExact,
        Self::VolumeMesh,
        Self::FaceAssociation,
        Self::Material,
        Self::BoundaryConditions,
        Self::Solve,
        Self::Equilibrium,
        Self::FailureAssessment,
        Self::ResultPersistence,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::ValidateConfig => "validate_config",
            Self::RecomputeExact => "recompute_exact",
            Self::VolumeMesh => "volume_mesh",
            Self::FaceAssociation => "face_association",
            Self::Material => "material",
            Self::BoundaryConditions => "boundary_conditions",
            Self::Solve => "solve",
            Self::Equilibrium => "equilibrium",
            Self::FailureAssessment => "failure_assessment",
            Self::ResultPersistence => "result_persistence",
        }
    }
}

/// State of one workflow stage. A stage moves
/// Pending -> Running -> Completed or Failed; it never returns to Pending and
/// a stage after a failed one stays Pending.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "kebab-case")]
pub enum StageState {
    Pending,
    Running,
    Completed,
    Failed,
}

/// One stage's recorded state in the workflow ledger.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct StageRecord {
    pub stage: WorkflowStage,
    pub state: StageState,
    pub detail: Option<String>,
}

/// Ordered ledger of every workflow stage. Records are kept in
/// WorkflowStage::ORDER; starting, completing or failing a stage never marks
/// an earlier or later stage complete.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct StageTracker {
    records: Vec<StageRecord>,
}

impl Default for StageTracker {
    fn default() -> Self {
        Self::new()
    }
}

impl StageTracker {
    pub fn new() -> Self {
        Self {
            records: WorkflowStage::ORDER
                .iter()
                .map(|&stage| StageRecord {
                    stage,
                    state: StageState::Pending,
                    detail: None,
                })
                .collect(),
        }
    }

    fn index(&self, stage: WorkflowStage) -> usize {
        WorkflowStage::ORDER
            .iter()
            .position(|&s| s == stage)
            .expect("stage is in ORDER")
    }

    /// Transitions the stage to Running. Refuses (returns false) when an
    /// earlier stage is not yet Completed or this stage was already
    /// completed/failed.
    pub fn start(&mut self, stage: WorkflowStage) -> bool {
        let idx = self.index(stage);
        if self.records[..idx]
            .iter()
            .any(|r| r.state != StageState::Completed)
            || self.records[idx].state != StageState::Pending
        {
            return false;
        }
        self.records[idx].state = StageState::Running;
        true
    }

    /// Marks a Running stage Completed with an optional measured detail.
    pub fn complete(&mut self, stage: WorkflowStage, detail: Option<String>) -> bool {
        let idx = self.index(stage);
        if self.records[idx].state != StageState::Running {
            return false;
        }
        self.records[idx].state = StageState::Completed;
        self.records[idx].detail = detail;
        true
    }

    /// Marks the named stage Failed. Later stages stay Pending.
    pub fn fail(&mut self, stage: WorkflowStage, detail: impl Into<String>) -> bool {
        let idx = self.index(stage);
        if matches!(
            self.records[idx].state,
            StageState::Completed | StageState::Failed
        ) {
            return false;
        }
        self.records[idx].state = StageState::Failed;
        self.records[idx].detail = Some(detail.into());
        true
    }

    pub fn records(&self) -> &[StageRecord] {
        &self.records
    }

    pub fn completed_stages(&self) -> Vec<WorkflowStage> {
        self.records
            .iter()
            .filter(|r| r.state == StageState::Completed)
            .map(|r| r.stage)
            .collect()
    }

    pub fn failed_stage(&self) -> Option<WorkflowStage> {
        self.records
            .iter()
            .find(|r| r.state == StageState::Failed)
            .map(|r| r.stage)
    }
}

/// Failure wrapper carrying the exact [`WorkflowStage`] where the error was
/// raised plus the full stage ledger snapshot (earlier stages `Completed`,
/// failing stage `Failed`, later stages `Pending`).
#[derive(Debug, Error)]
#[error("workflow failed at stage {stage:?}: {error}")]
pub struct WorkflowStageError {
    pub stage: WorkflowStage,
    #[source]
    pub error: WorkflowError,
    pub stages: Vec<StageRecord>,
}

impl WorkflowStageError {
    fn from_tracker(mut tracker: StageTracker, stage: WorkflowStage, error: WorkflowError) -> Self {
        tracker.fail(stage, error.to_string());
        Self {
            stage,
            error,
            stages: tracker.records().to_vec(),
        }
    }
}

impl WorkflowError {
    /// Names the workflow stage an error belongs to. This classifies the error
    /// kind; it never reports a later stage than the one that raised it.
    pub fn failing_stage(&self) -> WorkflowStage {
        match self {
            WorkflowError::MissingConfig(_) => WorkflowStage::ValidateConfig,
            WorkflowError::Mesh(_) => WorkflowStage::FaceAssociation,
            WorkflowError::Material(_) => WorkflowStage::Material,
            WorkflowError::UnresolvedFace { .. }
            | WorkflowError::EmptyFaceNodes { .. }
            | WorkflowError::BadLoadDirection(_)
            | WorkflowError::InvalidLoad { .. } => WorkflowStage::BoundaryConditions,
            WorkflowError::Recover(_) => WorkflowStage::Solve,
            WorkflowError::NotInEquilibrium { .. }
            | WorkflowError::NotInMomentEquilibrium { .. } => WorkflowStage::Equilibrium,
            WorkflowError::Failure(_) => WorkflowStage::FailureAssessment,
            WorkflowError::Document(_)
            | WorkflowError::Io { .. }
            | WorkflowError::InvalidResults { .. } => WorkflowStage::ResultPersistence,
        }
    }
}

/// Outputs of one complete workflow run.
#[derive(Debug, Clone)]
pub struct WorkflowReport {
    pub exact: ExactRecomputeReport,
    pub mesh: StepVolumeMesh,
    pub face_bindings: Vec<FaceMeshBinding>,
    /// Persistent face name -> kernel face id used for the boundary conditions.
    pub resolved_faces: Vec<(String, usize)>,
    pub run: StructRunOutput,
    pub failure: FailureReport,
    pub results_path: PathBuf,
    /// Ordered stage ledger of this run; on a successful run every stage is
    /// Completed in WorkflowStage::ORDER.
    pub stages: Vec<StageRecord>,
}

/// Schema tag of the saved workflow results file (`results.json`).
pub const WORKFLOW_RESULTS_SCHEMA: &str = "bb-workflow-results/1";

/// Full saved output of [`run_structural_workflow`].
///
/// This is the on-disk contract read by the UI results view and by any tool
/// that needs the real mesh, displacements, element stresses and failure
/// assessment of a finished analysis.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WorkflowResults {
    pub schema_version: String,
    pub scene: StructScene,
    pub run: StructRunOutput,
    pub failure: FailureReport,
    pub face_bindings: Vec<FaceMeshBinding>,
}

impl WorkflowResults {
    /// Loads a results file and checks its schema tag. A file with another
    /// schema or invalid JSON is refused by name; nothing is defaulted.
    pub fn load(path: &Path) -> Result<Self, WorkflowError> {
        let text = std::fs::read_to_string(path).map_err(|source| WorkflowError::Io {
            path: path.display().to_string(),
            source,
        })?;
        let parsed: Self =
            serde_json::from_str(&text).map_err(|e| WorkflowError::InvalidResults {
                path: path.display().to_string(),
                reason: format!("JSON parse failed: {e}"),
            })?;
        if parsed.schema_version != WORKFLOW_RESULTS_SCHEMA {
            return Err(WorkflowError::InvalidResults {
                path: path.display().to_string(),
                reason: format!(
                    "unsupported schema '{}' (expected '{WORKFLOW_RESULTS_SCHEMA}')",
                    parsed.schema_version
                ),
            });
        }
        Ok(parsed)
    }

    /// Writes the results file with a trailing newline.
    pub fn save(&self, path: &Path) -> Result<(), WorkflowError> {
        let mut text = serde_json::to_string_pretty(self).map_err(|e| WorkflowError::Io {
            path: path.display().to_string(),
            source: std::io::Error::other(e),
        })?;
        text.push('\n');
        std::fs::write(path, text).map_err(|source| WorkflowError::Io {
            path: path.display().to_string(),
            source,
        })
    }
}

/// The bracket model used by the integrated workflow and the results view.
pub struct BracketModel {
    pub document: CadDocument,
    pub part_id: String,
}

/// Validated parametric dimensions for the L-shaped mechanical mounting
/// bracket (SI metres). Built from an actual closed 2D L-profile extrusion
/// plus mounting-hole features, never a hard-coded triangle mesh.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct LBracketParams {
    pub base_length_m: f64,
    pub base_width_m: f64,
    pub base_thickness_m: f64,
    pub wall_height_m: f64,
    pub wall_thickness_m: f64,
    pub hole_diameter_m: f64,
    pub hole_count: usize,
    pub edge_clearance_m: f64,
    pub material: String,
    pub mesh_size_m: f64,
    pub load_magnitude_n: f64,
}

impl Default for LBracketParams {
    fn default() -> Self {
        Self {
            base_length_m: 0.080,
            base_width_m: 0.040,
            base_thickness_m: 0.010,
            wall_height_m: 0.050,
            wall_thickness_m: 0.010,
            hole_diameter_m: 0.008,
            hole_count: 2,
            edge_clearance_m: 0.008,
            material: "Al 7075-T6".into(),
            mesh_size_m: 0.004,
            load_magnitude_n: 150.0,
        }
    }
}

impl LBracketParams {
    pub fn validate(&self) -> Result<(), WorkflowError> {
        for (name, val) in [
            ("base_length_m", self.base_length_m),
            ("base_width_m", self.base_width_m),
            ("base_thickness_m", self.base_thickness_m),
            ("wall_height_m", self.wall_height_m),
            ("wall_thickness_m", self.wall_thickness_m),
            ("hole_diameter_m", self.hole_diameter_m),
            ("edge_clearance_m", self.edge_clearance_m),
            ("mesh_size_m", self.mesh_size_m),
            ("load_magnitude_n", self.load_magnitude_n),
        ] {
            if !val.is_finite() || val <= 0.0 {
                return Err(WorkflowError::MissingConfig(match name {
                    "base_length_m" => "positive finite base_length_m",
                    "base_width_m" => "positive finite base_width_m",
                    "base_thickness_m" => "positive finite base_thickness_m",
                    "wall_height_m" => "positive finite wall_height_m",
                    "wall_thickness_m" => "positive finite wall_thickness_m",
                    "hole_diameter_m" => "positive finite hole_diameter_m",
                    "edge_clearance_m" => "positive finite edge_clearance_m",
                    "mesh_size_m" => "positive finite mesh_size_m",
                    _ => "positive finite load_magnitude_n",
                }));
            }
        }
        if self.wall_thickness_m >= self.base_length_m {
            return Err(WorkflowError::MissingConfig(
                "wall_thickness_m strictly smaller than base_length_m",
            ));
        }
        if self.wall_height_m <= self.base_thickness_m {
            return Err(WorkflowError::MissingConfig(
                "wall_height_m strictly larger than base_thickness_m",
            ));
        }
        if self.hole_count == 0 {
            return Err(WorkflowError::MissingConfig("at least one mounting hole"));
        }
        let avail_span = self.base_width_m - 2.0 * self.edge_clearance_m;
        if avail_span < self.hole_diameter_m {
            return Err(WorkflowError::MissingConfig(
                "base_width_m wide enough for edge_clearance_m and hole_diameter_m",
            ));
        }
        if self.material.trim().is_empty() {
            return Err(WorkflowError::MissingConfig("non-empty material name"));
        }
        Ok(())
    }

    /// Closed 6-vertex L-section polygon in the XY plane (SI metres).
    pub fn profile_xy(&self) -> Vec<[f64; 2]> {
        vec![
            [0.0, 0.0],
            [self.base_length_m, 0.0],
            [self.base_length_m, self.base_thickness_m],
            [self.wall_thickness_m, self.base_thickness_m],
            [self.wall_thickness_m, self.wall_height_m],
            [0.0, self.wall_height_m],
        ]
    }
}

/// Builds the parametric L-bracket [`CadDocument`] without invoking an external
/// kernel (useful for headless editing, UI previews, and persistence tests).
pub fn build_l_bracket_document_preview(
    params: &LBracketParams,
) -> Result<BracketModel, WorkflowError> {
    params.validate()?;
    let mut doc = CadDocument::new("l-bracket-parametric");
    let part = doc.add_part("LBracket");
    let base = doc.add_feature(
        &part,
        "LProfileExtrude",
        CadOperation::Extrude {
            polygon_xy: params.profile_xy(),
            depth_m: params.base_width_m,
            symmetric: false,
        },
        vec![],
    )?;

    let usable_x = params.base_length_m - params.wall_thickness_m;
    let hole_x = params.wall_thickness_m + usable_x * 0.5;
    for i in 0..params.hole_count {
        let y = if params.hole_count == 1 {
            params.base_width_m * 0.5
        } else {
            let step = (params.base_width_m - 2.0 * params.edge_clearance_m)
                / (params.hole_count as f64 - 1.0);
            params.edge_clearance_m + step * i as f64
        };
        doc.add_feature(
            &part,
            format!("MountingHole_{}", i + 1),
            CadOperation::HoleAt {
                center_xy_m: [hole_x, y],
                diameter_m: params.hole_diameter_m,
                depth_m: params.base_thickness_m,
                through_all: true,
            },
            vec![base.clone()],
        )?;
    }

    doc.set_engineering_model(EngineeringModel {
        schema_version: ENGINEERING_SCHEMA_VERSION.into(),
        material: Some(params.material.clone()),
        mesh: Some(MeshSettings {
            global_size_m: params.mesh_size_m,
            min_size_m: Some(params.mesh_size_m * 0.5),
            max_size_m: Some(params.mesh_size_m * 1.5),
            element_family: "tet4".into(),
        }),
        structural: Some(StructuralSetup {
            fixed_face_names: vec!["FixedSupport_01".into()],
            force_face_name: Some("LoadFace_01".into()),
            force_direction: [0.0, -1.0, 0.0],
            force_magnitude_n: params.load_magnitude_n,
            face_loads: Vec::new(),
        }),
        last_analysis: None,
    })?;
    Ok(BracketModel {
        document: doc,
        part_id: part,
    })
}

/// Builds the parametric L-bracket and anchors `FixedSupport_01` (outer wall
/// face `x = 0`) and `LoadFace_01` (distal base face `x = base_length_m`)
/// against real exact-kernel topology.
pub fn build_l_bracket_document(
    params: &LBracketParams,
    kernel: &dyn GeometryKernel,
    cad_dir: &Path,
    cancel: &CancelToken,
) -> Result<BracketModel, WorkflowError> {
    let mut model = build_l_bracket_document_preview(params)?;
    let first = model.document.recompute_exact(
        &model.part_id,
        kernel,
        &cad_dir.join("lbracket-init"),
        cancel,
    )?;
    let topology = first.topology.as_ref().ok_or(WorkflowError::MissingConfig(
        "kernel topology for L-bracket",
    ))?;
    let base_feature_id = model
        .document
        .parts
        .first()
        .and_then(|p| p.features.first())
        .map(|f| f.id.clone())
        .ok_or(WorkflowError::MissingConfig("base L-profile feature"))?;
    let fixed_face = topology
        .faces
        .iter()
        .find(|f| f.centroid_m[0].abs() < 1e-6)
        .map(|f| f.kernel_id)
        .ok_or(WorkflowError::MissingConfig(
            "FixedSupport_01 face at x = 0",
        ))?;
    let load_face = topology
        .faces
        .iter()
        .find(|f| (f.centroid_m[0] - params.base_length_m).abs() < 1e-6)
        .map(|f| f.kernel_id)
        .ok_or(WorkflowError::MissingConfig(
            "LoadFace_01 face at x = base_length_m",
        ))?;
    model.document.anchor_exact_face_by_id(
        "FixedSupport_01",
        topology,
        fixed_face,
        Some(base_feature_id.clone()),
    )?;
    model.document.anchor_exact_face_by_id(
        "LoadFace_01",
        topology,
        load_face,
        Some(base_feature_id),
    )?;
    Ok(model)
}

/// Builds the standard bracket document: an 80 x 40 x 10 mm plate with one
/// 10 mm through hole, persistent end faces anchored from a first exact
/// recompute, and the aluminium / 4 mm mesh / 120 N setup stored in the
/// document's engineering model.
///
/// This is only model construction. The analysis runs through
/// [`run_structural_workflow`], which is the single verified pipeline.
pub fn build_bracket_document(
    kernel: &dyn GeometryKernel,
    cad_dir: &Path,
    cancel: &CancelToken,
) -> Result<BracketModel, WorkflowError> {
    let mut doc = CadDocument::new("bracket-demo");
    let part = doc.add_part("Bracket");
    let base = doc.add_feature(
        &part,
        "Plate",
        CadOperation::Extrude {
            polygon_xy: vec![[0.0, 0.0], [0.08, 0.0], [0.08, 0.04], [0.0, 0.04]],
            depth_m: 0.01,
            symmetric: false,
        },
        vec![],
    )?;
    let first = doc.recompute_exact(&part, kernel, &cad_dir.join("cad-first"), cancel)?;
    let topology = first.topology.as_ref().ok_or(WorkflowError::MissingConfig(
        "kernel topology for the bracket plate",
    ))?;
    let fixed_face = topology
        .faces
        .iter()
        .find(|f| f.centroid_m[0].abs() < 1e-6)
        .map(|f| f.kernel_id)
        .ok_or(WorkflowError::MissingConfig(
            "fixed-end face at x = 0 on the bracket plate",
        ))?;
    let load_face = topology
        .faces
        .iter()
        .find(|f| (f.centroid_m[0] - 0.08).abs() < 1e-6)
        .map(|f| f.kernel_id)
        .ok_or(WorkflowError::MissingConfig(
            "load-end face at x = 80 mm on the bracket plate",
        ))?;
    doc.anchor_exact_face_by_id("fixed_end", topology, fixed_face, Some(base.clone()))?;
    doc.anchor_exact_face_by_id("load_end", topology, load_face, Some(base.clone()))?;
    doc.add_feature(
        &part,
        "MountingHole",
        CadOperation::HoleAt {
            center_xy_m: [0.04, 0.02],
            diameter_m: 0.01,
            depth_m: 0.01,
            through_all: true,
        },
        vec![base],
    )?;
    doc.set_engineering_model(EngineeringModel {
        schema_version: ENGINEERING_SCHEMA_VERSION.into(),
        material: Some("Al 7075-T6".into()),
        mesh: Some(MeshSettings {
            global_size_m: 0.004,
            min_size_m: Some(0.002),
            max_size_m: Some(0.006),
            element_family: "tet4".into(),
        }),
        structural: Some(StructuralSetup {
            fixed_face_names: vec!["fixed_end".into()],
            force_face_name: Some("load_end".into()),
            force_direction: [0.0, -1.0, 0.0],
            force_magnitude_n: 120.0,
            face_loads: Vec::new(),
        }),
        last_analysis: None,
    })?;
    Ok(BracketModel {
        document: doc,
        part_id: part,
    })
}

fn name_to_kernel_face(exact: &ExactRecomputeReport, name: &str) -> Result<usize, WorkflowError> {
    for resolution in &exact.names {
        if let NameResolution::Resolved {
            name: n,
            rebuild_id,
            ..
        } = resolution
        {
            if n == name {
                let id = rebuild_id
                    .strip_prefix('F')
                    .and_then(|s| s.parse::<usize>().ok())
                    .ok_or_else(|| WorkflowError::UnresolvedFace {
                        name: name.to_string(),
                        reason: format!("kernel rebuild id '{rebuild_id}' is not a face id"),
                    })?;
                return Ok(id);
            }
        }
    }
    let reason = exact
        .names
        .iter()
        .find_map(|r| match r {
            NameResolution::Ambiguous { name: n, candidates } if n == name => Some(format!(
                "name is ambiguous between kernel faces {candidates:?}; reassign the name"
            )),
            NameResolution::Lost { name: n, reason } if n == name => Some(reason.clone()),
            _ => None,
        })
        .unwrap_or_else(|| {
            format!(
                "no stored persistent name '{name}'; anchor it with CadDocument::anchor_exact_face_by_id"
            )
        });
    Err(WorkflowError::UnresolvedFace {
        name: name.to_string(),
        reason,
    })
}

/// Runs the complete bracket-style workflow on one document part.
///
/// The document must carry an [`EngineeringModel`] with a material name, mesh
/// settings and structural setup (fixed faces, optional force face). On
/// success the last-analysis record is written into the document and results
/// are saved to `out_dir/results.json`.
pub fn run_structural_workflow(
    doc: &mut CadDocument,
    part_id: &str,
    kernel: &dyn GeometryKernel,
    out_dir: &Path,
    materials_dir: Option<&Path>,
    cancel: &CancelToken,
) -> Result<WorkflowReport, WorkflowError> {
    run_structural_workflow_with_ledger(doc, part_id, kernel, out_dir, materials_dir, cancel)
        .map_err(|e| e.error)
}

/// Same workflow as [`run_structural_workflow`], except errors capture the
/// exact [`WorkflowStage`] at the raise site together with the full stage
/// ledger (Phase Six).
#[allow(clippy::result_large_err)]
pub fn run_structural_workflow_with_ledger(
    doc: &mut CadDocument,
    part_id: &str,
    kernel: &dyn GeometryKernel,
    out_dir: &Path,
    materials_dir: Option<&Path>,
    cancel: &CancelToken,
) -> Result<WorkflowReport, WorkflowStageError> {
    let mut tracker = StageTracker::new();
    tracker.start(WorkflowStage::ValidateConfig);

    let engineering = match doc.engineering.clone() {
        Some(e) => e,
        None => {
            return Err(WorkflowStageError::from_tracker(
                tracker,
                WorkflowStage::ValidateConfig,
                WorkflowError::MissingConfig("material, mesh and structural setup"),
            ));
        }
    };
    if let Err(err) = engineering.validate() {
        return Err(WorkflowStageError::from_tracker(
            tracker,
            WorkflowStage::ValidateConfig,
            WorkflowError::Document(err),
        ));
    }
    let material_name = match engineering.material.clone() {
        Some(m) => m,
        None => {
            return Err(WorkflowStageError::from_tracker(
                tracker,
                WorkflowStage::ValidateConfig,
                WorkflowError::MissingConfig("a material assignment"),
            ));
        }
    };
    let mesh_settings = match engineering.mesh.clone() {
        Some(m) => m,
        None => {
            return Err(WorkflowStageError::from_tracker(
                tracker,
                WorkflowStage::ValidateConfig,
                WorkflowError::MissingConfig("mesh settings"),
            ));
        }
    };
    let structural = match engineering.structural.clone() {
        Some(s) => s,
        None => {
            return Err(WorkflowStageError::from_tracker(
                tracker,
                WorkflowStage::ValidateConfig,
                WorkflowError::MissingConfig("structural boundary conditions"),
            ));
        }
    };
    if structural.fixed_face_names.is_empty() {
        return Err(WorkflowStageError::from_tracker(
            tracker,
            WorkflowStage::ValidateConfig,
            WorkflowError::MissingConfig("at least one fixed-support face"),
        ));
    }
    if let Err(source) = std::fs::create_dir_all(out_dir) {
        return Err(WorkflowStageError::from_tracker(
            tracker,
            WorkflowStage::ValidateConfig,
            WorkflowError::Io {
                path: out_dir.display().to_string(),
                source,
            },
        ));
    }
    tracker.complete(WorkflowStage::ValidateConfig, None);

    // 1. Exact CAD recompute through the geometry kernel.
    tracker.start(WorkflowStage::RecomputeExact);
    let cad_dir = out_dir.join("cad");
    let exact = match doc.recompute_exact(part_id, kernel, &cad_dir, cancel) {
        Ok(e) => e,
        Err(err) => {
            return Err(WorkflowStageError::from_tracker(
                tracker,
                WorkflowStage::RecomputeExact,
                WorkflowError::Document(err),
            ));
        }
    };
    let step_path = match exact.step_path.clone() {
        Some(p) => PathBuf::from(p),
        None => {
            return Err(WorkflowStageError::from_tracker(
                tracker,
                WorkflowStage::RecomputeExact,
                WorkflowError::MissingConfig("a kernel STEP output"),
            ));
        }
    };
    if exact.topology.is_none() {
        return Err(WorkflowStageError::from_tracker(
            tracker,
            WorkflowStage::RecomputeExact,
            WorkflowError::MissingConfig("kernel topology"),
        ));
    }
    tracker.complete(WorkflowStage::RecomputeExact, None);

    // 2. Real Gmsh volume mesh from the STEP solid.
    tracker.start(WorkflowStage::VolumeMesh);
    let msh_path = out_dir.join("mesh.msh");
    let volume = match generate_volume_mesh_from_step_cancellable(
        &step_path,
        &msh_path,
        mesh_settings.global_size_m,
        mesh_settings.min_size_m,
        mesh_settings.max_size_m,
        cancel,
        Some(DEFAULT_MESH_TIMEOUT),
    ) {
        Ok(v) => v,
        Err(err) => {
            return Err(WorkflowStageError::from_tracker(
                tracker,
                WorkflowStage::VolumeMesh,
                WorkflowError::Mesh(err),
            ));
        }
    };
    tracker.complete(WorkflowStage::VolumeMesh, None);

    run_structural_stages(
        doc,
        part_id,
        engineering,
        material_name,
        mesh_settings,
        structural,
        exact,
        volume,
        out_dir,
        materials_dir,
    )
    .map_err(|err| {
        let stage = err.failing_stage();
        WorkflowStageError::from_tracker(tracker, stage, err)
    })
}

/// Runs the load-mapping, solve, equilibrium, failure and persistence stages
/// (workflow steps 3-8) on an already recomputed exact shape and volume mesh.
///
/// This is the seam used by the in-process mesh-fixture test: it exercises
/// the real load integration, solver, equilibrium checks and record writing
/// without an external kernel or mesher. The public
/// [`run_structural_workflow`] is the only production entry point and always
/// obtains `exact` and `volume` from the real kernel and Gmsh.
#[allow(clippy::too_many_arguments)]
fn run_structural_stages(
    doc: &mut CadDocument,
    part_id: &str,
    engineering: EngineeringModel,
    material_name: String,
    mesh_settings: MeshSettings,
    structural: StructuralSetup,
    exact: ExactRecomputeReport,
    volume: StepVolumeMesh,
    out_dir: &Path,
    materials_dir: Option<&Path>,
) -> Result<WorkflowReport, WorkflowError> {
    std::fs::create_dir_all(out_dir).map_err(|source| WorkflowError::Io {
        path: out_dir.display().to_string(),
        source,
    })?;
    let topology: &KernelTopology = exact
        .topology
        .as_ref()
        .ok_or(WorkflowError::MissingConfig("kernel topology"))?;

    // 3. Map CAD faces to Gmsh surface groups.
    let tolerance = (mesh_settings.global_size_m * 0.05).max(1e-5);
    let bindings = map_cad_faces_to_surface_groups(&topology.faces, &volume, tolerance)?;

    let mut resolved_faces = Vec::new();
    let mut fixed_nodes: Vec<usize> = Vec::new();
    for name in &structural.fixed_face_names {
        let face_id = name_to_kernel_face(&exact, name)?;
        resolved_faces.push((name.clone(), face_id));
        let binding = bindings
            .get(&face_id)
            .ok_or_else(|| WorkflowError::UnresolvedFace {
                name: name.clone(),
                reason: format!("kernel face {face_id} has no Gmsh surface binding"),
            })?;
        let nodes = volume
            .mesh
            .node_sets
            .get(&binding.surface_group)
            .ok_or_else(|| WorkflowError::UnresolvedFace {
                name: name.clone(),
                reason: format!(
                    "Gmsh surface group '{}' has no node set",
                    binding.surface_group
                ),
            })?;
        fixed_nodes.extend(nodes.iter().copied());
    }
    fixed_nodes.sort_unstable();
    fixed_nodes.dedup();
    if fixed_nodes.is_empty() {
        return Err(WorkflowError::EmptyFaceNodes {
            face: structural.fixed_face_names.join(", "),
        });
    }

    // Explicit surface loads. Each load statement names its physical unit:
    // the legacy force_face_name contributes a TotalForce, and every typed
    // FaceLoadSpec contributes its own kind. Loads superpose on a shared
    // face, so two specs on one face add their integrated nodal forces.
    let mut surface_load_specs: Vec<(String, SurfaceLoad)> = Vec::new();
    if let Some(force_face) = &structural.force_face_name {
        let d = structural.force_direction;
        if d.iter().any(|v| !v.is_finite()) {
            return Err(WorkflowError::BadLoadDirection(d));
        }
        let len = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
        if !len.is_finite() || len <= 0.0 {
            return Err(WorkflowError::BadLoadDirection(d));
        }
        let total = [
            d[0] / len * structural.force_magnitude_n,
            d[1] / len * structural.force_magnitude_n,
            d[2] / len * structural.force_magnitude_n,
        ];
        surface_load_specs.push((force_face.clone(), SurfaceLoad::TotalForce(total)));
    }
    for spec in &structural.face_loads {
        let load = match spec.kind {
            SurfaceLoadKind::TotalForce => {
                let v = spec
                    .total_force_n
                    .ok_or_else(|| WorkflowError::InvalidLoad {
                        name: spec.face_name.clone(),
                        reason: "kind 'total_force' requires total_force_n in N".into(),
                    })?;
                SurfaceLoad::TotalForce(v)
            }
            SurfaceLoadKind::UniformPressure => {
                let p = spec.pressure_pa.ok_or_else(|| WorkflowError::InvalidLoad {
                    name: spec.face_name.clone(),
                    reason: "kind 'uniform_pressure' requires pressure_pa in Pa".into(),
                })?;
                let face_id = name_to_kernel_face(&exact, &spec.face_name)?;
                let normal = topology
                    .faces
                    .iter()
                    .find(|f| f.kernel_id == face_id)
                    .map(|f| f.normal)
                    .ok_or_else(|| WorkflowError::UnresolvedFace {
                        name: spec.face_name.clone(),
                        reason: format!("kernel face {face_id} is not in the recomputed topology"),
                    })?;
                SurfaceLoad::UniformPressure {
                    pressure_pa: p,
                    outward_normal: normal,
                }
            }
            SurfaceLoadKind::Traction => {
                let t = spec.traction_pa.ok_or_else(|| WorkflowError::InvalidLoad {
                    name: spec.face_name.clone(),
                    reason: "kind 'traction' requires traction_pa in Pa (N/m^2)".into(),
                })?;
                SurfaceLoad::Traction(t)
            }
        };
        surface_load_specs.push((spec.face_name.clone(), load));
    }

    let mut point_loads: Vec<PointLoad> = Vec::new();
    for (load_face, load) in &surface_load_specs {
        let face_id = name_to_kernel_face(&exact, load_face)?;
        resolved_faces.push((load_face.clone(), face_id));
        let binding = bindings
            .get(&face_id)
            .ok_or_else(|| WorkflowError::UnresolvedFace {
                name: load_face.clone(),
                reason: format!("kernel face {face_id} has no Gmsh surface binding"),
            })?;
        let nodes = volume
            .mesh
            .node_sets
            .get(&binding.surface_group)
            .ok_or_else(|| WorkflowError::UnresolvedFace {
                name: load_face.clone(),
                reason: format!(
                    "Gmsh surface group '{}' has no node set",
                    binding.surface_group
                ),
            })?;
        if nodes.is_empty() {
            return Err(WorkflowError::EmptyFaceNodes {
                face: load_face.clone(),
            });
        }
        let empty_tris: Vec<[usize; 3]> = Vec::new();
        let empty_quads: Vec<[usize; 4]> = Vec::new();
        let triangles = volume
            .surface_triangles
            .get(&binding.surface_group)
            .unwrap_or(&empty_tris);
        let quads = volume
            .surface_quads
            .get(&binding.surface_group)
            .unwrap_or(&empty_quads);
        if triangles.is_empty() && quads.is_empty() {
            return Err(WorkflowError::UnresolvedFace {
                name: load_face.clone(),
                reason: format!(
                    "Gmsh surface group '{}' has no Tri3/Quad4 connectivity for load integration",
                    binding.surface_group
                ),
            });
        }
        // Consistent nodal integration of the surface load; resultant and
        // moment follow from the element areas, not from equal node splitting.
        let area = surface_area(&volume.mesh.nodes, triangles, quads)?;
        let integrated = integrate_surface_load(&volume.mesh.nodes, triangles, quads, *load)?;
        let mut integrated_total = [0.0_f64; 3];
        for (node, force) in integrated {
            integrated_total[0] += force[0];
            integrated_total[1] += force[1];
            integrated_total[2] += force[2];
            point_loads.push(PointLoad {
                node,
                force,
                moment: [0.0; 3],
            });
        }
        let expected = match load {
            SurfaceLoad::TotalForce(total) => *total,
            SurfaceLoad::UniformPressure {
                pressure_pa,
                outward_normal,
            } => {
                let nlen = (outward_normal[0] * outward_normal[0]
                    + outward_normal[1] * outward_normal[1]
                    + outward_normal[2] * outward_normal[2])
                    .sqrt();
                [
                    -pressure_pa * outward_normal[0] / nlen * area,
                    -pressure_pa * outward_normal[1] / nlen * area,
                    -pressure_pa * outward_normal[2] / nlen * area,
                ]
            }
            SurfaceLoad::Traction(traction) => {
                [traction[0] * area, traction[1] * area, traction[2] * area]
            }
        };
        // Guard against a silent mismatch between the integrated nodal
        // forces and the stated physical resultant before the solve starts.
        for d in 0..3 {
            if (integrated_total[d] - expected[d]).abs() > 1.0e-9 * expected[d].abs().max(1.0) {
                return Err(WorkflowError::InvalidLoad {
                    name: load_face.clone(),
                    reason: format!(
                        "integrated face load {integrated_total:?} N does not match expected resultant {expected:?} N"
                    ),
                });
            }
        }
    }

    // 4. Linear static solve with the assigned material.
    let scene = StructScene {
        schema_version: CURRENT_SCHEMA_VERSION.to_string(),
        case_name: format!("{}-{}", doc.name, part_id),
        seed: 0,
        analysis: StructAnalysisKind::LinearStatic,
        material: material_name.clone(),
        bar_area_m2: 1.0e-4,
        sections: Default::default(),
        mesh: volume.mesh.clone(),
        dirichlet_bcs: Vec::new(),
        constraint_presets: vec![ConstraintPreset::Fixed { nodes: fixed_nodes }],
        point_loads,
        beam_loads: Vec::new(),
        face_pressures: Vec::new(),
        aero_field: None,
        gravity_mps2: None,
        centrifugal: None,
    };
    let material = load_material(&material_name, materials_dir)?;
    let run = run_struct_scene(&scene, materials_dir)?;

    // 5. Equilibrium validation: reactions must balance applied loads in
    // both force and moment about the global origin.
    let reaction = run.results.reaction_sum_n;
    let residual = [
        reaction[0] + run.results.applied_load_sum_n[0],
        reaction[1] + run.results.applied_load_sum_n[1],
        reaction[2] + run.results.applied_load_sum_n[2],
    ];
    let applied_mag = (run.results.applied_load_sum_n[0].powi(2)
        + run.results.applied_load_sum_n[1].powi(2)
        + run.results.applied_load_sum_n[2].powi(2))
    .sqrt();
    let residual_mag = (residual[0].powi(2) + residual[1].powi(2) + residual[2].powi(2)).sqrt();
    let tolerance = 1.0e-6 * applied_mag.max(1.0);
    if !residual_mag.is_finite() || residual_mag > tolerance {
        return Err(WorkflowError::NotInEquilibrium {
            residual,
            reaction,
            applied: run.results.applied_load_sum_n,
            tolerance,
        });
    }
    let reaction_moment = run.results.reaction_moment_sum_nm;
    let residual_moment = [
        reaction_moment[0] + run.results.applied_load_moment_sum_nm[0],
        reaction_moment[1] + run.results.applied_load_moment_sum_nm[1],
        reaction_moment[2] + run.results.applied_load_moment_sum_nm[2],
    ];
    let applied_moment_mag = (run.results.applied_load_moment_sum_nm[0].powi(2)
        + run.results.applied_load_moment_sum_nm[1].powi(2)
        + run.results.applied_load_moment_sum_nm[2].powi(2))
    .sqrt();
    let residual_moment_mag =
        (residual_moment[0].powi(2) + residual_moment[1].powi(2) + residual_moment[2].powi(2))
            .sqrt();
    let moment_tolerance = 1.0e-6 * applied_moment_mag.max(applied_mag).max(1.0);
    if !residual_moment_mag.is_finite() || residual_moment_mag > moment_tolerance {
        return Err(WorkflowError::NotInMomentEquilibrium {
            residual: residual_moment,
            reaction: reaction_moment,
            applied: run.results.applied_load_moment_sum_nm,
            tolerance: moment_tolerance,
        });
    }

    // 6. Failure assessment and factor of safety from the assigned material.
    let demands: Vec<ElementStressDemand> = run
        .results
        .element_stresses
        .iter()
        .map(|e| ElementStressDemand {
            element_id: e.element_id,
            voigt_stress_pa: e.voigt_stress_pa,
        })
        .collect();
    let policy = FailurePolicy::default();
    let failure = assess_failure(&material, &demands, &policy)?;

    // 7. Save results beside the document.
    let results_path = out_dir.join("results.json");
    let saved = WorkflowResults {
        schema_version: WORKFLOW_RESULTS_SCHEMA.into(),
        scene: scene.clone(),
        run: run.clone(),
        failure: failure.clone(),
        face_bindings: bindings.values().cloned().collect(),
    };
    saved.save(&results_path)?;

    // 8. Persist the analysis record in the document.
    let record = AnalysisRecord {
        run_id: run.receipt.run_id.clone(),
        solver: run.receipt.solver.clone(),
        material: material_name.clone(),
        mesh_size_m: mesh_settings.global_size_m,
        node_count: volume.mesh.nodes.len(),
        element_count: volume.mesh.elements.len(),
        max_displacement_m: run.results.max_displacement_m,
        max_von_mises_pa: run.results.max_von_mises_pa,
        min_safety_factor_yield: failure
            .min_safety_factor
            .or(run.results.min_safety_factor_yield),
        reaction_sum_n: reaction,
        applied_load_sum_n: run.results.applied_load_sum_n,
        results_hash: run.receipt.results_hash.clone(),
        results_path: Some(results_path.to_string_lossy().replace('\\', "/")),
    };
    let mut updated: EngineeringModel = engineering;
    updated.last_analysis = Some(record);
    doc.set_engineering_model(updated)?;

    // Record every stage as Completed in execution order only after the run,
    // equilibrium checks, failure assessment and persistence all succeeded.
    let stages: Vec<StageRecord> = WorkflowStage::ORDER
        .iter()
        .map(|&stage| StageRecord {
            stage,
            state: StageState::Completed,
            detail: None,
        })
        .collect();

    Ok(WorkflowReport {
        exact,
        mesh: volume,
        face_bindings: bindings.into_values().collect(),
        resolved_faces,
        run,
        failure,
        results_path,
        stages,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use blackbird_cad::document_kernel::FaceLoadSpec;
    use std::collections::{BTreeMap, BTreeSet};

    #[test]
    fn l_bracket_params_validate_and_match_example_json() {
        let p = LBracketParams::default();
        p.validate().unwrap();
        assert_eq!(p.profile_xy().len(), 6);

        let mut bad = p.clone();
        bad.wall_thickness_m = bad.base_length_m;
        assert!(bad.validate().is_err());

        bad = p.clone();
        bad.wall_height_m = bad.base_thickness_m;
        assert!(bad.validate().is_err());

        bad = p.clone();
        bad.hole_count = 0;
        assert!(bad.validate().is_err());

        let raw = include_str!("../../../examples/structural/l_bracket/l_bracket_params.json");
        let parsed: LBracketParams = serde_json::from_str(raw).unwrap();
        parsed.validate().unwrap();
        assert_eq!(parsed, p);
    }

    #[test]
    fn l_bracket_document_preview_builds_features_and_persists() {
        let model = build_l_bracket_document_preview(&LBracketParams::default()).unwrap();
        let part = model.document.parts.first().unwrap();
        assert_eq!(part.features.len(), 3); // 1 L-profile extrude + 2 mounting holes
        let eng = model.document.engineering.as_ref().unwrap();
        assert_eq!(eng.material.as_deref(), Some("Al 7075-T6"));
        let st = eng.structural.as_ref().unwrap();
        assert_eq!(st.fixed_face_names, vec!["FixedSupport_01".to_string()]);
        assert_eq!(st.force_face_name.as_deref(), Some("LoadFace_01"));

        let json = serde_json::to_string_pretty(&model.document).unwrap();
        let reloaded = CadDocument::load_json(&json).unwrap();
        assert_eq!(reloaded.parts[0].features.len(), 3);
        assert_eq!(reloaded.engineering, model.document.engineering);
    }

    fn synthetic_cube_fixture() -> (StepVolumeMesh, ExactRecomputeReport) {
        use crate::mesh::{ElementKind, ElementRecord, StructMesh};
        use crate::step_mesh::SurfaceGroup;
        use blackbird_cad::kernel::KernelFace;

        let nodes = vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 1.0],
            [1.0, 1.0, 1.0],
            [0.0, 1.0, 1.0],
        ];
        let tets = [
            [0usize, 1, 2, 6],
            [0, 2, 3, 6],
            [0, 3, 7, 6],
            [0, 7, 4, 6],
            [0, 4, 5, 6],
            [0, 5, 1, 6],
        ];
        let elements = tets
            .iter()
            .enumerate()
            .map(|(i, t)| ElementRecord {
                id: i,
                kind: ElementKind::Tet4,
                nodes: t.to_vec(),
                physical_tag: None,
            })
            .collect();
        type FaceFixture<'a> = (usize, &'a str, Vec<usize>, Vec<[usize; 3]>, [f64; 3], [f64; 3]);
        let faces: [FaceFixture<'_>; 6] = [
            (
                1,
                "face_fixed",
                vec![0, 4, 7, 3],
                vec![[0, 4, 7], [0, 7, 3]],
                [0.0, 0.5, 0.5],
                [-1.0, 0.0, 0.0],
            ),
            (
                2,
                "face_load",
                vec![1, 2, 5, 6],
                vec![[1, 2, 6], [1, 6, 5]],
                [1.0, 0.5, 0.5],
                [1.0, 0.0, 0.0],
            ),
            (
                3,
                "face_bottom",
                vec![0, 1, 4, 5],
                vec![[0, 1, 5], [0, 5, 4]],
                [0.5, 0.0, 0.5],
                [0.0, -1.0, 0.0],
            ),
            (
                4,
                "face_top",
                vec![2, 3, 6, 7],
                vec![[3, 7, 6], [3, 6, 2]],
                [0.5, 1.0, 0.5],
                [0.0, 1.0, 0.0],
            ),
            (
                5,
                "face_front",
                vec![0, 1, 2, 3],
                vec![[0, 3, 2], [0, 2, 1]],
                [0.5, 0.5, 0.0],
                [0.0, 0.0, -1.0],
            ),
            (
                6,
                "face_back",
                vec![4, 5, 6, 7],
                vec![[4, 5, 6], [4, 6, 7]],
                [0.5, 0.5, 1.0],
                [0.0, 0.0, 1.0],
            ),
        ];
        let mut node_sets = std::collections::HashMap::new();
        let mut surface_triangles = BTreeMap::new();
        let mut surface_groups = BTreeMap::new();
        let mut kernel_faces = Vec::new();
        for (id, name, mut group_nodes, tris, centroid, normal) in faces {
            group_nodes.sort_unstable();
            node_sets.insert(name.to_string(), group_nodes);
            surface_triangles.insert(name.to_string(), tris);
            surface_groups.insert(
                name.to_string(),
                SurfaceGroup {
                    tag: id,
                    area_m2: 1.0,
                    center_of_mass_m: centroid,
                },
            );
            kernel_faces.push(KernelFace {
                kernel_id: id,
                surface_type: "plane".into(),
                area_m2: 1.0,
                centroid_m: centroid,
                normal,
                edge_ids: Vec::new(),
                adjacent_face_ids: Vec::new(),
            });
        }
        let volume = StepVolumeMesh {
            mesh: StructMesh {
                nodes,
                elements,
                node_sets,
                element_sets: std::collections::HashMap::new(),
            },
            gmsh_version: "synthetic".into(),
            surface_groups,
            surface_triangles,
            surface_quads: BTreeMap::new(),
            msh_path: PathBuf::from("synthetic.msh"),
        };
        let topology = KernelTopology {
            valid: true,
            solid_count: 1,
            volume_m3: 1.0,
            area_m2: 6.0,
            bbox_min_m: [0.0, 0.0, 0.0],
            bbox_max_m: [1.0, 1.0, 1.0],
            faces: kernel_faces,
            edges: Vec::new(),
        };
        let exact = ExactRecomputeReport {
            part_id: "part-0001".into(),
            statuses: Vec::new(),
            active_feature_count: 0,
            shape: None,
            topology: Some(topology),
            step_path: Some("synthetic.step".into()),
            body_hash: None,
            tessellation_provenance: None,
            names: vec![
                NameResolution::Resolved {
                    name: "FixedSupport_01".into(),
                    rebuild_id: "F1".into(),
                    score: 0.0,
                },
                NameResolution::Resolved {
                    name: "LoadFace_01".into(),
                    rebuild_id: "F2".into(),
                    score: 0.0,
                },
                NameResolution::Resolved {
                    name: "TopFace".into(),
                    rebuild_id: "F4".into(),
                    score: 0.0,
                },
            ],
            backend: "synthetic".into(),
        };
        (volume, exact)
    }

    fn fixture_engineering(structural: StructuralSetup) -> EngineeringModel {
        EngineeringModel {
            schema_version: ENGINEERING_SCHEMA_VERSION.into(),
            material: Some("Al 7075-T6".into()),
            mesh: Some(MeshSettings {
                global_size_m: 0.5,
                min_size_m: None,
                max_size_m: None,
                element_family: "tet4".into(),
            }),
            structural: Some(structural),
            last_analysis: None,
        }
    }

    fn fixture_out_dir(tag: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!(
            "blackbird_workflow_fixture_{tag}_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    #[test]
    fn in_process_stages_solve_loads_check_equilibrium_and_persist() {
        let (volume, exact) = synthetic_cube_fixture();
        let structural = StructuralSetup {
            fixed_face_names: vec!["FixedSupport_01".into()],
            force_face_name: Some("LoadFace_01".into()),
            force_direction: [0.0, -1.0, 0.0],
            force_magnitude_n: 120.0,
            face_loads: vec![
                // Superposed total force on the same face as the legacy load.
                FaceLoadSpec::total_force("LoadFace_01", [0.0, -30.0, 0.0]),
                // 1000 Pa compressive on the top face: -p * [0,1,0] * 1 m^2.
                FaceLoadSpec::uniform_pressure("TopFace", 1000.0),
            ],
        };
        let engineering = fixture_engineering(structural.clone());
        let mut doc = CadDocument::new("cube-workflow");
        let out_dir = fixture_out_dir("solve");
        let materials = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../materials");

        let report = run_structural_stages(
            &mut doc,
            "part-0001",
            engineering,
            "Al 7075-T6".into(),
            MeshSettings {
                global_size_m: 0.5,
                min_size_m: None,
                max_size_m: None,
                element_family: "tet4".into(),
            },
            structural.clone(),
            exact,
            volume,
            &out_dir,
            Some(&materials),
        )
        .expect("fixture stages must solve");

        // Applied load sum = legacy 120 N + 30 N + pressure 1000 Pa * 1 m^2.
        let applied = report.run.results.applied_load_sum_n;
        assert!((applied[0]).abs() < 1e-6, "{applied:?}");
        assert!((applied[1] + 1150.0).abs() < 1e-4, "{applied:?}");
        assert!((applied[2]).abs() < 1e-6, "{applied:?}");
        // Reactions balance the applied load.
        let reaction = report.run.results.reaction_sum_n;
        for d in 0..3 {
            assert!(
                (reaction[d] + applied[d]).abs() < 1e-6 * applied[d].abs().max(1.0),
                "reaction {reaction:?} vs applied {applied:?}"
            );
        }
        // Applied moment about the origin: legacy force at (1,0.5,0.5) and
        // pressure at (0.5,1,0.5), both along -y.
        let moment = report.run.results.applied_load_moment_sum_nm;
        assert!((moment[0] - 575.0).abs() < 1e-4, "moment {moment:?}");
        assert!((moment[2] + 650.0).abs() < 1e-4, "moment {moment:?}");
        let reaction_moment = report.run.results.reaction_moment_sum_nm;
        for d in 0..3 {
            assert!(
                (reaction_moment[d] + moment[d]).abs() < 1e-6 * moment[d].abs().max(1.0),
                "reaction moment {reaction_moment:?} vs applied {moment:?}"
            );
        }
        assert!(report.run.results.max_displacement_m > 0.0);

        // Resolved faces include the fixed face and both loaded faces.
        let resolved: BTreeSet<String> = report
            .resolved_faces
            .iter()
            .map(|(n, _)| n.clone())
            .collect();
        assert!(resolved.contains("FixedSupport_01"));
        assert!(resolved.contains("LoadFace_01"));
        assert!(resolved.contains("TopFace"));

        // Results file written and reloadable with the integrated nodal loads.
        let results_path = out_dir.join("results.json");
        assert!(results_path.exists(), "results.json missing");
        let saved = WorkflowResults::load(&results_path).expect("results reload");
        assert_eq!(saved.schema_version, WORKFLOW_RESULTS_SCHEMA);
        // 4 nodes per loaded face; the legacy 120 N force and the superposed
        // 30 N total force on LoadFace_01 stay distinct load records (12 total).
        assert_eq!(saved.scene.point_loads.len(), 12);
        let total_saved: f64 = saved.scene.point_loads.iter().map(|l| l.force[1]).sum();
        assert!((total_saved + 1150.0).abs() < 1e-4, "{total_saved}");

        // Analysis record persisted in the engineering model.
        let eng = doc.engineering.as_ref().expect("engineering persisted");
        let record = eng.last_analysis.as_ref().expect("last_analysis persisted");
        assert_eq!(record.material, "Al 7075-T6");
        assert_eq!(record.node_count, 8);
        assert_eq!(record.element_count, 6);
        assert_eq!(record.applied_load_sum_n, applied);
        assert_eq!(record.reaction_sum_n, reaction);
        assert!(record.results_path.is_some());
        assert_eq!(eng.structural.as_ref().unwrap(), &structural);
    }

    #[test]
    fn in_process_stages_refuse_malformed_or_unresolved_loads_by_name() {
        use blackbird_cad::document_kernel::FaceLoadSpec;

        let materials = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../materials");
        let base_mesh = MeshSettings {
            global_size_m: 0.5,
            min_size_m: None,
            max_size_m: None,
            element_family: "tet4".into(),
        };

        // Missing value for a declared kind (hand-built spec bypassing validate).
        let structural = StructuralSetup {
            fixed_face_names: vec!["FixedSupport_01".into()],
            force_face_name: None,
            force_direction: [0.0, -1.0, 0.0],
            force_magnitude_n: 0.0,
            face_loads: vec![FaceLoadSpec {
                face_name: "LoadFace_01".into(),
                kind: SurfaceLoadKind::UniformPressure,
                total_force_n: None,
                pressure_pa: None,
                traction_pa: None,
            }],
        };
        let (volume, exact) = synthetic_cube_fixture();
        let mut doc = CadDocument::new("cube-refuse");
        let out_dir = fixture_out_dir("malformed");
        let err = run_structural_stages(
            &mut doc,
            "part-0001",
            fixture_engineering(structural.clone()),
            "Al 7075-T6".into(),
            base_mesh.clone(),
            structural.clone(),
            exact,
            volume,
            &out_dir,
            Some(&materials),
        )
        .unwrap_err();
        let msg = format!("{err}");
        assert!(matches!(err, WorkflowError::InvalidLoad { .. }), "{msg}");
        assert!(msg.contains("pressure_pa"), "{msg}");

        // Unknown persistent face name.
        let structural = StructuralSetup {
            fixed_face_names: vec!["FixedSupport_01".into()],
            force_face_name: None,
            force_direction: [0.0, -1.0, 0.0],
            force_magnitude_n: 0.0,
            face_loads: vec![FaceLoadSpec::total_force("NoSuchFace", [0.0, -1.0, 0.0])],
        };
        let (volume, exact) = synthetic_cube_fixture();
        let err = run_structural_stages(
            &mut doc,
            "part-0001",
            fixture_engineering(structural.clone()),
            "Al 7075-T6".into(),
            base_mesh.clone(),
            structural.clone(),
            exact,
            volume,
            &out_dir,
            Some(&materials),
        )
        .unwrap_err();
        let msg = format!("{err}");
        assert!(matches!(err, WorkflowError::UnresolvedFace { .. }), "{msg}");
        assert!(msg.contains("NoSuchFace"), "{msg}");

        // Load face has node set and surface group but no Tri3/Quad4 connectivity.
        let structural = StructuralSetup {
            fixed_face_names: vec!["FixedSupport_01".into()],
            force_face_name: None,
            force_direction: [0.0, -1.0, 0.0],
            force_magnitude_n: 0.0,
            face_loads: vec![FaceLoadSpec::total_force("LoadFace_01", [0.0, -1.0, 0.0])],
        };
        let (mut volume, exact) = synthetic_cube_fixture();
        volume.surface_triangles.remove("face_load");
        let err = run_structural_stages(
            &mut doc,
            "part-0001",
            fixture_engineering(structural.clone()),
            "Al 7075-T6".into(),
            base_mesh,
            structural.clone(),
            exact,
            volume,
            &out_dir,
            Some(&materials),
        )
        .unwrap_err();
        let msg = format!("{err}");
        assert!(matches!(err, WorkflowError::UnresolvedFace { .. }), "{msg}");
        assert!(msg.contains("Tri3/Quad4"), "{msg}");
    }

    #[test]
    fn in_process_stages_refuse_lost_ambiguous_and_edge_named_boundary_conditions() {
        use blackbird_cad::document_kernel::FaceLoadSpec;

        let materials = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../materials");
        let base_mesh = MeshSettings {
            global_size_m: 0.5,
            min_size_m: None,
            max_size_m: None,
            element_family: "tet4".into(),
        };
        let load_setup = StructuralSetup {
            fixed_face_names: vec!["FixedSupport_01".into()],
            force_face_name: Some("LoadFace_01".into()),
            force_direction: [0.0, -1.0, 0.0],
            force_magnitude_n: 100.0,
            face_loads: Vec::new(),
        };

        // A face name whose resolution is Lost (e.g. the face moved past
        // tolerance) is refused by name before any solve.
        let (volume, mut exact) = synthetic_cube_fixture();
        for r in &mut exact.names {
            if let NameResolution::Resolved { name, .. } = r {
                if name == "LoadFace_01" {
                    *r = NameResolution::Lost {
                        name: name.clone(),
                        reason: "face moved past tolerance".into(),
                    };
                }
            }
        }
        let mut doc = CadDocument::new("cube-lost");
        let out_dir = fixture_out_dir("lost");
        let err = run_structural_stages(
            &mut doc,
            "part-0001",
            fixture_engineering(load_setup.clone()),
            "Al 7075-T6".into(),
            base_mesh.clone(),
            load_setup.clone(),
            exact,
            volume,
            &out_dir,
            Some(&materials),
        )
        .unwrap_err();
        let msg = format!("{err}");
        assert!(matches!(err, WorkflowError::UnresolvedFace { .. }), "{msg}");
        assert!(msg.contains("LoadFace_01"), "{msg}");
        assert!(msg.contains("face moved past tolerance"), "{msg}");

        // An ambiguous fixed-face name is refused with the candidate list.
        let (volume, mut exact) = synthetic_cube_fixture();
        for r in &mut exact.names {
            if let NameResolution::Resolved { name, .. } = r {
                if name == "FixedSupport_01" {
                    *r = NameResolution::Ambiguous {
                        name: name.clone(),
                        candidates: vec!["F1".into(), "F2".into()],
                    };
                }
            }
        }
        let err = run_structural_stages(
            &mut doc,
            "part-0001",
            fixture_engineering(load_setup.clone()),
            "Al 7075-T6".into(),
            base_mesh.clone(),
            load_setup.clone(),
            exact,
            volume,
            &out_dir,
            Some(&materials),
        )
        .unwrap_err();
        let msg = format!("{err}");
        assert!(matches!(err, WorkflowError::UnresolvedFace { .. }), "{msg}");
        assert!(msg.contains("ambiguous"), "{msg}");
        assert!(msg.contains("FixedSupport_01"), "{msg}");

        // A persistent edge name resolved to `E<id>` cannot be used as a face
        // boundary condition; it is refused naming the rebuild id.
        let (volume, mut exact) = synthetic_cube_fixture();
        exact.names.push(NameResolution::Resolved {
            name: "BottomEdge".into(),
            rebuild_id: "E7".into(),
            score: 0.0,
        });
        let structural = StructuralSetup {
            fixed_face_names: vec!["FixedSupport_01".into()],
            force_face_name: None,
            force_direction: [0.0, -1.0, 0.0],
            force_magnitude_n: 0.0,
            face_loads: vec![FaceLoadSpec::total_force("BottomEdge", [0.0, -1.0, 0.0])],
        };
        let err = run_structural_stages(
            &mut doc,
            "part-0001",
            fixture_engineering(structural.clone()),
            "Al 7075-T6".into(),
            base_mesh,
            structural,
            exact,
            volume,
            &out_dir,
            Some(&materials),
        )
        .unwrap_err();
        let msg = format!("{err}");
        assert!(matches!(err, WorkflowError::UnresolvedFace { .. }), "{msg}");
        assert!(msg.contains("BottomEdge"), "{msg}");
        assert!(msg.contains("E7"), "{msg}");
    }

    #[test]
    fn stage_tracker_orders_transitions_and_names_the_failing_stage() {
        // A fresh ledger is all Pending in execution order.
        let mut tracker = StageTracker::new();
        assert_eq!(tracker.records().len(), WorkflowStage::ORDER.len());
        assert!(tracker
            .records()
            .iter()
            .all(|r| r.state == StageState::Pending));
        assert!(tracker.failed_stage().is_none());

        // A stage cannot start out of order or complete before starting.
        assert!(!tracker.start(WorkflowStage::Solve));
        assert!(!tracker.complete(WorkflowStage::ValidateConfig, None));
        assert!(tracker.start(WorkflowStage::ValidateConfig));
        // Already Running: starting again is refused.
        assert!(!tracker.start(WorkflowStage::ValidateConfig));
        assert!(tracker.complete(WorkflowStage::ValidateConfig, Some("config ok".into())));
        assert!(!tracker.complete(WorkflowStage::ValidateConfig, None));
        assert!(tracker.start(WorkflowStage::RecomputeExact));
        assert!(tracker.fail(WorkflowStage::RecomputeExact, "kernel unavailable"));
        assert_eq!(tracker.failed_stage(), Some(WorkflowStage::RecomputeExact));
        assert_eq!(
            tracker.completed_stages(),
            vec![WorkflowStage::ValidateConfig]
        );
        // No later stage can start after a failure; a failed stage stays Failed.
        assert!(!tracker.start(WorkflowStage::VolumeMesh));
        assert!(!tracker.fail(WorkflowStage::RecomputeExact, "again"));
        assert!(tracker
            .records()
            .iter()
            .filter(|r| r.stage != WorkflowStage::ValidateConfig
                && r.stage != WorkflowStage::RecomputeExact)
            .all(|r| r.state == StageState::Pending));

        // Every error kind names one stage, never a stage before the one that raised it.
        let cases: Vec<(WorkflowError, WorkflowStage)> = vec![
            (
                WorkflowError::MissingConfig("material"),
                WorkflowStage::ValidateConfig,
            ),
            (
                WorkflowError::UnresolvedFace {
                    name: "LoadFace_01".into(),
                    reason: "lost".into(),
                },
                WorkflowStage::BoundaryConditions,
            ),
            (
                WorkflowError::InvalidLoad {
                    name: "TopFace".into(),
                    reason: "bad pressure".into(),
                },
                WorkflowStage::BoundaryConditions,
            ),
            (
                WorkflowError::NotInEquilibrium {
                    residual: [1.0, 0.0, 0.0],
                    reaction: [0.0; 3],
                    applied: [0.0; 3],
                    tolerance: 1e-6,
                },
                WorkflowStage::Equilibrium,
            ),
            (
                WorkflowError::Io {
                    path: "results.json".into(),
                    source: std::io::Error::other("disk full"),
                },
                WorkflowStage::ResultPersistence,
            ),
        ];
        for (err, expected) in cases {
            assert_eq!(err.failing_stage(), expected, "{err}");
        }
    }

    #[test]
    fn in_process_stages_report_every_stage_completed_in_order() {
        let materials = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../materials");
        let mesh = MeshSettings {
            global_size_m: 0.5,
            min_size_m: None,
            max_size_m: None,
            element_family: "tet4".into(),
        };
        let setup = StructuralSetup {
            fixed_face_names: vec!["FixedSupport_01".into()],
            force_face_name: Some("LoadFace_01".into()),
            force_direction: [0.0, -1.0, 0.0],
            force_magnitude_n: 100.0,
            face_loads: Vec::new(),
        };
        let (volume, exact) = synthetic_cube_fixture();
        let mut doc = CadDocument::new("cube-stages");
        let out_dir = fixture_out_dir("stages");
        let report = run_structural_stages(
            &mut doc,
            "part-0001",
            fixture_engineering(setup.clone()),
            "Al 7075-T6".into(),
            mesh,
            setup,
            exact,
            volume,
            &out_dir,
            Some(&materials),
        )
        .expect("fixture stages must solve");
        let labels: Vec<&str> = report.stages.iter().map(|r| r.stage.label()).collect();
        let expected: Vec<&str> = WorkflowStage::ORDER.iter().map(|s| s.label()).collect();
        assert_eq!(labels, expected);
        assert!(report
            .stages
            .iter()
            .all(|r| r.state == StageState::Completed));
        assert!(report.stages.iter().all(|r| r.detail.is_none()));
    }

    #[test]
    fn ledger_captures_exact_recompute_stage_on_mock_kernel_failure() {
        use blackbird_cad::kernel::MockKernel;

        let mut doc = CadDocument::new("ledger-fail");
        let part_id = doc.add_part("Part");
        let _ = doc.add_feature(
            &part_id,
            "Box",
            CadOperation::Box {
                width_m: 0.05,
                height_m: 0.02,
                depth_m: 0.02,
            },
            vec![],
        );
        doc.set_engineering_model(EngineeringModel {
            schema_version: ENGINEERING_SCHEMA_VERSION.into(),
            material: Some("Al 7075-T6".into()),
            mesh: Some(MeshSettings {
                global_size_m: 0.01,
                min_size_m: None,
                max_size_m: None,
                element_family: "tet4".into(),
            }),
            structural: Some(StructuralSetup {
                fixed_face_names: vec!["FixedSupport_01".into()],
                force_face_name: Some("LoadFace_01".into()),
                force_direction: [0.0, -1.0, 0.0],
                force_magnitude_n: 50.0,
                face_loads: Vec::new(),
            }),
            last_analysis: None,
        })
        .unwrap();

        let kernel = MockKernel::unsupported("make_box");
        let out_dir = std::env::temp_dir().join("bb_ledger_fail_test");
        let err = run_structural_workflow_with_ledger(
            &mut doc,
            &part_id,
            &kernel,
            &out_dir,
            None,
            &CancelToken::new(),
        )
        .unwrap_err();
        assert_eq!(err.stage, WorkflowStage::RecomputeExact);
        assert_eq!(err.stages[0].stage, WorkflowStage::ValidateConfig);
        assert_eq!(err.stages[0].state, StageState::Completed);
        assert_eq!(err.stages[1].stage, WorkflowStage::RecomputeExact);
        assert_eq!(err.stages[1].state, StageState::Failed);
        assert_eq!(err.stages[2].stage, WorkflowStage::VolumeMesh);
        assert_eq!(err.stages[2].state, StageState::Pending);
    }
}
