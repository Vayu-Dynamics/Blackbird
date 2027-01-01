// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

/*
    Technical Specification — End-to-End CAD-to-FEA Structural Workflow.

    Stage pipeline (`WorkflowStage::ORDER`):
    - ValidateConfig -> RecomputeExact -> VolumeMesh -> FaceAssociation -> Material ->
      BoundaryConditions -> Solve -> Equilibrium -> FailureAssessment -> ResultPersistence.
    - Consistent nodal forces integrate `TotalForce`, `UniformPressure`, and `Traction`
      over `Tri3`/`Quad4` boundary groups and verify both force and moment equilibrium.
    - Pre-solve checks (PLAN_12H §9.2/§9.5): the material record is resolved
      and validated for the isotropic elastic and strength blocks this
      workflow consumes in `ValidateConfig`, before exact recompute or
      meshing, and that single record is threaded through preflight, the
      solve and failure assessment under its canonical name (no reload by
      name mid-run; an alias in the authored config stays authored, the
      scene/record name what ran); a setup with no load statement is
      refused there too. After face mapping, fixed nodes must span
      at least 3 non-collinear positions (otherwise a rigid rotation mode is
      unconstrained) and the integrated nodal loads must not cancel at every
      node (a pure couple passes) nor act entirely on fixed support nodes
      (partial load/fixed overlap passes on its free part).
    - Equilibrium is reported as an `EquilibriumReport` (§9.6, thresholds
      unchanged) and every result carries `AnalysisProvenance` (§9.7) with
      document/body/setup hashes and stale/current semantics; both persist
      additively in `results.json` (old files load with `None`), as does the
      `MeshProvenance` record of the actual solved scene mesh (PLAN_55
      P1/P3), re-validated against that embedded mesh on load.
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

use blackbird_cad::document::{
    CadDocument, CadOperation, DocumentError, NameResolution, TopologyFace,
};
use blackbird_cad::document_kernel::{
    AnalysisBinding, AnalysisRecord, EngineeringModel, ExactRecomputeReport, MeshSettings,
    StructuralSetup, SurfaceLoadKind, ENGINEERING_SCHEMA_VERSION,
};
use blackbird_cad::kernel::{GeometryKernel, KernelTopology};
use blackbird_core::cancel::CancelToken;
use blackbird_core::scene::{sha256_hex, CURRENT_SCHEMA_VERSION};
use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::assemble::{ConstraintPreset, PointLoad};
use crate::element::tet4_recover_stress;
use crate::failure::{
    assess_failure, von_mises_pa, ElementStressDemand, FailureCriterion, FailureError,
    FailurePolicy, FailureReport,
};
use crate::material::{load_material, MaterialError, MaterialRecord};
use crate::mesh::{ElementKind, MeshError, MeshResourceLimits};
use crate::mesh_provenance::{CadFaceAssociation, MeshProvenance, MeshProvenanceInputs};
use crate::recover::{
    run_struct_scene_with_material, validate_struct_results, RecoverError, StructAnalysisKind,
    StructRunOutput, StructScene,
};
use crate::step_mesh::{
    generate_volume_mesh_from_step_with_controls, integrate_surface_load,
    map_cad_faces_to_surface_groups, surface_area, FaceMeshBinding, MeshControls, StepVolumeMesh,
    SurfaceLoad, DEFAULT_FACE_AMBIGUITY_SCORE_GAP, DEFAULT_FACE_AREA_REL_TOL,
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
    #[error("model has no meaningful loading: {reason}; add a non-zero force face or face load before solving")]
    NoMeaningfulLoading { reason: String },
    #[error("model loading cannot act: {reason}; move the load to a face that is not fully fixed, or remove the support from the loaded face")]
    LoadOnFixedSupport { reason: String },
    #[error("model is insufficiently constrained: {mode}")]
    InsufficientConstraint { mode: String },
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
            // The material record is resolved in ValidateConfig (§9.2
            // fail-fast), before exact recompute or meshing; the Material
            // ledger stage is retained for stage-order compatibility.
            WorkflowError::Material(_) => WorkflowStage::ValidateConfig,
            // A load-free setup is refused in ValidateConfig (recorded there
            // explicitly); integrated-load cancellation and rigid-body
            // constraint failures need mapped mesh entities, so they belong
            // to BoundaryConditions.
            WorkflowError::UnresolvedFace { .. }
            | WorkflowError::EmptyFaceNodes { .. }
            | WorkflowError::BadLoadDirection(_)
            | WorkflowError::InvalidLoad { .. }
            | WorkflowError::NoMeaningfulLoading { .. }
            | WorkflowError::LoadOnFixedSupport { .. }
            | WorkflowError::InsufficientConstraint { .. } => WorkflowStage::BoundaryConditions,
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

/// Relative equilibrium tolerance (PLAN_12H §9.6). Unchanged from the
/// original inline checks: reporting improved, thresholds not weakened.
pub const EQUILIBRIUM_REL_TOL: f64 = 1.0e-6;

/// Force and moment equilibrium of one solved workflow run (PLAN_12H §9.6).
///
/// Residuals are `reaction + applied` (reactions must cancel the applied
/// load), for force in N and for moment about the global origin in N·m.
/// Normalisation is scale-aware and exactly the pre-existing check:
///
/// - force scale `max(|applied force|, 1 N)`;
///   `force_tolerance_n = EQUILIBRIUM_REL_TOL * force scale`;
///   `normalised_force_residual = |force residual| / force scale`.
/// - moment scale `max(|applied moment|, |applied force|, 1)` (the applied
///   force magnitude enters because a force resultant acting at a metre-scale
///   lever arm produces a moment of that order; the `1` floor keeps a pure
///   couple or an unloaded axis on an absolute 1e-6 tolerance);
///   `moment_tolerance_nm = EQUILIBRIUM_REL_TOL * moment scale`;
///   `normalised_moment_residual = |moment residual| / moment scale`.
///
/// A quantity passes iff its residual magnitude is finite and within its
/// tolerance (equivalently, its normalised residual is finite and
/// `<= EQUILIBRIUM_REL_TOL`). A non-finite residual always fails.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct EquilibriumReport {
    pub applied_force_n: [f64; 3],
    pub reaction_force_n: [f64; 3],
    /// `reaction_force_n + applied_force_n`, N.
    pub force_residual_n: [f64; 3],
    /// `|force_residual_n| / max(|applied_force_n|, 1)`, dimensionless.
    pub normalised_force_residual: f64,
    pub force_tolerance_n: f64,
    pub force_passed: bool,
    pub applied_moment_nm: [f64; 3],
    pub reaction_moment_nm: [f64; 3],
    /// `reaction_moment_nm + applied_moment_nm`, N·m about the origin.
    pub moment_residual_nm: [f64; 3],
    /// `|moment_residual_nm| / max(|applied_moment_nm|, |applied_force_n|, 1)`.
    pub normalised_moment_residual: f64,
    pub moment_tolerance_nm: f64,
    pub moment_passed: bool,
    /// `force_passed && moment_passed`.
    pub passed: bool,
}

fn vec_mag(v: [f64; 3]) -> f64 {
    // Squaring a component above ~1.34e154 overflows to inf, which
    // would make the scale and tolerance inf and normalise any finite
    // residual to 0 — a false PASS on a gross imbalance (PLAN_55_60
    // §7.1). Above 1e150 (squares <= 1e300, sum finite below it) use
    // the overflow-safe hypot chain instead; below it the naive form
    // is kept bit-exact so previously stored reports still recompute
    // identically on load. Underflow at the tiny end cannot false-pass:
    // a residual magnitude that underflows (< ~1e-154) is far inside
    // the floored 1e-6 absolute tolerance.
    if v.iter().any(|c| c.abs() > 1.0e150) {
        v[0].hypot(v[1]).hypot(v[2])
    } else {
        (v[0].powi(2) + v[1].powi(2) + v[2].powi(2)).sqrt()
    }
}

impl EquilibriumReport {
    /// Pure constructor from the four resultant vectors; no solver, mesh or
    /// kernel is involved, so the §9.6 arithmetic is unit-testable alone.
    pub fn new(
        applied_force_n: [f64; 3],
        reaction_force_n: [f64; 3],
        applied_moment_nm: [f64; 3],
        reaction_moment_nm: [f64; 3],
    ) -> Self {
        let force_residual_n = [
            reaction_force_n[0] + applied_force_n[0],
            reaction_force_n[1] + applied_force_n[1],
            reaction_force_n[2] + applied_force_n[2],
        ];
        let force_scale = vec_mag(applied_force_n).max(1.0);
        let force_tolerance_n = EQUILIBRIUM_REL_TOL * force_scale;
        let force_residual_mag = vec_mag(force_residual_n);
        let force_passed =
            force_residual_mag.is_finite() && force_residual_mag <= force_tolerance_n;

        let moment_residual_nm = [
            reaction_moment_nm[0] + applied_moment_nm[0],
            reaction_moment_nm[1] + applied_moment_nm[1],
            reaction_moment_nm[2] + applied_moment_nm[2],
        ];
        let moment_scale = vec_mag(applied_moment_nm)
            .max(vec_mag(applied_force_n))
            .max(1.0);
        let moment_tolerance_nm = EQUILIBRIUM_REL_TOL * moment_scale;
        let moment_residual_mag = vec_mag(moment_residual_nm);
        let moment_passed =
            moment_residual_mag.is_finite() && moment_residual_mag <= moment_tolerance_nm;

        Self {
            applied_force_n,
            reaction_force_n,
            force_residual_n,
            normalised_force_residual: force_residual_mag / force_scale,
            force_tolerance_n,
            force_passed,
            applied_moment_nm,
            reaction_moment_nm,
            moment_residual_nm,
            normalised_moment_residual: moment_residual_mag / moment_scale,
            moment_tolerance_nm,
            moment_passed,
            passed: force_passed && moment_passed,
        }
    }

    /// The workflow gate: `Ok` iff [`Self::passed`], otherwise the existing
    /// named error for the first failing quantity (force before moment, as
    /// before), naming residual, reaction, applied load and tolerance.
    pub fn check(&self) -> Result<(), WorkflowError> {
        if !self.force_passed {
            return Err(WorkflowError::NotInEquilibrium {
                residual: self.force_residual_n,
                reaction: self.reaction_force_n,
                applied: self.applied_force_n,
                tolerance: self.force_tolerance_n,
            });
        }
        if !self.moment_passed {
            return Err(WorkflowError::NotInMomentEquilibrium {
                residual: self.moment_residual_nm,
                reaction: self.reaction_moment_nm,
                applied: self.applied_moment_nm,
                tolerance: self.moment_tolerance_nm,
            });
        }
        Ok(())
    }
}

/// Effective material properties actually used by one run (PLAN_12H §9.7),
/// copied from the resolved [`MaterialRecord`]. A property the record does
/// not carry stays `None`; nothing is invented.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct MaterialProvenance {
    pub name: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub youngs_modulus_pa: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub poisson_ratio: Option<f64>,
    pub density_kg_m3: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub yield_strength_pa: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ultimate_strength_pa: Option<f64>,
}

impl From<&MaterialRecord> for MaterialProvenance {
    fn from(record: &MaterialRecord) -> Self {
        Self {
            name: record.name.clone(),
            youngs_modulus_pa: record.elastic.map(|e| e.e_pa),
            poisson_ratio: record.elastic.map(|e| e.nu),
            density_kg_m3: record.rho_kg_m3,
            yield_strength_pa: record.strength.as_ref().map(|s| s.yield_pa),
            ultimate_strength_pa: record.strength.as_ref().map(|s| s.ultimate_pa),
        }
    }
}

/// Mesh-convergence state of one result (PLAN_12H §9.7). A single workflow
/// run performs no refinement study, so it records `NotAssessed` rather
/// than fabricating a convergence claim; a mesh study is the only source
/// that may report anything stronger.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum ConvergenceState {
    NotAssessed,
}

/// Provenance of one workflow result (PLAN_12H §9.7): what geometry, setup,
/// material, mesh and solver produced it, and whether it is still current.
///
/// `document_hash` is [`CadDocument::document_hash`] of the document with
/// `engineering.last_analysis` cleared (see
/// [`AnalysisProvenance::document_hash_for`]), so writing this very result
/// into the document does not make it stale, while any geometry, material,
/// mesh, load or support edit does. `body_hash` is the exact kernel body
/// hash when the kernel reported one, else `None` — never invented.
/// `engineering_setup_hash` is SHA-256 over the deterministic serde JSON of
/// `(material record, mesh settings, structural setup)`, so a materials-file
/// change also moves it; `None` only if that serialisation failed.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct AnalysisProvenance {
    pub document_hash: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub body_hash: Option<String>,
    pub part_id: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub engineering_setup_hash: Option<String>,
    pub material: MaterialProvenance,
    pub mesh_node_count: usize,
    pub mesh_element_count: usize,
    pub mesh_global_size_m: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mesh_min_size_m: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mesh_max_size_m: Option<f64>,
    pub mesh_element_family: String,
    /// Persistent face names carrying fixed supports.
    pub fixed_face_names: Vec<String>,
    pub fixed_node_count: usize,
    /// Persistent face names carrying a surface load, one entry per load
    /// statement (a face loaded twice appears twice).
    pub load_face_names: Vec<String>,
    /// Integrated nodal point loads handed to the solver.
    pub point_load_count: usize,
    pub solver: String,
    pub solver_version: String,
    pub run_id: String,
    pub results_hash: String,
    /// Hash of the exact solver scene (mesh + boundary conditions + loads)
    /// from the run receipt.
    pub solver_scene_hash: String,
    /// Unit system of every quantity in the result.
    pub units: String,
    #[serde(default)]
    pub warnings: Vec<String>,
    pub equilibrium: EquilibriumReport,
    pub convergence_state: ConvergenceState,
    /// Wall-clock time of the run. `None`: this crate uses no clock source,
    /// and a timestamp is not fabricated to fill the field.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub recorded_at_unix_seconds: Option<u64>,
}

impl AnalysisProvenance {
    /// The document hash provenance is recorded against: the document with
    /// `engineering.last_analysis` cleared, so persisting a result does not
    /// itself invalidate that result. Callers checking freshness must hash
    /// the current document through this same normalisation.
    pub fn document_hash_for(doc: &CadDocument) -> String {
        // Single normalisation authority lives with the record binding.
        AnalysisRecord::document_hash_for(doc)
    }

    /// Whether this result no longer describes the given current document /
    /// exact body. Stale iff the (normalised) document hash differs, or the
    /// body hash differs — including recorded-vs-current `Some`/`None`
    /// mismatch, where sameness of geometry cannot be confirmed.
    pub fn is_stale_for(&self, document_hash: &str, body_hash: Option<&str>) -> bool {
        // An empty recorded hash can never establish sameness (fail closed,
        // not equal-to-empty-current).
        self.document_hash.is_empty()
            || self.document_hash != document_hash
            || self.body_hash.as_deref() != body_hash
    }

    /// Inverse of [`Self::is_stale_for`].
    pub fn is_current_for(&self, document_hash: &str, body_hash: Option<&str>) -> bool {
        !self.is_stale_for(document_hash, body_hash)
    }

    /// Deterministic JSON reproducibility bundle capturing inputs, solver
    /// version, hashes, material snapshot, equilibrium, and warnings.
    pub fn export_reproducibility_bundle(&self) -> serde_json::Value {
        serde_json::json!({
            "schema": "blackbird-repro-bundle/1",
            "document_hash": self.document_hash,
            "body_hash": self.body_hash,
            "engineering_setup_hash": self.engineering_setup_hash,
            "solver_scene_hash": self.solver_scene_hash,
            "results_hash": self.results_hash,
            "part_id": self.part_id,
            "solver": self.solver,
            "solver_version": self.solver_version,
            "units": self.units,
            "material": self.material,
            "mesh": {
                "element_family": self.mesh_element_family,
                "node_count": self.mesh_node_count,
                "element_count": self.mesh_element_count,
                "global_size_m": self.mesh_global_size_m,
                "min_size_m": self.mesh_min_size_m,
                "max_size_m": self.mesh_max_size_m,
            },
            "equilibrium_passed": self.equilibrium.passed,
            "convergence_state": self.convergence_state,
            "warnings": self.warnings,
        })
    }

    /// Strict end-to-end freshness and integrity check covering document hash,
    /// exact body hash, engineering setup hash (material/mesh/BCs), and saved
    /// `results_hash`. Rejects empty recorded hashes, `Some`/`None` mismatches,
    /// out-of-band material edits, and tampered results JSON.
    pub fn is_strictly_current_for(
        &self,
        document_hash: &str,
        body_hash: Option<&str>,
        engineering_setup_hash: Option<&str>,
        results_hash: &str,
    ) -> bool {
        !self.is_stale_for(document_hash, body_hash)
            && !self.results_hash.is_empty()
            && self.results_hash == results_hash
            && self.engineering_setup_hash.as_deref() == engineering_setup_hash
            && self.engineering_setup_hash.is_some()
    }
}

/// Whether a persisted record's binding is exactly this provenance's
/// identity (document/body/part/setup/scene/results hashes). A legacy
/// record without a binding never matches: record↔results agreement
/// cannot be claimed from headline fields alone.
pub fn record_binding_matches_provenance(
    record: &AnalysisRecord,
    provenance: &AnalysisProvenance,
) -> bool {
    let Some(binding) = &record.binding else {
        return false;
    };
    binding.document_hash == provenance.document_hash
        && binding.body_hash == provenance.body_hash
        && binding.part_id == provenance.part_id
        && binding.engineering_setup_hash == provenance.engineering_setup_hash
        && binding.solver_scene_hash == provenance.solver_scene_hash
        && binding.results_hash == provenance.results_hash
        && record.results_hash == provenance.results_hash
        && record.run_id == provenance.run_id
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
    /// §9.6 equilibrium report the run was gated on (always `passed` here;
    /// a failing report returns an error instead of a report).
    pub equilibrium: EquilibriumReport,
    /// §9.7 provenance of this result.
    pub provenance: AnalysisProvenance,
    /// Geometry-to-mesh association record of the actual solved scene
    /// mesh, as persisted in `results.json`. `None` only when building
    /// it failed for a mesh that solved; that failure is then named in
    /// `provenance.warnings` (`mesh_provenance_unavailable: ...`)
    /// instead of discarding a valid solve (see `run_structural_stages`).
    pub mesh_provenance: Option<MeshProvenance>,
    pub results_path: PathBuf,
    /// Ordered stage ledger of this run; on a successful run every stage is
    /// Completed in WorkflowStage::ORDER.
    pub stages: Vec<StageRecord>,
}

/// Schema tag of the saved workflow results file (`results.json`).
pub const WORKFLOW_RESULTS_SCHEMA: &str = "bb-workflow-results/1";

/// The only units string the provenance producer records. No hash
/// covers `provenance.units`, so load pins it exactly: a file
/// claiming other units was hand-edited and would mislabel every
/// SI number it carries. A future non-SI producer needs a schema
/// bump or a generalised binding, not a silent pass here.
pub const WORKFLOW_PROVENANCE_UNITS: &str = "SI (m, N, Pa, N*m)";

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
    /// §9.6 equilibrium report. Additive: results files written before it
    /// existed load with `None` (unknown, not assumed passing).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub equilibrium: Option<EquilibriumReport>,
    /// §9.7 analysis provenance. Additive, same `None`-for-old-files rule.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub provenance: Option<AnalysisProvenance>,
    /// Geometry-to-mesh association record of the embedded scene mesh
    /// (PLAN_55 P1/P3). Additive, same `None`-for-old-files rule; when
    /// present, load re-validates it against the embedded mesh and the
    /// analysis provenance's part/body identity.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mesh_provenance: Option<MeshProvenance>,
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
        parsed.validate_consistency(path)?;
        Ok(parsed)
    }

    /// Load-time consistency: the writer gates equilibrium before
    /// persistence and clones it into provenance, and provenance identity
    /// fields are exact receipt/scene quantities. A file that breaks those
    /// invariants was hand-edited or grafted from another run and must not
    /// present a false `passed` equilibrium or false provenance. Pre-E2
    /// files (both fields `None`) are unaffected. Exact equality is the
    /// right test: serde_json round-trips `f64` exactly, and an epsilon
    /// would re-open the lying-derived-fields hole. If equilibrium
    /// arithmetic ever changes, bump `WORKFLOW_RESULTS_SCHEMA`.
    fn validate_consistency(&self, path: &Path) -> Result<(), WorkflowError> {
        let invalid = |reason: String| WorkflowError::InvalidResults {
            path: path.display().to_string(),
            reason,
        };
        // Bind the file to its embedded scene/run unconditionally —
        // including pre-E2 files with no equilibrium/provenance block.
        // The writer only persists finite, equilibrated results whose
        // displacement/stress/failure rows are exactly the embedded
        // mesh's, in mesh order, with headline maxima, load-path and
        // receipt fields copied from those rows. A grafted or truncated
        // file breaks one of those identities and refuses by name
        // instead of displaying under a passing block. Exact equality
        // throughout (serde_json round-trips f64 exactly).
        let results = &self.run.results;
        validate_struct_results(results).map_err(|e| {
            invalid(format!(
                "stored results fail finite/equilibrium validation: {e}"
            ))
        })?;
        if self.scene.schema_version != CURRENT_SCHEMA_VERSION {
            return Err(invalid(format!(
                "embedded scene schema_version '{}' is not supported ('{CURRENT_SCHEMA_VERSION}')",
                self.scene.schema_version
            )));
        }
        // Pin the embedded scene to the sole producer's shape: the
        // one StructScene construction in run_structural_stages
        // hard-codes seed 0, bar_area_m2 1.0e-4, default (all-None)
        // sections, empty dirichlet_bcs/beam_loads/face_pressures
        // and None aero_field/gravity_mps2/centrifugal, with loads
        // only as point_loads. A file stating anything else was
        // hand-edited to claim loads/supports/sections the solve
        // never saw (or to hide behind the scene hash). Serde
        // defaults equal the producer shape (seed 0, bar_area_m2
        // 1.0e-4 via default_bar_area, sections default all-None,
        // empty vecs, None options), so legacy files with those
        // keys absent still load. `analysis` is not pinned here:
        // pre-field legacy files default it to TrussLinearStatic,
        // so it is pinned era-gated beside the receipt-solver check
        // below instead.
        {
            let scene = &self.scene;
            let mut deviations: Vec<String> = Vec::new();
            if scene.seed != 0 {
                deviations.push(format!("seed is {}, not 0", scene.seed));
            }
            if scene.bar_area_m2 != 1.0e-4 {
                deviations.push(format!("bar_area_m2 is {}, not 1.0e-4", scene.bar_area_m2));
            }
            if scene.sections.bar_area_m2.is_some()
                || scene.sections.beam_section.is_some()
                || scene.sections.shell_thickness_m.is_some()
            {
                deviations.push(format!(
                    "sections is {:?}, not all None (bar_area_m2/beam_section/\
                     shell_thickness_m)",
                    scene.sections
                ));
            }
            if !scene.dirichlet_bcs.is_empty() {
                deviations.push(format!(
                    "dirichlet_bcs holds {} entr(ies), not empty",
                    scene.dirichlet_bcs.len()
                ));
            }
            if !scene.beam_loads.is_empty() {
                deviations.push(format!(
                    "beam_loads holds {} entr(ies), not empty",
                    scene.beam_loads.len()
                ));
            }
            if !scene.face_pressures.is_empty() {
                deviations.push(format!(
                    "face_pressures holds {} entr(ies), not empty",
                    scene.face_pressures.len()
                ));
            }
            if scene.aero_field.is_some() {
                deviations.push("aero_field is present, not None".to_string());
            }
            if let Some(gravity) = scene.gravity_mps2 {
                deviations.push(format!("gravity_mps2 is {gravity:?}, not None"));
            }
            if scene.centrifugal.is_some() {
                deviations.push("centrifugal is present, not None".to_string());
            }
            if !deviations.is_empty() {
                return Err(invalid(format!(
                    "embedded scene shape is not the producer shape: {}; the \
                     producer persists seed 0, bar_area_m2 1.0e-4, all-None \
                     sections, empty dirichlet_bcs/beam_loads/face_pressures \
                     and None aero_field/gravity_mps2/centrifugal, with loads \
                     only as point_loads",
                    deviations.join("; ")
                )));
            }
        }
        // Pin the embedded mesh to the sole producer's shape
        // unconditionally (legacy files included): step_mesh keeps
        // only Tet4 volume elements, renumbers their ids to exactly
        // 0..n in order, records element_sets exactly
        // {"volume": [0..n]}, and builds node_sets groups that are
        // deduplicated, non-empty and in-range, after mesh.validate()
        // gates connectivity/finite/unique/non-degenerate. Without
        // this, a binding-emptied file (receipt input_hash empty, so
        // scene_hash is not recomputed; mesh_provenance absent, so
        // it is not validated) could flip tet4->quad4, rewrite
        // connectivity, renumber ids consistently across
        // mesh/stress/failure, or drop/invent sets and load clean.
        // Node-set order is pinned beside mesh_provenance only:
        // step_mesh sorts every surface group ascending and that
        // sort predates mesh_provenance, so an era file's groups
        // are strictly ascending, while pre-era files may be
        // unsorted. physical_tag is not pinned (Gmsh name or None).
        {
            let mesh = &self.scene.mesh;
            let mut deviations: Vec<String> = Vec::new();
            if mesh.nodes.is_empty() {
                deviations.push("nodes is empty".to_string());
            }
            if mesh.elements.is_empty() {
                deviations.push("elements is empty".to_string());
            }
            for (index, node) in mesh.nodes.iter().enumerate() {
                if node.iter().any(|v| !v.is_finite()) {
                    deviations.push(format!("node {index} coordinates {node:?} are non-finite"));
                }
            }
            for (index, element) in mesh.elements.iter().enumerate() {
                if element.id != index {
                    deviations.push(format!(
                        "element at index {index} has id {}, not {index}",
                        element.id
                    ));
                }
                if element.kind != ElementKind::Tet4 {
                    deviations.push(format!(
                        "element {index} kind is {:?}, not Tet4",
                        element.kind
                    ));
                }
                if element.nodes.len() != 4 {
                    deviations.push(format!(
                        "element {index} has {} nodes, not 4",
                        element.nodes.len()
                    ));
                }
                let mut seen: Vec<usize> = Vec::new();
                for &node in &element.nodes {
                    if node >= mesh.nodes.len() {
                        deviations.push(format!(
                            "element {index} node {node} is outside the embedded mesh \
                             ({} nodes)",
                            mesh.nodes.len()
                        ));
                    }
                    if seen.contains(&node) {
                        deviations
                            .push(format!("element {index} lists node {node} more than once"));
                    }
                    seen.push(node);
                }
            }
            let volume_ids: Vec<usize> = (0..mesh.elements.len()).collect();
            if mesh.element_sets.len() != 1 || mesh.element_sets.get("volume") != Some(&volume_ids)
            {
                let mut names: Vec<&str> = mesh.element_sets.keys().map(String::as_str).collect();
                names.sort_unstable();
                deviations.push(format!(
                    "element_sets holds {names:?}, not exactly {{\"volume\": [0..{}]}}",
                    mesh.elements.len()
                ));
            }
            let mut group_names: Vec<&str> = mesh.node_sets.keys().map(String::as_str).collect();
            group_names.sort_unstable();
            for name in group_names {
                let group = &mesh.node_sets[name];
                if group.is_empty() {
                    deviations.push(format!("node_sets group '{name}' is empty"));
                }
                let mut seen: std::collections::HashSet<usize> = std::collections::HashSet::new();
                for &node in group {
                    if node >= mesh.nodes.len() {
                        deviations.push(format!(
                            "node_sets group '{name}' node {node} is outside the \
                             embedded mesh ({} nodes)",
                            mesh.nodes.len()
                        ));
                    }
                    if !seen.insert(node) {
                        deviations.push(format!(
                            "node_sets group '{name}' lists node {node} more than once"
                        ));
                    }
                }
                // Era pin: step_mesh sorts every surface group
                // ascending, and that sort predates mesh_provenance,
                // so beside mesh_provenance a non-ascending adjacent
                // pair is a hand edit (e.g. a reversed group with
                // mesh_hash and the scene/input hashes re-synced),
                // not a legacy shape. Without mesh_provenance the
                // same order is the pre-era shape and still loads
                // (known residual).
                if self.mesh_provenance.is_some() {
                    for pair in group.windows(2) {
                        if pair[1] <= pair[0] {
                            deviations.push(format!(
                                "node_sets group '{name}' is not strictly ascending \
                                 beside mesh_provenance ({} followed by {}); \
                                 mesh_provenance marks a producer era whose \
                                 step_mesh already sorted every surface group, \
                                 so this order is a hand edit, not a legacy shape",
                                pair[0], pair[1]
                            ));
                            break;
                        }
                    }
                }
            }
            if !deviations.is_empty() {
                return Err(invalid(format!(
                    "embedded mesh shape is not the producer shape: {}; the \
                     producer persists non-empty finite nodes, non-empty Tet4 \
                     elements with ids exactly 0..n in order and four distinct \
                     in-range nodes each, element_sets exactly \
                     {{\"volume\": [0..n]}}, and node_sets groups that are \
                     non-empty, in-range, duplicate-free and, beside \
                     mesh_provenance, strictly ascending",
                    deviations.join("; ")
                )));
            }
        }
        // Bind the embedded scene's point_loads to the stored
        // applied_load_sum_n unconditionally (legacy files included):
        // with provenance absent the loads were bound to nothing (the
        // count check lives in the provenance branch), so a legacy
        // file could scale, empty or move them — or invent a moment
        // — and still present the stored results as that load case.
        // The scene-shape pin above leaves point_loads the sole load
        // source; the sole producer pushes only moment-[0.0; 3] loads
        // and check_meaningful_loading refuses empty, out-of-mesh and
        // non-finite ones before the solve. Assembly accumulates each
        // load into f_global per node in list order and recovery sums
        // f_global node-ascending into applied_load_sum_n, so the
        // re-derivation must aggregate per node in list order first,
        // then sum nodes ascending — a naive list-order sum can
        // differ in the last ulp. Exact equality (serde_json
        // round-trips f64 exactly); splitting one load into two
        // half-force entries on the same node keeps the per-node
        // aggregate and still loads. When an equilibrium block is
        // present, applied_load_moment_sum_nm binds too: recovery
        // sums node_position x f_global node-ascending about the
        // origin (recover.rs), and the rotational-couple term is
        // zero here because point-load moments are pinned [0.0; 3]
        // below and every other load source is pinned empty above,
        // so the cross sum over the per-node aggregates re-derives
        // it exactly. Equilibrium-absent legacy files keep the old
        // rule — their moment sum may predate the field (pre-M0
        // files default moment to [0.0; 3]) and stays unbound.
        // Residual, stated not hidden: a redistribution preserving
        // every per-node aggregate is undetectable — it is also
        // physically the identical load case.
        {
            let node_count = self.scene.mesh.nodes.len();
            let mut per_node = vec![[0.0_f64; 3]; node_count];
            let mut deviations: Vec<String> = Vec::new();
            if self.scene.point_loads.is_empty() {
                deviations.push("point_loads is empty".to_string());
            }
            for load in &self.scene.point_loads {
                if load.node >= node_count {
                    deviations.push(format!(
                        "point_loads node {} is outside the embedded mesh \
                         ({node_count} nodes)",
                        load.node
                    ));
                    continue;
                }
                if load.force.iter().any(|v| !v.is_finite()) {
                    deviations.push(format!(
                        "point_loads node {} force {:?} N is non-finite",
                        load.node, load.force
                    ));
                }
                if load.moment != [0.0; 3] {
                    deviations.push(format!(
                        "point_loads node {} moment {:?} N*m is not [0.0, 0.0, 0.0]",
                        load.node, load.moment
                    ));
                }
                for (slot, force) in per_node[load.node].iter_mut().zip(load.force) {
                    *slot += force;
                }
            }
            let mut applied_load_sum_n = [0.0_f64; 3];
            for node_force in &per_node {
                for (slot, force) in applied_load_sum_n.iter_mut().zip(node_force) {
                    *slot += force;
                }
            }
            if applied_load_sum_n != results.applied_load_sum_n {
                deviations.push(format!(
                    "point_loads sum to {applied_load_sum_n:?} N, not the stored \
                     applied_load_sum_n {:?} N",
                    results.applied_load_sum_n
                ));
            }
            if self.equilibrium.is_some() {
                let mut applied_load_moment_sum_nm = [0.0_f64; 3];
                for (p, f) in self.scene.mesh.nodes.iter().zip(&per_node) {
                    applied_load_moment_sum_nm[0] += p[1] * f[2] - p[2] * f[1];
                    applied_load_moment_sum_nm[1] += p[2] * f[0] - p[0] * f[2];
                    applied_load_moment_sum_nm[2] += p[0] * f[1] - p[1] * f[0];
                }
                if applied_load_moment_sum_nm != results.applied_load_moment_sum_nm {
                    deviations.push(format!(
                        "point_loads moment-sum to {applied_load_moment_sum_nm:?} N*m \
                         about the origin, not the stored \
                         applied_load_moment_sum_nm {:?} N*m",
                        results.applied_load_moment_sum_nm
                    ));
                }
            }
            if !deviations.is_empty() {
                return Err(invalid(format!(
                    "embedded scene point_loads do not bind to the stored \
                     applied_load_sum_n/applied_load_moment_sum_nm: {}; the \
                     producer persists non-empty, in-mesh, finite, moment-free \
                     point_loads summing exactly to applied_load_sum_n and, \
                     when equilibrium is present, moment-summing exactly to \
                     applied_load_moment_sum_nm",
                    deviations.join("; ")
                )));
            }
        }
        if results.nodal_displacements_m.len() != self.scene.mesh.nodes.len() {
            return Err(invalid(format!(
                "nodal_displacements_m has {} rows for {} embedded mesh nodes; \
                 the results do not belong to the embedded scene",
                results.nodal_displacements_m.len(),
                self.scene.mesh.nodes.len()
            )));
        }
        // Bind the embedded scene's fixed-support preset
        // unconditionally (legacy files included): the sole producer
        // persists exactly one Fixed preset over the resolved fixed
        // face, and the solver holds those nodes at exactly zero
        // displacement. Without this, a hand-edited legacy file could
        // drop/replace/duplicate the preset (or point it outside the
        // mesh) and still present results as if that support had
        // constrained the solve. Node order is pinned beside
        // mesh_provenance only (era pin below): the producer sorts
        // the resolved fixed nodes ascending and dedups them, and
        // that sort predates mesh_provenance, so an era file's
        // Fixed nodes are strictly ascending, while pre-era files
        // may be unsorted.
        let fixed_nodes = match self.scene.constraint_presets.as_slice() {
            [ConstraintPreset::Fixed { nodes }] => nodes,
            presets => {
                return Err(invalid(format!(
                    "scene constraint_presets holds {} preset(s), not exactly one Fixed \
                     preset; the producer persists exactly one Fixed preset for the \
                     resolved fixed face",
                    presets.len()
                )));
            }
        };
        if fixed_nodes.is_empty() {
            return Err(invalid(
                "scene constraint_presets Fixed preset has no nodes; the producer \
                 persists the resolved fixed face's nodes"
                    .to_string(),
            ));
        }
        let mut seen_fixed: Vec<usize> = Vec::new();
        for &node in fixed_nodes {
            if node >= self.scene.mesh.nodes.len() {
                return Err(invalid(format!(
                    "scene constraint_presets Fixed node {node} is outside the embedded \
                     mesh ({} nodes)",
                    self.scene.mesh.nodes.len()
                )));
            }
            if seen_fixed.contains(&node) {
                return Err(invalid(format!(
                    "scene constraint_presets Fixed node {node} is listed twice"
                )));
            }
            seen_fixed.push(node);
            if results.nodal_displacements_m[node] != [0.0; 3] {
                return Err(invalid(format!(
                    "scene constraint_presets Fixed node {node} has displacement {:?} m, \
                     not exactly [0.0, 0.0, 0.0]; a fixed support does not move in \
                     the stored results",
                    results.nodal_displacements_m[node]
                )));
            }
        }
        // Era pin: the producer's pre-solve rigid-body gate
        // (check_rigid_body_constraint, §9.5) refuses a fixed set
        // spanning fewer than 3 non-collinear positions, and that
        // gate predates mesh_provenance, so beside mesh_provenance
        // a Fixed preset that fails it is a hand edit (e.g.
        // truncated to one node with fixed_node_count and the
        // hashes re-synced), not a legacy shape. Without
        // mesh_provenance the same set is the pre-era shape and
        // still loads (known residual).
        if self.mesh_provenance.is_some() {
            // Era pin: the producer sorts the resolved fixed nodes
            // ascending and dedups them (sort_unstable + dedup)
            // before persisting the Fixed preset, and that sort
            // predates mesh_provenance, so beside mesh_provenance
            // a non-ascending adjacent pair is a hand edit (e.g. a
            // reversed preset with the scene/input hashes
            // re-synced), not a legacy shape. Without
            // mesh_provenance the same order is the pre-era shape
            // and still loads (known residual).
            for pair in fixed_nodes.windows(2) {
                if pair[1] <= pair[0] {
                    return Err(invalid(format!(
                        "scene constraint_presets Fixed nodes are not strictly \
                         ascending beside mesh_provenance ({} followed by {}); \
                         mesh_provenance marks a producer era whose fixed-node \
                         resolution already sorted and deduped the resolved \
                         fixed face, so this order is a hand edit, not a \
                         legacy shape",
                        pair[0], pair[1]
                    )));
                }
            }
            let fixed_positions: Vec<[f64; 3]> = fixed_nodes
                .iter()
                .map(|&node| self.scene.mesh.nodes[node])
                .collect();
            check_rigid_body_constraint(&fixed_positions).map_err(|e| {
                invalid(format!(
                    "scene constraint_presets Fixed nodes fail the rigid-body \
                     constraint beside mesh_provenance: {e}; mesh_provenance \
                     marks a producer era whose pre-solve gate already required \
                     at least 3 non-collinear fixed positions, so this fixed \
                     set is a hand edit, not a legacy shape"
                ))
            })?;
            // Era pin: the producer's pre-solve meaningful-loading
            // gate (check_meaningful_loading, §9.5) runs on the
            // exact point_loads it persists — refusing an empty
            // set, loads cancelling at every node, and loads acting
            // entirely on fixed nodes — and that gate predates
            // mesh_provenance, so beside mesh_provenance a
            // point_loads set the gate refuses (e.g. a huge
            // cancelling pair prepended at a fixed node, with
            // point_load_count and the hashes re-synced) is a hand
            // edit, not a legacy shape. Without mesh_provenance the
            // same set is the pre-era shape and still loads (known
            // residual). A small cancelling pair under the gate
            // tolerance stays undetectable, exactly as it is at the
            // producer gate itself.
            check_meaningful_loading(&self.scene.point_loads, &self.scene.mesh.nodes, fixed_nodes)
                .map_err(|e| {
                    invalid(format!(
                        "scene point_loads fail the meaningful-loading gate beside \
                     mesh_provenance: {e}; mesh_provenance marks a producer era \
                     whose pre-solve gate already refused meaningless loading \
                     on the exact persisted point_loads, so this load set is a \
                     hand edit, not a legacy shape"
                    ))
                })?;
        }
        let mesh_element_ids: Vec<usize> = self.scene.mesh.elements.iter().map(|e| e.id).collect();
        let stress_element_ids: Vec<usize> = results
            .element_stresses
            .iter()
            .map(|e| e.element_id)
            .collect();
        if stress_element_ids != mesh_element_ids {
            return Err(invalid(
                "element_stresses element ids do not match the embedded mesh \
                 elements in order; the results do not belong to the embedded scene"
                    .to_string(),
            ));
        }
        let failure_element_ids: Vec<usize> =
            self.failure.elements.iter().map(|e| e.element_id).collect();
        if failure_element_ids != mesh_element_ids {
            return Err(invalid(
                "failure element ids do not match the embedded mesh elements \
                 in order; the failure report does not belong to the embedded scene"
                    .to_string(),
            ));
        }
        // Bind face_bindings to the embedded scene: it is the only
        // top-level results block covered by no hash, and the sole
        // producer persists the BTreeMap values of the CAD-face
        // mapping — non-empty (a fixed face must resolve), ascending
        // unique kernel_face_id, unique claimed surface_group, and
        // node_count exactly the embedded mesh node set for that
        // group (non-empty nodes; the producer refuses a group with
        // no nodes). The recorded errors/confidence are also bound
        // internally below. Accept-or-fix (decision pending): the
        // ascending-order pin — drop it if set semantics are
        // preferred over producer order.
        if self.face_bindings.is_empty() {
            return Err(invalid(
                "face_bindings is empty; a saved workflow result always \
                 binds at least the fixed face to a surface group"
                    .to_string(),
            ));
        }
        let mut claimed_groups: Vec<&str> = Vec::new();
        for (index, binding) in self.face_bindings.iter().enumerate() {
            if index > 0 && binding.kernel_face_id <= self.face_bindings[index - 1].kernel_face_id {
                return Err(invalid(format!(
                    "face_bindings kernel_face_id {} at index {index} does not \
                     strictly ascend past {}; the producer persists bindings \
                     in ascending kernel_face_id order",
                    binding.kernel_face_id,
                    self.face_bindings[index - 1].kernel_face_id
                )));
            }
            if claimed_groups.contains(&binding.surface_group.as_str()) {
                return Err(invalid(format!(
                    "face_bindings surface_group '{}' is claimed by more than \
                     one kernel face; each surface group binds one face",
                    binding.surface_group
                )));
            }
            claimed_groups.push(binding.surface_group.as_str());
            let nodes = self
                .scene
                .mesh
                .node_sets
                .get(&binding.surface_group)
                .ok_or_else(|| {
                    invalid(format!(
                        "face_bindings surface_group '{}' (kernel face {}) has \
                         no node set in the embedded scene mesh",
                        binding.surface_group, binding.kernel_face_id
                    ))
                })?;
            if nodes.is_empty() || binding.node_count != nodes.len() {
                return Err(invalid(format!(
                    "face_bindings node_count {} for surface_group '{}' \
                     (kernel face {}) does not match the {} nodes in the \
                     embedded scene mesh node set",
                    binding.node_count,
                    binding.surface_group,
                    binding.kernel_face_id,
                    nodes.len()
                )));
            }
            // Bind the recorded association quality internally: no
            // hash covers face_bindings, so fabricated confidence /
            // negative errors used to load clean. Unconditionally,
            // errors are finite and non-negative, confidence is in
            // [0, 1], and a recorded score margin is finite and
            // non-negative. When tolerance provenance is present
            // (every producer binding records it), the tolerance
            // itself must validate, the errors must lie within it,
            // confidence must equal the producer's exact formula
            // over the recorded errors/tolerances (f64 equality:
            // serde_json round-trips f64 exactly, so no invented
            // tolerance), and candidates/margin must satisfy the
            // producer's identities. Tolerance absent is a legacy
            // binding and still loads on the unconditional checks —
            // unless mesh_provenance is present: tolerance provenance
            // predates the mesh_provenance record, so a producer era
            // that wrote mesh_provenance always recorded the policy,
            // and stripping it beside that record is a hand edit
            // disabling the confidence/margin identities below, not a
            // legacy shape. Residual: without mesh_provenance the
            // same stripped binding still loads — that pre-era shape
            // cannot be distinguished from a genuine older file here.
            if !binding.area_rel_error.is_finite()
                || binding.area_rel_error < 0.0
                || !binding.centroid_error_m.is_finite()
                || binding.centroid_error_m < 0.0
                || !(0.0..=1.0).contains(&binding.confidence)
                || binding
                    .score_margin
                    .is_some_and(|margin| !margin.is_finite() || margin < 0.0)
            {
                return Err(invalid(format!(
                    "face_bindings surface_group '{}' (kernel face {}) has \
                     invalid association quality: area_rel_error {}, \
                     centroid_error_m {}, confidence {}, score_margin {:?}; \
                     errors and margin must be finite and non-negative \
                     and confidence in [0, 1]",
                    binding.surface_group,
                    binding.kernel_face_id,
                    binding.area_rel_error,
                    binding.centroid_error_m,
                    binding.confidence,
                    binding.score_margin
                )));
            }
            if self.mesh_provenance.is_some() && binding.tolerance.is_none() {
                return Err(invalid(format!(
                    "face_bindings surface_group '{}' (kernel face {}) records no \
                     tolerance policy beside mesh_provenance: tolerance provenance \
                     predates mesh_provenance, so a producer that wrote \
                     mesh_provenance always recorded the policy — its absence is a \
                     hand edit, not a legacy binding",
                    binding.surface_group, binding.kernel_face_id
                )));
            }
            if let Some(tolerance) = binding.tolerance {
                tolerance.validate().map_err(|e| {
                    invalid(format!(
                        "face_bindings surface_group '{}' (kernel face {}) \
                         records an invalid tolerance policy: {e}",
                        binding.surface_group, binding.kernel_face_id
                    ))
                })?;
                // The producer always binds under the DEFAULT_*
                // constants for these two fields, so a recorded
                // deviation is a rewrite even when confidence/margin
                // are recomputed to match. Exact equality, as above.
                // centroid_tol_m is mesh-derived and pinned below,
                // beside mesh_provenance.
                if tolerance.area_rel_tol != DEFAULT_FACE_AREA_REL_TOL
                    || tolerance.ambiguity_score_gap != DEFAULT_FACE_AMBIGUITY_SCORE_GAP
                {
                    return Err(invalid(format!(
                        "face_bindings surface_group '{}' (kernel face {}) \
                         records tolerance area_rel_tol {} and \
                         ambiguity_score_gap {} but the producer always \
                         binds under area_rel_tol {DEFAULT_FACE_AREA_REL_TOL} \
                         and ambiguity_score_gap \
                         {DEFAULT_FACE_AMBIGUITY_SCORE_GAP}; the recorded \
                         tolerance policy is not the producer's",
                        binding.surface_group,
                        binding.kernel_face_id,
                        tolerance.area_rel_tol,
                        tolerance.ambiguity_score_gap
                    )));
                }
                // centroid_tol_m is mesh-derived, not a constant: the
                // producer stamps (global_size_m * 0.05).max(1e-5) on
                // every binding, and provenance.mesh_global_size_m
                // copies that same global size, so beside
                // mesh_provenance every genuine binding satisfies the
                // identity exactly (f64 equality, as above). A widened
                // centroid_tol_m with confidence recomputed is a
                // rewrite, not a legacy shape. Residual: a joint
                // rewrite of centroid_tol_m and mesh_global_size_m
                // that keeps the identity is undetectable here, and
                // without mesh_provenance (or provenance) the same
                // widened binding still loads — that pre-era shape
                // cannot be distinguished from a genuine older file.
                if self.mesh_provenance.is_some() {
                    if let Some(provenance) = &self.provenance {
                        let expected =
                            (provenance.mesh_global_size_m * 0.05).max(1e-5);
                        if tolerance.centroid_tol_m != expected {
                            return Err(invalid(format!(
                                "face_bindings surface_group '{}' (kernel face {}) \
                                 records tolerance centroid_tol_m {} beside \
                                 mesh_provenance but provenance \
                                 mesh_global_size_m {} gives centroid_tol_m \
                                 {expected}; the producer always binds under \
                                 (mesh_global_size_m * 0.05).max(1e-5), so the \
                                 recorded tolerance policy is not the \
                                 producer's",
                                binding.surface_group,
                                binding.kernel_face_id,
                                tolerance.centroid_tol_m,
                                provenance.mesh_global_size_m
                            )));
                        }
                    }
                }
                if binding.area_rel_error > tolerance.area_rel_tol
                    || binding.centroid_error_m > tolerance.centroid_tol_m
                {
                    return Err(invalid(format!(
                        "face_bindings surface_group '{}' (kernel face {}) \
                         records errors outside its tolerance policy: \
                         area_rel_error {} (tol {}), centroid_error_m {} \
                         (tol {}); the producer only binds within tolerance",
                        binding.surface_group,
                        binding.kernel_face_id,
                        binding.area_rel_error,
                        tolerance.area_rel_tol,
                        binding.centroid_error_m,
                        tolerance.centroid_tol_m
                    )));
                }
                let normalized = 0.5 * (binding.area_rel_error / tolerance.area_rel_tol)
                    + 0.5 * (binding.centroid_error_m / tolerance.centroid_tol_m);
                let confidence = (1.0 - normalized).clamp(0.0, 1.0);
                if binding.confidence != confidence {
                    return Err(invalid(format!(
                        "face_bindings surface_group '{}' (kernel face {}) \
                         records confidence {} but its recorded errors and \
                         tolerance policy give {confidence}; confidence is \
                         derived, not free-standing",
                        binding.surface_group, binding.kernel_face_id, binding.confidence
                    )));
                }
                if binding.candidates_considered == 0
                    || (binding.candidates_considered == 1) != binding.score_margin.is_none()
                    || binding
                        .score_margin
                        .is_some_and(|margin| margin < tolerance.ambiguity_score_gap)
                {
                    return Err(invalid(format!(
                        "face_bindings surface_group '{}' (kernel face {}) \
                         records candidates_considered {} with score_margin \
                         {:?} (ambiguity_score_gap {}); the producer records \
                         at least one candidate, a margin exactly when more \
                         than one candidate matched, and never binds below \
                         the ambiguity gap",
                        binding.surface_group,
                        binding.kernel_face_id,
                        binding.candidates_considered,
                        binding.score_margin,
                        tolerance.ambiguity_score_gap
                    )));
                }
                // Score-margin upper bound, era-gated beside
                // mesh_provenance like the centroid_tol_m pin above:
                // the producer scores only candidates already within
                // tolerance as area_rel + centroid_dist /
                // centroid_tol_m * 0.01, so no candidate score
                // exceeds area_rel_tol + 0.01, and score_margin
                // (second-best minus best, the recorded errors being
                // the best candidate's) cannot exceed that bound
                // minus the best score recomputed from the recorded
                // errors. Exact f64 comparison, no invented
                // tolerance: every operation is monotone, so a
                // genuine margin never rounds past the bound. A
                // larger margin beside mesh_provenance is invented,
                // not a legacy shape. Residual: without
                // mesh_provenance the same over-bound margin still
                // loads — that pre-era shape cannot be distinguished
                // from a genuine older file here.
                if self.mesh_provenance.is_some() {
                    if let Some(margin) = binding.score_margin {
                        let best_score = binding.area_rel_error
                            + binding.centroid_error_m / tolerance.centroid_tol_m * 0.01;
                        let max_margin = (tolerance.area_rel_tol + 0.01) - best_score;
                        if margin > max_margin {
                            return Err(invalid(format!(
                                "face_bindings surface_group '{}' (kernel face {}) \
                                 records score_margin {margin} beside \
                                 mesh_provenance but its recorded errors give a \
                                 best candidate score of {best_score} and no \
                                 candidate within tolerance scores above \
                                 area_rel_tol {} + 0.01, so score_margin cannot \
                                 exceed {max_margin}; the recorded margin is not \
                                 producer output",
                                binding.surface_group,
                                binding.kernel_face_id,
                                tolerance.area_rel_tol
                            )));
                        }
                    }
                }
                // Candidates-considered upper bound, era-gated beside
                // mesh_provenance like the score-margin pin above:
                // the producer counts only surface groups already
                // within tolerance (its pool is
                // volume.surface_groups, filtered), so the count
                // cannot exceed the number of surface groups in the
                // mesh, for which the embedded scene.mesh.node_sets
                // group count is the in-file record. A larger count
                // beside mesh_provenance is invented, not a legacy
                // shape. Accept-or-fix (decision pending): the
                // producer pool is volume.surface_groups while this
                // pin reads the in-file node_sets — if a genuine
                // producer era can persist fewer node_sets groups
                // than surface_groups, this bound needs the pool
                // persisted (or the pin relaxed) rather than a
                // silent pass. Residual: without mesh_provenance the
                // same over-bound count still loads — that pre-era
                // shape cannot be distinguished from a genuine older
                // file here.
                if self.mesh_provenance.is_some()
                    && binding.candidates_considered > self.scene.mesh.node_sets.len()
                {
                    return Err(invalid(format!(
                        "face_bindings surface_group '{}' (kernel face {}) \
                         records candidates_considered {} beside \
                         mesh_provenance but the embedded mesh holds only \
                         {} node_sets group(s); the producer counts only \
                         surface groups within tolerance, so \
                         candidates_considered cannot exceed the surface \
                         group count beside mesh_provenance — the recorded \
                         count is not producer output",
                        binding.surface_group,
                        binding.kernel_face_id,
                        binding.candidates_considered,
                        self.scene.mesh.node_sets.len()
                    )));
                }
            }
        }
        // Era pin: the producer resolves the fixed face through a
        // bound surface group (the Fixed preset holds that group's
        // nodes), and that resolution predates mesh_provenance, so
        // beside mesh_provenance every Fixed node must lie in the
        // union of node_sets[binding.surface_group] over
        // face_bindings; a Fixed node in no bound surface group
        // (e.g. the bindings covering it dropped — face_bindings
        // is covered by no hash, so no re-sync is needed) is a
        // hand edit, not a legacy shape. Without mesh_provenance
        // the same file is the pre-era shape and still loads
        // (known residual). Residual: this is necessary, not
        // sufficient — a Fixed set covered by bound groups other
        // than the resolved fixed face's own group still passes.
        if self.mesh_provenance.is_some() {
            for &node in fixed_nodes {
                let bound = self.face_bindings.iter().any(|binding| {
                    self.scene
                        .mesh
                        .node_sets
                        .get(&binding.surface_group)
                        .is_some_and(|group| group.contains(&node))
                });
                if !bound {
                    return Err(invalid(format!(
                        "scene constraint_presets Fixed node {node} lies in no bound \
                         surface group beside mesh_provenance; mesh_provenance marks a \
                         producer era whose fixed-face resolution already bound the \
                         fixed face to a surface group holding every Fixed node, so \
                         this Fixed node is a hand edit, not a legacy shape"
                    )));
                }
            }
        }
        // Era pin: the producer resolves each load face through a
        // bound surface group (run_structural_stages looks the
        // face up in face_bindings, integrate_surface_load emits
        // only that bound group's surface vertices, and the
        // node_sets are built from the same surface elements;
        // the full bindings are persisted), and that resolution
        // predates mesh_provenance, so beside mesh_provenance
        // every point_loads node must lie in the union of
        // node_sets[binding.surface_group] over face_bindings; a
        // point_loads node in no bound surface group (e.g. the
        // bindings covering it dropped — face_bindings is covered
        // by no hash, so no re-sync is needed) is a hand edit,
        // not a legacy shape. Without mesh_provenance the same
        // file is the pre-era shape and still loads (known
        // residual). Residual: this is necessary, not sufficient
        // — a load set covered by bound groups other than the
        // resolved load face's own group still passes, so
        // dropping only the load face's binding may still load
        // if other bound groups cover every load node.
        if self.mesh_provenance.is_some() {
            for load in &self.scene.point_loads {
                let node = load.node;
                let bound = self.face_bindings.iter().any(|binding| {
                    self.scene
                        .mesh
                        .node_sets
                        .get(&binding.surface_group)
                        .is_some_and(|group| group.contains(&node))
                });
                if !bound {
                    return Err(invalid(format!(
                        "scene point_loads node {node} lies in no bound \
                         surface group beside mesh_provenance; mesh_provenance marks a \
                         producer era whose load-face resolution already bound the \
                         load face to a surface group holding every point_loads node, so \
                         this point_loads node is a hand edit, not a legacy shape"
                    )));
                }
            }
        }
        // Bind the failure block to its inputs: it is covered by no
        // hash, and the sole producer assesses the element stresses
        // under FailurePolicy::default() (VonMisesYield, no required
        // factor, no display bands) against the scene material's
        // yield. Exact equality throughout, as above; a future
        // policy/criterion needs a schema bump or a generalised
        // binding, not a silent pass here. Accept-or-fix (decision
        // pending): criterion pin, required_safety_factor Some
        // refuses, display_band Some refuses, and provenance yield
        // None/mismatch refuses (below). A future required-factor
        // policy needs a schema bump, not a silent pass here.
        if self.failure.criterion != FailureCriterion::VonMisesYield {
            return Err(invalid(format!(
                "failure criterion '{}' is not 'von_mises_yield'; this workflow \
                 only produces von Mises yield assessments",
                self.failure.criterion.as_str()
            )));
        }
        if let Some(required) = self.failure.required_safety_factor {
            return Err(invalid(format!(
                "failure required_safety_factor is {required}; this workflow \
                 assesses under FailurePolicy::default(), which records no \
                 required_safety_factor, so an accepted/all_accepted verdict \
                 derived from one is not producer output"
            )));
        }
        let mut allowable_value_pa: Option<f64> = None;
        // Every row's allowable is cloned from the single material
        // record, so its source and reference_temperature_k are
        // identical on all rows; track the first row's and refuse a
        // graft on any later row. Beside mesh_provenance the source
        // also cannot be blank: the producer's material gate refuses
        // a blank/whitespace record source before solving, so a
        // uniformly blanked source is a hand edit, not a legacy
        // shape. The same gate refuses a blank/whitespace record
        // name, recorded as every row's allowable material (and as
        // scene.material / provenance.material.name /
        // receipt.material_name, which are only equality-checked
        // against each other), so beside mesh_provenance a blank
        // allowable material is likewise a hand edit. A uniform
        // rewrite to a different non-blank source or material name
        // (and any reference_temperature_k rewrite) remains
        // undetectable (known residual).
        let mut allowable_source: Option<&str> = None;
        let mut allowable_reference_temperature_k: Option<Option<f64>> = None;
        for (element, stress) in self
            .failure
            .elements
            .iter()
            .zip(results.element_stresses.iter())
        {
            if element.criterion != self.failure.criterion
                || !element.utilisation.is_finite()
                || element.utilisation < 0.0
                || !element.governing_stress_pa.is_finite()
                || element
                    .safety_factor
                    .is_some_and(|sf| !sf.is_finite() || sf < 0.0)
                || element.allowables.iter().any(|a| !a.value_pa.is_finite())
            {
                return Err(invalid(format!(
                    "failure assessment for element {} is inconsistent or non-finite",
                    element.element_id
                )));
            }
            // failure::von_mises_pa, not stress.von_mises_pa: the
            // producer's arithmetic association is the identity.
            let expected_governing = von_mises_pa(stress.voigt_stress_pa);
            if element.governing_stress_pa != expected_governing {
                return Err(invalid(format!(
                    "failure governing_stress_pa for element {} is {} Pa, not the \
                     von Mises stress {} Pa of its stored Voigt row",
                    element.element_id, element.governing_stress_pa, expected_governing
                )));
            }
            if element.allowables.len() != 1 {
                return Err(invalid(format!(
                    "failure allowables for element {} has {} entries, not the \
                     single strength.yield_pa allowable the producer records",
                    element.element_id,
                    element.allowables.len()
                )));
            }
            let allowable = &element.allowables[0];
            if allowable.property != "strength.yield_pa" {
                return Err(invalid(format!(
                    "failure allowable property for element {} is '{}', not \
                     'strength.yield_pa'",
                    element.element_id, allowable.property
                )));
            }
            if allowable.material != self.scene.material {
                return Err(invalid(format!(
                    "failure allowable material for element {} is '{}', not the \
                     embedded scene material '{}'",
                    element.element_id, allowable.material, self.scene.material
                )));
            }
            if allowable.value_pa <= 0.0 {
                return Err(invalid(format!(
                    "failure allowable value_pa for element {} is {} Pa, not positive",
                    element.element_id, allowable.value_pa
                )));
            }
            if let Some(expected) = allowable_value_pa {
                if allowable.value_pa != expected {
                    return Err(invalid(format!(
                        "failure allowable value_pa for element {} is {} Pa, not \
                         the {} Pa recorded for the other elements",
                        element.element_id, allowable.value_pa, expected
                    )));
                }
            } else {
                allowable_value_pa = Some(allowable.value_pa);
            }
            if self.mesh_provenance.is_some() && allowable.material.trim().is_empty() {
                return Err(invalid(format!(
                    "failure allowable material for element {} is blank beside \
                     mesh_provenance: mesh_provenance marks a producer era whose \
                     material gate already required a record name, so a blank \
                     allowable material is a hand edit, not a legacy shape",
                    element.element_id
                )));
            }
            if self.mesh_provenance.is_some() && allowable.source.trim().is_empty() {
                return Err(invalid(format!(
                    "failure allowable source for element {} is blank beside \
                     mesh_provenance: mesh_provenance marks a producer era whose \
                     material gate already required a record source, so a blank \
                     allowable source is a hand edit, not a legacy shape",
                    element.element_id
                )));
            }
            if let Some(expected) = allowable_source {
                if allowable.source != expected {
                    return Err(invalid(format!(
                        "failure allowable source for element {} is '{}', not \
                         the '{}' recorded for the other elements",
                        element.element_id, allowable.source, expected
                    )));
                }
            } else {
                allowable_source = Some(&allowable.source);
            }
            if let Some(expected) = allowable_reference_temperature_k {
                if allowable.reference_temperature_k != expected {
                    return Err(invalid(format!(
                        "failure allowable reference_temperature_k for element {} \
                         is {:?}, not the {:?} recorded for the other elements",
                        element.element_id, allowable.reference_temperature_k, expected
                    )));
                }
            } else {
                allowable_reference_temperature_k = Some(allowable.reference_temperature_k);
            }
            if element.utilisation != element.governing_stress_pa / allowable.value_pa {
                return Err(invalid(format!(
                    "failure utilisation for element {} is {}, not \
                     governing_stress_pa / allowable value_pa ({})",
                    element.element_id,
                    element.utilisation,
                    element.governing_stress_pa / allowable.value_pa
                )));
            }
            let expected_sf = if element.utilisation > 0.0 {
                Some(1.0 / element.utilisation)
            } else {
                None
            };
            if element.safety_factor != expected_sf {
                return Err(invalid(format!(
                    "failure safety_factor for element {} does not match its utilisation",
                    element.element_id
                )));
            }
            let expected_accepted = self
                .failure
                .required_safety_factor
                .zip(element.safety_factor)
                .map(|(required, sf)| sf >= required);
            if element.accepted != expected_accepted {
                return Err(invalid(format!(
                    "failure accepted for element {} is {:?}, not {:?} from its \
                     safety_factor and required_safety_factor",
                    element.element_id, element.accepted, expected_accepted
                )));
            }
            if element.display_band.is_some() {
                return Err(invalid(format!(
                    "failure display_band for element {} is {:?}; this workflow \
                     produces no display bands",
                    element.element_id, element.display_band
                )));
            }
        }
        let expected_min_sf = self
            .failure
            .elements
            .iter()
            .filter_map(|e| e.safety_factor)
            .fold(None, |acc: Option<f64>, sf| {
                Some(acc.map_or(sf, |a| a.min(sf)))
            });
        if self.failure.min_safety_factor != expected_min_sf
            || self.failure.all_accepted
                != self
                    .failure
                    .required_safety_factor
                    .and_then(|required| expected_min_sf.map(|min_sf| min_sf >= required))
            || self
                .failure
                .required_safety_factor
                .is_some_and(|r| !r.is_finite() || r <= 0.0)
        {
            return Err(invalid(
                "failure min_safety_factor/all_accepted do not match its element rows".to_string(),
            ));
        }
        let max_displacement = results
            .nodal_displacements_m
            .iter()
            .fold(0.0_f64, |acc, u| acc.max(vec_mag(*u)));
        let max_von_mises = results
            .element_stresses
            .iter()
            .fold(0.0_f64, |acc, e| acc.max(e.von_mises_pa));
        let max_abs_axial = results
            .element_stresses
            .iter()
            .fold(0.0_f64, |acc, e| acc.max(e.axial_stress_pa.abs()));
        if results.max_displacement_m != max_displacement
            || results.max_von_mises_pa != max_von_mises
            || results.max_abs_axial_stress_pa != max_abs_axial
        {
            return Err(invalid(
                "headline maxima do not match the stored displacement/stress rows".to_string(),
            ));
        }
        // Bind the yield safety factor to its producer identity:
        // recover.rs computes yield_pa / max(max_von_mises,
        // max_abs_axial) (None iff peak stress is zero), and the
        // bound failure allowable is that same yield_pa, since the
        // workflow failure assessment refuses missing strength.
        // Without this, a legacy file (empty receipt binding) could
        // inflate or null the recorded safety factor and load clean.
        if let Some(allowable) = allowable_value_pa {
            let peak_stress = max_von_mises.max(max_abs_axial);
            let expected = if peak_stress > 0.0 {
                Some(allowable / peak_stress)
            } else {
                None
            };
            if results.min_safety_factor_yield != expected {
                return Err(invalid(format!(
                    "run results min_safety_factor_yield {:?} does not match \
                     failure allowable {allowable} Pa / peak stress \
                     {peak_stress} Pa ({expected:?}); results are derived \
                     from the run, not free-standing",
                    results.min_safety_factor_yield
                )));
            }
        }
        let mut ranked: Vec<(usize, f64)> = results
            .element_stresses
            .iter()
            .map(|e| (e.element_id, e.von_mises_pa))
            .collect();
        ranked.sort_by(|a, b| b.1.total_cmp(&a.1));
        let top_element_ids: Vec<usize> = ranked.iter().take(5).map(|x| x.0).collect();
        if results.load_path.top_element_ids != top_element_ids
            || results.load_path.peak_von_mises_pa != max_von_mises
            || results.load_path.summary
                != format!(
                    "peak von Mises {:.3} MPa; primary load path carried by elements {:?}",
                    max_von_mises * 1e-6,
                    top_element_ids
                )
        {
            return Err(invalid(
                "load_path summary does not match the stored element stresses".to_string(),
            ));
        }
        let receipt = &self.run.receipt;
        if receipt.status != "completed"
            || receipt.seed != self.scene.seed
            || receipt.max_displacement_m != results.max_displacement_m
            || receipt.max_abs_axial_stress_pa != results.max_abs_axial_stress_pa
            || receipt.max_von_mises_pa != results.max_von_mises_pa
        {
            return Err(invalid(
                "run receipt status/seed/maxima do not match the embedded scene/results"
                    .to_string(),
            ));
        }
        // Pin scene.analysis on era-marked files: receipt.solver is
        // derived from scene.analysis just below and
        // provenance.solver is cross-checked against the receipt,
        // so flipping all three to truss_linear_static with the
        // receipt binding emptied would present this Tet4
        // linear-static solve as a truss solve. The sole producer
        // hard-codes LinearStatic, so a file carrying any
        // current-era marker (equilibrium, provenance, or a
        // non-empty receipt input_hash) must state linear_static.
        // Marker-absent legacy files are untouched: pre-field files
        // default analysis to TrussLinearStatic and still load
        // (residual: such a file can still present as truss).
        let era_marked = self.equilibrium.is_some()
            || self.provenance.is_some()
            || !receipt.input_hash.is_empty();
        if era_marked && self.scene.analysis != StructAnalysisKind::LinearStatic {
            return Err(invalid(
                "embedded scene analysis is 'truss_linear_static', not \
                 'linear_static': an era-marked results file (equilibrium, \
                 provenance, or receipt input_hash present) was produced \
                 by the linear-static workflow, so its analysis cannot \
                 claim a truss solve"
                    .to_string(),
            ));
        }
        let expected_solver = match self.scene.analysis {
            StructAnalysisKind::TrussLinearStatic => "truss_linear_static",
            StructAnalysisKind::LinearStatic => "linear_static",
        };
        if receipt.solver != expected_solver {
            return Err(invalid(format!(
                "run receipt solver '{}' does not match the embedded scene analysis \
                 ('{expected_solver}')",
                receipt.solver
            )));
        }
        // Pin the receipt identity shapes unconditionally: the sole
        // producer (recover.rs) always writes a
        // struct-<12 lowercase hex> run_id (input-hash prefix; an
        // E2-era scene-hash prefix has the same shape), 64-char
        // lowercase-hex scene_hash/results_hash, and a
        // CARGO_PKG_VERSION solver_version. Beside provenance these
        // were shape-pinned only via the provenance copies, and
        // with a non-empty input_hash the recomputation below
        // covers run_id/scene_hash/results_hash — but with
        // provenance removed and the material binding trio emptied
        // (legacy shape), blanking/garbling all of them, or the
        // solver_version, loaded clean. No genuine era is refused:
        // every producer era wrote these shapes. Residual:
        // substituting different valid-shaped values remains
        // undetectable here when the binding trio is emptied,
        // because nothing left in the file recomputes them.
        let is_sha256_hex = |hash: &str| {
            hash.len() == 64
                && hash
                    .bytes()
                    .all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b))
        };
        let run_id_is_producer_shaped =
            receipt
                .run_id
                .strip_prefix("struct-")
                .is_some_and(|suffix| {
                    suffix.len() == 12
                        && suffix
                            .bytes()
                            .all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b))
                });
        let solver_version_is_producer_shaped = {
            let (core, suffix) = match receipt.solver_version.find(['-', '+']) {
                Some(idx) => (
                    &receipt.solver_version[..idx],
                    Some(&receipt.solver_version[idx + 1..]),
                ),
                None => (receipt.solver_version.as_str(), None),
            };
            let parts: Vec<&str> = core.split('.').collect();
            parts.len() == 3
                && parts
                    .iter()
                    .all(|p| !p.is_empty() && p.bytes().all(|b| b.is_ascii_digit()))
                && suffix.is_none_or(|s| {
                    !s.is_empty()
                        && s.bytes()
                            .all(|b| b.is_ascii_alphanumeric() || b == b'.' || b == b'-')
                })
        };
        if !run_id_is_producer_shaped
            || !is_sha256_hex(&receipt.scene_hash)
            || !is_sha256_hex(&receipt.results_hash)
            || !solver_version_is_producer_shaped
        {
            return Err(invalid(format!(
                "run receipt run_id '{}' / scene_hash (provenance \
                 solver_scene_hash) '{}' / \
                 results_hash '{}' / solver_version '{}' do not match the producer \
                 identity (run_id struct-<12 lowercase hex>, scene_hash and \
                 results_hash 64-char lowercase-hex SHA-256, solver_version \
                 semver-shaped); the receipt identity was blanked, garbled, or \
                 hand-edited",
                receipt.run_id, receipt.scene_hash, receipt.results_hash, receipt.solver_version
            )));
        }
        // Current-era receipts carry the material binding; legacy ones
        // have all three fields empty (unverified material, still
        // loadable). A partial binding is grafted. Only current-era
        // hashes are recomputed: legacy scene/results serialisations
        // predate additive fields, so their hashes cannot be re-derived
        // from today's structs.
        let binding_fields = [
            receipt.material_name.as_str(),
            receipt.material_hash.as_str(),
            receipt.input_hash.as_str(),
        ];
        if binding_fields.iter().any(|f| f.is_empty())
            && binding_fields.iter().any(|f| !f.is_empty())
        {
            return Err(invalid(
                "run receipt material binding is partial (material_name/material_hash/\
                 input_hash must be all present or all empty on a legacy receipt)"
                    .to_string(),
            ));
        }
        // Era pin: mesh_provenance (3ce99d3) postdates the receipt
        // material binding (already present at b6e9eea), so a file
        // carrying a mesh_provenance record was written by a producer
        // that also wrote the binding trio — an all-empty trio beside
        // it cannot be a legacy receipt, it is an emptied binding
        // disabling the scene/results hash recomputation below.
        // E2-era provenance without mesh_provenance (including the
        // genuine mesh_provenance_unavailable shape) must still load
        // with an empty binding: that shape remains
        // binding-emptiable, the residual this pin cannot close.
        if self.mesh_provenance.is_some() && binding_fields.iter().all(|f| f.is_empty()) {
            return Err(invalid(
                "mesh_provenance is present but the run receipt material binding \
                 (material_name/material_hash/input_hash) is empty: \
                 mesh_provenance postdates the material binding, so this file \
                 cannot be a legacy receipt — its binding was emptied, disabling \
                 scene/results hash verification"
                    .to_string(),
            ));
        }
        if !receipt.input_hash.is_empty() {
            // Pin the material_hash shape before recomputing from
            // it: the producer writes sha256_hex of the material
            // record (recover.rs), always 64-char lowercase hex, but
            // input_hash/run_id below are recomputed FROM
            // material_hash, so an invented string with both
            // recomputed to match would otherwise load clean beside
            // mesh_provenance. Residual: substituting a different
            // valid-shaped hex string is undetectable here, because
            // the material record itself is not in the file to
            // recompute from. Legacy empty-trio receipts never enter
            // this branch and still load.
            let material_hash_is_sha256_hex = receipt.material_hash.len() == 64
                && receipt
                    .material_hash
                    .bytes()
                    .all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b));
            if !material_hash_is_sha256_hex {
                return Err(invalid(format!(
                    "run receipt material_hash '{}' is not a 64-char lowercase-hex \
                     SHA-256; the producer hashes the material record, so this \
                     binding was invented or hand-edited",
                    receipt.material_hash
                )));
            }
            if receipt.material_name != self.scene.material {
                return Err(invalid(format!(
                    "run receipt material '{}' does not match the embedded scene \
                     material '{}'",
                    receipt.material_name, self.scene.material
                )));
            }
            // Bind the receipt to the embedded scene itself:
            // canonical_hash is order-stable (mesh set maps serialise
            // sorted), so recomputing it here catches a moved node or
            // any other post-run scene edit that counts/ids cannot see.
            // Accept-or-fix (decision pending): a current-era file
            // written before the order-stable hash whose multi-entry
            // mesh sets hashed in HashMap iteration order refuses here
            // and must be regenerated by re-running the analysis,
            // rather than loading with an unverifiable scene binding.
            // Legacy empty-binding receipts above stay loadable.
            let scene_hash = self
                .scene
                .canonical_hash()
                .map_err(|e| invalid(format!("embedded scene cannot be hashed: {e}")))?;
            if receipt.scene_hash != scene_hash {
                return Err(invalid(
                    "run receipt scene_hash does not match the embedded scene; \
                     the scene was edited after the run (or the file predates \
                     the order-stable scene hash) — regenerate it by re-running \
                     the analysis"
                        .to_string(),
                ));
            }
            let results_hash = serde_json::to_vec(results)
                .map(|bytes| sha256_hex(&bytes))
                .map_err(|e| invalid(format!("stored results cannot be hashed: {e}")))?;
            if receipt.results_hash != results_hash {
                return Err(invalid(
                    "run receipt results_hash does not match the stored results".to_string(),
                ));
            }
            let input_hash =
                sha256_hex(format!("{}{}", receipt.scene_hash, receipt.material_hash).as_bytes());
            if receipt.input_hash != input_hash
                || receipt.run_id != format!("struct-{}", &input_hash[..12])
            {
                return Err(invalid(
                    "run receipt input_hash/run_id do not match its scene/material hashes"
                        .to_string(),
                ));
            }
        }
        // Equilibrium/provenance pairing: both blocks were
        // introduced together (E2) and the sole producer writes
        // both Some, so equilibrium present with provenance absent
        // is a hand-edited file presenting a passing equilibrium
        // stripped of the provenance that binds it to its run.
        // The mirror case (provenance without equilibrium) already
        // refuses below, where provenance.equilibrium must equal
        // the top-level report. Pre-E2 files carry neither block
        // and still load.
        if self.equilibrium.is_some() && self.provenance.is_none() {
            return Err(invalid(
                "equilibrium present without provenance: the \
                 equilibrium/provenance pairing is broken (both are \
                 written together, or neither in pre-E2 files); the \
                 results file is inconsistent or hand-edited"
                    .to_string(),
            ));
        }
        if let Some(eq) = &self.equilibrium {
            let recomputed = EquilibriumReport::new(
                eq.applied_force_n,
                eq.reaction_force_n,
                eq.applied_moment_nm,
                eq.reaction_moment_nm,
            );
            if recomputed != *eq {
                return Err(invalid(
                    "equilibrium derived fields do not match its resultant \
                     vectors; the results file is inconsistent or hand-edited"
                        .to_string(),
                ));
            }
            if !eq.passed {
                return Err(invalid(
                    "stored equilibrium did not pass; a failing run is not \
                     persisted by this workflow"
                        .to_string(),
                ));
            }
            let r = &self.run.results;
            if eq.applied_force_n != r.applied_load_sum_n
                || eq.reaction_force_n != r.reaction_sum_n
                || eq.applied_moment_nm != r.applied_load_moment_sum_nm
                || eq.reaction_moment_nm != r.reaction_moment_sum_nm
            {
                return Err(invalid(
                    "equilibrium resultants do not match the run result sums; \
                     the equilibrium report does not belong to this run"
                        .to_string(),
                ));
            }
        }
        if let Some(p) = &self.provenance {
            if self.equilibrium.as_ref() != Some(&p.equilibrium) {
                return Err(invalid(
                    "provenance equilibrium does not match the top-level \
                     equilibrium report"
                        .to_string(),
                ));
            }
            // The producer refuses empty fixed faces and load-free
            // setups, so both recorded lists are non-empty with
            // non-blank entries; emptying/blanking either would
            // present false "none recorded" provenance. No
            // uniqueness/order pin (duplicates are producer-legal);
            // beside mesh_provenance, extra distinct names beyond
            // the face_bindings count are refused by the era pin
            // below, but rename/reorder and extra names at or
            // under that bound remain undetectable (names appear
            // nowhere else in the file) — necessary, not
            // sufficient.
            if p.fixed_face_names.is_empty()
                || p.load_face_names.is_empty()
                || p.fixed_face_names
                    .iter()
                    .chain(p.load_face_names.iter())
                    .any(|name| name.trim().is_empty())
            {
                return Err(invalid(
                    "provenance fixed_face_names/load_face_names must be \
                     non-empty with non-blank entries"
                        .to_string(),
                ));
            }
            // Era pin: the producer's meaningful-loading gate refuses
            // a load acting entirely on fixed nodes, so a run whose
            // every load face is also a fixed face never persists.
            // Beside mesh_provenance (the era record) load_face_names
            // wholly inside fixed_face_names is therefore a hand
            // edit, not a producer shape. Partial overlap is
            // producer-legal (the free part carries the load) and
            // duplicates stay legal; without mesh_provenance the same
            // subset is the pre-era shape and still loads.
            if self.mesh_provenance.is_some()
                && p.load_face_names
                    .iter()
                    .all(|name| p.fixed_face_names.contains(name))
            {
                return Err(invalid(format!(
                    "provenance load_face_names {:?} are all in \
                     fixed_face_names beside mesh_provenance: the producer \
                     refuses loading that acts entirely on fixed faces, so \
                     mesh_provenance-era provenance never records every load \
                     face as fixed",
                    p.load_face_names
                )));
            }
            // Era pin: the producer records one face_bindings
            // entry per topology face and every distinct fixed/load
            // name resolves injectively to one of those faces (the
            // name bijection), so beside mesh_provenance the
            // distinct names in fixed_face_names ∪ load_face_names
            // cannot exceed face_bindings.len(); excess distinct
            // names are a hand edit, not a legacy shape. Only
            // distinct names count (duplicates are producer-legal:
            // one load_face_names entry per spec, a face carrying
            // two specs repeats). Without mesh_provenance the same
            // excess is the pre-era shape and still loads (known
            // residual). Residual: this is necessary, not
            // sufficient — invented or renamed names at or under
            // the bound can still load (the contained-groups pins
            // below refuse some), since the names appear nowhere
            // else in the file to check against.
            if self.mesh_provenance.is_some() {
                let distinct_face_names = p
                    .fixed_face_names
                    .iter()
                    .chain(p.load_face_names.iter())
                    .collect::<std::collections::BTreeSet<_>>()
                    .len();
                if distinct_face_names > self.face_bindings.len() {
                    return Err(invalid(format!(
                        "provenance fixed_face_names/load_face_names hold \
                         {distinct_face_names} distinct face names, more than the {} \
                         face_bindings recorded beside mesh_provenance; \
                         mesh_provenance marks a producer era that already recorded \
                         one face binding per topology face with every fixed/load \
                         name resolving injectively to a bound face, so excess \
                         distinct face names are a hand edit, not a legacy shape",
                        self.face_bindings.len()
                    )));
                }
            }
            // Era pin: the producer resolves each distinct fixed
            // face through its bound surface group and contributes
            // that group's entire node set to the Fixed preset
            // (duplicates in fixed_face_names re-extend the same
            // group, then sort/dedup), and that resolution
            // predates mesh_provenance, so beside mesh_provenance
            // at least as many bound surface groups must lie
            // wholly contained in the Fixed nodes as there are
            // distinct fixed_face_names; fewer contained groups
            // (e.g. a Fixed node dropped with fixed_node_count
            // and the hashes re-synced) is a hand edit, not a
            // legacy shape. Without mesh_provenance the same file
            // is the pre-era shape and still loads (known
            // residual). Residual: this is necessary, not
            // sufficient — contained groups other than the
            // resolved fixed faces' own groups count toward the
            // bound, and extra Fixed nodes inside bound groups
            // still pass, so a swapped or padded Fixed set can
            // load.
            if self.mesh_provenance.is_some() {
                let distinct_fixed_face_names = p
                    .fixed_face_names
                    .iter()
                    .collect::<std::collections::BTreeSet<_>>()
                    .len();
                let contained_groups = self
                    .face_bindings
                    .iter()
                    .filter(|binding| {
                        self.scene
                            .mesh
                            .node_sets
                            .get(&binding.surface_group)
                            .is_some_and(|group| {
                                group.iter().all(|node| fixed_nodes.contains(node))
                            })
                    })
                    .count();
                if contained_groups < distinct_fixed_face_names {
                    return Err(invalid(format!(
                        "provenance fixed_face_names hold {distinct_fixed_face_names} \
                         distinct fixed face name(s) but only {contained_groups} bound \
                         surface group(s) are contained in the Fixed nodes beside \
                         mesh_provenance; mesh_provenance marks a producer era whose \
                         fixed-face resolution already contributed each distinct fixed \
                         face's entire bound surface group to the Fixed preset, so \
                         fewer contained groups than distinct fixed_face_names is a \
                         hand edit, not a legacy shape"
                    )));
                }
            }
            // Era pin: the producer integrates each distinct load
            // face over its entire bound surface group
            // (integrate_surface_load emits a point load for every
            // group node in every branch; duplicates in
            // load_face_names re-integrate the same group), and
            // that resolution predates mesh_provenance, so beside
            // mesh_provenance at least as many bound surface
            // groups must lie wholly contained in the point_loads
            // node set as there are distinct load_face_names;
            // fewer contained groups (e.g. an invented load name,
            // or a point load dropped with point_load_count and
            // the hashes re-synced) is a hand edit, not a legacy
            // shape. Without mesh_provenance the same file is the
            // pre-era shape and still loads (known residual).
            // Residual: this is necessary, not sufficient —
            // contained groups other than the resolved load
            // faces' own groups count toward the bound, and extra
            // point loads inside bound groups still pass, so a
            // renamed load face or a padded load set can load.
            if self.mesh_provenance.is_some() {
                let distinct_load_face_names = p
                    .load_face_names
                    .iter()
                    .collect::<std::collections::BTreeSet<_>>()
                    .len();
                let load_nodes = self
                    .scene
                    .point_loads
                    .iter()
                    .map(|load| load.node)
                    .collect::<std::collections::BTreeSet<_>>();
                let contained_load_groups = self
                    .face_bindings
                    .iter()
                    .filter(|binding| {
                        self.scene
                            .mesh
                            .node_sets
                            .get(&binding.surface_group)
                            .is_some_and(|group| group.iter().all(|node| load_nodes.contains(node)))
                    })
                    .count();
                if contained_load_groups < distinct_load_face_names {
                    return Err(invalid(format!(
                        "provenance load_face_names hold {distinct_load_face_names} \
                         distinct load face name(s) but only {contained_load_groups} bound \
                         surface group(s) are contained in the point_loads nodes beside \
                         mesh_provenance; mesh_provenance marks a producer era whose \
                         load-face integration already emitted a point load for every \
                         node of each distinct load face's bound surface group, so \
                         fewer contained groups than distinct load_face_names is a \
                         hand edit, not a legacy shape"
                    )));
                }
            }
            // Era pin: the producer appends one strictly-ascending
            // unique-node block per load spec (integrate_surface_load
            // collects through a BTreeMap in every branch) and
            // records one load_face_names entry per spec, duplicates
            // preserved, and that block shape predates
            // mesh_provenance, so beside mesh_provenance the
            // ascending runs in point_loads (1 + the adjacent pairs
            // whose node does not increase) cannot exceed
            // load_face_names.len(); excess runs (e.g. the loads
            // re-sorted descending with the hashes re-synced) are a
            // hand edit, not a legacy shape. Without mesh_provenance
            // the same order is the pre-era shape and still loads
            // (known residual). Residual: this is necessary, not
            // sufficient — runs at or under the bound can still be
            // invented, and a duplicated load_face_names entry
            // (producer-legal when a face carries two specs) raises
            // the bound, so an added duplicate name can mask extra
            // runs.
            if self.mesh_provenance.is_some() && !self.scene.point_loads.is_empty() {
                let ascending_runs = 1 + self
                    .scene
                    .point_loads
                    .windows(2)
                    .filter(|pair| pair[1].node <= pair[0].node)
                    .count();
                if ascending_runs > p.load_face_names.len() {
                    return Err(invalid(format!(
                        "scene point_loads hold {ascending_runs} ascending runs, more \
                         than the {} load_face_names recorded beside mesh_provenance; \
                         mesh_provenance marks a producer era whose per-spec load \
                         integration already appended one strictly-ascending \
                         unique-node block per load face, so excess ascending runs \
                         are a hand edit, not a legacy shape",
                        p.load_face_names.len()
                    )));
                }
            }
            // Era pin: the producer integrates each load spec
            // over its resolved bound surface group, emitting at
            // most one point load per group node per spec
            // (integrate_surface_load collects through a BTreeMap
            // in every branch), and records one load_face_names
            // entry per spec, duplicates preserved, so beside
            // mesh_provenance point_loads.len() cannot exceed
            // load_face_names.len() times the largest
            // face_bindings node_count (each spec's group is one
            // of the bound groups, so its node count is at most
            // that maximum); excess point loads (e.g. a padded
            // zero-force load with point_load_count and the
            // hashes re-synced) are a hand edit, not a legacy
            // shape. Without mesh_provenance the same count is
            // the pre-era shape and still loads (known residual).
            // Residual: this is necessary, not sufficient —
            // padding at or under the bound can still be
            // invented, and a duplicated load_face_names entry
            // (producer-legal when a face carries two specs)
            // raises the bound, so an added duplicate name can
            // mask padded point loads; the matching lower bound
            // is pinned immediately below.
            if self.mesh_provenance.is_some() {
                let max_binding_nodes = self
                    .face_bindings
                    .iter()
                    .map(|binding| binding.node_count)
                    .max()
                    .unwrap_or(0);
                let point_load_bound = p.load_face_names.len().saturating_mul(max_binding_nodes);
                if self.scene.point_loads.len() > point_load_bound {
                    return Err(invalid(format!(
                        "scene point_loads hold {} point load(s), more than the \
                         {point_load_bound} that the {} load_face_names recorded \
                         beside mesh_provenance can integrate over bound surface \
                         groups of at most {max_binding_nodes} node(s); \
                         mesh_provenance marks a producer era whose per-spec load \
                         integration already emitted at most one point load per \
                         bound-group node per load face, so excess point_loads \
                         are a hand edit, not a legacy shape",
                        self.scene.point_loads.len(),
                        p.load_face_names.len()
                    )));
                }
            }
            // Era pin (the lower-bound match to the excess pin
            // above): the producer integrates each load spec over
            // its resolved bound surface group, emitting a point
            // load for every group node (integrate_surface_load
            // collects through a BTreeMap in every branch), and
            // records one load_face_names entry per spec,
            // duplicates preserved, so beside mesh_provenance
            // point_loads.len() cannot fall below
            // load_face_names.len() times the smallest
            // face_bindings node_count (each spec's group is one
            // of the bound groups, so its node count is at least
            // that minimum); deficient point loads (e.g. one load
            // merged into another with point_load_count and the
            // hashes re-synced) are a hand edit, not a legacy
            // shape. Without mesh_provenance the same count is
            // the pre-era shape and still loads (known residual).
            // Residual: this is necessary, not sufficient —
            // counts at or above the bound can still be invented,
            // and a smaller unrelated bound group lowers the
            // minimum, so the bound can sit below the genuine
            // count and mask a merged or dropped load.
            if self.mesh_provenance.is_some() {
                let min_binding_nodes = self
                    .face_bindings
                    .iter()
                    .map(|binding| binding.node_count)
                    .min()
                    .unwrap_or(0);
                let point_load_floor = p.load_face_names.len().saturating_mul(min_binding_nodes);
                if self.scene.point_loads.len() < point_load_floor {
                    return Err(invalid(format!(
                        "scene point_loads hold {} point load(s), fewer than the \
                         {point_load_floor} that the {} load_face_names recorded \
                         beside mesh_provenance integrate over bound surface \
                         groups of at least {min_binding_nodes} node(s); \
                         mesh_provenance marks a producer era whose per-spec load \
                         integration already emitted a point load for every \
                         bound-group node per load face, so deficient point_loads \
                         are a hand edit, not a legacy shape",
                        self.scene.point_loads.len(),
                        p.load_face_names.len()
                    )));
                }
            }
            let receipt = &self.run.receipt;
            for (field, recorded, actual) in [
                ("run_id", p.run_id.as_str(), receipt.run_id.as_str()),
                (
                    "results_hash",
                    p.results_hash.as_str(),
                    receipt.results_hash.as_str(),
                ),
                (
                    "solver_scene_hash",
                    p.solver_scene_hash.as_str(),
                    receipt.scene_hash.as_str(),
                ),
                ("solver", p.solver.as_str(), receipt.solver.as_str()),
                (
                    "solver_version",
                    p.solver_version.as_str(),
                    receipt.solver_version.as_str(),
                ),
            ] {
                if recorded != actual {
                    return Err(invalid(format!(
                        "provenance {field} '{recorded}' does not match the \
                         run receipt '{actual}'"
                    )));
                }
            }
            // The sole producer records fixed_nodes.len(), and that same
            // vector is the scene's only Fixed preset, so the count
            // re-derives exactly from the embedded scene.
            let fixed_node_count: usize = self
                .scene
                .constraint_presets
                .iter()
                .map(|preset| match preset {
                    ConstraintPreset::Fixed { nodes } => nodes.len(),
                    _ => 0,
                })
                .sum();
            if p.mesh_node_count != self.scene.mesh.nodes.len()
                || p.mesh_element_count != self.scene.mesh.elements.len()
                || p.fixed_node_count != fixed_node_count
                || p.point_load_count != self.scene.point_loads.len()
            {
                return Err(invalid(
                    "provenance mesh/load counts do not match the stored scene".to_string(),
                ));
            }
            // Ultimate/yield binding, named: the material gate
            // refuses ultimate < yield (equality allowed) in every
            // producer era that wrote provenance, so ultimate below
            // yield is a hand edit beside or without a
            // mesh_provenance record. Checked before the
            // material-completeness refusal below so the refusal
            // names both fields instead of the generic shape error.
            if let (Some(ultimate), Some(yield_strength)) = (
                p.material.ultimate_strength_pa,
                p.material.yield_strength_pa,
            ) {
                if ultimate < yield_strength {
                    return Err(invalid(format!(
                        "provenance material ultimate_strength_pa {ultimate} Pa \
                         is below yield_strength_pa {yield_strength} Pa: the \
                         producer material gate already refused ultimate below \
                         yield, so this file was hand-edited — provenance is \
                         derived from the run, not free-standing"
                    )));
                }
            }
            // The sole producer solves only with a material record that
            // passed `validate_for_linear_static_workflow`: isotropic
            // elastic and strength blocks are both present (so all four
            // optional properties are recorded, never `None`), density
            // and modulus are finite and positive, Poisson's ratio is in
            // (-1, 0.5), and ultimate is at least yield. A provenance
            // material outside that shape was not the material solved
            // with, whatever its name claims.
            let material_complete = matches!(
                (
                    p.material.youngs_modulus_pa,
                    p.material.poisson_ratio,
                    p.material.yield_strength_pa,
                    p.material.ultimate_strength_pa,
                ),
                (Some(e), Some(nu), Some(yield_pa), Some(ultimate_pa))
                    if e.is_finite()
                        && e > 0.0
                        && nu.is_finite()
                        && nu > -1.0
                        && nu < 0.5
                        && yield_pa.is_finite()
                        && yield_pa > 0.0
                        && ultimate_pa.is_finite()
                        && ultimate_pa >= yield_pa
            );
            if p.material.name != self.scene.material
                || (!receipt.material_name.is_empty() && p.material.name != receipt.material_name)
                || !p.material.density_kg_m3.is_finite()
                || p.material.density_kg_m3 <= 0.0
                || !material_complete
            {
                return Err(invalid(
                    "provenance material does not match the embedded scene/receipt material, \
                     or its recorded properties are incomplete/impossible for a solved run"
                        .to_string(),
                ));
            }
            // Provenance material completeness: the producer gate
            // (validate_for_linear_static_workflow) requires
            // isotropic elastic {e_pa, nu} and strength {yield_pa,
            // ultimate_pa} before any solve, and MaterialProvenance
            // copies all of them, so a provenance block with
            // youngs_modulus_pa / poisson_ratio /
            // ultimate_strength_pa absent (None) is not a legacy
            // shape any producer wrote — it is a hand-edited
            // downgrade that would also skip the E and Tet4
            // stress/displacement bindings below. Refuse by name.
            // Provenance-absent legacy files never reach this
            // branch and still load.
            let missing_material_fields: Vec<&str> = [
                ("youngs_modulus_pa", p.material.youngs_modulus_pa),
                ("poisson_ratio", p.material.poisson_ratio),
                ("ultimate_strength_pa", p.material.ultimate_strength_pa),
            ]
            .into_iter()
            .filter_map(|(field, value)| value.is_none().then_some(field))
            .collect();
            if !missing_material_fields.is_empty() {
                return Err(invalid(format!(
                    "provenance material is missing {} (None); the producer \
                     gate requires isotropic elastic and strength, so a \
                     genuine provenance block always records \
                     youngs_modulus_pa, poisson_ratio and \
                     ultimate_strength_pa — provenance is derived from \
                     the run, not free-standing",
                    missing_material_fields.join(", ")
                )));
            }
            // Provenance material physical ranges: density/poisson/
            // ultimate are covered by no hash and were only
            // finite-checked above, so physically impossible values
            // loaded clean. The producer gate enforces the same
            // ranges since provenance was introduced: density > 0,
            // poisson in (-1, 0.5) exclusive (both boundaries are
            // singular for the isotropic law), and ultimate > 0.
            // Completeness above guarantees poisson/ultimate are
            // recorded; provenance-absent files never reach this
            // branch. Ultimate >= yield is bound above, before the
            // material-completeness refusal, so it names both
            // fields.
            if p.material.density_kg_m3 <= 0.0
                || p.material
                    .poisson_ratio
                    .is_some_and(|nu| nu <= -1.0 || nu >= 0.5)
                || p.material
                    .ultimate_strength_pa
                    .is_some_and(|ultimate| ultimate <= 0.0)
            {
                return Err(invalid(format!(
                    "provenance material density_kg_m3 {} / poisson_ratio {:?} / \
                     ultimate_strength_pa {:?} Pa are outside the physical ranges \
                     the producer enforces (density > 0, poisson in (-1, 0.5) \
                     exclusive when recorded, ultimate > 0 when recorded); \
                     provenance is derived from the run, not free-standing",
                    p.material.density_kg_m3,
                    p.material.poisson_ratio,
                    p.material.ultimate_strength_pa
                )));
            }
            // Provenance mesh settings: sizes/family are covered by no
            // hash, so impossible values loaded clean. The producer
            // gate enforces the same binding since provenance was
            // introduced: global finite > 0, min/max finite > 0 when
            // recorded, min <= max, and element family exactly "tet4".
            // Absent min/max (None) is legacy and still loads;
            // provenance-absent files never reach this branch. Global
            // inside [min, max] is bound below.
            if !p.mesh_global_size_m.is_finite()
                || p.mesh_global_size_m <= 0.0
                || p.mesh_min_size_m
                    .is_some_and(|min| !min.is_finite() || min <= 0.0)
                || p.mesh_max_size_m
                    .is_some_and(|max| !max.is_finite() || max <= 0.0)
                || matches!(
                    (p.mesh_min_size_m, p.mesh_max_size_m),
                    (Some(min), Some(max)) if min > max
                )
                || p.mesh_element_family != "tet4"
            {
                return Err(invalid(format!(
                    "provenance mesh_global_size_m {} / mesh_min_size_m {:?} / \
                     mesh_max_size_m {:?} / mesh_element_family '{}' are outside \
                     the mesh settings the producer enforces (global finite > 0, \
                     min/max finite > 0 when recorded, min <= max, family \
                     'tet4'); provenance is derived from the run, not \
                     free-standing",
                    p.mesh_global_size_m,
                    p.mesh_min_size_m,
                    p.mesh_max_size_m,
                    p.mesh_element_family
                )));
            }
            // Mesh-window binding: the producer gate refusing a
            // global size outside [min, max] applies in every era
            // that wrote provenance, and the producer copies the
            // sizes verbatim, so an out-of-window global is a hand
            // edit beside or without a mesh_provenance record.
            // Absent min/max (None) binds nothing on that side.
            if p.mesh_min_size_m
                .is_some_and(|min| p.mesh_global_size_m < min)
                || p.mesh_max_size_m
                    .is_some_and(|max| p.mesh_global_size_m > max)
            {
                return Err(invalid(format!(
                    "provenance mesh_global_size_m {} is outside the recorded \
                     [mesh_min_size_m {:?}, mesh_max_size_m {:?}] window: \
                     the producer mesh gate already refused a global size \
                     outside the window, so this file was hand-edited — \
                     provenance is derived from the run, not free-standing",
                    p.mesh_global_size_m, p.mesh_min_size_m, p.mesh_max_size_m
                )));
            }
            if let Some(allowable) = allowable_value_pa {
                if p.material.yield_strength_pa != Some(allowable) {
                    return Err(invalid(format!(
                        "provenance material yield_strength_pa {:?} does not match \
                         the failure allowable value_pa {allowable} Pa",
                        p.material.yield_strength_pa
                    )));
                }
            }
            // Bind provenance Young's modulus: no hash covers it and
            // it was only finite-checked above, so a hand-edited E
            // loaded clean. Recovery writes axial_strain exactly as
            // voigt_stress_pa[0] / E for Beam2/Tet4/Hex8 rows (the
            // same record's e_pa provenance copies), so exact f64
            // equality re-derives E from those rows; serde_json
            // round-trips f64 exactly, no invented tolerance.
            // Bar2/Tri3 axial_strain is a recovered strain, not
            // voigt[0] / E, and Quad4 is never produced, so those
            // rows are excluded. E absent (None) refuses in the
            // completeness check above; a recorded E must be
            // positive.
            if let Some(e_pa) = p.material.youngs_modulus_pa {
                if e_pa <= 0.0 {
                    return Err(invalid(format!(
                        "provenance material youngs_modulus_pa {e_pa} Pa is not \
                         positive; the producer only records a positive \
                         Young's modulus"
                    )));
                }
                for (element, stress) in self
                    .scene
                    .mesh
                    .elements
                    .iter()
                    .zip(results.element_stresses.iter())
                {
                    if matches!(
                        element.kind,
                        ElementKind::Beam2 | ElementKind::Tet4 | ElementKind::Hex8
                    ) && stress.axial_strain != stress.voigt_stress_pa[0] / e_pa
                    {
                        return Err(invalid(format!(
                            "provenance material youngs_modulus_pa {e_pa} Pa does \
                             not match element {} ({:?}): axial_strain {} is not \
                             voigt_stress_pa[0] / youngs_modulus_pa ({}); \
                             provenance E is derived from the run, not \
                             free-standing",
                            element.id,
                            element.kind,
                            stress.axial_strain,
                            stress.voigt_stress_pa[0] / e_pa
                        )));
                    }
                }
            }
            // Bind Tet4 Voigt stresses to the stored displacements:
            // recovery derives each row with tet4_recover_stress from
            // the same displacements persisted as
            // nodal_displacements_m and the material record whose
            // E/nu provenance copies (always both recorded by the
            // producer), and Tet4 arithmetic is unchanged since that
            // recovery was introduced, so exact f64 re-derivation
            // (serde_json round-trips f64 exactly, no tolerance)
            // reproduces every genuine row. Without this, scaled or
            // zeroed displacements — or an in-range poisson_ratio
            // rewrite, previously only range-checked — loaded clean
            // beside stresses they never produced, once the receipt
            // binding was emptied. E or nu absent refuses in the
            // completeness check above; provenance absent skips
            // the binding and still loads (legacy). A fully consistent
            // re-derivation (displacements, stresses and every
            // derived row rewritten together) is undetectable here,
            // and rigid-body displacement modes are benign (they
            // recover zero strain, so genuine stresses still match).
            if let (Some(e_pa), Some(nu)) = (p.material.youngs_modulus_pa, p.material.poisson_ratio)
            {
                for (element, stress) in self
                    .scene
                    .mesh
                    .elements
                    .iter()
                    .zip(results.element_stresses.iter())
                {
                    if element.kind != ElementKind::Tet4 {
                        continue;
                    }
                    let mut pts = [[0.0_f64; 3]; 4];
                    let mut u12 = [0.0_f64; 12];
                    if element.nodes.len() != 4 {
                        return Err(invalid(format!(
                            "element {} is Tet4 with {} nodes, not 4; its \
                             voigt_stress_pa cannot be re-derived",
                            element.id,
                            element.nodes.len()
                        )));
                    }
                    for (a, &nid) in element.nodes.iter().enumerate() {
                        let (Some(node), Some(displacement)) = (
                            self.scene.mesh.nodes.get(nid),
                            results.nodal_displacements_m.get(nid),
                        ) else {
                            return Err(invalid(format!(
                                "element {} names node {nid}, outside the \
                                 embedded mesh/displacements; its \
                                 voigt_stress_pa cannot be re-derived",
                                element.id
                            )));
                        };
                        pts[a] = *node;
                        u12[a * 3..a * 3 + 3].copy_from_slice(displacement);
                    }
                    let recovered = tet4_recover_stress(pts, u12, e_pa, nu).map_err(|e| {
                        invalid(format!(
                            "element {} voigt_stress_pa cannot be re-derived \
                             from nodal_displacements_m with provenance \
                             youngs_modulus_pa {e_pa} Pa / poisson_ratio \
                             {nu}: {e}",
                            element.id
                        ))
                    })?;
                    if recovered != stress.voigt_stress_pa {
                        return Err(invalid(format!(
                            "element {} voigt_stress_pa {:?} Pa does not match \
                             the stress re-derived from \
                             nodal_displacements_m with provenance \
                             youngs_modulus_pa {e_pa} Pa / poisson_ratio \
                             {nu} ({recovered:?} Pa); stored stresses are \
                             derived from the run, not free-standing",
                            element.id, stress.voigt_stress_pa
                        )));
                    }
                }
            }
            // Provenance identity fields the producer writes as
            // constants or validated invariants (PLAN_55_60 §7.2): the
            // units string is fixed, mesh settings passed
            // `MeshSettings::validate` (finite positive sizes, global
            // within [min, max], family `tet4`), at least one fixed
            // face and one load face resolved by name, the document and
            // setup hashes are SHA-256 lower-hex, no timestamp is
            // fabricated, and the only warning ever recorded is the
            // mesh-provenance-unavailable one (which accompanies a
            // missing mesh-provenance record, never a present one).
            // Editing any of these into a false provenance refuses by
            // name instead of loading as verified. Deliberately not
            // pinned: a missing mesh-provenance record with no warning
            // (genuine pre-mesh-provenance files), the face names
            // themselves (face_bindings carry no persistent names to
            // bind them against), and `body_hash` shape (kernel-defined).
            // A future producer writing different units/family/warnings
            // or a real timestamp needs a schema bump, not a silent pass.
            let is_sha256_hex = |hash: &str| {
                hash.len() == 64
                    && hash
                        .bytes()
                        .all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b))
            };
            if !is_sha256_hex(&p.document_hash) {
                return Err(invalid(format!(
                    "provenance document_hash '{}' is not a SHA-256 hash; freshness \
                     cannot be established",
                    p.document_hash
                )));
            }
            // Provenance identity: part_id and the document/body/
            // setup hashes are covered by no other check in the
            // file, so a grafted part or an invented hash loaded
            // clean. The producer records case_name as
            // "{doc.name}-{part_id}" and every hash as lowercase-hex
            // SHA-256 (document_hash always; body_hash only when the
            // kernel reported one; engineering_setup_hash unless its
            // serialisation failed), so bind exactly that: part_id
            // non-blank and the '-'-suffix of scene.case_name, and
            // 64-char lowercase hex for document_hash and for
            // body_hash/engineering_setup_hash when recorded (None
            // is legacy/absent and still loads). Residuals, by
            // construction: replacing a hash with a different valid
            // 64-char lowercase-hex string is undetectable here (the
            // document/body/setup inputs are not in the file to
            // recompute from; freshness checks against the live
            // document catch document/body swaps), truncating
            // part_id to a shorter '-'-suffix of case_name still
            // satisfies the suffix pin. The receipt identity trio
            // (run_id/results_hash/solver_scene_hash) is likewise
            // shape-pinned below: beside provenance those fields
            // were only equality-checked against the receipt, so
            // blanking or garbling them in both places (with
            // mesh_provenance removed and the receipt binding trio
            // emptied) loaded clean. The producer always writes
            // 64-char lowercase-hex hashes and a
            // struct-<12 lowercase hex> run_id (the input-hash
            // prefix; an E2-era scene-hash prefix has the same
            // shape), so no genuine era is refused. Residual:
            // substituting a different valid-shaped hex string
            // remains undetectable here when the binding trio is
            // emptied, because nothing left in the file recomputes
            // those hashes.
            let is_sha256_hex = |hash: &str| {
                hash.len() == 64
                    && hash
                        .bytes()
                        .all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b))
            };
            let run_id_is_producer_shaped =
                p.run_id.strip_prefix("struct-").is_some_and(|suffix| {
                    suffix.len() == 12
                        && suffix
                            .bytes()
                            .all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b))
                });
            if p.part_id.trim().is_empty()
                || !self
                    .scene
                    .case_name
                    .ends_with(&format!("-{}", p.part_id))
                || !is_sha256_hex(&p.document_hash)
                || p.body_hash
                    .as_deref()
                    .is_some_and(|hash| !is_sha256_hex(hash))
                || p.engineering_setup_hash
                    .as_deref()
                    .is_some_and(|hash| !is_sha256_hex(hash))
                || !run_id_is_producer_shaped
                || !is_sha256_hex(&p.results_hash)
                || !is_sha256_hex(&p.solver_scene_hash)
            {
                return Err(invalid(format!(
                    "provenance part_id '{}' / document_hash '{}' / \
                     body_hash {:?} / engineering_setup_hash {:?} / \
                     run_id '{}' / results_hash '{}' / \
                     solver_scene_hash '{}' do not match the producer \
                     identity (part_id non-blank and the '-'-suffix of \
                     scene case_name '{}', hashes 64-char lowercase-hex \
                     SHA-256 when recorded, run_id \
                     struct-<12 lowercase hex>, results_hash and \
                     solver_scene_hash 64-char lowercase-hex SHA-256); \
                     provenance is derived from the run, not \
                     free-standing",
                    p.part_id,
                    p.document_hash,
                    p.body_hash,
                    p.engineering_setup_hash,
                    p.run_id,
                    p.results_hash,
                    p.solver_scene_hash,
                    self.scene.case_name
                )));
            }
            if p.units != "SI (m, N, Pa, N*m)" {
                return Err(invalid(format!(
                    "provenance units '{}' are not the SI units this workflow solves in",
                    p.units
                )));
            }
            let mesh_sizes_valid = p.mesh_global_size_m.is_finite()
                && p.mesh_global_size_m > 0.0
                && [p.mesh_min_size_m, p.mesh_max_size_m]
                    .into_iter()
                    .flatten()
                    .all(|size| size.is_finite() && size > 0.0)
                && p.mesh_min_size_m
                    .is_none_or(|min| min <= p.mesh_global_size_m)
                && p.mesh_max_size_m
                    .is_none_or(|max| p.mesh_global_size_m <= max);
            if !mesh_sizes_valid || !matches!(p.mesh_element_family.as_str(), "tet4" | "tet10") {
                return Err(invalid(format!(
                    "provenance mesh settings (global {} m, min {:?} m, max {:?} m, \
                     family '{}') are not settings this workflow meshes with",
                    p.mesh_global_size_m, p.mesh_min_size_m, p.mesh_max_size_m,
                    p.mesh_element_family
                )));
            }
            for (field, names) in [
                ("fixed_face_names", &p.fixed_face_names),
                ("load_face_names", &p.load_face_names),
            ] {
                if names.is_empty() || names.iter().any(|name| name.trim().is_empty()) {
                    return Err(invalid(format!(
                        "provenance {field} {names:?} does not name the faces this \
                         workflow resolved; a saved run always has at least one \
                         fixed face and one load face"
                    )));
                }
            }
            if p.recorded_at_unix_seconds.is_some() {
                return Err(invalid(
                    "provenance recorded_at_unix_seconds is set; this workflow uses \
                     no clock source and never fabricates a run timestamp"
                        .to_string(),
                ));
            }
            let warnings_valid = p.warnings.len() <= 1
                && p.warnings.iter().all(|warning| {
                    warning
                        .strip_prefix("mesh_provenance_unavailable: ")
                        .is_some_and(|reason| !reason.trim().is_empty())
                })
                && (p.warnings.is_empty() || self.mesh_provenance.is_none());
            if !warnings_valid {
                return Err(invalid(format!(
                    "provenance warnings {:?} are not warnings this workflow records",
                    p.warnings
                )));
            }
        }
        if let Some(mesh_provenance) = &self.mesh_provenance {
            // Bind the record to the embedded scene mesh itself: schema
            // plus every mesh-derived field (mesh_hash, counts, groups,
            // sets, boundary trace) re-derives from that mesh, so a
            // stale or hand-edited record refuses by field name.
            mesh_provenance
                .validate_against(&self.scene.mesh)
                .map_err(|e| {
                    invalid(format!(
                        "mesh_provenance does not match the embedded scene mesh: {e}"
                    ))
                })?;
            // The sole producer writes mesh provenance only alongside
            // the analysis provenance whose part/body identity it
            // carries; a record without that anchor, or naming another
            // part/body, is grafted and its identity cannot be checked.
            let Some(p) = &self.provenance else {
                return Err(invalid(
                    "mesh_provenance is present without provenance; the \
                     producer writes both together, so its part/body \
                     identity cannot be established"
                        .to_string(),
                ));
            };
            if mesh_provenance.source_part_id.as_deref() != Some(p.part_id.as_str()) {
                return Err(invalid(format!(
                    "mesh_provenance source_part_id {:?} does not match \
                     provenance part_id '{}'",
                    mesh_provenance.source_part_id, p.part_id
                )));
            }
            if mesh_provenance.geometry_hash != p.body_hash {
                return Err(invalid(format!(
                    "mesh_provenance geometry_hash {:?} does not match \
                     provenance body_hash {:?}",
                    mesh_provenance.geometry_hash, p.body_hash
                )));
            }
            // Accept-or-fix: the sole producer knows no geometry/mesh
            // revision here and always records both as None, so an
            // invented revision label must not present as provenance.
            // If a producer ever records real revisions, relax this
            // pin to bind them instead of refusing.
            if mesh_provenance.geometry_revision.is_some()
                || mesh_provenance.mesh_revision.is_some()
            {
                return Err(invalid(format!(
                    "mesh_provenance geometry_revision {:?} / \
                     mesh_revision {:?} are not the producer values \
                     (both absent: no geometry/mesh revision is known \
                     to the producer); mesh provenance is derived \
                     from the run, not free-standing",
                    mesh_provenance.geometry_revision, mesh_provenance.mesh_revision
                )));
            }
            // Accept-or-fix: the sole producer never records a
            // CAD-face association in mesh provenance — it passes an
            // empty cad_face_by_physical_group (the scene mesh is
            // volume-only; the real face bindings persist separately
            // in face_bindings), so every physical group and boundary
            // element records cad_face Unavailable. A Known
            // association beside mesh_provenance is invented even
            // when self-consistent (validate_against only checks
            // boundary rows against their group). If a producer ever
            // records real associations, relax this pin to bind
            // them instead of refusing. Era gate is inherent: only
            // files carrying mesh_provenance reach this check.
            // Accept-or-fix: the sole producer builds physical_groups
            // from a BTreeMap, so the recorded names are strictly
            // ascending and unique (documented "sorted by name").
            // validate_against collapses the record to a BTreeMap,
            // erasing duplicates and order, so a duplicated or
            // out-of-order row beside mesh_provenance is a hand edit,
            // not a producer shape. Era gate is inherent: only files
            // carrying mesh_provenance reach this check; legacy files
            // without the record still load.
            for pair in mesh_provenance.physical_groups.windows(2) {
                if pair[1].name <= pair[0].name {
                    return Err(invalid(format!(
                        "mesh_provenance physical_groups names '{}' then \
                         '{}' are not the producer order (strictly \
                         ascending, unique: the producer builds \
                         physical_groups from a BTreeMap, sorted by \
                         name); mesh provenance is derived from the \
                         run, not free-standing",
                        pair[0].name, pair[1].name
                    )));
                }
            }
            for group in &mesh_provenance.physical_groups {
                if group.cad_face != CadFaceAssociation::Unavailable {
                    return Err(invalid(format!(
                        "mesh_provenance physical_groups cad_face {:?} for \
                         group '{}' is not the producer value (unavailable: \
                         the producer records no CAD-face association in \
                         mesh provenance; face bindings persist separately); \
                         mesh provenance is derived from the run, not \
                         free-standing",
                        group.cad_face, group.name
                    )));
                }
            }
            for boundary in &mesh_provenance.boundary_elements {
                if boundary.cad_face != CadFaceAssociation::Unavailable {
                    return Err(invalid(format!(
                        "mesh_provenance boundary_elements cad_face {:?} \
                         for element {} (physical group {:?}) is not the \
                         producer value (unavailable: the producer records \
                         no CAD-face association in mesh provenance; face \
                         bindings persist separately); mesh provenance is \
                         derived from the run, not free-standing",
                        boundary.cad_face, boundary.element_id, boundary.physical_group
                    )));
                }
            }
        }
        Ok(())
    }

    /// Writes the results file with a trailing newline, crash-safely
    /// (PLAN_55_60 §7.3): the new bytes go to a unique sibling temp file
    /// (`<name>.tmp-<pid>-<n>`, so concurrent saves never share a temp),
    /// are synced, the previous file is copied to `<name>.bak`, and the
    /// temp is renamed over `path` — the `blackbird-core` project-save
    /// pattern. `std::fs::rename` replaces an existing file on both Unix
    /// and Windows (`MoveFileEx` with `MOVEFILE_REPLACE_EXISTING`), and
    /// copying rather than moving the previous file to `.bak` means the
    /// primary is never absent mid-save; even if the rename were to
    /// fail, the previous primary and its `.bak` copy stay intact. The
    /// backup itself is staged through its own synced temp sibling
    /// (`<name>.bak-tmp-<pid>-<n>`) and renamed over `.bak`, so a crash
    /// mid-copy can tear only that temp, never the previous `.bak` or
    /// the primary. A failure at any step removes both temps and
    /// returns `WorkflowError::Io` naming the file that failed.
    ///
    /// The parent directory is not created (unchanged semantics: the
    /// workflow creates `out_dir` before saving), so saving into a
    /// missing directory fails by name. The first save creates no
    /// `.bak` — there is no previous run to preserve.
    ///
    /// `load` deliberately does not auto-recover from `.bak`, unlike
    /// the CAD exchange loader's explicit `allow_backup`: silently
    /// substituting the previous run's results could present a stale
    /// analysis as the current one. The `.bak` is a manual recovery
    /// artefact — rename it over the primary to restore it.
    pub fn save(&self, path: &Path) -> Result<(), WorkflowError> {
        let mut text = serde_json::to_string_pretty(self).map_err(|e| WorkflowError::Io {
            path: path.display().to_string(),
            source: std::io::Error::other(e),
        })?;
        text.push('\n');
        write_results_atomic(path, text.as_bytes())
    }
}

/// Counter making each save's temp name unique within the process; with
/// the pid it is unique across concurrent savers too.
static RESULTS_TEMP_COUNTER: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

fn results_sibling(path: &Path, suffix: &str) -> PathBuf {
    let mut name = path
        .file_name()
        .map(|n| n.to_os_string())
        .unwrap_or_else(|| "results.json".into());
    name.push(format!(".{suffix}"));
    path.with_file_name(name)
}

/// Atomic write behind [`WorkflowResults::save`]; see its documentation
/// for the guarantees. Split out so the failure paths stay in one place.
fn write_results_atomic(path: &Path, bytes: &[u8]) -> Result<(), WorkflowError> {
    use std::io::Write;
    let io = |named: &Path, source: std::io::Error| WorkflowError::Io {
        path: named.display().to_string(),
        source,
    };
    let n = RESULTS_TEMP_COUNTER.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
    let tmp = results_sibling(path, &format!("tmp-{}-{n}", std::process::id()));
    let bak = results_sibling(path, "bak");
    let bak_tmp = results_sibling(path, &format!("bak-tmp-{}-{n}", std::process::id()));
    let write_result = (|| -> Result<(), WorkflowError> {
        {
            let mut file = std::fs::File::create(&tmp).map_err(|e| io(&tmp, e))?;
            file.write_all(bytes).map_err(|e| io(&tmp, e))?;
            file.sync_all().map_err(|e| io(&tmp, e))?;
        }
        if path.exists() {
            std::fs::copy(path, &bak_tmp).map_err(|e| io(&bak, e))?;
            // Windows `fs::copy` propagates read-only; clear it on the copy
            // so the write handle and later rename can replace the backup.
            #[cfg(windows)]
            {
                let mut perms = std::fs::metadata(&bak_tmp)
                    .map_err(|e| io(&bak, e))?
                    .permissions();
                if perms.readonly() {
                    #[allow(clippy::permissions_set_readonly_false)]
                    perms.set_readonly(false);
                    std::fs::set_permissions(&bak_tmp, perms).map_err(|e| io(&bak, e))?;
                }
            }
            // `File::open` is read-only; Windows requires write access for
            // `FlushFileBuffers` (`sync_all`).
            std::fs::OpenOptions::new()
                .write(true)
                .open(&bak_tmp)
                .and_then(|f| f.sync_all())
                .map_err(|e| io(&bak, e))?;
            // Replacing an existing read-only backup fails on Windows;
            // clear the flag first so the rename replaces it.
            #[cfg(windows)]
            if bak.exists() {
                let mut bp = std::fs::metadata(&bak)
                    .map_err(|e| io(&bak, e))?
                    .permissions();
                if bp.readonly() {
                    #[allow(clippy::permissions_set_readonly_false)]
                    bp.set_readonly(false);
                    std::fs::set_permissions(&bak, bp).map_err(|e| io(&bak, e))?;
                }
            }
            std::fs::rename(&bak_tmp, &bak).map_err(|e| io(&bak, e))?;
        }
        std::fs::rename(&tmp, path).map_err(|e| io(path, e))?;
        Ok(())
    })();
    if write_result.is_err() {
        let _ = std::fs::remove_file(&tmp);
        let _ = std::fs::remove_file(&bak_tmp);
    }
    write_result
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

    // Persist geometrically truthful anchors for the two named faces.
    // The preview is a parametric extrusion, so both faces are exact
    // rectangles known from `params` alone: FixedSupport_01 is the outer
    // wall face at x = 0 (wall_height x base_width, normal -X) and
    // LoadFace_01 is the distal base face at x = base_length_m
    // (base_thickness x base_width, normal +X) — the same faces the
    // exact-kernel path anchors in `build_l_bracket_document`. Each
    // rectangle borders four faces (the two profile neighbours plus the
    // front/back L-profile faces). These are real geometry signatures
    // for resolution/rebinding, not fabricated viewport selections;
    // without them the names above would be lost on save/reopen.
    let half_width = params.base_width_m * 0.5;
    doc.topological_names.anchor_face(
        "FixedSupport_01",
        &TopologyFace {
            rebuild_id: String::new(),
            known_name: None,
            area_m2: params.wall_height_m * params.base_width_m,
            centroid_m: [0.0, params.wall_height_m * 0.5, half_width],
            normal: [-1.0, 0.0, 0.0],
            adjacent_faces: 4,
            feature_id: Some(base.clone()),
        },
    )?;
    doc.topological_names.anchor_face(
        "LoadFace_01",
        &TopologyFace {
            rebuild_id: String::new(),
            known_name: None,
            area_m2: params.base_thickness_m * params.base_width_m,
            centroid_m: [
                params.base_length_m,
                params.base_thickness_m * 0.5,
                half_width,
            ],
            normal: [1.0, 0.0, 0.0],
            adjacent_faces: 4,
            feature_id: Some(base),
        },
    )?;

    doc.set_engineering_model(EngineeringModel {
        schema_version: ENGINEERING_SCHEMA_VERSION.into(),
        material: Some(params.material.clone()),
        mesh: Some(MeshSettings {
            global_size_m: params.mesh_size_m,
            min_size_m: Some(params.mesh_size_m * 0.5),
            max_size_m: Some(params.mesh_size_m * 1.5),
            element_family: "tet4".into(),
            growth_rate: None,
            curvature_refinement: false,
            local_refinements: Vec::new(),
            max_elements: None,
            max_nodes: None,
            element_order: 1,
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
            growth_rate: None,
            curvature_refinement: false,
            local_refinements: Vec::new(),
            max_elements: None,
            max_nodes: None,
            element_order: 1,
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

/// Relative tolerance for the meaningful-loading check, applied AFTER
/// aggregating nodal loads per node: the summed per-node force AND moment
/// magnitudes must both fall to at most this fraction of the summed raw
/// magnitudes before loading is refused as cancelling at every node.
/// Aggregation matters: a self-equilibrated load set (internal pressure on a
/// closed vessel, opposed end forces) has zero resultant force and moment
/// yet real stress, so resultant cancellation alone is NOT refused; only
/// loads that cancel node-by-node (e.g. +100 N and -100 N on the same face)
/// produce a trivial zero field. 1e-9 only catches (near-)exact cancellation
/// from load-integration arithmetic.
const RESULTANT_CANCELLATION_REL_TOL: f64 = 1.0e-9;

/// Relative tolerance for the rigid-body constraint check: fixed nodes count
/// as collinear when the largest perpendicular distance from the line through
/// the two most separated fixed positions is at most this fraction of that
/// separation. 1e-6 of the spread is far below any real face width (a
/// 100 mm x 0.05 mm fixed strip has ratio 5e-4 and passes) while still
/// refusing node sets whose off-line lever arm is numerically negligible.
const COLLINEAR_REL_TOL: f64 = 1.0e-6;

fn vec_norm(v: [f64; 3]) -> f64 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// Config-level §9.5 check, run in `ValidateConfig` before any kernel or
/// mesher work: a structural setup must state at least one load. Individual
/// load magnitudes are validated by `StructuralSetup::validate`; the
/// integrated resultant is re-checked after face mapping by
/// [`check_meaningful_loading`].
fn check_load_config_present(structural: &StructuralSetup) -> Result<(), WorkflowError> {
    if structural.force_face_name.is_none() && structural.face_loads.is_empty() {
        return Err(WorkflowError::NoMeaningfulLoading {
            reason: "no force face and no face loads are configured, so the solve \
                     would be a trivial zero-displacement equilibrium"
                .into(),
        });
    }
    Ok(())
}

/// Integrated §9.5 check on the consistent nodal loads, run before the
/// solve: refuses an empty load set, non-finite nodal forces, loads that
/// cancel at every node (per-node aggregated force and moment both within
/// [`RESULTANT_CANCELLATION_REL_TOL`] of the summed raw magnitudes), and
/// loads applied entirely to fixed nodes.
///
/// A pure couple and any self-equilibrated set with non-zero per-node loads
/// pass: zero resultant is not zero stress.
///
/// Load-on-fixed semantics: every workflow support is all-DOF fixed, so a
/// nodal force/moment on a fixed node is absorbed entirely by the reaction
/// and cannot deform the body. When the per-node aggregated load on *free*
/// nodes is within [`RESULTANT_CANCELLATION_REL_TOL`] of the summed raw
/// magnitudes (force and moment both), the solve would report a trivial
/// zero field with balanced reactions, so it is refused as
/// [`WorkflowError::LoadOnFixedSupport`] naming the fixed nodes involved.
/// Partial overlap is legitimate and passes: a load face sharing an edge
/// with a fixed face puts some nodal load on fixed nodes and the rest on
/// free nodes, and the free part acts normally.
fn check_meaningful_loading(
    point_loads: &[PointLoad],
    nodes: &[[f64; 3]],
    fixed_nodes: &[usize],
) -> Result<(), WorkflowError> {
    if point_loads.is_empty() {
        return Err(WorkflowError::NoMeaningfulLoading {
            reason: "no nodal loads were integrated from the configured faces".into(),
        });
    }
    let fixed: std::collections::BTreeSet<usize> = fixed_nodes.iter().copied().collect();
    let mut resultant_force = [0.0_f64; 3];
    let mut resultant_moment = [0.0_f64; 3];
    let mut force_scale = 0.0_f64;
    let mut moment_scale = 0.0_f64;
    let mut per_node: std::collections::BTreeMap<usize, ([f64; 3], [f64; 3])> =
        std::collections::BTreeMap::new();
    for load in point_loads {
        let position =
            nodes
                .get(load.node)
                .copied()
                .ok_or_else(|| WorkflowError::NoMeaningfulLoading {
                    reason: format!(
                        "nodal load references node {} outside the mesh ({} nodes)",
                        load.node,
                        nodes.len()
                    ),
                })?;
        if position.iter().any(|v| !v.is_finite())
            || load.force.iter().any(|v| !v.is_finite())
            || load.moment.iter().any(|v| !v.is_finite())
        {
            return Err(WorkflowError::NoMeaningfulLoading {
                reason: format!(
                    "nodal load at node {} is non-finite (force {:?} N, moment {:?} N*m)",
                    load.node, load.force, load.moment
                ),
            });
        }
        let moment = cross(position, load.force);
        let moment = [
            moment[0] + load.moment[0],
            moment[1] + load.moment[1],
            moment[2] + load.moment[2],
        ];
        force_scale += vec_norm(load.force);
        moment_scale += vec_norm(moment);
        let entry = per_node.entry(load.node).or_insert(([0.0; 3], [0.0; 3]));
        for (slot, value) in entry.0.iter_mut().zip(load.force) {
            *slot += value;
        }
        for (slot, value) in entry.1.iter_mut().zip(moment) {
            *slot += value;
        }
    }
    // Aggregated load that can act: per-node totals on free nodes only.
    let mut free_force = 0.0_f64;
    let mut free_moment = 0.0_f64;
    let mut loaded_fixed_nodes: Vec<usize> = Vec::new();
    for (node, (force, moment)) in &per_node {
        for (slot, value) in resultant_force.iter_mut().zip(force) {
            *slot += value.abs();
        }
        for (slot, value) in resultant_moment.iter_mut().zip(moment) {
            *slot += value.abs();
        }
        if fixed.contains(node) {
            if vec_norm(*force) > 0.0 || vec_norm(*moment) > 0.0 {
                loaded_fixed_nodes.push(*node);
            }
        } else {
            free_force += vec_norm(*force);
            free_moment += vec_norm(*moment);
        }
    }
    // resultant_* now hold summed per-node aggregated magnitudes (see doc).
    if !force_scale.is_finite() || !moment_scale.is_finite() {
        return Err(WorkflowError::NoMeaningfulLoading {
            reason: "integrated nodal loads overflow to a non-finite resultant".into(),
        });
    }
    if vec_norm(resultant_force) <= RESULTANT_CANCELLATION_REL_TOL * force_scale
        && vec_norm(resultant_moment) <= RESULTANT_CANCELLATION_REL_TOL * moment_scale
    {
        return Err(WorkflowError::NoMeaningfulLoading {
            reason: format!(
                "integrated loads cancel at every node: per-node aggregated force \
                 {resultant_force:?} N and moment {resultant_moment:?} N*m are both within \
                 {RESULTANT_CANCELLATION_REL_TOL:.0e} of the summed load magnitudes \
                 ({force_scale:.6e} N, {moment_scale:.6e} N*m)"
            ),
        });
    }
    if free_force <= RESULTANT_CANCELLATION_REL_TOL * force_scale
        && free_moment <= RESULTANT_CANCELLATION_REL_TOL * moment_scale
    {
        return Err(WorkflowError::LoadOnFixedSupport {
            reason: format!(
                "the integrated load acts entirely on fixed support node(s) \
                 {loaded_fixed_nodes:?}: aggregated free-node force {free_force:.6e} N and \
                 moment {free_moment:.6e} N*m are both within \
                 {RESULTANT_CANCELLATION_REL_TOL:.0e} of the summed load magnitudes \
                 ({force_scale:.6e} N, {moment_scale:.6e} N*m), so the load would be \
                 absorbed by the reactions and the displacement/stress field would be zero"
            ),
        });
    }
    Ok(())
}

/// §9.5 rigid-body constraint check on the fixed (all-DOF) node positions.
/// Fewer than 3 non-collinear distinct positions leave rigid rotation modes
/// unconstrained even though every fixed node is fully restrained: one
/// position leaves all three rotations about that point, and two positions
/// (or any collinear set) leave rotation about the line through them. A
/// planar fixed face with at least 3 non-collinear nodes passes. Duplicate
/// positions are deduplicated before the geometric test.
fn check_rigid_body_constraint(positions: &[[f64; 3]]) -> Result<(), WorkflowError> {
    let mut distinct: Vec<[f64; 3]> = Vec::new();
    for &position in positions {
        if position.iter().any(|v| !v.is_finite()) {
            return Err(WorkflowError::InsufficientConstraint {
                mode: format!(
                    "a fixed node has non-finite position {position:?} m; \
                     the mesh must be repaired before solving"
                ),
            });
        }
        if !distinct.contains(&position) {
            distinct.push(position);
        }
    }
    let Some(&first) = distinct.first() else {
        return Err(WorkflowError::InsufficientConstraint {
            mode: "no fixed nodes: all three rigid translations and all three rigid \
                   rotations are unconstrained; fix at least one face"
                .into(),
        });
    };
    // Diameter approximation: the fixed position farthest from the first.
    let mut farthest = first;
    let mut separation = 0.0_f64;
    for &position in &distinct {
        let delta = [
            position[0] - first[0],
            position[1] - first[1],
            position[2] - first[2],
        ];
        let distance = vec_norm(delta);
        if distance > separation {
            separation = distance;
            farthest = position;
        }
    }
    if separation == 0.0 {
        return Err(WorkflowError::InsufficientConstraint {
            mode: format!(
                "all {} fixed node(s) sit at the single position {first:?} m, so rigid \
                 rotations about all three axes through that point are unconstrained; \
                 fix a face (or faces) spanning at least 3 non-collinear nodes",
                positions.len()
            ),
        });
    }
    let axis = [
        (farthest[0] - first[0]) / separation,
        (farthest[1] - first[1]) / separation,
        (farthest[2] - first[2]) / separation,
    ];
    // Largest perpendicular distance from the line through the diameter pair.
    let mut max_off_line = 0.0_f64;
    for &position in &distinct {
        let delta = [
            position[0] - first[0],
            position[1] - first[1],
            position[2] - first[2],
        ];
        let off_line = vec_norm(cross(axis, delta));
        if off_line > max_off_line {
            max_off_line = off_line;
        }
    }
    if max_off_line <= COLLINEAR_REL_TOL * separation {
        return Err(WorkflowError::InsufficientConstraint {
            mode: format!(
                "the {} distinct fixed position(s) are collinear (largest off-line \
                 distance {max_off_line:.3e} m over a {separation:.3e} m spread), so \
                 rigid rotation about the axis through {first:?} m with direction \
                 {axis:?} is unconstrained; fix at least one additional node off \
                 that line (3 non-collinear fixed nodes in total)",
                distinct.len()
            ),
        });
    }
    Ok(())
}

/// Volume element family a run actually meshes with, for provenance.
/// `MeshSettings::element_family` is pinned to `"tet4"` (the linear
/// family); `element_order: 2` upgrades the mesh to Tet10 (+ Tri6
/// boundary) without changing that string, so copying the setting
/// verbatim recorded Tet10 runs as `tet4`. Derive the recorded family
/// from the order the mesher was actually given.
fn provenance_mesh_element_family(mesh_settings: &MeshSettings) -> &'static str {
    match mesh_settings.element_order {
        2 => "tet10",
        _ => "tet4",
    }
}

/// Builds the §10.3/§10.6 mesh controls for one workflow run from the
/// persisted mesh settings.
///
/// Local face refinements are refused by name here: they are keyed by
/// persistent CAD face name, the Gmsh worker only knows its physical
/// surface groups (`face_<tag>`), and the CAD-face-to-group association
/// (`map_cad_faces_to_surface_groups`) is computed from a finished mesh
/// in the FaceAssociation stage — after meshing. Resolving them needs a
/// two-pass mesh (probe, associate, re-mesh), which this single-pass
/// workflow does not do; silently dropping the refinement would solve a
/// different mesh than the user configured. The step-mesh/worker layer
/// accepts already-resolved group names for callers that have them.
fn mesh_controls_for_workflow(mesh_settings: &MeshSettings) -> Result<MeshControls, WorkflowError> {
    if !mesh_settings.local_refinements.is_empty() {
        let names: Vec<&str> = mesh_settings
            .local_refinements
            .iter()
            .map(|r| r.face_name.as_str())
            .collect();
        return Err(WorkflowError::Mesh(MeshError::InvalidMesh(format!(
            "mesh.local_refinements for CAD face(s) {names:?} cannot be resolved to Gmsh \
             surface groups before meshing in this single-pass workflow (face association \
             runs on the finished mesh); remove the local refinements or mesh through \
             generate_volume_mesh_from_step_with_controls with resolved group names"
        ))));
    }
    let controls = MeshControls {
        global_size_m: mesh_settings.global_size_m,
        min_size_m: mesh_settings.min_size_m,
        max_size_m: mesh_settings.max_size_m,
        growth_rate: mesh_settings.growth_rate,
        curvature_refinement: mesh_settings.curvature_refinement,
        element_order: mesh_settings.element_order,
        local_refinements: Vec::new(),
        limits: MeshResourceLimits::with_overrides(
            mesh_settings.max_elements,
            mesh_settings.max_nodes,
        ),
    };
    controls.validate()?;
    Ok(controls)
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
    // §10.3/§10.6 fail-fast: build (and validate) the mesh controls now,
    // so an unresolvable local refinement or invalid control is refused
    // before the exact recompute and Gmsh spend any work on it.
    let mesh_controls = match mesh_controls_for_workflow(&mesh_settings) {
        Ok(c) => c,
        Err(err) => {
            return Err(WorkflowStageError::from_tracker(
                tracker,
                WorkflowStage::ValidateConfig,
                err,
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
    // §9.5 meaningful loading, config level: refuse a load-free setup before
    // the exact recompute and meshing spend any work on it.
    if let Err(err) = check_load_config_present(&structural) {
        return Err(WorkflowStageError::from_tracker(
            tracker,
            WorkflowStage::ValidateConfig,
            err,
        ));
    }
    // §9.2 fail-fast material: resolve and validate the material record
    // now, before exact recompute + Gmsh meshing, and thread that single
    // record through preflight/solve/failure/provenance instead of
    // reloading it by name later (a mid-mesh file edit then affects the
    // next run, never half of this one). The profile validator requires
    // exactly what this workflow consumes — isotropic elastic (solve)
    // and strength (factor of safety is always assessed) — so an
    // orthotropic-only or strength-less material fails here by name,
    // not after the expensive stages. No default is substituted.
    let material = match load_material(&material_name, materials_dir).and_then(|m| {
        m.validate_for_linear_static_workflow()?;
        Ok(m)
    }) {
        Ok(m) => m,
        Err(err) => {
            return Err(WorkflowStageError::from_tracker(
                tracker,
                WorkflowStage::ValidateConfig,
                WorkflowError::Material(err),
            ));
        }
    };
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
    // PLAN_55 P2: stale MSH/response must not be parsed as this run's mesh.
    for stale in [&msh_path, &out_dir.join("mesh.mesh-response.json")] {
        match std::fs::remove_file(stale) {
            Ok(()) => {}
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
            Err(source) => {
                return Err(WorkflowStageError::from_tracker(
                    tracker,
                    WorkflowStage::VolumeMesh,
                    WorkflowError::Io {
                        path: stale.display().to_string(),
                        source,
                    },
                ))
            }
        }
    }
    let volume = match generate_volume_mesh_from_step_with_controls(
        &step_path,
        &msh_path,
        &mesh_controls,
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
        material,
        mesh_settings,
        structural,
        exact,
        volume,
        out_dir,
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
    material: MaterialRecord,
    mesh_settings: MeshSettings,
    structural: StructuralSetup,
    exact: ExactRecomputeReport,
    volume: StepVolumeMesh,
    out_dir: &Path,
) -> Result<WorkflowReport, WorkflowError> {
    // Defensive §9.2 re-check first, before any output directory or face
    // mapping: a hand-built record must not bypass schema/name/source/
    // density or the elastic+strength profile. The canonical name is
    // taken from the record itself — there is no separate name argument
    // left to disagree with it, and no material file is read after this
    // point in the run.
    material.validate_for_linear_static_workflow()?;
    // Defensive §9.5 re-check: the public entry point already refused a
    // load-free setup in ValidateConfig, but this seam must not solve one
    // either if called with a hand-built setup.
    check_load_config_present(&structural)?;
    std::fs::create_dir_all(out_dir).map_err(|source| WorkflowError::Io {
        path: out_dir.display().to_string(),
        source,
    })?;
    let topology: &KernelTopology = exact
        .topology
        .as_ref()
        .ok_or(WorkflowError::MissingConfig("kernel topology"))?;

    // PLAN_55 P2 interim: orphan groups (e.g. untagged catch-all "surface")
    // must fail closed, not silently drop boundary area/BCs.
    for group in volume
        .mesh
        .node_sets
        .keys()
        .chain(volume.surface_triangles.keys())
        .chain(volume.surface_quads.keys())
    {
        if !volume.surface_groups.contains_key(group) {
            return Err(WorkflowError::Mesh(MeshError::InvalidMesh(format!("surface group '{group}' is not a declared Gmsh surface group (untagged/stale elements refused)"))));
        }
    }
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
    // §9.5 rigid-body modes: all-DOF-fixed nodes still leave rotation modes
    // free unless their positions span 3 non-collinear points. Refuse by
    // name here instead of surfacing an opaque singular-matrix failure.
    let fixed_positions: Vec<[f64; 3]> = fixed_nodes
        .iter()
        .map(|&node| {
            volume
                .mesh
                .nodes
                .get(node)
                .copied()
                .ok_or_else(|| WorkflowError::UnresolvedFace {
                    name: structural.fixed_face_names.join(", "),
                    reason: format!(
                        "fixed node {node} is outside the mesh ({} nodes)",
                        volume.mesh.nodes.len()
                    ),
                })
        })
        .collect::<Result<_, _>>()?;
    check_rigid_body_constraint(&fixed_positions)?;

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
        let empty_tri6: Vec<[usize; 6]> = Vec::new();
        let triangles = volume
            .surface_triangles
            .get(&binding.surface_group)
            .unwrap_or(&empty_tris);
        let quads = volume
            .surface_quads
            .get(&binding.surface_group)
            .unwrap_or(&empty_quads);
        let tri6 = volume
            .surface_tri6
            .get(&binding.surface_group)
            .unwrap_or(&empty_tri6);
        if !tri6.is_empty() && (!triangles.is_empty() || !quads.is_empty()) {
            return Err(WorkflowError::UnresolvedFace {
                name: load_face.clone(),
                reason: format!(
                    "Gmsh surface group '{}' mixes Tri6 ({}) with Tri3/Quad4 ({}/{}) connectivity",
                    binding.surface_group,
                    tri6.len(),
                    triangles.len(),
                    quads.len()
                ),
            });
        }
        if tri6.is_empty() && triangles.is_empty() && quads.is_empty() {
            return Err(WorkflowError::UnresolvedFace {
                name: load_face.clone(),
                reason: format!(
                    "Gmsh surface group '{}' has no Tri3/Quad4/Tri6 connectivity for load integration",
                    binding.surface_group
                ),
            });
        }
        // Consistent nodal integration of the surface load; resultant and
        // moment follow from the element areas, not from equal node splitting.
        let (area, integrated) = if !tri6.is_empty() {
            let mut tri6_area = 0.0_f64;
            for t in tri6 {
                let mut pts = [[0.0_f64; 3]; 6];
                for (a, &nid) in t.iter().enumerate() {
                    pts[a] = volume.mesh.nodes[nid];
                }
                tri6_area += crate::element::tri6_curved_nodal_weights(pts).2;
            }
            let forces =
                crate::step_mesh::integrate_tri6_surface_load(&volume.mesh.nodes, tri6, *load)?;
            (tri6_area, forces)
        } else {
            let area = surface_area(&volume.mesh.nodes, triangles, quads)?;
            let forces = integrate_surface_load(&volume.mesh.nodes, triangles, quads, *load)?;
            (area, forces)
        };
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

    // §9.5 meaningful loading on the integrated nodal loads: refuse exact
    // force+moment cancellation, non-finite loads, and loads applied
    // entirely to fixed support nodes before the solver reports a trivial
    // zero-field equilibrium. A pure couple passes on its moment; partial
    // load/fixed overlap (shared face edge) passes on its free part.
    check_meaningful_loading(&point_loads, &volume.mesh.nodes, &fixed_nodes)?;

    // 4. Linear static solve with the assigned material. The single
    // record resolved in ValidateConfig (§9.2) is threaded into the
    // solve and reused for failure assessment and provenance below, so
    // all three describe the same material. The scene names it by its
    // canonical record name, not the authored alias.
    let scene_fixed_node_count = fixed_nodes.len();
    let scene = StructScene {
        schema_version: CURRENT_SCHEMA_VERSION.to_string(),
        case_name: format!("{}-{}", doc.name, part_id),
        seed: 0,
        analysis: StructAnalysisKind::LinearStatic,
        material: material.name.clone(),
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
    let run = run_struct_scene_with_material(&scene, &material)?;

    // 5. Equilibrium validation (§9.6): reactions must balance applied
    // loads in both force and moment about the global origin. The report
    // is kept on the result; the gate thresholds are unchanged.
    let reaction = run.results.reaction_sum_n;
    let equilibrium = EquilibriumReport::new(
        run.results.applied_load_sum_n,
        reaction,
        run.results.applied_load_moment_sum_nm,
        run.results.reaction_moment_sum_nm,
    );
    equilibrium.check()?;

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

    // 7. Provenance (§9.7) and save results beside the document. The
    // document hash is taken over the document carrying this run's
    // engineering setup with `last_analysis` cleared, so recording the
    // result below does not make it stale (see AnalysisProvenance).
    let mut provenance = {
        let mut engineering_for_hash = engineering.clone();
        engineering_for_hash.last_analysis = None;
        let mut doc_for_hash = doc.clone();
        doc_for_hash.engineering = Some(engineering_for_hash);
        AnalysisProvenance {
            document_hash: doc_for_hash.document_hash(),
            body_hash: exact.body_hash.clone(),
            part_id: part_id.to_string(),
            engineering_setup_hash: serde_json::to_vec(&(&material, &mesh_settings, &structural))
                .ok()
                .map(|bytes| blackbird_core::scene::sha256_hex(&bytes)),
            material: MaterialProvenance::from(&material),
            mesh_node_count: volume.mesh.nodes.len(),
            mesh_element_count: volume.mesh.elements.len(),
            mesh_global_size_m: mesh_settings.global_size_m,
            mesh_min_size_m: mesh_settings.min_size_m,
            mesh_max_size_m: mesh_settings.max_size_m,
            mesh_element_family: provenance_mesh_element_family(&mesh_settings).into(),
            fixed_face_names: structural.fixed_face_names.clone(),
            fixed_node_count: scene_fixed_node_count,
            load_face_names: surface_load_specs
                .iter()
                .map(|(name, _)| name.clone())
                .collect(),
            point_load_count: scene.point_loads.len(),
            solver: run.receipt.solver.clone(),
            solver_version: run.receipt.solver_version.clone(),
            run_id: run.receipt.run_id.clone(),
            results_hash: run.receipt.results_hash.clone(),
            solver_scene_hash: run.receipt.scene_hash.clone(),
            units: WORKFLOW_PROVENANCE_UNITS.into(),
            warnings: Vec::new(),
            equilibrium: equilibrium.clone(),
            convergence_state: ConvergenceState::NotAssessed,
            // No clock source is used in this crate; not fabricated.
            recorded_at_unix_seconds: None,
        }
    };
    // Geometry-to-mesh association record of the actual mesh handed to
    // the solver (`scene.mesh`, the clone `run` solved). Identity is
    // copied from the analysis provenance just built — part id, and
    // geometry hash = the kernel body hash (`None` when the kernel
    // reported none) — never invented; no geometry/mesh revision is
    // known here, so both stay `None`. CAD-face association stays
    // `Unavailable`: the scene mesh is volume-only Tet4 (boundary
    // Tri3/Quad4 were split into surface node sets / connectivity in
    // `step_mesh`), so there are no boundary elements whose physical
    // group could carry a kernel face id, and the real face bindings
    // persist separately in `face_bindings` below. The surface groups
    // themselves are still recorded, as node sets with counts.
    //
    // Failure policy: a provenance-only failure (e.g. duplicate element
    // ids in a mesh that nevertheless solved) must not discard a valid
    // solve. That mirrors the existing provenance pattern above —
    // `engineering_setup_hash` degrades to `None` on serialisation
    // failure rather than failing the run — except the absence is
    // named in `provenance.warnings` instead of silent.
    let mesh_provenance = match MeshProvenance::from_mesh(
        &scene.mesh,
        &MeshProvenanceInputs {
            source_part_id: Some(provenance.part_id.clone()),
            geometry_revision: None,
            geometry_hash: provenance.body_hash.clone(),
            mesh_revision: None,
            cad_face_by_physical_group: Default::default(),
        },
    ) {
        Ok(record) => Some(record),
        Err(err) => {
            provenance
                .warnings
                .push(format!("mesh_provenance_unavailable: {err}"));
            None
        }
    };
    let results_path = out_dir.join("results.json");
    let saved = WorkflowResults {
        schema_version: WORKFLOW_RESULTS_SCHEMA.into(),
        scene: scene.clone(),
        run: run.clone(),
        failure: failure.clone(),
        face_bindings: bindings.values().cloned().collect(),
        equilibrium: Some(equilibrium.clone()),
        provenance: Some(provenance.clone()),
        mesh_provenance: mesh_provenance.clone(),
    };
    saved.save(&results_path)?;

    // 8. Persist the analysis record in the document.
    let record = AnalysisRecord {
        run_id: run.receipt.run_id.clone(),
        solver: run.receipt.solver.clone(),
        material: material.name.clone(),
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
        // Bind the record to the exact input identity provenance carries,
        // so freshness survives save/reopen without the results file.
        binding: Some(AnalysisBinding {
            document_hash: provenance.document_hash.clone(),
            body_hash: provenance.body_hash.clone(),
            part_id: provenance.part_id.clone(),
            engineering_setup_hash: provenance.engineering_setup_hash.clone(),
            solver_scene_hash: provenance.solver_scene_hash.clone(),
            results_hash: provenance.results_hash.clone(),
        }),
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
        equilibrium,
        provenance,
        mesh_provenance,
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

        // Preview anchors persist through save/reopen unchanged.
        let anchors = &model.document.topological_names.anchors;
        assert_eq!(anchors.len(), 2);
        let fixed = &anchors["FixedSupport_01"];
        assert_eq!(fixed.centroid_m[0], 0.0);
        assert_eq!(fixed.normal, [-1.0, 0.0, 0.0]);
        let load = &anchors["LoadFace_01"];
        assert_eq!(load.centroid_m[0], LBracketParams::default().base_length_m);
        assert_eq!(load.normal, [1.0, 0.0, 0.0]);

        let json = serde_json::to_string_pretty(&model.document).unwrap();
        let reloaded = CadDocument::load_json(&json).unwrap();
        assert_eq!(reloaded.parts[0].features.len(), 3);
        assert_eq!(reloaded.engineering, model.document.engineering);
        assert_eq!(
            reloaded.topological_names.anchors,
            model.document.topological_names.anchors
        );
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
        type FaceFixture<'a> = (
            usize,
            &'a str,
            Vec<usize>,
            Vec<[usize; 3]>,
            [f64; 3],
            [f64; 3],
        );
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
                // Mirror the step_mesh producer: exactly one "volume"
                // element set holding every Tet4 id in order.
                element_sets: [("volume".to_string(), (0..6).collect())]
                    .into_iter()
                    .collect(),
            },
            gmsh_version: "synthetic".into(),
            surface_groups,
            surface_triangles,
            surface_tri6: BTreeMap::new(),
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
                growth_rate: None,
                curvature_refinement: false,
                local_refinements: Vec::new(),
                max_elements: None,
                max_nodes: None,
                element_order: 1,
            }),
            structural: Some(structural),
            last_analysis: None,
        }
    }

    /// The material record as `ValidateConfig` resolves it, for the stages seam.
    fn fixture_material() -> MaterialRecord {
        let materials = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../materials");
        load_material("Al 7075-T6", Some(&materials)).expect("fixture material must load")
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

        let report = run_structural_stages(
            &mut doc,
            "part-0001",
            engineering,
            fixture_material(),
            MeshSettings {
                global_size_m: 0.5,
                min_size_m: None,
                max_size_m: None,
                element_family: "tet4".into(),
                growth_rate: None,
                curvature_refinement: false,
                local_refinements: Vec::new(),
                max_elements: None,
                max_nodes: None,
                element_order: 1,
            },
            structural.clone(),
            exact,
            volume,
            &out_dir,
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

        // Point-loads ascending-runs era binding: the producer
        // appends one strictly-ascending unique-node block per
        // load spec (integrate_surface_load collects through a
        // BTreeMap in every branch) and records one
        // load_face_names entry per spec, duplicates preserved
        // (LoadFace_01 twice here), so beside mesh_provenance
        // the ascending runs in point_loads cannot exceed
        // load_face_names.len(). Boundary: the genuine fixture
        // sits exactly at the bound (3 runs == 3 load faces)
        // and loads (above). Stable-sorting the 12 loads
        // descending by node makes every adjacent pair
        // non-ascending (12 runs > 3 faces) while preserving
        // each node's aggregate, so with the scene/input hashes
        // and run_id re-synced only the era pin can refuse.
        // Without mesh_provenance the same file still loads
        // (pre-era residual).
        let ascending_runs = |results: &WorkflowResults| {
            1 + results
                .scene
                .point_loads
                .windows(2)
                .filter(|pair| pair[1].node <= pair[0].node)
                .count()
        };
        assert_eq!(saved.provenance.as_ref().unwrap().load_face_names.len(), 3);
        assert_eq!(ascending_runs(&saved), 3);
        let resync_hashes = |results: &mut WorkflowResults| {
            let scene_hash = results.scene.canonical_hash().unwrap();
            results.run.receipt.scene_hash = scene_hash.clone();
            let input_hash = sha256_hex(
                format!("{}{}", scene_hash, results.run.receipt.material_hash).as_bytes(),
            );
            results.run.receipt.run_id = format!("struct-{}", &input_hash[..12]);
            results.run.receipt.input_hash = input_hash;
            let provenance = results.provenance.as_mut().unwrap();
            provenance.solver_scene_hash = scene_hash;
            provenance.run_id = results.run.receipt.run_id.clone();
        };
        let mut descending_loads = saved.clone();
        descending_loads
            .scene
            .point_loads
            .sort_by_key(|load| std::cmp::Reverse(load.node));
        assert_eq!(ascending_runs(&descending_loads), 12);
        resync_hashes(&mut descending_loads);
        let descending_loads_path = out_dir.join("point-loads-descending-results.json");
        descending_loads.save(&descending_loads_path).unwrap();
        let err = WorkflowResults::load(&descending_loads_path)
            .expect_err("excess point-load ascending runs beside mesh_provenance must refuse");
        assert!(matches!(err, WorkflowError::InvalidResults { .. }), "{err}");
        let err = err.to_string();
        assert!(
            err.contains("point_loads")
                && err.contains("ascending runs")
                && err.contains("load_face_names")
                && err.contains("mesh_provenance"),
            "{err}"
        );
        let mut descending_loads_legacy = descending_loads.clone();
        descending_loads_legacy.mesh_provenance = None;
        let descending_loads_legacy_path =
            out_dir.join("point-loads-descending-legacy-results.json");
        descending_loads_legacy
            .save(&descending_loads_legacy_path)
            .unwrap();
        WorkflowResults::load(&descending_loads_legacy_path)
            .expect("excess point-load ascending runs without mesh_provenance must still load");
        WorkflowResults::load(&results_path).expect("genuine results must load");

        // Provenance face-names count era binding: the producer
        // records one face_bindings entry per topology face and
        // every distinct fixed/load name resolves injectively to
        // one of those faces, so beside mesh_provenance the
        // distinct names in fixed_face_names ∪ load_face_names
        // cannot exceed face_bindings.len(). This fixture: 6
        // bindings, fixed [FixedSupport_01], 3 load entries
        // (LoadFace_01 twice + TopFace), distinct union 3.
        // Appending 3 invented distinct load names sits exactly
        // at the count bound (6 == 6), so the count pin admits
        // it, but it now refuses under the load-groups contained
        // pin below (5 distinct load names, only 2 bound groups
        // contained in the point_loads nodes); a 4th invented
        // name (7 > 6) refuses here at the count pin first.
        // (Invented fixed names likewise refuse under the
        // fixed-groups contained pin below: only 1 bound
        // group is contained in the Fixed nodes.)
        // Without mesh_provenance the same excess still loads
        // (pre-era residual), and duplicates stay legal: only
        // distinct names count.
        assert_eq!(saved.face_bindings.len(), 6);
        let saved_provenance = saved.provenance.as_ref().unwrap();
        assert_eq!(
            saved_provenance.fixed_face_names,
            vec!["FixedSupport_01".to_string()]
        );
        assert_eq!(saved_provenance.load_face_names.len(), 3);
        let distinct_face_names = |results: &WorkflowResults| {
            let provenance = results.provenance.as_ref().unwrap();
            provenance
                .fixed_face_names
                .iter()
                .chain(provenance.load_face_names.iter())
                .collect::<BTreeSet<_>>()
                .len()
        };
        assert_eq!(distinct_face_names(&saved), 3);
        let mut at_bound = saved.clone();
        at_bound
            .provenance
            .as_mut()
            .unwrap()
            .load_face_names
            .extend([
                "InventedLoad_01".to_string(),
                "InventedLoad_02".to_string(),
                "InventedLoad_03".to_string(),
            ]);
        assert_eq!(distinct_face_names(&at_bound), 6);
        let at_bound_path = out_dir.join("provenance-face-names-at-bound-results.json");
        at_bound.save(&at_bound_path).unwrap();
        // At the count bound the count pin admits this file; the
        // load-groups contained pin refuses it (see below), so
        // invented load names no longer load at the bound.
        let err = WorkflowResults::load(&at_bound_path).expect_err(
            "invented load face names at the binding count bound must refuse \
             under the load-groups contained pin",
        );
        assert!(matches!(err, WorkflowError::InvalidResults { .. }), "{err}");
        let err = err.to_string();
        assert!(
            err.contains("load_face_names")
                && err.contains("contained")
                && err.contains("mesh_provenance"),
            "{err}"
        );
        let mut excess_names = at_bound.clone();
        excess_names
            .provenance
            .as_mut()
            .unwrap()
            .load_face_names
            .push("InventedLoad_04".to_string());
        assert_eq!(distinct_face_names(&excess_names), 7);
        let excess_names_path = out_dir.join("provenance-face-names-excess-results.json");
        excess_names.save(&excess_names_path).unwrap();
        let err = WorkflowResults::load(&excess_names_path)
            .expect_err("excess provenance face names beside mesh_provenance must refuse");
        assert!(matches!(err, WorkflowError::InvalidResults { .. }), "{err}");
        let err = err.to_string();
        assert!(
            err.contains("fixed_face_names")
                && err.contains("load_face_names")
                && err.contains("face_bindings")
                && err.contains("mesh_provenance"),
            "{err}"
        );
        let mut excess_names_legacy = excess_names.clone();
        excess_names_legacy.mesh_provenance = None;
        let excess_names_legacy_path =
            out_dir.join("provenance-face-names-excess-legacy-results.json");
        excess_names_legacy.save(&excess_names_legacy_path).unwrap();
        WorkflowResults::load(&excess_names_legacy_path)
            .expect("excess provenance face names without mesh_provenance must still load");
        let mut duplicate_fixed = saved.clone();
        duplicate_fixed
            .provenance
            .as_mut()
            .unwrap()
            .fixed_face_names = vec!["FixedSupport_01".to_string(); 10];
        assert_eq!(distinct_face_names(&duplicate_fixed), 3);
        let duplicate_fixed_path = out_dir.join("provenance-face-names-duplicate-results.json");
        duplicate_fixed.save(&duplicate_fixed_path).unwrap();
        WorkflowResults::load(&duplicate_fixed_path)
            .expect("duplicate provenance fixed face names must still load");

        // Fixed-groups contained era binding: the producer
        // contributes each distinct fixed face's entire bound
        // surface group to the Fixed preset, so beside
        // mesh_provenance the bound groups wholly contained in
        // the Fixed nodes must number at least the distinct
        // fixed_face_names. Boundary: the genuine fixture sits
        // exactly at the bound (1 contained group == 1 distinct
        // fixed name) and loads. Popping one Fixed node (4 -> 3)
        // leaves no bound group contained, so with
        // fixed_node_count and the scene/input hashes re-synced
        // only the era pin can refuse. Without mesh_provenance
        // the same truncated file still loads (pre-era
        // residual), and duplicates stay legal: only distinct
        // names count.
        let contained_groups = |results: &WorkflowResults| {
            let ConstraintPreset::Fixed { nodes } = &results.scene.constraint_presets[0] else {
                panic!("genuine fixture holds exactly one Fixed preset");
            };
            results
                .face_bindings
                .iter()
                .filter(|binding| {
                    results
                        .scene
                        .mesh
                        .node_sets
                        .get(&binding.surface_group)
                        .is_some_and(|group| group.iter().all(|node| nodes.contains(node)))
                })
                .count()
        };
        assert_eq!(contained_groups(&saved), 1);
        WorkflowResults::load(&results_path)
            .expect("genuine results at the contained-groups bound must load");
        let mut truncated_fixed = saved.clone();
        let ConstraintPreset::Fixed { nodes } = &mut truncated_fixed.scene.constraint_presets[0]
        else {
            panic!("genuine fixture holds exactly one Fixed preset");
        };
        assert_eq!(nodes.len(), 4);
        nodes.pop();
        assert_eq!(nodes.len(), 3);
        assert_eq!(contained_groups(&truncated_fixed), 0);
        truncated_fixed
            .provenance
            .as_mut()
            .unwrap()
            .fixed_node_count = 3;
        resync_hashes(&mut truncated_fixed);
        let truncated_fixed_path = out_dir.join("fixed-groups-truncated-results.json");
        truncated_fixed.save(&truncated_fixed_path).unwrap();
        let err = WorkflowResults::load(&truncated_fixed_path)
            .expect_err("truncated Fixed nodes beside mesh_provenance must refuse");
        assert!(matches!(err, WorkflowError::InvalidResults { .. }), "{err}");
        let err = err.to_string();
        assert!(
            err.contains("fixed_face_names")
                && err.contains("contained")
                && err.contains("mesh_provenance"),
            "{err}"
        );
        let mut truncated_fixed_legacy = truncated_fixed.clone();
        truncated_fixed_legacy.mesh_provenance = None;
        let truncated_fixed_legacy_path =
            out_dir.join("fixed-groups-truncated-legacy-results.json");
        truncated_fixed_legacy
            .save(&truncated_fixed_legacy_path)
            .unwrap();
        WorkflowResults::load(&truncated_fixed_legacy_path)
            .expect("truncated Fixed nodes without mesh_provenance must still load");
        let mut duplicate_fixed_contained = saved.clone();
        duplicate_fixed_contained
            .provenance
            .as_mut()
            .unwrap()
            .fixed_face_names = vec!["FixedSupport_01".to_string(); 10];
        let duplicate_fixed_contained_path = out_dir.join("fixed-groups-duplicate-results.json");
        duplicate_fixed_contained
            .save(&duplicate_fixed_contained_path)
            .unwrap();
        WorkflowResults::load(&duplicate_fixed_contained_path)
            .expect("duplicate fixed face names at the contained bound must still load");

        // Load-groups contained era binding: the producer
        // integrates each distinct load face over its entire
        // bound surface group, emitting a point load for every
        // group node, so beside mesh_provenance the bound
        // groups wholly contained in the point_loads node set
        // must number at least the distinct load_face_names.
        // Boundary: the genuine fixture sits exactly at the
        // bound (2 contained groups == 2 distinct load names:
        // LoadFace_01 twice + TopFace) and loads. One invented
        // distinct load name (3 > 2, distinct union 4 <= 6 so
        // the count pin admits it) refuses. Without
        // mesh_provenance the same file still loads (pre-era
        // residual). Duplicates from two specs on one face stay
        // legal (the genuine fixture has one); doubling the
        // names without the loads they record is refused by the
        // deficient-count pin below. Residual: contained groups
        // other than the resolved load faces' own groups count toward the
        // bound, so a renamed load face can still load while
        // the genuine groups remain contained.
        let contained_load_groups = |results: &WorkflowResults| {
            let load_nodes: BTreeSet<usize> =
                results.scene.point_loads.iter().map(|l| l.node).collect();
            results
                .face_bindings
                .iter()
                .filter(|binding| {
                    results
                        .scene
                        .mesh
                        .node_sets
                        .get(&binding.surface_group)
                        .is_some_and(|group| group.iter().all(|node| load_nodes.contains(node)))
                })
                .count()
        };
        let genuine_load_names = saved.provenance.as_ref().unwrap().load_face_names.clone();
        assert_eq!(genuine_load_names.iter().collect::<BTreeSet<_>>().len(), 2);
        assert_eq!(contained_load_groups(&saved), 2);
        WorkflowResults::load(&results_path)
            .expect("genuine results at the load contained-groups bound must load");
        let mut invented_load = saved.clone();
        invented_load
            .provenance
            .as_mut()
            .unwrap()
            .load_face_names
            .push("InventedLoad_01".to_string());
        assert_eq!(distinct_face_names(&invented_load), 4);
        let invented_load_path = out_dir.join("load-groups-invented-results.json");
        invented_load.save(&invented_load_path).unwrap();
        let err = WorkflowResults::load(&invented_load_path)
            .expect_err("invented load face name beside mesh_provenance must refuse");
        assert!(matches!(err, WorkflowError::InvalidResults { .. }), "{err}");
        let err = err.to_string();
        assert!(
            err.contains("load_face_names")
                && err.contains("contained")
                && err.contains("mesh_provenance"),
            "{err}"
        );
        let mut invented_load_legacy = invented_load.clone();
        invented_load_legacy.mesh_provenance = None;
        let invented_load_legacy_path = out_dir.join("load-groups-invented-legacy-results.json");
        invented_load_legacy
            .save(&invented_load_legacy_path)
            .unwrap();
        WorkflowResults::load(&invented_load_legacy_path)
            .expect("invented load face name without mesh_provenance must still load");
        let mut duplicate_load = saved.clone();
        duplicate_load
            .provenance
            .as_mut()
            .unwrap()
            .load_face_names
            .extend(genuine_load_names);
        let duplicate_load_path = out_dir.join("load-groups-duplicate-results.json");
        duplicate_load.save(&duplicate_load_path).unwrap();
        // Doubling the names passes this contained-groups pin
        // (only distinct names count) but records six specs
        // against twelve point loads, so the deficient-count
        // pin below refuses it beside mesh_provenance.
        let err = WorkflowResults::load(&duplicate_load_path)
            .expect_err("doubled load face names beside mesh_provenance must refuse");
        assert!(matches!(err, WorkflowError::InvalidResults { .. }), "{err}");
        let err = err.to_string();
        assert!(
            err.contains("point_loads")
                && err.contains("load_face_names")
                && err.contains("mesh_provenance"),
            "{err}"
        );
        // Partial-overlap control in genuine shape: renaming
        // TopFace to the fixed face leaves one load face fixed
        // and one free, with both resolved groups contained in
        // the point_loads nodes, so it still loads beside
        // mesh_provenance.
        let mut partial_overlap = saved.clone();
        partial_overlap.provenance.as_mut().unwrap().load_face_names = vec![
            "LoadFace_01".to_string(),
            "LoadFace_01".to_string(),
            "FixedSupport_01".to_string(),
        ];
        let partial_overlap_path = out_dir.join("load-groups-partial-overlap-results.json");
        partial_overlap.save(&partial_overlap_path).unwrap();
        WorkflowResults::load(&partial_overlap_path)
            .expect("partial load/fixed overlap in genuine shape must still load");

        // Point-loads excess-count era binding: the producer
        // integrates each load spec over its resolved bound
        // surface group, emitting at most one point load per
        // group node per spec, and records one load_face_names
        // entry per spec, so beside mesh_provenance
        // point_loads.len() cannot exceed load_face_names.len()
        // times the largest face_bindings node_count. Boundary:
        // the genuine fixture sits exactly at the bound (3 specs
        // x largest group 4 = 12 loads) and loads. Inserting one
        // zero-force point load at node 0 (13 loads, sums and
        // ascending runs unchanged) with point_load_count and
        // the scene/input hashes re-synced refuses. Without
        // mesh_provenance the same file still loads (pre-era
        // residual).
        let max_binding_nodes = saved
            .face_bindings
            .iter()
            .map(|binding| binding.node_count)
            .max()
            .unwrap();
        assert_eq!(max_binding_nodes, 4);
        assert_eq!(saved.scene.point_loads.len(), 12);
        assert_eq!(
            saved.provenance.as_ref().unwrap().load_face_names.len() * max_binding_nodes,
            12
        );
        WorkflowResults::load(&results_path)
            .expect("genuine results at the point-loads count bound must load");
        let mut excess_loads = saved.clone();
        excess_loads.scene.point_loads.insert(
            0,
            PointLoad {
                node: 0,
                force: [0.0, 0.0, 0.0],
                moment: [0.0, 0.0, 0.0],
            },
        );
        assert_eq!(excess_loads.scene.point_loads.len(), 13);
        excess_loads.provenance.as_mut().unwrap().point_load_count = 13;
        resync_hashes(&mut excess_loads);
        let excess_loads_path = out_dir.join("point-loads-excess-count-results.json");
        excess_loads.save(&excess_loads_path).unwrap();
        let err = WorkflowResults::load(&excess_loads_path)
            .expect_err("excess point loads beside mesh_provenance must refuse");
        assert!(matches!(err, WorkflowError::InvalidResults { .. }), "{err}");
        let err = err.to_string();
        assert!(
            err.contains("point_loads")
                && err.contains("load_face_names")
                && err.contains("mesh_provenance"),
            "{err}"
        );
        let mut excess_loads_legacy = excess_loads.clone();
        excess_loads_legacy.mesh_provenance = None;
        let excess_loads_legacy_path = out_dir.join("point-loads-excess-count-legacy-results.json");
        excess_loads_legacy.save(&excess_loads_legacy_path).unwrap();
        WorkflowResults::load(&excess_loads_legacy_path)
            .expect("excess point loads without mesh_provenance must still load");

        // Point-loads deficient-count era binding: the producer
        // integrates each load spec over its resolved bound
        // surface group, emitting a point load for every group
        // node, and records one load_face_names entry per spec,
        // so beside mesh_provenance point_loads.len() cannot fall
        // below load_face_names.len() times the smallest
        // face_bindings node_count. Boundary: the genuine fixture
        // sits exactly at the bound (3 specs x smallest group 4 =
        // 12 loads) and loads. Merging entry 4's force and moment
        // into entry 0 and removing entry 4 (11 loads, sums
        // unchanged) with point_load_count and the scene/input
        // hashes re-synced refuses. Without mesh_provenance the
        // same file still loads (pre-era residual).
        let min_binding_nodes = saved
            .face_bindings
            .iter()
            .map(|binding| binding.node_count)
            .min()
            .unwrap();
        assert_eq!(min_binding_nodes, 4);
        assert_eq!(
            saved.provenance.as_ref().unwrap().load_face_names.len() * min_binding_nodes,
            12
        );
        WorkflowResults::load(&results_path)
            .expect("genuine results at the point-loads deficient-count bound must load");
        let mut deficient_loads = saved.clone();
        let merged = deficient_loads.scene.point_loads[4].clone();
        for axis in 0..3 {
            deficient_loads.scene.point_loads[0].force[axis] += merged.force[axis];
            deficient_loads.scene.point_loads[0].moment[axis] += merged.moment[axis];
        }
        deficient_loads.scene.point_loads.remove(4);
        assert_eq!(deficient_loads.scene.point_loads.len(), 11);
        deficient_loads
            .provenance
            .as_mut()
            .unwrap()
            .point_load_count = 11;
        resync_hashes(&mut deficient_loads);
        let deficient_loads_path = out_dir.join("point-loads-deficient-count-results.json");
        deficient_loads.save(&deficient_loads_path).unwrap();
        let err = WorkflowResults::load(&deficient_loads_path)
            .expect_err("deficient point loads beside mesh_provenance must refuse");
        assert!(matches!(err, WorkflowError::InvalidResults { .. }), "{err}");
        let err = err.to_string();
        assert!(
            err.contains("point_loads")
                && err.contains("load_face_names")
                && err.contains("mesh_provenance"),
            "{err}"
        );
        let mut deficient_loads_legacy = deficient_loads.clone();
        deficient_loads_legacy.mesh_provenance = None;
        let deficient_loads_legacy_path =
            out_dir.join("point-loads-deficient-count-legacy-results.json");
        deficient_loads_legacy
            .save(&deficient_loads_legacy_path)
            .unwrap();
        WorkflowResults::load(&deficient_loads_legacy_path)
            .expect("deficient point loads without mesh_provenance must still load");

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
        // Record is bound to the run's input identity: binding matches
        // provenance exactly, the persisted document reads Current, and
        // an edit stales it without loading the results file.
        assert!(record_binding_matches_provenance(
            record,
            &report.provenance
        ));
        assert_eq!(
            doc.analysis_freshness(),
            blackbird_cad::document_kernel::AnalysisFreshness::Current
        );
        let mut edited = doc.clone();
        edited.name = "edited-after-run".into();
        assert!(matches!(
            edited.analysis_freshness(),
            blackbird_cad::document_kernel::AnalysisFreshness::Stale { .. }
        ));
        let mut legacy = record.clone();
        legacy.binding = None;
        assert!(!record_binding_matches_provenance(
            &legacy,
            &report.provenance
        ));
    }

    #[test]
    fn in_process_stages_refuse_malformed_or_unresolved_loads_by_name() {
        use blackbird_cad::document_kernel::FaceLoadSpec;

        let base_mesh = MeshSettings {
            global_size_m: 0.5,
            min_size_m: None,
            max_size_m: None,
            element_family: "tet4".into(),
            growth_rate: None,
            curvature_refinement: false,
            local_refinements: Vec::new(),
            max_elements: None,
            max_nodes: None,
            element_order: 1,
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
            fixture_material(),
            base_mesh.clone(),
            structural.clone(),
            exact,
            volume,
            &out_dir,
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
            fixture_material(),
            base_mesh.clone(),
            structural.clone(),
            exact,
            volume,
            &out_dir,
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
            fixture_material(),
            base_mesh,
            structural.clone(),
            exact,
            volume,
            &out_dir,
        )
        .unwrap_err();
        let msg = format!("{err}");
        assert!(matches!(err, WorkflowError::UnresolvedFace { .. }), "{msg}");
        assert!(msg.contains("Tri3/Quad4"), "{msg}");
    }

    #[test]
    fn in_process_stages_refuse_lost_ambiguous_and_edge_named_boundary_conditions() {
        use blackbird_cad::document_kernel::FaceLoadSpec;

        let base_mesh = MeshSettings {
            global_size_m: 0.5,
            min_size_m: None,
            max_size_m: None,
            element_family: "tet4".into(),
            growth_rate: None,
            curvature_refinement: false,
            local_refinements: Vec::new(),
            max_elements: None,
            max_nodes: None,
            element_order: 1,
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
            fixture_material(),
            base_mesh.clone(),
            load_setup.clone(),
            exact,
            volume,
            &out_dir,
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
            fixture_material(),
            base_mesh.clone(),
            load_setup.clone(),
            exact,
            volume,
            &out_dir,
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
            fixture_material(),
            base_mesh,
            structural,
            exact,
            volume,
            &out_dir,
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
                WorkflowError::Material(MaterialError::NotFound {
                    name: "Nope".into(),
                    dir: "materials".into(),
                }),
                WorkflowStage::ValidateConfig,
            ),
            (
                WorkflowError::NoMeaningfulLoading {
                    reason: "cancelling".into(),
                },
                WorkflowStage::BoundaryConditions,
            ),
            (
                WorkflowError::InsufficientConstraint {
                    mode: "collinear".into(),
                },
                WorkflowStage::BoundaryConditions,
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
        let mesh = MeshSettings {
            global_size_m: 0.5,
            min_size_m: None,
            max_size_m: None,
            element_family: "tet4".into(),
            growth_rate: None,
            curvature_refinement: false,
            local_refinements: Vec::new(),
            max_elements: None,
            max_nodes: None,
            element_order: 1,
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
            fixture_material(),
            mesh,
            setup,
            exact,
            volume,
            &out_dir,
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
                growth_rate: None,
                curvature_refinement: false,
                local_refinements: Vec::new(),
                max_elements: None,
                max_nodes: None,
                element_order: 1,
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
        // Real materials dir: the material now resolves in ValidateConfig
        // (§9.2 fail-fast), so the run must reach RecomputeExact to fail there.
        let materials = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../materials");
        let err = run_structural_workflow_with_ledger(
            &mut doc,
            &part_id,
            &kernel,
            &out_dir,
            Some(&materials),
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

    fn fixture_mesh_settings() -> MeshSettings {
        MeshSettings {
            global_size_m: 0.5,
            min_size_m: None,
            max_size_m: None,
            element_family: "tet4".into(),
            growth_rate: None,
            curvature_refinement: false,
            local_refinements: Vec::new(),
            max_elements: None,
            max_nodes: None,
            element_order: 1,
        }
    }

    #[test]
    fn workflow_mesh_controls_pass_through_and_refuse_local_refinements() {
        use blackbird_cad::document_kernel::LocalMeshRefinement;

        let mut settings = fixture_mesh_settings();
        settings.growth_rate = Some(1.3);
        settings.curvature_refinement = true;
        settings.max_elements = Some(90_000);
        settings.element_order = 2;
        let controls = mesh_controls_for_workflow(&settings).unwrap();
        assert_eq!(controls.growth_rate, Some(1.3));
        assert!(controls.curvature_refinement);
        assert_eq!(controls.element_order, 2, "Tet10 order must reach Gmsh controls");
        // Provenance must record the family actually meshed: order 2
        // is Tet10 even though the element_family setting stays the
        // pinned linear "tet4" string.
        assert_eq!(provenance_mesh_element_family(&settings), "tet10");
        settings.element_order = 1;
        assert_eq!(provenance_mesh_element_family(&settings), "tet4");
        assert_eq!(controls.limits.max_elements, 90_000);
        // Unset node cap keeps the documented §10.6 default.
        assert_eq!(
            controls.limits.max_nodes,
            crate::mesh::DEFAULT_MAX_MESH_NODES
        );

        // A CAD-face local refinement cannot be resolved to a Gmsh group
        // before meshing in this single-pass workflow: refused by name,
        // never silently dropped.
        settings.local_refinements = vec![LocalMeshRefinement {
            face_name: "fixed_end".into(),
            target_size_m: 0.1,
        }];
        let err = mesh_controls_for_workflow(&settings).unwrap_err();
        let message = err.to_string();
        assert!(message.contains("local_refinements"), "{message}");
        assert!(message.contains("fixed_end"), "{message}");
    }

    #[test]
    fn meaningful_loading_refuses_empty_cancelling_and_nonfinite_but_not_a_couple() {
        let nodes = vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]];
        let load = |node: usize, force: [f64; 3]| PointLoad {
            node,
            force,
            moment: [0.0; 3],
        };

        // No loads at all.
        let err = check_meaningful_loading(&[], &nodes, &[]).unwrap_err();
        assert!(
            matches!(err, WorkflowError::NoMeaningfulLoading { .. }),
            "{err}"
        );

        // Exactly cancelling loads at the same position: force and moment
        // resultants are both zero.
        let err = check_meaningful_loading(
            &[load(1, [0.0, -100.0, 0.0]), load(1, [0.0, 100.0, 0.0])],
            &nodes,
            &[],
        )
        .unwrap_err();
        let msg = format!("{err}");
        assert!(
            matches!(err, WorkflowError::NoMeaningfulLoading { .. }),
            "{msg}"
        );
        assert!(msg.contains("cancel"), "{msg}");

        // All-zero nodal forces are not meaningful loading either.
        assert!(check_meaningful_loading(&[load(0, [0.0; 3])], &nodes, &[]).is_err());

        // Non-finite nodal force is refused by name.
        let err =
            check_meaningful_loading(&[load(0, [f64::NAN, 0.0, 0.0])], &nodes, &[]).unwrap_err();
        assert!(format!("{err}").contains("non-finite"), "{err}");

        // A pure couple: zero resultant force, non-zero resultant moment
        // (100 N at x=1 m opposed by 100 N at the origin) must pass.
        check_meaningful_loading(
            &[load(0, [0.0, 100.0, 0.0]), load(1, [0.0, -100.0, 0.0])],
            &nodes,
            &[],
        )
        .expect("pure couple is meaningful loading");

        // Self-equilibrated opposed end forces: resultant force AND moment
        // both zero, but per-node loads are real (closed-vessel pressure
        // analogue) and must pass.
        check_meaningful_loading(
            &[load(0, [100.0, 0.0, 0.0]), load(1, [-100.0, 0.0, 0.0])],
            &nodes,
            &[],
        )
        .expect("self-equilibrated loading is meaningful");

        // A small but real resultant (1e-4 of the summed magnitudes, far
        // above the 1e-9 cancellation tolerance) must pass.
        check_meaningful_loading(
            &[load(1, [0.0, -100.0, 0.0]), load(1, [0.0, 99.99, 0.0])],
            &nodes,
            &[],
        )
        .expect("small real resultant is meaningful loading");

        // Load applied entirely to a fixed node: absorbed by the reaction,
        // zero field, refused by name.
        let err =
            check_meaningful_loading(&[load(0, [0.0, -100.0, 0.0])], &nodes, &[0]).unwrap_err();
        let msg = format!("{err}");
        assert!(
            matches!(err, WorkflowError::LoadOnFixedSupport { .. }),
            "{msg}"
        );
        assert!(msg.contains("fixed support node(s) [0]"), "{msg}");
        assert_eq!(err.failing_stage(), WorkflowStage::BoundaryConditions);

        // A point moment entirely on a fixed node is refused the same way.
        let err = check_meaningful_loading(
            &[PointLoad {
                node: 0,
                force: [0.0; 3],
                moment: [0.0, 0.0, 50.0],
            }],
            &nodes,
            &[0],
        )
        .unwrap_err();
        assert!(
            matches!(err, WorkflowError::LoadOnFixedSupport { .. }),
            "{err}"
        );

        // Partial overlap is legitimate: part of the load on the fixed
        // node, part on a free node (shared face edge) passes.
        check_meaningful_loading(
            &[load(0, [0.0, -100.0, 0.0]), load(1, [0.0, -100.0, 0.0])],
            &nodes,
            &[0],
        )
        .expect("partial load/fixed overlap is meaningful loading");

        // Cancelling loads on free nodes plus a real load only on the
        // fixed node still cannot act.
        let err = check_meaningful_loading(
            &[
                load(1, [0.0, -100.0, 0.0]),
                load(1, [0.0, 100.0, 0.0]),
                load(0, [0.0, -50.0, 0.0]),
            ],
            &nodes,
            &[0],
        )
        .unwrap_err();
        assert!(
            matches!(err, WorkflowError::LoadOnFixedSupport { .. }),
            "{err}"
        );
    }

    #[test]
    fn rigid_body_constraint_names_unconstrained_rotation_modes() {
        // One distinct position (duplicates deduplicated): all 3 rotations.
        let err = check_rigid_body_constraint(&[[0.0, 0.0, 0.0], [0.0, 0.0, 0.0]]).unwrap_err();
        let msg = format!("{err}");
        assert!(
            matches!(err, WorkflowError::InsufficientConstraint { .. }),
            "{msg}"
        );
        assert!(msg.contains("all three axes"), "{msg}");

        // Two positions: rotation about the line through them.
        let err = check_rigid_body_constraint(&[[0.0, 0.0, 0.0], [0.1, 0.0, 0.0]]).unwrap_err();
        let msg = format!("{err}");
        assert!(msg.contains("collinear"), "{msg}");
        assert!(msg.contains("rotation about the axis"), "{msg}");
        assert!(msg.contains("3 non-collinear"), "{msg}");

        // Three collinear positions, and a near-collinear set whose off-line
        // distance is within 1e-6 of the spread, are refused the same way.
        assert!(check_rigid_body_constraint(
            &[[0.0, 0.0, 0.0], [0.05, 0.0, 0.0], [0.1, 0.0, 0.0],]
        )
        .is_err());
        assert!(check_rigid_body_constraint(&[
            [0.0, 0.0, 0.0],
            [0.1, 0.0, 0.0],
            [0.05, 1.0e-8, 0.0],
        ])
        .is_err());

        // A planar fixed face (>= 3 non-collinear nodes) passes, as does a
        // thin but real strip (off-line ratio 5e-4, above the tolerance).
        check_rigid_body_constraint(&[
            [0.0, 0.0, 0.0],
            [0.0, 0.04, 0.0],
            [0.0, 0.04, 0.01],
            [0.0, 0.0, 0.01],
        ])
        .expect("planar fixed face constrains all rigid modes");
        check_rigid_body_constraint(&[[0.0, 0.0, 0.0], [0.1, 0.0, 0.0], [0.05, 5.0e-5, 0.0]])
            .expect("thin fixed strip still constrains rotation");

        // Non-finite fixed position is refused by name.
        let err = check_rigid_body_constraint(&[[f64::INFINITY, 0.0, 0.0]]).unwrap_err();
        assert!(format!("{err}").contains("non-finite"), "{err}");
    }

    #[test]
    fn in_process_stages_refuse_no_load_cancelling_loads_and_single_node_fix() {
        let out_dir = fixture_out_dir("presolve");
        let mut doc = CadDocument::new("cube-presolve");

        // No force face and no face loads: refused before any solve.
        let structural = StructuralSetup {
            fixed_face_names: vec!["FixedSupport_01".into()],
            force_face_name: None,
            force_direction: [0.0, -1.0, 0.0],
            force_magnitude_n: 0.0,
            face_loads: Vec::new(),
        };
        let (volume, exact) = synthetic_cube_fixture();
        let err = run_structural_stages(
            &mut doc,
            "part-0001",
            fixture_engineering(structural.clone()),
            fixture_material(),
            fixture_mesh_settings(),
            structural,
            exact,
            volume,
            &out_dir,
        )
        .unwrap_err();
        let msg = format!("{err}");
        assert!(
            matches!(err, WorkflowError::NoMeaningfulLoading { .. }),
            "{msg}"
        );
        assert!(msg.contains("no force face"), "{msg}");

        // Two equal and opposite total forces on the same face integrate to
        // cancelling nodal loads (force and moment resultants both zero).
        let structural = StructuralSetup {
            fixed_face_names: vec!["FixedSupport_01".into()],
            force_face_name: None,
            force_direction: [0.0, -1.0, 0.0],
            force_magnitude_n: 0.0,
            face_loads: vec![
                FaceLoadSpec::total_force("LoadFace_01", [0.0, -100.0, 0.0]),
                FaceLoadSpec::total_force("LoadFace_01", [0.0, 100.0, 0.0]),
            ],
        };
        let (volume, exact) = synthetic_cube_fixture();
        let err = run_structural_stages(
            &mut doc,
            "part-0001",
            fixture_engineering(structural.clone()),
            fixture_material(),
            fixture_mesh_settings(),
            structural,
            exact,
            volume,
            &out_dir,
        )
        .unwrap_err();
        let msg = format!("{err}");
        assert!(
            matches!(err, WorkflowError::NoMeaningfulLoading { .. }),
            "{msg}"
        );
        assert!(msg.contains("cancel"), "{msg}");

        // Load face is the fixed face: every integrated nodal load lands
        // on a fixed node, so the field would be trivially zero with
        // balanced reactions. Refused by name before the solve.
        let structural = StructuralSetup {
            fixed_face_names: vec!["FixedSupport_01".into()],
            force_face_name: Some("FixedSupport_01".into()),
            force_direction: [0.0, -1.0, 0.0],
            force_magnitude_n: 100.0,
            face_loads: Vec::new(),
        };
        let (volume, exact) = synthetic_cube_fixture();
        let err = run_structural_stages(
            &mut doc,
            "part-0001",
            fixture_engineering(structural.clone()),
            fixture_material(),
            fixture_mesh_settings(),
            structural,
            exact,
            volume,
            &out_dir,
        )
        .unwrap_err();
        let msg = format!("{err}");
        assert!(
            matches!(err, WorkflowError::LoadOnFixedSupport { .. }),
            "{msg}"
        );
        assert!(msg.contains("fixed support node"), "{msg}");

        // Fixed face reduced to a single mesh node: rigid rotations about
        // that point are unconstrained and named before the solve.
        let structural = StructuralSetup {
            fixed_face_names: vec!["FixedSupport_01".into()],
            force_face_name: Some("LoadFace_01".into()),
            force_direction: [0.0, -1.0, 0.0],
            force_magnitude_n: 100.0,
            face_loads: Vec::new(),
        };
        let (mut volume, exact) = synthetic_cube_fixture();
        volume.mesh.node_sets.insert("face_fixed".into(), vec![0]);
        let err = run_structural_stages(
            &mut doc,
            "part-0001",
            fixture_engineering(structural.clone()),
            fixture_material(),
            fixture_mesh_settings(),
            structural,
            exact,
            volume,
            &out_dir,
        )
        .unwrap_err();
        let msg = format!("{err}");
        assert!(
            matches!(err, WorkflowError::InsufficientConstraint { .. }),
            "{msg}"
        );
        assert!(msg.contains("all three axes"), "{msg}");
    }

    fn ledger_doc(material: &str, structural: StructuralSetup) -> (CadDocument, String) {
        let mut doc = CadDocument::new("ledger-presolve");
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
            material: Some(material.into()),
            mesh: Some(MeshSettings {
                global_size_m: 0.01,
                min_size_m: None,
                max_size_m: None,
                element_family: "tet4".into(),
                growth_rate: None,
                curvature_refinement: false,
                local_refinements: Vec::new(),
                max_elements: None,
                max_nodes: None,
                element_order: 1,
            }),
            structural: Some(structural),
            last_analysis: None,
        })
        .unwrap();
        (doc, part_id)
    }

    #[test]
    fn ledger_refuses_unknown_material_and_no_load_at_validate_config() {
        use blackbird_cad::kernel::MockKernel;

        let materials = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../materials");
        // The mock kernel would fail RecomputeExact; failing at
        // ValidateConfig proves the checks run before kernel/mesher work.
        let kernel = MockKernel::unsupported("make_box");
        let loaded = StructuralSetup {
            fixed_face_names: vec!["FixedSupport_01".into()],
            force_face_name: Some("LoadFace_01".into()),
            force_direction: [0.0, -1.0, 0.0],
            force_magnitude_n: 50.0,
            face_loads: Vec::new(),
        };

        // Unknown material fails fast at ValidateConfig (§9.2).
        let (mut doc, part_id) = ledger_doc("No Such Material XYZ", loaded.clone());
        let out_dir = fixture_out_dir("bad-material");
        let err = run_structural_workflow_with_ledger(
            &mut doc,
            &part_id,
            &kernel,
            &out_dir,
            Some(&materials),
            &CancelToken::new(),
        )
        .unwrap_err();
        assert_eq!(err.stage, WorkflowStage::ValidateConfig, "{err}");
        assert!(
            matches!(err.error, WorkflowError::Material(_)),
            "{}",
            err.error
        );
        assert!(format!("{}", err.error).contains("No Such Material XYZ"));
        assert_eq!(err.stages[0].state, StageState::Failed);
        assert!(err.stages[1..]
            .iter()
            .all(|r| r.state == StageState::Pending));

        // A real material without the blocks this workflow needs (CFRP is
        // orthotropic-only: no isotropic elastic, no isotropic strength)
        // fails at ValidateConfig (§9.2), not after meshing/solving, and
        // no default material is substituted for it.
        let (mut doc, part_id) = ledger_doc("CFRP Unidirectional", loaded.clone());
        let out_dir = fixture_out_dir("cfrp-material");
        let err = run_structural_workflow_with_ledger(
            &mut doc,
            &part_id,
            &kernel,
            &out_dir,
            Some(&materials),
            &CancelToken::new(),
        )
        .unwrap_err();
        assert_eq!(err.stage, WorkflowStage::ValidateConfig, "{err}");
        assert!(
            matches!(err.error, WorkflowError::Material(_)),
            "{}",
            err.error
        );
        assert!(
            format!("{}", err.error).contains("elastic"),
            "{}",
            err.error
        );
        assert_eq!(err.stages[0].state, StageState::Failed);

        // No load configured fails at ValidateConfig (§9.5), even with a
        // valid material.
        let unloaded = StructuralSetup {
            force_face_name: None,
            force_magnitude_n: 0.0,
            ..loaded
        };
        let (mut doc, part_id) = ledger_doc("Al 7075-T6", unloaded);
        let out_dir = fixture_out_dir("no-load");
        let err = run_structural_workflow_with_ledger(
            &mut doc,
            &part_id,
            &kernel,
            &out_dir,
            Some(&materials),
            &CancelToken::new(),
        )
        .unwrap_err();
        assert_eq!(err.stage, WorkflowStage::ValidateConfig, "{err}");
        assert!(
            matches!(err.error, WorkflowError::NoMeaningfulLoading { .. }),
            "{}",
            err.error
        );
        assert_eq!(err.stages[0].state, StageState::Failed);
        assert!(err.stages[1..]
            .iter()
            .all(|r| r.state == StageState::Pending));
    }

    #[test]
    fn equilibrium_balanced_passes_with_zero_normalised_residual() {
        let report = EquilibriumReport::new(
            [0.0, -1150.0, 0.0],
            [0.0, 1150.0, 0.0],
            [575.0, 0.0, -650.0],
            [-575.0, 0.0, 650.0],
        );
        assert!(report.passed && report.force_passed && report.moment_passed);
        assert_eq!(report.force_residual_n, [0.0; 3]);
        assert_eq!(report.moment_residual_nm, [0.0; 3]);
        assert_eq!(report.normalised_force_residual, 0.0);
        assert_eq!(report.normalised_moment_residual, 0.0);
        // Tolerance is exactly the pre-existing 1e-6 * max(|applied|, 1).
        assert_eq!(report.force_tolerance_n, 1.0e-6 * 1150.0);
        report.check().unwrap();
    }

    #[test]
    fn equilibrium_unbalanced_fails_naming_the_quantities() {
        let report =
            EquilibriumReport::new([0.0, -100.0, 0.0], [0.0, 99.0, 0.0], [0.0; 3], [0.0; 3]);
        assert!(!report.passed && !report.force_passed && report.moment_passed);
        assert_eq!(report.force_residual_n, [0.0, -1.0, 0.0]);
        assert!((report.normalised_force_residual - 0.01).abs() < 1e-15);
        let err = report.check().unwrap_err();
        assert!(
            matches!(err, WorkflowError::NotInEquilibrium { .. }),
            "{err}"
        );
        let msg = err.to_string();
        for needle in ["residual", "reactions", "applied", "tolerance"] {
            assert!(msg.contains(needle), "{msg} missing {needle}");
        }
        // Moment-only imbalance names the moment variant instead.
        let report = EquilibriumReport::new(
            [0.0, -100.0, 0.0],
            [0.0, 100.0, 0.0],
            [10.0, 0.0, 0.0],
            [-9.0, 0.0, 0.0],
        );
        assert!(!report.passed && report.force_passed && !report.moment_passed);
        assert!(matches!(
            report.check().unwrap_err(),
            WorkflowError::NotInMomentEquilibrium { .. }
        ));
    }

    #[test]
    fn equilibrium_pure_couple_passes_on_moment_alone() {
        let report =
            EquilibriumReport::new([0.0; 3], [0.0; 3], [0.0, 0.0, 50.0], [0.0, 0.0, -50.0]);
        assert!(report.passed);
        assert_eq!(report.normalised_moment_residual, 0.0);
        // Moment scale = max(|applied moment|, |applied force|, 1) = 50.
        assert_eq!(report.moment_tolerance_nm, 1.0e-6 * 50.0);
        report.check().unwrap();
    }

    #[test]
    fn equilibrium_non_finite_residual_fails() {
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let report =
                EquilibriumReport::new([0.0, -100.0, 0.0], [0.0, bad, 0.0], [0.0; 3], [0.0; 3]);
            assert!(!report.passed && !report.force_passed, "reaction {bad}");
            assert!(report.check().is_err());
            let report = EquilibriumReport::new([0.0; 3], [0.0; 3], [bad, 0.0, 0.0], [0.0; 3]);
            assert!(!report.passed && !report.moment_passed, "moment {bad}");
            assert!(report.check().is_err());
        }
    }

    #[test]
    fn equilibrium_huge_resultants_do_not_overflow_into_a_false_pass() {
        // Hand-computed: applied 1.4e154 N on x is cancelled on x but
        // leaves a 1.3e154 N transverse residual — a 1.3/1.4 = 0.929
        // relative imbalance, grossly outside the 1e-6 tolerance. The
        // naive sqrt(sum of squares) magnitude squares 1.4e154 to inf,
        // making the scale and tolerance inf and the normalised
        // residual 0, so this used to PASS. It must FAIL, with a
        // finite tolerance of 1e-6 * 1.4e154 = 1.4e148 N.
        let report = EquilibriumReport::new(
            [1.4e154, 0.0, 0.0],
            [-1.4e154, 1.3e154, 0.0],
            [0.0; 3],
            [0.0; 3],
        );
        assert!(!report.passed && !report.force_passed, "{report:?}");
        assert!(report.force_tolerance_n.is_finite(), "{report:?}");
        assert!(
            (report.normalised_force_residual - 1.3 / 1.4).abs() < 1e-12,
            "{report:?}"
        );
        assert!(matches!(
            report.check().unwrap_err(),
            WorkflowError::NotInEquilibrium { .. }
        ));
        // The same overflow on the moment side must not pass either:
        // applied moment 1.4e154 N*m, transverse residual 1.3e154 N*m.
        let report = EquilibriumReport::new(
            [0.0; 3],
            [0.0; 3],
            [1.4e154, 0.0, 0.0],
            [-1.4e154, 1.3e154, 0.0],
        );
        assert!(!report.passed && !report.moment_passed, "{report:?}");
        assert!(report.moment_tolerance_nm.is_finite(), "{report:?}");
        assert!(matches!(
            report.check().unwrap_err(),
            WorkflowError::NotInMomentEquilibrium { .. }
        ));
        // A genuinely balanced huge resultant still passes: exact
        // cancellation leaves a zero residual at any scale.
        let report = EquilibriumReport::new(
            [1.4e154, 0.0, 0.0],
            [-1.4e154, 0.0, 0.0],
            [0.0; 3],
            [0.0; 3],
        );
        assert!(report.passed, "{report:?}");
        assert_eq!(report.normalised_force_residual, 0.0);
    }

    #[test]
    fn equilibrium_normalisation_is_scale_aware_with_unit_floor() {
        // Large load: 1 N residual on 2e6 N applied normalises to 5e-7,
        // inside the 1e-6 relative tolerance (absolute tolerance 2 N).
        let report = EquilibriumReport::new(
            [2.0e6, 0.0, 0.0],
            [-2.0e6 + 1.0, 0.0, 0.0],
            [0.0; 3],
            [0.0; 3],
        );
        assert!(report.passed);
        assert_eq!(report.force_tolerance_n, 2.0);
        assert!((report.normalised_force_residual - 5.0e-7).abs() < 1e-15);
        // Small load: the scale floors at 1 N, so a 2e-6 N residual on a
        // 0.5 N load normalises to 2e-6 and fails (tolerance stays 1e-6 N).
        let report = EquilibriumReport::new(
            [0.5, 0.0, 0.0],
            [-0.5 + 2.0e-6, 0.0, 0.0],
            [0.0; 3],
            [0.0; 3],
        );
        assert!(!report.passed);
        assert_eq!(report.force_tolerance_n, 1.0e-6);
        assert!((report.normalised_force_residual - 2.0e-6).abs() < 1e-15);
        // Moment scale also takes the applied force magnitude: no applied
        // moment, 1e4 N applied force, 5e-3 N*m residual -> 5e-7, passes.
        let report = EquilibriumReport::new(
            [1.0e4, 0.0, 0.0],
            [-1.0e4, 0.0, 0.0],
            [0.0; 3],
            [5.0e-3, 0.0, 0.0],
        );
        assert!(report.passed);
        assert_eq!(report.moment_tolerance_nm, 1.0e-2);
        assert!((report.normalised_moment_residual - 5.0e-7).abs() < 1e-15);
        // Boundary (PLAN_55_60 §7.1): on 1e6 N applied the tolerance is
        // exactly 1 N; a residual of exactly 1 N passes (<=), and
        // 1.000001 N — just outside — fails.
        let report = EquilibriumReport::new(
            [1.0e6, 0.0, 0.0],
            [-1.0e6 + 1.0, 0.0, 0.0],
            [0.0; 3],
            [0.0; 3],
        );
        assert!(report.passed, "{report:?}");
        assert_eq!(report.normalised_force_residual, EQUILIBRIUM_REL_TOL);
        let report = EquilibriumReport::new(
            [1.0e6, 0.0, 0.0],
            [-1.0e6 + 1.000001, 0.0, 0.0],
            [0.0; 3],
            [0.0; 3],
        );
        assert!(!report.passed && !report.force_passed, "{report:?}");
    }

    fn sample_provenance() -> AnalysisProvenance {
        AnalysisProvenance {
            document_hash: "doc-hash".into(),
            body_hash: Some("body-hash".into()),
            part_id: "part-0001".into(),
            engineering_setup_hash: Some("setup-hash".into()),
            material: MaterialProvenance {
                name: "Al 7075-T6".into(),
                youngs_modulus_pa: Some(71.7e9),
                poisson_ratio: Some(0.33),
                density_kg_m3: 2810.0,
                yield_strength_pa: Some(503.0e6),
                ultimate_strength_pa: Some(572.0e6),
            },
            mesh_node_count: 8,
            mesh_element_count: 6,
            mesh_global_size_m: 0.5,
            mesh_min_size_m: None,
            mesh_max_size_m: None,
            mesh_element_family: "tet4".into(),
            fixed_face_names: vec!["FixedSupport_01".into()],
            fixed_node_count: 4,
            load_face_names: vec!["LoadFace_01".into()],
            point_load_count: 4,
            solver: "blackbird-structures".into(),
            solver_version: "0.1.0".into(),
            run_id: "run-1".into(),
            results_hash: "results-hash".into(),
            solver_scene_hash: "scene-hash".into(),
            units: "SI (m, N, Pa, N*m)".into(),
            warnings: Vec::new(),
            equilibrium: EquilibriumReport::new(
                [0.0, -100.0, 0.0],
                [0.0, 100.0, 0.0],
                [0.0; 3],
                [0.0; 3],
            ),
            convergence_state: ConvergenceState::NotAssessed,
            recorded_at_unix_seconds: None,
        }
    }

    #[test]
    fn provenance_staleness_tracks_document_and_body_hash() {
        let provenance = sample_provenance();
        assert!(provenance.is_current_for("doc-hash", Some("body-hash")));
        assert!(!provenance.is_stale_for("doc-hash", Some("body-hash")));
        // Any document edit (geometry/material/load/support) moves the hash.
        assert!(provenance.is_stale_for("other-doc", Some("body-hash")));
        // A different exact body is stale even at the same document hash.
        assert!(provenance.is_stale_for("doc-hash", Some("other-body")));
        // Recorded body vs no current body: sameness cannot be confirmed.
        assert!(provenance.is_stale_for("doc-hash", None));
        // Convergence is explicitly not assessed for a single run, and no
        // timestamp is fabricated.
        assert_eq!(provenance.convergence_state, ConvergenceState::NotAssessed);
        assert_eq!(provenance.recorded_at_unix_seconds, None);
        let json = serde_json::to_string(&provenance).unwrap();
        assert!(json.contains("\"not_assessed\""), "{json}");
        assert!(!json.contains("recorded_at_unix_seconds"), "{json}");
    }

    #[test]
    fn old_workflow_results_without_equilibrium_or_provenance_still_load() {
        let (volume, exact) = synthetic_cube_fixture();
        let structural = StructuralSetup {
            fixed_face_names: vec!["FixedSupport_01".into()],
            force_face_name: Some("LoadFace_01".into()),
            force_direction: [0.0, -1.0, 0.0],
            force_magnitude_n: 120.0,
            face_loads: Vec::new(),
        };
        let engineering = fixture_engineering(structural.clone());
        let mut doc = CadDocument::new("cube-provenance");
        let out_dir = fixture_out_dir("provenance");
        let report = run_structural_stages(
            &mut doc,
            "part-0001",
            engineering,
            fixture_material(),
            MeshSettings {
                global_size_m: 0.5,
                min_size_m: None,
                max_size_m: None,
                element_family: "tet4".into(),
                growth_rate: None,
                curvature_refinement: false,
                local_refinements: Vec::new(),
                max_elements: None,
                max_nodes: None,
                element_order: 1,
            },
            structural,
            exact,
            volume,
            &out_dir,
        )
        .expect("fixture stages must solve");

        // §9.6/§9.7 are on the report and persisted in results.json.
        assert!(report.equilibrium.passed);
        assert!(report.equilibrium.normalised_force_residual <= EQUILIBRIUM_REL_TOL);
        let provenance = &report.provenance;
        assert_eq!(provenance.part_id, "part-0001");
        assert_eq!(provenance.body_hash, None, "kernel reported no body hash");
        assert!(provenance.engineering_setup_hash.is_some());
        assert_eq!(provenance.material.name, "Al 7075-T6");
        assert!(provenance.material.youngs_modulus_pa.is_some());
        assert!(provenance.material.yield_strength_pa.is_some());
        assert_eq!(provenance.mesh_node_count, 8);
        assert_eq!(provenance.mesh_element_count, 6);
        assert_eq!(provenance.fixed_face_names, vec!["FixedSupport_01"]);
        assert_eq!(provenance.load_face_names, vec!["LoadFace_01"]);
        assert_eq!(provenance.convergence_state, ConvergenceState::NotAssessed);
        assert!(provenance.warnings.is_empty());
        // Recording the result in the document must not make it stale.
        let current = AnalysisProvenance::document_hash_for(&doc);
        assert!(provenance.is_current_for(&current, None), "{provenance:?}");
        assert!(provenance.is_stale_for("edited-doc", None));

        let saved = WorkflowResults::load(&report.results_path).expect("results reload");
        assert_eq!(saved.equilibrium.as_ref(), Some(&report.equilibrium));
        assert_eq!(saved.provenance.as_ref(), Some(&report.provenance));

        // Mesh provenance is populated from the actual solved scene mesh
        // and persisted additively: identity comes from the analysis
        // provenance (part id; geometry hash = kernel body hash, `None`
        // here because the kernel reported none — never invented), the
        // hash/counts re-derive from the embedded mesh, and CAD-face
        // association stays unavailable because the scene mesh is
        // volume-only (boundary groups survive as node sets, recorded
        // below, not as Tri3/Quad4 elements to trace).
        let mesh_provenance = report
            .mesh_provenance
            .as_ref()
            .expect("mesh provenance populated");
        assert_eq!(saved.mesh_provenance.as_ref(), Some(mesh_provenance));
        assert_eq!(mesh_provenance.source_part_id.as_deref(), Some("part-0001"));
        assert_eq!(mesh_provenance.geometry_hash, None);
        assert_eq!(mesh_provenance.geometry_revision, None);
        assert_eq!(mesh_provenance.mesh_revision, None);
        assert_eq!(mesh_provenance.node_count, 8);
        assert_eq!(mesh_provenance.element_count, 6);
        assert_eq!(mesh_provenance.element_counts_by_kind["tet4"], 6);
        assert_eq!(mesh_provenance.untagged_element_count, 6);
        assert!(mesh_provenance.physical_groups.is_empty());
        assert!(mesh_provenance.boundary_elements.is_empty());
        assert_eq!(mesh_provenance.node_sets.len(), 6);
        assert!(mesh_provenance
            .node_sets
            .iter()
            .all(|set| set.name.starts_with("face_") && set.count == 4));
        let rederived = crate::mesh_provenance::MeshProvenance::from_mesh(
            &saved.scene.mesh,
            &crate::mesh_provenance::MeshProvenanceInputs {
                source_part_id: Some("part-0001".to_string()),
                ..Default::default()
            },
        )
        .unwrap();
        assert_eq!(mesh_provenance.mesh_hash, rederived.mesh_hash);
        assert_eq!(mesh_provenance, &rederived);
        // Serde round-trip of the whole results record keeps it exact.
        let round_tripped: WorkflowResults =
            serde_json::from_str(&serde_json::to_string(&saved).unwrap()).unwrap();
        assert_eq!(round_tripped.mesh_provenance, saved.mesh_provenance);

        // A pre-E2 results.json (no equilibrium/provenance keys) still loads,
        // with both explicitly None rather than assumed.
        let text = std::fs::read_to_string(&report.results_path).unwrap();
        let mut value: serde_json::Value = serde_json::from_str(&text).unwrap();
        let object = value.as_object_mut().unwrap();
        assert!(object.remove("equilibrium").is_some());
        assert!(object.remove("provenance").is_some());
        assert!(object.remove("mesh_provenance").is_some());
        let old_path = out_dir.join("old-results.json");
        std::fs::write(&old_path, serde_json::to_string_pretty(&value).unwrap()).unwrap();
        let old = WorkflowResults::load(&old_path).expect("old results must load");
        assert_eq!(old.equilibrium, None);
        assert_eq!(old.provenance, None);
        assert_eq!(old.mesh_provenance, None);
        assert_eq!(old.run.receipt.run_id, saved.run.receipt.run_id);

        // A hand-edited results.json must not present a false passed
        // equilibrium or grafted provenance: load re-derives and
        // cross-checks what the writer guarantees.
        let base: serde_json::Value = serde_json::from_str(&text).unwrap();
        let tampered = |name: &str, mutate: &dyn Fn(&mut serde_json::Value)| {
            let mut value = base.clone();
            mutate(&mut value);
            let path = out_dir.join(format!("tampered-{name}.json"));
            std::fs::write(&path, serde_json::to_string_pretty(&value).unwrap()).unwrap();
            WorkflowResults::load(&path)
        };
        // Widen every binding's centroid_tol_m tenfold with confidence
        // recomputed to the producer formula, so only a pin of
        // centroid_tol_m itself can refuse it.
        let widen_centroid_tol = |v: &mut serde_json::Value| {
            for binding in v["face_bindings"].as_array_mut().unwrap() {
                let area_tol = binding["tolerance"]["area_rel_tol"].as_f64().unwrap();
                let area_error = binding["area_rel_error"].as_f64().unwrap();
                let centroid_error = binding["centroid_error_m"].as_f64().unwrap();
                let widened =
                    binding["tolerance"]["centroid_tol_m"].as_f64().unwrap() * 10.0;
                binding["tolerance"]["centroid_tol_m"] = serde_json::json!(widened);
                let normalized =
                    0.5 * (area_error / area_tol) + 0.5 * (centroid_error / widened);
                binding["confidence"] =
                    serde_json::json!((1.0 - normalized).clamp(0.0, 1.0));
            }
        };
        // Rewrite provenance.mesh_global_size_m together with every
        // binding's centroid_tol_m (and confidence), keeping the
        // centroid era identity intact so a mesh-window mutation
        // below is refused/accepted by the window check alone.
        let set_global_size = |v: &mut serde_json::Value, global: f64| {
            v["provenance"]["mesh_global_size_m"] = serde_json::json!(global);
            let centroid_tol = (global * 0.05).max(1e-5);
            for binding in v["face_bindings"].as_array_mut().unwrap() {
                let area_tol = binding["tolerance"]["area_rel_tol"].as_f64().unwrap();
                let area_error = binding["area_rel_error"].as_f64().unwrap();
                let centroid_error = binding["centroid_error_m"].as_f64().unwrap();
                binding["tolerance"]["centroid_tol_m"] = serde_json::json!(centroid_tol);
                let normalized =
                    0.5 * (area_error / area_tol) + 0.5 * (centroid_error / centroid_tol);
                binding["confidence"] =
                    serde_json::json!((1.0 - normalized).clamp(0.0, 1.0));
            }
        };
        for (name, mutate) in [
            (
                "passed-flag",
                &(|v: &mut serde_json::Value| {
                    v["equilibrium"]["passed"] = serde_json::json!(false);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "derived-field",
                &(|v: &mut serde_json::Value| {
                    v["equilibrium"]["normalised_force_residual"] = serde_json::json!(0.0);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "applied-force",
                &(|v: &mut serde_json::Value| {
                    v["equilibrium"]["applied_force_n"][1] = serde_json::json!(-999.0);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "provenance-equilibrium",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["equilibrium"]["passed"] = serde_json::json!(false);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "provenance-run-id",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["run_id"] = serde_json::json!("other-run");
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "truncated-displacements",
                &(|v: &mut serde_json::Value| {
                    v["run"]["results"]["nodal_displacements_m"]
                        .as_array_mut()
                        .unwrap()
                        .pop();
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "grafted-element-stress",
                &(|v: &mut serde_json::Value| {
                    v["run"]["results"]["element_stresses"][0]["element_id"] =
                        serde_json::json!(999);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "receipt-maximum",
                &(|v: &mut serde_json::Value| {
                    v["run"]["receipt"]["max_von_mises_pa"] = serde_json::json!(1.0);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "receipt-seed",
                &(|v: &mut serde_json::Value| {
                    v["run"]["receipt"]["seed"] = serde_json::json!(7);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "receipt-input-hash",
                &(|v: &mut serde_json::Value| {
                    v["run"]["receipt"]["input_hash"] = serde_json::json!("0".repeat(64));
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                // Moving an embedded mesh node after the run: counts,
                // ids, equilibrium and results all still agree, so only
                // recomputing receipt.scene_hash catches it.
                "scene-node-moved",
                &(|v: &mut serde_json::Value| {
                    v["scene"]["mesh"]["nodes"][0][0] = serde_json::json!(0.25);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "results-summary-hash",
                &(|v: &mut serde_json::Value| {
                    v["run"]["results"]["load_path"]["summary"] =
                        serde_json::json!("grafted summary");
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "failure-element",
                &(|v: &mut serde_json::Value| {
                    v["failure"]["elements"][0]["element_id"] = serde_json::json!(999);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "provenance-mesh-count",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["mesh_node_count"] = serde_json::json!(999);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "provenance-fixed-node-count",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["fixed_node_count"] = serde_json::json!(999);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "stress-graft",
                &(|v: &mut serde_json::Value| {
                    let stress = v["run"]["results"]["element_stresses"][0]["von_mises_pa"]
                        .as_f64()
                        .unwrap();
                    v["run"]["results"]["element_stresses"][0]["von_mises_pa"] =
                        serde_json::json!(stress * 2.0 + 1.0);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "displacement-truncated",
                &(|v: &mut serde_json::Value| {
                    v["run"]["results"]["nodal_displacements_m"]
                        .as_array_mut()
                        .unwrap()
                        .pop();
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "element-id-duplicated",
                &(|v: &mut serde_json::Value| {
                    let first = v["run"]["results"]["element_stresses"][0]["element_id"].clone();
                    v["run"]["results"]["element_stresses"][1]["element_id"] = first;
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "receipt-maxima",
                &(|v: &mut serde_json::Value| {
                    let max = v["run"]["receipt"]["max_von_mises_pa"].as_f64().unwrap();
                    v["run"]["receipt"]["max_von_mises_pa"] = serde_json::json!(max + 1.0);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "receipt-seed",
                &(|v: &mut serde_json::Value| {
                    let seed = v["run"]["receipt"]["seed"].as_u64().unwrap();
                    v["run"]["receipt"]["seed"] = serde_json::json!(seed + 1);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "receipt-material",
                &(|v: &mut serde_json::Value| {
                    v["run"]["receipt"]["material_name"] = serde_json::json!("Other Material");
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "legacy-zero-reactions",
                &(|v: &mut serde_json::Value| {
                    let object = v.as_object_mut().unwrap();
                    object.remove("equilibrium");
                    object.remove("provenance");
                    object.remove("mesh_provenance");
                    v["run"]["results"]["reaction_sum_n"] = serde_json::json!([0.0, 0.0, 0.0]);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            // Failure-binding: the failure block is covered by no hash,
            // so each row must re-derive from the element stresses,
            // the scene material and the default policy the sole
            // producer uses. Every case below is internally consistent
            // (safety factors / minima adjusted where needed) and used
            // to load clean.
            (
                "failure-governing-zeroed",
                &(|v: &mut serde_json::Value| {
                    v["failure"]["elements"][0]["governing_stress_pa"] = serde_json::json!(0.0);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "failure-governing-negative",
                &(|v: &mut serde_json::Value| {
                    v["failure"]["elements"][0]["governing_stress_pa"] = serde_json::json!(-1.0);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "failure-utilisation-scaled-down",
                &(|v: &mut serde_json::Value| {
                    for element in v["failure"]["elements"].as_array_mut().unwrap() {
                        let utilisation = element["utilisation"].as_f64().unwrap() / 10.0;
                        element["utilisation"] = serde_json::json!(utilisation);
                        element["safety_factor"] = serde_json::json!(1.0 / utilisation);
                    }
                    let min_sf = v["failure"]["min_safety_factor"].as_f64().unwrap();
                    v["failure"]["min_safety_factor"] = serde_json::json!(min_sf * 10.0);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "failure-allowables-empty",
                &(|v: &mut serde_json::Value| {
                    v["failure"]["elements"][0]["allowables"] = serde_json::json!([]);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "failure-allowable-negative",
                &(|v: &mut serde_json::Value| {
                    let value = v["failure"]["elements"][0]["allowables"][0]["value_pa"]
                        .as_f64()
                        .unwrap();
                    v["failure"]["elements"][0]["allowables"][0]["value_pa"] =
                        serde_json::json!(-value);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "failure-allowable-renamed-property",
                &(|v: &mut serde_json::Value| {
                    v["failure"]["elements"][0]["allowables"][0]["property"] =
                        serde_json::json!("strength.ultimate_pa");
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "failure-allowable-other-material",
                &(|v: &mut serde_json::Value| {
                    v["failure"]["elements"][0]["allowables"][0]["material"] =
                        serde_json::json!("Other Material");
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "failure-allowable-duplicated",
                &(|v: &mut serde_json::Value| {
                    let allowable = v["failure"]["elements"][0]["allowables"][0].clone();
                    v["failure"]["elements"][0]["allowables"]
                        .as_array_mut()
                        .unwrap()
                        .push(allowable);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "failure-allowable-scaled-with-utilisation",
                &(|v: &mut serde_json::Value| {
                    for element in v["failure"]["elements"].as_array_mut().unwrap() {
                        let value = element["allowables"][0]["value_pa"].as_f64().unwrap();
                        element["allowables"][0]["value_pa"] = serde_json::json!(value * 10.0);
                        let utilisation = element["utilisation"].as_f64().unwrap() / 10.0;
                        element["utilisation"] = serde_json::json!(utilisation);
                        element["safety_factor"] = serde_json::json!(1.0 / utilisation);
                    }
                    let min_sf = v["failure"]["min_safety_factor"].as_f64().unwrap();
                    v["failure"]["min_safety_factor"] = serde_json::json!(min_sf * 10.0);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            // Failure allowable uniformity: every row's allowable is
            // cloned from the single material record, so source and
            // reference_temperature_k are identical on all rows. A
            // graft on one row only used to load clean. No range or
            // non-empty pin: a uniform rewrite on all rows is
            // undetectable (positive control below).
            (
                "failure-allowable-source-grafted-one-row",
                &(|v: &mut serde_json::Value| {
                    v["failure"]["elements"][1]["allowables"][0]["source"] =
                        serde_json::json!("grafted source");
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "failure-allowable-reference-temperature-grafted-one-row",
                &(|v: &mut serde_json::Value| {
                    v["failure"]["elements"][1]["allowables"][0]["reference_temperature_k"] =
                        serde_json::json!(293.15);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "failure-criterion-relabelled",
                &(|v: &mut serde_json::Value| {
                    v["failure"]["criterion"] = serde_json::json!("max_principal_stress");
                    for element in v["failure"]["elements"].as_array_mut().unwrap() {
                        element["criterion"] = serde_json::json!("max_principal_stress");
                    }
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "failure-accepted-without-required",
                &(|v: &mut serde_json::Value| {
                    v["failure"]["elements"][0]["accepted"] = serde_json::json!(true);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "failure-accepted-against-required",
                &(|v: &mut serde_json::Value| {
                    v["failure"]["required_safety_factor"] = serde_json::json!(0.001);
                    let min_sf = v["failure"]["min_safety_factor"].as_f64().unwrap();
                    v["failure"]["all_accepted"] = serde_json::json!(min_sf >= 0.001);
                    for element in v["failure"]["elements"].as_array_mut().unwrap() {
                        element["accepted"] = serde_json::json!(false);
                    }
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            // Required-factor pin: the producer assesses under
            // FailurePolicy::default() (no required factor), so an
            // invented required_safety_factor with fully consistent
            // accepted/all_accepted verdicts still refuses by name
            // (asserted below); genuine None loads (controls above).
            (
                "failure-required-safety-factor-invented",
                &(|v: &mut serde_json::Value| {
                    v["failure"]["required_safety_factor"] = serde_json::json!(0.001);
                    let min_sf = v["failure"]["min_safety_factor"].as_f64().unwrap();
                    v["failure"]["all_accepted"] = serde_json::json!(min_sf >= 0.001);
                    for element in v["failure"]["elements"].as_array_mut().unwrap() {
                        let sf = element["safety_factor"].as_f64().unwrap();
                        element["accepted"] = serde_json::json!(sf >= 0.001);
                    }
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "failure-display-band-invented",
                &(|v: &mut serde_json::Value| {
                    v["failure"]["elements"][0]["display_band"] = serde_json::json!("green");
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "provenance-yield-mismatch",
                &(|v: &mut serde_json::Value| {
                    let yield_pa = v["provenance"]["material"]["yield_strength_pa"]
                        .as_f64()
                        .unwrap();
                    v["provenance"]["material"]["yield_strength_pa"] =
                        serde_json::json!(yield_pa * 2.0);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "provenance-yield-missing",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["material"]["yield_strength_pa"] = serde_json::Value::Null;
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            // Mesh-provenance binding: present, it must describe the
            // embedded scene mesh (validate_against) and carry the
            // analysis provenance's part/body identity; grafted or
            // hand-edited records refuse by field name.
            (
                "mesh-provenance-hash",
                &(|v: &mut serde_json::Value| {
                    v["mesh_provenance"]["mesh_hash"] = serde_json::json!("0".repeat(64));
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "mesh-provenance-node-count",
                &(|v: &mut serde_json::Value| {
                    v["mesh_provenance"]["node_count"] = serde_json::json!(999);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "mesh-provenance-element-count",
                &(|v: &mut serde_json::Value| {
                    v["mesh_provenance"]["element_count"] = serde_json::json!(999);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "mesh-provenance-schema",
                &(|v: &mut serde_json::Value| {
                    v["mesh_provenance"]["schema"] =
                        serde_json::json!("blackbird.mesh_provenance.v99");
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "mesh-provenance-source-part",
                &(|v: &mut serde_json::Value| {
                    v["mesh_provenance"]["source_part_id"] = serde_json::json!("other-part");
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "mesh-provenance-geometry-hash-invented",
                &(|v: &mut serde_json::Value| {
                    v["mesh_provenance"]["geometry_hash"] = serde_json::json!("invented");
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "mesh-provenance-without-provenance",
                &(|v: &mut serde_json::Value| {
                    v.as_object_mut().unwrap().remove("provenance");
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            // Provenance-identity binding (PLAN_55_60 §7.2): fields the
            // sole producer writes as constants or validated invariants
            // (units, mesh sizes/family, fixed/load face lists, complete
            // material properties, SHA-256 hash shapes, no fabricated
            // timestamp, only the mesh-provenance-unavailable warning)
            // must not be editable into a false provenance that still
            // loads as verified.
            (
                "provenance-units-imperial",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["units"] = serde_json::json!("imperial (in, lbf, psi)");
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "provenance-mesh-global-size-negative",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["mesh_global_size_m"] = serde_json::json!(-0.5);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "provenance-mesh-sizes-inverted",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["mesh_min_size_m"] = serde_json::json!(2.0);
                    v["provenance"]["mesh_max_size_m"] = serde_json::json!(1.0);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "provenance-mesh-family-hex8",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["mesh_element_family"] = serde_json::json!("hex8");
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "provenance-fixed-faces-emptied",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["fixed_face_names"] = serde_json::json!([]);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "provenance-load-faces-emptied",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["load_face_names"] = serde_json::json!([]);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "provenance-fixed-face-blank",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["fixed_face_names"] = serde_json::json!(["  "]);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "provenance-material-modulus-removed",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["material"]
                        .as_object_mut()
                        .unwrap()
                        .remove("youngs_modulus_pa");
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "provenance-material-poisson-singular",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["material"]["poisson_ratio"] = serde_json::json!(0.5);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "provenance-material-density-negative",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["material"]["density_kg_m3"] = serde_json::json!(-2810.0);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "provenance-material-ultimate-below-yield",
                &(|v: &mut serde_json::Value| {
                    let yield_pa = v["provenance"]["material"]["yield_strength_pa"]
                        .as_f64()
                        .unwrap();
                    v["provenance"]["material"]["ultimate_strength_pa"] =
                        serde_json::json!(yield_pa / 2.0);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "provenance-document-hash-not-a-hash",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["document_hash"] = serde_json::json!("doc-hash");
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "provenance-setup-hash-not-a-hash",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["engineering_setup_hash"] = serde_json::json!("setup-hash");
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "provenance-part-id-blank",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["part_id"] = serde_json::json!("");
                    v["mesh_provenance"]["source_part_id"] = serde_json::json!("");
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "provenance-recorded-at-invented",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["recorded_at_unix_seconds"] = serde_json::json!(1_700_000_000);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "provenance-warning-invented",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["warnings"] = serde_json::json!(["solver diverged"]);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "mesh-provenance-geometry-revision-invented",
                &(|v: &mut serde_json::Value| {
                    v["mesh_provenance"]["geometry_revision"] =
                        serde_json::json!("invented-geometry-revision");
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "mesh-provenance-mesh-revision-invented",
                &(|v: &mut serde_json::Value| {
                    v["mesh_provenance"]["mesh_revision"] =
                        serde_json::json!("invented-mesh-revision");
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            // Young's-modulus binding: provenance E is covered by no
            // hash, but recovery writes axial_strain exactly as
            // voigt_stress_pa[0] / E for Beam2/Tet4/Hex8 rows (this
            // fixture is Tet4), so a hand-edited E breaks that
            // identity on every such row and must refuse. E <= 0 is
            // refused outright; absent/None E refuses in the
            // material-completeness check (covered below).
            (
                "provenance-youngs-modulus-doubled",
                &(|v: &mut serde_json::Value| {
                    let e_pa = v["provenance"]["material"]["youngs_modulus_pa"]
                        .as_f64()
                        .unwrap();
                    v["provenance"]["material"]["youngs_modulus_pa"] =
                        serde_json::json!(e_pa * 2.0);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "provenance-youngs-modulus-zero",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["material"]["youngs_modulus_pa"] = serde_json::json!(0.0);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "provenance-youngs-modulus-negative",
                &(|v: &mut serde_json::Value| {
                    let e_pa = v["provenance"]["material"]["youngs_modulus_pa"]
                        .as_f64()
                        .unwrap();
                    v["provenance"]["material"]["youngs_modulus_pa"] = serde_json::json!(-e_pa);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            // Provenance producer constants: units/warnings/
            // recorded_at_unix_seconds are covered by no hash; the
            // sole producer records SI units, no timestamp (no
            // clock source), and warnings only in the genuine
            // mesh_provenance_unavailable shape (positive control
            // below), so invented values refuse.
            (
                "provenance-units-imperial",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["units"] = serde_json::json!("imperial (in, lbf, psi)");
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "provenance-warnings-invented",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["warnings"] = serde_json::json!(["mesh converged"]);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "provenance-warnings-invented-without-mesh-provenance",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["warnings"] = serde_json::json!(["mesh converged"]);
                    v.as_object_mut().unwrap().remove("mesh_provenance");
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "provenance-warnings-unavailable-with-mesh-provenance",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["warnings"] =
                        serde_json::json!(["mesh_provenance_unavailable: duplicate element ids"]);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "provenance-warnings-multiple-unavailable",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["warnings"] = serde_json::json!([
                        "mesh_provenance_unavailable: duplicate element ids",
                        "mesh_provenance_unavailable: duplicate element ids"
                    ]);
                    v.as_object_mut().unwrap().remove("mesh_provenance");
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "provenance-recorded-at-invented",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["recorded_at_unix_seconds"] = serde_json::json!(1735689600u64);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            // Provenance material physical ranges: density/poisson/
            // ultimate are covered by no hash and were only
            // finite-checked, so physically impossible values loaded
            // clean. The producer gate enforces density > 0, poisson
            // in (-1, 0.5) exclusive (both boundaries singular), and
            // ultimate > 0; absent poisson/ultimate (None) is legacy
            // and loads (positive control below).
            (
                "density-zero",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["material"]["density_kg_m3"] = serde_json::json!(0.0);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "poisson-at-0.5",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["material"]["poisson_ratio"] = serde_json::json!(0.5);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "poisson-at--1",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["material"]["poisson_ratio"] = serde_json::json!(-1.0);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "ultimate-zero",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["material"]["ultimate_strength_pa"] = serde_json::json!(0.0);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            // Provenance mesh-settings binding: mesh sizes/family are
            // covered by no hash; the producer gate enforces global
            // finite > 0, min/max finite > 0 when recorded, min <= max,
            // and family "tet4" since provenance was introduced.
            // Global outside [min, max] is deliberately not bound
            // (that gate is newer than provenance; positive control
            // below), and absent min/max (None) still loads.
            (
                "provenance-mesh-global-zero",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["mesh_global_size_m"] = serde_json::json!(0.0);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "provenance-mesh-global-negative",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["mesh_global_size_m"] = serde_json::json!(-0.5);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "provenance-mesh-min-negative",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["mesh_min_size_m"] = serde_json::json!(-0.1);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "provenance-mesh-max-zero",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["mesh_max_size_m"] = serde_json::json!(0.0);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "provenance-mesh-min-over-max",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["mesh_min_size_m"] = serde_json::json!(0.9);
                    v["provenance"]["mesh_max_size_m"] = serde_json::json!(0.6);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "provenance-mesh-family-hex8",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["mesh_element_family"] = serde_json::json!("hex8");
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            // Face-bindings binding: the top-level face_bindings block
            // is covered by no hash; the sole producer persists the
            // BTreeMap values of the CAD-face mapping (non-empty,
            // ascending unique kernel_face_id, unique surface_group,
            // node_count == the embedded mesh node set for the group).
            (
                "face-bindings-emptied",
                &(|v: &mut serde_json::Value| {
                    v["face_bindings"] = serde_json::json!([]);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "face-bindings-invented-group",
                &(|v: &mut serde_json::Value| {
                    v["face_bindings"][0]["surface_group"] = serde_json::json!("invented_group");
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "face-bindings-node-count-999",
                &(|v: &mut serde_json::Value| {
                    v["face_bindings"][0]["node_count"] = serde_json::json!(999);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "face-bindings-duplicated",
                &(|v: &mut serde_json::Value| {
                    let first = v["face_bindings"][0].clone();
                    v["face_bindings"].as_array_mut().unwrap().push(first);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "face-bindings-reordered",
                &(|v: &mut serde_json::Value| {
                    v["face_bindings"].as_array_mut().unwrap().reverse();
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            // Confidence/tolerance internal binding: with tolerance
            // provenance present, the recorded errors/confidence/
            // candidates/margin must satisfy the producer's exact
            // arithmetic; fabricated values used to load clean.
            (
                "face-bindings-confidence-fabricated",
                &(|v: &mut serde_json::Value| {
                    let confidence = v["face_bindings"][0]["confidence"].as_f64().unwrap();
                    v["face_bindings"][0]["confidence"] = serde_json::json!(if confidence > 0.5 {
                        confidence - 0.25
                    } else {
                        confidence + 0.25
                    });
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "face-bindings-confidence-out-of-range",
                &(|v: &mut serde_json::Value| {
                    v["face_bindings"][0]["confidence"] = serde_json::json!(-0.1);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "face-bindings-area-error-negative",
                &(|v: &mut serde_json::Value| {
                    v["face_bindings"][0]["area_rel_error"] = serde_json::json!(-0.01);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "face-bindings-centroid-error-negative",
                &(|v: &mut serde_json::Value| {
                    v["face_bindings"][0]["centroid_error_m"] = serde_json::json!(-1.0);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "face-bindings-area-error-over-tolerance",
                &(|v: &mut serde_json::Value| {
                    // Error past its tolerance, confidence adjusted
                    // to the producer formula so only the
                    // errors-within-tolerance check can refuse it.
                    let binding = &mut v["face_bindings"][0];
                    let area_tol = binding["tolerance"]["area_rel_tol"].as_f64().unwrap();
                    let centroid_tol = binding["tolerance"]["centroid_tol_m"].as_f64().unwrap();
                    let centroid_error = binding["centroid_error_m"].as_f64().unwrap();
                    binding["area_rel_error"] = serde_json::json!(area_tol * 2.0);
                    let normalized = 0.5 * 2.0 + 0.5 * (centroid_error / centroid_tol);
                    binding["confidence"] = serde_json::json!((1.0 - normalized).clamp(0.0, 1.0));
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "face-bindings-centroid-error-over-tolerance",
                &(|v: &mut serde_json::Value| {
                    let binding = &mut v["face_bindings"][0];
                    let area_tol = binding["tolerance"]["area_rel_tol"].as_f64().unwrap();
                    let centroid_tol = binding["tolerance"]["centroid_tol_m"].as_f64().unwrap();
                    let area_error = binding["area_rel_error"].as_f64().unwrap();
                    binding["centroid_error_m"] = serde_json::json!(centroid_tol * 2.0);
                    let normalized = 0.5 * (area_error / area_tol) + 0.5 * 2.0;
                    binding["confidence"] = serde_json::json!((1.0 - normalized).clamp(0.0, 1.0));
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "face-bindings-tolerance-negative",
                &(|v: &mut serde_json::Value| {
                    v["face_bindings"][0]["tolerance"]["centroid_tol_m"] = serde_json::json!(-1.0);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "face-bindings-tolerance-area-over-one",
                &(|v: &mut serde_json::Value| {
                    v["face_bindings"][0]["tolerance"]["area_rel_tol"] = serde_json::json!(2.0);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "face-bindings-candidates-zero",
                &(|v: &mut serde_json::Value| {
                    v["face_bindings"][0]["candidates_considered"] = serde_json::json!(0);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "face-bindings-candidates-margin-mismatch",
                &(|v: &mut serde_json::Value| {
                    v["face_bindings"][0]["candidates_considered"] = serde_json::json!(1);
                    v["face_bindings"][0]["score_margin"] = serde_json::json!(1.0);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "face-bindings-margin-below-ambiguity-gap",
                &(|v: &mut serde_json::Value| {
                    let gap = v["face_bindings"][0]["tolerance"]["ambiguity_score_gap"]
                        .as_f64()
                        .unwrap();
                    v["face_bindings"][0]["candidates_considered"] = serde_json::json!(2);
                    v["face_bindings"][0]["score_margin"] = serde_json::json!(gap / 2.0);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            // Score-margin upper bound era binding: candidate scores
            // are area_rel + centroid_dist/centroid_tol_m * 0.01 over
            // candidates already within tolerance, so no score
            // exceeds area_rel_tol + 0.01 and the margin
            // (second-best minus best, best from the recorded
            // errors) cannot either. A margin of 1.0 beside
            // mesh_provenance is invented; the same margin without
            // mesh_provenance still loads (legacy control below), as
            // does the genuine file (loaded above).
            (
                "face-bindings-margin-over-producer-bound-beside-mesh-provenance",
                &(|v: &mut serde_json::Value| {
                    v["face_bindings"][0]["candidates_considered"] = serde_json::json!(2);
                    v["face_bindings"][0]["score_margin"] = serde_json::json!(1.0);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            // Tolerance constants: the producer always records
            // area_rel_tol/ambiguity_score_gap at its DEFAULT_*
            // constants (0.05/0.05), so a widened/narrowed recorded
            // tolerance is a rewrite even when every derived field
            // is recomputed to match. Positive controls: the genuine
            // file (loaded above) and the tolerance-stripped legacy
            // bindings (below) still load.
            (
                "face-bindings-tolerance-area-rel-tol-widened",
                &(|v: &mut serde_json::Value| {
                    for binding in v["face_bindings"].as_array_mut().unwrap() {
                        binding["tolerance"]["area_rel_tol"] = serde_json::json!(0.5);
                        let area_error = binding["area_rel_error"].as_f64().unwrap();
                        let centroid_error = binding["centroid_error_m"].as_f64().unwrap();
                        let centroid_tol =
                            binding["tolerance"]["centroid_tol_m"].as_f64().unwrap();
                        let normalized =
                            0.5 * (area_error / 0.5) + 0.5 * (centroid_error / centroid_tol);
                        binding["confidence"] =
                            serde_json::json!((1.0 - normalized).clamp(0.0, 1.0));
                    }
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "face-bindings-tolerance-ambiguity-gap-narrowed",
                &(|v: &mut serde_json::Value| {
                    for binding in v["face_bindings"].as_array_mut().unwrap() {
                        binding["tolerance"]["ambiguity_score_gap"] = serde_json::json!(0.001);
                    }
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            // Centroid tolerance era binding: centroid_tol_m is
            // mesh-derived, (global_size_m * 0.05).max(1e-5) — here
            // (0.5 * 0.05) = 0.025 — and provenance.mesh_global_size_m
            // copies that same global size, so beside mesh_provenance
            // a widened centroid_tol_m is a rewrite even with
            // confidence recomputed. The same widening without
            // mesh_provenance still loads (legacy control below), as
            // does the genuine file (loaded above).
            (
                "face-bindings-centroid-tol-widened-beside-mesh-provenance",
                &widen_centroid_tol as &dyn Fn(&mut serde_json::Value),
            ),
            // Provenance face names: the producer refuses empty fixed
            // faces and load-free setups, so both recorded lists are
            // non-empty with non-blank entries. Emptying/blanking
            // either used to load clean ("none recorded").
            (
                "provenance-fixed-faces-empty",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["fixed_face_names"] = serde_json::json!([]);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "provenance-fixed-face-blank",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["fixed_face_names"] = serde_json::json!(["  "]);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "provenance-load-faces-empty",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["load_face_names"] = serde_json::json!([]);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "provenance-load-face-blank",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["load_face_names"] = serde_json::json!([""]);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            // Provenance identity: part_id is the '-'-suffix of
            // scene.case_name and the document/body/setup hashes are
            // 64-char lowercase-hex SHA-256 when recorded. A grafted
            // or blanked part, or an invented non-hex hash, used to
            // load clean.
            (
                "provenance-part-id-grafted",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["part_id"] = serde_json::json!("part-9999");
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "provenance-part-id-empty",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["part_id"] = serde_json::json!("");
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "provenance-part-id-blank",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["part_id"] = serde_json::json!("  ");
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "provenance-document-hash-not-hex",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["document_hash"] =
                        serde_json::json!("g".repeat(64));
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "provenance-body-hash-invented",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["body_hash"] =
                        serde_json::json!("invented-body-hash");
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "provenance-setup-hash-not-hex",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["engineering_setup_hash"] =
                        serde_json::json!("setup-hash");
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                // Era-gated tolerance provenance: every producer
                // binding records its tolerance policy, and that
                // predates mesh_provenance, so tolerance stripped
                // beside a mesh_provenance record is a hand edit
                // disabling the confidence/margin identities, not a
                // legacy binding. Tolerance absent without
                // mesh_provenance still loads (positive control
                // below).
                "face-bindings-tolerance-removed-beside-mesh-provenance",
                &(|v: &mut serde_json::Value| {
                    for binding in v["face_bindings"].as_array_mut().unwrap() {
                        binding.as_object_mut().unwrap().remove("tolerance");
                    }
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "face-bindings-margin-negative",
                &(|v: &mut serde_json::Value| {
                    v["face_bindings"][0]["candidates_considered"] = serde_json::json!(2);
                    v["face_bindings"][0]["score_margin"] = serde_json::json!(-1.0);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
        ] {
            let err =
                tampered(name, mutate).expect_err(&format!("tampered {name} must be refused"));
            assert!(
                matches!(err, WorkflowError::InvalidResults { .. }),
                "{name}: {err:?}"
            );
        }
        // The invented required factor refuses naming the field,
        // even with consistent accepted/all_accepted verdicts.
        let err = tampered("failure-required-safety-factor-named", &|v: &mut serde_json::Value| {
            v["failure"]["required_safety_factor"] = serde_json::json!(0.001);
            let min_sf = v["failure"]["min_safety_factor"].as_f64().unwrap();
            v["failure"]["all_accepted"] = serde_json::json!(min_sf >= 0.001);
            for element in v["failure"]["elements"].as_array_mut().unwrap() {
                let sf = element["safety_factor"].as_f64().unwrap();
                element["accepted"] = serde_json::json!(sf >= 0.001);
            }
        })
        .expect_err("invented required_safety_factor must be refused");
        assert!(
            matches!(err, WorkflowError::InvalidResults { .. })
                && format!("{err:?}").contains("required_safety_factor"),
            "{err:?}"
        );
        // Duplicate fixed face names are producer-legal (no
        // uniqueness pin), so they still load. Duplicate load
        // face names from two specs on one face are likewise
        // legal, but duplicating the name without the second
        // spec's point loads records two specs against four
        // loads, so the deficient-count pin refuses it beside
        // mesh_provenance.
        tampered("provenance-fixed-face-names-duplicated", &|v: &mut serde_json::Value| {
            v["provenance"]["fixed_face_names"] =
                serde_json::json!(["FixedSupport_01", "FixedSupport_01"]);
        })
        .expect("duplicate fixed face names must load");
        let err = tampered(
            "provenance-load-face-names-duplicated",
            &|v: &mut serde_json::Value| {
                v["provenance"]["load_face_names"] =
                    serde_json::json!(["LoadFace_01", "LoadFace_01"]);
            },
        )
        .expect_err("duplicated load face name without its loads must refuse");
        assert!(
            matches!(err, WorkflowError::InvalidResults { .. })
                && format!("{err:?}").contains("point_loads")
                && format!("{err:?}").contains("load_face_names")
                && format!("{err:?}").contains("mesh_provenance"),
            "{err:?}"
        );
        // Load-subset-of-fixed era binding: the producer's
        // meaningful-loading gate refuses a load acting entirely on
        // fixed nodes, so beside mesh_provenance load_face_names
        // wholly inside fixed_face_names refuses naming the field
        // and the era record.
        let err = tampered(
            "provenance-load-faces-all-fixed-beside-mesh-provenance",
            &|v: &mut serde_json::Value| {
                v["provenance"]["load_face_names"] = serde_json::json!(["FixedSupport_01"]);
            },
        )
        .expect_err("load faces all fixed beside mesh_provenance must be refused");
        assert!(
            matches!(err, WorkflowError::InvalidResults { .. })
                && format!("{err:?}").contains("load_face_names")
                && format!("{err:?}").contains("mesh_provenance"),
            "{err:?}"
        );
        // Legacy control: the same load subset without
        // mesh_provenance is the pre-era shape and still loads.
        tampered("provenance-load-faces-all-fixed-legacy", &|v| {
            v.as_object_mut().unwrap().remove("mesh_provenance");
            v["provenance"]["load_face_names"] = serde_json::json!(["FixedSupport_01"]);
        })
        .expect("load faces all fixed without mesh_provenance must load");
        // Partial overlap itself is producer-legal beside
        // mesh_provenance (the subset pin above admits it; the
        // genuine-shape control lives with the load-groups
        // contained segment in the in-process fixture), but this
        // tamper only renames a load face without the fixed
        // group's point loads, so the load-groups contained pin
        // refuses it: 2 distinct load names, 1 contained group.
        let err = tampered(
            "provenance-load-faces-partial-overlap",
            &|v: &mut serde_json::Value| {
                v["provenance"]["load_face_names"] =
                    serde_json::json!(["FixedSupport_01", "LoadFace_01"]);
            },
        )
        .expect_err("renamed partial-overlap load faces must refuse");
        assert!(
            matches!(err, WorkflowError::InvalidResults { .. })
                && format!("{err:?}").contains("load_face_names")
                && format!("{err:?}").contains("contained")
                && format!("{err:?}").contains("mesh_provenance"),
            "{err:?}"
        );
        // Legacy control for the era-gated tolerance pin: tolerance
        // absent without mesh_provenance is the pre-era binding shape
        // and still loads on the unconditional quality checks.
        tampered("face-bindings-tolerance-removed-legacy", &|v: &mut serde_json::Value| {
            v.as_object_mut().unwrap().remove("mesh_provenance");
            for binding in v["face_bindings"].as_array_mut().unwrap() {
                binding.as_object_mut().unwrap().remove("tolerance");
            }
        })
        .expect("tolerance-absent legacy face bindings must load");
        // The widened centroid_tol_m refuses naming the field and the
        // era record it is pinned beside.
        let err = tampered(
            "face-bindings-centroid-tol-widened-named",
            &widen_centroid_tol,
        )
        .expect_err("widened centroid_tol_m beside mesh_provenance must be refused");
        assert!(
            matches!(err, WorkflowError::InvalidResults { .. })
                && format!("{err:?}").contains("centroid_tol_m")
                && format!("{err:?}").contains("mesh_provenance"),
            "{err:?}"
        );
        // Legacy control for the centroid era pin: the same widening
        // without mesh_provenance is the pre-era shape and still
        // loads — no era record, no pin.
        tampered("face-bindings-centroid-tol-widened-legacy", &|v| {
            v.as_object_mut().unwrap().remove("mesh_provenance");
            widen_centroid_tol(v);
        })
        .expect("widened centroid_tol_m without mesh_provenance must load");
        // The over-bound score_margin refuses naming the field and
        // the era record it is pinned beside.
        let err = tampered(
            "face-bindings-margin-over-producer-bound-named",
            &|v: &mut serde_json::Value| {
                v["face_bindings"][0]["candidates_considered"] = serde_json::json!(2);
                v["face_bindings"][0]["score_margin"] = serde_json::json!(1.0);
            },
        )
        .expect_err("over-bound score_margin beside mesh_provenance must be refused");
        assert!(
            matches!(err, WorkflowError::InvalidResults { .. })
                && format!("{err:?}").contains("score_margin")
                && format!("{err:?}").contains("mesh_provenance"),
            "{err:?}"
        );
        // Legacy control for the score-margin era pin: the same
        // over-bound margin without mesh_provenance is the pre-era
        // shape and still loads — no era record, no pin.
        tampered("face-bindings-margin-over-producer-bound-legacy", &|v| {
            v.as_object_mut().unwrap().remove("mesh_provenance");
            v["face_bindings"][0]["candidates_considered"] = serde_json::json!(2);
            v["face_bindings"][0]["score_margin"] = serde_json::json!(1.0);
        })
        .expect("over-bound score_margin without mesh_provenance must load");
        // Candidates-considered era binding: the producer only
        // counts surface groups already within tolerance, so beside
        // mesh_provenance a count past the embedded mesh's node_sets
        // groups (six in this fixture) refuses naming the field and
        // the era record. score_margin 0.05 sits at the ambiguity
        // gap and inside the producer bound above, so only the
        // candidates pin can refuse this tamper.
        let err = tampered(
            "face-bindings-candidates-over-node-sets-named",
            &|v: &mut serde_json::Value| {
                v["face_bindings"][0]["candidates_considered"] = serde_json::json!(999);
                v["face_bindings"][0]["score_margin"] = serde_json::json!(0.05);
            },
        )
        .expect_err("candidates_considered past node_sets beside mesh_provenance must be refused");
        assert!(
            matches!(err, WorkflowError::InvalidResults { .. })
                && format!("{err:?}").contains("candidates_considered")
                && format!("{err:?}").contains("mesh_provenance"),
            "{err:?}"
        );
        // Legacy control: the same invented count without
        // mesh_provenance is the pre-era shape and still loads.
        tampered("face-bindings-candidates-over-node-sets-legacy", &|v| {
            v.as_object_mut().unwrap().remove("mesh_provenance");
            v["face_bindings"][0]["candidates_considered"] = serde_json::json!(999);
            v["face_bindings"][0]["score_margin"] = serde_json::json!(0.05);
        })
        .expect("candidates_considered past node_sets without mesh_provenance must load");
        // Boundary control: exactly the fixture's six node_sets
        // groups is producer-legal beside mesh_provenance.
        tampered(
            "face-bindings-candidates-at-node-sets-boundary",
            &|v: &mut serde_json::Value| {
                v["face_bindings"][0]["candidates_considered"] = serde_json::json!(6);
                v["face_bindings"][0]["score_margin"] = serde_json::json!(0.05);
            },
        )
        .expect("candidates_considered at the node_sets count must load");
        // CAD-face era binding: the sole producer never records a
        // CAD-face association in mesh provenance (it passes an empty
        // cad_face_by_physical_group; the real face bindings persist
        // separately in face_bindings), so beside mesh_provenance a
        // Known cad_face is invented even when fully self-consistent.
        // The fixture mesh is untagged, so tag one element "volume",
        // rebuild mesh_provenance from that mesh, and re-sync the
        // receipt/provenance scene hash, input hash and run_id, so
        // only the cad_face pin can refuse the invented association.
        let tagged_results = |cad_face_by_physical_group: BTreeMap<String, usize>| {
            let mut tagged = saved.clone();
            tagged.scene.mesh.elements[0].physical_tag = Some("volume".to_string());
            tagged.mesh_provenance = Some(
                MeshProvenance::from_mesh(
                    &tagged.scene.mesh,
                    &MeshProvenanceInputs {
                        source_part_id: Some("part-0001".to_string()),
                        cad_face_by_physical_group,
                        ..Default::default()
                    },
                )
                .unwrap(),
            );
            let scene_hash = tagged.scene.canonical_hash().unwrap();
            tagged.run.receipt.scene_hash = scene_hash.clone();
            let input_hash = sha256_hex(
                format!("{}{}", scene_hash, tagged.run.receipt.material_hash).as_bytes(),
            );
            tagged.run.receipt.run_id = format!("struct-{}", &input_hash[..12]);
            tagged.run.receipt.input_hash = input_hash;
            let provenance = tagged.provenance.as_mut().unwrap();
            provenance.solver_scene_hash = scene_hash;
            provenance.run_id = tagged.run.receipt.run_id.clone();
            tagged
        };
        // Positive control: the tagged mesh with the producer's
        // Unavailable association loads.
        let control = tagged_results(BTreeMap::new());
        assert_eq!(control.mesh_provenance.as_ref().unwrap().physical_groups.len(), 1);
        let control_path = out_dir.join("cad-face-unavailable-results.json");
        control.save(&control_path).unwrap();
        WorkflowResults::load(&control_path)
            .expect("tagged mesh with unavailable cad_face must load");
        // Invented association: {"status":"known","kernel_face_id":999}
        // on the "volume" group refuses naming cad_face and the group.
        let invented = tagged_results(BTreeMap::from([("volume".to_string(), 999usize)]));
        let invented_path = out_dir.join("cad-face-known-results.json");
        invented.save(&invented_path).unwrap();
        let err = WorkflowResults::load(&invented_path)
            .expect_err("invented cad_face beside mesh_provenance must be refused");
        assert!(
            matches!(err, WorkflowError::InvalidResults { .. })
                && format!("{err:?}").contains("cad_face")
                && format!("{err:?}").contains("volume")
                && format!("{err:?}").contains("999"),
            "{err:?}"
        );
        // Physical-group order era binding: the producer builds
        // physical_groups from a BTreeMap, so names are strictly
        // ascending and unique (documented "sorted by name"), but
        // validate_against collapses the record to a BTreeMap, so a
        // duplicated or out-of-order group row loaded clean beside
        // mesh_provenance. Refuse a non-ascending adjacent pair by
        // name; without mesh_provenance there is no record to pin.
        let mut duplicated = control.clone();
        let duplicate_group = duplicated
            .mesh_provenance
            .as_ref()
            .unwrap()
            .physical_groups[0]
            .clone();
        duplicated
            .mesh_provenance
            .as_mut()
            .unwrap()
            .physical_groups
            .push(duplicate_group);
        let duplicated_path = out_dir.join("physical-groups-duplicated-results.json");
        duplicated.save(&duplicated_path).unwrap();
        let err = WorkflowResults::load(&duplicated_path)
            .expect_err("duplicated physical group beside mesh_provenance must be refused");
        assert!(
            matches!(err, WorkflowError::InvalidResults { .. })
                && format!("{err:?}").contains("physical_groups")
                && format!("{err:?}").contains("volume"),
            "{err:?}"
        );
        // Legacy control: the same file without mesh_provenance is
        // the pre-era shape and still loads — no era record, no pin.
        let mut duplicated_legacy = duplicated.clone();
        duplicated_legacy.mesh_provenance = None;
        let duplicated_legacy_path =
            out_dir.join("physical-groups-duplicated-legacy-results.json");
        duplicated_legacy.save(&duplicated_legacy_path).unwrap();
        WorkflowResults::load(&duplicated_legacy_path)
            .expect("results without mesh_provenance must load");
        // Reversed order: tag a second element "aaa" so the producer
        // emits ["aaa", "volume"], then reverse the recorded rows.
        let mut two_group = saved.clone();
        two_group.scene.mesh.elements[0].physical_tag = Some("volume".to_string());
        two_group.scene.mesh.elements[1].physical_tag = Some("aaa".to_string());
        two_group.mesh_provenance = Some(
            MeshProvenance::from_mesh(
                &two_group.scene.mesh,
                &MeshProvenanceInputs {
                    source_part_id: Some("part-0001".to_string()),
                    ..Default::default()
                },
            )
            .unwrap(),
        );
        let scene_hash = two_group.scene.canonical_hash().unwrap();
        two_group.run.receipt.scene_hash = scene_hash.clone();
        let input_hash = sha256_hex(
            format!("{}{}", scene_hash, two_group.run.receipt.material_hash).as_bytes(),
        );
        two_group.run.receipt.run_id = format!("struct-{}", &input_hash[..12]);
        two_group.run.receipt.input_hash = input_hash;
        let provenance = two_group.provenance.as_mut().unwrap();
        provenance.solver_scene_hash = scene_hash;
        provenance.run_id = two_group.run.receipt.run_id.clone();
        let group_names: Vec<&str> = two_group
            .mesh_provenance
            .as_ref()
            .unwrap()
            .physical_groups
            .iter()
            .map(|group| group.name.as_str())
            .collect();
        assert_eq!(group_names, ["aaa", "volume"]);
        // Positive control: producer order loads.
        let two_group_path = out_dir.join("physical-groups-ordered-results.json");
        two_group.save(&two_group_path).unwrap();
        WorkflowResults::load(&two_group_path)
            .expect("producer-ordered physical groups must load");
        two_group
            .mesh_provenance
            .as_mut()
            .unwrap()
            .physical_groups
            .reverse();
        let reversed_path = out_dir.join("physical-groups-reversed-results.json");
        two_group.save(&reversed_path).unwrap();
        let err = WorkflowResults::load(&reversed_path)
            .expect_err("reversed physical groups beside mesh_provenance must be refused");
        assert!(
            matches!(err, WorkflowError::InvalidResults { .. })
                && format!("{err:?}").contains("physical_groups")
                && format!("{err:?}").contains("aaa")
                && format!("{err:?}").contains("volume"),
            "{err:?}"
        );
        // Receipt material_hash shape pin: the producer writes
        // material_hash as sha256_hex of the material record
        // (64-char lowercase hex), but validate_consistency only
        // recomputed input_hash/run_id FROM material_hash, so an
        // invented material_hash with input_hash/run_id recomputed
        // to match loaded clean beside mesh_provenance. Pin the
        // shape inside the non-empty input_hash branch.
        let err = tampered(
            "receipt-material-hash-invented",
            &|v: &mut serde_json::Value| {
                let scene_hash = v["run"]["receipt"]["scene_hash"]
                    .as_str()
                    .unwrap()
                    .to_string();
                let invented = "invented-material";
                let input_hash = sha256_hex(format!("{scene_hash}{invented}").as_bytes());
                v["run"]["receipt"]["material_hash"] = serde_json::json!(invented);
                v["run"]["receipt"]["input_hash"] = serde_json::json!(input_hash);
                let run_id = format!("struct-{}", &input_hash[..12]);
                v["run"]["receipt"]["run_id"] = serde_json::json!(run_id);
                v["provenance"]["run_id"] = serde_json::json!(run_id);
            },
        )
        .expect_err("invented material_hash beside mesh_provenance must be refused");
        assert!(
            matches!(err, WorkflowError::InvalidResults { .. })
                && format!("{err:?}").contains("material_hash"),
            "{err:?}"
        );
        // Controls: the genuine file loads, and the legacy shape
        // (equilibrium/provenance/mesh_provenance stripped, receipt
        // binding trio empty) still loads — the shape pin only runs
        // inside the non-empty input_hash branch.
        tampered(
            "receipt-material-hash-genuine",
            &|_v: &mut serde_json::Value| {},
        )
        .expect("genuine results with producer material_hash must load");
        tampered(
            "receipt-material-hash-legacy-stripped",
            &|v: &mut serde_json::Value| {
                let object = v.as_object_mut().unwrap();
                object.remove("equilibrium");
                object.remove("provenance");
                object.remove("mesh_provenance");
                for field in ["material_name", "material_hash", "input_hash"] {
                    v["run"]["receipt"][field] = serde_json::json!("");
                }
            },
        )
        .expect("legacy-stripped results with empty binding must load");
        // Provenance identity positive controls: the genuine file
        // (loaded above, body_hash absent) and a null
        // engineering_setup_hash still load.
        tampered("provenance-setup-hash-null", &|v: &mut serde_json::Value| {
            v["provenance"]["engineering_setup_hash"] = serde_json::Value::Null;
            v["provenance"]["body_hash"] = serde_json::Value::Null;
        })
        .expect("null provenance body/setup hashes must load");
        // Equilibrium/provenance pairing: both blocks arrived
        // together (E2) and the producer writes both Some, so
        // stripping provenance (and mesh_provenance) while keeping
        // the passing equilibrium refuses by name; genuine legacy
        // lacks equilibrium too (both-removed controls above and
        // below still load, as does the both-present genuine file).
        let err = tampered("provenance-removed", &|v: &mut serde_json::Value| {
            v.as_object_mut().unwrap().remove("provenance");
            v.as_object_mut().unwrap().remove("mesh_provenance");
        })
        .expect_err("equilibrium without provenance must be refused");
        assert!(
            matches!(err, WorkflowError::InvalidResults { .. })
                && format!("{err:?}").contains("equilibrium/provenance pairing"),
            "{err:?}"
        );
        // Scene shape: the sole producer persists exactly one scene
        // shape (seed 0, bar_area_m2 1.0e-4, no section overrides, no
        // dirichlet_bcs/beam_loads/face_pressures, no
        // aero_field/gravity/centrifugal; loads only as point_loads).
        // Each single-field mutation below — internally consistent
        // where a cross-check exists (receipt.seed follows scene.seed)
        // — must refuse naming the scene shape, not merely fail a
        // downstream hash. JSON shapes verified against the serde
        // structs in recover.rs/assemble.rs (DirichletBc,
        // DistributedBeamLoad, FacePressureLoad, AeroPressureField,
        // CentrifugalLoad, SectionConfig).
        for (name, mutate) in [
            (
                "scene-shape-seed",
                &(|v: &mut serde_json::Value| {
                    v["scene"]["seed"] = serde_json::json!(7);
                    v["run"]["receipt"]["seed"] = serde_json::json!(7);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "scene-shape-bar-area",
                &(|v: &mut serde_json::Value| {
                    v["scene"]["bar_area_m2"] = serde_json::json!(2.0e-4);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "scene-shape-sections",
                &(|v: &mut serde_json::Value| {
                    v["scene"]["sections"]["shell_thickness_m"] = serde_json::json!(0.01);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "scene-shape-dirichlet-bcs",
                &(|v: &mut serde_json::Value| {
                    v["scene"]["dirichlet_bcs"] =
                        serde_json::json!([{"node": 0, "dof": 0, "value": 0.0}]);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "scene-shape-beam-loads",
                &(|v: &mut serde_json::Value| {
                    v["scene"]["beam_loads"] =
                        serde_json::json!([{"element_id": 0, "force_per_m": [0.0, 0.0, -1.0]}]);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "scene-shape-face-pressures",
                &(|v: &mut serde_json::Value| {
                    v["scene"]["face_pressures"] =
                        serde_json::json!([{"element_id": 0, "pressure_pa": 100.0}]);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "scene-shape-aero-field",
                &(|v: &mut serde_json::Value| {
                    v["scene"]["aero_field"] = serde_json::json!({"points": []});
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "scene-shape-gravity",
                &(|v: &mut serde_json::Value| {
                    v["scene"]["gravity_mps2"] = serde_json::json!([0.0, 0.0, -9.81]);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "scene-shape-centrifugal",
                &(|v: &mut serde_json::Value| {
                    v["scene"]["centrifugal"] = serde_json::json!({
                        "omega_rad_s": [0.0, 0.0, 1.0],
                        "origin_m": [0.0, 0.0, 0.0]
                    });
                }) as &dyn Fn(&mut serde_json::Value),
            ),
        ] {
            let err =
                tampered(name, mutate).expect_err(&format!("tampered {name} must be refused"));
            assert!(
                matches!(err, WorkflowError::InvalidResults { .. })
                    && format!("{err:?}").contains("scene shape"),
                "{name}: {err:?}"
            );
        }
        // Legacy control: stripping all nine scene keys still loads —
        // the serde defaults equal the producer shape (seed 0,
        // bar_area_m2 1.0e-4 via default_bar_area, sections default
        // all-None, empty vecs, None options).
        tampered(
            "scene-shape-legacy-absent-keys",
            &|v: &mut serde_json::Value| {
                let scene = v["scene"].as_object_mut().unwrap();
                for key in [
                    "seed",
                    "bar_area_m2",
                    "sections",
                    "dirichlet_bcs",
                    "beam_loads",
                    "face_pressures",
                    "aero_field",
                    "gravity_mps2",
                    "centrifugal",
                ] {
                    scene.remove(key);
                }
            },
        )
        .expect("legacy results without the nine scene keys must load");
        // Genuine MeshProvenance-failure shape: exactly one
        // mesh_provenance_unavailable warning, record absent. The
        // empty-warnings genuine file above is the other shape.
        tampered(
            "provenance-warnings-mesh-provenance-unavailable",
            &|v: &mut serde_json::Value| {
                v["provenance"]["warnings"] =
                    serde_json::json!(["mesh_provenance_unavailable: duplicate element ids"]);
                v.as_object_mut().unwrap().remove("mesh_provenance");
            },
        )
        .expect("genuine mesh_provenance_unavailable results must load");
        // Provenance without its top-level equilibrium duplicate is
        // divergent by construction and refused.
        let err = tampered("missing-duplicate", &|v: &mut serde_json::Value| {
            v.as_object_mut().unwrap().remove("equilibrium");
        })
        .expect_err("provenance without equilibrium duplicate must be refused");
        assert!(matches!(err, WorkflowError::InvalidResults { .. }));

        // Genuine legacy receipt (pre-material-binding: empty
        // material_name/material_hash/input_hash, no eq/provenance)
        // still loads; truncating its displacements still refuses.
        let mut legacy = base.clone();
        legacy.as_object_mut().unwrap().remove("equilibrium");
        legacy.as_object_mut().unwrap().remove("provenance");
        legacy.as_object_mut().unwrap().remove("mesh_provenance");
        for field in ["material_name", "material_hash", "input_hash"] {
            legacy["run"]["receipt"][field] = serde_json::json!("");
        }
        let legacy_path = out_dir.join("legacy-results.json");
        std::fs::write(&legacy_path, serde_json::to_string_pretty(&legacy).unwrap()).unwrap();
        WorkflowResults::load(&legacy_path).expect("genuine legacy results must load");
        // Legacy safety-factor tamper: inflating or nulling
        // min_safety_factor_yield on the legacy-stripped file must
        // refuse by name (the genuine legacy file above loads).
        for (tag, value) in [
            (
                "legacy-safety-factor-inflated",
                serde_json::json!(
                    legacy["run"]["results"]["min_safety_factor_yield"]
                        .as_f64()
                        .expect("fixture records a safety factor")
                        * 10.0
                ),
            ),
            ("legacy-safety-factor-nulled", serde_json::Value::Null),
        ] {
            let mut tampered_legacy = legacy.clone();
            tampered_legacy["run"]["results"]["min_safety_factor_yield"] = value;
            let path = out_dir.join(format!("{tag}-results.json"));
            std::fs::write(&path, serde_json::to_string_pretty(&tampered_legacy).unwrap())
                .unwrap();
            let err = WorkflowResults::load(&path)
                .expect_err("tampered legacy safety factor must be refused");
            assert!(matches!(err, WorkflowError::InvalidResults { .. }));
            assert!(
                format!("{err:?}").contains("min_safety_factor_yield"),
                "{tag}: {err:?}"
            );
        }
        // Legacy fixed-preset tamper: dropping the preset, moving a
        // fixed node onto the max-displacement (free) node, emptying,
        // duplicating or pointing it outside the mesh must all refuse
        // by name (the genuine legacy file above loads).
        let genuine_fixed = legacy["scene"]["constraint_presets"][0]["nodes"]
            .as_array()
            .expect("fixture records fixed nodes")
            .clone();
        assert!(!genuine_fixed.is_empty());
        let max_disp_node = legacy["run"]["results"]["nodal_displacements_m"]
            .as_array()
            .expect("fixture records displacements")
            .iter()
            .enumerate()
            .max_by(|(_, a), (_, b)| {
                let mag = |v: &serde_json::Value| {
                    v.as_array()
                        .unwrap()
                        .iter()
                        .map(|c| c.as_f64().unwrap().powi(2))
                        .sum::<f64>()
                };
                mag(a).total_cmp(&mag(b))
            })
            .map(|(index, _)| index)
            .expect("fixture has displacement rows");
        assert!(
            !genuine_fixed.contains(&serde_json::json!(max_disp_node)),
            "max-displacement node must be free in the genuine fixture"
        );
        let mut replaced_fixed = genuine_fixed.clone();
        replaced_fixed[0] = serde_json::json!(max_disp_node);
        let mut duplicated_fixed = genuine_fixed.clone();
        duplicated_fixed.push(genuine_fixed[0].clone());
        let node_count = legacy["scene"]["mesh"]["nodes"]
            .as_array()
            .expect("fixture records mesh nodes")
            .len();
        let mut out_of_range_fixed = genuine_fixed.clone();
        out_of_range_fixed[0] = serde_json::json!(node_count);
        for (tag, presets) in [
            ("legacy-fixed-preset-dropped", serde_json::json!([])),
            (
                "legacy-fixed-preset-moved",
                serde_json::json!([{"kind": "fixed", "nodes": replaced_fixed}]),
            ),
            (
                "legacy-fixed-preset-empty",
                serde_json::json!([{"kind": "fixed", "nodes": []}]),
            ),
            (
                "legacy-fixed-preset-duplicated",
                serde_json::json!([{"kind": "fixed", "nodes": duplicated_fixed}]),
            ),
            (
                "legacy-fixed-preset-out-of-range",
                serde_json::json!([{"kind": "fixed", "nodes": out_of_range_fixed}]),
            ),
        ] {
            let mut tampered_legacy = legacy.clone();
            tampered_legacy["scene"]["constraint_presets"] = presets;
            let path = out_dir.join(format!("{tag}-results.json"));
            std::fs::write(
                &path,
                serde_json::to_string_pretty(&tampered_legacy).unwrap(),
            )
            .unwrap();
            let err = WorkflowResults::load(&path)
                .expect_err("tampered legacy fixed preset must be refused");
            assert!(matches!(err, WorkflowError::InvalidResults { .. }));
            assert!(
                format!("{err:?}").contains("constraint_presets"),
                "{tag}: {err:?}"
            );
        }
        // Legacy point-load binding: with provenance absent, the
        // embedded scene's point_loads were bound to nothing (the
        // count check lives in the provenance branch), so a legacy
        // file could scale, empty or move the loads — or invent a
        // moment — and still present the stored results as that load
        // case. The producer's loads are the sole load source (scene
        // shape pin above), non-empty, in-mesh, finite, moment-free,
        // and sum (per-node in list order, then node-ascending, as
        // assembly/recovery accumulate) exactly to
        // applied_load_sum_n. Each mutation below must refuse naming
        // point_loads/applied_load_sum_n; the genuine legacy file
        // above loads.
        let genuine_loads = legacy["scene"]["point_loads"]
            .as_array()
            .expect("fixture records point loads")
            .clone();
        assert!(!genuine_loads.is_empty());
        assert!(
            genuine_loads[0]["force"][1].as_f64().unwrap() != 0.0,
            "fixture load must carry a y force to double: {genuine_loads:?}"
        );
        let legacy_point_loads = |tag: &str, mutate: &dyn Fn(&mut serde_json::Value)| {
            let mut tampered_legacy = legacy.clone();
            mutate(&mut tampered_legacy);
            let path = out_dir.join(format!("{tag}-results.json"));
            std::fs::write(
                &path,
                serde_json::to_string_pretty(&tampered_legacy).unwrap(),
            )
            .unwrap();
            WorkflowResults::load(&path)
        };
        for (tag, mutate) in [
            (
                "legacy-point-load-scaled",
                &(|v: &mut serde_json::Value| {
                    let force_y = v["scene"]["point_loads"][0]["force"][1].as_f64().unwrap();
                    v["scene"]["point_loads"][0]["force"][1] = serde_json::json!(force_y * 2.0);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "legacy-point-loads-emptied",
                &(|v: &mut serde_json::Value| {
                    v["scene"]["point_loads"] = serde_json::json!([]);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "legacy-point-load-out-of-mesh",
                &(|v: &mut serde_json::Value| {
                    v["scene"]["point_loads"][0]["node"] = serde_json::json!(node_count);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "legacy-point-load-moment-invented",
                &(|v: &mut serde_json::Value| {
                    v["scene"]["point_loads"][0]["moment"] = serde_json::json!([0.0, 0.0, 1.0]);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                // Shifting applied and reaction oppositely keeps the
                // stored equilibrium balanced, so only binding the
                // sums to point_loads catches it.
                "legacy-applied-reaction-shifted",
                &(|v: &mut serde_json::Value| {
                    let applied = v["run"]["results"]["applied_load_sum_n"][1]
                        .as_f64()
                        .unwrap();
                    let reaction = v["run"]["results"]["reaction_sum_n"][1].as_f64().unwrap();
                    v["run"]["results"]["applied_load_sum_n"][1] =
                        serde_json::json!(applied + 10.0);
                    v["run"]["results"]["reaction_sum_n"][1] = serde_json::json!(reaction - 10.0);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
        ] {
            let err = legacy_point_loads(tag, mutate)
                .expect_err(&format!("tampered {tag} must be refused"));
            assert!(matches!(err, WorkflowError::InvalidResults { .. }));
            for name in ["point_loads", "applied_load_sum_n"] {
                assert!(
                    format!("{err:?}").contains(name),
                    "{tag} reason names {name}: {err:?}"
                );
            }
        }
        // Controls: pre-M0 files carry no moment key (serde default
        // [0.0; 3], the producer value), and splitting one load into
        // two half-force entries on the same node is the identical
        // load case (per-node aggregate unchanged) — both load.
        legacy_point_loads("legacy-point-loads-no-moment-keys", &|v| {
            for load in v["scene"]["point_loads"].as_array_mut().unwrap() {
                load.as_object_mut().unwrap().remove("moment");
            }
        })
        .expect("legacy point loads without moment keys must load");
        legacy_point_loads("legacy-point-load-split-in-half", &|v| {
            let loads = v["scene"]["point_loads"].as_array_mut().unwrap();
            let half: Vec<f64> = loads[0]["force"]
                .as_array()
                .unwrap()
                .iter()
                .map(|c| c.as_f64().unwrap() / 2.0)
                .collect();
            loads[0]["force"] = serde_json::json!(half);
            let mut twin = loads[0].clone();
            twin["force"] = serde_json::json!(half);
            loads.insert(1, twin);
        })
        .expect("split half-force point loads on one node must load");
        // Moment-sum binding, equilibrium-present files only: the
        // point loads bind to applied_load_sum_n above, but the
        // stored applied_load_moment_sum_nm was bound to nothing
        // once the receipt binding is emptied — zeroing both moment
        // sums in results and equilibrium (derived fields
        // recomputed, provenance copy following) kept every stored
        // block internally consistent and loaded clean, presenting
        // a moment-free load case the point loads contradict.
        // Recovery derives the moment sum as sum over nodes
        // ascending of node_position x per-node force aggregate
        // (point-load moments are pinned [0.0; 3] above), so an
        // equilibrium-present file must re-derive exactly.
        // Equilibrium-absent legacy files keep the old rule: their
        // moment sum may predate the field and stays unbound.
        assert_ne!(
            report.run.results.applied_load_moment_sum_nm, [0.0; 3],
            "fixture moment sum must be non-zero to zero it"
        );
        let zeroed_equilibrium = serde_json::to_value(EquilibriumReport::new(
            report.equilibrium.applied_force_n,
            report.equilibrium.reaction_force_n,
            [0.0; 3],
            [0.0; 3],
        ))
        .unwrap();
        let err = tampered("moment-sum-zeroed", &|v: &mut serde_json::Value| {
            // mesh_provenance stripped with the emptied binding so
            // this case reaches the moment-sum pin, not the
            // mesh-provenance receipt-binding pin below.
            v.as_object_mut().unwrap().remove("mesh_provenance");
            for field in ["material_name", "material_hash", "input_hash"] {
                v["run"]["receipt"][field] = serde_json::json!("");
            }
            v["run"]["results"]["applied_load_moment_sum_nm"] = serde_json::json!([0.0, 0.0, 0.0]);
            v["run"]["results"]["reaction_moment_sum_nm"] = serde_json::json!([0.0, 0.0, 0.0]);
            v["equilibrium"] = zeroed_equilibrium.clone();
            v["provenance"]["equilibrium"] = zeroed_equilibrium.clone();
        })
        .expect_err("zeroed moment sums with equilibrium present must be refused");
        assert!(matches!(err, WorkflowError::InvalidResults { .. }));
        for name in ["point_loads", "applied_load_moment_sum_nm"] {
            assert!(
                format!("{err:?}").contains(name),
                "moment-sum reason names {name}: {err:?}"
            );
        }
        // Controls: the genuine current-era file loads; stripping
        // equilibrium/provenance/mesh_provenance with the moment
        // sums zeroed is the legacy shape and still loads; and
        // splitting one load into two half-force entries on the
        // same node (provenance count following, receipt binding
        // emptied for the edited scene) keeps the per-node
        // aggregate, so the re-derived moment sum is unchanged
        // and it still loads.
        tampered("moment-sum-genuine", &|_v: &mut serde_json::Value| {})
            .expect("genuine current-era results must load");
        tampered("moment-sum-zeroed-legacy", &|v: &mut serde_json::Value| {
            let object = v.as_object_mut().unwrap();
            object.remove("equilibrium");
            object.remove("provenance");
            object.remove("mesh_provenance");
            for field in ["material_name", "material_hash", "input_hash"] {
                v["run"]["receipt"][field] = serde_json::json!("");
            }
            v["run"]["results"]["applied_load_moment_sum_nm"] = serde_json::json!([0.0, 0.0, 0.0]);
            v["run"]["results"]["reaction_moment_sum_nm"] = serde_json::json!([0.0, 0.0, 0.0]);
        })
        .expect("equilibrium-absent legacy results with zeroed moment sums must load");
        tampered("moment-sum-split-load", &|v: &mut serde_json::Value| {
            // mesh_provenance stripped with the emptied binding
            // (see moment-sum-zeroed above).
            v.as_object_mut().unwrap().remove("mesh_provenance");
            for field in ["material_name", "material_hash", "input_hash"] {
                v["run"]["receipt"][field] = serde_json::json!("");
            }
            let loads = v["scene"]["point_loads"].as_array_mut().unwrap();
            let half: Vec<f64> = loads[0]["force"]
                .as_array()
                .unwrap()
                .iter()
                .map(|c| c.as_f64().unwrap() / 2.0)
                .collect();
            loads[0]["force"] = serde_json::json!(half);
            let mut twin = loads[0].clone();
            twin["force"] = serde_json::json!(half);
            loads.insert(1, twin);
            let count = v["provenance"]["point_load_count"].as_u64().unwrap();
            v["provenance"]["point_load_count"] = serde_json::json!(count + 1);
        })
        .expect("split half-force point loads must keep the moment sum and load");
        // Scene-analysis pin, era-marked files only: receipt.solver
        // is derived from scene.analysis and provenance.solver is
        // cross-checked against the receipt, so flipping all three
        // to truss_linear_static with the receipt binding emptied
        // kept every stored block internally consistent and loaded
        // clean, presenting the Tet4 linear-static solve as a truss
        // solve. The sole producer hard-codes LinearStatic, so an
        // era-marked file (equilibrium or provenance present, or a
        // non-empty receipt input_hash) must state linear_static.
        // Marker-absent legacy files keep the old rule: pre-field
        // files default scene.analysis to TrussLinearStatic and
        // still load.
        let err = tampered("scene-analysis-truss", &|v: &mut serde_json::Value| {
            // mesh_provenance stripped with the emptied binding so
            // this case reaches the scene-analysis pin, not the
            // mesh-provenance receipt-binding pin below.
            v.as_object_mut().unwrap().remove("mesh_provenance");
            for field in ["material_name", "material_hash", "input_hash"] {
                v["run"]["receipt"][field] = serde_json::json!("");
            }
            v["scene"]["analysis"] = serde_json::json!("truss_linear_static");
            v["run"]["receipt"]["solver"] = serde_json::json!("truss_linear_static");
            v["provenance"]["solver"] = serde_json::json!("truss_linear_static");
        })
        .expect_err("era-marked truss analysis must be refused");
        assert!(matches!(err, WorkflowError::InvalidResults { .. }));
        for name in ["analysis", "linear_static"] {
            assert!(
                format!("{err:?}").contains(name),
                "scene-analysis reason names {name}: {err:?}"
            );
        }
        // Controls: the genuine current-era file loads (asserted
        // above); stripping equilibrium/provenance/mesh_provenance
        // with the receipt binding emptied and the scene.analysis
        // key removed (serde default TrussLinearStatic) plus a
        // truss receipt solver is the legacy shape and still loads,
        // as does stating truss_linear_static explicitly in that
        // marker-absent shape.
        tampered(
            "scene-analysis-legacy-default",
            &|v: &mut serde_json::Value| {
                let object = v.as_object_mut().unwrap();
                object.remove("equilibrium");
                object.remove("provenance");
                object.remove("mesh_provenance");
                for field in ["material_name", "material_hash", "input_hash"] {
                    v["run"]["receipt"][field] = serde_json::json!("");
                }
                v["scene"].as_object_mut().unwrap().remove("analysis");
                v["run"]["receipt"]["solver"] = serde_json::json!("truss_linear_static");
            },
        )
        .expect("marker-absent legacy results without scene.analysis must load");
        tampered(
            "scene-analysis-legacy-explicit",
            &|v: &mut serde_json::Value| {
                let object = v.as_object_mut().unwrap();
                object.remove("equilibrium");
                object.remove("provenance");
                object.remove("mesh_provenance");
                for field in ["material_name", "material_hash", "input_hash"] {
                    v["run"]["receipt"][field] = serde_json::json!("");
                }
                v["scene"]["analysis"] = serde_json::json!("truss_linear_static");
                v["run"]["receipt"]["solver"] = serde_json::json!("truss_linear_static");
            },
        )
        .expect("marker-absent legacy results stating truss analysis must load");
        // Mesh-provenance receipt binding: mesh_provenance arrived
        // after the receipt material binding, so a file carrying a
        // mesh_provenance record was written by a producer that also
        // wrote the material_name/material_hash/input_hash trio.
        // Emptying the trio while keeping mesh_provenance therefore
        // cannot be a legacy receipt — it disables the scene/results
        // hash recomputation below and must refuse, including when
        // the scene is then edited in a way only the scene hash
        // would catch (case_name prefix renamed, '-part_id' suffix
        // kept so the provenance identity pin still passes).
        // Residual: the mesh_provenance_unavailable / E2-era shape
        // (provenance present or absent, mesh_provenance absent)
        // remains binding-emptiable, because a genuine
        // MeshProvenance-derivation failure records exactly that
        // shape with a full binding and an emptied one is
        // indistinguishable from it at load.
        for (tag, rename_case) in [
            ("mesh-provenance-binding-emptied", false),
            ("mesh-provenance-binding-emptied-case-renamed", true),
        ] {
            let err = tampered(tag, &|v: &mut serde_json::Value| {
                for field in ["material_name", "material_hash", "input_hash"] {
                    v["run"]["receipt"][field] = serde_json::json!("");
                }
                if rename_case {
                    let part_id = v["provenance"]["part_id"].as_str().unwrap().to_string();
                    v["scene"]["case_name"] = serde_json::json!(format!("renamed-case-{part_id}"));
                }
            })
            .expect_err(&format!("tampered {tag} must be refused"));
            assert!(matches!(err, WorkflowError::InvalidResults { .. }));
            for name in ["mesh_provenance", "material_name", "input_hash"] {
                assert!(
                    format!("{err:?}").contains(name),
                    "{tag} reason names {name}: {err:?}"
                );
            }
        }
        // Controls: the genuine current-era file loads; emptying
        // the trio with mesh_provenance removed is the residual
        // E2-era shape and still loads; and the fully stripped
        // legacy shape (no equilibrium/provenance/mesh_provenance,
        // trio empty) still loads.
        tampered(
            "mesh-provenance-binding-genuine",
            &|_v: &mut serde_json::Value| {},
        )
        .expect("genuine current-era results must load");
        tampered(
            "mesh-provenance-binding-emptied-record-removed",
            &|v: &mut serde_json::Value| {
                v.as_object_mut().unwrap().remove("mesh_provenance");
                for field in ["material_name", "material_hash", "input_hash"] {
                    v["run"]["receipt"][field] = serde_json::json!("");
                }
            },
        )
        .expect("binding-emptied results without mesh_provenance must load");
        tampered(
            "mesh-provenance-binding-legacy-stripped",
            &|v: &mut serde_json::Value| {
                let object = v.as_object_mut().unwrap();
                object.remove("equilibrium");
                object.remove("provenance");
                object.remove("mesh_provenance");
                for field in ["material_name", "material_hash", "input_hash"] {
                    v["run"]["receipt"][field] = serde_json::json!("");
                }
            },
        )
        .expect("legacy-stripped results with empty binding must load");
        // Mesh-shape pin, unconditional: the embedded mesh's element
        // kind/connectivity/id numbering, element_sets and unclaimed
        // node_sets were bound to nothing once the receipt binding is
        // emptied (scene_hash is only recomputed for a non-empty
        // input_hash, mesh_provenance only validated when present),
        // so a binding-emptied legacy file could flip tet4->quad4,
        // rewrite connectivity, renumber ids consistently across
        // mesh/stress/failure, or drop/invent sets and load clean.
        // The sole producer (step_mesh) persists non-empty Tet4-only
        // elements with ids exactly 0..n in order, element_sets
        // exactly {"volume": [0..n]}, and node_sets groups that are
        // non-empty, in-range and duplicate-free (order unpinned:
        // pre-plan55-p1 genuine files are unsorted). physical_tag
        // is not pinned (Gmsh name or None).
        let legacy_mesh = |tag: &str, mutate: &dyn Fn(&mut serde_json::Value)| {
            let mut tampered_legacy = legacy.clone();
            mutate(&mut tampered_legacy);
            let path = out_dir.join(format!("{tag}-results.json"));
            std::fs::write(
                &path,
                serde_json::to_string_pretty(&tampered_legacy).unwrap(),
            )
            .unwrap();
            WorkflowResults::load(&path)
        };
        for (tag, mutate) in [
            (
                "legacy-mesh-kind-quad4",
                &(|v: &mut serde_json::Value| {
                    v["scene"]["mesh"]["elements"][0]["kind"] = serde_json::json!("quad4");
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "legacy-mesh-connectivity-out-of-range",
                &(|v: &mut serde_json::Value| {
                    v["scene"]["mesh"]["elements"][0]["nodes"][0] = serde_json::json!(999);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "legacy-mesh-connectivity-three-nodes",
                &(|v: &mut serde_json::Value| {
                    v["scene"]["mesh"]["elements"][0]["nodes"]
                        .as_array_mut()
                        .unwrap()
                        .pop();
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "legacy-mesh-connectivity-duplicated-node",
                &(|v: &mut serde_json::Value| {
                    let first = v["scene"]["mesh"]["elements"][0]["nodes"][0].clone();
                    v["scene"]["mesh"]["elements"][0]["nodes"][1] = first;
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "legacy-mesh-ids-renumbered",
                &(|v: &mut serde_json::Value| {
                    for element in v["scene"]["mesh"]["elements"].as_array_mut().unwrap() {
                        let id = element["id"].as_u64().unwrap();
                        element["id"] = serde_json::json!(id + 100);
                    }
                    for stress in v["run"]["results"]["element_stresses"]
                        .as_array_mut()
                        .unwrap()
                    {
                        let id = stress["element_id"].as_u64().unwrap();
                        stress["element_id"] = serde_json::json!(id + 100);
                    }
                    for element in v["failure"]["elements"].as_array_mut().unwrap() {
                        let id = element["element_id"].as_u64().unwrap();
                        element["element_id"] = serde_json::json!(id + 100);
                    }
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "legacy-mesh-element-sets-dropped",
                &(|v: &mut serde_json::Value| {
                    v["scene"]["mesh"]
                        .as_object_mut()
                        .unwrap()
                        .remove("element_sets");
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "legacy-mesh-element-set-invented",
                &(|v: &mut serde_json::Value| {
                    v["scene"]["mesh"]["element_sets"]["invented"] = serde_json::json!([0]);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "legacy-mesh-volume-set-truncated",
                &(|v: &mut serde_json::Value| {
                    v["scene"]["mesh"]["element_sets"]["volume"]
                        .as_array_mut()
                        .unwrap()
                        .pop();
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "legacy-mesh-unclaimed-node-set-duplicate",
                &(|v: &mut serde_json::Value| {
                    v["scene"]["mesh"]["node_sets"]["unclaimed_extra"] = serde_json::json!([0, 0]);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "legacy-mesh-node-set-out-of-range",
                &(|v: &mut serde_json::Value| {
                    v["scene"]["mesh"]["node_sets"]["unclaimed_extra"] = serde_json::json!([999]);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "legacy-mesh-node-set-empty-group",
                &(|v: &mut serde_json::Value| {
                    v["scene"]["mesh"]["node_sets"]["unclaimed_extra"] = serde_json::json!([]);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
        ] {
            let err =
                legacy_mesh(tag, mutate).expect_err(&format!("tampered {tag} must be refused"));
            assert!(matches!(err, WorkflowError::InvalidResults { .. }));
            assert!(
                format!("{err:?}").contains("mesh shape"),
                "{tag} reason names mesh shape: {err:?}"
            );
        }
        // Controls: the genuine current-era file and the genuine
        // legacy-stripped file load (both asserted above); a legacy
        // node-set group reordered (order unpinned) loads; and
        // physical_tag named on every element loads, as does its
        // absence (the genuine fixture).
        legacy_mesh("legacy-mesh-node-set-reordered", &|v| {
            v["scene"]["mesh"]["node_sets"]["face_fixed"]
                .as_array_mut()
                .unwrap()
                .reverse();
        })
        .expect("legacy results with a reordered node set must load");
        legacy_mesh("legacy-mesh-physical-tag-named", &|v| {
            for element in v["scene"]["mesh"]["elements"].as_array_mut().unwrap() {
                element["physical_tag"] = serde_json::json!("solid");
            }
        })
        .expect("legacy results with named physical_tag must load");
        legacy_mesh("legacy-mesh-physical-tag-absent", &|v| {
            for element in v["scene"]["mesh"]["elements"].as_array_mut().unwrap() {
                element.as_object_mut().unwrap().remove("physical_tag");
            }
        })
        .expect("legacy results without physical_tag must load");
        // Legacy face_bindings without tolerance provenance (and
        // without the additive error/confidence/candidate fields,
        // which default) still load: the internal confidence binding
        // only applies when a tolerance policy is recorded. Genuine
        // legacy also lacks mesh_provenance (tolerance provenance
        // predates it; beside that record, stripped tolerance
        // refuses — tamper case above).
        let mut legacy_bindings = base.clone();
        legacy_bindings
            .as_object_mut()
            .unwrap()
            .remove("mesh_provenance");
        for binding in legacy_bindings["face_bindings"].as_array_mut().unwrap() {
            let object = binding.as_object_mut().unwrap();
            for field in [
                "tolerance",
                "confidence",
                "area_rel_error",
                "centroid_error_m",
                "candidates_considered",
                "score_margin",
            ] {
                object.remove(field);
            }
        }
        let legacy_bindings_path = out_dir.join("legacy-bindings-results.json");
        std::fs::write(
            &legacy_bindings_path,
            serde_json::to_string_pretty(&legacy_bindings).unwrap(),
        )
        .unwrap();
        WorkflowResults::load(&legacy_bindings_path)
            .expect("legacy face_bindings without tolerance must load");
        // Provenance material completeness: the producer gate
        // (validate_for_linear_static_workflow) requires isotropic
        // elastic {e_pa, nu} and strength {yield_pa, ultimate_pa}
        // before any solve, and MaterialProvenance copies all of
        // them, so a provenance block missing youngs_modulus_pa,
        // poisson_ratio or ultimate_strength_pa (key absent, so
        // None) is not a legacy shape any producer wrote — it is a
        // hand-edited downgrade that would also skip the E/Tet4
        // bindings, and must refuse by name. (Provenance-absent
        // legacy files still load, above.)
        for field in ["youngs_modulus_pa", "poisson_ratio", "ultimate_strength_pa"] {
            let mut incomplete = base.clone();
            incomplete["provenance"]["material"]
                .as_object_mut()
                .unwrap()
                .remove(field);
            let incomplete_path = out_dir.join(format!("provenance-no-{field}-results.json"));
            std::fs::write(
                &incomplete_path,
                serde_json::to_string_pretty(&incomplete).unwrap(),
            )
            .unwrap();
            let err = WorkflowResults::load(&incomplete_path)
                .unwrap_err()
                .to_string();
            assert!(
                err.contains(field),
                "provenance without {field} must refuse naming it: {err}"
            );
        }
        // Provenance ultimate/yield binding: the material gate
        // refuses ultimate < yield in every producer era that
        // wrote provenance, so ultimate below yield is a hand
        // edit and must refuse naming both fields, beside or
        // without a mesh_provenance record. Control: ultimate ==
        // yield loads (the gate allows equality).
        let yield_pa = base["provenance"]["material"]["yield_strength_pa"]
            .as_f64()
            .unwrap();
        let mut ultimate_below_yield = base.clone();
        ultimate_below_yield["provenance"]["material"]["ultimate_strength_pa"] =
            serde_json::json!(yield_pa / 2.0);
        let ultimate_below_yield_path =
            out_dir.join("provenance-ultimate-below-yield-results.json");
        std::fs::write(
            &ultimate_below_yield_path,
            serde_json::to_string_pretty(&ultimate_below_yield).unwrap(),
        )
        .unwrap();
        let err = WorkflowResults::load(&ultimate_below_yield_path)
            .unwrap_err()
            .to_string();
        assert!(
            err.contains("ultimate_strength_pa") && err.contains("yield_strength_pa"),
            "ultimate below yield must refuse naming both: {err}"
        );
        let mut ultimate_equals_yield = base.clone();
        ultimate_equals_yield["provenance"]["material"]["ultimate_strength_pa"] =
            serde_json::json!(yield_pa);
        let ultimate_equals_yield_path =
            out_dir.join("provenance-ultimate-equals-yield-results.json");
        std::fs::write(
            &ultimate_equals_yield_path,
            serde_json::to_string_pretty(&ultimate_equals_yield).unwrap(),
        )
        .unwrap();
        WorkflowResults::load(&ultimate_equals_yield_path).expect("ultimate == yield must load");
        let mut ultimate_below_yield_legacy = ultimate_below_yield.clone();
        ultimate_below_yield_legacy
            .as_object_mut()
            .unwrap()
            .remove("mesh_provenance");
        let ultimate_below_yield_legacy_path =
            out_dir.join("provenance-ultimate-below-yield-legacy-results.json");
        std::fs::write(
            &ultimate_below_yield_legacy_path,
            serde_json::to_string_pretty(&ultimate_below_yield_legacy).unwrap(),
        )
        .unwrap();
        let err = WorkflowResults::load(&ultimate_below_yield_legacy_path)
            .unwrap_err()
            .to_string();
        assert!(
            err.contains("ultimate_strength_pa") && err.contains("yield_strength_pa"),
            "ultimate below yield without mesh_provenance must refuse naming both: {err}"
        );
        // Mesh-window binding: the [min, max] window gate applies
        // in every era that wrote provenance, so a global size
        // outside the recorded window is a hand edit and must
        // refuse naming all three fields (below-window,
        // above-window, and one-sided windows), beside or without
        // a mesh_provenance record. Controls: global == min and
        // global == max load, and absent min/max (None) still
        // loads.
        for (name, global, min, max) in [
            ("below-window", 0.5, Some(0.6), Some(0.9)),
            ("above-window", 1.0, Some(0.6), Some(0.9)),
            ("below-one-sided", 0.5, Some(0.6), None),
            ("above-one-sided", 1.0, None, Some(0.9)),
        ] {
            let mut mesh_window = base.clone();
            set_global_size(&mut mesh_window, global);
            mesh_window["provenance"]["mesh_min_size_m"] = serde_json::json!(min);
            mesh_window["provenance"]["mesh_max_size_m"] = serde_json::json!(max);
            let mesh_window_path = out_dir.join(format!("mesh-global-{name}-results.json"));
            std::fs::write(
                &mesh_window_path,
                serde_json::to_string_pretty(&mesh_window).unwrap(),
            )
            .unwrap();
            let err = WorkflowResults::load(&mesh_window_path)
                .unwrap_err()
                .to_string();
            assert!(
                err.contains("mesh_global_size_m")
                    && err.contains("mesh_min_size_m")
                    && err.contains("mesh_max_size_m"),
                "global {name} must refuse naming all three fields: {err}"
            );
        }
        for (name, global) in [("at-min", 0.6), ("at-max", 0.9)] {
            let mut mesh_window = base.clone();
            set_global_size(&mut mesh_window, global);
            mesh_window["provenance"]["mesh_min_size_m"] = serde_json::json!(0.6);
            mesh_window["provenance"]["mesh_max_size_m"] = serde_json::json!(0.9);
            let mesh_window_path = out_dir.join(format!("mesh-global-{name}-results.json"));
            std::fs::write(
                &mesh_window_path,
                serde_json::to_string_pretty(&mesh_window).unwrap(),
            )
            .unwrap();
            let loaded = WorkflowResults::load(&mesh_window_path)
                .unwrap_or_else(|e| panic!("global {name} must load: {e}"));
            let provenance = loaded.provenance.unwrap();
            assert_eq!(provenance.mesh_global_size_m, global);
            assert_eq!(provenance.mesh_min_size_m, Some(0.6));
            assert_eq!(provenance.mesh_max_size_m, Some(0.9));
        }
        let mut mesh_window_legacy = base.clone();
        mesh_window_legacy["provenance"]["mesh_global_size_m"] = serde_json::json!(0.5);
        mesh_window_legacy["provenance"]["mesh_min_size_m"] = serde_json::json!(0.6);
        mesh_window_legacy["provenance"]["mesh_max_size_m"] = serde_json::json!(0.9);
        mesh_window_legacy
            .as_object_mut()
            .unwrap()
            .remove("mesh_provenance");
        let mesh_window_legacy_path = out_dir.join("mesh-global-below-window-legacy-results.json");
        std::fs::write(
            &mesh_window_legacy_path,
            serde_json::to_string_pretty(&mesh_window_legacy).unwrap(),
        )
        .unwrap();
        let err = WorkflowResults::load(&mesh_window_legacy_path)
            .unwrap_err()
            .to_string();
        assert!(
            err.contains("mesh_global_size_m")
                && err.contains("mesh_min_size_m")
                && err.contains("mesh_max_size_m"),
            "global below [min, max] without mesh_provenance must refuse \
             naming all three fields: {err}"
        );
        let mut mesh_no_window = base.clone();
        mesh_no_window["provenance"]["mesh_min_size_m"] = serde_json::Value::Null;
        mesh_no_window["provenance"]["mesh_max_size_m"] = serde_json::Value::Null;
        let mesh_no_window_path = out_dir.join("mesh-no-min-max-results.json");
        std::fs::write(
            &mesh_no_window_path,
            serde_json::to_string_pretty(&mesh_no_window).unwrap(),
        )
        .unwrap();
        let loaded = WorkflowResults::load(&mesh_no_window_path)
            .expect("absent mesh min/max must still load");
        let provenance = loaded.provenance.unwrap();
        assert_eq!(provenance.mesh_min_size_m, None);
        assert_eq!(provenance.mesh_max_size_m, None);
        // Failure allowable uniformity positive control: the
        // genuine file (loaded above) and the pre-E2 legacy file
        // (loaded above) carry uniform source/reference_temperature_k
        // (None here: the fixture record states no reference
        // temperature). A uniform reference_temperature_k rewrite on
        // ALL rows still loads — uniformity is the only pin, with no
        // range check, so that rewrite is a known residual.
        let mut uniform_reference = base.clone();
        for element in uniform_reference["failure"]["elements"]
            .as_array_mut()
            .unwrap()
        {
            element["allowables"][0]["reference_temperature_k"] = serde_json::json!(293.15);
        }
        let uniform_reference_path = out_dir.join("uniform-reference-temperature-results.json");
        std::fs::write(
            &uniform_reference_path,
            serde_json::to_string_pretty(&uniform_reference).unwrap(),
        )
        .unwrap();
        let loaded = WorkflowResults::load(&uniform_reference_path)
            .expect("uniform reference_temperature_k on all rows must load");
        assert!(
            loaded
                .failure
                .elements
                .iter()
                .all(|e| e.allowables[0].reference_temperature_k == Some(293.15)),
            "{:?}",
            loaded.failure.elements
        );
        // Failure allowable source era binding: the producer's
        // material gate refuses a blank/whitespace record source and
        // every row's allowable source is cloned from that record, so
        // blanking the source on ALL rows beside mesh_provenance
        // (uniformity still passes) is a hand edit, not a legacy
        // shape. Without mesh_provenance the same blanking still
        // loads (pre-era residual), as does a uniform rewrite to a
        // different non-blank source (undetectable residual).
        for (name, source) in [
            ("blank", ""),
            ("whitespace", "  \t "),
        ] {
            let mut blank_source = base.clone();
            for element in blank_source["failure"]["elements"].as_array_mut().unwrap() {
                element["allowables"][0]["source"] = serde_json::json!(source);
            }
            let blank_source_path =
                out_dir.join(format!("failure-allowable-source-{name}-results.json"));
            std::fs::write(
                &blank_source_path,
                serde_json::to_string_pretty(&blank_source).unwrap(),
            )
            .unwrap();
            let err = WorkflowResults::load(&blank_source_path)
                .expect_err("blank allowable source beside mesh_provenance must refuse")
                .to_string();
            assert!(
                err.contains("source") && err.contains("mesh_provenance"),
                "{name}: {err}"
            );
            let mut blank_source_legacy = blank_source.clone();
            blank_source_legacy
                .as_object_mut()
                .unwrap()
                .remove("mesh_provenance");
            let blank_source_legacy_path =
                out_dir.join(format!("failure-allowable-source-{name}-legacy-results.json"));
            std::fs::write(
                &blank_source_legacy_path,
                serde_json::to_string_pretty(&blank_source_legacy).unwrap(),
            )
            .unwrap();
            WorkflowResults::load(&blank_source_legacy_path)
                .expect("blank allowable source without mesh_provenance must still load");
        }
        let mut rewritten_source = base.clone();
        for element in rewritten_source["failure"]["elements"].as_array_mut().unwrap() {
            element["allowables"][0]["source"] = serde_json::json!("rewritten source");
        }
        let rewritten_source_path = out_dir.join("failure-allowable-source-rewritten-results.json");
        std::fs::write(
            &rewritten_source_path,
            serde_json::to_string_pretty(&rewritten_source).unwrap(),
        )
        .unwrap();
        WorkflowResults::load(&rewritten_source_path)
            .expect("uniform non-blank source rewrite must load (known residual)");
        // Failure allowable material era binding: the producer's
        // material gate refuses a blank/whitespace record name
        // (material.rs validate_for_linear_static_workflow) and that
        // name is recorded as scene.material, provenance.material.name,
        // receipt.material_name and every allowable's material, so
        // rewriting all four to whitespace beside mesh_provenance —
        // with the scene/input hashes and run_id recomputed to match,
        // so only the era pin can refuse — is a hand edit, not a
        // legacy shape; the equality checks between the four copies
        // all still pass. Without mesh_provenance the same rewrite
        // still loads (pre-era residual: the era predates
        // mesh_provenance, so no pin applies there).
        for (name, material) in [("blank", ""), ("whitespace", "  \t ")] {
            let mut blank_material = saved.clone();
            blank_material.scene.material = material.to_string();
            blank_material.provenance.as_mut().unwrap().material.name =
                material.to_string();
            blank_material.run.receipt.material_name = material.to_string();
            for element in &mut blank_material.failure.elements {
                element.allowables[0].material = material.to_string();
            }
            let scene_hash = blank_material.scene.canonical_hash().unwrap();
            blank_material.run.receipt.scene_hash = scene_hash.clone();
            let input_hash = sha256_hex(
                format!(
                    "{}{}",
                    scene_hash, blank_material.run.receipt.material_hash
                )
                .as_bytes(),
            );
            blank_material.run.receipt.run_id = format!("struct-{}", &input_hash[..12]);
            blank_material.run.receipt.input_hash = input_hash;
            let provenance = blank_material.provenance.as_mut().unwrap();
            provenance.solver_scene_hash = scene_hash;
            provenance.run_id = blank_material.run.receipt.run_id.clone();
            let blank_material_path =
                out_dir.join(format!("failure-allowable-material-{name}-results.json"));
            blank_material.save(&blank_material_path).unwrap();
            let err = WorkflowResults::load(&blank_material_path)
                .expect_err("blank allowable material beside mesh_provenance must refuse")
                .to_string();
            assert!(
                err.contains("allowable material") && err.contains("mesh_provenance"),
                "{name}: {err}"
            );
            let mut blank_material_legacy = blank_material.clone();
            blank_material_legacy.mesh_provenance = None;
            if name == "blank" {
                // Empty material_name is a partial binding in any era;
                // the legacy control is the whitespace shape, whose
                // binding trio stays non-empty.
                continue;
            }
            let blank_material_legacy_path = out_dir.join(format!(
                "failure-allowable-material-{name}-legacy-results.json"
            ));
            blank_material_legacy
                .save(&blank_material_legacy_path)
                .unwrap();
            WorkflowResults::load(&blank_material_legacy_path).expect(
                "blank allowable material without mesh_provenance must still load",
            );
        }
        // Fixed-nodes rigid-body era binding: the producer's
        // pre-solve rigid-body gate (check_rigid_body_constraint)
        // refuses a fixed set spanning fewer than 3 non-collinear
        // positions, and that gate predates mesh_provenance, so a
        // Fixed preset truncated to one node beside mesh_provenance
        // — with provenance fixed_node_count and the scene/input
        // hashes and run_id recomputed to match, so only the era
        // pin can refuse — is a hand edit, not a legacy shape.
        // Without mesh_provenance the same file still loads
        // (pre-era residual), and the genuine file loads.
        let mut truncated_fixed = saved.clone();
        let ConstraintPreset::Fixed { nodes } = &mut truncated_fixed.scene.constraint_presets[0]
        else {
            panic!("genuine scene holds a Fixed preset");
        };
        assert!(nodes.len() > 1, "genuine fixed face has several nodes");
        nodes.truncate(1);
        truncated_fixed
            .provenance
            .as_mut()
            .unwrap()
            .fixed_node_count = 1;
        let scene_hash = truncated_fixed.scene.canonical_hash().unwrap();
        truncated_fixed.run.receipt.scene_hash = scene_hash.clone();
        let input_hash = sha256_hex(
            format!(
                "{}{}",
                scene_hash, truncated_fixed.run.receipt.material_hash
            )
            .as_bytes(),
        );
        truncated_fixed.run.receipt.run_id = format!("struct-{}", &input_hash[..12]);
        truncated_fixed.run.receipt.input_hash = input_hash;
        let provenance = truncated_fixed.provenance.as_mut().unwrap();
        provenance.solver_scene_hash = scene_hash;
        provenance.run_id = truncated_fixed.run.receipt.run_id.clone();
        let truncated_fixed_path = out_dir.join("fixed-nodes-truncated-results.json");
        truncated_fixed.save(&truncated_fixed_path).unwrap();
        let err = WorkflowResults::load(&truncated_fixed_path)
            .expect_err("one fixed node beside mesh_provenance must refuse")
            .to_string();
        assert!(
            err.contains("constraint_presets") && err.contains("mesh_provenance"),
            "{err}"
        );
        let mut truncated_fixed_legacy = truncated_fixed.clone();
        truncated_fixed_legacy.mesh_provenance = None;
        let truncated_fixed_legacy_path = out_dir.join("fixed-nodes-truncated-legacy-results.json");
        truncated_fixed_legacy
            .save(&truncated_fixed_legacy_path)
            .unwrap();
        WorkflowResults::load(&truncated_fixed_legacy_path)
            .expect("one fixed node without mesh_provenance must still load");
        WorkflowResults::load(&report.results_path).expect("genuine results must load");
        // Node-set order era binding: step_mesh sorts every surface
        // group ascending, and that sort predates mesh_provenance,
        // so beside mesh_provenance a reversed node_sets group —
        // with mesh_provenance rebuilt from the reversed mesh (new
        // mesh_hash) and the scene/input hashes and run_id
        // recomputed to match, so only the era pin can refuse — is
        // a hand edit, not a legacy shape. Without mesh_provenance
        // the same file still loads (pre-era residual), and the
        // genuine file loads (asserted above).
        let mut reversed_group = saved.clone();
        let genuine_provenance = reversed_group.mesh_provenance.clone().unwrap();
        let group = reversed_group
            .scene
            .mesh
            .node_sets
            .get_mut("face_fixed")
            .expect("genuine mesh holds a face_fixed node set");
        assert!(
            group.len() > 1,
            "genuine face_fixed group has several nodes"
        );
        assert!(
            group.windows(2).all(|pair| pair[0] < pair[1]),
            "genuine face_fixed group is strictly ascending: {group:?}"
        );
        group.reverse();
        reversed_group.mesh_provenance = Some(
            MeshProvenance::from_mesh(
                &reversed_group.scene.mesh,
                &MeshProvenanceInputs {
                    source_part_id: genuine_provenance.source_part_id.clone(),
                    geometry_revision: genuine_provenance.geometry_revision.clone(),
                    geometry_hash: genuine_provenance.geometry_hash.clone(),
                    mesh_revision: genuine_provenance.mesh_revision.clone(),
                    cad_face_by_physical_group: Default::default(),
                },
            )
            .unwrap(),
        );
        let scene_hash = reversed_group.scene.canonical_hash().unwrap();
        reversed_group.run.receipt.scene_hash = scene_hash.clone();
        let input_hash = sha256_hex(
            format!("{}{}", scene_hash, reversed_group.run.receipt.material_hash).as_bytes(),
        );
        reversed_group.run.receipt.run_id = format!("struct-{}", &input_hash[..12]);
        reversed_group.run.receipt.input_hash = input_hash;
        let provenance = reversed_group.provenance.as_mut().unwrap();
        provenance.solver_scene_hash = scene_hash;
        provenance.run_id = reversed_group.run.receipt.run_id.clone();
        let reversed_group_path = out_dir.join("node-set-reversed-results.json");
        reversed_group.save(&reversed_group_path).unwrap();
        let err = WorkflowResults::load(&reversed_group_path)
            .expect_err("reversed node set beside mesh_provenance must refuse")
            .to_string();
        assert!(
            err.contains("node_sets")
                && err.contains("face_fixed")
                && err.contains("mesh_provenance"),
            "{err}"
        );
        let mut reversed_group_legacy = reversed_group.clone();
        reversed_group_legacy.mesh_provenance = None;
        let reversed_group_legacy_path = out_dir.join("node-set-reversed-legacy-results.json");
        reversed_group_legacy
            .save(&reversed_group_legacy_path)
            .unwrap();
        WorkflowResults::load(&reversed_group_legacy_path)
            .expect("reversed node set without mesh_provenance must still load");
        // Fixed-nodes order era binding: the producer sorts the
        // resolved fixed nodes ascending and dedups them
        // (sort_unstable + dedup), and that sort predates
        // mesh_provenance, so beside mesh_provenance a reversed
        // Fixed preset — with the scene/input hashes and run_id
        // recomputed to match, so only the era pin can refuse — is
        // a hand edit, not a legacy shape. Without mesh_provenance
        // the same file still loads (pre-era residual), and the
        // genuine file loads (asserted above).
        let mut reversed_fixed = saved.clone();
        let ConstraintPreset::Fixed { nodes } = &mut reversed_fixed.scene.constraint_presets[0]
        else {
            panic!("genuine scene holds a Fixed preset");
        };
        assert!(nodes.len() > 1, "genuine fixed face has several nodes");
        assert!(
            nodes.windows(2).all(|pair| pair[0] < pair[1]),
            "genuine fixed nodes are strictly ascending: {nodes:?}"
        );
        nodes.reverse();
        let scene_hash = reversed_fixed.scene.canonical_hash().unwrap();
        reversed_fixed.run.receipt.scene_hash = scene_hash.clone();
        let input_hash = sha256_hex(
            format!("{}{}", scene_hash, reversed_fixed.run.receipt.material_hash).as_bytes(),
        );
        reversed_fixed.run.receipt.run_id = format!("struct-{}", &input_hash[..12]);
        reversed_fixed.run.receipt.input_hash = input_hash;
        let provenance = reversed_fixed.provenance.as_mut().unwrap();
        provenance.solver_scene_hash = scene_hash;
        provenance.run_id = reversed_fixed.run.receipt.run_id.clone();
        let reversed_fixed_path = out_dir.join("fixed-nodes-reversed-results.json");
        reversed_fixed.save(&reversed_fixed_path).unwrap();
        let err = WorkflowResults::load(&reversed_fixed_path)
            .expect_err("reversed fixed nodes beside mesh_provenance must refuse")
            .to_string();
        assert!(
            err.contains("constraint_presets") && err.contains("mesh_provenance"),
            "{err}"
        );
        let mut reversed_fixed_legacy = reversed_fixed.clone();
        reversed_fixed_legacy.mesh_provenance = None;
        let reversed_fixed_legacy_path = out_dir.join("fixed-nodes-reversed-legacy-results.json");
        reversed_fixed_legacy
            .save(&reversed_fixed_legacy_path)
            .unwrap();
        WorkflowResults::load(&reversed_fixed_legacy_path)
            .expect("reversed fixed nodes without mesh_provenance must still load");
        // Point-loads meaningful-loading era binding: the producer's
        // pre-solve meaningful-loading gate (check_meaningful_loading,
        // §9.5) runs on the exact point_loads it persists, and that
        // gate predates mesh_provenance, so beside mesh_provenance a
        // point_loads set the gate refuses is a hand edit, not a
        // legacy shape. Prepending a huge cancelling pair at one
        // fixed node leaves the applied force/moment sums exact
        // (the pair cancels before the genuine loads are summed),
        // so with provenance point_load_count and the scene/input
        // hashes and run_id recomputed to match, only the era pin
        // can refuse: the free-node load is then within the gate
        // tolerance of the summed magnitudes. Without
        // mesh_provenance the same file still loads (pre-era
        // residual), a small cancelling pair beside mesh_provenance
        // still loads (under the gate tolerance, as at the
        // producer), and the genuine file loads.
        let resync_hashes = |results: &mut WorkflowResults| {
            let scene_hash = results.scene.canonical_hash().unwrap();
            results.run.receipt.scene_hash = scene_hash.clone();
            let input_hash = sha256_hex(
                format!("{}{}", scene_hash, results.run.receipt.material_hash).as_bytes(),
            );
            results.run.receipt.run_id = format!("struct-{}", &input_hash[..12]);
            results.run.receipt.input_hash = input_hash;
            let provenance = results.provenance.as_mut().unwrap();
            provenance.solver_scene_hash = scene_hash;
            provenance.run_id = results.run.receipt.run_id.clone();
        };
        let fixed_node = {
            let ConstraintPreset::Fixed { nodes } = &saved.scene.constraint_presets[0] else {
                panic!("genuine scene holds a Fixed preset");
            };
            *nodes
                .iter()
                .find(|&&node| {
                    let position = saved.scene.mesh.nodes[node];
                    position[1] != 0.0 || position[2] != 0.0
                })
                .expect("a fixed node off the x axis")
        };
        let prepend_cancelling_pair = |results: &mut WorkflowResults, magnitude: f64| {
            results.scene.point_loads.splice(
                0..0,
                [
                    PointLoad {
                        node: fixed_node,
                        force: [magnitude, 0.0, 0.0],
                        moment: [0.0; 3],
                    },
                    PointLoad {
                        node: fixed_node,
                        force: [-magnitude, 0.0, 0.0],
                        moment: [0.0; 3],
                    },
                ],
            );
            results.provenance.as_mut().unwrap().point_load_count += 2;
            resync_hashes(results);
        };
        let mut meaningless_loads = saved.clone();
        prepend_cancelling_pair(&mut meaningless_loads, 2f64.powi(50));
        let meaningless_loads_path = out_dir.join("point-loads-meaningless-results.json");
        meaningless_loads.save(&meaningless_loads_path).unwrap();
        let err = WorkflowResults::load(&meaningless_loads_path)
            .expect_err("meaningless point loads beside mesh_provenance must refuse");
        assert!(matches!(err, WorkflowError::InvalidResults { .. }), "{err}");
        let err = err.to_string();
        assert!(
            err.contains("point_loads")
                && err.contains("meaningful-loading")
                && err.contains("mesh_provenance"),
            "{err}"
        );
        let mut meaningless_loads_legacy = meaningless_loads.clone();
        meaningless_loads_legacy.mesh_provenance = None;
        let meaningless_loads_legacy_path =
            out_dir.join("point-loads-meaningless-legacy-results.json");
        meaningless_loads_legacy
            .save(&meaningless_loads_legacy_path)
            .unwrap();
        WorkflowResults::load(&meaningless_loads_legacy_path)
            .expect("meaningless point loads without mesh_provenance must still load");
        let mut small_pair = saved.clone();
        // A prepended pair would break the ascending-runs bound
        // and, recorded as three specs, the deficient-count
        // floor (6 loads under 3 x 4), so reshape the control
        // into three genuine-shape blocks (12 loads, 3 ascending
        // runs, the load face recorded three times as three
        // specs on one face): the first block carries the
        // genuine loads, the other two are zero except a small
        // cancelling pair at the same node, leaving every sum
        // exact. This isolates the meaningful-loading gate
        // tolerance it was written for.
        let genuine_loads = saved.scene.point_loads.clone();
        small_pair.scene.point_loads =
            [genuine_loads.clone(), genuine_loads.clone(), genuine_loads].concat();
        for load in &mut small_pair.scene.point_loads[4..] {
            load.force = [0.0; 3];
            load.moment = [0.0; 3];
        }
        small_pair.scene.point_loads[4].force[0] = 1.0;
        small_pair.scene.point_loads[8].force[0] = -1.0;
        small_pair.provenance.as_mut().unwrap().point_load_count =
            small_pair.scene.point_loads.len();
        resync_hashes(&mut small_pair);
        small_pair.provenance.as_mut().unwrap().load_face_names = vec![
            "LoadFace_01".into(),
            "LoadFace_01".into(),
            "LoadFace_01".into(),
        ];
        let small_pair_path = out_dir.join("point-loads-small-pair-results.json");
        small_pair.save(&small_pair_path).unwrap();
        WorkflowResults::load(&small_pair_path)
            .expect("small cancelling pair beside mesh_provenance must still load");
        WorkflowResults::load(&report.results_path).expect("genuine results must load");
        // Fixed-nodes bound-group era binding: the producer
        // resolves the fixed face through a bound surface group,
        // so beside mesh_provenance every Fixed node lies in the
        // union of node_sets[binding.surface_group] over
        // face_bindings. face_bindings is covered by no hash, so
        // dropping the face_fixed/face_bottom/face_front
        // bindings (no hash re-sync needed) leaves Fixed node 0
        // in no bound group and must refuse beside
        // mesh_provenance. Without mesh_provenance the same file
        // still loads (pre-era residual). Dropping only
        // face_fixed used to still load (face_bottom/face_front/
        // face_top/face_back still cover every Fixed node), but
        // the fixed-groups contained pin now refuses it: no
        // remaining bound group lies wholly inside the Fixed
        // nodes, so contained groups (0) fall below the distinct
        // fixed_face_names (1). The genuine file loads (above).
        for group in ["face_fixed", "face_bottom", "face_front"] {
            assert!(
                saved
                    .face_bindings
                    .iter()
                    .any(|binding| binding.surface_group == group),
                "genuine face_bindings bind {group}"
            );
        }
        let mut unbound_fixed = saved.clone();
        unbound_fixed.face_bindings.retain(|binding| {
            !matches!(
                binding.surface_group.as_str(),
                "face_fixed" | "face_bottom" | "face_front"
            )
        });
        let unbound_fixed_path = out_dir.join("fixed-nodes-unbound-group-results.json");
        unbound_fixed.save(&unbound_fixed_path).unwrap();
        let err = WorkflowResults::load(&unbound_fixed_path)
            .expect_err("Fixed node in no bound surface group beside mesh_provenance must refuse");
        assert!(matches!(err, WorkflowError::InvalidResults { .. }), "{err}");
        let err = err.to_string();
        assert!(
            err.contains("Fixed node 0")
                && err.contains("bound surface group")
                && err.contains("mesh_provenance"),
            "{err}"
        );
        let mut unbound_fixed_legacy = unbound_fixed.clone();
        unbound_fixed_legacy.mesh_provenance = None;
        let unbound_fixed_legacy_path =
            out_dir.join("fixed-nodes-unbound-group-legacy-results.json");
        unbound_fixed_legacy
            .save(&unbound_fixed_legacy_path)
            .unwrap();
        WorkflowResults::load(&unbound_fixed_legacy_path)
            .expect("Fixed node in no bound surface group without mesh_provenance must still load");
        let mut drop_fixed_binding_only = saved.clone();
        drop_fixed_binding_only
            .face_bindings
            .retain(|binding| binding.surface_group != "face_fixed");
        let drop_fixed_binding_only_path =
            out_dir.join("fixed-nodes-drop-fixed-binding-only-results.json");
        drop_fixed_binding_only
            .save(&drop_fixed_binding_only_path)
            .unwrap();
        let err = WorkflowResults::load(&drop_fixed_binding_only_path)
            .expect_err("dropping only the face_fixed binding beside mesh_provenance must refuse");
        assert!(matches!(err, WorkflowError::InvalidResults { .. }), "{err}");
        let err = err.to_string();
        assert!(
            err.contains("fixed_face_names")
                && err.contains("contained")
                && err.contains("mesh_provenance"),
            "{err}"
        );
        WorkflowResults::load(&report.results_path).expect("genuine results must load");
        // Point-loads bound-group era binding: the producer
        // resolves each load face through a bound surface group
        // and integrate_surface_load emits only that group's
        // surface vertices, so beside mesh_provenance every
        // point_loads node lies in the union of
        // node_sets[binding.surface_group] over face_bindings.
        // face_bindings is covered by no hash, so retaining only
        // the face_fixed binding (no hash re-sync needed) leaves
        // point_loads node 1 (loads on [1, 2, 5, 6], face_fixed
        // [0, 3, 4, 7]) in no bound group and must refuse beside
        // mesh_provenance. Without mesh_provenance the same file
        // still loads (pre-era residual), and the genuine file
        // loads (above). Dropping only the face_load binding
        // leaves every load node covered by another bound group
        // (face_bottom/face_front/face_top/face_back), so this
        // union pin admits it, but the load-groups contained pin
        // now refuses it: no remaining bound group lies wholly
        // inside the point_loads nodes, so contained groups (0)
        // fall below the distinct load_face_names (1).
        for group in ["face_fixed", "face_load"] {
            assert!(
                saved
                    .face_bindings
                    .iter()
                    .any(|binding| binding.surface_group == group),
                "genuine face_bindings bind {group}"
            );
        }
        let mut unbound_loads = saved.clone();
        unbound_loads
            .face_bindings
            .retain(|binding| binding.surface_group == "face_fixed");
        let unbound_loads_path = out_dir.join("point-loads-unbound-group-results.json");
        unbound_loads.save(&unbound_loads_path).unwrap();
        let err = WorkflowResults::load(&unbound_loads_path).expect_err(
            "point_loads node in no bound surface group beside mesh_provenance must refuse",
        );
        assert!(matches!(err, WorkflowError::InvalidResults { .. }), "{err}");
        let err = err.to_string();
        assert!(
            err.contains("point_loads node 1")
                && err.contains("bound surface group")
                && err.contains("mesh_provenance"),
            "{err}"
        );
        let mut unbound_loads_legacy = unbound_loads.clone();
        unbound_loads_legacy.mesh_provenance = None;
        let unbound_loads_legacy_path =
            out_dir.join("point-loads-unbound-group-legacy-results.json");
        unbound_loads_legacy
            .save(&unbound_loads_legacy_path)
            .unwrap();
        WorkflowResults::load(&unbound_loads_legacy_path).expect(
            "point_loads node in no bound surface group without mesh_provenance must still load",
        );
        let mut drop_load_binding_only = saved.clone();
        drop_load_binding_only
            .face_bindings
            .retain(|binding| binding.surface_group != "face_load");
        let drop_load_binding_only_path =
            out_dir.join("point-loads-drop-load-binding-only-results.json");
        drop_load_binding_only
            .save(&drop_load_binding_only_path)
            .unwrap();
        let err = WorkflowResults::load(&drop_load_binding_only_path)
            .expect_err("dropping only the face_load binding beside mesh_provenance must refuse");
        assert!(matches!(err, WorkflowError::InvalidResults { .. }), "{err}");
        let err = err.to_string();
        assert!(
            err.contains("load_face_names")
                && err.contains("contained")
                && err.contains("mesh_provenance"),
            "{err}"
        );
        WorkflowResults::load(&report.results_path).expect("genuine results must load");
        // Tet4 stress/displacement binding: stored Voigt stresses are
        // recovered from the stored displacements with the provenance
        // E/nu, so re-deriving them must reproduce every row exactly.
        // Each case first downgrades the base (mesh_provenance removed,
        // receipt binding trio emptied) so the scene/results hashes
        // cannot refuse it — only the new binding can. Controls: the
        // genuine file and the downgraded-untampered file load (here
        // and above), as do the existing legacy / no-E / no-nu files
        // above (E or nu absent, or provenance absent, skips the
        // binding — the downgrade residual). A fully consistent
        // re-derivation (displacements, stresses and every derived
        // row rewritten together) remains undetectable, and
        // rigid-body displacement modes are benign (zero strain).
        let tet4_binding = |tag: &str, mutate: &dyn Fn(&mut serde_json::Value)| {
            let mut value = base.clone();
            value.as_object_mut().unwrap().remove("mesh_provenance");
            for field in ["material_name", "material_hash", "input_hash"] {
                value["run"]["receipt"][field] = serde_json::json!("");
            }
            mutate(&mut value);
            let path = out_dir.join(format!("{tag}-results.json"));
            std::fs::write(&path, serde_json::to_string_pretty(&value).unwrap()).unwrap();
            WorkflowResults::load(&path)
        };
        tet4_binding("tet4-binding-downgraded-genuine", &|_v| {})
            .expect("downgraded untampered results must load");
        for (tag, mutate) in [
            (
                "tet4-binding-displacements-doubled",
                &(|v: &mut serde_json::Value| {
                    for row in v["run"]["results"]["nodal_displacements_m"]
                        .as_array_mut()
                        .unwrap()
                    {
                        for component in row.as_array_mut().unwrap() {
                            let value = component.as_f64().unwrap();
                            *component = serde_json::json!(value * 2.0);
                        }
                    }
                    for holder in ["results", "receipt"] {
                        let max = v["run"][holder]["max_displacement_m"].as_f64().unwrap();
                        v["run"][holder]["max_displacement_m"] = serde_json::json!(max * 2.0);
                    }
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "tet4-binding-displacements-zeroed",
                &(|v: &mut serde_json::Value| {
                    for row in v["run"]["results"]["nodal_displacements_m"]
                        .as_array_mut()
                        .unwrap()
                    {
                        *row = serde_json::json!([0.0, 0.0, 0.0]);
                    }
                    v["run"]["results"]["max_displacement_m"] = serde_json::json!(0.0);
                    v["run"]["receipt"]["max_displacement_m"] = serde_json::json!(0.0);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                // Genuine nu is 0.33 (Al 7075-T6); 0.30 is in the
                // physical range, so only re-derivation can refuse it.
                "tet4-binding-poisson-rewritten",
                &(|v: &mut serde_json::Value| {
                    assert_eq!(
                        v["provenance"]["material"]["poisson_ratio"].as_f64(),
                        Some(0.33)
                    );
                    v["provenance"]["material"]["poisson_ratio"] = serde_json::json!(0.30);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
        ] {
            let err =
                tet4_binding(tag, mutate).expect_err(&format!("tampered {tag} must be refused"));
            assert!(matches!(err, WorkflowError::InvalidResults { .. }));
            assert!(
                format!("{err:?}").contains("voigt_stress_pa"),
                "{tag} reason names voigt_stress_pa: {err:?}"
            );
        }
        // Provenance receipt identity shape: run_id/results_hash/
        // solver_scene_hash beside provenance were only equality-
        // checked against the receipt, never shape-checked, so
        // blanking or garbling them in both places (mesh_provenance
        // removed, receipt binding trio emptied so the hash
        // recomputation cannot refuse) loaded clean. The producer
        // always writes 64-char lowercase-hex hashes and a
        // struct-<12 lowercase hex> run_id, so pin exactly that
        // shape. Residual: substituting a different valid-shaped
        // hex string remains undetectable here.
        let identity_shape = |tag: &str, mutate: &dyn Fn(&mut serde_json::Value)| {
            let mut value = base.clone();
            value.as_object_mut().unwrap().remove("mesh_provenance");
            for field in ["material_name", "material_hash", "input_hash"] {
                value["run"]["receipt"][field] = serde_json::json!("");
            }
            mutate(&mut value);
            let path = out_dir.join(format!("{tag}-results.json"));
            std::fs::write(&path, serde_json::to_string_pretty(&value).unwrap()).unwrap();
            WorkflowResults::load(&path)
        };
        // Controls: the genuine file, the binding-trio-emptied
        // genuine-shaped file, a legacy no-provenance file, and an
        // E2-shape run_id derived from the scene hash all load.
        let genuine_path = out_dir.join("identity-shape-genuine-results.json");
        std::fs::write(&genuine_path, serde_json::to_string_pretty(&base).unwrap()).unwrap();
        WorkflowResults::load(&genuine_path).expect("genuine results must load");
        identity_shape("identity-shape-trio-emptied-genuine", &|_v| {})
            .expect("trio-emptied genuine-shaped identity must load");
        let mut no_provenance = base.clone();
        for key in ["equilibrium", "provenance", "mesh_provenance"] {
            no_provenance.as_object_mut().unwrap().remove(key);
        }
        let no_provenance_path = out_dir.join("identity-shape-legacy-results.json");
        std::fs::write(
            &no_provenance_path,
            serde_json::to_string_pretty(&no_provenance).unwrap(),
        )
        .unwrap();
        WorkflowResults::load(&no_provenance_path).expect("legacy no-provenance results must load");
        identity_shape("identity-shape-e2-run-id", &|v| {
            let scene_hash = v["provenance"]["solver_scene_hash"]
                .as_str()
                .unwrap()
                .to_string();
            let run_id = format!("struct-{}", &scene_hash[..12]);
            v["provenance"]["run_id"] = serde_json::json!(run_id);
            v["run"]["receipt"]["run_id"] = serde_json::json!(run_id);
        })
        .expect("E2-shape struct-<scene_hash[..12]> run_id must load");
        for (tag, field, mutate) in [
            (
                "identity-shape-blanked-trio",
                "run_id",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["run_id"] = serde_json::json!("");
                    v["provenance"]["results_hash"] = serde_json::json!("");
                    v["provenance"]["solver_scene_hash"] = serde_json::json!("");
                    v["run"]["receipt"]["run_id"] = serde_json::json!("");
                    v["run"]["receipt"]["results_hash"] = serde_json::json!("");
                    v["run"]["receipt"]["scene_hash"] = serde_json::json!("");
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "identity-shape-non-hex-results-hash",
                "results_hash",
                &(|v: &mut serde_json::Value| {
                    let garbage = "g".repeat(64);
                    v["provenance"]["results_hash"] = serde_json::json!(garbage);
                    v["run"]["receipt"]["results_hash"] = serde_json::json!(garbage);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "identity-shape-short-scene-hash",
                "solver_scene_hash",
                &(|v: &mut serde_json::Value| {
                    let short =
                        v["provenance"]["solver_scene_hash"].as_str().unwrap()[..32].to_string();
                    v["provenance"]["solver_scene_hash"] = serde_json::json!(short);
                    v["run"]["receipt"]["scene_hash"] = serde_json::json!(short);
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "identity-shape-run-id-garbage",
                "run_id",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["run_id"] = serde_json::json!("not-a-run-id");
                    v["run"]["receipt"]["run_id"] = serde_json::json!("not-a-run-id");
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "identity-shape-run-id-uppercase",
                "run_id",
                &(|v: &mut serde_json::Value| {
                    v["provenance"]["run_id"] = serde_json::json!("struct-ABCDEF012345");
                    v["run"]["receipt"]["run_id"] = serde_json::json!("struct-ABCDEF012345");
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            // Receipt-only identity: with provenance (and
            // equilibrium) removed and the binding trio emptied,
            // the receipt run_id/scene_hash/results_hash were
            // never shape-checked at all — the provenance pin
            // above only covers files that keep provenance, and
            // the trio recomputation only runs with a non-empty
            // input_hash. Blanking/garbling them loaded clean.
            (
                "identity-shape-receipt-only-blanked",
                "run_id",
                &(|v: &mut serde_json::Value| {
                    let object = v.as_object_mut().unwrap();
                    object.remove("equilibrium");
                    object.remove("provenance");
                    v["run"]["receipt"]["run_id"] = serde_json::json!("");
                    v["run"]["receipt"]["scene_hash"] = serde_json::json!("");
                    v["run"]["receipt"]["results_hash"] = serde_json::json!("");
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "identity-shape-receipt-only-garbled",
                "scene_hash",
                &(|v: &mut serde_json::Value| {
                    let object = v.as_object_mut().unwrap();
                    object.remove("equilibrium");
                    object.remove("provenance");
                    v["run"]["receipt"]["run_id"] = serde_json::json!("not-a-run-id");
                    v["run"]["receipt"]["scene_hash"] = serde_json::json!("g".repeat(64));
                    v["run"]["receipt"]["results_hash"] = serde_json::json!("short");
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            // solver_version is likewise only equality-checked
            // against provenance; blanking it in the receipt
            // (provenance removed) loaded clean. The producer
            // writes CARGO_PKG_VERSION (semver-shaped).
            (
                "identity-shape-receipt-solver-version-blank",
                "solver_version",
                &(|v: &mut serde_json::Value| {
                    let object = v.as_object_mut().unwrap();
                    object.remove("equilibrium");
                    object.remove("provenance");
                    v["run"]["receipt"]["solver_version"] = serde_json::json!("");
                }) as &dyn Fn(&mut serde_json::Value),
            ),
            (
                "identity-shape-receipt-solver-version-garbage",
                "solver_version",
                &(|v: &mut serde_json::Value| {
                    let object = v.as_object_mut().unwrap();
                    object.remove("equilibrium");
                    object.remove("provenance");
                    v["run"]["receipt"]["solver_version"] = serde_json::json!("banana");
                }) as &dyn Fn(&mut serde_json::Value),
            ),
        ] {
            let err =
                identity_shape(tag, mutate).expect_err(&format!("tampered {tag} must be refused"));
            assert!(matches!(err, WorkflowError::InvalidResults { .. }));
            assert!(
                format!("{err:?}").contains(field),
                "{tag} reason names {field}: {err:?}"
            );
        }
        legacy["run"]["results"]["nodal_displacements_m"]
            .as_array_mut()
            .unwrap()
            .pop();
        std::fs::write(&legacy_path, serde_json::to_string_pretty(&legacy).unwrap()).unwrap();
        let err = WorkflowResults::load(&legacy_path)
            .expect_err("truncated legacy results must be refused");
        assert!(matches!(err, WorkflowError::InvalidResults { .. }));
    }
    #[test]
    fn seam_solves_from_supplied_record_and_records_canonical_name() {
        let structural = StructuralSetup {
            fixed_face_names: vec!["FixedSupport_01".into()],
            force_face_name: Some("LoadFace_01".into()),
            force_direction: [0.0, -1.0, 0.0],
            force_magnitude_n: 120.0,
            face_loads: Vec::new(),
        };
        let mesh = MeshSettings {
            global_size_m: 0.5,
            min_size_m: None,
            max_size_m: None,
            element_family: "tet4".into(),
            growth_rate: None,
            curvature_refinement: false,
            local_refinements: Vec::new(),
            max_elements: None,
            max_nodes: None,
            element_order: 1,
        };
        // Authored config carries the alias; the record is canonical.
        let mut engineering = fixture_engineering(structural.clone());
        engineering.material = Some("al_7075_t6".into());

        let (volume, exact) = synthetic_cube_fixture();
        let mut doc = CadDocument::new("cube-single-record");
        let out_dir = fixture_out_dir("single-record");
        let baseline = run_structural_stages(
            &mut doc,
            "part-0001",
            engineering.clone(),
            fixture_material(),
            mesh.clone(),
            structural.clone(),
            exact,
            volume,
            &out_dir,
        )
        .expect("baseline seam solve");
        // Scene, record and provenance all name the canonical material;
        // the authored alias is not rewritten.
        let saved = WorkflowResults::load(&out_dir.join("results.json")).unwrap();
        assert_eq!(saved.scene.material, "Al 7075-T6");
        assert_eq!(baseline.provenance.material.name, "Al 7075-T6");
        let record = doc
            .engineering
            .as_ref()
            .and_then(|e| e.last_analysis.as_ref())
            .expect("analysis record persisted");
        assert_eq!(record.material, "Al 7075-T6");
        assert_eq!(
            doc.engineering.as_ref().unwrap().material.as_deref(),
            Some("al_7075_t6")
        );

        // The supplied record is the solved record: stiffening it in
        // memory (materials file untouched) shrinks displacement ~x10,
        // proving no reload by name happens inside the seam.
        let mut stiff = fixture_material();
        stiff.elastic.as_mut().unwrap().e_pa *= 10.0;
        stiff.strength.as_mut().unwrap().yield_pa *= 10.0;
        stiff.strength.as_mut().unwrap().ultimate_pa *= 10.0;
        let (volume, exact) = synthetic_cube_fixture();
        let mut doc = CadDocument::new("cube-single-record-stiff");
        let out_dir = fixture_out_dir("single-record-stiff");
        let stiff_out = run_structural_stages(
            &mut doc,
            "part-0001",
            engineering.clone(),
            stiff,
            mesh.clone(),
            structural.clone(),
            exact,
            volume,
            &out_dir,
        )
        .expect("stiff seam solve");
        let ratio =
            baseline.run.results.max_displacement_m / stiff_out.run.results.max_displacement_m;
        assert!((ratio - 10.0).abs() < 0.01, "ratio {ratio}");

        // A hand-built unvalidated record is refused before any work:
        // no output directory is created.
        let mut bad = fixture_material();
        bad.strength = None;
        let (volume, exact) = synthetic_cube_fixture();
        let mut doc = CadDocument::new("cube-single-record-bad");
        let out_dir = std::env::temp_dir().join(format!(
            "blackbird_workflow_fixture_single-record-bad_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&out_dir);
        let err = run_structural_stages(
            &mut doc,
            "part-0001",
            engineering,
            bad,
            mesh,
            structural,
            exact,
            volume,
            &out_dir,
        )
        .unwrap_err();
        assert!(matches!(err, WorkflowError::Material(_)), "{err}");
        assert!(!out_dir.exists(), "refused seam must not create output");
    }

    /// Smallest results record that `load` accepts (legacy empty receipt
    /// binding trio, producer-shaped single-Tet4 mesh and zero
    /// results/failure rows), distinguished only by scene case name, for
    /// save-path tests.
    fn minimal_results(case_name: &str) -> WorkflowResults {
        use crate::recover::{LoadPathSummary, StructReceipt, StructResults};
        WorkflowResults {
            schema_version: WORKFLOW_RESULTS_SCHEMA.into(),
            scene: StructScene {
                schema_version: CURRENT_SCHEMA_VERSION.into(),
                case_name: case_name.into(),
                seed: 0,
                analysis: StructAnalysisKind::default(),
                material: "Al 7075-T6".into(),
                bar_area_m2: 1.0e-4,
                sections: Default::default(),
                mesh: crate::mesh::StructMesh {
                    nodes: vec![
                        [0.0, 0.0, 0.0],
                        [1.0, 0.0, 0.0],
                        [0.0, 1.0, 0.0],
                        [0.0, 0.0, 1.0],
                    ],
                    elements: vec![crate::mesh::ElementRecord {
                        id: 0,
                        kind: crate::mesh::ElementKind::Tet4,
                        nodes: vec![0, 1, 2, 3],
                        physical_tag: None,
                    }],
                    node_sets: [("face_1".to_string(), vec![0])].into_iter().collect(),
                    element_sets: [("volume".to_string(), vec![0])].into_iter().collect(),
                },
                dirichlet_bcs: Vec::new(),
                constraint_presets: vec![ConstraintPreset::Fixed { nodes: vec![0] }],
                point_loads: vec![PointLoad {
                    node: 0,
                    force: [0.0, 0.0, 0.0],
                    moment: [0.0, 0.0, 0.0],
                }],
                beam_loads: Vec::new(),
                face_pressures: Vec::new(),
                aero_field: None,
                gravity_mps2: None,
                centrifugal: None,
            },
            run: StructRunOutput {
                receipt: StructReceipt {
                    run_id: "struct-0123456789ab".into(),
                    scene_hash: "0123456789abcdef".repeat(4),
                    material_name: String::new(),
                    material_hash: String::new(),
                    input_hash: String::new(),
                    solver: "truss_linear_static".into(),
                    solver_version: env!("CARGO_PKG_VERSION").into(),
                    seed: 0,
                    status: "completed".into(),
                    results_hash: "0123456789abcdef".repeat(4),
                    max_displacement_m: 0.0,
                    max_abs_axial_stress_pa: 0.0,
                    max_von_mises_pa: 0.0,
                },
                results: StructResults {
                    max_displacement_m: 0.0,
                    max_abs_axial_stress_pa: 0.0,
                    max_von_mises_pa: 0.0,
                    min_safety_factor_yield: None,
                    reaction_sum_n: [0.0; 3],
                    applied_load_sum_n: [0.0; 3],
                    reaction_moment_sum_nm: [0.0; 3],
                    applied_load_moment_sum_nm: [0.0; 3],
                    nodal_displacements_m: vec![[0.0, 0.0, 0.0]; 4],
                    element_stresses: vec![crate::recover::ElementStressResult {
                        element_id: 0,
                        axial_strain: 0.0,
                        axial_stress_pa: 0.0,
                        von_mises_pa: 0.0,
                        centre_von_mises_pa: Some(0.0),
                        principal_stresses_pa: [0.0; 3],
                        tresca_pa: 0.0,
                        voigt_stress_pa: [0.0; 6],
                    }],
                    load_path: LoadPathSummary {
                        top_element_ids: vec![0],
                        peak_von_mises_pa: 0.0,
                        summary:
                            "peak von Mises 0.000 MPa; primary load path carried by elements [0]"
                                .into(),
                    },
                },
            },
            failure: FailureReport {
                criterion: FailureCriterion::VonMisesYield,
                elements: vec![crate::failure::FailureAssessment {
                    element_id: 0,
                    criterion: FailureCriterion::VonMisesYield,
                    utilisation: 0.0,
                    safety_factor: None,
                    governing_stress_pa: 0.0,
                    allowables: vec![crate::failure::AllowableProvenance {
                        material: "Al 7075-T6".into(),
                        source: "MMPDS-01 (2003) Table 3.7.4.0(b) & ASM Aerospace \
                                 Specification Metals Inc. (7075-T6 sheet/plate)"
                            .into(),
                        property: "strength.yield_pa".into(),
                        value_pa: 503_000_000.0,
                        reference_temperature_k: None,
                    }],
                    accepted: None,
                    display_band: None,
                }],
                min_safety_factor: None,
                all_accepted: None,
                required_safety_factor: None,
            },
            face_bindings: vec![FaceMeshBinding {
                kernel_face_id: 1,
                surface_group: "face_1".into(),
                node_count: 1,
                area_rel_error: 0.0,
                centroid_error_m: 0.0,
                confidence: 1.0,
                score_margin: None,
                candidates_considered: 1,
                tolerance: None,
            }],
            equilibrium: None,
            provenance: None,
            mesh_provenance: None,
        }
    }

    fn dir_entries(dir: &Path) -> BTreeSet<String> {
        std::fs::read_dir(dir)
            .unwrap()
            .map(|e| e.unwrap().file_name().to_string_lossy().into_owned())
            .collect()
    }

    #[test]
    fn save_overwrite_keeps_previous_as_bak_and_loads_new() {
        let dir = fixture_out_dir("save-atomic");
        let path = dir.join("results.json");
        let bak = dir.join("results.json.bak");

        minimal_results("first").save(&path).unwrap();
        let first_bytes = std::fs::read(&path).unwrap();
        // Exact format preserved: pretty JSON plus a trailing newline.
        let mut expected = serde_json::to_string_pretty(&minimal_results("first")).unwrap();
        expected.push('\n');
        assert_eq!(first_bytes, expected.as_bytes());
        // First save has no previous file, so no spurious backup or temp.
        assert_eq!(dir_entries(&dir), BTreeSet::from(["results.json".into()]));

        minimal_results("second").save(&path).unwrap();
        // Previous valid results survive byte-for-byte as the backup, the
        // primary is the new run, and no temp file is left behind.
        assert_eq!(std::fs::read(&bak).unwrap(), first_bytes);
        assert_eq!(
            WorkflowResults::load(&path).unwrap().scene.case_name,
            "second"
        );
        assert_eq!(
            WorkflowResults::load(&bak).unwrap().scene.case_name,
            "first"
        );
        assert_eq!(
            dir_entries(&dir),
            BTreeSet::from(["results.json".into(), "results.json.bak".into()])
        );
    }

    #[test]
    fn save_to_missing_parent_fails_by_name_and_creates_nothing() {
        let dir = fixture_out_dir("save-missing-parent");
        let missing = dir.join("no-such-dir");
        let path = missing.join("results.json");
        // Parity with the old truncating save: the parent is the caller's
        // to create (the workflow creates `out_dir` before saving).
        let err = minimal_results("orphan").save(&path).unwrap_err();
        match err {
            WorkflowError::Io { path: named, .. } => {
                assert!(named.contains("no-such-dir"), "{named}");
            }
            other => panic!("expected Io error, got {other}"),
        }
        assert!(!missing.exists(), "save must not create the parent");
        assert!(dir_entries(&dir).is_empty());
    }

    #[test]
    fn save_with_blocked_backup_leaves_previous_primary_intact() {
        let dir = fixture_out_dir("save-blocked-bak");
        let path = dir.join("results.json");
        minimal_results("first").save(&path).unwrap();
        let first_bytes = std::fs::read(&path).unwrap();
        // A directory where the backup belongs makes the backup step fail;
        // the save must refuse rather than destroy the only valid copy.
        std::fs::create_dir(dir.join("results.json.bak")).unwrap();
        let err = minimal_results("second").save(&path).unwrap_err();
        match err {
            WorkflowError::Io { path: named, .. } => {
                assert!(named.ends_with("results.json.bak"), "{named}");
            }
            other => panic!("expected Io error, got {other}"),
        }
        assert_eq!(std::fs::read(&path).unwrap(), first_bytes);
        assert_eq!(
            WorkflowResults::load(&path).unwrap().scene.case_name,
            "first"
        );
        // No temp residue beside the primary and the blocking directory.
        assert_eq!(
            dir_entries(&dir),
            BTreeSet::from(["results.json".into(), "results.json.bak".into()])
        );
    }

    #[test]
    fn strict_provenance_rejects_material_setup_or_results_tampering() {
        let prov = AnalysisProvenance {
            document_hash: "doc-abc".into(),
            body_hash: Some("body-123".into()),
            part_id: "part-1".into(),
            engineering_setup_hash: Some("setup-xyz".into()),
            material: MaterialProvenance {
                name: "Al 7075-T6".into(),
                youngs_modulus_pa: Some(71.7e9),
                poisson_ratio: Some(0.33),
                density_kg_m3: 2810.0,
                yield_strength_pa: Some(503e6),
                ultimate_strength_pa: None,
            },
            mesh_node_count: 100,
            mesh_element_count: 50,
            mesh_global_size_m: 0.01,
            mesh_min_size_m: None,
            mesh_max_size_m: None,
            mesh_element_family: "tet4".into(),
            fixed_face_names: vec!["fixed".into()],
            fixed_node_count: 10,
            load_face_names: vec!["load".into()],
            point_load_count: 4,
            solver: "blackbird-structures".into(),
            solver_version: "0.1.0".into(),
            run_id: "run-1".into(),
            results_hash: "res-999".into(),
            solver_scene_hash: "scene-1".into(),
            units: "SI".into(),
            warnings: Vec::new(),
            equilibrium: EquilibriumReport::new([0.0; 3], [0.0; 3], [0.0; 3], [0.0; 3]),
            convergence_state: ConvergenceState::NotAssessed,
            recorded_at_unix_seconds: None,
        };
        assert!(prov.is_strictly_current_for(
            "doc-abc",
            Some("body-123"),
            Some("setup-xyz"),
            "res-999"
        ));
        // Out-of-band material edit changes setup hash while doc/body hashes stay identical.
        assert!(!prov.is_strictly_current_for(
            "doc-abc",
            Some("body-123"),
            Some("setup-edited"),
            "res-999"
        ));
        assert!(prov.is_current_for("doc-abc", Some("body-123")));
        // Tampered results JSON changes results_hash.
        assert!(!prov.is_strictly_current_for(
            "doc-abc",
            Some("body-123"),
            Some("setup-xyz"),
            "res-tampered"
        ));
        // Missing setup hash fails closed.
        assert!(!prov.is_strictly_current_for("doc-abc", Some("body-123"), None, "res-999"));
        // Body hash Some/None mismatch fails closed.
        assert!(!prov.is_strictly_current_for("doc-abc", None, Some("setup-xyz"), "res-999"));
        // Reproducibility bundle carries all required audit keys.
        let bundle = prov.export_reproducibility_bundle();
        assert_eq!(bundle["schema"], "blackbird-repro-bundle/1");
        assert_eq!(bundle["results_hash"], "res-999");
        assert_eq!(bundle["equilibrium_passed"], true);
    }

    #[test]
    fn tampered_saved_results_json_fails_integrity_check() {
        let dir = std::env::temp_dir().join(format!("bb-tamper-json-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("results.json");
        minimal_results("orig").save(&path).unwrap();
        let original = WorkflowResults::load(&path).unwrap();
        let mut raw: serde_json::Value =
            serde_json::from_str(&std::fs::read_to_string(&path).unwrap()).unwrap();
        raw["run"]["results"]["max_displacement_m"] = serde_json::json!(999.0);
        std::fs::write(&path, serde_json::to_string_pretty(&raw).unwrap()).unwrap();
        let err = WorkflowResults::load(&path)
            .expect_err("headline max_displacement_m tampering must be refused on load")
            .to_string();
        assert!(
            err.contains("headline maxima"),
            "expected headline-maxima integrity error, got: {err}"
        );
        // Self-consistent headline+row tamper is also caught by the receipt check.
        // Keep the row count at the embedded mesh's 4 nodes and the
        // fixed node 0 at zero so the shape/support validations pass
        // and the receipt check is the refusal under test.
        raw["run"]["results"]["nodal_displacements_m"] = serde_json::json!([
            [0.0, 0.0, 0.0],
            [999.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0]
        ]);
        std::fs::write(&path, serde_json::to_string_pretty(&raw).unwrap()).unwrap();
        let err = WorkflowResults::load(&path)
            .expect_err("receipt mismatch must also be refused on load")
            .to_string();
        assert!(
            err.contains("receipt"),
            "expected receipt mismatch error, got: {err}"
        );
        // Even if an attacker also rewrites the receipt headline, the SHA-256 hash diverges.
        raw["run"]["receipt"]["max_displacement_m"] = serde_json::json!(999.0);
        std::fs::write(&path, serde_json::to_string_pretty(&raw).unwrap()).unwrap();
        let loaded = WorkflowResults::load(&path).expect("forged receipt parses");
        let recomputed_hash = blackbird_core::scene::sha256_hex(
            &serde_json::to_vec(&loaded.run.results).unwrap(),
        );
        assert_ne!(
            recomputed_hash, original.run.receipt.results_hash,
            "tampering nodal displacement + headline + receipt must change content hash"
        );
        let _ = std::fs::remove_dir_all(&dir);
    }

    fn test_analysis_prov(doc_hash: &str, body_hash: Option<&str>, setup_hash: Option<&str>, res_hash: &str) -> AnalysisProvenance {
        AnalysisProvenance {
            document_hash: doc_hash.into(),
            body_hash: body_hash.map(str::to_string),
            part_id: "part-1".into(),
            engineering_setup_hash: setup_hash.map(str::to_string),
            material: MaterialProvenance {
                name: "Steel".into(),
                youngs_modulus_pa: Some(210e9),
                poisson_ratio: Some(0.3),
                density_kg_m3: 7850.0,
                yield_strength_pa: Some(250e6),
                ultimate_strength_pa: Some(400e6),
            },
            mesh_node_count: 10,
            mesh_element_count: 5,
            mesh_global_size_m: 0.01,
            mesh_min_size_m: None,
            mesh_max_size_m: None,
            mesh_element_family: "tet4".into(),
            fixed_face_names: vec!["fixed".into()],
            fixed_node_count: 4,
            load_face_names: vec!["load".into()],
            point_load_count: 4,
            solver: "blackbird-structures".into(),
            solver_version: "0.1.0".into(),
            run_id: "run-1".into(),
            results_hash: res_hash.into(),
            solver_scene_hash: "scene-1".into(),
            units: "SI".into(),
            warnings: Vec::new(),
            equilibrium: EquilibriumReport::new([0.0; 3], [0.0; 3], [0.0; 3], [0.0; 3]),
            convergence_state: ConvergenceState::NotAssessed,
            recorded_at_unix_seconds: None,
        }
    }

    #[test]
    fn edited_material_record_under_unchanged_scene_hash_is_stale() {
        let mut prov = test_analysis_prov("doc-1", Some("body-1"), Some("setup-1"), "res-1");
        assert!(prov.is_strictly_current_for("doc-1", Some("body-1"), Some("setup-1"), "res-1"));
        prov.material.yield_strength_pa = Some(180e6);
        assert_eq!(prov.material.yield_strength_pa, Some(180e6));
        // Even with unchanged doc/body hashes, any setup hash change marks it stale.
        assert!(!prov.is_strictly_current_for("doc-1", Some("body-1"), Some("setup-mat-edited"), "res-1"));
    }

    #[test]
    fn edited_bc_load_magnitude_or_direction_is_stale() {
        let setup_a = blackbird_core::scene::sha256_hex(b"load:[0,0,-100]");
        let setup_b = blackbird_core::scene::sha256_hex(b"load:[0,0,-200]");
        let setup_c = blackbird_core::scene::sha256_hex(b"load:[100,0,0]");
        let prov = test_analysis_prov("doc-1", Some("body-1"), Some(&setup_a), "res-1");
        assert!(prov.is_strictly_current_for("doc-1", Some("body-1"), Some(&setup_a), "res-1"));
        assert!(!prov.is_strictly_current_for("doc-1", Some("body-1"), Some(&setup_b), "res-1"));
        assert!(!prov.is_strictly_current_for("doc-1", Some("body-1"), Some(&setup_c), "res-1"));
    }

    #[test]
    fn replaced_mesh_with_same_node_count_perturbed_coords_fails_provenance() {
        use crate::mesh::{ElementKind, ElementRecord, StructMesh};
        use crate::mesh_provenance::{MeshProvenance, MeshProvenanceInputs};
        let mesh_a = StructMesh {
            nodes: vec![[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
            elements: vec![ElementRecord {
                id: 0,
                kind: ElementKind::Tet4,
                nodes: vec![0, 1, 2, 3],
                physical_tag: None,
            }],
            node_sets: Default::default(),
            element_sets: Default::default(),
        };
        let mut mesh_b = mesh_a.clone();
        mesh_b.nodes[3] = [0.0, 0.0, 1.001]; // same node/element counts, perturbed coordinate
        assert_eq!(mesh_a.nodes.len(), mesh_b.nodes.len());
        assert_eq!(mesh_a.elements.len(), mesh_b.elements.len());
        let inputs = MeshProvenanceInputs {
            source_part_id: Some("part-1".into()),
            geometry_hash: Some("body-1".into()),
            ..MeshProvenanceInputs::default()
        };
        let prov_a = MeshProvenance::from_mesh(&mesh_a, &inputs).unwrap();
        let prov_b = MeshProvenance::from_mesh(&mesh_b, &inputs).unwrap();
        assert_ne!(prov_a, prov_b, "same-count perturbed mesh must change provenance");
        assert!(!prov_a.is_stale_for(&mesh_a));
        assert!(prov_a.is_stale_for(&mesh_b));
        assert!(prov_a.validate_against(&mesh_b).is_err());
    }

    #[test]
    fn legacy_unbound_record_is_never_reported_current() {
        let prov = test_analysis_prov("", None, None, "");
        assert!(!prov.is_current_for("doc-1", Some("body-1")));
        assert!(!prov.is_strictly_current_for("doc-1", Some("body-1"), Some("setup-1"), "res-1"));
        assert!(!prov.is_strictly_current_for("", None, None, ""));
    }

    #[test]
    fn tri6_surface_load_conserves_traction_and_pressure_exact() {
        // Flat right triangle (0,0,0)-(1,0,0)-(0,1,0) with exact mid-edge nodes.
        let nodes = vec![
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.5, 0.0, 0.0],
            [0.5, 0.5, 0.0],
            [0.0, 0.5, 0.0],
        ];
        let tri6 = [[0usize, 1, 2, 3, 4, 5]];
        let area: f64 = crate::element::tri6_curved_nodal_weights([
            nodes[0], nodes[1], nodes[2], nodes[3], nodes[4], nodes[5],
        ])
        .2;
        assert!((area - 0.5).abs() < 1e-12);

        let forces = crate::step_mesh::integrate_tri6_surface_load(
            &nodes,
            &tri6,
            SurfaceLoad::UniformPressure {
                pressure_pa: 100.0,
                outward_normal: [0.0, 0.0, 1.0],
            },
        )
        .expect("Tri6 uniform pressure");
        let mut sum = [0.0_f64; 3];
        for (nid, f) in &forces {
            if *nid < 3 {
                assert!(f[2].abs() < 1e-12, "corner weight on flat Tri6 must be 0");
            }
            sum[0] += f[0];
            sum[1] += f[1];
            sum[2] += f[2];
        }
        assert!((sum[2] + 50.0).abs() < 1e-10, "expected Fz=-50 N, got {sum:?}");
    }
}
