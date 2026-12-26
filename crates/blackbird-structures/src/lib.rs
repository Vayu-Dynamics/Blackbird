// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics). All Rights Reserved.
// Use of this file is governed by the Project Blackbird License Agreement in LICENSE.txt
// (https://github.com/Vayu-Dynamics/Blackbird), unless a separate written license from
// Kalpajit Bepary or Vayu Dynamics governs your use.

//! Project Blackbird — Structural FEA, Particles, and Design Optimization.
//!
//! Depends only on `blackbird-core` and `blackbird-cad` (one-way coupling from
//! aero via saved pressure/Cp files). Uses `faer` for linear/eigen solves.

pub mod assemble;
pub mod buckling;
pub mod calculix;
pub mod composites;
pub mod constitutive;
pub mod convergence;
pub mod dof_estimator;
pub mod dynamics;
pub mod element;
pub mod explicit;
pub mod failure;
pub mod fatigue;
pub mod fracture;
pub mod material;
pub mod material_v2;
pub mod mesh;
pub mod mesh_study;
pub mod nonlinear;
pub mod optimize;
pub mod particles;
pub mod postprocess;
pub mod preflight;
pub mod recover;
pub mod solve;
pub mod step_mesh;
pub mod thermal;
pub mod verify;
pub mod volmesh;
pub mod workflow;

pub use calculix::{
    discover_calculix, parse_calculix_dat, render_calculix_deck, run_calculix, write_calculix_deck,
    CalculixDeckSummary, CalculixElementStress, CalculixError, CalculixResults, BLACKBIRD_CCX_ENV,
};
pub use constitutive::{CurveBranch, StressStrainCurve, StressStrainPoint};
pub use convergence::{
    assess_convergence, ConvergenceError, ConvergenceReport, ConvergenceSample, ConvergenceStatus,
};
pub use dof_estimator::{
    estimate_structural_dofs, require_dof_budget, DofEstimate, DofEstimateError, DofEstimateRequest,
};
pub use failure::{
    assess_failure, assess_laminate_failure, isotropic_allowables, principal_stresses_pa,
    von_mises_pa, AllowableProvenance, ElementStressDemand, FailureAssessment, FailureCriterion,
    FailureError, FailurePolicy, FailureReport, IsotropicAllowables, SafetyFactorBand,
};
pub use material::{
    list_materials, load_material, Appearance, MaterialError, MaterialRecord, TemperatureShift,
    MATERIAL_SHIFT_MAX_ABS_K,
};
pub use mesh::{
    generate_box_geo, generate_hex8_box, generate_mesh, gmsh_version, load_gmsh_msh2,
    parse_gmsh_msh2, physical_groups_of, run_gmsh_external, verify_physical_groups, ElementKind,
    ElementRecord, MeshError, MeshReceipt, MeshValidationReport, StructMesh, GMSH_PINNED_VERSION,
};
pub use mesh_study::{
    compute_richardson, evaluate_mesh_study_samples, run_mesh_study, MeshStudyConfig,
    MeshStudyError, MeshStudyLevelResult, MeshStudyReport, RichardsonEstimate, MESH_STUDY_SCHEMA,
};
pub use postprocess::{
    apply_deformation_scale, build_postprocess_view, display_band_for, probe_element, probe_node,
    AveragingPolicy, DeformationScale, DeformationView, ElementProbe, NodeProbe, PostprocessError,
    PostprocessView, StressDisplayBand,
};
pub use preflight::preflight_struct_scene;
pub use recover::{
    run_struct_scene, RecoverError, StructAnalysisKind, StructReceipt, StructResults,
    StructRunOutput, StructScene,
};
pub use step_mesh::{
    generate_volume_mesh_from_step, integrate_surface_load, map_cad_faces_to_surface_groups,
    map_cad_faces_to_surface_groups_with_policy, surface_area, surface_tributary_areas,
    FaceAssociationTolerance, FaceMeshBinding, StepVolumeMesh, SurfaceLoad,
    DEFAULT_FACE_AMBIGUITY_SCORE_GAP, DEFAULT_FACE_AREA_REL_TOL,
};
pub use verify::{run_structures_verification, StructGateResult, StructVerificationReport};
pub use volmesh::{generate_volume_mesh, generate_volume_mesh_from_file};
pub use workflow::{
    build_bracket_document, build_l_bracket_document, build_l_bracket_document_preview,
    run_structural_workflow, run_structural_workflow_with_ledger, BracketModel, LBracketParams,
    WorkflowError, WorkflowReport, WorkflowResults, WorkflowStage, WorkflowStageError,
    WORKFLOW_RESULTS_SCHEMA,
};
