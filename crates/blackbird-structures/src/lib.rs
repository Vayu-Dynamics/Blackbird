// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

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
pub mod ecad;
pub mod element;
pub mod explicit;
pub mod failure;
pub mod fatigue;
pub mod fracture;
pub mod material;
pub mod material_v2;
pub mod mesh;
pub mod mesh_provenance;
pub mod mesh_study;
pub mod morph;
pub mod nlfea;
pub mod nonlinear;
pub mod optimize;
pub mod particles;
pub mod postprocess;
pub mod preflight;
pub mod recover;
pub mod solve;
pub mod solve_opt;
pub mod step_mesh;
pub mod stress_singularity;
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
    ElementRecord, MeshError, MeshQualityReport, MeshReceipt, MeshResourceLimits,
    MeshValidationReport, StructMesh, DEFAULT_MAX_MESH_ELEMENTS, DEFAULT_MAX_MESH_NODES,
    GMSH_PINNED_VERSION, MESH_QUALITY_ASPECT_RATIO_WARN, MESH_QUALITY_DEGENERATE_MEASURE_EPS,
    MESH_QUALITY_TET_MEAN_RATIO_WARN,
};
pub use mesh_provenance::{
    BoundaryElementProvenance, CadFaceAssociation, MeshProvenance, MeshProvenanceError,
    MeshProvenanceInputs, NamedSetProvenance, PhysicalGroupProvenance, MESH_PROVENANCE_SCHEMA,
};
pub use mesh_study::{
    compute_richardson, compute_richardson_from_h, evaluate_mesh_study_samples, run_mesh_study,
    MeshStudyConfig, MeshStudyError, MeshStudyLevelResult, MeshStudyReport, RichardsonEstimate,
    MAX_MESH_STUDY_LEVELS, MESH_STUDY_SCHEMA,
};
pub use postprocess::{
    apply_deformation_scale, build_postprocess_view, display_band_for, probe_element, probe_node,
    AveragingPolicy, DeformationScale, DeformationView, ElementProbe, NodeProbe, PostprocessError,
    PostprocessView, StressDisplayBand,
};
pub use preflight::{preflight_struct_scene, preflight_struct_scene_with_material};
pub use recover::{
    run_struct_scene, run_struct_scene_with_material, RecoverError, StructAnalysisKind,
    StructReceipt, StructResults, StructRunOutput, StructScene,
};
pub use step_mesh::{
    generate_volume_mesh_from_step, generate_volume_mesh_from_step_with_controls,
    integrate_surface_load, map_cad_faces_to_surface_groups,
    map_cad_faces_to_surface_groups_with_policy, map_cad_faces_to_surface_mapping, surface_area,
    surface_tributary_areas, FaceAssociationTolerance, FaceMeshBinding, FaceMeshMapping,
    LocalGroupRefinement, MeshControls, StepVolumeMesh, SurfaceLoad,
    DEFAULT_FACE_AMBIGUITY_SCORE_GAP, DEFAULT_FACE_AREA_REL_TOL,
};
pub use stress_singularity::{
    assess_peak_stress_growth, probe_element_stress, stress_at_distance,
    stress_at_distance_from_regions, summarize_element_stress, LabelledStressPeak,
    PeakStressGrowth, PeakStressGrowthAssessment, SingularRegion, SingularRegionPeak,
    StressAtDistance, StressAtDistanceFromRegions, StressProbe, StressSingularityError,
    StressSingularitySummary, PEAK_GROWTH_DECAY_RATIO, PEAK_GROWTH_MIN_RELATIVE_INCREASE,
};
pub use verify::{run_structures_verification, StructGateResult, StructVerificationReport};
pub use volmesh::{generate_volume_mesh, generate_volume_mesh_from_file};
pub use workflow::{
    build_bracket_document, build_l_bracket_document, build_l_bracket_document_preview,
    run_structural_workflow, run_structural_workflow_with_ledger, AnalysisProvenance, BracketModel,
    ConvergenceState, EquilibriumReport, LBracketParams, MaterialProvenance, WorkflowError,
    WorkflowReport, WorkflowResults, WorkflowStage, WorkflowStageError, EQUILIBRIUM_REL_TOL,
    WORKFLOW_RESULTS_SCHEMA,
};
