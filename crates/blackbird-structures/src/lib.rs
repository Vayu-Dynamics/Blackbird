//! Project Blackbird — Structural FEA, Particles, and Design Optimization.
//!
//! Depends only on `blackbird-core` and `blackbird-cad` (one-way coupling from
//! aero via saved pressure/Cp files). Uses `faer` for linear/eigen solves.

pub mod assemble;
pub mod buckling;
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

pub use material::{
    Appearance, MATERIAL_SHIFT_MAX_ABS_K, MaterialError, MaterialRecord, TemperatureShift,
    list_materials, load_material,
};
pub use constitutive::{CurveBranch, StressStrainCurve, StressStrainPoint};
pub use convergence::{
    ConvergenceError, ConvergenceReport, ConvergenceSample, ConvergenceStatus,
    assess_convergence,
};
pub use dof_estimator::{
    DofEstimate, DofEstimateError, DofEstimateRequest, estimate_structural_dofs,
    require_dof_budget,
};
pub use failure::{
    AllowableProvenance, ElementStressDemand, FailureAssessment, FailureCriterion, FailureError,
    FailurePolicy, FailureReport, IsotropicAllowables, SafetyFactorBand, assess_failure,
    assess_laminate_failure, isotropic_allowables, principal_stresses_pa, von_mises_pa,
};
pub use postprocess::{
    AveragingPolicy, DeformationScale, DeformationView, ElementProbe, NodeProbe, PostprocessError,
    PostprocessView, StressDisplayBand, apply_deformation_scale, build_postprocess_view,
    display_band_for, probe_element, probe_node,
};
pub use mesh::{
    ElementKind, ElementRecord, MeshError, MeshReceipt, MeshValidationReport, StructMesh,
    GMSH_PINNED_VERSION, generate_box_geo, generate_hex8_box, generate_mesh, gmsh_version,
    load_gmsh_msh2, parse_gmsh_msh2, physical_groups_of, run_gmsh_external,
    verify_physical_groups,
};
pub use preflight::preflight_struct_scene;
pub use recover::{
    RecoverError, StructAnalysisKind, StructReceipt, StructResults, StructRunOutput, StructScene,
    run_struct_scene,
};
pub use verify::{StructGateResult, StructVerificationReport, run_structures_verification};
pub use volmesh::{generate_volume_mesh, generate_volume_mesh_from_file};
pub use step_mesh::{
    generate_volume_mesh_from_step, integrate_surface_load, map_cad_faces_to_surface_groups,
    map_cad_faces_to_surface_groups_with_policy, surface_area, surface_tributary_areas,
    FaceAssociationTolerance, FaceMeshBinding, StepVolumeMesh, SurfaceLoad,
    DEFAULT_FACE_AMBIGUITY_SCORE_GAP, DEFAULT_FACE_AREA_REL_TOL,
};
pub use mesh_study::{
    compute_richardson, evaluate_mesh_study_samples, run_mesh_study, MeshStudyConfig,
    MeshStudyError, MeshStudyLevelResult, MeshStudyReport, RichardsonEstimate, MESH_STUDY_SCHEMA,
};
pub use workflow::{
    build_bracket_document, build_l_bracket_document, build_l_bracket_document_preview,
    run_structural_workflow, BracketModel, LBracketParams, WorkflowError, WorkflowReport,
    WorkflowResults, WORKFLOW_RESULTS_SCHEMA,
};
