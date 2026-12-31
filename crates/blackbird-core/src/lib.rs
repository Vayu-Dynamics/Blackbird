// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Core domain types for Project Blackbird:
//! - ISA + delta-ISA atmosphere with distinct geometric, pressure, and density altitudes
//! - Airfoil geometry (NACA 4-digit, UIUC .dat, Kulfan CST parameterization)
//! - Versioned scene JSON, canonical SHA-256 hashing, run receipts, and .jsonl journal
//! - VRAM budget governor for the RTX 3050 6 GB (5,233 MB usable / 5,000 MB hard ceiling)

pub mod aircraft;
pub mod cancel;
pub mod design_study;
pub mod doctor;
pub mod execution;
pub mod f16;
pub mod io;
pub mod job_runner;
pub mod affinity;
pub mod ooc;
pub mod airfoil;
pub mod atmosphere;
pub mod flight;
pub mod governor;
pub mod ground;
pub mod lattice;
pub mod launcher;
pub mod named_selection;
pub mod preflight;
pub mod preferences;
pub mod project;
pub mod reference_data;
pub mod scene;
pub mod solar;
pub mod suspension;
pub mod verify_groups;
pub mod wind;

pub use cancel::CancelToken;
pub use job_runner::{
    configure_process_group, run_subprocess_managed, JobOutcome, JobRunnerError, JobState,
    JobWorkspace, JOB_POLL_INTERVAL,
};
pub use affinity::{detect_cpu_topology, pin_current_thread, resolve_affinity_cores, CpuTopology};
pub use execution::{
    AffinityMode, ExecutionError, ExecutionPolicy, GpuOffloadMode, HybridTopology, OocConfig,
    PrecisionMode, SolverDescriptor, SolverSelection,
};
pub use ooc::{solve_ooc_pcg, OocError, OocJacobi, OocPreconditioner, OocSolveReport, PagedCsr};
pub use aircraft::{
    AircraftAssembly, AircraftComponent, AircraftError, ComponentKind, ComponentParams,
    EngineKind, JetNumbers, NacelleNumbers, PropellerNumbers, RocketNoseShape,
    WingDerivedGeometry,
};
pub use design_study::{
    design_fields_for, design_parameter_value, set_design_parameter, validate_sample_geometry,
    validate_study, DesignField, DesignIssue, DesignSampling, DesignStudy, DesignStudyError,
    DesignVariable, DESIGN_OUTPUT_KEYS, DESIGN_STUDY_SCHEMA_VERSION, DRONE_DESIGN_FIELDS,
    FUSELAGE_DESIGN_FIELDS, MAX_DESIGN_SAMPLES, MAX_SWEEP_LEVELS, NACELLE_DESIGN_FIELDS,
    ROCKET_DESIGN_FIELDS, WING_DESIGN_FIELDS,
};

pub use airfoil::{Airfoil, CstAirfoil};
pub use atmosphere::{AtmosphereCondition, AtmosphereState};
pub use flight::{
    evaluate_aero, AeroDerivativeTable, AeroForces, Attitude, ControlInputs, ControlStep,
    ControlSurface, FlightDerivative, FlightEnvironment, FlightError, FlightModel, FlightState,
    Linearisation, LinearisationEigenvalue, MassProperties, PropulsionModel, SimpleEngine,
    TrimResult, DEFAULT_LINEARISATION_REL_STEP, FLIGHT_GRAVITY_M_S2,
    LINEARISATION_DERIVATIVE_LABELS, LINEARISATION_STATE_LABELS, MAX_LINEARISATION_REL_STEP,
};
pub use governor::{AllocationPlan, GovernorError, HardwareTier, VramBudget};
pub use named_selection::{
    selection_list_json, selection_target_problem, MaterialAssignment, NamedSelection,
    SelectionTarget,
};
pub use preflight::{
    preflight, preflight_with_extensions, PreflightHook, PreflightIssue, PreflightReport,
};
pub use project::{
    Project, ProjectError, ProjectLoadReport, ProjectRunRef, ProjectSettings, UiState,
};
pub use launcher::{
    dependencies, load_launcher_selection, module_by_id, module_for_mcp_tool, module_for_solver,
    AutoEnabled, LauncherError, LauncherModule, LauncherProfile,
    LauncherProposal, LauncherSelection, LauncherSummary, ModuleStatus, ProposalState,
    FULL_BINARY_MB, HONEST_RAM_NOTE, KERNEL_BASE_MB, LAUNCHER_ENV_VAR, LAUNCHER_SCHEMA_VERSION,
    MODULE_REGISTRY,
};
pub use preferences::{Preferences, PreferencesError, Units};
pub use reference_data::{
    load_reference_manifest, load_xfoil_ref, validate_reference_library,
    xfoil_point_at_alpha, ReferenceEntry, ReferenceEntryReport, ReferenceKind,
    ReferenceLibraryReport, ReferenceManifest, XfoilRefPoint, XfoilRefTable,
};
pub use scene::{sha256_hex, AirfoilSource};
// The receipt carries these, so anyone who holds a `RunReceipt` can read
// what edited a run's numbers without taking a dependency on the ABI crate
// themselves. `blackbird-solvers` builds the receipt and uses these names.
pub use blackbird_ext_abi::{AppliedCapability, AppliedExtension};
// The raw-text duplicate-key scan, re-exported for the same reason:
// `blackbird-solvers` validates extension answers and must refuse a
// duplicate key before serde's last-wins parse erases the first value,
// without taking its own dependency on the ABI crate.
pub use blackbird_ext_abi::manifest::duplicate_json_key;
pub use scene::{
    CaseScene, ChtParams, GateNote, HeadlineCoefficients, JournalEntry, LbmParams, MeshPhysicalGroup,
    MeshSizeField, LightingSpec, MeshSpec, OperatingPoint, PropellerParams, RansGeometry,
    RansModelChoice, RansParams, RansWallFunction, RigidBodySpec, RigidParams, RigidShapeSpec,
    RunReceipt, WorkerIdentity,
    SceneError, SceneExtensionPin, SolverChoice, TerrainSpec, UnsteadyParams, WindSpec, WingConfig,
    WIND_MAX_TURBULENCE_INTENSITY, ATTACHED_FLOW_BAND_DEG,
};
pub use verify_groups::VerifyGroup;
pub use wind::{ShearLaw, Spectrum, WindConfig, WindField};
pub use suspension::{
    half_car_step, quarter_car_step, HalfCarParams, HalfCarState, HalfCarTyres, OleoGear,
    OleoState, QuarterCarParams, QuarterCarState, SuspensionError, STANDARD_GRAVITY_M_S2,
};
pub use ground::{
    bekker_pressure, evaluate_contact, janosi_traction, orographic_incidence_rad,
    orographic_slope_decay, sinkage_for_load, ContactResult, GroundMaterial, Terrain,
};
