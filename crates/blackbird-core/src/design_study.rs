// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
// and the NOTICE attribution in modified copies.
// SPDX-License-Identifier: Apache-2.0

//! Native design-study representation (v2.md Workstream B1).
//!
//! A design study is a separate JSON document that references a base scene and
//! varies a named set of geometry parameters on the assembly that scene carries,
//! through the one builder every consumer already reads:
//! [`ComponentParams::Wing`](crate::aircraft::ComponentParams).
//!
//! What lives here is only the *document* and its rules:
//!
//! - [`DesignVariable`] — a named parameter with its owning component, field,
//!   unit, inclusive bounds and baseline value;
//! - [`DesignStudy`] — base scene reference, variable list, sampling plan
//!   (one-variable-at-a-time sweep or Latin hypercube), deterministic seed,
//!   requested outputs and an optional solver / operating-point override;
//! - [`validate_study`] and [`validate_sample_geometry`] — the named constraints
//!   and blockers. Variable bounds must sit inside the domain the owning CAD
//!   loft and VLM lattice accept (each refusal names the field, the bound and
//!   the domain), a baseline must equal the base scene's own value, and a
//!   sampled wing must stay a real wing (`tip_chord_m <= root_chord_m`, finite
//!   positive sizes, angles inside the solver band);
//! - [`set_design_parameter`] / [`design_parameter_value`] — the single mutation
//!   and read path from parameter name to the assembly field. CAD
//!   (`blackbird-cad::build_wing`), the VLM (`aircraft_to_vlm_config`,
//!   `aircraft_wing_stations`) and the viewport (`display_wing`) already read
//!   the same `ComponentParams::Wing`, so a value written here is the one
//!   geometry all of them see.
//!
//! The study *runner* lives one layer up in `blackbird-script`
//! (`design_study::run_design_study_file`): it samples, applies the parameters,
//! preflights each sample, solves through `run_scene` and records parameters,
//! derived geometry, the receipt and output hashes. The CLI, MCP and Rune
//! adapters all call that one function.
//!
//! The study is deliberately not a field of [`CaseScene`](crate::scene::CaseScene):
//! a scene file is a single run, and adding a document type to the scene would
//! change nothing in any existing scene's canonical hash but would blur the
//! one-scene-one-run contract. The base scene keeps its hash; every sample's
//! scene hash is the hash of the concrete scene that was solved.
//!
//! Beyond the wing (F4): fuselage, nacelle, rocket and drone fields are
//! design fields too (`FUSELAGE_DESIGN_FIELDS` and friends). Those numbers
//! are not consumed by the VLM — interference is not modelled and the
//! coefficients stay the wing-only answer, which preflight already names —
//! so the study runner builds each varied non-wing component with its CAD
//! builder per sample and records the built volume / bounding box (and, for
//! a drone, the declared component-mass estimate) beside the coefficients.
//! A non-wing variable therefore changes a measured output of the sample,
//! never just a stored number. Component kinds with no CAD builder in the
//! assembly path (engine, tailplane, fin, winglet, canopy, control surface,
//! landing gear, rotor) are refused with `design_field_not_consumed`.

use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::aircraft::{AircraftAssembly, ComponentParams};
use crate::preflight::{WING_DIHEDRAL_BAND_DEG, WING_SWEEP_BAND_DEG};
use crate::scene::{CaseScene, OperatingPoint, SceneError, SolverChoice, MAX_WING_DIMENSION_M};

/// Schema version of a design-study document.
pub const DESIGN_STUDY_SCHEMA_VERSION: &str = "0.1.0";

/// Hard cap on the number of samples one study may ask for.
///
/// A study is a batch of full solves; past this the caller is asking for a
/// sweep nobody can read back in one JSON report. Refused by name, never
/// clamped.
pub const MAX_DESIGN_SAMPLES: usize = 4096;

/// Hard cap on sweep levels per variable.
pub const MAX_SWEEP_LEVELS: usize = 100;

/// A wing parameter a design variable may set, with the unit and the domain the
/// owning builders accept.
///
/// The domains are the solver's and the CAD loft's own bands, not new numbers:
/// `span_m`/`root_chord_m`/`tip_chord_m` mirror `MAX_WING_DIMENSION_M` and the
/// positive-size check (`bad_aircraft_wing` in preflight and
/// `WingParams::validate` in `blackbird-cad`), `sweep_deg`/`dihedral_deg` are
/// `WING_SWEEP_BAND_DEG`/`WING_DIHEDRAL_BAND_DEG` (the VLM's station-lattice
/// band), and `thickness_ratio` is the CAD loft's `0.02..=0.40`.
#[derive(Debug, Clone, Copy)]
pub struct DesignField {
    /// Field name on `ComponentParams::Wing`, e.g. `"span_m"`.
    pub name: &'static str,
    /// Unit string a variable for this field must state.
    pub unit: &'static str,
    /// Lower domain bound.
    pub min: f64,
    /// Upper domain bound.
    pub max: f64,
    /// Whether `min` itself is a legal value.
    pub min_inclusive: bool,
    /// Whether `max` itself is a legal value.
    pub max_inclusive: bool,
    /// Why the domain is what it is (named in the refusal).
    pub domain_note: &'static str,
}

impl DesignField {
    /// Whether `value` lies in this field's legal domain.
    pub fn contains(&self, value: f64) -> bool {
        if !value.is_finite() {
            return false;
        }
        let above_min = if self.min_inclusive {
            value >= self.min
        } else {
            value > self.min
        };
        let below_max = if self.max_inclusive {
            value <= self.max
        } else {
            value < self.max
        };
        above_min && below_max
    }
}

/// Every field a design variable may set, in the order reports list them.
///
/// Only fields consumed by the VLM station lattice are here: the lattice reads
/// span, chords, sweep, dihedral and thickness (thickness for the CAD body the
/// view and `aircraft build` write, not the lattice itself, which is a
/// zero-thickness sheet). A fuselage length or an engine position does not
/// change any VLM coefficient, so a variable naming one is refused.
pub const WING_DESIGN_FIELDS: &[DesignField] = &[
    DesignField {
        name: "span_m",
        unit: "m",
        min: 0.0,
        max: MAX_WING_DIMENSION_M,
        min_inclusive: false,
        max_inclusive: true,
        domain_note: "span must be positive and at most MAX_WING_DIMENSION_M = 1e6 m \
                      (preflight bad_aircraft_wing / VLM MAX_VLM_DIMENSION_M)",
    },
    DesignField {
        name: "root_chord_m",
        unit: "m",
        min: 0.0,
        max: MAX_WING_DIMENSION_M,
        min_inclusive: false,
        max_inclusive: true,
        domain_note: "root chord must be positive and at most MAX_WING_DIMENSION_M = 1e6 m \
                      (preflight bad_aircraft_wing / VLM MAX_VLM_DIMENSION_M)",
    },
    DesignField {
        name: "tip_chord_m",
        unit: "m",
        min: 0.0,
        max: MAX_WING_DIMENSION_M,
        min_inclusive: false,
        max_inclusive: true,
        domain_note: "tip chord must be positive and at most MAX_WING_DIMENSION_M = 1e6 m \
                      (preflight bad_aircraft_wing / VLM MAX_VLM_DIMENSION_M)",
    },
    DesignField {
        name: "sweep_deg",
        unit: "deg",
        min: WING_SWEEP_BAND_DEG.0,
        max: WING_SWEEP_BAND_DEG.1,
        min_inclusive: true,
        max_inclusive: true,
        domain_note: "sweep must lie in the VLM station-lattice band (-45, 45) deg; past it \
                      the bound-vortex force projection is not the Kutta-Joukowski force",
    },
    DesignField {
        name: "dihedral_deg",
        unit: "deg",
        min: WING_DIHEDRAL_BAND_DEG.0,
        max: WING_DIHEDRAL_BAND_DEG.1,
        min_inclusive: true,
        max_inclusive: true,
        domain_note: "dihedral must lie in the VLM station-lattice band (-20, 20) deg; the \
                      lattice keeps lift vertical and does not model the sideways component",
    },
    DesignField {
        name: "thickness_ratio",
        unit: "1",
        min: 0.02,
        max: 0.40,
        min_inclusive: true,
        max_inclusive: true,
        domain_note: "thickness ratio must lie in the CAD wing loft band 0.02..=0.40 \
                      (preflight bad_aircraft_wing / blackbird-cad WingParams::validate)",
    },
];

/// Look up a wing design field by name.
pub fn design_field(name: &str) -> Option<&'static DesignField> {
    WING_DESIGN_FIELDS.iter().find(|f| f.name == name)
}

/// A positive length field: the CAD builders require finite and positive;
/// the study cap mirrors `MAX_WING_DIMENSION_M` so a built volume stays
/// finite instead of overflowing to a null in the report.
const fn positive_m(name: &'static str) -> DesignField {
    DesignField {
        name,
        unit: "m",
        min: 0.0,
        max: MAX_WING_DIMENSION_M,
        min_inclusive: false,
        max_inclusive: true,
        domain_note: "must be finite and positive (the CAD builder's domain), \
                      at most MAX_WING_DIMENSION_M = 1e6 m so the built volume \
                      stays finite",
    }
}

/// A non-negative declared-mass field (drone component estimates, kg).
const fn non_negative_kg(name: &'static str) -> DesignField {
    DesignField {
        name,
        unit: "kg",
        min: 0.0,
        max: 1.0e12,
        min_inclusive: true,
        max_inclusive: true,
        domain_note: "declared component mass estimate must be finite and \
                      non-negative (assembly validation), at most 1e12 kg",
    }
}

/// Fuselage fields a design variable may set (`build_fuselage` inputs).
pub const FUSELAGE_DESIGN_FIELDS: &[DesignField] =
    &[positive_m("length_m"), positive_m("max_radius_m")];

/// Nacelle fields a design variable may set (`build_nacelle` inputs;
/// `inner_radius_m < outer_radius_m` is a cross-field constraint checked
/// per sample and at the bounds).
pub const NACELLE_DESIGN_FIELDS: &[DesignField] = &[
    positive_m("length_m"),
    positive_m("outer_radius_m"),
    positive_m("inner_radius_m"),
];

/// Rocket fields a design variable may set (`build_rocket` inputs; the
/// cross-field domains — nose shorter than the body, fin tip no wider
/// than the root, fin/motor-mount inside the body tube — are assembly
/// validation's, checked per sample and at the bounds).
pub const ROCKET_DESIGN_FIELDS: &[DesignField] = &[
    positive_m("length_m"),
    positive_m("body_diameter_m"),
    positive_m("nose_length_m"),
    positive_m("fin_root_chord_m"),
    positive_m("fin_tip_chord_m"),
    positive_m("fin_span_m"),
    positive_m("fin_thickness_m"),
    positive_m("motor_mount_length_m"),
    positive_m("motor_mount_outer_diameter_m"),
    positive_m("motor_mount_inner_diameter_m"),
];

/// Drone fields a design variable may set (`build_drone` inputs plus the
/// declared component-mass estimates the runner sums into the sample's
/// mass output; `rotor_pitch_deg` is assembly validation's `(0, 90)`).
pub const DRONE_DESIGN_FIELDS: &[DesignField] = &[
    positive_m("body_length_m"),
    positive_m("body_radius_m"),
    positive_m("arm_span_m"),
    positive_m("motor_radius_m"),
    positive_m("rotor_radius_m"),
    positive_m("motor_height_m"),
    positive_m("rotor_chord_m"),
    positive_m("shell_thickness_m"),
    DesignField {
        name: "rotor_pitch_deg",
        unit: "deg",
        min: 0.0,
        max: 90.0,
        min_inclusive: false,
        max_inclusive: false,
        domain_note: "rotor pitch must lie in (0, 90) deg (assembly validation)",
    },
    non_negative_kg("battery_mass_kg"),
    non_negative_kg("flight_controller_mass_kg"),
    non_negative_kg("esc_mass_kg"),
    non_negative_kg("motor_mass_kg"),
];

/// The design fields for one component's params; empty for kinds no
/// design variable may target (no CAD builder in the assembly path).
pub fn design_fields_for(params: &ComponentParams) -> &'static [DesignField] {
    match params {
        ComponentParams::Wing { .. } => WING_DESIGN_FIELDS,
        ComponentParams::Fuselage { .. } => FUSELAGE_DESIGN_FIELDS,
        ComponentParams::Nacelle { .. } => NACELLE_DESIGN_FIELDS,
        ComponentParams::Rocket { .. } => ROCKET_DESIGN_FIELDS,
        ComponentParams::Drone { .. } => DRONE_DESIGN_FIELDS,
        _ => &[],
    }
}

/// Component-kind name for refusal messages.
fn params_kind_name(params: &ComponentParams) -> &'static str {
    match params {
        ComponentParams::Wing { .. } => "wing",
        ComponentParams::Fuselage { .. } => "fuselage",
        ComponentParams::Nacelle { .. } => "nacelle",
        ComponentParams::Engine { .. } => "engine",
        ComponentParams::Tailplane { .. } => "tailplane",
        ComponentParams::Fin { .. } => "fin",
        ComponentParams::Winglet { .. } => "winglet",
        ComponentParams::Canopy { .. } => "canopy",
        ComponentParams::ControlSurface { .. } => "control_surface",
        ComponentParams::LandingGear { .. } => "landing_gear",
        ComponentParams::Rotor { .. } => "rotor",
        ComponentParams::Rocket { .. } => "rocket",
        ComponentParams::Drone { .. } => "drone",
    }
}

/// The outputs a study requests when its document does not list any.
pub const DEFAULT_DESIGN_OUTPUTS: &[&str] = &["cl", "cdi", "cm_le"];

/// Every output name a study may request, with where the runner reads it from
/// the solved scene's results JSON.
///
/// All of them live under the VLM results block; an output a solver does not
/// produce is refused at validation, never written as `null`.
pub const DESIGN_OUTPUT_KEYS: &[(&str, &str)] = &[
    ("cl", "vlm.cl"),
    ("cdi", "vlm.cdi"),
    ("cm_le", "vlm.cm_le"),
    ("aspect_ratio", "vlm.aspect_ratio"),
    ("s_ref_m2", "vlm.s_ref_m2"),
    ("spanwise_y", "vlm.spanwise_y"),
    ("spanwise_cl", "vlm.spanwise_cl"),
];

fn default_design_outputs() -> Vec<String> {
    DEFAULT_DESIGN_OUTPUTS
        .iter()
        .map(|s| s.to_string())
        .collect()
}

/// One parameterised geometry variable of a design study.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct DesignVariable {
    /// Unique variable name used as the key in a sample's `parameters` map.
    pub name: String,
    /// Owning component in the base scene's `aircraft` assembly.
    pub component: String,
    /// Field this variable sets, one of [`design_fields_for`] the component.
    pub field: String,
    /// Unit of the variable; must match the field's own unit.
    pub unit: String,
    /// Inclusive lower and upper bound, `[min, max]`, in the field's unit.
    pub bounds: [f64; 2],
    /// Baseline (nominal) value; must equal the base scene's own value.
    pub baseline: f64,
}

/// How a study samples its variables.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum DesignSampling {
    /// One variable at a time: the baseline design plus, for each variable in
    /// turn, `levels` evenly spaced values from its lower to its upper bound
    /// inclusive (the other variables at their baseline).
    Sweep { levels: usize },
    /// Latin hypercube over the variable bounds in the study's variable order,
    /// deterministic from the study seed (`blackbird_opt::latin_hypercube_sample`).
    LatinHypercube { samples: usize },
}

/// A named design-study refusal (validation, geometry constraint, or a refused
/// sample). Codes are stable strings; messages name the field and the fix.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct DesignIssue {
    /// Machine-readable code, e.g. `design_bound_outside_domain`.
    pub code: String,
    /// Human-readable message naming the variable/field and the fix.
    pub message: String,
}

/// Errors from parsing a design-study document.
#[derive(Debug, Error)]
pub enum DesignStudyError {
    #[error("design-study JSON parse error: {0}")]
    Json(#[from] serde_json::Error),
    #[error("design-study schema_version '{0}' is not supported (max supported '{DESIGN_STUDY_SCHEMA_VERSION}')")]
    UnsupportedSchemaVersion(String),
    #[error("design-study document has no schema_version field")]
    MissingSchemaVersion,
    #[error(
        "duplicate JSON key `{key}` at line {line}, column {column}: \
         serde keeps only the last occurrence, so the earlier `{key}` \
         would be silently dropped; keep exactly one `{key}` per object"
    )]
    DuplicateJsonKey {
        key: String,
        line: usize,
        column: usize,
    },
}

/// A design-study document (v2.md B1).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct DesignStudy {
    /// Document schema version; must be [`DESIGN_STUDY_SCHEMA_VERSION`].
    pub schema_version: String,
    /// Study name; must be non-empty.
    pub name: String,
    /// Path to the base scene, resolved relative to the study file's directory.
    pub base_scene: String,
    /// Geometry variables targeting components of the base scene.
    pub variables: Vec<DesignVariable>,
    /// Sampling plan.
    pub sampling: DesignSampling,
    /// Deterministic sampling seed.
    #[serde(default)]
    pub seed: u64,
    /// Requested outputs, one of [`DESIGN_OUTPUT_KEYS`]. Absent = `cl,cdi,cm_le`.
    #[serde(default = "default_design_outputs")]
    pub outputs: Vec<String>,
    /// Solver every sample is solved with; absent = the base scene's own.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub solver: Option<SolverChoice>,
    /// Operating point every sample is solved at; absent = the base scene's own.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub operating_point: Option<OperatingPoint>,
}

impl DesignStudy {
    /// Parses a study document, refusing an unknown or missing schema version
    /// before deserializing the body.
    pub fn from_json_str(raw: &str) -> Result<Self, DesignStudyError> {
        let val: serde_json::Value = serde_json::from_str(raw)?;
        // The Value parse above already dropped any earlier duplicate
        // key silently; refuse the raw text instead of running a study
        // the author did not write.
        if let Some((key, line, column)) = blackbird_ext_abi::manifest::duplicate_json_key(raw) {
            return Err(DesignStudyError::DuplicateJsonKey { key, line, column });
        }
        let version = val
            .get("schema_version")
            .and_then(|v| v.as_str())
            .ok_or(DesignStudyError::MissingSchemaVersion)?;
        if version != DESIGN_STUDY_SCHEMA_VERSION {
            return Err(DesignStudyError::UnsupportedSchemaVersion(
                version.to_string(),
            ));
        }
        Ok(serde_json::from_value(val)?)
    }
}

fn issue(code: &str, message: impl Into<String>) -> DesignIssue {
    DesignIssue {
        code: code.to_string(),
        message: message.into(),
    }
}

/// The mutable slot for `field` on `params`, when it is a design field
/// of that component kind. One match is the whole field authority: the
/// registries above name the fields, this names where they live.
fn parameter_slot<'a>(params: &'a mut ComponentParams, field: &str) -> Option<&'a mut f64> {
    match params {
        ComponentParams::Wing {
            span_m,
            root_chord_m,
            tip_chord_m,
            thickness_ratio,
            sweep_deg,
            dihedral_deg,
            ..
        } => match field {
            "span_m" => Some(span_m),
            "root_chord_m" => Some(root_chord_m),
            "tip_chord_m" => Some(tip_chord_m),
            "sweep_deg" => Some(sweep_deg),
            "dihedral_deg" => Some(dihedral_deg),
            "thickness_ratio" => Some(thickness_ratio),
            _ => None,
        },
        ComponentParams::Fuselage {
            length_m,
            max_radius_m,
            ..
        } => match field {
            "length_m" => Some(length_m),
            "max_radius_m" => Some(max_radius_m),
            _ => None,
        },
        ComponentParams::Nacelle {
            length_m,
            outer_radius_m,
            inner_radius_m,
            ..
        } => match field {
            "length_m" => Some(length_m),
            "outer_radius_m" => Some(outer_radius_m),
            "inner_radius_m" => Some(inner_radius_m),
            _ => None,
        },
        ComponentParams::Rocket {
            length_m,
            body_diameter_m,
            nose_length_m,
            fin_root_chord_m,
            fin_tip_chord_m,
            fin_span_m,
            fin_thickness_m,
            motor_mount_length_m,
            motor_mount_outer_diameter_m,
            motor_mount_inner_diameter_m,
            ..
        } => match field {
            "length_m" => Some(length_m),
            "body_diameter_m" => Some(body_diameter_m),
            "nose_length_m" => Some(nose_length_m),
            "fin_root_chord_m" => Some(fin_root_chord_m),
            "fin_tip_chord_m" => Some(fin_tip_chord_m),
            "fin_span_m" => Some(fin_span_m),
            "fin_thickness_m" => Some(fin_thickness_m),
            "motor_mount_length_m" => Some(motor_mount_length_m),
            "motor_mount_outer_diameter_m" => Some(motor_mount_outer_diameter_m),
            "motor_mount_inner_diameter_m" => Some(motor_mount_inner_diameter_m),
            _ => None,
        },
        ComponentParams::Drone {
            body_length_m,
            body_radius_m,
            arm_span_m,
            motor_radius_m,
            rotor_radius_m,
            motor_height_m,
            rotor_chord_m,
            shell_thickness_m,
            rotor_pitch_deg,
            battery_mass_kg,
            flight_controller_mass_kg,
            esc_mass_kg,
            motor_mass_kg,
            ..
        } => match field {
            "body_length_m" => Some(body_length_m),
            "body_radius_m" => Some(body_radius_m),
            "arm_span_m" => Some(arm_span_m),
            "motor_radius_m" => Some(motor_radius_m),
            "rotor_radius_m" => Some(rotor_radius_m),
            "motor_height_m" => Some(motor_height_m),
            "rotor_chord_m" => Some(rotor_chord_m),
            "shell_thickness_m" => Some(shell_thickness_m),
            "rotor_pitch_deg" => Some(rotor_pitch_deg),
            "battery_mass_kg" => Some(battery_mass_kg),
            "flight_controller_mass_kg" => Some(flight_controller_mass_kg),
            "esc_mass_kg" => Some(esc_mass_kg),
            "motor_mass_kg" => Some(motor_mass_kg),
            _ => None,
        },
        _ => None,
    }
}

/// Reads one design field from an assembly component.
///
/// `None` when there is no such component or the field is not a design
/// field of that component's kind ([`design_fields_for`]).
pub fn design_parameter_value(
    assembly: &AircraftAssembly,
    component: &str,
    field: &str,
) -> Option<f64> {
    let comp = assembly.components.iter().find(|c| c.name == component)?;
    // Read through the same slot match the writer uses, on a clone of
    // the params, so read and write can never name different fields.
    let mut params = comp.params.clone();
    parameter_slot(&mut params, field).copied()
}

/// Writes one design field on an assembly component — the single
/// mutation path a design study (or any other parameter sweep) applies
/// geometry through, for wing, fuselage, nacelle, rocket and drone
/// components alike.
///
/// Refuses an unknown component, a component kind with no design fields,
/// an unknown field for that kind and a non-finite value by name; it
/// does not decide domain validity (that is
/// [`validate_sample_geometry`] and preflight's job, and a refusal there
/// names the sample's parameter values).
pub fn set_design_parameter(
    assembly: &mut AircraftAssembly,
    component: &str,
    field: &str,
    value: f64,
) -> Result<(), DesignIssue> {
    if !value.is_finite() {
        return Err(issue(
            "design_non_finite_value",
            format!(
                "component '{component}' field '{field}' was given the non-finite value \
                 {value}; a parameter must be a finite number"
            ),
        ));
    }
    let comp = assembly
        .components
        .iter_mut()
        .find(|c| c.name == component)
        .ok_or_else(|| {
            issue(
                "design_unknown_component",
                format!(
                    "component '{component}' is not in aircraft assembly '{}'; name a \
                     component that exists in the base scene",
                    assembly.name
                ),
            )
        })?;
    let fields = design_fields_for(&comp.params);
    if fields.is_empty() {
        return Err(issue(
            "design_field_not_consumed",
            format!(
                "component '{component}' is a {} component, which has no design \
                 fields: only wing, fuselage, nacelle, rocket and drone \
                 components are built from design parameters (the CAD \
                 assembly path builds no {} body), so a parameter on it \
                 would change no built geometry",
                params_kind_name(&comp.params),
                params_kind_name(&comp.params)
            ),
        ));
    }
    match parameter_slot(&mut comp.params, field) {
        Some(slot) => {
            *slot = value;
            Ok(())
        }
        None => Err(issue(
            "design_unknown_field",
            format!(
                "field '{field}' is not a design field of {} component \
                 '{component}'; its design fields are {}",
                params_kind_name(&comp.params),
                fields.iter().map(|f| f.name).collect::<Vec<_>>().join(", ")
            ),
        )),
    }
}

/// Checks a concrete assembly against the named geometry constraints:
/// the first wing's planform, every design field's domain on fuselage /
/// nacelle / rocket / drone components, the nacelle inner<outer rule and
/// assembly validation's cross-field domains (rocket nose/fin/motor-mount
/// inside the body tube, drone rotor hub, ...).
///
/// This is the per-sample check the runner calls after applying parameters and
/// before solving: a wing that is not a finite positive planform, whose tip
/// chord exceeds its root chord (the CAD loft refuses that; the lattice would
/// happily integrate a forward-widening plank), whose angles lie outside the
/// solver's band, or whose thickness lies outside the loft band is refused by
/// name. `issues` is empty for a usable wing.
pub fn validate_sample_geometry(assembly: &AircraftAssembly) -> Vec<DesignIssue> {
    let mut issues = Vec::new();
    let Some(wing) = assembly.first_wing() else {
        issues.push(issue(
            "design_no_wing",
            format!(
                "assembly '{}' has no wing component; a design study over the VLM needs one",
                assembly.name
            ),
        ));
        return issues;
    };
    let ComponentParams::Wing {
        span_m,
        root_chord_m,
        tip_chord_m,
        thickness_ratio,
        sweep_deg,
        dihedral_deg,
        ..
    } = &wing.params
    else {
        issues.push(issue(
            "design_no_wing",
            format!(
                "component '{}' has kind wing but not wing params; the assembly is \
                 malformed and preflight reports bad_aircraft_assembly",
                wing.name
            ),
        ));
        return issues;
    };
    for (field, value) in [
        ("span_m", *span_m),
        ("root_chord_m", *root_chord_m),
        ("tip_chord_m", *tip_chord_m),
        ("sweep_deg", *sweep_deg),
        ("dihedral_deg", *dihedral_deg),
        ("thickness_ratio", *thickness_ratio),
    ] {
        let def = design_field(field).expect("every checked field is a design field");
        if !def.contains(value) {
            issues.push(issue(
                "design_bad_geometry",
                format!(
                    "wing '{}' {field} is {value}: {}. Set the variable bounds so every \
                     sampled value stays inside the domain",
                    wing.name, def.domain_note
                ),
            ));
        }
    }
    if *tip_chord_m > *root_chord_m {
        issues.push(issue(
            "design_degenerate_wing",
            format!(
                "wing '{}' tip_chord_m {tip_chord_m} exceeds root_chord_m {root_chord_m}: \
                 the CAD wing loft refuses a tip wider than the root; constrain the \
                 variables so tip_chord_m <= root_chord_m at every sample",
                wing.name
            ),
        ));
    }
    // Non-wing design fields: domain per field, plus the cross-field
    // rules the CAD builders enforce. Assembly validation carries the
    // rocket/drone cross-field domains; the nacelle inner<outer rule is
    // preflight's and the builder's, repeated here so a sample is
    // refused by name before either runs.
    for comp in &assembly.components {
        if matches!(comp.params, ComponentParams::Wing { .. }) {
            continue;
        }
        for def in design_fields_for(&comp.params) {
            if let Some(value) = design_parameter_value(assembly, &comp.name, def.name) {
                if !def.contains(value) {
                    issues.push(issue(
                        "design_bad_geometry",
                        format!(
                            "{} '{}' {} is {value}: {}. Set the variable bounds so \
                             every sampled value stays inside the domain",
                            params_kind_name(&comp.params),
                            comp.name,
                            def.name,
                            def.domain_note
                        ),
                    ));
                }
            }
        }
        if let ComponentParams::Nacelle {
            outer_radius_m,
            inner_radius_m,
            ..
        } = &comp.params
        {
            if inner_radius_m >= outer_radius_m {
                issues.push(issue(
                    "design_bad_geometry",
                    format!(
                        "nacelle '{}' inner_radius_m {inner_radius_m} must be smaller \
                         than outer_radius_m {outer_radius_m}: the CAD nacelle is a \
                         closed ring with a real wall; constrain the variables so \
                         inner_radius_m < outer_radius_m at every sample",
                        comp.name
                    ),
                ));
            }
        }
    }
    if let Err(e) = assembly.validate() {
        issues.push(issue(
            "design_bad_geometry",
            format!(
                "assembly '{}' fails component validation: {e}; constrain the \
                 variable bounds so every sampled component stays buildable",
                assembly.name
            ),
        ));
    }
    issues
}

/// Validates a design study against the base scene it references, before any
/// sample is built or solved. Every problem is returned (not only the first)
/// with a stable code; an empty list means the study can be sampled safely.
///
/// Geometry constraints ("what a valid wing is") and document constraints
/// ("what a valid study is") are both here so `scene validate`-style refusal
/// happens before a solve, never halfway through a batch.
pub fn validate_study(study: &DesignStudy, base_scene: &CaseScene) -> Vec<DesignIssue> {
    let mut issues = Vec::new();
    if study.name.trim().is_empty() {
        issues.push(issue(
            "design_empty_name",
            "study name must be non-empty: give the study a name",
        ));
    }
    if study.base_scene.trim().is_empty() {
        issues.push(issue(
            "design_empty_base_scene",
            "base_scene must name the scene file the study varies, relative to the study file",
        ));
    }
    if studio_solver_not_consumed(study, base_scene) {
        let effective = study
            .solver
            .as_ref()
            .cloned()
            .unwrap_or_else(|| base_scene.solver.clone());
        issues.push(issue(
            "design_solver_not_consumed",
            format!(
                "the study resolves to the '{}' solver; a design study solves through \
                 the VLM station lattice (solver.kind = vlm) and records built \
                 geometry for its non-wing variables, so a study over '{}' would \
                 solve a batch whose wing parameters never reached the solver",
                effective.name(),
                effective.name()
            ),
        ));
    }
    // The base scene itself must be admissible: a study that varies a wing on a
    // scene preflight already refuses would fail every sample for the base
    // scene's reason.
    let base_report = crate::preflight::preflight(base_scene);
    if !base_report.ok {
        let codes: Vec<String> = base_report
            .blockers
            .iter()
            .map(|b| format!("{}: {}", b.code, b.message))
            .collect();
        issues.push(issue(
            "design_base_scene_invalid",
            format!(
                "base scene '{}' fails preflight with {} blocker(s): {}",
                base_scene.case_name,
                codes.len(),
                codes.join("; ")
            ),
        ));
    }
    let Some(aircraft) = &base_scene.aircraft else {
        issues.push(issue(
            "design_no_aircraft",
            "base scene has no aircraft assembly: a design study varies named components \
             of scene.aircraft; add the assembly to the base scene",
        ));
        return issues;
    };
    if study.variables.is_empty() {
        issues.push(issue(
            "design_no_variables",
            "design study lists no variables: declare at least one with component, field, \
             unit, bounds and baseline",
        ));
    }
    let mut seen_names: Vec<&str> = Vec::new();
    let mut seen_targets: Vec<(&str, &str)> = Vec::new();
    for var in &study.variables {
        if var.name.trim().is_empty() {
            issues.push(issue(
                "design_empty_variable_name",
                "a variable has an empty name: every variable needs a unique non-empty name",
            ));
        } else if seen_names.contains(&var.name.as_str()) {
            issues.push(issue(
                "design_duplicate_variable",
                format!("variable name '{}' is declared more than once", var.name),
            ));
        } else {
            seen_names.push(&var.name);
        }
        let Some(comp) = aircraft.components.iter().find(|c| c.name == var.component) else {
            issues.push(issue(
                "design_unknown_component",
                format!(
                    "variable '{}' names component '{}' which is not in aircraft assembly \
                     '{}'; base scene components are: {}",
                    var.name,
                    var.component,
                    aircraft.name,
                    aircraft
                        .components
                        .iter()
                        .map(|c| c.name.as_str())
                        .collect::<Vec<_>>()
                        .join(", ")
                ),
            ));
            continue;
        };
        let fields = design_fields_for(&comp.params);
        if fields.is_empty() {
            issues.push(issue(
                "design_field_not_consumed",
                format!(
                    "variable '{}' targets component '{}', a {} component with no \
                     design fields: only wing, fuselage, nacelle, rocket and drone \
                     components are built from design parameters, so this variable \
                     would change no built geometry",
                    var.name,
                    var.component,
                    params_kind_name(&comp.params)
                ),
            ));
            continue;
        }
        let Some(def) = fields.iter().find(|f| f.name == var.field) else {
            issues.push(issue(
                "design_unknown_field",
                format!(
                    "variable '{}' sets field '{}' on {} component '{}': its design \
                     fields are ({})",
                    var.name,
                    var.field,
                    params_kind_name(&comp.params),
                    var.component,
                    fields.iter().map(|f| f.name).collect::<Vec<_>>().join(", ")
                ),
            ));
            continue;
        };
        // The VLM station lattice solves `assembly.first_wing()` only (the
        // solver and `wing_derived_geometry` both read the first wing), so a
        // variable on a later wing would validate and never change a
        // coefficient. Refuse it by name rather than solving a batch whose
        // parameter never reached the lattice.
        if matches!(comp.params, ComponentParams::Wing { .. }) {
            if let Some(first) = aircraft.first_wing() {
                if first.name != var.component {
                    issues.push(issue(
                        "design_field_not_consumed",
                        format!(
                            "variable '{}' sets {} on component '{}' but the VLM solve reads \
                         the first wing component ('{}') only; retarget the variable to \
                         '{}' or drop it",
                            var.name, def.name, var.component, first.name, first.name
                        ),
                    ));
                    continue;
                }
            }
        }
        if var.unit != def.unit {
            issues.push(issue(
                "design_unit_mismatch",
                format!(
                    "variable '{}' states unit '{}' but {} is in '{}'",
                    var.name, var.unit, def.name, def.unit
                ),
            ));
        }
        if seen_targets.contains(&(var.component.as_str(), def.name)) {
            issues.push(issue(
                "design_duplicate_target",
                format!(
                    "two variables set component '{}' field '{}'; give each field one \
                     variable",
                    var.component, def.name
                ),
            ));
        } else {
            seen_targets.push((&var.component, def.name));
        }
        let [lo, hi] = var.bounds;
        if !lo.is_finite() || !hi.is_finite() || hi <= lo {
            issues.push(issue(
                "design_bad_bounds",
                format!(
                    "variable '{}' bounds [{lo}, {hi}] are not a finite interval with \
                     max > min",
                    var.name
                ),
            ));
        } else {
            for (end, value) in [("lower", lo), ("upper", hi)] {
                if !def.contains(value) {
                    issues.push(issue(
                        "design_bound_outside_domain",
                        format!(
                            "variable '{}' {end} bound {value} is outside the domain of \
                             {}: {}. Narrow the bounds to the builder's band",
                            var.name, def.name, def.domain_note
                        ),
                    ));
                }
            }
            if !var.baseline.is_finite() || var.baseline < lo || var.baseline > hi {
                issues.push(issue(
                    "design_baseline_outside_bounds",
                    format!(
                        "variable '{}' baseline {} is outside its own bounds [{lo}, {hi}]",
                        var.name, var.baseline
                    ),
                ));
            }
        }
        if let Some(actual) = design_parameter_value(aircraft, &var.component, def.name) {
            let scale = 1.0 + actual.abs();
            if !var.baseline.is_finite() || (var.baseline - actual).abs() > 1e-9 * scale {
                issues.push(issue(
                    "design_baseline_mismatch",
                    format!(
                        "variable '{}' baseline {} disagrees with base scene component '{}' \
                         field {} = {actual}; state the base scene's own value so the \
                         baseline sample is the base scene",
                        var.name, var.baseline, var.component, def.name
                    ),
                ));
            }
            if !def.contains(actual) {
                issues.push(issue(
                    "design_bad_geometry",
                    format!(
                        "base scene component '{}' field {} = {actual} is already outside \
                         its domain: {}",
                        var.component, def.name, def.domain_note
                    ),
                ));
            }
            // Cross-field constraint that is fixed for the whole study: a tip
            // chord bound above a root chord that is not itself a variable
            // makes some or every sample a wing the CAD loft refuses. When both
            // are variables, `validate_sample_geometry` refuses the offending
            // samples individually.
            if def.name == "tip_chord_m"
                && var.bounds[1] > actual_root(aircraft, &var.component)
                && !root_is_a_variable(study, &var.component)
            {
                issues.push(issue(
                    "design_degenerate_wing",
                    format!(
                        "variable '{}' allows tip_chord_m {} above the fixed root_chord_m \
                         {}; the CAD loft refuses a tip wider than the root. Cap the bound \
                         at the root chord or make root_chord_m a variable too",
                        var.name,
                        var.bounds[1],
                        actual_root(aircraft, &var.component)
                    ),
                ));
            }
        }
        // Cross-field constraint fixed for the whole study (nacelle
        // inner<outer, rocket nose/fin/motor-mount inside the tube,
        // drone rotor hub): try this variable at both bounds on the
        // base assembly and refuse by name if either extreme is not
        // buildable. Combinations of several variables can still fail
        // per sample; the runner records those samples refused.
        if !matches!(comp.params, ComponentParams::Wing { .. })
            && var.bounds.iter().all(|b| b.is_finite())
            && var.bounds[1] > var.bounds[0]
        {
            let mut seen_messages: Vec<String> = Vec::new();
            for extreme in var.bounds {
                let mut trial = aircraft.clone();
                if set_design_parameter(&mut trial, &var.component, def.name, extreme).is_ok() {
                    for iss in validate_sample_geometry(&trial) {
                        if !seen_messages.contains(&iss.message) {
                            seen_messages.push(iss.message.clone());
                            issues.push(issue(
                                "design_bad_geometry",
                                format!(
                                    "variable '{}' bound {extreme} is not buildable: {}",
                                    var.name, iss.message
                                ),
                            ));
                        }
                    }
                }
            }
        }
    }
    match &study.sampling {
        DesignSampling::Sweep { levels } => {
            if !(2..=MAX_SWEEP_LEVELS).contains(levels) {
                issues.push(issue(
                    "design_bad_sampling",
                    format!(
                        "sweep levels is {levels}: a sweep needs at least 2 levels (a value \
                         and an endpoint) and at most {MAX_SWEEP_LEVELS}; use \
                         latin_hypercube for a larger design"
                    ),
                ));
            } else {
                let total = 1usize.saturating_add(study.variables.len().saturating_mul(*levels));
                if total > MAX_DESIGN_SAMPLES {
                    issues.push(issue(
                        "design_too_many_samples",
                        format!(
                            "sweep of {} variables at {levels} levels needs {total} samples, \
                             above MAX_DESIGN_SAMPLES = {MAX_DESIGN_SAMPLES}; lower the \
                             level count or split the study",
                            study.variables.len()
                        ),
                    ));
                }
            }
        }
        DesignSampling::LatinHypercube { samples } => {
            if *samples == 0 || *samples > MAX_DESIGN_SAMPLES {
                issues.push(issue(
                    "design_bad_sampling",
                    format!(
                        "latin_hypercube samples is {samples}: set it between 1 and \
                         MAX_DESIGN_SAMPLES = {MAX_DESIGN_SAMPLES}"
                    ),
                ));
            }
        }
    }
    if study.outputs.is_empty() {
        issues.push(issue(
            "design_no_outputs",
            format!(
                "outputs is empty: request at least one of {}",
                DESIGN_OUTPUT_KEYS
                    .iter()
                    .map(|(k, _)| *k)
                    .collect::<Vec<_>>()
                    .join(", ")
            ),
        ));
    }
    for out in &study.outputs {
        if !DESIGN_OUTPUT_KEYS.iter().any(|(k, _)| k == out) {
            issues.push(issue(
                "design_unknown_output",
                format!(
                    "requested output '{out}' is not one the study runner reads; known \
                     outputs: {}",
                    DESIGN_OUTPUT_KEYS
                        .iter()
                        .map(|(k, _)| *k)
                        .collect::<Vec<_>>()
                        .join(", ")
                ),
            ));
        }
    }
    issues
}

/// Whether the study's effective solver is one the geometry parameters reach.
fn studio_solver_not_consumed(study: &DesignStudy, base_scene: &CaseScene) -> bool {
    let effective = study.solver.as_ref().unwrap_or(&base_scene.solver);
    !matches!(effective, SolverChoice::Vlm { .. })
}

fn actual_root(aircraft: &AircraftAssembly, component: &str) -> f64 {
    design_parameter_value(aircraft, component, "root_chord_m").unwrap_or(f64::NAN)
}

fn root_is_a_variable(study: &DesignStudy, component: &str) -> bool {
    study
        .variables
        .iter()
        .any(|v| v.component == component && v.field == "root_chord_m")
}

/// Convenience: parse a base scene from JSON text through the scene's own
/// version gate (kept here so the runner and tests share one call).
pub fn parse_base_scene(raw: &str) -> Result<CaseScene, SceneError> {
    CaseScene::from_json_str(raw)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn trainer_scene() -> CaseScene {
        let raw = r#"{
            "schema_version": "0.1.0",
            "case_name": "study_fixture",
            "operating_point": {"angle_of_attack_deg": 5.0, "reynolds_number": 1000000.0},
            "solver": {"kind": "vlm"},
            "aircraft": {
                "name": "trainer",
                "components": [
                    {
                        "name": "main_wing",
                        "kind": "wing",
                        "params": {
                            "kind": "wing",
                            "span_m": 10.0,
                            "root_chord_m": 1.5,
                            "tip_chord_m": 1.0,
                            "thickness_ratio": 0.12,
                            "span_stations": 9,
                            "chord_points": 24
                        }
                    }
                ]
            }
        }"#;
        CaseScene::from_json_str(raw).unwrap()
    }

    fn base_study() -> DesignStudy {
        DesignStudy {
            schema_version: DESIGN_STUDY_SCHEMA_VERSION.to_string(),
            name: "span_sweep".to_string(),
            base_scene: "scene.json".to_string(),
            variables: vec![DesignVariable {
                name: "span".to_string(),
                component: "main_wing".to_string(),
                field: "span_m".to_string(),
                unit: "m".to_string(),
                bounds: [8.0, 12.0],
                baseline: 10.0,
            }],
            sampling: DesignSampling::Sweep { levels: 3 },
            seed: 0,
            outputs: default_design_outputs(),
            solver: None,
            operating_point: None,
        }
    }

    #[test]
    fn a_clean_study_validates_and_the_base_scene_parses() {
        let scene = trainer_scene();
        let study = base_study();
        assert!(validate_study(&study, &scene).is_empty());
        let round = DesignStudy::from_json_str(&serde_json::to_string(&study).unwrap()).unwrap();
        assert_eq!(round, study);
    }

    #[test]
    fn unknown_schema_versions_are_refused_by_name() {
        let err = DesignStudy::from_json_str(
            r#"{"schema_version":"9.9.9","name":"x","base_scene":"s.json","variables":[],"sampling":{"kind":"sweep","levels":2}}"#,
        )
        .unwrap_err();
        assert!(err.to_string().contains("9.9.9"), "{err}");
        let err = DesignStudy::from_json_str(r#"{"name":"x"}"#).unwrap_err();
        assert!(
            matches!(err, DesignStudyError::MissingSchemaVersion),
            "{err}"
        );
    }

    #[test]
    fn every_document_rule_names_its_code() {
        let scene = trainer_scene();
        let mut study = base_study();
        study.name = "".to_string();
        study.variables[0].name = "bad".to_string();
        study.variables[0].component = "ghost_wing".to_string();
        study.variables.push(DesignVariable {
            name: "fus_len".to_string(),
            component: "main_wing".to_string(),
            field: "length_m".to_string(),
            unit: "m".to_string(),
            bounds: [1.0, 2.0],
            baseline: 1.5,
        });
        study.outputs = vec!["cl".to_string(), "cd".to_string()];
        study.sampling = DesignSampling::Sweep { levels: 1 };
        let codes: Vec<String> = validate_study(&study, &scene)
            .into_iter()
            .map(|i| i.code)
            .collect();
        for want in [
            "design_empty_name",
            "design_unknown_component",
            "design_unknown_field",
            "design_bad_sampling",
            "design_unknown_output",
        ] {
            assert!(
                codes.contains(&want.to_string()),
                "missing {want}: {codes:?}"
            );
        }
    }

    #[test]
    fn bounds_outside_the_builder_domain_and_baseline_mismatch_are_refused() {
        let scene = trainer_scene();
        let mut study = base_study();
        study.variables[0].field = "thickness_ratio".to_string();
        study.variables[0].unit = "1".to_string();
        study.variables[0].bounds = [0.01, 0.50];
        // baseline is still 10.0: outside the bounds and not the base value
        let codes: Vec<String> = validate_study(&study, &scene)
            .into_iter()
            .map(|i| i.code)
            .collect();
        assert!(
            codes.contains(&"design_bound_outside_domain".to_string()),
            "{codes:?}"
        );
        assert!(
            codes.contains(&"design_baseline_outside_bounds".to_string()),
            "{codes:?}"
        );
        assert!(
            codes.contains(&"design_baseline_mismatch".to_string()),
            "{codes:?}"
        );

        study.variables[0].bounds = [0.02, 0.40];
        study.variables[0].baseline = 0.12;
        let codes: Vec<String> = validate_study(&study, &scene)
            .into_iter()
            .map(|i| i.code)
            .collect();
        assert!(
            !codes
                .iter()
                .any(|c| c.starts_with("design_bound") || c == "design_baseline_mismatch"),
            "clean thickness study refused: {codes:?}"
        );
    }

    #[test]
    fn a_variable_on_a_later_wing_is_refused_because_the_vlm_reads_the_first_wing_only() {
        let mut scene = trainer_scene();
        // Add a second wing after the first; the lattice solves `first_wing()`
        // only, so a variable on "second_wing" must not validate clean.
        let assembly = scene.aircraft.as_mut().unwrap();
        let mut second = assembly.components[0].clone();
        second.name = "second_wing".to_string();
        assembly.components.push(second);

        let mut study = base_study();
        study.variables[0].component = "second_wing".to_string();
        let issues = validate_study(&study, &scene);
        assert!(
            issues.iter().any(|i| i.code == "design_field_not_consumed"),
            "a variable on a non-first wing must be refused: {issues:?}"
        );

        // The first wing still validates clean.
        study.variables[0].component = "main_wing".to_string();
        assert!(validate_study(&study, &scene).is_empty());
    }

    #[test]
    fn a_wrong_unit_and_a_non_vlm_solver_are_refused() {
        let scene = trainer_scene();
        let mut study = base_study();
        study.variables[0].unit = "deg".to_string();
        study.solver = Some(SolverChoice::Panel2d);
        let codes: Vec<String> = validate_study(&study, &scene)
            .into_iter()
            .map(|i| i.code)
            .collect();
        assert!(
            codes.contains(&"design_unit_mismatch".to_string()),
            "{codes:?}"
        );
        assert!(
            codes.contains(&"design_solver_not_consumed".to_string()),
            "{codes:?}"
        );
    }

    #[test]
    fn a_tip_chord_bound_above_a_fixed_root_is_a_degenerate_wing() {
        let scene = trainer_scene();
        let mut study = base_study();
        study.variables[0].field = "tip_chord_m".to_string();
        study.variables[0].unit = "m".to_string();
        study.variables[0].bounds = [0.8, 1.8];
        study.variables[0].baseline = 1.0;
        let issues = validate_study(&study, &scene);
        assert!(
            issues.iter().any(|i| i.code == "design_degenerate_wing"),
            "{issues:?}"
        );
    }

    #[test]
    fn set_parameter_is_the_one_mutation_path_and_refuses_bad_targets() {
        let scene = trainer_scene();
        let mut assembly = scene.aircraft.clone().unwrap();
        set_design_parameter(&mut assembly, "main_wing", "span_m", 12.5).unwrap();
        assert_eq!(
            design_parameter_value(&assembly, "main_wing", "span_m"),
            Some(12.5)
        );
        set_design_parameter(&mut assembly, "main_wing", "sweep_deg", 15.0).unwrap();
        let g = assembly.wing_derived_geometry().unwrap();
        assert!((g.tip_x_offset_m - 6.25 * 15f64.to_radians().tan()).abs() < 1e-12);

        let err = set_design_parameter(&mut assembly, "main_wing", "span_m", f64::NAN).unwrap_err();
        assert_eq!(err.code, "design_non_finite_value");
        let err = set_design_parameter(&mut assembly, "ghost", "span_m", 1.0).unwrap_err();
        assert_eq!(err.code, "design_unknown_component");
        let err = set_design_parameter(&mut assembly, "main_wing", "length_m", 1.0).unwrap_err();
        assert_eq!(err.code, "design_unknown_field");

        // A degenerate wing named by the per-sample check.
        let mut bad = scene.aircraft.clone().unwrap();
        set_design_parameter(&mut bad, "main_wing", "tip_chord_m", 2.0).unwrap();
        let issues = validate_sample_geometry(&bad);
        assert!(
            issues.iter().any(|i| i.code == "design_degenerate_wing"),
            "{issues:?}"
        );
    }

    fn multi_component_scene() -> CaseScene {
        let raw = r#"{
            "schema_version": "0.1.0",
            "case_name": "f4_fixture",
            "operating_point": {"angle_of_attack_deg": 5.0, "reynolds_number": 1000000.0},
            "solver": {"kind": "vlm"},
            "aircraft": {
                "name": "trainer_plus",
                "components": [
                    {"name": "main_wing", "kind": "wing", "params": {"kind": "wing",
                        "span_m": 10.0, "root_chord_m": 1.5, "tip_chord_m": 1.0,
                        "thickness_ratio": 0.12, "span_stations": 9, "chord_points": 24}},
                    {"name": "fuselage", "kind": "fuselage", "params": {"kind": "fuselage",
                        "length_m": 6.0, "max_radius_m": 0.8,
                        "axial_stations": 13, "radial_points": 24}},
                    {"name": "nacelle", "kind": "nacelle", "params": {"kind": "nacelle",
                        "length_m": 2.0, "outer_radius_m": 0.6, "inner_radius_m": 0.45,
                        "axial_stations": 6, "radial_points": 24}},
                    {"name": "rocket", "kind": "rocket", "params": {"kind": "rocket"}},
                    {"name": "drone", "kind": "drone", "params": {"kind": "drone"}}
                ]
            }
        }"#;
        CaseScene::from_json_str(raw).unwrap()
    }

    fn var(
        name: &str,
        component: &str,
        field: &str,
        unit: &str,
        bounds: [f64; 2],
        baseline: f64,
    ) -> DesignVariable {
        DesignVariable {
            name: name.to_string(),
            component: component.to_string(),
            field: field.to_string(),
            unit: unit.to_string(),
            bounds,
            baseline,
        }
    }

    #[test]
    fn non_wing_variables_validate_and_write_through_the_one_mutation_path() {
        let scene = multi_component_scene();
        let mut study = base_study();
        study.variables = vec![
            var("fuse_len", "fuselage", "length_m", "m", [5.0, 8.0], 6.0),
            var("fuse_r", "fuselage", "max_radius_m", "m", [0.6, 1.0], 0.8),
            var(
                "nac_inner",
                "nacelle",
                "inner_radius_m",
                "m",
                [0.3, 0.55],
                0.45,
            ),
            var("rocket_len", "rocket", "length_m", "m", [0.9, 1.4], 1.0),
            var(
                "rocket_dia",
                "rocket",
                "body_diameter_m",
                "m",
                [0.09, 0.12],
                0.1,
            ),
            var("arm", "drone", "arm_span_m", "m", [0.3, 0.5], 0.34),
            var(
                "battery",
                "drone",
                "battery_mass_kg",
                "kg",
                [0.1, 0.4],
                0.18,
            ),
        ];
        let issues = validate_study(&study, &scene);
        assert!(issues.is_empty(), "{issues:?}");

        let mut assembly = scene.aircraft.clone().unwrap();
        for (component, field, value) in [
            ("fuselage", "length_m", 7.5),
            ("nacelle", "outer_radius_m", 0.7),
            ("rocket", "fin_span_m", 0.1),
            ("drone", "motor_radius_m", 0.02),
            ("drone", "battery_mass_kg", 0.3),
        ] {
            set_design_parameter(&mut assembly, component, field, value).unwrap();
            assert_eq!(
                design_parameter_value(&assembly, component, field),
                Some(value)
            );
        }
        // Unknown field for the kind, and a wing field on a fuselage.
        let err = set_design_parameter(&mut assembly, "fuselage", "span_m", 1.0).unwrap_err();
        assert_eq!(err.code, "design_unknown_field");
        assert!(err.message.contains("length_m"), "{}", err.message);
        assert_eq!(
            design_parameter_value(&assembly, "fuselage", "span_m"),
            None
        );
    }

    #[test]
    fn non_wing_bounds_outside_domain_or_cross_field_rules_are_refused_by_name() {
        let scene = multi_component_scene();
        let mut study = base_study();
        // Inner radius bound reaching past the fixed outer radius.
        study.variables = vec![var(
            "nac_inner",
            "nacelle",
            "inner_radius_m",
            "m",
            [0.3, 0.65],
            0.45,
        )];
        let issues = validate_study(&study, &scene);
        assert!(
            issues
                .iter()
                .any(|i| i.code == "design_bad_geometry" && i.message.contains("inner_radius_m")),
            "{issues:?}"
        );
        // Rocket length bound shorter than the fixed nose length.
        study.variables = vec![var(
            "rocket_len",
            "rocket",
            "length_m",
            "m",
            [0.15, 1.4],
            1.0,
        )];
        let issues = validate_study(&study, &scene);
        assert!(
            issues.iter().any(|i| i.code == "design_bad_geometry"),
            "{issues:?}"
        );
        // Negative fuselage length bound: outside the builder domain.
        study.variables = vec![var(
            "fuse_len",
            "fuselage",
            "length_m",
            "m",
            [-1.0, 8.0],
            6.0,
        )];
        let issues = validate_study(&study, &scene);
        assert!(
            issues
                .iter()
                .any(|i| i.code == "design_bound_outside_domain"),
            "{issues:?}"
        );
        // Unknown field on a drone names the drone fields.
        study.variables = vec![var("x", "drone", "span_m", "m", [0.3, 0.5], 0.34)];
        let issues = validate_study(&study, &scene);
        assert!(
            issues
                .iter()
                .any(|i| i.code == "design_unknown_field" && i.message.contains("arm_span_m")),
            "{issues:?}"
        );
        // Per-sample: a nacelle written past its wall is refused.
        let mut assembly = scene.aircraft.clone().unwrap();
        set_design_parameter(&mut assembly, "nacelle", "inner_radius_m", 0.7).unwrap();
        let issues = validate_sample_geometry(&assembly);
        assert!(
            issues
                .iter()
                .any(|i| i.code == "design_bad_geometry" && i.message.contains("inner_radius_m")),
            "{issues:?}"
        );
    }

    #[test]
    fn derived_geometry_matches_the_closed_forms() {
        let scene = trainer_scene();
        let g = scene
            .aircraft
            .as_ref()
            .unwrap()
            .wing_derived_geometry()
            .unwrap();
        assert!((g.reference_area_m2 - 12.5).abs() < 1e-12);
        assert!((g.aspect_ratio - 8.0).abs() < 1e-12);
        assert!((g.taper_ratio - (1.0 / 1.5)).abs() < 1e-12);
        let lambda = 1.0 / 1.5;
        let mac = (2.0 / 3.0) * 1.5 * (1.0 + lambda + lambda * lambda) / (1.0 + lambda);
        assert!((g.mean_aerodynamic_chord_m - mac).abs() < 1e-12);
        assert!((g.mean_chord_lattice_m - 1.25).abs() < 1e-12);
        assert_eq!(g.tip_x_offset_m, 0.0);
        assert_eq!(g.tip_z_offset_m, 0.0);

        // A wing with broken numbers has no derived geometry, never a NaN one.
        let mut broken = scene.aircraft.clone().unwrap();
        set_design_parameter(&mut broken, "main_wing", "span_m", f64::INFINITY).unwrap_err();
        if let Some(ComponentParams::Wing { span_m, .. }) =
            broken.components.first_mut().map(|c| &mut c.params)
        {
            *span_m = f64::NAN;
        }
        assert!(broken.wing_derived_geometry().is_none());
    }

    #[test]
    fn duplicate_json_keys_in_a_design_study_are_refused() {
        // serde keeps the last duplicate silently: a second `seed`
        // would quietly replace the first, so the raw text is refused
        // naming the key and where it repeats.
        let dup = r#"{"schema_version":"0.1.0","name":"span_sweep",
            "base_scene":"scene.json",
            "variables":[{"name":"span","component":"main_wing","field":"span_m",
                "unit":"m","bounds":[8.0,12.0],"baseline":10.0}],
            "sampling":{"kind":"sweep","levels":3},
            "seed":1,"seed":2}"#;
        let err = DesignStudy::from_json_str(dup).unwrap_err();
        assert!(
            matches!(err, DesignStudyError::DuplicateJsonKey { .. }),
            "{err}"
        );
        let msg = err.to_string();
        assert!(msg.contains("duplicate JSON key `seed`"), "{msg}");
        assert!(msg.contains("line 6, column 22"), "{msg}");

        // Legal controls: the same keys in each object of the
        // `variables` array are not duplicates, and duplicate-looking
        // text inside a string value is just text.
        let legal = r#"{"schema_version":"0.1.0","name":"{\"a\":1,\"a\":2}",
            "base_scene":"scene.json",
            "variables":[
                {"name":"span","component":"main_wing","field":"span_m",
                 "unit":"m","bounds":[8.0,12.0],"baseline":10.0},
                {"name":"chord","component":"main_wing","field":"root_chord_m",
                 "unit":"m","bounds":[1.0,2.0],"baseline":1.5}],
            "sampling":{"kind":"sweep","levels":3},
            "seed":7}"#;
        let study = DesignStudy::from_json_str(legal).expect("legal same-name keys parse");
        assert_eq!(study.variables.len(), 2);
        assert_eq!(study.seed, 7);
    }
}
